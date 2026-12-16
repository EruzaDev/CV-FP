/**
 * Pure Canvas/JS Computer Vision detector for the square black electrical tape
 * parking boundary on the floor ROI (lower half of forward/down-angled phone camera).
 *
 * Isolates matte black tape using adaptive luminance + absolute darkness cap,
 * detects left/right tape borders and front/stop tape bar, and outputs:
 *  - detected (bool)
 *  - confidence (0..1)
 *  - lateralError (-1..+1): negative = box center is left of camera center
 *  - angleErrorDeg: tilt of the front/stop horizontal tape bar in degrees
 *  - frontBarY (0..1 within ROI): 0 = top of ROI (far), 1 = bottom of ROI (close)
 *  - boxWidthRatio (0..1 of image width)
 */
export class TapeDetector {
  constructor() {
    this.roiTopFrac = 0.46;
    this.roiBottomFrac = 0.96;
    this.roiLeftFrac = 0.06;
    this.roiRightFrac = 0.94;
  }

  detect(imageData, cfg = {}) {
    const width = imageData.width;
    const height = imageData.height;
    const data = imageData.data;

    const absThresh = Number(cfg.tapeThresh) || 85;
    const margin = Number(cfg.tapeMargin) || 35;

    const x0 = Math.floor(width * this.roiLeftFrac);
    const x1 = Math.floor(width * this.roiRightFrac);
    const y0 = Math.floor(height * this.roiTopFrac);
    const y1 = Math.floor(height * this.roiBottomFrac);
    const roiW = Math.max(1, x1 - x0);
    const roiH = Math.max(1, y1 - y0);

    // Subsample step = 2 for fast 20+ FPS mobile processing
    const step = 2;
    const cols = Math.ceil(roiW / step);
    const rows = Math.ceil(roiH / step);

    const lum = new Uint8Array(cols * rows);
    let sumLum = 0;
    let sampleCount = 0;

    for (let r = 0; r < rows; r++) {
      const py = y0 + r * step;
      const rowOff = py * width;
      for (let c = 0; c < cols; c++) {
        const px = x0 + c * step;
        const idx = (rowOff + px) * 4;
        const yVal = (data[idx] * 77 + data[idx + 1] * 150 + data[idx + 2] * 29) >> 8;
        lum[r * cols + c] = yVal;
        sumLum += yVal;
        sampleCount++;
      }
    }

    const meanLum = sampleCount > 0 ? sumLum / sampleCount : 128;
    const adaptiveCap = Math.min(absThresh, Math.max(20, meanLum - margin));

    // Build binary dark-tape mask + row/column histograms
    const mask = new Uint8Array(cols * rows);
    const colHist = new Int32Array(cols);
    const rowHist = new Int32Array(rows);
    let darkPixels = 0;

    for (let r = 0; r < rows; r++) {
      const rOff = r * cols;
      for (let c = 0; c < cols; c++) {
        if (lum[rOff + c] <= adaptiveCap) {
          mask[rOff + c] = 1;
          colHist[c]++;
          rowHist[r]++;
          darkPixels++;
        }
      }
    }

    const tapeCoverage = darkPixels / Math.max(1, cols * rows);

    // 1. Find left & right vertical/slanted tape edges in the left and right halves
    const midCol = Math.floor(cols * 0.5);
    const minColVotes = Math.max(4, Math.floor(rows * 0.14));

    let bestLeftCol = -1;
    let bestLeftVotes = 0;
    for (let c = 1; c < midCol - 2; c++) {
      const votes = colHist[c - 1] + colHist[c] + colHist[c + 1];
      if (colHist[c] >= minColVotes && votes > bestLeftVotes) {
        bestLeftVotes = votes;
        bestLeftCol = c;
      }
    }

    let bestRightCol = -1;
    let bestRightVotes = 0;
    for (let c = midCol + 2; c < cols - 1; c++) {
      const votes = colHist[c - 1] + colHist[c] + colHist[c + 1];
      if (colHist[c] >= minColVotes && votes > bestRightVotes) {
        bestRightVotes = votes;
        bestRightCol = c;
      }
    }

    // Also compute dark pixel x-centroid for fallback when only part of the square is visible
    let sumX = 0;
    let countX = 0;
    for (let c = 0; c < cols; c++) {
      if (colHist[c] >= 2) {
        sumX += c * colHist[c];
        countX += colHist[c];
      }
    }

    const hasBothSides = bestLeftCol >= 0 && bestRightCol >= 0 && (bestRightCol - bestLeftCol) >= cols * 0.18;

    // 2. Find horizontal front/back tape bar (strongest dark horizontal band)
    const minRowVotes = Math.max(6, Math.floor(cols * 0.20));
    let bestRow = -1;
    let bestRowVotes = 0;
    for (let r = 1; r < rows - 1; r++) {
      const votes = rowHist[r - 1] + rowHist[r] + rowHist[r + 1];
      if (rowHist[r] >= minRowVotes && votes > bestRowVotes) {
        bestRowVotes = votes;
        bestRow = r;
      }
    }

    // 3. Estimate tilt angle of the horizontal tape bar (left half vs right half y-centroid)
    let angleErrorDeg = 0;
    let hasBar = bestRow >= 0;
    let barLeftPt = null;
    let barRightPt = null;

    if (hasBar) {
      const bandLo = Math.max(0, bestRow - 6);
      const bandHi = Math.min(rows - 1, bestRow + 6);
      const cStart = hasBothSides ? bestLeftCol : Math.floor(cols * 0.15);
      const cEnd = hasBothSides ? bestRightCol : Math.floor(cols * 0.85);
      const cMid = Math.floor((cStart + cEnd) * 0.5);

      let lSumX = 0, lSumY = 0, lN = 0;
      let rSumX = 0, rSumY = 0, rN = 0;

      for (let r = bandLo; r <= bandHi; r++) {
        const rOff = r * cols;
        for (let c = cStart; c <= cEnd; c++) {
          if (!mask[rOff + c]) continue;
          if (c < cMid) {
            lSumX += c;
            lSumY += r;
            lN++;
          } else {
            rSumX += c;
            rSumY += r;
            rN++;
          }
        }
      }

      if (lN >= 4 && rN >= 4) {
        const lx = x0 + (lSumX / lN) * step;
        const ly = y0 + (lSumY / lN) * step;
        const rx = x0 + (rSumX / rN) * step;
        const ry = y0 + (rSumY / rN) * step;
        barLeftPt = { x: lx, y: ly };
        barRightPt = { x: rx, y: ry };
        const dx = rx - lx;
        const dy = ry - ly;
        if (Math.abs(dx) > 10) {
          angleErrorDeg = (Math.atan2(dy, dx) * 180) / Math.PI;
        }
      }
    }

    // 4. Compute box center & lateral error
    let boxCenterX = width * 0.5;
    let leftX = null;
    let rightX = null;
    let boxWidthRatio = 0;

    if (hasBothSides) {
      leftX = x0 + bestLeftCol * step;
      rightX = x0 + bestRightCol * step;
      boxCenterX = (leftX + rightX) * 0.5;
      boxWidthRatio = (rightX - leftX) / width;
    } else if (countX > 10) {
      boxCenterX = x0 + (sumX / countX) * step;
    }

    const lateralError = clamp((boxCenterX - width * 0.5) / (width * 0.5), -1, 1);
    const frontBarY = hasBar ? bestRow / Math.max(1, rows - 1) : 0;

    // Confidence score (0..1)
    let confidence = 0;
    if (tapeCoverage > 0.015 && tapeCoverage < 0.65) {
      if (hasBothSides) confidence += 0.55;
      if (hasBar) confidence += 0.35;
      if (tapeCoverage >= 0.03 && tapeCoverage <= 0.45) confidence += 0.1;
    }
    confidence = clamp(confidence, 0, 1);
    const detected = confidence >= 0.35;

    return {
      detected,
      confidence,
      lateralError,
      angleErrorDeg,
      frontBarY,
      boxWidthRatio,
      tapeCoverage,
      adaptiveCap,
      meanLum,
      hasBothSides,
      hasBar,
      roi: { x0, y0, x1, y1, width: roiW, height: roiH },
      bounds: {
        leftX,
        rightX,
        boxCenterX,
        barY: hasBar ? y0 + bestRow * step : null,
        barLeftPt,
        barRightPt,
      },
      debugMask: { mask, cols, rows, step },
    };
  }

  drawOverlay(ctx, tape, width) {
    if (!tape || !tape.roi) return;
    const { x0, y0, x1, y1 } = tape.roi;

    ctx.save();
    // Subtle dark-tape pixel overlay
    if (tape.debugMask) {
      const { mask, cols, rows, step } = tape.debugMask;
      ctx.fillStyle = 'rgba(245, 158, 11, 0.28)';
      for (let r = 0; r < rows; r += 2) {
        const rOff = r * cols;
        for (let c = 0; c < cols; c += 2) {
          if (mask[rOff + c]) {
            ctx.fillRect(x0 + c * step, y0 + r * step, step * 2, step * 2);
          }
        }
      }
    }

    // ROI box outline
    ctx.strokeStyle = tape.detected ? 'rgba(34, 197, 94, 0.7)' : 'rgba(148, 163, 184, 0.45)';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);

    // Camera center reference inside ROI
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.35)';
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(width * 0.5, y0);
    ctx.lineTo(width * 0.5, y1);
    ctx.stroke();
    ctx.setLineDash([]);

    if (tape.detected && tape.bounds) {
      const b = tape.bounds;
      // Left and right tape edge vertical guides
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2.5;
      if (b.leftX !== null) {
        ctx.beginPath();
        ctx.moveTo(b.leftX, y0);
        ctx.lineTo(b.leftX, y1);
        ctx.stroke();
      }
      if (b.rightX !== null) {
        ctx.beginPath();
        ctx.moveTo(b.rightX, y0);
        ctx.lineTo(b.rightX, y1);
        ctx.stroke();
      }

      // Detected front/stop horizontal tape line (shows tilt angle)
      if (b.barLeftPt && b.barRightPt) {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(b.barLeftPt.x, b.barLeftPt.y);
        ctx.lineTo(b.barRightPt.x, b.barRightPt.y);
        ctx.stroke();
      } else if (b.barY !== null) {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(x0, b.barY);
        ctx.lineTo(x1, b.barY);
        ctx.stroke();
      }

      // Box midpoint line
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(b.boxCenterX, y0 + 10);
      ctx.lineTo(b.boxCenterX, y1 - 10);
      ctx.stroke();
    }

    ctx.restore();
  }
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}
