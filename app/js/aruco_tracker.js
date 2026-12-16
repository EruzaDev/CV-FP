/**
 * Offline ArUco tracker built on vendored js-aruco2 (window.AR).
 * Computes marker center, pinhole distance (cm), bearing error,
 * perspective yaw/skew, and applies the configured ArUco approach direction.
 */
export class ArucoTracker {
  constructor() {
    this.detector = null;
    this.dictKey = '';
    this.configure(4, 50);
  }

  configure(bits = 4, count = 50) {
    const key = `${bits},${count}`;
    if (key === this.dictKey && this.detector) return;
    const AR = window.AR;
    if (!AR || !AR.DICTIONARIES) {
      throw new Error('Vendored js-aruco2 library not loaded');
    }
    const source = AR.DICTIONARIES[`ARUCO_${bits}X${bits}_1000`];
    if (!source) {
      throw new Error(`Unsupported ArUco dictionary: ${bits}x${bits}`);
    }
    AR.DICTIONARIES.CVFP_ACTIVE = {
      nBits: source.nBits,
      tau: 1,
      codeList: source.codeList.slice(0, count),
    };
    this.detector = new AR.Detector({
      dictionaryName: 'CVFP_ACTIVE',
      maxHammingDistance: 1,
    });
    this.dictKey = key;
  }

  /**
   * Detect target ArUco marker in ImageData and compute guidance metrics.
   * @param {ImageData} imageData
   * @param {object} cfg
   */
  detect(imageData, cfg) {
    if (!this.detector) return { detected: false, allMarkers: [] };

    const markers = this.detector.detect(imageData) || [];
    const width = imageData.width;
    const height = imageData.height;

    const targetId = Number(cfg.targetMarkerId);
    let chosen = null;
    let bestArea = -1;

    for (const m of markers) {
      if (targetId >= 0 && m.id !== targetId) continue;
      const area = polygonArea(m.corners);
      if (area > bestArea) {
        bestArea = area;
        chosen = m;
      }
    }

    if (!chosen) {
      return { detected: false, allMarkers: markers };
    }

    const [a, b, c, d] = chosen.corners;
    const center = intersectDiagonals(a, b, c, d);

    const topEdge = dist(a, b);
    const rightEdge = dist(b, c);
    const bottomEdge = dist(c, d);
    const leftEdge = dist(d, a);
    const sidePx = Math.max(1, (topEdge + rightEdge + bottomEdge + leftEdge) / 4);

    // Pinhole camera distance estimate: Z = (RealSize * FocalPx) / ApparentSizePx
    const markerSizeCm = Math.max(1, Number(cfg.markerSizeCm) || 10);
    const focalPx = Math.max(100, Number(cfg.focalPx) || 580);
    const distanceCm = (markerSizeCm * focalPx) / sidePx;

    // Raw horizontal center offset normalized to [-1, +1]
    // Negative = marker is to the left of image center; Positive = marker is to the right.
    const rawOffsetX = (center.x - width * 0.5) / (width * 0.5);
    const rawOffsetY = (center.y - height * 0.5) / (height * 0.5);

    // Perspective yaw proxy: >0 when left edge looks taller than right edge
    const maxLR = Math.max(leftEdge, rightEdge, 1);
    const perspectiveSkew = (leftEdge - rightEdge) / maxLR;

    // Direction setpoint relative to the ArUco marker
    let desiredImageOffsetX = 0;
    const dir = cfg.arucoDir || 'front';
    if (dir === 'left') {
      // To approach slightly left of the marker, keep marker slightly right of frame center
      desiredImageOffsetX = 0.22;
    } else if (dir === 'right') {
      // To approach slightly right of the marker, keep marker slightly left of frame center
      desiredImageOffsetX = -0.22;
    } else if (dir === 'custom') {
      desiredImageOffsetX = clamp(Number(cfg.customOffset) || 0, -0.45, 0.45);
    }

    // Steering error: positive means marker is to the RIGHT of desired aim -> robot turns right (-w)
    const bearingError = rawOffsetX - desiredImageOffsetX;

    return {
      detected: true,
      id: chosen.id,
      corners: chosen.corners,
      center,
      sidePx,
      distanceCm,
      rawOffsetX,
      rawOffsetY,
      desiredImageOffsetX,
      bearingError,
      perspectiveSkew,
      allMarkers: markers,
    };
  }

  /**
   * Draw ArUco overlays onto the display canvas.
   */
  drawOverlay(ctx, result, width, height) {
    if (!result) return;
    // Draw non-target markers faintly
    for (const m of result.allMarkers || []) {
      if (result.detected && m.id === result.id) continue;
      ctx.save();
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.55)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      m.corners.forEach((p, idx) => (idx ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
      ctx.closePath();
      ctx.stroke();
      ctx.restore();
    }

    if (!result.detected) return;

    ctx.save();
    // Target aim line for configured ArUco direction
    const aimX = width * 0.5 * (1 + result.desiredImageOffsetX);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(aimX, 0);
    ctx.lineTo(aimX, height * 0.55);
    ctx.stroke();
    ctx.setLineDash([]);

    // Marker outline
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 3;
    ctx.beginPath();
    result.corners.forEach((p, idx) => (idx ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
    ctx.closePath();
    ctx.stroke();

    // Corner 0 indicator (orientation reference)
    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.arc(result.corners[0].x, result.corners[0].y, 5, 0, Math.PI * 2);
    ctx.fill();

    // Center crosshair
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath();
    ctx.arc(result.center.x, result.center.y, 4, 0, Math.PI * 2);
    ctx.fill();

    // Label banner
    const label = `ID ${result.id} | ${result.distanceCm.toFixed(1)} cm`;
    ctx.font = 'bold 14px sans-serif';
    const tw = ctx.measureText(label).width;
    const lx = clamp(result.center.x - tw * 0.5, 6, width - tw - 14);
    const ly = clamp(result.corners[0].y - 14, 22, height - 10);
    ctx.fillStyle = 'rgba(9, 14, 20, 0.82)';
    ctx.fillRect(lx - 5, ly - 15, tw + 10, 20);
    ctx.fillStyle = '#bbf7d0';
    ctx.fillText(label, lx, ly);
    ctx.restore();
  }
}

function dist(p, q) {
  return Math.hypot(p.x - q.x, p.y - q.y);
}

function polygonArea(pts) {
  let area = 0;
  for (let i = 0; i < pts.length; i++) {
    const j = (i + 1) % pts.length;
    area += pts[i].x * pts[j].y - pts[j].x * pts[i].y;
  }
  return Math.abs(area) * 0.5;
}

function intersectDiagonals(a, b, c, d) {
  const ux = c.x - a.x;
  const uy = c.y - a.y;
  const vx = d.x - b.x;
  const vy = d.y - b.y;
  const denom = ux * vy - uy * vx;
  if (Math.abs(denom) < 1e-4) {
    return {
      x: (a.x + b.x + c.x + d.x) * 0.25,
      y: (a.y + b.y + c.y + d.y) * 0.25,
    };
  }
  const t = ((b.x - a.x) * vy - (b.y - a.y) * vx) / denom;
  return { x: a.x + t * ux, y: a.y + t * uy };
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}
