/**
 * ParkPilot (CV-FP) — Hierarchical AI + Line + ArUco Decision-Making Engine
 *
 * Decision Hierarchy ("Scan & Go -> ArUco 5 cm Front Guide -> Black Tape Line Main Fit"):
 *   1. BLACK TAPE LINE (MAIN DECISION MAKER):
 *      Once the floor tape bay is detected, the tape borders & front bar govern
 *      lateral centering and heading tilt so the robot fits squarely inside the bay.
 *   2. ARUCO MARKER (GUIDE + 5 cm FRONT STOP):
 *      Guides initial approach when far away and measures exact distance to stop
 *      5 cm in front of the ArUco marker.
 *   3. AI 9-ZONE MODEL (MobileNetV3-Small):
 *      Classifies {far, moderate, near} x {left, mid, right} so as soon as the
 *      camera scans the bay, the robot knows where to go even at oblique angles
 *      or when ArUco/tape momentarily drops.
 *
 * Steering sign convention (matches firmware/common/kenny_protocol.h):
 *   L = v - w, R = v + w
 *   +w => CCW (Turn Left)
 *   -w => CW  (Turn Right)
 */

export const AI_PROFILES = {
  forgiving: {
    id: 'forgiving',
    label: 'Quick',
    confThreshold: 0.55,
    holdFrames: 4,
    speedScale: 1.15,
    maxLostFrames: 12,
    distTolCm: 4.0,
    latTol: 0.16,
    angTolDeg: 10.0,
  },
  balanced: {
    id: 'balanced',
    label: 'Balanced',
    confThreshold: 0.65,
    holdFrames: 6,
    speedScale: 1.0,
    maxLostFrames: 10,
    distTolCm: 2.5,
    latTol: 0.10,
    angTolDeg: 6.0,
  },
  strict: {
    id: 'strict',
    label: 'Precise',
    confThreshold: 0.75,
    holdFrames: 8,
    speedScale: 0.82,
    maxLostFrames: 8,
    distTolCm: 1.5,
    latTol: 0.06,
    angTolDeg: 4.0,
  },
};

export const ZONE_DECISION_TABLE = {
  far_left: {
    zone: 'far_left',
    distance: 'Far',
    lateral: 'Left',
    fsmStage: 'APPROACH_ARUCO',
    direction: 'forward-left',
    command: 'Steer Left & Approach',
    shortCmd: 'Forward-Left',
    baseV: 0.42,
    baseW: 0.32,
    reason: 'Bay scanned far-left — arc left while approaching.',
  },
  far_mid: {
    zone: 'far_mid',
    distance: 'Far',
    lateral: 'Center',
    fsmStage: 'APPROACH_ARUCO',
    direction: 'forward',
    command: 'Drive Straight Ahead',
    shortCmd: 'Forward',
    baseV: 0.55,
    baseW: 0.0,
    reason: 'Bay scanned centered at far range — drive straight forward.',
  },
  far_right: {
    zone: 'far_right',
    distance: 'Far',
    lateral: 'Right',
    fsmStage: 'APPROACH_ARUCO',
    direction: 'forward-right',
    command: 'Steer Right & Approach',
    shortCmd: 'Forward-Right',
    baseV: 0.42,
    baseW: -0.32,
    reason: 'Bay scanned far-right — arc right while approaching.',
  },
  moderate_left: {
    zone: 'moderate_left',
    distance: 'Moderate',
    lateral: 'Left',
    fsmStage: 'ALIGN_TAPE',
    direction: 'align-left',
    command: 'Align Left into Lane',
    shortCmd: 'Align Left',
    baseV: 0.28,
    baseW: 0.24,
    reason: 'Mid-range bay is left — slow down and steer left to line up.',
  },
  moderate_mid: {
    zone: 'moderate_mid',
    distance: 'Moderate',
    lateral: 'Center',
    fsmStage: 'ALIGN_TAPE',
    direction: 'forward-slow',
    command: 'Hold Center & Creep Forward',
    shortCmd: 'Creep Forward',
    baseV: 0.34,
    baseW: 0.0,
    reason: 'Centered at mid-range — creep forward toward 5 cm ArUco stop.',
  },
  moderate_right: {
    zone: 'moderate_right',
    distance: 'Moderate',
    lateral: 'Right',
    fsmStage: 'ALIGN_TAPE',
    direction: 'align-right',
    command: 'Align Right into Lane',
    shortCmd: 'Align Right',
    baseV: 0.28,
    baseW: -0.24,
    reason: 'Mid-range bay is right — slow down and steer right to line up.',
  },
  near_left: {
    zone: 'near_left',
    distance: 'Near',
    lateral: 'Left',
    fsmStage: 'FINAL_PARK',
    direction: 'micro-left',
    command: 'Micro-Steer Left to Fit',
    shortCmd: 'Nudge Left',
    baseV: 0.16,
    baseW: 0.18,
    reason: 'Close to bay, shifted left — nudge left to fit inside lines.',
  },
  near_mid: {
    zone: 'near_mid',
    distance: 'Near',
    lateral: 'Center',
    fsmStage: 'PARKED',
    direction: 'stop',
    command: 'Stop — Parked in Bay',
    shortCmd: 'Park / Stop',
    baseV: 0.0,
    baseW: 0.0,
    reason: 'Centered at near range (5 cm front target) — hold and disarm.',
  },
  near_right: {
    zone: 'near_right',
    distance: 'Near',
    lateral: 'Right',
    fsmStage: 'FINAL_PARK',
    direction: 'micro-right',
    command: 'Micro-Steer Right to Fit',
    shortCmd: 'Nudge Right',
    baseV: 0.16,
    baseW: -0.18,
    reason: 'Close to bay, shifted right — nudge right to fit inside lines.',
  },
};

export function mixDifferentialPwm(v, w, maxPwm = 140) {
  const cap = Math.max(60, Math.min(255, Math.round(maxPwm)));
  let left = v - w;
  let right = v + w;
  const peak = Math.max(Math.abs(left), Math.abs(right));
  if (peak > 1.0) {
    left /= peak;
    right /= peak;
  }
  return {
    leftPwm: Math.max(-cap, Math.min(cap, Math.round(left * cap))),
    rightPwm: Math.max(-cap, Math.min(cap, Math.round(right * cap))),
  };
}

function deadband(val, eps = 0.06) {
  return Math.abs(val) < eps ? 0 : val;
}

function clamp(val, lo, hi) {
  return Math.max(lo, Math.min(hi, val));
}

function pickDirection(v, w, parked, lowConf) {
  if (lowConf) return 'halt';
  if (parked || (v === 0 && w === 0)) return 'stop';
  if (Math.abs(w) >= 0.10) {
    if (v <= 0.12) return w > 0 ? 'micro-left' : 'micro-right';
    return w > 0 ? 'align-left' : 'align-right';
  }
  return v >= 0.36 ? 'forward' : 'forward-slow';
}

export class ZoneDecisionEngine {
  constructor() {
    this.reset();
  }

  reset() {
    this.active = false;
    this.state = 'IDLE';
    this.holdCount = 0;
    this.lowConfFrames = 0;
    this.emaScores = null;
    this.lastDecision = null;
  }

  start() {
    this.reset();
    this.active = true;
    this.state = 'APPROACH_ARUCO';
  }

  stop() {
    this.active = false;
    if (this.state !== 'PARKED') {
      this.state = 'IDLE';
    }
  }

  /**
   * Fuse:
   *  - tape (Black Tape Line — MAIN decision maker for bay fitting)
   *  - aruco (ArUco Marker — GUIDE + 5 cm front stop distance)
   *  - prediction (MobileNetV3-Small 9-zone classifier — scan & go spatial context)
   */
  decide(prediction, options = {}) {
    const profile = AI_PROFILES[options.profile] || AI_PROFILES.balanced;
    const confThreshold = Number.isFinite(options.confThreshold)
      ? options.confThreshold
      : profile.confThreshold;
    const targetDistCm = Math.max(3, Number(options.targetDistCm) || 5);
    const maxPwm = Number(options.maxPwm) || 140;
    const smoothAlpha = Number.isFinite(options.smoothAlpha) ? options.smoothAlpha : 0.45;
    const aruco = options.aruco || null;
    const tape = options.tape || null;

    // Temporal EMA smoothing on 9-zone probabilities
    const smoothed = {};
    if (!this.emaScores) {
      for (const [k, p] of Object.entries(prediction.scores)) smoothed[k] = p;
    } else {
      for (const [k, p] of Object.entries(prediction.scores)) {
        smoothed[k] = smoothAlpha * p + (1 - smoothAlpha) * (this.emaScores[k] ?? p);
      }
    }
    this.emaScores = smoothed;

    let bestZone = prediction.zone;
    let bestConf = -1;
    for (const [k, p] of Object.entries(smoothed)) {
      if (p > bestConf) {
        bestConf = p;
        bestZone = k;
      }
    }

    const hasTape = Boolean(tape && tape.detected);
    const hasAruco = Boolean(aruco && aruco.detected);
    const aiValid = bestConf >= confThreshold;
    const rule = ZONE_DECISION_TABLE[bestZone];

    // If NONE of Line, ArUco, or AI passes confidence -> Safe Halt
    if (!hasTape && !hasAruco && !aiValid) {
      this.holdCount = 0;
      this.lowConfFrames += 1;
      const fsmState = this.lowConfFrames > profile.maxLostFrames ? 'SEARCH_ARUCO' : 'LOST_TARGET';
      if (this.active) this.state = fsmState;

      const decision = {
        authority: 'SAFE_HALT',
        authorityLabel: 'Safe Halt (No Visual Lock)',
        zone: bestZone,
        confidence: bestConf,
        confThreshold,
        lowConfidence: true,
        safeHalt: true,
        parked: false,
        fitsInBay: false,
        arucoDistCm: null,
        targetDistCm,
        tapeLatErr: null,
        tapeAngleDeg: null,
        holdCount: 0,
        holdTarget: profile.holdFrames,
        fsmStage: fsmState,
        direction: 'halt',
        command: 'Safe Halt — Scanning for Bay',
        shortCmd: 'Safe Halt',
        v: 0,
        w: 0,
        ...mixDifferentialPwm(0, 0, maxPwm),
        reason: `No tape line or ArUco lock and AI confidence ${(bestConf * 100).toFixed(1)}% < ${(confThreshold * 100).toFixed(0)}% — halting safely.`,
        smoothedScores: smoothed,
        latencyMs: prediction.latencyMs,
      };
      this.lastDecision = decision;
      return decision;
    }

    this.lowConfFrames = 0;

    let authority = 'AI_ZONE';
    let authorityLabel = 'AI 9-Zone Scan';
    let v = 0;
    let w = 0;
    let fsmStage = rule.fsmStage;
    let command = rule.command;
    let shortCmd = rule.shortCmd;
    let reason = rule.reason;
    let fitsInBay = false;
    let parked = false;

    const arucoDistCm = hasAruco ? aruco.distanceCm : null;
    const arucoDistErr = hasAruco ? aruco.distanceCm - targetDistCm : null;
    const atFrontStop = hasAruco
      ? Math.abs(arucoDistErr) <= profile.distTolCm
      : bestZone === 'near_mid';

    if (hasTape) {
      // ================================================================
      // 1. BLACK TAPE LINE = MAIN DECISION MAKER (Fit squarely in bay!)
      // ================================================================
      authority = 'LINE_MAIN';
      authorityLabel = hasAruco ? 'LINE MAIN + ArUco 5cm Guide' : 'LINE MAIN (Bay Fit)';

      const latErr = tape.lateralError; // + = bay center is right of robot -> turn right (-w)
      const angErrDeg = tape.angleErrorDeg;
      const latOk = Math.abs(latErr) <= profile.latTol;
      const angOk = Math.abs(angErrDeg) <= profile.angTolDeg;
      fitsInBay = latOk && angOk;

      // 90% tape line steering + 10% ArUco guide (when ArUco visible)
      const guideBear = hasAruco ? aruco.bearingError : 0;
      const combinedLat = hasAruco ? 0.90 * latErr + 0.10 * guideBear : latErr;
      const angNorm = clamp(angErrDeg / 25, -1, 1);

      if (fitsInBay && atFrontStop) {
        this.holdCount += 1;
        v = 0;
        w = 0;
        if (this.active && this.holdCount >= profile.holdFrames) {
          parked = true;
          fsmStage = 'PARKED';
          this.state = 'PARKED';
          this.active = false;
          command = 'Parked — Fits Inside Bay';
          shortCmd = 'Parked';
          reason = `Fits squarely inside tape lines (lat ${(latErr * 100).toFixed(0)}%, tilt ${angErrDeg.toFixed(1)}°) at ${hasAruco ? arucoDistCm.toFixed(1) + ' cm' : 'near'} front stop.`;
        } else {
          fsmStage = 'FINAL_PARK';
          if (this.active) this.state = 'FINAL_PARK';
          command = `Hold Inside Bay (${Math.min(this.holdCount, profile.holdFrames)}/${profile.holdFrames})`;
          shortCmd = 'Holding Park';
          reason = `Line fit locked (lat ${(latErr * 100).toFixed(0)}%, tilt ${angErrDeg.toFixed(1)}°) & front stop reached — holding to confirm park.`;
        }
      } else {
        this.holdCount = Math.max(0, this.holdCount - 1);
        w = clamp(-(1.30 * combinedLat + 0.58 * angNorm) * profile.speedScale, -0.55, 0.55);

        if (fitsInBay) {
          // Fits inside lines -> creep smoothly to 5 cm ArUco front stop
          const rawV = hasAruco
            ? clamp(arucoDistErr / 20, -0.35, 0.75) * 0.36
            : rule.baseV * 0.85;
          v = clamp(rawV * profile.speedScale, -0.35, 0.55);
          fsmStage = hasAruco && Math.abs(arucoDistErr) <= profile.distTolCm * 2.5 ? 'FINAL_PARK' : 'ALIGN_TAPE';
          command = v < 0 ? 'Ease Back to 5 cm Front' : 'Fits Lines — Creep to 5 cm Front';
          shortCmd = v < 0 ? 'Ease Back' : 'Creep Straight';
          reason = `Centered inside tape lines (lat ${(latErr * 100).toFixed(0)}%, tilt ${angErrDeg.toFixed(1)}°). Using ArUco guide to stop ${targetDistCm} cm in front${hasAruco ? ` (now ${arucoDistCm.toFixed(1)} cm)` : ''}.`;
        } else {
          // Not yet squarely inside lines -> prioritize line alignment before going deeper!
          const distForwardOk = hasAruco ? arucoDistErr > profile.distTolCm * 2.0 : bestZone.startsWith('far') || bestZone.startsWith('moderate');
          v = distForwardOk ? 0.14 * profile.speedScale : 0.0;
          fsmStage = 'ALIGN_TAPE';
          command = w > 0 ? 'Line Main: Steer Left to Fit Bay' : 'Line Main: Steer Right to Fit Bay';
          shortCmd = w > 0 ? 'Fit Left' : 'Fit Right';
          reason = `Black tape line is main decision maker: bay offset ${(latErr * 100).toFixed(0)}%, tilt ${angErrDeg.toFixed(1)}° — squaring up so robot fits cleanly inside lines.`;
        }
        if (this.active) this.state = fsmStage;
      }
    } else if (hasAruco) {
      // ================================================================
      // 2. ARUCO MARKER = GUIDE (Approach until black tape enters view)
      // ================================================================
      authority = 'ARUCO_GUIDE';
      authorityLabel = 'ArUco Guide → 5 cm Front';

      const bear = aruco.bearingError;
      if (atFrontStop && Math.abs(bear) <= profile.latTol * 1.3) {
        this.holdCount += 1;
        v = 0;
        w = 0;
        if (this.active && this.holdCount >= profile.holdFrames) {
          parked = true;
          fsmStage = 'PARKED';
          this.state = 'PARKED';
          this.active = false;
          command = `Parked ${targetDistCm} cm from ArUco`;
          shortCmd = 'Parked';
        } else {
          fsmStage = 'FINAL_PARK';
          command = `Hold ${targetDistCm} cm Front (${Math.min(this.holdCount, profile.holdFrames)}/${profile.holdFrames})`;
          shortCmd = 'Holding Park';
        }
        reason = `ArUco guide at ${arucoDistCm.toFixed(1)} cm (target ${targetDistCm} cm front). Waiting for tape lock / hold frames.`;
      } else {
        this.holdCount = 0;
        // Blend ArUco guide bearing (80%) with AI zone hint (20%) if AI is confident
        const aiBiasW = aiValid ? rule.baseW * 0.20 : 0;
        w = clamp((-1.25 * bear * 0.80 + aiBiasW) * profile.speedScale, -0.65, 0.65);
        const turnPenalty = Math.max(0.25, 1 - Math.abs(bear) * 1.1);
        v = clamp((arucoDistErr / 40) * 0.50 * turnPenalty * profile.speedScale, -0.30, 0.60);
        fsmStage = 'APPROACH_ARUCO';
        if (this.active) this.state = fsmStage;
        command =
          Math.abs(w) >= 0.10
            ? (w > 0 ? 'ArUco Guide: Go Left Toward Bay' : 'ArUco Guide: Go Right Toward Bay')
            : `ArUco Guide: Drive to ${targetDistCm} cm Front`;
        shortCmd = Math.abs(w) >= 0.10 ? (w > 0 ? 'Guide Left' : 'Guide Right') : 'Guide Forward';
        reason = `Scanned ArUco ID ${aruco.id} at ${arucoDistCm.toFixed(1)} cm -> going toward ${targetDistCm} cm front until floor tape lines lock.`;
      }
    } else {
      // ================================================================
      // 3. AI 9-ZONE MODEL (Scan & Go when ArUco/tape not decoded yet)
      // ================================================================
      authority = 'AI_ZONE';
      authorityLabel = 'AI 9-Zone Scan & Go';

      if (bestZone === 'near_mid') {
        this.holdCount += 1;
        v = 0;
        w = 0;
        if (this.active && this.holdCount >= profile.holdFrames) {
          parked = true;
          fsmStage = 'PARKED';
          this.state = 'PARKED';
          this.active = false;
          command = 'Parked & Disarmed';
          shortCmd = 'Parked';
        } else {
          fsmStage = 'FINAL_PARK';
          if (this.active) this.state = 'FINAL_PARK';
        }
      } else {
        this.holdCount = 0;
        v = clamp(rule.baseV * profile.speedScale, -1, 1);
        w = clamp(rule.baseW * profile.speedScale, -1, 1);
        if (this.active) this.state = rule.fsmStage;
      }
      const holdNote = bestZone === 'near_mid' ? ` (hold ${Math.min(this.holdCount, profile.holdFrames)}/${profile.holdFrames})` : '';
      reason = rule.reason + holdNote;
    }

    // Apply ParkPilot motor deadband (0.06)
    v = parked ? 0 : deadband(v);
    w = parked ? 0 : deadband(w);
    const pwm = mixDifferentialPwm(v, w, maxPwm);
    const direction = pickDirection(v, w, parked, false);

    const decision = {
      authority,
      authorityLabel,
      zone: bestZone,
      confidence: bestConf,
      confThreshold,
      lowConfidence: false,
      safeHalt: false,
      parked,
      fitsInBay,
      arucoDistCm,
      targetDistCm,
      tapeLatErr: hasTape ? tape.lateralError : null,
      tapeAngleDeg: hasTape ? tape.angleErrorDeg : null,
      holdCount: this.holdCount,
      holdTarget: profile.holdFrames,
      fsmStage,
      direction,
      command,
      shortCmd,
      v: Number(v.toFixed(3)),
      w: Number(w.toFixed(3)),
      ...pwm,
      reason,
      smoothedScores: smoothed,
      latencyMs: prediction.latencyMs,
    };

    this.lastDecision = decision;
    return decision;
  }
}
