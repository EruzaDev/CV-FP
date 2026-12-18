/**
 * Autonomous Parking Finite State Machine (FSM)
 *
 * Workflow:
 *  1. SEARCH_ARUCO   -> rotate slowly until target ArUco marker locks.
 *  2. APPROACH_ARUCO -> steer toward the configured ArUco approach direction
 *                       and drive forward based on ArUco distance until reaching handoff zone.
 *  3. ALIGN_TAPE     -> fuse ArUco distance with black electrical tape lateral & heading alignment
 *                       to square up inside the tape parking box.
 *  4. FINAL_PARK     -> slow creep until distance, lateral offset, and tape angle all satisfy
 *                       the chosen Model Performance Fit profile for `holdFrames` consecutive frames.
 *  5. PARKED         -> stop & disarm safely, report final parking accuracy score.
 */

export const PERFORMANCE_PROFILES = {
  strict: {
    name: 'Strict / High Precision',
    distTolCm: 2.5,
    latTol: 0.06,
    angTolDeg: 4.0,
    holdFrames: 8,
    approachSpeed: 0.45,
    creepSpeed: 0.24,
    searchSpeed: 0.30,
  },
  balanced: {
    name: 'Balanced',
    distTolCm: 4.5,
    latTol: 0.10,
    angTolDeg: 6.0,
    holdFrames: 6,
    approachSpeed: 0.55,
    creepSpeed: 0.30,
    searchSpeed: 0.34,
  },
  forgiving: {
    name: 'Forgiving / Fast Park',
    distTolCm: 8.0,
    latTol: 0.16,
    angTolDeg: 10.0,
    holdFrames: 4,
    approachSpeed: 0.65,
    creepSpeed: 0.36,
    searchSpeed: 0.38,
  },
};

export class ParkingController {
  constructor() {
    this.reset();
  }

  reset() {
    this.state = 'IDLE';
    this.active = false;
    this.lockCount = 0;
    this.holdCount = 0;
    this.lostFrames = 0;
    this.searchDir = 1; // +1 = CCW (left), -1 = CW (right)
    this.lastScore = 0;
    this.lastReason = 'Idle';
  }

  start() {
    this.reset();
    this.active = true;
    this.state = 'SEARCH_ARUCO';
    this.lastReason = 'Searching for target ArUco marker';
  }

  stop(reason = 'Stopped by operator') {
    this.active = false;
    this.state = 'IDLE';
    this.lastReason = reason;
  }

  /**
   * Step the FSM on a new CV frame.
   * @returns {{ state: string, v: number, w: number, score: number, parked: boolean, reason: string }}
   */
  step(aruco, tape, cfg) {
    if (!this.active) {
      return { state: this.state, v: 0, w: 0, score: this.lastScore, parked: this.state === 'PARKED', reason: this.lastReason };
    }

    const profile = PERFORMANCE_PROFILES[cfg.perfProfile] || PERFORMANCE_PROFILES.balanced;
    const targetDistCm = Math.max(3, Number(cfg.targetDistCm) || 5);
    const distTolCm = Number(cfg.distTolCm) || profile.distTolCm;
    const latTol = Number(cfg.latTol) || profile.latTol;
    const angTolDeg = Number(cfg.angTolDeg) || profile.angTolDeg;
    const creepSpeed = Number(cfg.creepSpeed) || profile.creepSpeed;
    const approachSpeed = profile.approachSpeed;
    const holdFrames = profile.holdFrames;

    // Handoff zone: enter tape-first alignment as soon as black tape is seen or within targetDist + 35cm
    const handoffDistCm = targetDistCm + 35;

    const hasAruco = Boolean(aruco && aruco.detected);
    const hasTape = Boolean(tape && tape.detected);

    // Remember last known marker side to guide search direction if lost
    if (hasAruco) {
      this.searchDir = aruco.bearingError >= 0 ? -1 : 1;
      this.lostFrames = 0;
    } else if (hasTape && (this.state === 'ALIGN_TAPE' || this.state === 'FINAL_PARK')) {
      this.lostFrames = 0;
    } else {
      this.lostFrames++;
    }

    // Compute live parking quality score (0..100%)
    const score = computeParkingScore(aruco, tape, targetDistCm, distTolCm, latTol, angTolDeg);
    this.lastScore = score;

    let v = 0;
    let w = 0;

    if (this.state === 'SEARCH_ARUCO') {
      if (hasAruco || hasTape) {
        this.lockCount++;
        v = 0;
        w = 0;
        this.lastReason = hasTape
          ? `Locking tape bay (${this.lockCount}/2)`
          : `Locking ArUco guide ID ${aruco.id} (${this.lockCount}/2)`;
        if (this.lockCount >= 2) {
          this.state = hasTape ? 'ALIGN_TAPE' : 'APPROACH_ARUCO';
          this.lastReason = hasTape
            ? 'Tape line detected — aligning to fit bay'
            : `Following ArUco guide ID ${aruco.id} toward ${targetDistCm} cm front`;
        }
      } else {
        this.lockCount = 0;
        v = 0;
        w = this.searchDir * profile.searchSpeed;
        this.lastReason = 'Scanning for target ArUco marker';
      }
    } else if (this.state === 'APPROACH_ARUCO') {
      if (!hasAruco) {
        if (this.lostFrames > 12) {
          this.state = 'LOST_TARGET';
          this.lastReason = 'Lost ArUco during approach';
        }
      } else {
        const distErr = aruco.distanceCm - targetDistCm;
        // Positive bearingError = marker on right -> turn right (negative w)
        w = clamp(-1.35 * aruco.bearingError, -0.75, 0.75);
        const turnPenalty = Math.max(0.25, 1.0 - Math.abs(aruco.bearingError) * 1.1);
        const speedMag = clamp(distErr / 50, -0.35, 1.0) * approachSpeed * turnPenalty;
        v = Math.abs(distErr) < distTolCm ? 0 : speedMag;
        this.lastReason = `ArUco guide ${aruco.distanceCm.toFixed(1)} cm -> ${targetDistCm} cm front`;

        if (hasTape || aruco.distanceCm <= handoffDistCm) {
          this.state = 'ALIGN_TAPE';
          this.lastReason = hasTape
            ? 'Black tape detected — line is now main decision maker'
            : 'Entering black-tape alignment zone';
        }
      }
    } else if (this.state === 'ALIGN_TAPE') {
      if (!hasAruco && !hasTape) {
        if (this.lostFrames > 10) {
          this.state = 'LOST_TARGET';
          this.lastReason = 'Lost both ArUco and black tape';
        }
      } else {
        // Line is the MAIN decision maker; ArUco acts only as a gentle guide + 5 cm front distance ruler
        const latErr = hasTape ? tape.lateralError : (hasAruco ? aruco.bearingError : 0);
        const angErrNorm = hasTape ? clamp(tape.angleErrorDeg / 25, -1, 1) : 0;
        const arucoBear = hasAruco ? aruco.bearingError : 0;

        const hasBothBorders = hasTape && tape.leftX !== null && tape.rightX !== null;
        const tapeWeight = hasTape ? (hasBothBorders ? 0.92 : clamp(tape.confidence + 0.25, 0.70, 0.90)) : 0;
        const combinedLat = tapeWeight * latErr + (1 - tapeWeight) * arucoBear;
        w = clamp(-(1.3 * combinedLat + 0.60 * angErrNorm), -0.55, 0.55);

        const distErr = hasAruco ? (aruco.distanceCm - targetDistCm) : (0.76 - (tape?.frontBarY || 0)) * 24;
        const alignedEnough = Math.abs(combinedLat) <= latTol * 1.5 && (!hasTape || Math.abs(tape.angleErrorDeg) <= angTolDeg * 1.5);

        if (alignedEnough) {
          v = clamp(distErr / 22, -0.45, 0.85) * creepSpeed;
          if (Math.abs(distErr) <= distTolCm * 2.2) {
            this.state = 'FINAL_PARK';
            this.holdCount = 0;
            this.lastReason = `Final fit inside tape lines (ArUco ${targetDistCm} cm front)`;
          } else {
            this.lastReason = `Line-first fit (lat ${(combinedLat * 100).toFixed(0)}%, ang ${hasTape ? tape.angleErrorDeg.toFixed(1) : '--'}°, ${hasAruco ? aruco.distanceCm.toFixed(0) + 'cm' : 'tape'})`;
          }
        } else {
          // Prioritize fitting squarely inside the tape lines before creeping to 5 cm front
          v = distErr > distTolCm * 2.5 ? creepSpeed * 0.25 : 0;
          this.lastReason = `Squaring to fit black tape (lat ${(combinedLat * 100).toFixed(0)}%, ang ${hasTape ? tape.angleErrorDeg.toFixed(1) : '--'}°)`;
        }
      }
    } else if (this.state === 'FINAL_PARK') {
      if (!hasAruco && !hasTape) {
        if (this.lostFrames > 8) {
          this.state = 'LOST_TARGET';
          this.lastReason = 'Lost visual reference during final park';
        }
      } else {
        const distErr = hasAruco ? (aruco.distanceCm - targetDistCm) : (0.72 - (tape?.frontBarY || 0)) * 20;
        const latErr = hasTape ? tape.lateralError : (hasAruco ? aruco.bearingError : 0);
        const angErrDeg = hasTape ? tape.angleErrorDeg : 0;

        const distOk = Math.abs(distErr) <= distTolCm;
        const latOk = Math.abs(latErr) <= latTol;
        const angOk = !hasTape || Math.abs(angErrDeg) <= angTolDeg;

        if (distOk && latOk && angOk) {
          this.holdCount++;
          v = 0;
          w = 0;
          this.lastReason = `Perfect park hold (${this.holdCount}/${holdFrames}) | Score ${score}%`;
          if (this.holdCount >= holdFrames) {
            this.state = 'PARKED';
            this.active = false;
            this.lastReason = `PARKED! Accuracy ${score}% (dist err ${distErr.toFixed(1)} cm)`;
            return { state: this.state, v: 0, w: 0, score, parked: true, reason: this.lastReason };
          }
        } else {
          this.holdCount = Math.max(0, this.holdCount - 1);
          // Micro-corrections
          w = latOk && angOk ? 0 : clamp(-(1.05 * latErr + 0.45 * clamp(angErrDeg / 20, -1, 1)), -0.45, 0.45);
          v = distOk ? 0 : clamp(distErr / 14, -0.7, 0.7) * creepSpeed;
          this.lastReason = `Fine park: dErr ${distErr.toFixed(1)}cm, lat ${(latErr * 100).toFixed(0)}%, ang ${angErrDeg.toFixed(1)}°`;
        }
      }
    } else if (this.state === 'LOST_TARGET') {
      v = 0;
      w = 0;
      if (hasAruco) {
        this.state = 'APPROACH_ARUCO';
        this.lostFrames = 0;
        this.lastReason = `Re-acquired ArUco ID ${aruco.id}`;
      } else if (this.lostFrames > 25) {
        this.state = 'SEARCH_ARUCO';
        this.lockCount = 0;
        this.lastReason = 'Re-entering search mode';
      }
    }

    // Apply deadband so tiny errors don't buzz motors
    if (Math.abs(v) < 0.06) v = 0;
    if (Math.abs(w) < 0.06) w = 0;

    return {
      state: this.state,
      v: clamp(v, -1, 1),
      w: clamp(w, -1, 1),
      score,
      parked: false,
      reason: this.lastReason,
    };
  }
}

function computeParkingScore(aruco, tape, targetDistCm, distTolCm, latTol, angTolDeg) {
  let parts = 0;
  let total = 0;

  if (aruco && aruco.detected) {
    const dErr = Math.abs(aruco.distanceCm - targetDistCm);
    const dScore = clamp(1 - dErr / Math.max(distTolCm * 4, 10), 0, 1);
    total += dScore * 45;
    parts += 45;

    if (!tape || !tape.detected) {
      const bScore = clamp(1 - Math.abs(aruco.bearingError) / Math.max(latTol * 3, 0.25), 0, 1);
      total += bScore * 55;
      parts += 55;
    }
  }

  if (tape && tape.detected) {
    const lScore = clamp(1 - Math.abs(tape.lateralError) / Math.max(latTol * 3, 0.2), 0, 1);
    const aScore = clamp(1 - Math.abs(tape.angleErrorDeg) / Math.max(angTolDeg * 3, 15), 0, 1);
    total += lScore * 35 + aScore * 20;
    parts += 55;
  }

  if (parts === 0) return 0;
  return Math.round((total / parts) * 100);
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}
