import { ArucoTracker } from './aruco_tracker.js';
import { TapeDetector } from './tape_detector.js';
import { ParkingController, PERFORMANCE_PROFILES } from './parking_controller.js';
import { Esp32Client } from './esp32_client.js';

const $ = (id) => document.getElementById(id);

const video = $('cameraVideo');
const canvas = $('cvCanvas');
const ctx = canvas.getContext('2d', { willReadFrequently: true });

const workCanvas = document.createElement('canvas');
workCanvas.width = 640;
workCanvas.height = 480;
const workCtx = workCanvas.getContext('2d', { willReadFrequently: true });

const tracker = new ArucoTracker();
const tapeDetector = new TapeDetector();
const controller = new ParkingController();
const esp = new Esp32Client();

let sourceMode = 'none'; // 'none' | 'camera' | 'sim'
let cameraStream = null;
let loopTimer = null;
let selectedDir = 'front';
let selectedFit = 'balanced';
let selectedMotorSide = 'both';
let manualCmd = { v: 0, w: 0, active: false };

const sim = {
  x: 18,
  z: 105,
  yaw: 0.24,
  lastStepMs: performance.now(),
  v: 0,
  w: 0,
};

const DIR_LABELS = {
  left: 'Left of marker',
  front: 'Center of marker',
  right: 'Right of marker',
};

const FIT_LABELS = {
  forgiving: 'Quick & forgiving',
  balanced: 'Balanced fit',
  strict: 'High precision',
};

const PHASE_LABELS = {
  IDLE: 'Ready',
  SEARCH_ARUCO: 'Finding Marker…',
  APPROACH_ARUCO: 'Approaching Bay',
  ALIGN_TAPE: 'Aligning to Tape',
  FINAL_PARK: 'Final Positioning',
  PARKED: 'Parked',
  LOST_TARGET: 'Re-acquiring…',
};

function setCaption(text) {
  $('statusCaption').textContent = text;
}

function getConfig() {
  const [bits, count] = $('arucoDict').value.split(',').map(Number);
  const profile = PERFORMANCE_PROFILES[selectedFit] || PERFORMANCE_PROFILES.balanced;
  return {
    bits,
    count,
    targetMarkerId: Number($('targetMarkerId').value),
    markerSizeCm: Number($('markerSizeCm').value),
    focalPx: Number($('focalPx').value),
    arucoDir: selectedDir,
    customOffset: 0,
    targetDistCm: Number($('targetDistCm').value),
    perfProfile: selectedFit,
    tapeThresh: Number($('tapeThresh').value),
    tapeMargin: 35,
    distTolCm: profile.distTolCm,
    latTol: profile.latTol,
    angTolDeg: profile.angTolDeg,
    creepSpeed: profile.creepSpeed,
  };
}

function syncEspConfig() {
  esp.configure($('espUrl').value.trim(), $('connMode').value);
}

function updateMainButton() {
  const btn = $('btnMainAction');
  const label = $('ctaLabel');
  const playIcon = $('ctaIconPlay');
  const stopIcon = $('ctaIconStop');

  if (controller.active) {
    btn.className = 'btn-cta stopping';
    label.textContent = 'Stop Parking';
    playIcon.classList.add('hidden');
    stopIcon.classList.remove('hidden');
  } else if (controller.state === 'PARKED') {
    btn.className = 'btn-cta parked';
    label.textContent = 'Park Again';
    playIcon.classList.remove('hidden');
    stopIcon.classList.add('hidden');
  } else {
    btn.className = 'btn-cta';
    label.textContent = 'Start Auto Park';
    playIcon.classList.remove('hidden');
    stopIcon.classList.add('hidden');
  }
}

function updateStepper(state) {
  const s1 = $('stepLocate');
  const s2 = $('stepAlign');
  const s3 = $('stepPark');
  [s1, s2, s3].forEach((el) => el.classList.remove('active', 'done'));

  if (state === 'SEARCH_ARUCO' || state === 'APPROACH_ARUCO' || state === 'LOST_TARGET') {
    s1.classList.add('active');
  } else if (state === 'ALIGN_TAPE' || state === 'FINAL_PARK') {
    s1.classList.add('done');
    s2.classList.add('active');
  } else if (state === 'PARKED') {
    s1.classList.add('done');
    s2.classList.add('done');
    s3.classList.add('done');
  }
}

async function pollConnection() {
  syncEspConfig();
  const chip = $('btnConnChip');
  const label = $('connLabel');
  if (esp.mode === 'mock') {
    chip.className = 'conn-chip demo';
    label.textContent = 'Demo';
    return;
  }
  try {
    const st = await esp.status();
    chip.className = 'conn-chip online';
    label.textContent = st.slave_online ? 'Connected' : '1 Side Only';
    if (!st.armed && esp.armed) {
      esp.armed = false;
      esp.lease = 0;
      if (controller.active) {
        controller.stop('Robot paused');
        updateMainButton();
        setCaption('Robot connection paused. Tap Start Auto Park to resume.');
      }
    }
  } catch {
    chip.className = 'conn-chip';
    label.textContent = 'Offline';
  }
}

async function stopAll(message = 'Parking stopped.') {
  controller.stop(message);
  manualCmd = { v: 0, w: 0, active: false };
  sim.v = 0;
  sim.w = 0;
  updateMainButton();
  updateStepper('IDLE');
  $('hudPhase').textContent = 'Ready';
  $('hudPhase').className = 'hud-pill';
  await esp.stop();
  setCaption(message);
}

function stopFeed() {
  if (loopTimer) {
    clearTimeout(loopTimer);
    loopTimer = null;
  }
  if (cameraStream) {
    cameraStream.getTracks().forEach((t) => t.stop());
    cameraStream = null;
  }
  video.srcObject = null;
  video.classList.remove('live');
  sourceMode = 'none';
  $('viewportEmpty').classList.remove('hidden');
  $('hudOverlay').classList.add('hidden');
  $('btnResetDemo').classList.add('hidden');
}

async function startCamera() {
  stopFeed();
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    setCaption('Camera unavailable here — tap Try Demo to preview parking.');
    return false;
  }
  try {
    cameraStream = await navigator.mediaDevices.getUserMedia({
      audio: false,
      video: {
        facingMode: { ideal: 'environment' },
        width: { ideal: 640, max: 640 },
        height: { ideal: 480, max: 480 },
        frameRate: { ideal: 30, max: 30 },
      },
    });
    video.srcObject = cameraStream;
    await video.play();
    video.classList.add('live');
    sourceMode = 'camera';
    $('viewportEmpty').classList.add('hidden');
    $('hudOverlay').classList.remove('hidden');
    setCaption('Camera ready. Tap Start Auto Park when aligned with the bay.');
    scheduleLoop();
    return true;
  } catch {
    setCaption('Camera permission denied. Allow camera access or tap Try Demo.');
    return false;
  }
}

function resetDemoPose() {
  sim.x = 18;
  sim.z = 105;
  sim.yaw = 0.24;
  sim.v = 0;
  sim.w = 0;
  sim.lastStepMs = performance.now();
  if (controller.state === 'PARKED') {
    controller.reset();
    updateMainButton();
    updateStepper('IDLE');
  }
}

function startDemo() {
  stopFeed();
  $('connMode').value = 'mock';
  syncEspConfig();
  pollConnection();
  resetDemoPose();
  sourceMode = 'sim';
  $('viewportEmpty').classList.add('hidden');
  $('hudOverlay').classList.remove('hidden');
  $('btnResetDemo').classList.remove('hidden');
  setCaption('Demo active. Tap Start Auto Park to watch autonomous parking.');
  scheduleLoop();
}

function renderSimulatorFrame(cfg) {
  const now = performance.now();
  const dt = Math.min(0.15, (now - sim.lastStepMs) / 1000);
  sim.lastStepMs = now;

  const linSpeedCmPerSec = 38;
  const angSpeedRadPerSec = 1.15;
  sim.yaw += sim.w * angSpeedRadPerSec * dt;
  const move = sim.v * linSpeedCmPerSec * dt;
  sim.x -= Math.sin(sim.yaw) * move;
  sim.z -= Math.cos(sim.yaw) * move;
  sim.z = Math.max(18, Math.min(180, sim.z));
  sim.x = Math.max(-75, Math.min(75, sim.x));

  const W = workCanvas.width;
  const H = workCanvas.height;
  const focal = cfg.focalPx || 580;

  workCtx.fillStyle = '#fce7f3';
  workCtx.fillRect(0, 0, W, H * 0.44);
  const floorGrad = workCtx.createLinearGradient(0, H * 0.44, 0, H);
  floorGrad.addColorStop(0, '#fdf2f8');
  floorGrad.addColorStop(1, '#ffffff');
  workCtx.fillStyle = floorGrad;
  workCtx.fillRect(0, H * 0.44, W, H * 0.56);

  const camHeight = 24;
  const pitch = 0.34;
  const cosP = Math.cos(pitch);
  const sinP = Math.sin(pitch);
  const cosY = Math.cos(sim.yaw);
  const sinY = Math.sin(sim.yaw);

  function projectWorld(wx, wy, wz) {
    const dx = wx - sim.x;
    const dz = sim.z - wz;
    const rx = dx * cosY - dz * sinY;
    const rz = dx * sinY + dz * cosY;
    const ry = camHeight - wy;
    const cy = ry * cosP - rz * sinP;
    const cz = ry * sinP + rz * cosP;
    if (cz <= 4) return null;
    return {
      x: W * 0.5 + (rx * focal) / cz,
      y: H * 0.5 + (cy * focal) / cz,
      cz,
    };
  }

  const tapePts = [
    [-20, 0, 5],
    [20, 0, 5],
    [20, 0, 45],
    [-20, 0, 45],
  ].map(([wx, wy, wz]) => projectWorld(wx, wy, wz));

  if (tapePts.every(Boolean)) {
    workCtx.save();
    workCtx.strokeStyle = '#0f172a';
    workCtx.lineWidth = Math.max(8, Math.min(20, 900 / sim.z));
    workCtx.lineJoin = 'miter';
    workCtx.beginPath();
    workCtx.moveTo(tapePts[0].x, tapePts[0].y);
    workCtx.lineTo(tapePts[1].x, tapePts[1].y);
    workCtx.lineTo(tapePts[2].x, tapePts[2].y);
    workCtx.lineTo(tapePts[3].x, tapePts[3].y);
    workCtx.closePath();
    workCtx.stroke();
    workCtx.restore();
  }

  const mSize = cfg.markerSizeCm || 10;
  const half = mSize * 0.5;
  const centerProj = projectWorld(0, 12 + half, 0);
  if (centerProj && centerProj.cz > 8) {
    const pxSize = (mSize * focal) / centerProj.cz;
    if (pxSize > 16 && pxSize < 420) {
      const markerId = Math.max(0, cfg.targetMarkerId >= 0 ? cfg.targetMarkerId : 0);
      drawRealAruco(workCtx, centerProj.x, centerProj.y, pxSize, cfg.bits, markerId);
    }
  }
}

function drawRealAruco(c, cx, cy, sizePx, bits, id) {
  const dict = tracker.detector?.dictionary;
  const code = dict?.codeList?.[id] || dict?.codeList?.[0];
  if (!code) return;

  const grid = bits + 2;
  const quiet = sizePx * 0.16;
  const x0 = cx - sizePx * 0.5;
  const y0 = cy - sizePx * 0.5;
  const cell = sizePx / grid;

  c.save();
  c.fillStyle = '#ffffff';
  c.fillRect(x0 - quiet, y0 - quiet, sizePx + quiet * 2, sizePx + quiet * 2);
  c.fillStyle = '#000000';
  c.fillRect(x0, y0, sizePx, sizePx);
  c.fillStyle = '#ffffff';
  for (let r = 0; r < bits; r++) {
    for (let col = 0; col < bits; col++) {
      if (code[r * bits + col] === '1') {
        c.fillRect(x0 + (col + 1) * cell, y0 + (r + 1) * cell, Math.ceil(cell), Math.ceil(cell));
      }
    }
  }
  c.restore();
}

/**
 * Clean, minimal consumer-grade camera guides (no cluttered debug masks).
 */
function drawCleanGuides(aruco, tape, W, H) {
  ctx.save();

  // Subtle center alignment ticks at bottom
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.45)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(W * 0.5, H - 22);
  ctx.lineTo(W * 0.5, H - 8);
  ctx.stroke();

  // Clean bay lane guide when black tape is locked
  if (tape && tape.detected && tape.bounds) {
    const { leftX, rightX, barLeftPt, barRightPt } = tape.bounds;
    const { y0, y1 } = tape.roi;
    const aligned = Math.abs(tape.lateralError) <= 0.12 && Math.abs(tape.angleErrorDeg) <= 7;
    ctx.strokeStyle = aligned ? 'rgba(5, 150, 105, 0.9)' : 'rgba(219, 39, 119, 0.88)';
    ctx.lineWidth = 3;
    ctx.lineCap = 'round';

    if (leftX !== null && rightX !== null) {
      ctx.beginPath();
      ctx.moveTo(leftX, y0 + 14);
      ctx.lineTo(leftX, y1 - 14);
      ctx.moveTo(rightX, y0 + 14);
      ctx.lineTo(rightX, y1 - 14);
      ctx.stroke();
    }
    if (barLeftPt && barRightPt) {
      ctx.beginPath();
      ctx.moveTo(barLeftPt.x, barLeftPt.y);
      ctx.lineTo(barRightPt.x, barRightPt.y);
      ctx.stroke();
    }
  }

  // Clean marker lock frame
  if (aruco && aruco.detected) {
    ctx.strokeStyle = '#059669';
    ctx.lineWidth = 3.5;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    aruco.corners.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
    ctx.closePath();
    ctx.stroke();
  }

  ctx.restore();
}

function processFrame() {
  const cfg = getConfig();
  tracker.configure(cfg.bits, cfg.count);

  let cvFocalScale = 1;
  if (sourceMode === 'camera') {
    if (video.readyState < 2 || !video.videoWidth) return;
    // 320px CV buffer = 4x fewer pixels than 640x480 while <video> renders natively at 60 FPS
    const targetW = 320;
    const targetH = Math.round((video.videoHeight / video.videoWidth) * targetW);
    if (workCanvas.width !== targetW || workCanvas.height !== targetH) {
      workCanvas.width = targetW;
      workCanvas.height = targetH;
    }
    workCtx.drawImage(video, 0, 0, targetW, targetH);
    cvFocalScale = targetW / 640;
  } else if (sourceMode === 'sim') {
    if (workCanvas.width !== 640 || workCanvas.height !== 480) {
      workCanvas.width = 640;
      workCanvas.height = 480;
    }
    renderSimulatorFrame(cfg);
  } else {
    return;
  }

  const W = workCanvas.width;
  const H = workCanvas.height;
  if (canvas.width !== W || canvas.height !== H) {
    canvas.width = W;
    canvas.height = H;
  }

  const imageData = workCtx.getImageData(0, 0, W, H);
  const cvCfg = cvFocalScale === 1 ? cfg : { ...cfg, focalPx: cfg.focalPx * cvFocalScale };
  const aruco = tracker.detect(imageData, cvCfg);
  const tape = tapeDetector.detect(imageData, cvCfg);

  ctx.clearRect(0, 0, W, H);
  if (sourceMode === 'sim') {
    ctx.drawImage(workCanvas, 0, 0);
  }
  drawCleanGuides(aruco, tape, W, H);

  let cmdV = 0;
  let cmdW = 0;
  let fsmOut = {
    state: controller.state,
    v: 0,
    w: 0,
    score: controller.lastScore,
    parked: controller.state === 'PARKED',
  };

  if (controller.active) {
    fsmOut = controller.step(aruco, tape, cfg);
    cmdV = fsmOut.v;
    cmdW = fsmOut.w;
    if (fsmOut.parked) {
      updateMainButton();
      setCaption(`Parked cleanly (${fsmOut.score}% alignment).`);
      esp.stop().catch(() => {});
    }
  } else if (manualCmd.active) {
    cmdV = manualCmd.v;
    cmdW = manualCmd.w;
  }

  sim.v = esp.armed ? cmdV : 0;
  sim.w = esp.armed ? cmdW : 0;

  if (esp.armed) {
    esp.drive(cmdV, cmdW).catch(() => {
      stopAll('Lost connection to robot — stopped safely.').catch(() => {});
    });
  }

  // Update clean floating HUD pills
  const phaseEl = $('hudPhase');
  const distEl = $('hudDistance');
  const st = fsmOut.state || 'IDLE';
  phaseEl.textContent = PHASE_LABELS[st] || 'Ready';
  phaseEl.className = 'hud-pill' + (st === 'PARKED' ? ' success' : st === 'LOST_TARGET' ? ' warn' : '');

  if (st === 'PARKED') {
    distEl.textContent = `${fsmOut.score}% Fit`;
    distEl.className = 'hud-pill success';
  } else if (aruco.detected) {
    distEl.textContent = `${Math.round(aruco.distanceCm)} cm`;
    distEl.className = 'hud-pill';
  } else {
    distEl.textContent = 'No Marker';
    distEl.className = 'hud-pill';
  }

  updateStepper(st);
}

function scheduleLoop() {
  if (sourceMode !== 'camera' && sourceMode !== 'sim') return;
  try {
    processFrame();
  } catch {
    // Keep camera loop resilient
  }
  loopTimer = setTimeout(scheduleLoop, sourceMode === 'camera' ? 90 : 65);
}

// --- UI Wiring ---
document.querySelectorAll('[data-dir]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-dir]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    selectedDir = btn.dataset.dir;
    $('lblApproachSummary').textContent = DIR_LABELS[selectedDir] || '';
  });
});

document.querySelectorAll('[data-fit]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-fit]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    selectedFit = btn.dataset.fit;
    $('lblFitSummary').textContent = FIT_LABELS[selectedFit] || '';
  });
});

$('btnStartCamera').addEventListener('click', () => startCamera());
$('btnStartSim').addEventListener('click', () => startDemo());
$('btnResetDemo').addEventListener('click', () => {
  resetDemoPose();
  setCaption('Demo position reset.');
});

$('btnMainAction').addEventListener('click', async () => {
  if (controller.active) {
    await stopAll('Parking stopped.');
    return;
  }

  // Auto-start camera if no feed is active
  if (sourceMode === 'none') {
    const ok = await startCamera();
    if (!ok) return;
  }

  if (sourceMode === 'sim' && controller.state === 'PARKED') {
    resetDemoPose();
  }

  syncEspConfig();
  if (!esp.armed) {
    try {
      await esp.arm();
    } catch {
      setCaption('Cannot reach robot at ' + esp.baseUrl + '. Check Wi-Fi or switch to Demo Mode.');
      return;
    }
  }

  controller.start();
  updateMainButton();
  setCaption('Autonomous parking in progress…');
});

// Settings Sheet
function openSettings() {
  $('settingsBackdrop').classList.add('open');
}
function closeSettings() {
  $('settingsBackdrop').classList.remove('open');
}

$('btnOpenSettings').addEventListener('click', openSettings);
$('btnConnChip').addEventListener('click', openSettings);
$('btnCloseSettings').addEventListener('click', closeSettings);
$('settingsBackdrop').addEventListener('click', (e) => {
  if (e.target === $('settingsBackdrop')) closeSettings();
});

$('btnSwitchCamera').addEventListener('click', async () => {
  closeSettings();
  await startCamera();
});
$('btnSwitchDemo').addEventListener('click', () => {
  closeSettings();
  startDemo();
});
$('btnStopFeed').addEventListener('click', () => {
  stopAll('Camera feed turned off.').catch(() => {});
  stopFeed();
  closeSettings();
});

$('focalPx').addEventListener('input', () => ($('lblFocal').textContent = $('focalPx').value));
$('tapeThresh').addEventListener('input', () => ($('lblTapeThresh').textContent = $('tapeThresh').value));
$('maxPwmSlider').addEventListener('input', () => ($('lblMaxPwm').textContent = $('maxPwmSlider').value));
$('maxPwmSlider').addEventListener('change', async () => {
  syncEspConfig();
  try {
    const res = await esp.setConfig({ maxPwm: Number($('maxPwmSlider').value) });
    setCaption(`Motor speed limit updated to ${res.max_pwm}.`);
  } catch {
    // Ignore when offline
  }
});

$('btnApplyPwm').addEventListener('click', async () => {
  syncEspConfig();
  try {
    const res = await esp.setConfig({ maxPwm: Number($('maxPwmSlider').value) });
    setCaption(`Motor speed limit updated to ${res.max_pwm}.`);
  } catch {
    setCaption('Could not reach robot to update speed limit.');
  }
});

// Motor side selector for manual testing (Left ESP1 / Both / Right ESP2)
document.querySelectorAll('[data-motor-side]').forEach((btn) => {
  btn.addEventListener('click', () => {
    selectedMotorSide = btn.dataset.motorSide;
    document.querySelectorAll('[data-motor-side]').forEach((b) => b.classList.toggle('active', b === btn));
  });
});

// Simple Manual Pad inside Settings
document.querySelectorAll('.dpad button').forEach((btn) => {
  const startMove = async (ev) => {
    ev.preventDefault();
    if (controller.active) controller.stop('Manual drive');
    syncEspConfig();
    if (!esp.armed) {
      try {
        await esp.arm();
      } catch {
        return;
      }
    }
    let v = Number(btn.dataset.v) || 0;
    let w = Number(btn.dataset.w) || 0;
    if (selectedMotorSide !== 'both' && v === 0 && w !== 0) {
      v = w > 0 ? 0.55 : -0.55;
      w = 0;
    }
    manualCmd = { v, w, active: true };
    esp.drive(manualCmd.v, manualCmd.w, { side: selectedMotorSide }).catch(() => {});
  };
  const endMove = (ev) => {
    ev.preventDefault();
    manualCmd = { v: 0, w: 0, active: false };
    if (esp.armed) esp.drive(0, 0, { side: selectedMotorSide }).catch(() => {});
  };
  btn.addEventListener('pointerdown', startMove);
  btn.addEventListener('pointerup', endMove);
  btn.addEventListener('pointercancel', endMove);
  btn.addEventListener('pointerleave', endMove);
});

// Safety: always stop if app goes to background
document.addEventListener('visibilitychange', () => {
  if (document.hidden && (esp.armed || controller.active)) {
    stopAll('Paused when app moved to background.').catch(() => {});
  }
});
window.addEventListener('pagehide', () => {
  if (esp.armed) esp.stop().catch(() => {});
});

// Heartbeat if manually armed without camera loop
setInterval(() => {
  if (esp.armed && sourceMode === 'none') {
    esp.drive(manualCmd.active ? manualCmd.v : 0, manualCmd.active ? manualCmd.w : 0, { side: selectedMotorSide }).catch(() => {});
  }
}, 100);

setInterval(pollConnection, 1500);
pollConnection();
updateMainButton();
