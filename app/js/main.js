import { ArucoTracker } from './aruco_tracker.js';
import { TapeDetector } from './tape_detector.js';
import { ParkingController, PERFORMANCE_PROFILES } from './parking_controller.js';
import { Esp32Client } from './esp32_client.js';

const $ = (id) => document.getElementById(id);

const video = $('cameraVideo');
const canvas = $('cvCanvas');
const ctx = canvas.getContext('2d', { willReadFrequently: true });

// Offscreen work canvas to keep processing fast and clean before overlays
const workCanvas = document.createElement('canvas');
workCanvas.width = 640;
workCanvas.height = 480;
const workCtx = workCanvas.getContext('2d', { willReadFrequently: true });

const tracker = new ArucoTracker();
const tapeDetector = new TapeDetector();
const controller = new ParkingController();
const esp = new Esp32Client();

let sourceMode = 'none'; // 'none' | 'camera' | 'sim' | 'photo'
let cameraStream = null;
let loopTimer = null;
let statusTimer = null;
let manualCmd = { v: 0, w: 0, active: false };
let lastFrameTs = performance.now();
let smoothedFps = 0;

// Built-in 2D->Perspective Parking Simulator state (robot relative to parking bay)
// Bay center is at (0, 0), ArUco marker stands at (0, -35 cm) facing +Z toward robot.
// Robot starts at (x = lateral cm, z = distance from marker cm, yaw = rad; 0 = facing marker)
const sim = {
  x: 18,
  z: 105,
  yaw: 0.24,
  lastStepMs: performance.now(),
  v: 0,
  w: 0,
};

function log(msg) {
  const box = $('eventLog');
  const time = new Date().toLocaleTimeString([], { hour12: false });
  box.textContent = `[${time}] ${msg}\n` + box.textContent;
  if (box.textContent.length > 4000) {
    box.textContent = box.textContent.slice(0, 4000);
  }
}

function getConfig() {
  const [bits, count] = $('arucoDict').value.split(',').map(Number);
  return {
    bits,
    count,
    targetMarkerId: Number($('targetMarkerId').value),
    markerSizeCm: Number($('markerSizeCm').value),
    focalPx: Number($('focalPx').value),
    arucoDir: $('arucoDir').value,
    customOffset: Number($('customOffset').value),
    targetDistCm: Number($('targetDistCm').value),
    perfProfile: $('perfProfile').value,
    tapeThresh: Number($('tapeThresh').value),
    tapeMargin: Number($('tapeMargin').value),
    distTolCm: Number($('distTolCm').value),
    latTol: Number($('latTol').value) / 100,
    angTolDeg: Number($('angTolDeg').value),
    creepSpeed: Number($('creepSpeed').value),
  };
}

function applyProfileToSliders(profileKey) {
  const p = PERFORMANCE_PROFILES[profileKey] || PERFORMANCE_PROFILES.balanced;
  $('distTolCm').value = String(p.distTolCm);
  $('latTol').value = String(Math.round(p.latTol * 100));
  $('angTolDeg').value = String(p.angTolDeg);
  $('creepSpeed').value = String(p.creepSpeed);
  updateSliderLabels();
}

function updateSliderLabels() {
  $('lblMaxPwm').textContent = $('maxPwmSlider').value;
  $('lblManScale').textContent = `${$('manScaleSlider').value}%`;
  $('lblFocal').textContent = $('focalPx').value;
  $('lblOffset').textContent = Number($('customOffset').value).toFixed(2);
  $('lblTapeThresh').textContent = $('tapeThresh').value;
  $('lblTapeMargin').textContent = $('tapeMargin').value;
  $('lblDistTol').textContent = Number($('distTolCm').value).toFixed(1);
  $('lblLatTol').textContent = `${$('latTol').value}%`;
  $('lblAngTol').innerHTML = `${$('angTolDeg').value}&deg;`;
  $('lblCreep').textContent = Number($('creepSpeed').value).toFixed(2);
}

function setPill(id, text, cls = '') {
  const el = $(id);
  el.textContent = text;
  el.className = 'pill' + (cls ? ` ${cls}` : '');
}

function syncEspConfig() {
  esp.configure($('espUrl').value.trim(), $('connMode').value);
}

async function pollEspStatus() {
  syncEspConfig();
  try {
    const st = await esp.status();
    setPill('pillMaster', `Master: Online (${st.master_side || 'L'})`, 'ok');
    setPill(
      'pillSlave',
      st.slave_online ? `Slave: Online (${st.slave_age_ms ?? 0}ms)` : 'Slave: Offline',
      st.slave_online ? 'ok' : 'warn'
    );
    setPill('pillArmed', st.armed ? 'ARMED' : 'Disarmed', st.armed ? 'danger' : '');

    if (!st.armed && esp.armed) {
      esp.armed = false;
      esp.lease = 0;
      if (controller.active) {
        controller.stop('ESP32 disarmed (watchdog or fault)');
        log('ESP32 disarmed externally; auto-park paused.');
      }
    }

    if (st.left) {
      $('mLeftEsp').textContent = `PWM ${st.left.m1_pwm}/${st.left.m2_pwm} • Enc ${st.left.c0}/${st.left.c1}`;
    }
    if (st.right) {
      $('mRightEsp').textContent = `PWM ${st.right.m1_pwm}/${st.right.m2_pwm} • Enc ${st.right.c0}/${st.right.c1}`;
    }
  } catch {
    setPill('pillMaster', 'Master: Disconnected', 'danger');
    setPill('pillSlave', 'Slave: Offline', '');
    setPill('pillArmed', 'Disarmed', '');
  }
}

async function emergencyStop(reason = 'Emergency STOP triggered') {
  controller.stop(reason);
  manualCmd = { v: 0, w: 0, active: false };
  sim.v = 0;
  sim.w = 0;
  $('btnAutoPark').textContent = 'Start Auto Park';
  await esp.stop();
  setPill('pillArmed', 'Disarmed', '');
  setPill('pillState', 'ESTOP', 'danger');
  $('hudState').textContent = 'STATE: ESTOP';
  log(reason);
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
  sourceMode = 'none';
  $('btnStopSource').disabled = true;
  $('btnResetSim').style.display = 'none';
}

function resetSimPose() {
  sim.x = 18;
  sim.z = 105;
  sim.yaw = 0.24;
  sim.v = 0;
  sim.w = 0;
  sim.lastStepMs = performance.now();
  log('Simulator pose reset (x=18cm, z=105cm, yaw=+14°).');
}

/**
 * Render a synthetic perspective floor scene with:
 *  - Bright concrete/tile floor
 *  - Square black electrical tape parking bay
 *  - Real scannable ArUco marker matching active dictionary + targetMarkerId
 */
function renderSimulatorFrame(cfg) {
  const now = performance.now();
  const dt = Math.min(0.15, (now - sim.lastStepMs) / 1000);
  sim.lastStepMs = now;

  // Integrate differential drive kinematics in cm / rad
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

  // Background wall + bright floor
  workCtx.fillStyle = '#cbd5e1';
  workCtx.fillRect(0, 0, W, H * 0.44);
  const floorGrad = workCtx.createLinearGradient(0, H * 0.44, 0, H);
  floorGrad.addColorStop(0, '#dde5ee');
  floorGrad.addColorStop(1, '#eef2f6');
  workCtx.fillStyle = floorGrad;
  workCtx.fillRect(0, H * 0.44, W, H * 0.56);

  // Camera extrinsics: mounted 24cm high, pitched down 20 deg
  const camHeight = 24;
  const pitch = 0.34;
  const cosP = Math.cos(pitch);
  const sinP = Math.sin(pitch);
  const cosY = Math.cos(sim.yaw);
  const sinY = Math.sin(sim.yaw);

  function projectWorld(wx, wy, wz) {
    // Transform world (relative to marker origin at 0,0,0) into robot frame
    const dx = wx - sim.x;
    const dz = sim.z - wz; // positive forward from robot toward marker (z=0)
    const rx = dx * cosY - dz * sinY;
    const rz = dx * sinY + dz * cosY;
    const ry = camHeight - wy; // camera Y points downward

    // Rotate by camera downward pitch
    const cy = ry * cosP - rz * sinP;
    const cz = ry * sinP + rz * cosP;
    if (cz <= 4) return null;
    return {
      x: W * 0.5 + (rx * focal) / cz,
      y: H * 0.5 + (cy * focal) / cz,
      cz,
    };
  }

  // Draw black electrical tape parking square on floor (y=0)
  // Square spans x in [-20, +20] cm, z in [5, 45] cm (in front of marker at z=0)
  const tapeCornersWorld = [
    [-20, 0, 5],
    [20, 0, 5],
    [20, 0, 45],
    [-20, 0, 45],
  ];
  const tapePts = tapeCornersWorld.map(([wx, wy, wz]) => projectWorld(wx, wy, wz));
  if (tapePts.every(Boolean)) {
    workCtx.save();
    workCtx.strokeStyle = '#111317';
    workCtx.lineWidth = Math.max(8, Math.min(20, (900 / sim.z)));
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

  // Draw authentic scannable ArUco marker upright at z=0, y in [10, 10+markerSizeCm]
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

  const grid = bits + 2; // 1-cell black border around inner bits
  const quiet = sizePx * 0.16;
  const x0 = cx - sizePx * 0.5;
  const y0 = cy - sizePx * 0.5;
  const cell = sizePx / grid;

  c.save();
  // White quiet zone card
  c.fillStyle = '#ffffff';
  c.fillRect(x0 - quiet, y0 - quiet, sizePx + quiet * 2, sizePx + quiet * 2);

  // Full black border background
  c.fillStyle = '#000000';
  c.fillRect(x0, y0, sizePx, sizePx);

  // Inner bit cells ('1' = white, '0' = black)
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

function processFrame() {
  const cfg = getConfig();
  tracker.configure(cfg.bits, cfg.count);

  if (sourceMode === 'camera') {
    if (video.readyState < 2 || !video.videoWidth) return;
    workCanvas.width = 640;
    workCanvas.height = Math.round((video.videoHeight / video.videoWidth) * 640);
    workCtx.drawImage(video, 0, 0, workCanvas.width, workCanvas.height);
  } else if (sourceMode === 'sim') {
    workCanvas.width = 640;
    workCanvas.height = 480;
    renderSimulatorFrame(cfg);
  } else {
    return;
  }

  runVisionAndControl(cfg);
}

function runVisionAndControl(cfg) {
  const W = workCanvas.width;
  const H = workCanvas.height;
  canvas.width = W;
  canvas.height = H;

  const imageData = workCtx.getImageData(0, 0, W, H);
  const aruco = tracker.detect(imageData, cfg);
  const tape = tapeDetector.detect(imageData, cfg);

  // Copy raw frame to visible canvas, then draw CV overlays
  ctx.drawImage(workCanvas, 0, 0);
  tapeDetector.drawOverlay(ctx, tape, W);
  tracker.drawOverlay(ctx, aruco, W, H);

  // Determine velocity command from either Auto Park FSM or Manual D-Pad
  let cmdV = 0;
  let cmdW = 0;
  let fsmOut = {
    state: controller.state,
    v: 0,
    w: 0,
    score: controller.lastScore,
    parked: controller.state === 'PARKED',
    reason: controller.lastReason,
  };

  if (controller.active) {
    fsmOut = controller.step(aruco, tape, cfg);
    cmdV = fsmOut.v;
    cmdW = fsmOut.w;

    if (fsmOut.parked) {
      $('btnAutoPark').textContent = 'Start Auto Park';
      log(fsmOut.reason);
      esp.stop().catch(() => {});
    }
  } else if (manualCmd.active) {
    cmdV = manualCmd.v;
    cmdW = manualCmd.w;
  }

  sim.v = esp.armed ? cmdV : 0;
  sim.w = esp.armed ? cmdW : 0;

  if (esp.armed) {
    esp.drive(cmdV, cmdW).catch((err) => {
      log(`Drive command failed: ${err.message}`);
      emergencyStop('Lost link to Master ESP32').catch(() => {});
    });
  }

  // Update metrics & HUD
  const now = performance.now();
  const fps = 1000 / Math.max(1, now - lastFrameTs);
  lastFrameTs = now;
  smoothedFps = smoothedFps ? smoothedFps * 0.8 + fps * 0.2 : fps;

  $('mAruco').textContent = aruco.detected
    ? `ID ${aruco.id} • ${aruco.distanceCm.toFixed(1)} cm`
    : 'None';
  $('mBearing').textContent = aruco.detected
    ? `err ${(aruco.bearingError * 100).toFixed(0)}% • yaw ${(aruco.perspectiveSkew * 100).toFixed(0)}%`
    : '--';
  $('mTape').textContent = tape.detected
    ? `Conf ${Math.round(tape.confidence * 100)}% • lat ${(tape.lateralError * 100).toFixed(0)}%`
    : `Searching (cap ${Math.round(tape.adaptiveCap)})`;
  $('mTapeAngle').textContent = tape.detected
    ? `${tape.angleErrorDeg.toFixed(1)}° • Y ${Math.round(tape.frontBarY * 100)}%`
    : '--';
  $('mCmd').textContent = `${cmdV.toFixed(2)}, ${cmdW.toFixed(2)}`;
  $('mFps').textContent = `${smoothedFps.toFixed(1)} fps`;

  const stateText = fsmOut.state || 'IDLE';
  $('hudState').textContent = `STATE: ${stateText}`;
  $('hudScore').textContent = `PARK SCORE: ${fsmOut.score}%`;
  setPill(
    'pillState',
    stateText,
    stateText === 'PARKED' ? 'ok' : stateText === 'LOST_TARGET' ? 'warn' : 'accent'
  );
  $('parkGuidanceNote').textContent = fsmOut.reason;
}

function scheduleLoop() {
  if (sourceMode !== 'camera' && sourceMode !== 'sim') return;
  try {
    processFrame();
  } catch (err) {
    log(`CV loop error: ${err.message}`);
  }
  loopTimer = setTimeout(scheduleLoop, 65); // ~15 Hz matches ESP32 300ms watchdog cleanly
}

// --- Event Listeners ---
document.querySelectorAll('.tab-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
    document.querySelectorAll('.tab-panel').forEach((p) => p.classList.remove('active'));
    btn.classList.add('active');
    $(`tab-${btn.dataset.tab}`).classList.add('active');
  });
});

$('perfProfile').addEventListener('change', (e) => {
  applyProfileToSliders(e.target.value);
  log(`Model performance profile set to: ${e.target.value}`);
});

[
  'maxPwmSlider',
  'manScaleSlider',
  'focalPx',
  'customOffset',
  'tapeThresh',
  'tapeMargin',
  'distTolCm',
  'latTol',
  'angTolDeg',
  'creepSpeed',
].forEach((id) => $(id).addEventListener('input', updateSliderLabels));

$('btnStartCamera').addEventListener('click', async () => {
  stopFeed();
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    log('Live camera requires HTTPS or Capacitor app. Use Scan Photo or Start Simulator on plain HTTP.');
    return;
  }
  try {
    cameraStream = await navigator.mediaDevices.getUserMedia({
      audio: false,
      video: { facingMode: { ideal: 'environment' }, width: { ideal: 640 }, height: { ideal: 480 } },
    });
    video.srcObject = cameraStream;
    await video.play();
    sourceMode = 'camera';
    $('btnStopSource').disabled = false;
    log('Rear camera started.');
    scheduleLoop();
  } catch (err) {
    log(`Camera unavailable: ${err.message}`);
  }
});

$('btnStartSim').addEventListener('click', () => {
  stopFeed();
  if ($('connMode').value !== 'mock') {
    $('connMode').value = 'mock';
    syncEspConfig();
    log('Switched robot backend to Built-in Mock ESP32 for Simulator.');
  }
  resetSimPose();
  sourceMode = 'sim';
  $('btnStopSource').disabled = false;
  $('btnResetSim').style.display = 'inline-flex';
  scheduleLoop();
});

$('btnResetSim').addEventListener('click', () => {
  resetSimPose();
  if (controller.state === 'PARKED') {
    controller.reset();
  }
});

$('btnStopSource').addEventListener('click', () => {
  stopFeed();
  log('Vision feed stopped.');
});

$('photoInput').addEventListener('change', async (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  stopFeed();
  const url = URL.createObjectURL(file);
  const img = new Image();
  try {
    img.src = url;
    await img.decode();
    const scale = Math.min(1, 640 / Math.max(img.naturalWidth, img.naturalHeight));
    workCanvas.width = Math.round(img.naturalWidth * scale);
    workCanvas.height = Math.round(img.naturalHeight * scale);
    workCtx.drawImage(img, 0, 0, workCanvas.width, workCanvas.height);
    sourceMode = 'photo';
    runVisionAndControl(getConfig());
    log(`Scanned photo (${img.naturalWidth}x${img.naturalHeight}).`);
  } catch (err) {
    log(`Photo scan failed: ${err.message}`);
  } finally {
    URL.revokeObjectURL(url);
    e.target.value = '';
  }
});

$('btnConnect').addEventListener('click', async () => {
  syncEspConfig();
  try {
    const h = await esp.health();
    log(`Connected to ${h.role} (side ${h.side}, slave_online=${h.slave_online}).`);
    await pollEspStatus();
  } catch (err) {
    log(`Connection failed to ${esp.baseUrl}: ${err.message}`);
  }
});

$('btnArm').addEventListener('click', async () => {
  syncEspConfig();
  try {
    const res = await esp.arm();
    log(`Motors ARMED (lease=${res.lease}, max_pwm=${res.max_pwm}, slave_online=${res.slave_online}).`);
    await pollEspStatus();
  } catch (err) {
    log(`Arm failed: ${err.message}`);
  }
});

$('btnAutoPark').addEventListener('click', async () => {
  if (controller.active) {
    controller.stop('Paused by operator');
    $('btnAutoPark').textContent = 'Start Auto Park';
    log('Auto Park paused.');
    return;
  }
  if (sourceMode === 'none') {
    log('Start Rear Camera or Start Simulator first.');
    return;
  }
  if (!esp.armed) {
    try {
      syncEspConfig();
      await esp.arm();
      log('Auto-armed ESP32 for autonomous parking.');
    } catch (err) {
      log(`Cannot start Auto Park: ${err.message}`);
      return;
    }
  }
  controller.start();
  $('btnAutoPark').textContent = 'Pause Auto Park';
  log('Autonomous parking started.');
});

$('btnEstop').addEventListener('click', () => emergencyStop());

$('btnApplyPwm').addEventListener('click', async () => {
  syncEspConfig();
  const maxPwm = Number($('maxPwmSlider').value);
  try {
    const res = await esp.setConfig({ maxPwm });
    log(`Updated Max PWM on Master & Slave ESP32 to ${res.max_pwm}.`);
  } catch (err) {
    log(`Failed to set Max PWM: ${err.message}`);
  }
});

$('btnZeroEnc').addEventListener('click', async () => {
  syncEspConfig();
  try {
    await esp.setConfig({ zeroEncoders: true });
    log('Zeroed encoders on both ESP32s.');
  } catch (err) {
    log(`Zero encoders failed: ${err.message}`);
  }
});

// Manual D-pad hold-to-drive controls
document.querySelectorAll('.dpad button').forEach((btn) => {
  const startMove = (ev) => {
    ev.preventDefault();
    if (controller.active) {
      controller.stop('Manual override');
      $('btnAutoPark').textContent = 'Start Auto Park';
    }
    const scale = Number($('manScaleSlider').value) / 100;
    const baseV = Number(btn.dataset.v) || 0;
    const baseW = Number(btn.dataset.w) || 0;
    manualCmd = {
      v: (baseV / 0.65) * scale,
      w: (baseW / 0.65) * scale,
      active: true,
    };
    if (esp.armed) esp.drive(manualCmd.v, manualCmd.w).catch(() => {});
  };
  const endMove = (ev) => {
    ev.preventDefault();
    manualCmd = { v: 0, w: 0, active: false };
    if (esp.armed) esp.drive(0, 0).catch(() => {});
  };
  btn.addEventListener('pointerdown', startMove);
  btn.addEventListener('pointerup', endMove);
  btn.addEventListener('pointercancel', endMove);
  btn.addEventListener('pointerleave', endMove);
});

// Safety: stop motors if page loses focus/visibility
document.addEventListener('visibilitychange', () => {
  if (document.hidden && esp.armed) {
    emergencyStop('Page hidden — motors disarmed safely.');
  }
});
window.addEventListener('pagehide', () => {
  if (esp.armed) emergencyStop('Page closed — motors disarmed.');
});

// Heartbeat when armed with manual idle so watchdog stays fed without moving
setInterval(() => {
  if (esp.armed && sourceMode === 'none') {
    esp.drive(manualCmd.active ? manualCmd.v : 0, manualCmd.active ? manualCmd.w : 0).catch(() => {});
  }
}, 100);

updateSliderLabels();
applyProfileToSliders('balanced');
statusTimer = setInterval(pollEspStatus, 500);
pollEspStatus();
