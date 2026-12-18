import { ZoneClassifierModel } from './zone_model.js';
import { ZoneDecisionEngine, AI_PROFILES, ZONE_DECISION_TABLE } from './zone_decision.js';
import { ArucoTracker } from './aruco_tracker.js';
import { TapeDetector } from './tape_detector.js';
import { Esp32Client } from './esp32_client.js';

const $ = (id) => document.getElementById(id);

const video = $('cameraVideo');
const canvas = $('aiCanvas');
const ctx = canvas.getContext('2d');

// Compact 320x240 offscreen CV buffer (4x faster than 640x480 on mobile WebView)
const CV_W = 320;
const CV_H = 240;
canvas.width = CV_W;
canvas.height = CV_H;

const cvCanvas = document.createElement('canvas');
cvCanvas.width = CV_W;
cvCanvas.height = CV_H;
const cvCtx = cvCanvas.getContext('2d', { willReadFrequently: true });

// 160x160 offscreen canvas matching MobileNetV3-Small input resolution
const inferCanvas = document.createElement('canvas');
inferCanvas.width = 160;
inferCanvas.height = 160;
const inferCtx = inferCanvas.getContext('2d', { willReadFrequently: true });

const fallbackModel = new ZoneClassifierModel();
const engine = new ZoneDecisionEngine();
const tracker = new ArucoTracker();
const tapeDetector = new TapeDetector();
const esp = new Esp32Client();

const ZONE_ORDER = [
  'far_left', 'far_mid', 'far_right',
  'moderate_left', 'moderate_mid', 'moderate_right',
  'near_left', 'near_mid', 'near_right',
];

const DIR_ARROWS = {
  'forward-left': '↖',
  'forward': '↑',
  'forward-right': '↗',
  'align-left': '↖',
  'forward-slow': '↑',
  'align-right': '↗',
  'micro-left': '←',
  'stop': '⏹',
  'micro-right': '→',
  'halt': '⚠',
};

let worker = null;
let modelReady = false;
let workerBusy = false;
let reqSeq = 0;

let sourceMode = 'none'; // 'none' | 'camera' | 'image'
let cameraStream = null;
let activeImage = null;
let sampleIdx = 0;
let selectedFit = 'balanced';
let selectedMotorSide = 'both'; // 'left' | 'both' | 'right'
let manualCmd = { v: 0, w: 0, active: false };
let loopHandle = null;

// Latest cues so fast Tape/ArUco updates and background AI predictions stay in sync
let lastAruco = null;
let lastTape = null;
let lastPred = null;
let pendingStaticImage = null;

function setCaption(text) {
  $('statusCaption').textContent = text;
}

function buildZoneGrid() {
  const grid = $('zoneGrid');
  grid.innerHTML = '';
  for (const z of ZONE_ORDER) {
    const rule = ZONE_DECISION_TABLE[z];
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'zone-cell' + (z === 'near_mid' ? ' parked-cell' : '');
    btn.dataset.zone = z;
    btn.title = `Test real ${z} sample (${rule.command})`;
    btn.innerHTML = `
      <span class="zone-name">${rule.distance} ${rule.lateral}</span>
      <span class="zone-dir">${DIR_ARROWS[rule.direction]} ${rule.shortCmd}</span>
      <span class="zone-prob" id="prob_${z}">0%</span>
      <span class="zone-cell-bar" id="bar_${z}" style="width:0%"></span>
    `;
    btn.addEventListener('click', () => {
      if (!modelReady) return;
      loadSampleZone(z);
    });
    grid.appendChild(btn);
  }
}

function drawVisualGuides(aruco, tape, decision, drawStaticImg = null) {
  const w = canvas.width;
  const h = canvas.height;

  // In live camera mode, <video> renders at 60 FPS underneath; canvas is transparent overlay only!
  ctx.clearRect(0, 0, w, h);
  if (drawStaticImg) {
    ctx.drawImage(drawStaticImg, 0, 0, w, h);
  }

  ctx.save();

  // 1. Black Tape Line Overlay (MAIN DECISION MAKER)
  if (tape && tape.detected) {
    const roiTop = Math.round(h * 0.46);
    const roiBot = Math.round(h * 0.96);
    const color = decision && decision.fitsInBay ? '#059669' : '#db2777';
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.5;

    if (tape.leftX !== null) {
      ctx.beginPath();
      ctx.moveTo(tape.leftX, roiTop);
      ctx.lineTo(tape.leftX, roiBot);
      ctx.stroke();
    }
    if (tape.rightX !== null) {
      ctx.beginPath();
      ctx.moveTo(tape.rightX, roiTop);
      ctx.lineTo(tape.rightX, roiBot);
      ctx.stroke();
    }
    if (tape.frontBarY !== null) {
      const fy = roiTop + tape.frontBarY * (roiBot - roiTop);
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      ctx.moveTo(w * 0.1, fy);
      ctx.lineTo(w * 0.9, fy);
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  // 2. ArUco Marker Guide Box (5 cm FRONT GUIDE)
  if (aruco && aruco.detected && aruco.corners && aruco.corners.length === 4) {
    ctx.strokeStyle = '#0ea5e9';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(aruco.corners[0].x, aruco.corners[0].y);
    for (let i = 1; i < 4; i++) ctx.lineTo(aruco.corners[i].x, aruco.corners[i].y);
    ctx.closePath();
    ctx.stroke();

    const bx = Math.max(40, Math.min(w - 40, aruco.cx));
    const by = Math.max(14, aruco.cy - 18);
    ctx.fillStyle = 'rgba(14, 165, 233, 0.9)';
    ctx.beginPath();
    ctx.roundRect(bx - 36, by - 9, 72, 18, 5);
    ctx.fill();
    ctx.fillStyle = '#ffffff';
    ctx.font = '700 9.5px Inter, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(`GUIDE ${aruco.distanceCm.toFixed(0)}cm`, bx, by);
  }

  // 3. Bottom Decision Pill
  if (decision) {
    const cx = w / 2;
    const cy = h - 22;
    ctx.fillStyle = decision.parked || decision.fitsInBay
      ? 'rgba(5, 150, 105, 0.90)'
      : decision.lowConfidence
        ? 'rgba(217, 119, 6, 0.90)'
        : 'rgba(219, 39, 119, 0.90)';
    ctx.beginPath();
    ctx.roundRect(cx - 96, cy - 13, 192, 26, 9);
    ctx.fill();

    ctx.fillStyle = '#ffffff';
    ctx.font = '700 11px Inter, -apple-system, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const arrow = DIR_ARROWS[decision.direction] || '•';
    const tag = decision.authority === 'LINE_MAIN' ? 'LINE' : decision.authority === 'ARUCO_GUIDE' ? 'ARUCO' : 'AI';
    ctx.fillText(`${arrow} ${decision.shortCmd} · ${tag}`, cx, cy);
  }

  ctx.restore();
}

function updateDecisionUI(decision, aruco, tape) {
  const banner = $('decisionBanner');
  banner.classList.remove('parked', 'halt');
  if (decision.parked || (decision.fitsInBay && decision.v === 0)) {
    banner.classList.add('parked');
  } else if (decision.lowConfidence) {
    banner.classList.add('halt');
  }

  $('dirBadge').textContent = DIR_ARROWS[decision.direction] || '•';
  $('decisionKicker').textContent = `${decision.authorityLabel} · ${decision.fsmStage}`;
  $('decisionTitle').textContent = decision.command;
  $('decisionReason').textContent = decision.reason;

  const cueLine = $('cueLine');
  const cueAruco = $('cueAruco');
  const cueAi = $('cueAi');
  [cueLine, cueAruco, cueAi].forEach((el) => el.classList.remove('active-main', 'active-guide'));

  if (tape && tape.detected) {
    cueLine.classList.add('active-main');
    $('cueLineVal').textContent = decision.fitsInBay
      ? `FITS (${(tape.lateralError * 100).toFixed(0)}%, ${tape.angleErrorDeg.toFixed(0)}°)`
      : `lat ${(tape.lateralError * 100).toFixed(0)}% · ${tape.angleErrorDeg.toFixed(0)}°`;
  } else {
    $('cueLineVal').textContent = 'Searching…';
  }

  if (aruco && aruco.detected) {
    cueAruco.classList.add('active-guide');
    $('cueArucoVal').textContent = `${aruco.distanceCm.toFixed(1)} cm → ${decision.targetDistCm} cm`;
  } else {
    $('cueArucoVal').textContent = `Target ${decision.targetDistCm} cm`;
  }

  if (decision.authority === 'AI_ZONE') cueAi.classList.add('active-guide');
  $('cueAiVal').textContent = `${decision.zone.replace('_', ' ')} (${(decision.confidence * 100).toFixed(0)}%)`;

  $('teleV').textContent = decision.v.toFixed(2);
  $('teleW').textContent = (decision.w > 0 ? '+' : '') + decision.w.toFixed(2);
  $('teleLeftPwm').textContent = `${decision.leftPwm}`;
  $('teleRightPwm').textContent = `${decision.rightPwm}`;

  const tag = decision.authority === 'LINE_MAIN' ? 'LINE' : decision.authority === 'ARUCO_GUIDE' ? 'ARUCO' : 'AI';
  $('hudZone').textContent = `${tag} · ${decision.zone.replace('_', ' ')}`;
  $('hudLatency').textContent = `${decision.latencyMs.toFixed(0)} ms`;

  for (const z of ZONE_ORDER) {
    const p = (decision.smoothedScores[z] || 0) * 100;
    const cell = document.querySelector(`.zone-cell[data-zone="${z}"]`);
    if (cell) cell.classList.toggle('active', z === decision.zone && !decision.lowConfidence);
    const probEl = $(`prob_${z}`);
    const barEl = $(`bar_${z}`);
    if (probEl) probEl.textContent = `${p.toFixed(0)}%`;
    if (barEl) barEl.style.width = `${Math.min(100, p).toFixed(0)}%`;
  }
}

function updateMainButton() {
  const btn = $('btnMainAction');
  const label = $('ctaLabel');
  const playIcon = $('ctaIconPlay');
  const stopIcon = $('ctaIconStop');

  if (engine.active) {
    btn.className = 'btn-cta stopping';
    label.textContent = 'Stop AI Parking';
    playIcon.classList.add('hidden');
    stopIcon.classList.remove('hidden');
  } else if (engine.state === 'PARKED') {
    btn.className = 'btn-cta parked';
    label.textContent = 'Park Again';
    playIcon.classList.remove('hidden');
    stopIcon.classList.add('hidden');
  } else {
    btn.className = 'btn-cta';
    label.textContent = 'Start AI Auto Park';
    playIcon.classList.remove('hidden');
    stopIcon.classList.add('hidden');
  }
}

function syncConnChip() {
  const chip = $('btnConnChip');
  const label = $('connLabel');
  const mode = $('connMode').value;
  esp.configure($('espUrl').value.trim(), mode);
  chip.classList.remove('online', 'demo');
  if (mode === 'mock') {
    chip.classList.add('demo');
    label.textContent = 'Mock ESP32';
  } else {
    label.textContent = 'Checking…';
  }
}

async function pollConnection() {
  const mode = $('connMode').value;
  esp.configure($('espUrl').value.trim(), mode);
  const chip = $('btnConnChip');
  const label = $('connLabel');
  if (mode === 'mock') {
    chip.className = 'conn-chip demo';
    label.textContent = 'Mock ESP32';
    return;
  }
  try {
    const h = await esp.health();
    if (h && h.ok) {
      chip.className = h.slave_online ? 'conn-chip online' : 'conn-chip demo';
      label.textContent = h.slave_online ? 'Server + Client' : 'Server Only';
    } else {
      chip.className = 'conn-chip';
      label.textContent = 'Offline';
    }
  } catch {
    chip.className = 'conn-chip';
    label.textContent = 'Offline';
  }
}

function stopCamera() {
  if (cameraStream) {
    cameraStream.getTracks().forEach((t) => t.stop());
    cameraStream = null;
  }
  video.classList.remove('live');
  if (loopHandle) {
    clearTimeout(loopHandle);
    loopHandle = null;
  }
}

async function applyDecision(pred, aruco, tape, isSingleStatic = false, drawStaticImg = null) {
  const confThr = Number($('confThreshold').value) / 100;
  const maxPwm = Number($('maxPwm').value);
  const targetDistCm = Number($('targetDistCm').value);

  if (isSingleStatic) engine.emaScores = null;

  const decision = engine.decide(pred, {
    profile: selectedFit,
    confThreshold: confThr,
    targetDistCm,
    maxPwm,
    smoothAlpha: isSingleStatic ? 1.0 : 0.45,
    aruco,
    tape,
  });

  drawVisualGuides(aruco, tape, decision, drawStaticImg);
  updateDecisionUI(decision, aruco, tape);

  if (engine.active) {
    esp.drive(decision.v, decision.w, { zone: decision.zone, cmd: decision.shortCmd }).catch(() => {});
  } else if (decision.parked) {
    await esp.stop().catch(() => {});
    updateMainButton();
    syncConnChip();
    setCaption(`Parked cleanly inside black tape lines (${targetDistCm} cm ArUco front) — motors disarmed.`);
  }
}

function detectFastCues(drawSource) {
  cvCtx.drawImage(drawSource, 0, 0, CV_W, CV_H);
  const cvData = cvCtx.getImageData(0, 0, CV_W, CV_H);

  // Focal length scaled proportionally from 640px -> 320px so pinhole distance cm stays exact
  const aruco = tracker.detect(cvData, {
    bits: 4,
    count: 50,
    targetMarkerId: -1,
    markerSizeCm: 10,
    focalPx: 580 * (CV_W / 640),
    arucoDir: 'front',
    customOffset: 0,
  });

  const tape = tapeDetector.detect(cvData, {
    tapeThresh: Number($('tapeThresh').value),
    tapeMargin: 35,
  });

  lastAruco = aruco;
  lastTape = tape;
  return { aruco, tape };
}

function dispatchWorkerPredict(drawSource, isSingleStatic = false) {
  if (!modelReady || workerBusy) return;
  inferCtx.drawImage(drawSource, 0, 0, 160, 160);
  const imgData = inferCtx.getImageData(0, 0, 160, 160);

  if (worker) {
    workerBusy = true;
    pendingStaticImage = isSingleStatic ? drawSource : null;
    const buf = imgData.data.buffer;
    worker.postMessage(
      { type: 'predict', reqId: ++reqSeq, width: 160, height: 160, buffer: buf, isSingleStatic },
      [buf]
    );
  } else {
    // Fallback if Worker unavailable
    const pred = fallbackModel.predictFromImageData(imgData);
    lastPred = pred;
    applyDecision(pred, lastAruco, lastTape, isSingleStatic, isSingleStatic ? drawSource : null);
  }
}

function runStaticEvaluation(img) {
  const { aruco, tape } = detectFastCues(img);
  if (lastPred) {
    drawVisualGuides(aruco, tape, null, img);
  } else {
    ctx.drawImage(img, 0, 0, canvas.width, canvas.height);
  }
  dispatchWorkerPredict(img, true);
}

function cameraTick() {
  if (sourceMode !== 'camera') return;
  if (video.readyState >= 2 && video.videoWidth > 0) {
    // 1. Lightweight 320x240 ArUco + Black Tape Line detection (~6-10 ms on mobile)
    const { aruco, tape } = detectFastCues(video);

    // 2. Immediately update overlay & Line-First control using latest AI prediction
    if (lastPred) {
      applyDecision(lastPred, aruco, tape, false, null);
    } else {
      drawVisualGuides(aruco, tape, null, null);
    }

    // 3. Non-blocking background AI inference on Web Worker whenever worker is idle
    if (!workerBusy) {
      dispatchWorkerPredict(video, false);
    }
  }
  // 100 ms (~10 Hz CV/control) while native <video> stays locked at hardware 60 FPS!
  loopHandle = setTimeout(cameraTick, 100);
}

async function startCamera() {
  stopCamera();
  try {
    cameraStream = await navigator.mediaDevices.getUserMedia({
      video: {
        facingMode: { ideal: 'environment' },
        width: { ideal: 640, max: 640 },
        height: { ideal: 480, max: 480 },
        frameRate: { ideal: 30, max: 30 },
      },
      audio: false,
    });
    video.srcObject = cameraStream;
    await video.play();
    video.classList.add('live');
    sourceMode = 'camera';
    $('viewportEmpty').classList.add('hidden');
    $('hudOverlay').classList.remove('hidden');
    setCaption('Live camera active (GPU 60 FPS preview + background Web Worker AI).');
    cameraTick();
  } catch (err) {
    setCaption(`Camera unavailable (${err.message}). Use Test Samples or Upload Photo.`);
  }
}

function loadSampleZone(zone) {
  stopCamera();
  sourceMode = 'image';
  sampleIdx = Math.max(0, ZONE_ORDER.indexOf(zone));
  const img = new Image();
  img.onload = () => {
    activeImage = img;
    $('viewportEmpty').classList.add('hidden');
    $('hudOverlay').classList.remove('hidden');
    runStaticEvaluation(img);
    setCaption(`Testing unseen sample: ${zone.replace('_', ' ')} (Line = Main Decision, ArUco = 5 cm Guide, AI = 9-Zone).`);
  };
  img.src = `./samples/${zone}.jpg`;
}

function handleUploadedPhoto(file) {
  if (!file) return;
  stopCamera();
  sourceMode = 'image';
  const url = URL.createObjectURL(file);
  const img = new Image();
  img.onload = () => {
    activeImage = img;
    $('viewportEmpty').classList.add('hidden');
    $('hudOverlay').classList.remove('hidden');
    runStaticEvaluation(img);
    URL.revokeObjectURL(url);
    setCaption(`Evaluated uploaded photo: ${file.name}`);
  };
  img.src = url;
}

async function toggleAutoPark() {
  if (engine.active) {
    engine.stop();
    await esp.stop();
    updateMainButton();
    syncConnChip();
    setCaption('AI Auto Park stopped — motors disarmed.');
    return;
  }

  if (sourceMode === 'none') {
    loadSampleZone('far_left');
  }

  syncConnChip();
  try {
    await esp.setConfig({ maxPwm: Number($('maxPwm').value) }).catch(() => {});
    await esp.arm();
  } catch {
    setCaption('Cannot reach ESP32 #1 Server (192.168.4.1). Connect phone to Wi-Fi KENNY-Park-AP or switch to Mock.');
    return;
  }

  engine.start();
  updateMainButton();
  pollConnection();
  setCaption('Auto Park active — sending parking commands to ESP32 #1 Server (relayed to ESP32 #2 Client).');

  if (sourceMode === 'image' && activeImage) {
    runStaticEvaluation(activeImage);
  }
}

function bindEvents() {
  $('btnStartCamera').addEventListener('click', startCamera);
  $('btnSwitchCam').addEventListener('click', startCamera);
  $('btnTrySamples').addEventListener('click', () => loadSampleZone(ZONE_ORDER[0]));
  $('btnNextSample').addEventListener('click', () => {
    sampleIdx = (sampleIdx + 1) % ZONE_ORDER.length;
    loadSampleZone(ZONE_ORDER[sampleIdx]);
  });

  $('btnUploadPhoto').addEventListener('click', () => $('photoInput').click());
  $('photoInput').addEventListener('change', (e) => handleUploadedPhoto(e.target.files?.[0]));

  $('btnMainAction').addEventListener('click', toggleAutoPark);

  document.querySelectorAll('.seg-btn[data-fit]').forEach((btn) => {
    btn.addEventListener('click', () => {
      selectedFit = btn.dataset.fit;
      document.querySelectorAll('.seg-btn[data-fit]').forEach((b) => b.classList.toggle('active', b === btn));
      const p = AI_PROFILES[selectedFit];
      $('confThreshold').value = Math.round(p.confThreshold * 100);
      $('lblConfVal').textContent = `${Math.round(p.confThreshold * 100)}%`;
      $('lblFitSummary').textContent = `${p.label} (conf ≥ ${Math.round(p.confThreshold * 100)}%)`;
      if (sourceMode === 'image' && activeImage && lastPred) {
        applyDecision(lastPred, lastAruco, lastTape, true, activeImage);
      }
    });
  });

  const openSettings = () => $('settingsBackdrop').classList.add('open');
  const closeSettings = () => $('settingsBackdrop').classList.remove('open');
  $('btnOpenSettings').addEventListener('click', openSettings);
  $('btnConnChip').addEventListener('click', openSettings);
  $('btnCloseSettings').addEventListener('click', closeSettings);
  $('settingsBackdrop').addEventListener('click', (e) => {
    if (e.target === $('settingsBackdrop')) closeSettings();
  });

  $('connMode').addEventListener('change', syncConnChip);
  $('espUrl').addEventListener('change', syncConnChip);
  $('targetDistCm').addEventListener('input', (e) => {
    $('lblDistVal').textContent = `${e.target.value} cm`;
    if (sourceMode === 'image' && activeImage && lastPred) {
      applyDecision(lastPred, lastAruco, lastTape, true, activeImage);
    }
  });
  $('tapeThresh').addEventListener('input', (e) => {
    $('lblTapeVal').textContent = e.target.value;
    if (sourceMode === 'image' && activeImage) runStaticEvaluation(activeImage);
  });
  $('confThreshold').addEventListener('input', (e) => {
    $('lblConfVal').textContent = `${e.target.value}%`;
    if (sourceMode === 'image' && activeImage && lastPred) {
      applyDecision(lastPred, lastAruco, lastTape, true, activeImage);
    }
  });
  const applyPwmCap = async (rawVal, pushToEsp = false) => {
    const val = Math.max(60, Math.min(255, Number(rawVal) || 140));
    $('maxPwm').value = String(val);
    $('quickPwm').value = String(val);
    $('lblPwmVal').textContent = String(val);
    $('lblQuickPwm').textContent = `${val} / 255`;
    if (sourceMode === 'image' && activeImage && lastPred) {
      applyDecision(lastPred, lastAruco, lastTape, true, activeImage);
    }
    if (pushToEsp) {
      syncConnChip();
      try {
        const res = await esp.setConfig({ maxPwm: val });
        $('manualStatus').textContent = `PWM limit applied to both ESP32s: ${res.max_pwm} / 255`;
      } catch {
        $('manualStatus').textContent = `PWM set to ${val} (connect to KENNY-Park-AP to push to ESP32s).`;
      }
    }
  };

  $('maxPwm').addEventListener('input', (e) => applyPwmCap(e.target.value, false));
  $('maxPwm').addEventListener('change', (e) => applyPwmCap(e.target.value, true));
  $('quickPwm').addEventListener('input', (e) => applyPwmCap(e.target.value, false));
  $('quickPwm').addEventListener('change', (e) => applyPwmCap(e.target.value, true));

  // Motor side selector (Left ESP1 / Both / Right ESP2)
  const SIDE_LABELS = {
    left: 'Left Only (ESP32 #1 Server)',
    both: 'Both (Left + Right 4WD)',
    right: 'Right Only (ESP32 #2 Client)',
  };
  document.querySelectorAll('.seg-btn[data-motor-side]').forEach((btn) => {
    btn.addEventListener('click', () => {
      selectedMotorSide = btn.dataset.motorSide;
      document.querySelectorAll('.seg-btn[data-motor-side]').forEach((b) => b.classList.toggle('active', b === btn));
      $('lblMotorSide').textContent = SIDE_LABELS[selectedMotorSide] || selectedMotorSide;
      $('manualStatus').textContent = `Active channel: ${SIDE_LABELS[selectedMotorSide]}. Hold Forward/Reverse to test.`;
    });
  });

  // Manual D-pad command sender (feeds 300 ms ESP32 watchdog while held)
  document.querySelectorAll('#aiDpad button').forEach((btn) => {
    const startMove = async (ev) => {
      ev.preventDefault();
      if (engine.active) {
        engine.stop();
        updateMainButton();
      }
      if (btn.dataset.stop === '1') {
        manualCmd = { v: 0, w: 0, active: false };
        await esp.stop();
        $('teleLeftPwm').textContent = '0';
        $('teleRightPwm').textContent = '0';
        $('manualStatus').textContent = 'STOP sent — both ESP32s disarmed.';
        return;
      }
      syncConnChip();
      if (!esp.armed) {
        try {
          await esp.setConfig({ maxPwm: Number($('maxPwm').value) }).catch(() => {});
          await esp.arm();
        } catch {
          $('manualStatus').textContent = 'Cannot reach ESP32 #1 Server (192.168.4.1). Connect to KENNY-Park-AP or switch to Mock.';
          return;
        }
      }
      let v = Number(btn.dataset.v) || 0;
      let w = Number(btn.dataset.w) || 0;
      // When testing a single side, Left/Right buttons also spin that side fwd/rev cleanly
      if (selectedMotorSide !== 'both' && v === 0 && w !== 0) {
        v = w > 0 ? 0.55 : -0.55;
        w = 0;
      }
      manualCmd = { v, w, active: true };
      try {
        const res = await esp.drive(v, w, { side: selectedMotorSide, cmd: `manual_${selectedMotorSide}` });
        if (res) {
          $('teleLeftPwm').textContent = `${res.left_pwm}`;
          $('teleRightPwm').textContent = `${res.right_pwm}`;
        }
        $('manualStatus').textContent = `Sending [${selectedMotorSide.toUpperCase()}] v=${v.toFixed(2)}, w=${w.toFixed(2)}`;
      } catch {
        $('manualStatus').textContent = 'Command failed — check ESP32 Wi-Fi connection.';
      }
    };
    const endMove = (ev) => {
      ev.preventDefault();
      if (!manualCmd.active) return;
      manualCmd = { v: 0, w: 0, active: false };
      if (esp.armed) {
        esp.drive(0, 0, { side: selectedMotorSide, cmd: 'manual_stop' }).catch(() => {});
      }
      $('teleLeftPwm').textContent = '0';
      $('teleRightPwm').textContent = '0';
      $('manualStatus').textContent = `Released [${selectedMotorSide.toUpperCase()}] — motors idle.`;
    };
    btn.addEventListener('pointerdown', startMove);
    btn.addEventListener('pointerup', endMove);
    btn.addEventListener('pointercancel', endMove);
    btn.addEventListener('pointerleave', endMove);
  });

  // 100 ms manual heartbeat so held commands never trip the 300 ms ESP32 watchdog
  setInterval(() => {
    if (esp.armed && !engine.active && manualCmd.active) {
      esp.drive(manualCmd.v, manualCmd.w, { side: selectedMotorSide, cmd: `manual_${selectedMotorSide}` }).catch(() => {});
    }
  }, 100);

  document.addEventListener('visibilitychange', () => {
    if (document.hidden && (engine.active || esp.armed)) {
      engine.stop();
      esp.stop().catch(() => {});
      updateMainButton();
    }
  });
}

function enableControls(loadMs, modeLabel) {
  modelReady = true;
  $('modelLoadTitle').textContent = 'AI + Line + ArUco Ready';
  $('modelLoadDesc').textContent = `Loaded in ${loadMs.toFixed(0)} ms (${modeLabel}). Native 60 FPS camera + Line-First bay fit.`;
  ['btnStartCamera', 'btnTrySamples', 'btnSwitchCam', 'btnUploadPhoto', 'btnNextSample', 'btnMainAction']
    .forEach((id) => { $(id).disabled = false; });
  setCaption('Ready — smooth GPU camera preview + background AI worker enabled.');
}

async function init() {
  buildZoneGrid();
  bindEvents();
  syncConnChip();
  pollConnection();
  setInterval(pollConnection, 1500);

  // Prefer ES Module Web Worker so AI inference NEVER blocks mobile camera/UI thread
  try {
    worker = new Worker(new URL('./ai_worker.js', import.meta.url), { type: 'module' });
    worker.onmessage = (ev) => {
      const msg = ev.data;
      if (!msg) return;
      if (msg.type === 'ready') {
        enableControls(msg.loadMs, 'Web Worker');
      } else if (msg.type === 'prediction') {
        workerBusy = false;
        lastPred = msg.result;
        const staticImg = msg.isSingleStatic ? pendingStaticImage : null;
        if (msg.isSingleStatic || sourceMode === 'camera') {
          applyDecision(msg.result, lastAruco, lastTape, msg.isSingleStatic, staticImg);
        }
      } else if (msg.type === 'error') {
        workerBusy = false;
        if (!modelReady) {
          // Worker failed to load — seamlessly fall back to main-thread model
          worker.terminate();
          worker = null;
          loadFallbackModel();
        }
      }
    };
    worker.onerror = () => {
      workerBusy = false;
      if (!modelReady && worker) {
        worker.terminate();
        worker = null;
        loadFallbackModel();
      }
    };
    worker.postMessage({ type: 'load', manifestUrl: '../models/mobilenetv3_zone.json' });
  } catch {
    worker = null;
    await loadFallbackModel();
  }
}

async function loadFallbackModel() {
  try {
    const t0 = performance.now();
    await fallbackModel.load('./models/mobilenetv3_zone.json');
    enableControls(performance.now() - t0, 'Main Thread');
  } catch (err) {
    $('modelLoadTitle').textContent = 'Model Load Failed';
    $('modelLoadDesc').textContent = err.message;
    setCaption(`Failed to load AI model: ${err.message}`);
  }
}

init();
