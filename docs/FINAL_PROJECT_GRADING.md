# Final Project Grading Package — ParkPilot (CV-FP)
## Dual-ESP32 Autonomous ArUco & Black-Tape Parking Robot

**Project Name:** ParkPilot (`CV-FP` / `kenny-cv-park`)  
**Repository:** `https://github.com/EruzaDev/CV-FP`  
**Platform:** Mobile Computer Vision App (HTML5 Canvas / ES Modules / Capacitor 6 Android APK) + Dual ESP32-WROOM-32 Embedded Controllers (Arduino-ESP32 3.x, C++17)  
**Deliverable APK:** `releases/kenny-cv-park-debug.apk` (Android Debug Build, Pink UI Theme)

---

## 1. Executive Summary & Abstract

**ParkPilot (CV-FP)** is an autonomous 4-wheel-drive (4WD) bay-parking robot that combines **offline smartphone computer vision** with a **distributed dual-ESP32 motor control architecture**. Rather than relying on expensive LiDAR, ultrasonic arrays, or cloud inference, the system mounts a standard Android smartphone on the robot chassis angled forward and downward toward the floor.

The phone runs a real-time dual-stage computer vision pipeline completely offline:
1. **Long-to-Mid-Range Guidance (ArUco Fiducial Tracking):** Detects an ArUco marker (`4×4`, `5×5`, or `6×6` dictionaries via vendored `js-aruco2`) to estimate metric distance via a pinhole camera model, horizontal bearing error, and perspective skew across configurable approach directions (`Left`, `Center`, `Right`, or `Custom`).
2. **Close-Range Precision Alignment (Black Electrical Tape Detection):** Segments a floor-level square black electrical tape parking bay inside a lower-frame Region of Interest (ROI) using adaptive luminance thresholding, computing lateral centering error and front-bar heading tilt angle.

A 5-state **Autonomous Parking Finite State Machine (FSM)** fuses both visual cues and streams normalized velocity commands `(v, w)` over Wi-Fi HTTP to a **Master ESP32** (Left-side drivetrain), which mixes differential PWM commands and synchronizes with a **Slave ESP32** (Right-side drivetrain) over low-latency Wi-Fi UDP (`port 4210`) under strict lease, sequence-number, and hardware watchdog safety guarantees.

---

## 2. Problem Statement & Project Objectives

### Problem Statement
Small-scale autonomous mobile robots typically require either costly depth sensors (LiDAR/RGB-D) or heavy onboard single-board computers (Raspberry Pi / Jetson) to perform accurate bay parking. Conversely, simple line-following or single-microcontroller setups lack global target localization, precision heading alignment, and fail-safe wireless telemetry.

### Core Objectives
1. **Offline Mobile Computer Vision:** Perform real-time ArUco marker pose/distance estimation and floor-level black-tape boundary detection directly on a smartphone with zero internet dependency.
2. **Sensor-Fused Autonomous Parking:** Implement a closed-loop FSM that transitions smoothly from coarse fiducial approach to fine tape-square alignment with selectable precision profiles (`Quick`, `Balanced`, `Precise`).
3. **Distributed Dual-ESP32 Actuation:** Split 4WD L298N motor control and quadrature encoder feedback across two ESP32-WROOM-32 microcontrollers synchronized over a dedicated local Wi-Fi AP + UDP link.
4. **Safety-First Control Protocol:** Enforce single-operator leases, monotonic sequence numbers, curvature-preserving differential mixing, and dual-board watchdog timers (`300 ms` Master / `350 ms` Slave) to prevent runaway motion.
5. **Hardware-Free Verification & Mobile Deployment:** Provide a built-in interactive 3D-perspective CV simulator, automated host C++17 & Python API tests, and a compiled Android APK via Capacitor 6.

---

## 3. System Architecture

```mermaid
flowchart TD
    subgraph Phone["Phone CV App (ParkPilot — Web / Capacitor Android APK)"]
        CAM["Rear Camera / 3D Perspective Demo Simulator"]
        ARUCO["ArucoTracker (Offline js-aruco2)\nPinhole Distance + Bearing + Approach Offset"]
        TAPE["TapeDetector (Floor ROI)\nAdaptive Luminance + Lateral & Tilt Angle"]
        FSM["ParkingController FSM\nSEARCH -> APPROACH -> ALIGN -> FINAL_PARK -> PARKED"]
        CLIENT["ESP32Client (HTTP POST / Built-in Mock)"]
        CAM --> ARUCO
        CAM --> TAPE
        ARUCO --> FSM
        TAPE --> FSM
        FSM --> CLIENT
    end

    CLIENT -- "Wi-Fi HTTP API\nhttp://192.168.4.1\n/api/arm, /api/drive, /api/stop" --> MASTER

    subgraph Master["Master ESP32-WROOM-32 (Left Side)"]
        AP["Wi-Fi AP: KENNY-Park-AP (192.168.4.1)"]
        API["CORS HTTP Server + ControlState\nLease, Sequence, 300 ms Watchdog"]
        MIX["Differential PWM Mixer\nLeft = v - w, Right = v + w"]
        L_DRV["Left L298N (M1 Rear, M2 Front)\n20 kHz 8-bit PWM + Quadrature Encoders"]
        AP --> API --> MIX --> L_DRV
    end

    MIX -- "Wi-Fi UDP Port 4210\nP <seq> <p0> <p1> / ARM / STOP" --> SLAVE
    SLAVE -- "10 Hz UDP Telemetry\nS <up> <arm> <seq> <c0> <c1> <e0> <e1> <p0> <p1>" --> API

    subgraph Slave["Slave ESP32-WROOM-32 (Right Side)"]
        STA["Wi-Fi STA (192.168.4.2)\n350 ms Watchdog"]
        R_DRV["Right L298N (M1 Front, M2 Rear)\n20 kHz 8-bit PWM + Quadrature Encoders"]
        STA --> R_DRV
    end
```

---

## 4. Hardware Specifications & Wiring Reference

### 4.1 Bill of Materials (Core Electronics)
| Component | Qty | Role / Specification |
| --- | --- | --- |
| ESP32-WROOM-32 (38-pin) | 2 | Master (`Side L`, Wi-Fi AP + HTTP) & Slave (`Side R`, Wi-Fi STA + UDP) |
| L298N Dual H-Bridge Motor Driver | 2 | Independent Left & Right 2-channel motor actuation (20 kHz, 8-bit PWM) |
| DC Gear Motors with Quadrature Encoders | 4 | 4WD skid-steer chassis with dual-channel wheel encoder feedback |
| 10 kΩ Pull-Down Resistors | 4 | Pull `ENA` (GPIO32) and `ENB` (GPIO27) low on both boards during boot |
| 1,000 µF / 50 V Electrolytic Capacitors | 2 | Bulk decoupling across each L298N `+12V (VS)` and `GND` |
| 100 nF (104) Ceramic Capacitors | 4 | Motor brush EMI suppression across each motor's power terminals |
| Android Smartphone | 1 | Mounted angled forward/down; runs `ParkPilot` APK (`com.cvfp.kennypark`) |
| 12 V Battery Pack + Logic Regulators | 1 | Powers motors (`12 V`) and logic/encoders (`3.3 V` / `5 V`, shared GND) |

### 4.2 Verified GPIO Pinout (Identical on Master & Slave ESP32s)
| Subsystem | Signal | ESP32 GPIO | Notes |
| --- | --- | --- | --- |
| **Motor 1 (L298N)** | `ENA` | `GPIO32` | 20 kHz 8-bit PWM + 10 kΩ pull-down to GND (remove jumper) |
| **Motor 1 (L298N)** | `IN1` / `IN2` | `GPIO23` / `GPIO13` | Direction control (Master `'L'` inverts M1 polarity in firmware) |
| **Motor 2 (L298N)** | `ENB` | `GPIO27` | 20 kHz 8-bit PWM + 10 kΩ pull-down to GND (remove jumper) |
| **Motor 2 (L298N)** | `IN3` / `IN4` | `GPIO19` / `GPIO4` | Direction control |
| **Encoder 1** | Channel A / B | `GPIO34` / `GPIO25` | `GPIO34` is input-only (no internal pull-up); supply 3.3 V |
| **Encoder 2** | Channel A / B | `GPIO18` / `GPIO21` | Quadrature counting + error tracking |

---

## 5. Computer Vision Methodology

### 5.1 ArUco Fiducial Marker Tracker (`app/js/aruco_tracker.js`)
- **Library:** Offline vendored `js-aruco2` (`cv.js`, `aruco.js`) supporting `4×4 (50/100)`, `5×5 (100)`, and `6×6 (100)` dictionaries with `maxHammingDistance = 1`.
- **Target Selection:** Filters by configured `targetMarkerId` (default `0`, or `-1` for any marker) and selects the largest detected marker by shoelace polygon area.
- **Center & Apparent Size:** Computes true perspective center via diagonal intersection of corners `(a, c)` and `(b, d)`, and average edge length $s_{\text{px}}$ across all four sides.
- **Pinhole Distance Estimation:**
  $$Z_{\text{cm}} = \frac{W_{\text{real}} \cdot f_{\text{px}}}{s_{\text{px}}}$$
  where $W_{\text{real}}$ is the physical marker width (default `10 cm`) and $f_{\text{px}}$ is the calibrated camera focal length (default `580 px`).
- **Configurable Approach Direction & Bearing Error:**
  - Normalized horizontal offset: $x_{\text{raw}} = \frac{c_x - W/2}{W/2} \in [-1, 1]$
  - Approach target offset $x_{\text{des}}$: `Center (front) = 0`, `Left = +0.22`, `Right = -0.22`, `Custom ∈ [-0.45, +0.45]`
  - Steering bearing error: $e_{\text{bearing}} = x_{\text{raw}} - x_{\text{des}}$
  - Perspective yaw proxy: $\text{skew} = \frac{L_{\text{left}} - L_{\text{right}}}{\max(L_{\text{left}}, L_{\text{right}}, 1)}$

### 5.2 Floor-ROI Black Electrical Tape Detector (`app/js/tape_detector.js`)
- **Region of Interest (ROI):** Lower floor band (`y ∈ [46%, 96%]`, `x ∈ [6%, 94%]`) subsampled at `step = 2` for 20+ FPS mobile execution.
- **Adaptive Luminance Thresholding:**
  - Integer-weighted Rec.601 luminance: $Y = (77R + 150G + 29B) \gg 8$
  - Dynamic threshold: $T_{\text{adapt}} = \min(T_{\text{abs}}, \max(20, \bar{Y}_{\text{ROI}} - M_{\text{contrast}}))$ (defaults: $T_{\text{abs}} = 85$, $M_{\text{contrast}} = 35$).
- **Boundary & Tilt Extraction:**
  - **Left/Right Bay Borders:** 3-column sliding-window peak detection in left and right ROI halves (`minColVotes = max(4, 14% of rows)`), requiring minimum box width $\ge 18\%$ of ROI columns.
  - **Front/Stop Horizontal Bar:** 3-row sliding-window peak detection (`minRowVotes = max(6, 20% of cols)`).
  - **Heading Tilt Angle:** Splits dark pixels in a $\pm 6$-row band around the horizontal bar into left and right halves, computes centroids $(x_L, y_L)$ and $(x_R, y_R)$, and calculates:
    $$\theta_{\text{err}} = \text{atan2}(y_R - y_L,\; x_R - x_L) \cdot \frac{180^\circ}{\pi}$$
- **Confidence Scoring (`0.0 – 1.0`):** Validated when tape coverage is in `(1.5%, 65%)`: `+0.55` for both side borders, `+0.35` for front bar, `+0.10` for ideal coverage `[3%, 45%]`. Detection triggers at `confidence ≥ 0.35`.

---

## 6. Autonomous Parking FSM & Performance Profiles

Implemented in `app/js/parking_controller.js`:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCH_ARUCO: Start Auto Park
    SEARCH_ARUCO --> APPROACH_ARUCO: Target ArUco locked (3 consecutive frames)
    APPROACH_ARUCO --> ALIGN_TAPE: Distance <= targetDist + 35 cm
    ALIGN_TAPE --> FINAL_PARK: Aligned & |distErr| <= 2.2 * distTol
    FINAL_PARK --> PARKED: distOk & latOk & angOk for holdFrames
    APPROACH_ARUCO --> LOST_TARGET: Lost > 12 frames
    ALIGN_TAPE --> LOST_TARGET: Lost both > 10 frames
    FINAL_PARK --> LOST_TARGET: Lost both > 8 frames
    LOST_TARGET --> APPROACH_ARUCO: ArUco re-acquired
    LOST_TARGET --> SEARCH_ARUCO: Timeout > 25 frames
    PARKED --> IDLE: Stop & Disarm
```

### Sensor Fusion & Control Laws
- **Approach (`APPROACH_ARUCO`):** Proportional steering $w = \text{clamp}(-1.35 \cdot e_{\text{bearing}}, -0.75, 0.75)$ with turn-speed attenuation $\text{turnPenalty} = \max(0.25, 1 - 1.1|e_{\text{bearing}}|)$.
- **Tape Alignment (`ALIGN_TAPE`):** Confidence-weighted lateral fusion ($w_{\text{tape}} \in [0.35, 0.85]$) combining tape lateral offset, ArUco bearing, and tape heading tilt:
  $$w = \text{clamp}\left(-(1.2 \cdot e_{\text{lat,fused}} + 0.55 \cdot \text{clamp}(\theta_{\text{err}}/25, -1, 1)),\; -0.55,\; 0.55\right)$$
- **Deadband Suppression:** Commands with $|v| < 0.06$ or $|w| < 0.06$ are zeroed to prevent motor buzzing.
- **Parking Accuracy Score (`0–100%`):** Weighted score combining distance error (`45%`), lateral centering (`35%`), and heading angle (`20%`).

### Selectable Precision / Model Performance Fit Profiles
| Profile (UI Label) | Distance Tol (`cm`) | Lateral Tol | Angle Tol (`deg`) | Hold Frames | Approach Speed | Creep Speed | Search Speed |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Forgiving** (`Quick`) | `±8.0 cm` | `±16%` | `±10.0°` | `4` | `0.65` | `0.36` | `0.38` |
| **Balanced** (`Balanced`) | `±4.5 cm` | `±10%` | `±6.0°` | `6` | `0.55` | `0.30` | `0.34` |
| **Strict** (`Precise`) | `±2.5 cm` | `±6%` | `±4.0°` | `8` | `0.45` | `0.24` | `0.30` |

---

## 7. Distributed Communication Protocol & Safety Engineering

Defined in `firmware/common/kenny_protocol.h` (shared across Master, Slave, and host unit tests):

### 7.1 Network Topology
- **Master Wi-Fi AP:** SSID `KENNY-Park-AP`, Password `KennyPark!2026`, Static IP `192.168.4.1/24`
- **Slave Wi-Fi STA:** Static IP `192.168.4.2`, UDP Port `4210`

### 7.2 Master HTTP API (`http://192.168.4.1`)
| Endpoint | Method | Description |
| --- | :---: | --- |
| `/api/health` | `GET` | Liveness, role, side, armed state, `slave_online`, uptime |
| `/api/status` | `GET` | Full 4-wheel PWM, encoder counts/errors, fault bitmask, lease, slave age |
| `/api/arm` | `POST` | Acquires exclusive operator lease; arms Master & Slave |
| `/api/drive` | `POST` | Sends `lease`, `seq`, `v ∈ [-1,1]`, `w ∈ [-1,1]`; feeds 300 ms watchdog |
| `/api/stop` | `POST` | Immediate emergency stop & disarm (no lease required) |
| `/api/config` | `POST` | Updates `max_pwm` (`60..255`, default `140`) or zeros encoders |

### 7.3 Master ↔ Slave UDP Protocol (Port `4210`)
- **Command Packet:** `P <seq> <p0> <p1>` (plus `ARM` / `STOP` control messages)
- **Telemetry Packet (10 Hz):** `S <uptimeMs> <armed> <lastSeq> <c0> <c1> <err0> <err1> <pwm0> <pwm1>`

### 7.4 Safety & Fault Handling
- **Curvature-Preserving Differential Mixer:** Computes $L = v - w$, $R = v + w$, normalizes by $\max(|L|, |R|)$ if $> 1.0$, and clamps to `±maxPwm` (enforced range `[60, 255]`).
- **Lease & Sequence Enforcement:** Rejects commands with mismatched leases, out-of-order/replayed sequence numbers (`newerSeq` wraparound-safe), or non-finite/out-of-range floats (`FAULT_BAD_COMMAND`).
- **Dual Watchdogs:** Master disarms and stops motors if no valid `/api/drive` arrives within `300 ms` (`FAULT_WATCHDOG`); Slave independently stops if no UDP packet arrives within `350 ms`. Master tracks `SLAVE_ONLINE_TIMEOUT_MS = 1000 ms` (`FAULT_SLAVE_OFFLINE`).

---

## 8. User Interface & Mobile Packaging

- **App Name / ID:** `ParkPilot` (`com.cvfp.kennypark`) built with **Capacitor 6.2** (`webDir: app`, `androidScheme: http`, `allowMixedContent: true` so the Android WebView can access both the live rear camera and cleartext `http://192.168.4.1` simultaneously).
- **Design System:** Clean mobile-first **pink theme** (`#fdf2f8` background, `#fce7f3` muted surfaces, `#db2777` primary accent, `#3b0a26` high-contrast plum text, matching Android WebView background & HTML `theme-color`).
- **Core UI Workflow:**
  1. Live camera/demo viewfinder with minimal floating status pills and 3-step visual progress (`1 Locate` → `2 Align` → `3 Parked`).
  2. One-tap **Approach Direction** (`Left` / `Center` / `Right`) and **Parking Precision** (`Quick` / `Balanced` / `Precise`) segmented controls.
  3. Primary **Start Auto Park / Stop** CTA button + slide-over **Parking Settings** sheet (robot IP, ArUco ID/size/dictionary, focal length, tape darkness threshold, PWM speed limit, and manual D-pad reposition controls).

---

## 9. Verification & Test Results

All automated tests and the Android APK build were executed and verified on the current codebase:

| Verification Check | Command / Tool | Status | Coverage |
| --- | --- | :---: | --- |
| **C++17 Protocol & Safety Unit Tests** | `g++ -std=c++17 -Wall -Wextra -Werror tests/test_protocol.cpp` | **PASS** (`ALL PROTOCOL TESTS PASSED`) | Differential PWM mixing & curvature preservation, lease exclusivity, wraparound-safe sequence ordering, bad-command fault latching, 300 ms watchdog disarm, UDP PWM/telemetry codec |
| **Python Dev Server & Mock API Integration Tests** | `python3 tests/test_dev_server.py` | **PASS** (`ALL DEV SERVER & MOCK API TESTS PASSED`) | Static app serving, `/api/health`, `/api/arm`, `/api/drive`, `/api/status`, `/api/config`, `/api/stop`, lease/watchdog error handling |
| **Android APK Compilation** | `npx cap sync android` + `./gradlew assembleDebug` (JDK 21 / Android SDK) | **PASS** (`BUILD SUCCESSFUL`) | Produced `releases/kenny-cv-park-debug.apk` (`4.0 MB`) with synced pink UI and offline `js-aruco2` assets |

---

## 10. Live Demo Script for Grading Defense

### Option A: Zero-Hardware Live Demo (Laptop or Phone)
1. Start the local server:
   ```bash
   python3 scripts/dev_server.py --mock-esp32 --port 8080
   ```
2. Open `http://localhost:8080/` (or launch the installed `ParkPilot` Android APK).
3. Tap **Try Demo** — a real, perspective-projected scannable ArUco marker and black-tape parking square render on the canvas.
4. Select **Approach Direction** (`Left` / `Center` / `Right`) and **Parking Precision** (`Balanced` or `Precise`).
5. Tap **Start Auto Park** and narrate the live transitions:
   - `1 Locate` (`SEARCH_ARUCO` → `APPROACH_ARUCO`)
   - `2 Align` (`ALIGN_TAPE` → `FINAL_PARK` with pink-to-green lane lock)
   - `3 Parked` (`PARKED` with final accuracy score and automatic disarm)
6. Open **Settings** (gear icon) to demonstrate live calibration sliders (focal length, tape darkness, PWM limit) and the manual D-pad.

### Option B: Full Hardware Robot Demo
1. Power on Master (Left) and Slave (Right) ESP32s with wheels initially raised to confirm `slave_online: true` at `http://192.168.4.1/api/status`.
2. Connect the mounted Android phone to Wi-Fi `KENNY-Park-AP` (`KennyPark!2026`).
3. Launch `ParkPilot` APK, tap **Enable Camera**, point at the printed `DICT_4X4_50` ID `0` marker and black electrical tape square, and tap **Start Auto Park**.
4. Demonstrate emergency safety by tapping **Stop** (or disconnecting Wi-Fi to trigger the 300 ms watchdog halt).

---

## 11. Limitations & Future Work

- **Lighting Sensitivity:** Matte black tape detection depends on sufficient floor contrast; glossy floors or harsh shadows can require tuning the darkness threshold slider. Future work can add HSV/edge-gradient fusion or a lightweight CNN bay detector.
- **Monocular Scale Dependency:** Pinhole distance accuracy relies on accurate marker width entry and camera focal-length calibration; adding full PnP pose estimation (`solvePnP`) would improve accuracy at steeper oblique angles.
- **Open-Loop Wheel Slip:** Currently, encoders are reported in 10 Hz telemetry for diagnostics; closing a PID velocity loop per wheel on Master/Slave firmware using the quadrature encoders would further reduce drift on uneven floors.
