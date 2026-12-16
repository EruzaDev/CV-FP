# CV-FP — Dual-ESP32 Autonomous ArUco + Black-Tape Parking Robot

Autonomous 4WD parking system recreated from `Kenny---Automotive-self-driving-trash-can` using **two ESP32-WROOM-32 controllers** (one per side, connected via Wi-Fi UDP) and a **robot-mounted phone computer vision app** (Web + Capacitor Android).

## System Architecture

```text
+------------------------------------------------------+
| Phone CV App (Mounted on Robot, Angled Forward/Down) |
|  - Offline js-aruco2: direction + pinhole distance   |
|  - Floor-ROI CV: square black electrical tape align  |
|  - Autonomous Parking FSM + Model Performance Fit    |
+--------------------------+---------------------------+
                           | Wi-Fi HTTP API (http://192.168.4.1)
                           v
+------------------------------------------------------+
| Master ESP32 (Left Side L298N + Encoders)            |
|  - Wi-Fi AP: KENNY-Park-AP (192.168.4.1)             |
|  - CORS-enabled HTTP API (/api/arm, /drive, /stop)   |
|  - 300 ms safety watchdog + differential PWM mixer   |
+--------------------------+---------------------------+
                           | Wi-Fi UDP Port 4210 (192.168.4.2)
                           v
+------------------------------------------------------+
| Slave ESP32 (Right Side L298N + Encoders)            |
|  - Joins KENNY-Park-AP as STA (192.168.4.2)          |
|  - Receives P <seq> <p0> <p1> / ARM / STOP over UDP  |
|  - Sends 10 Hz encoder/PWM telemetry + 350 ms WDT    |
+------------------------------------------------------+
```

## Project Layout

- `firmware/common/kenny_protocol.h` — Shared C++17 differential-drive mixer, lease/sequence/watchdog state machine, and UDP packet codec.
- `firmware/kenny_master_api/` — Arduino-ESP32 3.x Master sketch (Wi-Fi AP + HTTP API + Left-side L298N/encoders + UDP bridge to Slave).
- `firmware/kenny_slave_side/` — Arduino-ESP32 3.x Slave sketch (Wi-Fi STA + Right-side L298N/encoders + UDP telemetry & watchdog).
- `app/` — Mobile-first Web/Capacitor CV app:
  - `app/vendor/` — Offline vendored `js-aruco2` & OpenCV 4x4/5x5/6x6 dictionaries (copied from Kenny).
  - `app/js/aruco_tracker.js` — ArUco detection, pinhole distance (`cm`), bearing, skew, and configurable approach direction (`front`, `left`, `right`, `custom`).
  - `app/js/tape_detector.js` — Adaptive-luminance floor-ROI detector for the square black electrical tape boundaries and tilt angle.
  - `app/js/parking_controller.js` — Autonomous Parking FSM (`SEARCH_ARUCO` → `APPROACH_ARUCO` → `ALIGN_TAPE` → `FINAL_PARK` → `PARKED`) with selectable **Model Performance Fit** profiles (`Strict`, `Balanced`, `Forgiving`).
  - `app/js/esp32_client.js` — Master ESP32 HTTP client + built-in Mock ESP32 backend.
  - `app/js/main.js` — Camera pipeline, photo fallback, manual D-pad, and built-in interactive perspective simulator.
- `scripts/dev_server.py` — Local static + `--mock-esp32` API server (optional `--https` for live browser camera testing).
- `docs/WIRING_AND_SETUP.md` — Verified 2-ESP32 + L298N + encoder pinout, flashing instructions, Capacitor Android build steps, and calibration guide.
- `tests/` — Host C++17 ASan/UBSan protocol tests and Python mock-API integration tests.

## Quick Start (Try Without Hardware)

```bash
python3 scripts/dev_server.py --mock-esp32 --port 8080
```

Open `http://localhost:8080/` in your browser:
1. Click **Start Simulator** (automatically switches to Built-in Mock ESP32 and renders a real scannable ArUco marker + black electrical tape square).
2. Choose an **ArUco Approach Direction** and **Model Performance Fit** profile.
3. Click **Start Auto Park** to watch the CV tracker, black-tape detector, and parking FSM drive and park autonomously.

## Running Tests

```bash
g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  tests/test_protocol.cpp -o /tmp/cvfp-protocol-test && /tmp/cvfp-protocol-test

python3 tests/test_dev_server.py
```

See [docs/WIRING_AND_SETUP.md](docs/WIRING_AND_SETUP.md) for full hardware wiring, ESP32 flashing, Capacitor APK wrapping, and CV calibration instructions.
