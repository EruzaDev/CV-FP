# Hardware Wiring, Flashing & CV Calibration Guide

## 1. Dual-ESP32 + L298N Pinout (From Kenny)

Both classic 38-pin **ESP32-WROOM-32** boards use the exact same verified GPIO layout from `Kenny---Automotive-self-driving-trash-can/docs/ESP32_MOTOR_WIRING.md`:

- **Master ESP32** (`MASTER_SIDE = 'L'`): controls **Left Rear (M1 / OUT1–OUT2)** and **Left Front (M2 / OUT3–OUT4)**, hosts Wi-Fi AP `KENNY-Park-AP` (`192.168.4.1`), and serves the HTTP API on port `80`.
- **Slave ESP32** (`SLAVE_SIDE = 'R'`): controls **Right Front (M1 / OUT1–OUT2)** and **Right Rear (M2 / OUT3–OUT4)**, connects to `KENNY-Park-AP` as static IP `192.168.4.2`, and exchanges motor/telemetry packets with Master on UDP port `4210`.

### Motor Control Pins (Repeat on Both ESP32s)

| ESP32 GPIO | L298N Pin | Function |
| --- | --- | --- |
| GPIO32 | ENA | Motor 1 PWM (20 kHz, 8-bit) + 10 kΩ pull-down to GND |
| GPIO23 | IN1 | Motor 1 direction A |
| GPIO13 | IN2 | Motor 1 direction B |
| GPIO27 | ENB | Motor 2 PWM (20 kHz, 8-bit) + 10 kΩ pull-down to GND |
| GPIO19 | IN3 | Motor 2 direction A |
| GPIO4 | IN4 | Motor 2 direction B |
| GND | GND | Shared common ground across both ESP32s, L298Ns, encoders, and 12 V return |

> Remove both **ENA** and **ENB** jumpers on each L298N before connecting GPIO32/GPIO27.
> Per `kenny_side_v3_adjustable.ino`, the Left board (`'L'`) automatically inverts M1 direction polarity in firmware.

### Quadrature Encoder Pins (Repeat on Both ESP32s)

| Encoder Signal | ESP32 GPIO | Notes |
| --- | --- | --- |
| Motor 1 A | GPIO34 | Input-only (no internal pull-up) |
| Motor 1 B | GPIO25 | |
| Motor 2 A | GPIO18 | |
| Motor 2 B | GPIO21 | |
| Encoder VCC / GND | 3.3 V / Shared GND | Confirm encoder supply rating; never feed 12 V |

### Noise Suppression & Power Checklist
- Two **10 kΩ** pull-down resistors per side on `ENA` (GPIO32) and `ENB` (GPIO27) to GND so motors stay off during ESP32 boot.
- One **1,000 µF / 50 V** electrolytic capacitor across each L298N `+12V (VS)` and `GND`.
- One **100 nF (104)** ceramic capacitor across each motor's two power terminals (4 total).
- Always test first with **all 4 wheels raised off the floor**!

---

## 2. Flashing Master & Slave ESP32s

Requirements: **Arduino IDE** (or `arduino-cli`) with **esp32 by Espressif Systems 3.x** (`3.3.12` tested in Kenny) and board **ESP32 Dev Module**.

1. **Flash Master ESP32 (Left side)**:
   - Open `firmware/kenny_master_api/kenny_master_api.ino` (keep `config.h` and `kenny_protocol.h` beside it).
   - Optionally set `REQUIRE_SLAVE_ONLINE = true` in `config.h` once both boards are tested together.
   - Upload and verify Serial Monitor (`115200 baud`) prints:
     `KENNY MASTER API READY | Side=L | AP=KENNY-Park-AP | IP=192.168.4.1 | UDP=4210`
2. **Flash Slave ESP32 (Right side)**:
   - Open `firmware/kenny_slave_side/kenny_slave_side.ino` (keep `config.h` and `kenny_protocol.h` beside it).
   - Upload and verify Serial Monitor (`115200 baud`) prints:
     `KENNY SLAVE SIDE READY | Side=R | Joining=KENNY-Park-AP | StaticIP=192.168.4.2 | UDP=4210`
3. **Verify Wi-Fi Link**:
   - Connect your phone or laptop to Wi-Fi **`KENNY-Park-AP`** (password: **`KennyPark!2026`**).
   - Open `http://192.168.4.1/api/status` — confirm `"slave_online": true`.

---

## 3. Running the Phone CV App

### Option A: Capacitor Android App (Recommended for Live Camera + HTTP ESP32)
Mobile browsers block live camera (`getUserMedia`) on non-HTTPS origins like `http://192.168.4.1`, while Capacitor Android allows live rear camera + cleartext HTTP to the ESP32 AP simultaneously.

```bash
npm install
npx cap add android
npx cap sync android
npx cap open android   # Build & install APK onto your Android phone
```

### Option B: Local HTTPS Dev Server (Phone Browser)
```bash
python3 scripts/dev_server.py --https --port 8443
```
Connect the phone and laptop to the same network, open `https://<laptop-ip>:8443/`, accept the self-signed certificate warning, and point **Master ESP32 API URL** to `http://192.168.4.1` (or test with `--mock-esp32` on the laptop).

---

## 4. ArUco & Black Electrical Tape Calibration

1. **Print an ArUco marker** from `DICT_4X4_50` (default ID `0`) and measure its black outer square width in centimeters (e.g., `10.0 cm`). Enter that exact size in **CV & Fit → ArUco Size (cm)**.
2. **Calibrate Focal Length (`focalPx`)**:
   - Place the robot at an exact measured distance (e.g., `50 cm`) straight in front of the ArUco marker.
   - Adjust the **Focal Length (px)** slider until the HUD **ArUco Dist** reads `50.0 cm`.
3. **Set ArUco Approach Direction**:
   - Use **ArUco Approach Direction** (`Straight Front`, `Left of Marker`, `Right of Marker`, or `Custom Offset`) to define where the robot aims relative to the marker.
   - Set **Target Park Dist (cm)** to the exact distance from the ArUco where the robot sits centered inside the black electrical tape square.
4. **Tune Black Electrical Tape Detection**:
   - Lay a square of matte black electrical tape on a contrasting floor around the parking zone.
   - Open **CV & Fit** and adjust **Tape Darkness Cap** and **Tape Contrast Margin** until the amber overlay cleanly highlights only the tape strips and the blue/green lines lock onto the left, right, and front tape edges.
5. **Fit Parking Tolerance to Your Robot's Model Performance**:
   - Start with **Forgiving / Fast Park** or **Balanced** while testing wheel traction and L298N PWM response.
   - Tighten to **Strict / High Precision** (or adjust distance/lateral/angle tolerances and **Creep Park Speed** sliders individually) once motor response and lighting are consistent.

---

## 5. Master ESP32 HTTP API Reference

| Endpoint | Method | Parameters / Response |
| --- | --- | --- |
| `/api/health` | `GET` | `{ ok, role, side, armed, slave_online, uptime_ms }` |
| `/api/status` | `GET` | Full 4-wheel PWM, encoder counts/errors, faults, lease, slave age |
| `/api/arm` | `POST` | Arms Master & Slave; returns `{ ok, lease, max_pwm, slave_online }` |
| `/api/drive` | `POST` | Form/query: `lease`, `seq`, `v` (`-1..1`), `w` (`-1..1`); feeds 300 ms WDT |
| `/api/stop` | `POST` | Urgent stop & disarm on Master and Slave (no lease required) |
| `/api/config` | `POST` | `max_pwm` (`60..255`), `zero_encoders=1` |
