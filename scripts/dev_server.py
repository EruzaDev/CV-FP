#!/usr/bin/env python3
"""Local dev server for the Kenny CV Autonomous Parking web/Capacitor app.

Serves `app/` over HTTP (or optional self-signed HTTPS) and optionally exposes
the exact Master ESP32 HTTP API (`/api/*`) in mock mode for hardware-free testing.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import ssl
import subprocess
import tempfile
import threading
import time
import urllib.parse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
APP_DIR = ROOT_DIR / "app"

WATCHDOG_SEC = 0.300
PWM_MIN_CAP = 60
PWM_HARD_MAX = 255


def mix_differential_pwm(v_norm: float, w_norm: float, max_pwm: int) -> tuple[int, int]:
    cap = max(PWM_MIN_CAP, min(PWM_HARD_MAX, int(max_pwm)))
    left = v_norm - w_norm
    right = v_norm + w_norm
    peak = max(abs(left), abs(right))
    if peak > 1.0:
        left /= peak
        right /= peak
    lp = max(-cap, min(cap, int(round(left * cap))))
    rp = max(-cap, min(cap, int(round(right * cap))))
    return lp, rp


class MockDualEsp32:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.start_time = time.monotonic()
        self.armed = False
        self.lease = 0
        self.has_seq = False
        self.seq = 0
        self.last_cmd_time = 0.0
        self.faults = 0
        self.max_pwm = 140
        self.v = 0.0
        self.w = 0.0
        self.left_pwm = 0
        self.right_pwm = 0
        self.left_c0 = 0.0
        self.left_c1 = 0.0
        self.right_c0 = 0.0
        self.right_c1 = 0.0

    def _tick_locked(self, now: float) -> None:
        if self.armed and (now - self.last_cmd_time) >= WATCHDOG_SEC:
            self.armed = False
            self.has_seq = False
            self.lease = 0
            self.v = 0.0
            self.w = 0.0
            self.left_pwm = 0
            self.right_pwm = 0
            self.faults |= 1

    def uptime_ms(self) -> int:
        return int((time.monotonic() - self.start_time) * 1000)

    def health(self) -> dict:
        with self.lock:
            self._tick_locked(time.monotonic())
            return {
                "ok": True,
                "role": "master-mock",
                "side": "L",
                "armed": self.armed,
                "slave_online": True,
                "uptime_ms": self.uptime_ms(),
            }

    def status(self) -> dict:
        with self.lock:
            now = time.monotonic()
            self._tick_locked(now)
            return {
                "ok": True,
                "role": "master-mock",
                "master_side": "L",
                "armed": self.armed,
                "lease": self.lease,
                "faults": self.faults,
                "max_pwm": self.max_pwm,
                "uptime_ms": self.uptime_ms(),
                "slave_online": True,
                "slave_armed": self.armed,
                "slave_age_ms": 15,
                "slave_ip": "192.168.4.2",
                "cmd": {"v": round(self.v, 3), "w": round(self.w, 3), "seq": self.seq},
                "left": {
                    "m1_pwm": self.left_pwm,
                    "m2_pwm": self.left_pwm,
                    "c0": int(round(self.left_c0)),
                    "c1": int(round(self.left_c1)),
                    "err0": 0,
                    "err1": 0,
                },
                "right": {
                    "m1_pwm": self.right_pwm,
                    "m2_pwm": self.right_pwm,
                    "c0": int(round(self.right_c0)),
                    "c1": int(round(self.right_c1)),
                    "err0": 0,
                    "err1": 0,
                },
            }

    def arm(self) -> tuple[int, dict]:
        with self.lock:
            now = time.monotonic()
            self._tick_locked(now)
            if self.armed:
                return 409, {"ok": False, "error": "already_armed"}
            self.lease = random.randint(1000, 0x7FFFFFFF)
            self.armed = True
            self.has_seq = False
            self.seq = 0
            self.faults = 0
            self.v = 0.0
            self.w = 0.0
            self.left_pwm = 0
            self.right_pwm = 0
            self.last_cmd_time = now
            return 200, {
                "ok": True,
                "lease": self.lease,
                "max_pwm": self.max_pwm,
                "slave_online": True,
            }

    def drive(self, params: dict[str, str]) -> tuple[int, dict]:
        try:
            lease = int(params["lease"])
            seq = int(params["seq"])
            v = float(params["v"])
            w = float(params["w"])
            if lease < 0 or seq < 0 or seq > 0xFFFFFFFF:
                raise ValueError("out of range")
        except (KeyError, ValueError):
            return 400, {"ok": False, "error": "invalid_params"}

        with self.lock:
            now = time.monotonic()
            self._tick_locked(now)
            if not self.armed or lease == 0 or lease != self.lease:
                return 409, {"ok": False, "error": "drive_rejected"}
            if not (math.isfinite(v) and math.isfinite(w)) or abs(v) > 1.001 or abs(w) > 1.001:
                self.armed = False
                self.lease = 0
                self.v = 0.0
                self.w = 0.0
                self.left_pwm = 0
                self.right_pwm = 0
                self.faults |= 2
                return 409, {"ok": False, "error": "drive_rejected"}
            if self.has_seq:
                delta = (seq - self.seq) & 0xFFFFFFFF
                if delta == 0 or delta >= 0x80000000:
                    return 409, {"ok": False, "error": "drive_rejected"}

            v = max(-1.0, min(1.0, v))
            w = max(-1.0, min(1.0, w))
            self.has_seq = True
            self.seq = seq
            self.last_cmd_time = now
            self.v = v
            self.w = w
            lp, rp = mix_differential_pwm(v, w, self.max_pwm)
            self.left_pwm = lp
            self.right_pwm = rp
            self.left_c0 += lp * 0.15
            self.left_c1 += lp * 0.15
            self.right_c0 += rp * 0.15
            self.right_c1 += rp * 0.15
            return 200, {"ok": True, "left_pwm": lp, "right_pwm": rp, "seq": seq}

    def stop(self) -> tuple[int, dict]:
        with self.lock:
            self.armed = False
            self.has_seq = False
            self.lease = 0
            self.v = 0.0
            self.w = 0.0
            self.left_pwm = 0
            self.right_pwm = 0
            return 200, {"ok": True, "armed": False}

    def config(self, params: dict[str, str]) -> tuple[int, dict]:
        changed = False
        with self.lock:
            if "max_pwm" in params:
                try:
                    req = int(params["max_pwm"])
                    if req < 0:
                        raise ValueError("negative")
                except ValueError:
                    return 400, {"ok": False, "error": "invalid_max_pwm"}
                self.max_pwm = max(PWM_MIN_CAP, min(PWM_HARD_MAX, req))
                changed = True
            if params.get("zero_encoders") == "1":
                self.left_c0 = 0.0
                self.left_c1 = 0.0
                self.right_c0 = 0.0
                self.right_c1 = 0.0
                changed = True
            return 200, {"ok": True, "changed": changed, "max_pwm": self.max_pwm}


def make_handler(mock_esp: MockDualEsp32 | None):
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(APP_DIR), **kwargs)

        def log_message(self, fmt: str, *args) -> None:
            if os.environ.get("CVFP_QUIET") != "1":
                super().log_message(fmt, *args)

        def _send_cors(self) -> None:
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Cache-Control", "no-store")

        def _send_json(self, code: int, payload: dict) -> None:
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self._send_cors()
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _parse_params(self) -> dict[str, str]:
            parsed = urllib.parse.urlparse(self.path)
            out = {k: v[-1] for k, v in urllib.parse.parse_qs(parsed.query).items()}
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length > 0:
                raw = self.rfile.read(length).decode("utf-8", errors="replace")
                ctype = (self.headers.get("Content-Type") or "").lower()
                if "application/json" in ctype:
                    try:
                        obj = json.loads(raw)
                        if isinstance(obj, dict):
                            for k, v in obj.items():
                                out[str(k)] = str(v)
                    except json.JSONDecodeError:
                        pass
                else:
                    for k, v in urllib.parse.parse_qs(raw).items():
                        out[k] = v[-1]
            return out

        def do_OPTIONS(self) -> None:
            self.send_response(204)
            self._send_cors()
            self.end_headers()

        def do_GET(self) -> None:
            path = urllib.parse.urlparse(self.path).path
            if mock_esp is not None and path.startswith("/api/"):
                if path == "/api/health":
                    self._send_json(200, mock_esp.health())
                elif path == "/api/status":
                    self._send_json(200, mock_esp.status())
                else:
                    self._send_json(404, {"ok": False, "error": "not_found"})
                return
            super().do_GET()

        def do_POST(self) -> None:
            path = urllib.parse.urlparse(self.path).path
            if mock_esp is None or not path.startswith("/api/"):
                self._send_json(404, {"ok": False, "error": "not_found"})
                return
            params = self._parse_params()
            if path == "/api/arm":
                code, body = mock_esp.arm()
            elif path == "/api/drive":
                code, body = mock_esp.drive(params)
            elif path == "/api/stop":
                code, body = mock_esp.stop()
            elif path == "/api/config":
                code, body = mock_esp.config(params)
            else:
                code, body = 404, {"ok": False, "error": "not_found"}
            self._send_json(code, body)

    return Handler


def create_server(host: str, port: int, mock_esp32: bool, use_https: bool) -> ThreadingHTTPServer:
    mock = MockDualEsp32() if mock_esp32 else None
    httpd = ThreadingHTTPServer((host, port), make_handler(mock))
    if use_https:
        cert_dir = Path(tempfile.gettempdir()) / "cvfp_dev_cert"
        cert_dir.mkdir(exist_ok=True)
        cert_file = cert_dir / "cert.pem"
        key_file = cert_dir / "key.pem"
        if not cert_file.exists() or not key_file.exists():
            subprocess.run(
                [
                    "openssl",
                    "req",
                    "-x509",
                    "-newkey",
                    "rsa:2048",
                    "-keyout",
                    str(key_file),
                    "-out",
                    str(cert_file),
                    "-days",
                    "30",
                    "-nodes",
                    "-subj",
                    "/CN=kenny-cv-park.local",
                ],
                check=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(certfile=str(cert_file), keyfile=str(key_file))
        httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)
    return httpd


def main() -> None:
    parser = argparse.ArgumentParser(description="Kenny CV Autonomous Parking dev & mock ESP32 server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--mock-esp32", action="store_true", help="Serve mock Master ESP32 /api/* endpoints")
    parser.add_argument("--https", action="store_true", help="Enable self-signed HTTPS for phone browser camera")
    args = parser.parse_args()

    httpd = create_server(args.host, args.port, args.mock_esp32, args.https)
    scheme = "https" if args.https else "http"
    actual_port = httpd.server_address[1]
    print(f"Serving {APP_DIR} at {scheme}://{args.host}:{actual_port}/ (mock_esp32={args.mock_esp32})", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
