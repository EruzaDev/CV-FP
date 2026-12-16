#!/usr/bin/env python3
"""Integration tests for scripts/dev_server.py (--mock-esp32) and app static assets."""
from __future__ import annotations

import json
import os
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
os.environ["CVFP_QUIET"] = "1"

import dev_server  # noqa: E402


def request(url: str, method: str = "GET", data: dict | None = None):
    body = None
    headers = {}
    if data is not None:
        body = urllib.parse.urlencode(data).encode("utf-8")
        headers["Content-Type"] = "application/x-www-form-urlencoded"
    req = urllib.request.Request(url, data=body, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=3) as resp:
            return resp.status, dict(resp.headers), resp.read()
    except urllib.error.HTTPError as exc:
        return exc.code, dict(exc.headers), exc.read()


def main() -> None:
    httpd = dev_server.create_server("127.0.0.1", 0, mock_esp32=True, use_https=False)
    port = httpd.server_address[1]
    base = f"http://127.0.0.1:{port}"
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()

    try:
        # 1. Static app & offline vendor assets served cleanly
        for asset in [
            "/",
            "/styles.css",
            "/js/main.js",
            "/js/aruco_tracker.js",
            "/js/tape_detector.js",
            "/js/parking_controller.js",
            "/js/esp32_client.js",
            "/vendor/cv.js",
            "/vendor/aruco.js",
            "/vendor/aruco_4x4_1000.js",
            "/vendor/aruco_5x5_1000.js",
            "/vendor/aruco_6x6_1000.js",
        ]:
            code, _, raw = request(base + asset)
            assert code == 200 and len(raw) > 50, f"Asset failed: {asset} -> {code}"

        # 2. CORS preflight + health
        code, headers, _ = request(f"{base}/api/drive", method="OPTIONS")
        assert code == 204
        assert headers.get("Access-Control-Allow-Origin") == "*"

        code, headers, raw = request(f"{base}/api/health")
        assert code == 200
        assert headers.get("Access-Control-Allow-Origin") == "*"
        health = json.loads(raw)
        assert health["ok"] is True and health["slave_online"] is True

        # 3. Arm + double-arm rejection
        code, _, raw = request(f"{base}/api/arm", method="POST")
        assert code == 200
        arm_resp = json.loads(raw)
        lease = arm_resp["lease"]
        assert lease > 0

        code, _, _ = request(f"{base}/api/arm", method="POST")
        assert code == 409

        # 4. Config max_pwm
        code, _, raw = request(f"{base}/api/config", method="POST", data={"max_pwm": "160"})
        assert code == 200 and json.loads(raw)["max_pwm"] == 160

        # 5. Drive with valid lease, then verify wrong lease & replay seq rejected
        code, _, raw = request(
            f"{base}/api/drive",
            method="POST",
            data={"lease": str(lease), "seq": "1", "v": "0.5", "w": "0.25"},
        )
        assert code == 200
        drv = json.loads(raw)
        assert drv["left_pwm"] == 40 and drv["right_pwm"] == 120

        code, _, _ = request(
            f"{base}/api/drive",
            method="POST",
            data={"lease": "999999", "seq": "2", "v": "0.1", "w": "0.0"},
        )
        assert code == 409

        code, _, _ = request(
            f"{base}/api/drive",
            method="POST",
            data={"lease": str(lease), "seq": "1", "v": "0.1", "w": "0.0"},
        )
        assert code == 409

        # 6. Status reports both left & right ESP32 telemetry
        code, _, raw = request(f"{base}/api/status")
        assert code == 200
        st = json.loads(raw)
        assert st["armed"] is True
        assert st["left"]["m1_pwm"] == 40 and st["right"]["m1_pwm"] == 120

        # 7. Urgent STOP disarms without lease
        code, _, raw = request(f"{base}/api/stop", method="POST")
        assert code == 200 and json.loads(raw)["armed"] is False

        # 8. Watchdog auto-disarms after > 300 ms
        code, _, raw = request(f"{base}/api/arm", method="POST")
        assert code == 200
        time.sleep(0.35)
        code, _, raw = request(f"{base}/api/status")
        st = json.loads(raw)
        assert st["armed"] is False and (st["faults"] & 1) == 1

        print("ALL DEV SERVER & MOCK API TESTS PASSED")
    finally:
        httpd.shutdown()
        httpd.server_close()


if __name__ == "__main__":
    main()
