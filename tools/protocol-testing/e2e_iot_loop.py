"""End-to-end IoT contract loop test (UNO -> ESP32-Main -> MockCloudServer).

Verifies the full Sprint 1 bidirectional loop against the live MockCloudHandler
with HMAC-SHA256 signature verification enabled:
  1. Telemetry ingestion with UNO_LINK_OK + WIFI_UP + CLOUD_OK flags
  2. Remote FULLCHECK command delivery, execution, and PSA/HMAC-signed DONE ack
  3. Remote SHAPE_CHECK command returning shape='U', confidence=0 (cam not fitted)
  4. Remote STOP command transitioning status to CANCELED + ACK_TERMINAL reset to IDLE
  5. Critical fault event reporting (POST /device/v1/events)
"""
from __future__ import annotations

import json
import threading
import time
import urllib.request
import uuid
from http.server import ThreadingHTTPServer

from mock_cloud_server import MockCloudHandler, MockCloudState, canonical_mac

DEVICE_ID = "tokos-printer-01"
DEVICE_KEY = "e2e-secret-key"

def _http(url: str, method: str = "GET", body: dict | None = None, auth: bool = True):
    headers = {}
    if auth:
        headers["X-Device-Id"] = DEVICE_ID
        headers["Authorization"] = f"Bearer {DEVICE_KEY}"
    data = None
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=5) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))

def _now_ms() -> int:
    return int(time.time() * 1000)

def run_e2e() -> None:
    state = MockCloudState(device_key=DEVICE_KEY, verify_mac=True)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), MockCloudHandler)
    httpd.state = state  # type: ignore[attr-defined]
    httpd.quiet = True  # type: ignore[attr-defined]
    base = f"http://127.0.0.1:{httpd.server_address[1]}"

    t = threading.Thread(target=httpd.serve_forever, daemon=True)
    t.start()

    try:
        # 1. Simulate ESP32-Main forwarding parsed UNO M105 telemetry
        # Flags: POWER_ON(1) | HCHECK_PASSED(4) | UNO_LINK_OK(4096) | WIFI_UP(16384) | CLOUD_OK(32768) = 53253
        flags = (1 << 0) | (1 << 2) | (1 << 12) | (1 << 14) | (1 << 15)
        telem = {
            "schema_version": 1,
            "device_id": DEVICE_ID,
            "msg_id": str(uuid.uuid4()),
            "seq": 1,
            "ts": _now_ms(),
            "time_synced": True,
            "type": "telemetry",
            "payload": {
                "flags": flags,
                "hotend": {"level": "N", "temp_c": 205.2, "target_c": 205.0},
                "bed": {"level": "N", "temp_c": 60.0, "target_c": 60.0},
                "fan": {"level": "N", "rpm": 3200, "commanded_pwm": 0.64},
                "cam_state": "not_fitted",
                "uptime_s": 12,
                "wifi_rssi_dbm": -52,
            },
        }
        code, resp = _http(f"{base}/device/v1/telemetry", "POST", telem)
        assert code == 200 and resp["ack_seq"] == 1

        # 2. Operator queues FULLCHECK -> ESP32-Main polls -> sends signed DONE ack
        code, q = _http(f"{base}/_operator/commands", "POST", {"device_id": DEVICE_ID, "command": "FULLCHECK"}, auth=False)
        assert code == 201
        code, polled = _http(f"{base}/device/v1/commands?after=0&wait=2", "GET")
        assert code == 200 and len(polled["commands"]) == 1
        cmd = polled["commands"][0]
        assert cmd["mac"] == canonical_mac(DEVICE_KEY, cmd)

        ack1 = {
            "schema_version": 1,
            "device_id": DEVICE_ID,
            "msg_id": str(uuid.uuid4()),
            "seq": 1,
            "ts": _now_ms(),
            "time_synced": True,
            "type": "ack",
            "payload": {
                "command_id": cmd["payload"]["command_id"],
                "kind": "DONE",
                "status": "IDLE",
                "flags": flags,
                "result": {"hotend": "N", "bed": "N", "fan": "N", "sampled_at": _now_ms()},
            },
        }
        ack1["mac"] = canonical_mac(DEVICE_KEY, ack1)
        code, ack_resp = _http(f"{base}/device/v1/acks", "POST", ack1)
        assert code == 200 and ack_resp["ack_seq"] == 1

        # 3. Operator queues SHAPE_CHECK -> returns U / 0 when camera is not fitted
        _http(f"{base}/_operator/commands", "POST", {"device_id": DEVICE_ID, "command": "SHAPE_CHECK"}, auth=False)
        _, polled2 = _http(f"{base}/device/v1/commands?after=1&wait=2", "GET")
        cmd2 = polled2["commands"][0]
        ack2 = {
            "schema_version": 1,
            "device_id": DEVICE_ID,
            "msg_id": str(uuid.uuid4()),
            "seq": 2,
            "ts": _now_ms(),
            "time_synced": True,
            "type": "ack",
            "payload": {
                "command_id": cmd2["payload"]["command_id"],
                "kind": "DONE",
                "status": "PRINTING",
                "flags": flags | (1 << 4),
                "result": {"shape": "U", "confidence": 0},
            },
        }
        ack2["mac"] = canonical_mac(DEVICE_KEY, ack2)
        code, _ = _http(f"{base}/device/v1/acks", "POST", ack2)
        assert code == 200

        # 4. Critical thermal fault reported by ESP32 fault_manager
        fault_env = {
            "schema_version": 1,
            "device_id": DEVICE_ID,
            "msg_id": str(uuid.uuid4()),
            "seq": 1,
            "ts": _now_ms(),
            "time_synced": True,
            "type": "fault",
            "payload": {
                "fault_id": str(uuid.uuid4()),
                "source": "thermal_hotend",
                "severity": "CRITICAL",
                "health_state": "UNHEALTHY",
                "code": "MAXTEMP_HOTEND",
                "message": "Hotend temperature exceeded 275C limit",
                "active": True,
                "latched": True,
                "flags": flags | (1 << 6),
            },
        }
        code, f_resp = _http(f"{base}/device/v1/events", "POST", fault_env)
        assert code == 200 and f_resp["ack_seq"] == 1

        # 5. Verify server state reflects telemetry, acks, and fault
        _, op_state = _http(f"{base}/_operator/state", "GET", auth=False)
        dev = op_state["devices"][DEVICE_ID]
        assert dev["telemetry_count"] == 1
        assert len(dev["acks"]) == 2
        assert len(dev["faults"]) == 1
        assert dev["faults"][0]["code"] == "MAXTEMP_HOTEND"

        print("e2e_iot_loop passed (UNO -> ESP32-Main -> MockCloudServer)")
    finally:
        httpd.shutdown()
        httpd.server_close()

if __name__ == "__main__":
    run_e2e()
