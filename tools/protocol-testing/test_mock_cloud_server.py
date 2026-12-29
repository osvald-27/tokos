"""Unit & HTTP tests for tools/protocol-testing/mock_cloud_server.py."""
from __future__ import annotations

import json
import os
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

from mock_cloud_server import MockCloudHandler, MockCloudState, canonical_mac

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURES = os.path.join(HERE, "fixtures")


def _load(name: str) -> dict:
    with open(os.path.join(FIXTURES, name), encoding="utf-8") as f:
        return json.load(f)


def _req(url: str, method: str = "GET", body: dict | None = None, headers: dict | None = None):
    hdrs = headers or {}
    data = None
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        hdrs["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, dict(resp.headers), json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        return err.code, dict(err.headers), json.loads(err.read().decode("utf-8"))


def run_all() -> None:
    state = MockCloudState(device_key="test-key", verify_mac=True)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), MockCloudHandler)
    httpd.state = state  # type: ignore[attr-defined]
    httpd.quiet = True  # type: ignore[attr-defined]
    port = httpd.server_address[1]
    base = f"http://127.0.0.1:{port}"

    t = threading.Thread(target=httpd.serve_forever, daemon=True)
    t.start()

    try:
        # 1. Healthz
        code, hdrs, data = _req(f"{base}/healthz")
        assert code == 200 and data["ok"] is True and "X-Server-Time" in hdrs

        # 2. Unauthorized rejected with 401
        telem = _load("telemetry.valid.json")
        code, _, _ = _req(f"{base}/device/v1/telemetry", "POST", telem, {"X-Device-Id": "tokos-printer-01"})
        assert code == 401

        auth_hdrs = {
            "X-Device-Id": "tokos-printer-01",
            "Authorization": "Bearer test-key",
        }

        # 3. Valid telemetry + deduplication
        code, _, data = _req(f"{base}/device/v1/telemetry", "POST", telem, auth_hdrs)
        assert code == 200 and data["ack_seq"] == 1
        first_time = data["server_time"]
        time.sleep(0.01)
        code, _, data2 = _req(f"{base}/device/v1/telemetry", "POST", telem, auth_hdrs)
        assert code == 200 and data2["server_time"] == first_time

        # 4. Invalid schema rejected with 400
        bad = _load("telemetry.invalid.json")
        code, _, err = _req(f"{base}/device/v1/telemetry", "POST", bad, auth_hdrs)
        assert code == 400 and err["code"] == "MALFORMED_REQUEST"

        # 5. Fault event ingestion
        fault = _load("fault.valid.json")
        code, _, data = _req(f"{base}/device/v1/events", "POST", fault, auth_hdrs)
        assert code == 200 and data["ack_seq"] == 1

        # 6. Long-poll command delivery + HMAC verification
        poll_result = {}

        def do_poll():
            poll_result["res"] = _req(f"{base}/device/v1/commands?after=0&wait=3", "GET", None, auth_hdrs)

        pt = threading.Thread(target=do_poll)
        pt.start()
        time.sleep(0.15)
        code, _, qdata = _req(
            f"{base}/_operator/commands",
            "POST",
            {"device_id": "tokos-printer-01", "command": "FULLCHECK"},
        )
        assert code == 201
        pt.join(timeout=3)
        pcode, _, pdata = poll_result["res"]
        assert pcode == 200 and len(pdata["commands"]) == 1
        cmd_env = pdata["commands"][0]
        assert cmd_env["payload"]["command"] == "FULLCHECK"
        assert cmd_env["mac"] == canonical_mac("test-key", cmd_env)

        # 7. Signed acknowledgement
        ack = _load("ack.valid.json")
        ack["payload"]["command_id"] = cmd_env["payload"]["command_id"]
        ack["mac"] = canonical_mac("test-key", ack)
        code, _, adata = _req(f"{base}/device/v1/acks", "POST", ack, auth_hdrs)
        assert code == 200 and adata["ack_seq"] == 1

        print("mock_cloud_server tests passed (7/7)")
    finally:
        httpd.shutdown()
        httpd.server_close()


if __name__ == "__main__":
    run_all()
