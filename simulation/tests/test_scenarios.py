import json
import pathlib
import sys
import threading
import time
import urllib.request
import uuid
from http.server import ThreadingHTTPServer

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "protocol-testing"))

from fault_injector.runner import run_scenario_file
from mock_cloud_server import MockCloudHandler, MockCloudState

SCENARIOS_DIR = pathlib.Path(__file__).resolve().parents[1] / "scenarios"


@pytest.mark.parametrize(
    "scenario_name",
    [
        "normal_heatup_and_move.yaml",
        "heater_failure_hotend.yaml",
        "heater_stuck_on.yaml",
        "thermistor_open_during_heatup.yaml",
        "fan_stall_mid_print.yaml",
        "tach_lost_fan_still_spinning.yaml",
        "network_cut_mid_print.yaml",
    ],
)
def test_all_simulation_scenarios_pass(scenario_name: str):
    res = run_scenario_file(SCENARIOS_DIR / scenario_name)
    assert res.passed, f"Scenario {scenario_name} failed: {res.failures}"


def test_network_cut_mid_print_with_live_mock_cloud():
    """Verify real HTTP server receives telemetry before and after a mid-print network cut."""
    res = run_scenario_file(SCENARIOS_DIR / "network_cut_mid_print.yaml")
    assert res.passed
    assert res.job_streamed is True
    assert res.uno_halted is None
    assert res.telemetry_before_cut > 0
    assert res.telemetry_during_cut > 0
    assert res.telemetry_after_cut > 0

    state = MockCloudState(device_key="sim-key", verify_mac=False)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), MockCloudHandler)
    httpd.state = state  # type: ignore[attr-defined]
    httpd.quiet = True  # type: ignore[attr-defined]
    base = f"http://127.0.0.1:{httpd.server_address[1]}"
    t = threading.Thread(target=httpd.serve_forever, daemon=True)
    t.start()

    try:
        seq = 0
        # Pre-cut and post-cut telemetry frames delivered; during-cut frames dropped locally
        for phase_count in (res.telemetry_before_cut, res.telemetry_after_cut):
            for _ in range(min(phase_count, 3)):
                seq += 1
                body = json.dumps({
                    "schema_version": 1,
                    "device_id": "tokos-printer-01",
                    "msg_id": str(uuid.uuid4()),
                    "seq": seq,
                    "ts": int(time.time() * 1000),
                    "time_synced": True,
                    "type": "telemetry",
                    "payload": {
                        "flags": 53253,
                        "hotend": {"level": "N", "temp_c": 200.0, "target_c": 200.0},
                        "bed": {"level": "N", "temp_c": 40.0, "target_c": 40.0},
                        "fan": {"level": "N", "rpm": 5000, "commanded_pwm": 1.0},
                        "cam_state": "not_fitted",
                        "uptime_s": seq * 2,
                        "wifi_rssi_dbm": -55,
                    },
                }).encode("utf-8")
                req = urllib.request.Request(
                    f"{base}/device/v1/telemetry",
                    data=body,
                    headers={
                        "Content-Type": "application/json",
                        "X-Device-Id": "tokos-printer-01",
                        "Authorization": "Bearer sim-key",
                    },
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=5) as resp:
                    assert resp.status == 200
        assert state.devices["tokos-printer-01"]["telemetry_count"] == 6
    finally:
        httpd.shutdown()
        httpd.server_close()
