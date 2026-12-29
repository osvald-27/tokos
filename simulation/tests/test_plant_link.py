from controller_emulator.plant_link import (
    PlantLinkBridgeState,
    format_sensor_frame,
    parse_output_frame,
)
from controller_emulator.uno_protocol import xor_checksum


def test_sensor_frame_format_and_nan():
    line = format_sensor_frame(41, 205.4, 60.1, 3180.0, 25.0)
    assert line == "S 41 205.40 60.10 3180 25.00*97"

    nan_line = format_sensor_frame(42, None, float("nan"), 0.0, 25.0)
    assert nan_line.startswith("S 42 nan nan 0 25.00*")
    body, _, chk = nan_line.rpartition("*")
    assert int(chk) == xor_checksum(body)


def test_output_frame_parsing_and_safety_rules():
    body = "A 41 0.350 0.800 0.600 R"
    valid = f"{body}*{xor_checksum(body)}"
    parsed = parse_output_frame(valid)
    assert parsed is not None
    assert parsed.seq == 41
    assert abs(parsed.hotend_duty - 0.35) < 1e-6
    assert parsed.state == "R"

    # Bad checksum or debug line ignored
    assert parse_output_frame(f"{body}*999") is None
    assert parse_output_frame("# debug message") is None

    # Bridge state & Rule 6 timeout (heaters zeroed when UNO silent > 1.0s)
    bridge = PlantLinkBridgeState(timeout_s=1.0)
    s_line = bridge.next_sensor_line(10.0, 200.0, 60.0, 3000.0)
    assert s_line.startswith("S 1 ")
    assert bridge.feed_uno_line(f"A 1 0.500 0.750 0.600 R*{xor_checksum('A 1 0.500 0.750 0.600 R')}", 10.015) is not None
    assert bridge.hotend_duty == 0.5
    assert abs(bridge.last_rtt_ms - 15.0) < 1e-6

    # After 1.1s without output frame, Rule 6 cuts heaters to 0
    assert bridge.enforce_timeout(11.15) is True
    assert bridge.hotend_duty == 0.0
    assert bridge.bed_duty == 0.0
