from controller_emulator.kinematics import mm_to_joint_m
from controller_emulator.uno_emulator import UnoConfig
from controller_emulator.uno_protocol import frame, parse_line
from rig import Rig


def test_frame_roundtrip_and_corruption():
    line = frame(7, "G1 X10 F600")
    p = parse_line(line)
    assert (p.line_no, p.command, p.checksum_ok) == (7, "G1 X10 F600", True)
    assert parse_line(line.replace("X10", "X11")).checksum_ok is False
    assert parse_line("G1 X10").checksum_ok is None


def test_bad_checksum_gives_resend():
    r = Rig()
    r.send("N0 M110 N0*125")
    r.log.clear()
    r.send(frame(1, "M105").replace("M105", "M106"))
    assert any(l.startswith("Error:checksum mismatch") for l in r.log)
    assert "Resend: 1" in r.log and r.log[-1] == "ok"


def test_wrong_line_number_gives_resend_and_m110_resets():
    r = Rig()
    r.send(frame(0, "M110 N0"))
    r.log.clear()
    r.send(frame(5, "M105"))
    assert "Resend: 1" in r.log
    r.log.clear()
    r.send(frame(1, "M105"))
    assert r.log[0].startswith("ok T:")


def test_line_number_without_checksum_is_rejected():
    r = Rig()
    r.log.clear()
    r.send("N1 M105")
    assert any("No Checksum with line number" in l for l in r.log)


def test_m105_and_m115():
    r = Rig()
    r.send("M105")
    assert r.log[-1].startswith("ok T:25") and "B:25" in r.log[-1]
    r.log.clear()
    r.send("M115")
    assert "Cap:LINE_NUMBERS:1" in r.log and "Cap:PLANNER_DEPTH:8" in r.log and r.log[-1] == "ok"


def test_unknown_command_is_echoed_then_ok():
    r = Rig()
    r.send("M999999")
    assert r.log[0].startswith("echo:Unknown command") and r.log[-1] == "ok"


def test_m109_withholds_ok_until_hot_and_overshoot_is_small():
    r = Rig()
    r.send("M109 S200")
    assert r.oks() == 0
    assert r.run_until(lambda: r.oks() == 1, 200)
    assert r.hot.temp_c >= 197.0, "ok is based on the noisy reading, so allow the sensor window"
    assert any(l.startswith("T:") for l in r.log), "keep alive temperature lines expected while waiting"
    r.run(120)
    assert r.max_hot < 208.0
    assert 197.0 < r.hot.temp_c < 203.0


def test_move_timing_and_m114():
    r = Rig()
    r.send("G1 X50 F3000")
    r.send("M400")
    assert r.oks() == 1
    assert r.run_until(lambda: r.oks() == 2, 3.0)
    assert 0.9 < r.t < 1.2
    r.send("M114")
    assert any(l.startswith("X:50.00") for l in r.log)
    assert r.joints_mm[0] == 50.0


def test_g28_goes_home_and_relative_mode():
    r = Rig()
    r.send("G92 X30 Y40 Z5")
    r.send("G28")
    assert r.run_until(lambda: r.oks() == 2, 5.0)
    assert r.uno.pos[:3] == [0.0, 0.0, 0.0]
    r.send("G91")
    r.send("G1 X10 F6000")
    r.send("G1 X10 F6000")
    r.send("M400")
    assert r.run_until(lambda: r.oks() == 6, 3.0)
    assert abs(r.uno.pos[0] - 20.0) < 1e-6


def test_planner_backpressure_withholds_ok():
    r = Rig()
    for i in range(9):
        r.send(f"G1 X{10 * (i + 1)} F600")
    assert r.oks() == 8, "ninth move must wait for a planner slot"
    assert r.run_until(lambda: r.oks() == 9, 3.0)


def test_rx_overflow_is_reported():
    r = Rig()
    r.send("M400")
    r.send("G1 X10 F600"); r.send("G1 X20 F600")
    for _ in range(8):
        r.send("M105")
    assert any(l.startswith("Error:RX overflow") for l in r.log)


def test_quickstop_cancels_motion():
    r = Rig()
    r.send("G1 X100 F600")
    r.run(1.0)
    r.send("M410")
    pos = r.uno.pos[0]
    r.run(2.0)
    assert r.uno.pos[0] == pos and 0.0 < pos < 100.0


def test_m112_is_immediate_even_while_waiting():
    r = Rig()
    r.send("M109 S200")
    r.send("M112")
    assert r.uno.halted is not None
    assert r.hot.effective_duty() == 0.0


def test_heater_failure_trips_watch_and_m999_clears():
    r = Rig()
    r.send("M104 S200")
    r.inject("HEATER_FAIL_HOTEND")
    assert r.run_until(lambda: r.uno.halted is not None, 80)
    assert "Heating failed (hotend)" in r.uno.halted
    r.log.clear()
    r.send("M105")
    assert r.log == ["Error:Printer halted. kill() called!"]
    r.inject("HEATER_FAIL_HOTEND", False)
    r.send("M999")
    assert r.uno.halted is None and r.uno.hotend_target == 0.0


def test_thermistor_open_halts_quickly():
    r = Rig()
    r.send("M104 S200")
    r.run(5)
    r.inject("THERMISTOR_OPEN_HOTEND")
    r.run(0.5)
    assert r.uno.halted and "Thermistor invalid" in r.uno.halted


def test_thermistor_short_and_stuck_heater_hit_maxtemp():
    r = Rig()
    r.inject("THERMISTOR_SHORT_HOTEND")
    r.run(0.5)
    assert r.uno.halted and "MAXTEMP" in r.uno.halted


def test_stuck_on_heater_firmware_halt_is_not_enough():
    """A heater stuck on cannot be switched off by software. The halt is raised,
    but the temperature keeps climbing. Only the hardware safety chain stops it."""
    r = Rig()
    r.inject("HEATER_STUCK_ON_HOTEND")
    assert r.run_until(lambda: r.uno.halted is not None, 200)
    assert "MAXTEMP" in r.uno.halted
    at_halt = r.hot.temp_c
    r.run(20)
    assert r.hot.temp_c > at_halt + 20, "plant still heating after the halt"
    assert r.hot.effective_duty() == 1.0


def test_kinematics_mapping_and_limits():
    assert mm_to_joint_m(0, 0, 0) == (-0.11, 0.11, 0.0)
    assert mm_to_joint_m(220, 220, 250) == (0.11, -0.11, 0.25)
    assert mm_to_joint_m(110, 110, 10) == (0.0, 0.0, 0.01)
