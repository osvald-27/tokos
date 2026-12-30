import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "protocol-testing"))

from controller_emulator.uno_emulator import UnoConfig, UnoEmulator
from controller_emulator.uno_protocol import frame, xor_checksum
from hil_gazebo_bridge import HilGazeboSession, parse_position_frame

class _BridgeHardwareAdapter:
    """Connects UnoEmulator to HilGazeboSession just like physical uno-controller.ino."""

    def __init__(self, session: HilGazeboSession) -> None:
        self.session = session
        self.hotend_c: float | None = 25.0
        self.bed_c: float | None = 25.0
        self.last_pos = (0.0, 0.0, 0.0)

    def read_hotend_c(self) -> float | None:
        return self.hotend_c

    def read_bed_c(self) -> float | None:
        return self.bed_c

    def set_hotend_duty(self, duty: float) -> None:
        pass

    def set_bed_duty(self, duty: float) -> None:
        pass

    def set_fan_pwm(self, pwm: float) -> None:
        pass

    def set_joint_targets_mm(self, x: float, y: float, z: float) -> None:
        if (x, y, z) != self.last_pos:
            self.last_pos = (x, y, z)
            body = f"P {x:.2f} {y:.2f} {z:.2f}"
            self.session.handle_uno_line(f"{body}*{xor_checksum(body)}")

def test_position_frame_parser():
    body = "P 120.50 85.00 0.30"
    pos = parse_position_frame(f"{body}*{xor_checksum(body)}")
    assert pos == (120.5, 85.0, 0.3)
    assert parse_position_frame(f"{body}*999") is None

def test_hil_session_motion_and_live_sensor_overrides():
    session = HilGazeboSession()
    hw = _BridgeHardwareAdapter(session)
    uno = UnoEmulator(hw, UnoConfig())
    uno.tick(0.0)

    # 1. Stream M104 + G1 move to UNO and advance closed loop
    uno.feed(frame(1, "M104 S200"))
    uno.feed(frame(2, "G1 X160 Y160 Z0.3 F3000"))

    t = 0.0
    for _ in range(50):
        s_line = session.step_and_build_sensor_frame(0.1)
        body = s_line.split("*")[0].split()
        hw.hotend_c = None if body[2] == "nan" else float(body[2])
        hw.bed_c = None if body[3] == "nan" else float(body[3])
        t += 0.1
        uno.tick(t)
        a_body = f"A {body[1]} {uno.hotend_duty:.3f} {uno.bed_duty:.3f} {uno.fan_pwm:.3f} {'H' if uno.halted else 'R'}"
        session.handle_uno_line(f"{a_body}*{xor_checksum(a_body)}")

    assert uno.halted is None
    assert session.last_pos_mm == (160.0, 160.0, 0.3)
    # Gazebo joints should have moved from origin
    assert session.joint_sink.last_joints_m[0] > 0.04

    # 2. Inject live thermistor_open override -> UNO must halt immediately
    session.apply_override_dict({"thermistor_open": True})
    s_line = session.step_and_build_sensor_frame(0.1)
    body = s_line.split("*")[0].split()
    hw.hotend_c = None if body[2] == "nan" else float(body[2])
    t += 0.1
    uno.tick(t)
    assert uno.halted is not None and "Thermistor invalid" in uno.halted
