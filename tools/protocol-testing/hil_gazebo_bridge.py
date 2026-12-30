"""Experimental Sprint 2.5 USB-UART <-> Gazebo + Live Sensor Override Bridge.

Talks to the physical Arduino UNO over USB (/dev/ttyACM0 at 9600 real baud):
  - Sends `S <seq> <hotend_c> <bed_c> <fan_rpm> <ambient_c>*<chk>` at 10 Hz
  - Reads `A <seq> <hot_duty> <bed_duty> <fan_pwm> <state>*<chk>` to drive thermal physics
  - Reads `P <x_mm> <y_mm> <z_mm>*<chk>` to move Gazebo printer joints in real time
  - Exposes an interactive CLI + HTTP override API (port 8090) so you can change
    sensor values or inject faults on the fly and observe UNO PID & safety halts.

Usage:
    python3 tools/protocol-testing/hil_gazebo_bridge.py --port /dev/ttyACM0 --baud 9600
    python3 tools/protocol-testing/hil_gazebo_bridge.py --port /dev/ttyACM0 --gazebo
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for pkg in ("printer_plant", "sensor_emulator", "controller_emulator"):
    sys.path.insert(0, os.path.join(ROOT, "simulation", "ros2_ws", "src", pkg))

from controller_emulator.kinematics import mm_to_joint_m
from controller_emulator.plant_link import format_sensor_frame, parse_output_frame
from controller_emulator.uno_protocol import xor_checksum
from printer_plant.models import Fan, ThermalParams, ThermalZone

def parse_position_frame(raw: str) -> tuple[float, float, float] | None:
    """Parse `P <x_mm> <y_mm> <z_mm>*<checksum>`."""
    text = raw.strip()
    if not text or "*" not in text:
        return None
    body, _, tail = text.rpartition("*")
    if not tail.isdigit() or int(tail) != xor_checksum(body):
        return None
    parts = body.split()
    if len(parts) != 4 or parts[0] != "P":
        return None
    try:
        return float(parts[1]), float(parts[2]), float(parts[3])
    except ValueError:
        return None

@dataclass
class OverrideState:
    hotend_c: float | None = None
    bed_c: float | None = None
    fan_rpm: float | None = None
    ambient_c: float = 25.0
    thermistor_open: bool = False
    thermistor_short: bool = False

class GazeboJointSink:
    """Publishes target joint positions (metres) to Gazebo Transport without blocking."""

    def __init__(self, enabled: bool = False) -> None:
        self.enabled = enabled and (shutil.which("gz") is not None)
        self.last_joints_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._lock = threading.Lock()
        self._dirty = False
        if self.enabled:
            t = threading.Thread(target=self._worker, daemon=True)
            t.start()

    def update_mm(self, x_mm: float, y_mm: float, z_mm: float) -> tuple[float, float, float]:
        joints = mm_to_joint_m(x_mm, y_mm, z_mm)
        with self._lock:
            self.last_joints_m = joints
            self._dirty = True
        return joints

    def _worker(self) -> None:
        topics = ("/tokos/x/cmd_pos", "/tokos/y/cmd_pos", "/tokos/z/cmd_pos")
        while True:
            time.sleep(0.05)
            with self._lock:
                if not self._dirty:
                    continue
                joints = self.last_joints_m
                self._dirty = False
            for topic, val in zip(topics, joints):
                subprocess.run(
                    ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {val:.5f}"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=1.0,
                    check=False,
                )

class HilGazeboSession:
    """Closed-loop plant + live sensor override + Gazebo position bridge state."""

    def __init__(
        self,
        joint_sink: GazeboJointSink | None = None,
        on_log: Callable[[str], None] | None = None,
    ) -> None:
        self.hot = ThermalZone(ThermalParams.hotend())
        self.bed = ThermalZone(ThermalParams.bed())
        self.fan = Fan()
        self.overrides = OverrideState()
        self.joint_sink = joint_sink or GazeboJointSink(enabled=False)
        self.on_log = on_log or (lambda msg: None)
        self.lock = threading.Lock()

        self.seq = 0
        self.uno_state = "R"
        self.last_hot_duty = 0.0
        self.last_bed_duty = 0.0
        self.last_fan_pwm = 0.0
        self.last_pos_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_uno_line: str = ""

    def step_and_build_sensor_frame(self, dt: float) -> str:
        with self.lock:
            rpm = self.fan.step(dt)
            self.hot.set_airflow(rpm, self.fan.params.rpm_max)
            self.hot.step(dt)
            self.bed.step(dt)

            self.seq += 1
            ov = self.overrides

            if ov.thermistor_open:
                hot_val: float | None = None
            elif ov.thermistor_short:
                hot_val = 1000.0
            elif ov.hotend_c is not None:
                hot_val = ov.hotend_c
            else:
                hot_val = self.hot.temp_c

            bed_val: float | None = ov.bed_c if ov.bed_c is not None else self.bed.temp_c
            fan_val = ov.fan_rpm if ov.fan_rpm is not None else rpm
            return format_sensor_frame(self.seq, hot_val, bed_val, fan_val, ov.ambient_c)

    def handle_uno_line(self, raw: str) -> None:
        line = raw.strip()
        if not line:
            return
        with self.lock:
            self.last_uno_line = line

        out = parse_output_frame(line)
        if out is not None:
            with self.lock:
                self.uno_state = out.state
                self.last_hot_duty = out.hotend_duty
                self.last_bed_duty = out.bed_duty
                self.last_fan_pwm = out.fan_pwm
                self.hot.set_duty(out.hotend_duty)
                self.bed.set_duty(out.bed_duty)
                self.fan.set_pwm(out.fan_pwm)
            return

        pos = parse_position_frame(line)
        if pos is not None:
            with self.lock:
                self.last_pos_mm = pos
            self.joint_sink.update_mm(*pos)
            return

        self.on_log(f"[uno] {line}")

    def apply_override_dict(self, doc: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            ov = self.overrides
            if "hotend_c" in doc:
                ov.hotend_c = None if doc["hotend_c"] is None else float(doc["hotend_c"])
            if "bed_c" in doc:
                ov.bed_c = None if doc["bed_c"] is None else float(doc["bed_c"])
            if "fan_rpm" in doc:
                ov.fan_rpm = None if doc["fan_rpm"] is None else float(doc["fan_rpm"])
            if "ambient_c" in doc and doc["ambient_c"] is not None:
                ov.ambient_c = float(doc["ambient_c"])
            if "thermistor_open" in doc:
                ov.thermistor_open = bool(doc["thermistor_open"])
            if "thermistor_short" in doc:
                ov.thermistor_short = bool(doc["thermistor_short"])
            if "heater_stuck_on" in doc:
                self.hot.heater_stuck_on = bool(doc["heater_stuck_on"])
            if doc.get("clear"):
                self.overrides = OverrideState()
                self.hot.heater_stuck_on = False
            return self.status_snapshot()

    def status_snapshot(self) -> dict[str, Any]:
        return {
            "seq": self.seq,
            "uno_state": self.uno_state,
            "plant": {
                "hotend_c": round(self.hot.temp_c, 2),
                "bed_c": round(self.bed.temp_c, 2),
                "fan_rpm": round(self.fan.rpm, 1),
                "hotend_duty": round(self.last_hot_duty, 3),
                "bed_duty": round(self.last_bed_duty, 3),
                "fan_pwm": round(self.last_fan_pwm, 3),
            },
            "position_mm": list(self.last_pos_mm),
            "joints_m": list(self.joint_sink.last_joints_m),
            "overrides": {
                "hotend_c": self.overrides.hotend_c,
                "bed_c": self.overrides.bed_c,
                "fan_rpm": self.overrides.fan_rpm,
                "thermistor_open": self.overrides.thermistor_open,
                "thermistor_short": self.overrides.thermistor_short,
                "heater_stuck_on": self.hot.heater_stuck_on,
            },
        }

class _OverrideHttpHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt: str, *args: Any) -> None:
        pass

    def _send_json(self, code: int, body: dict[str, Any]) -> None:
        raw = json.dumps(body).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self) -> None:
        if self.path == "/status":
            with self.server.session.lock:  # type: ignore[attr-defined]
                snap = self.server.session.status_snapshot()  # type: ignore[attr-defined]
            self._send_json(200, snap)
        else:
            self._send_json(404, {"error": "not found"})

    def do_POST(self) -> None:
        if self.path != "/override":
            self._send_json(404, {"error": "not found"})
            return
        length = int(self.headers.get("Content-Length", "0"))
        doc = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
        snap = self.server.session.apply_override_dict(doc)  # type: ignore[attr-defined]
        self._send_json(200, snap)

def _cli_loop(session: HilGazeboSession, stop_event: threading.Event) -> None:
    print("Live Sensor Override CLI (type 'help' for commands):")
    while not stop_event.is_set():
        try:
            raw = input("hil-sim> ").strip()
        except (EOFError, KeyboardInterrupt):
            stop_event.set()
            return
        if not raw:
            continue
        parts = raw.split()
        cmd = parts[0].lower()
        if cmd in ("quit", "exit", "q"):
            stop_event.set()
            return
        if cmd == "help":
            print(
                "  hotend <temp_c|auto>   override hotend thermistor reading (or return to physics)\n"
                "  bed <temp_c|auto>      override bed thermistor reading (or return to physics)\n"
                "  fan <rpm|auto>         override fan tach RPM (e.g. 'fan 0' for stall)\n"
                "  open                   simulate open-circuit hotend thermistor (nan)\n"
                "  short                  simulate shorted hotend thermistor (1000C -> MAXTEMP)\n"
                "  stuck <on|off>         force hotend heater stuck ON in simulated plant\n"
                "  clear                  clear all overrides and return to physics\n"
                "  status                 print current plant temps, duties, and XYZ position"
            )
            continue
        if cmd == "status":
            with session.lock:
                print(json.dumps(session.status_snapshot(), indent=2))
            continue
        if cmd == "clear":
            session.apply_override_dict({"clear": True})
            print("Cleared all sensor/fault overrides.")
            continue
        if cmd == "open":
            session.apply_override_dict({"thermistor_open": True})
            print("Injected THERMISTOR_OPEN (hotend -> nan)")
            continue
        if cmd == "short":
            session.apply_override_dict({"thermistor_short": True})
            print("Injected THERMISTOR_SHORT (hotend -> 1000.0C)")
            continue
        if cmd == "stuck" and len(parts) == 2:
            session.apply_override_dict({"heater_stuck_on": parts[1].lower() == "on"})
            print(f"Set heater_stuck_on={parts[1].lower() == 'on'}")
            continue
        if cmd in ("hotend", "bed", "fan") and len(parts) == 2:
            key = {"hotend": "hotend_c", "bed": "bed_c", "fan": "fan_rpm"}[cmd]
            val = None if parts[1].lower() == "auto" else float(parts[1])
            session.apply_override_dict({key: val})
            print(f"Set {key}={val}")
            continue
        print("Unknown command. Type 'help'.")

def main() -> None:
    parser = argparse.ArgumentParser(description="Tokos Sprint 2.5 USB-UART <-> Gazebo & Live Sensor Bridge")
    parser.add_argument("--port", default="/dev/ttyACM0", help="UNO USB serial device (default /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=9600, help="USB baud rate (default 9600 real baud)")
    parser.add_argument("--hz", type=float, default=10.0, help="Sensor update rate in Hz (default 10)")
    parser.add_argument("--gazebo", action="store_true", help="Publish X/Y/Z joint commands to Gazebo")
    parser.add_argument("--http-port", type=int, default=8090, help="Local HTTP override port (default 8090)")
    args = parser.parse_args()

    import serial  # pyserial

    sink = GazeboJointSink(enabled=args.gazebo)
    session = HilGazeboSession(joint_sink=sink, on_log=print)

    httpd = ThreadingHTTPServer(("0.0.0.0", args.http_port), _OverrideHttpHandler)
    httpd.session = session  # type: ignore[attr-defined]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    ser = serial.Serial(args.port, baudrate=args.baud, timeout=0.02)
    print(f"Connected to UNO on {args.port} @ {args.baud} baud (Gazebo={sink.enabled}, Override HTTP=:{args.http_port})")

    stop_event = threading.Event()
    if sys.stdin.isatty():
        threading.Thread(target=_cli_loop, args=(session, stop_event), daemon=True).start()

    dt = 1.0 / max(1.0, args.hz)
    rx_buf = b""
    next_tick = time.monotonic()

    try:
        while not stop_event.is_set():
            chunk = ser.read(256)
            if chunk:
                rx_buf += chunk
                while b"\n" in rx_buf:
                    raw_line, rx_buf = rx_buf.split(b"\n", 1)
                    session.handle_uno_line(raw_line.decode("ascii", errors="replace"))

            now = time.monotonic()
            if now >= next_tick:
                next_tick = now + dt
                s_line = session.step_and_build_sensor_frame(dt)
                ser.write((s_line + "\n").encode("ascii"))
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        ser.close()
        print("HIL Gazebo bridge stopped.")

if __name__ == "__main__":
    main()
