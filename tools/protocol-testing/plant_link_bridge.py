"""Laptop side of the hardware in the loop test.

It plays the printer for a real UNO. It runs the heater, bed and fan models, sends the UNO what the
sensors would read, takes the heater and fan output the UNO answers with, and feeds it back into the
models. The rules are in contracts/protocols/pc-uno/plant-link.md.

Run it:
    python3 tools/protocol-testing/plant_link_bridge.py /dev/ttyACM0
    python3 tools/protocol-testing/plant_link_bridge.py /dev/ttyACM0 gazebo

Add the word gazebo to also move the printer in a running Gazebo to follow the UNO's position.
Set GZ_CMD to the Gazebo command if it is not called gz (for the snap it is /snap/bin/gazebo.gz).

While it runs you can type:
    M104 S200            any command from the esp32-uno protocol, sent to the UNO
    !help                the bridge commands (change values, break things, quit)
"""
from __future__ import annotations

import dataclasses
import math
import os
import re
import select
import shutil
import subprocess
import sys
import termios
import time
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
SRC = os.path.join(ROOT, "simulation", "ros2_ws", "src")
for _pkg in ("printer_plant", "sensor_emulator", "controller_emulator", "fault_injector"):
    sys.path.insert(0, os.path.join(SRC, _pkg))

from controller_emulator.kinematics import mm_to_joint_m  # noqa: E402
from fault_injector.scenario import FAULT_KINDS  # noqa: E402
from printer_plant.models import Fan, FanParams, ThermalParams, ThermalZone, apply_plant_fault  # noqa: E402
from sensor_emulator.sensing import TachChannel, ThermistorChannel, apply_sensor_fault  # noqa: E402

FRAME_PERIOD_S = 0.05
ACK_TIMEOUT_S = 1.0
HELP = """bridge commands:
  !hotend 260            set the true hotend temperature once (the UNO must bring it back)
  !bed 80                set the true bed temperature once
  !ambient 30            change the room temperature
  !fan stall | run       stop the fan, or let it run again
  !sense hotend 300      force what the hotend sensor reports   (!sense hotend off clears it)
  !sense bed 300         same for the bed
  !sense rpm 0           same for the fan tachometer
  !fault KIND on | off   inject a fault, for example HEATER_FAIL_HOTEND (kinds are in contracts/enums/fault-kind.yaml)
  !clear                 remove every fault and override
  !status                print one status line now
  !q                     quit
anything else is sent to the UNO as a command, for example  M104 S200  or  G1 X100 Y50 Z5 F3000"""


def xor_checksum(text: str) -> int:
    value = 0
    for ch in text:
        value ^= ord(ch)
    return value


class FdLink:
    """Lines over a pair of file descriptors. A serial port uses the same descriptor twice."""

    def __init__(self, read_fd: int, write_fd: int | None = None) -> None:
        self.read_fd = read_fd
        self.write_fd = read_fd if write_fd is None else write_fd
        os.set_blocking(self.read_fd, False)
        self._buf = b""

    def read_lines(self) -> list[str]:
        try:
            data = os.read(self.read_fd, 4096)
        except (BlockingIOError, InterruptedError):
            data = b""
        self._buf += data
        lines = []
        while b"\n" in self._buf:
            raw, self._buf = self._buf.split(b"\n", 1)
            text = raw.decode("ascii", errors="replace").strip("\r")
            if text:
                lines.append(text)
        return lines

    def write_line(self, text: str) -> None:
        data = (text + "\n").encode("ascii", errors="replace")
        while data:
            try:
                n = os.write(self.write_fd, data)
                data = data[n:]
            except BlockingIOError:
                select.select([], [self.write_fd], [], 0.05)


def open_serial(path: str) -> FdLink:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[4] = attrs[5] = termios.B9600
    attrs[2] |= termios.CLOCAL | termios.CREAD
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return FdLink(fd)


class GazeboMirror:
    """Moves the printer joints in a running Gazebo to follow the UNO's position.

    It runs the gz command for every move. That is slow but needs nothing installed.
    The ROS bridge in a later step replaces it."""

    TOPICS = ("/tokos/x/cmd_pos", "/tokos/y/cmd_pos", "/tokos/z/cmd_pos")

    def __init__(self) -> None:
        self.cmd = os.environ.get("GZ_CMD") or shutil.which("gz") or "/snap/bin/gazebo.gz"
        self._last = [None, None, None]
        self._running: list[subprocess.Popen] = []

    def move(self, x_mm: float, y_mm: float, z_mm: float) -> None:
        self._running = [p for p in self._running if p.poll() is None]
        joints = mm_to_joint_m(x_mm, y_mm, z_mm)
        for i, topic in enumerate(self.TOPICS):
            if self._last[i] is not None and abs(joints[i] - self._last[i]) < 0.0005:
                continue
            if len(self._running) >= 6:
                return
            self._last[i] = joints[i]
            try:
                self._running.append(subprocess.Popen(
                    [self.cmd, "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {joints[i]:.5f}"],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
            except OSError as err:
                print(f"gazebo mirror: cannot run {self.cmd}: {err}")
                self.cmd = ""
                return


class PlantLinkBridge:
    def __init__(self, link: FdLink, mirror: GazeboMirror | None = None, out=print) -> None:
        self.link = link
        self.mirror = mirror
        self.out = out
        self.hot = ThermalZone(ThermalParams.hotend())
        self.bed = ThermalZone(ThermalParams.bed())
        self.fan = Fan(FanParams())
        self.s_hot = ThermistorChannel(seed=1)
        self.s_bed = ThermistorChannel(seed=3)
        self.s_tach = TachChannel()
        self.forced = {"hotend": None, "bed": None, "rpm": None}
        self.ambient_c = 25.0
        self.seq = 0
        self.sent_at: dict[int, float] = {}
        self.fifo: list[str] = []  # one entry per command waiting for its ok: "show" or "silent"
        self.last_ack_s: float | None = None
        self.warned_no_ack = False
        self.uno = {"hotend_target": 0.0, "bed_target": 0.0, "fan_rpm_target": 0.0, "state": "?"}
        self.duty = {"hotend": 0.0, "bed": 0.0, "fan": 0.0}
        self.position = (0.0, 0.0, 0.0)
        self.stats = {"sent": 0, "acked": 0, "bad": 0, "delay_ms": 0.0}
        self.quit = False
        self._t_last = None
        self._next_frame = 0.0
        self._next_poll = 0.0
        self._next_mirror = 0.0
        self._next_status = 0.0

    # ----- plant and sensors -------------------------------------------------------------
    def _sensed(self, name: str, truth: float, channel) -> float | None:
        if self.forced[name] is not None:
            return self.forced[name]
        return channel.read(truth)

    def step_plant(self, now: float) -> None:
        if self._t_last is None:
            self._t_last = now
            return
        dt = min(now - self._t_last, 0.2)
        self._t_last = now
        if dt <= 0.0:
            return
        self.hot.step(dt)
        self.bed.step(dt)
        self.fan.step(dt)

    def send_frame(self, now: float) -> None:
        hot = self._sensed("hotend", self.hot.temp_c, self.s_hot)
        bed = self._sensed("bed", self.bed.temp_c, self.s_bed)
        rpm = self.forced["rpm"] if self.forced["rpm"] is not None else self.s_tach.read(self.fan.rpm)
        fmt = lambda v: "nan" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.2f}"
        body = f"S {self.seq} {fmt(hot)} {fmt(bed)} {rpm:.0f} {self.ambient_c:.2f}"
        self.link.write_line(f"{body}*{xor_checksum(body)}")
        self.sent_at[self.seq] = now
        if len(self.sent_at) > 64:
            self.sent_at.pop(min(self.sent_at))
        self.seq += 1
        self.stats["sent"] += 1

    # ----- lines from the UNO ------------------------------------------------------------
    def handle_line(self, line: str, now: float) -> None:
        if line.startswith("A "):
            self._handle_output_frame(line, now)
        elif line.startswith("#"):
            self.out(f"UNO# {line[1:].strip()}")
        elif line == "ok" or line.startswith("ok "):
            kind = self.fifo.pop(0) if self.fifo else "show"
            self._parse_m105(line)
            if kind == "show":
                self.out(f"UNO> {line}")
        else:
            m = re.match(r"X:(-?[\d.]+) Y:(-?[\d.]+) Z:(-?[\d.]+)", line)
            silent = bool(m) and bool(self.fifo) and self.fifo[0] == "silent"
            if m:
                self.position = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
            if not silent:
                self.out(f"UNO> {line}")

    def _handle_output_frame(self, line: str, now: float) -> None:
        body, star, tail = line.rpartition("*")
        parts = body.split(" ")
        try:
            ok = star == "*" and int(tail) == xor_checksum(body) and len(parts) == 6
            seq = int(parts[1])
            hd, bd, fp = float(parts[2]), float(parts[3]), float(parts[4])
        except (ValueError, IndexError):
            ok = False
        if not ok:
            self.stats["bad"] += 1
            return
        self.hot.set_duty(hd)
        self.bed.set_duty(bd)
        self.fan.set_pwm(fp)
        self.duty = {"hotend": hd, "bed": bd, "fan": fp}
        self.uno["state"] = parts[5]
        self.stats["acked"] += 1
        self.last_ack_s = now
        if self.warned_no_ack:
            self.out("bridge: the UNO answers again")
            self.warned_no_ack = False
        if seq in self.sent_at:
            self.stats["delay_ms"] = (now - self.sent_at.pop(seq)) * 1000.0

    def _parse_m105(self, line: str) -> None:
        m = re.search(r"T:(-?[\d.]+) /(-?[\d.]+) B:(-?[\d.]+) /(-?[\d.]+).*F:(\d+) /(\d+) S:([RH])", line)
        if m:
            self.uno = {"hotend_target": float(m.group(2)), "bed_target": float(m.group(4)),
                        "fan_rpm_target": float(m.group(6)), "state": m.group(7)}

    def check_ack_timeout(self, now: float) -> None:
        """Rule 6: a controller that stops answering must not leave the heaters on."""
        if self.last_ack_s is None:
            return
        if now - self.last_ack_s > ACK_TIMEOUT_S:
            self.hot.set_duty(0.0)
            self.bed.set_duty(0.0)
            if not self.warned_no_ack:
                self.out("bridge: no answer from the UNO for 1 second, heaters set to zero")
                self.warned_no_ack = True

    # ----- commands to the UNO and bridge commands ---------------------------------------
    def send_command(self, text: str, silent: bool = False) -> None:
        self.link.write_line(text)
        if not text.upper().startswith("M112"):
            self.fifo.append("silent" if silent else "show")

    def bridge_command(self, text: str) -> None:
        words = text[1:].split()
        if not words:
            return
        cmd, args = words[0].lower(), words[1:]
        try:
            if cmd == "help":
                self.out(HELP)
            elif cmd == "q":
                self.quit = True
            elif cmd == "hotend":
                self.hot.temp_c = float(args[0])
            elif cmd == "bed":
                self.bed.temp_c = float(args[0])
            elif cmd == "ambient":
                self.ambient_c = float(args[0])
                for zone in (self.hot, self.bed):
                    zone.params = dataclasses.replace(zone.params, ambient_c=self.ambient_c)
            elif cmd == "fan":
                self.fan.stalled = args[0].lower() == "stall"
            elif cmd == "sense":
                key = {"hotend": "hotend", "bed": "bed", "rpm": "rpm"}[args[0].lower()]
                self.forced[key] = None if args[1].lower() == "off" else float(args[1])
            elif cmd == "fault":
                kind, active = args[0].upper(), args[1].lower() == "on"
                if kind not in FAULT_KINDS:
                    self.out("unknown fault kind, see contracts/enums/fault-kind.yaml")
                elif not apply_plant_fault(kind, active, self.hot, self.bed, self.fan):
                    apply_sensor_fault(kind, active, self.s_hot, self.s_bed, self.s_tach)
            elif cmd == "clear":
                for kind in FAULT_KINDS:
                    if not apply_plant_fault(kind, False, self.hot, self.bed, self.fan):
                        apply_sensor_fault(kind, False, self.s_hot, self.s_bed, self.s_tach)
                self.forced = {"hotend": None, "bed": None, "rpm": None}
            elif cmd == "status":
                self.out(self.status_line())
            else:
                self.out("unknown bridge command, type !help")
        except (IndexError, ValueError, KeyError):
            self.out("could not read that, type !help")

    def status_line(self) -> str:
        u = self.uno
        return (f"hotend {self.hot.temp_c:6.1f}/{u['hotend_target']:5.1f}C duty {self.duty['hotend']:.2f} | "
                f"bed {self.bed.temp_c:5.1f}/{u['bed_target']:4.1f}C duty {self.duty['bed']:.2f} | "
                f"fan {self.fan.rpm:5.0f}/{u['fan_rpm_target']:.0f}rpm pwm {self.duty['fan']:.2f} | "
                f"UNO {u['state']} | pos {self.position[0]:.0f},{self.position[1]:.0f},{self.position[2]:.0f} | "
                f"frames {self.stats['acked']}/{self.stats['sent']} delay {self.stats['delay_ms']:.0f}ms")

    # ----- the loop ----------------------------------------------------------------------
    def tick(self, now: float) -> None:
        self.step_plant(now)
        if now >= self._next_frame:
            self._next_frame = now + FRAME_PERIOD_S
            self.send_frame(now)
        if now >= self._next_poll:
            self._next_poll = now + 1.0
            self.send_command("M105", silent=True)
        if self.mirror and now >= self._next_mirror:
            self._next_mirror = now + 0.25
            self.send_command("M114", silent=True)
            self.mirror.move(*self.position)
        for line in self.link.read_lines():
            self.handle_line(line, now)
        self.check_ack_timeout(now)
        if now >= self._next_status:
            self._next_status = now + 1.0
            self.out(self.status_line())

    def run(self, console_fd: int | None = None, seconds: float | None = None, settle_s: float = 0.0) -> None:
        start = time.monotonic()
        if settle_s:
            time.sleep(settle_s)
            self.link.read_lines()
        typed = b""
        while not self.quit:
            now = time.monotonic()
            if seconds is not None and now - start > seconds:
                break
            if console_fd is not None:
                ready, _, _ = select.select([console_fd], [], [], 0)
                if ready:
                    data = os.read(console_fd, 1024)
                    if not data:
                        console_fd = None
                    typed += data
                    while b"\n" in typed:
                        raw, typed = typed.split(b"\n", 1)
                        text = raw.decode("utf-8", errors="replace").strip()
                        if text.startswith("!"):
                            self.bridge_command(text)
                        elif text:
                            self.send_command(text)
            self.tick(now)
            time.sleep(0.005)


def main() -> None:
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    port = sys.argv[1]
    mirror = GazeboMirror() if "gazebo" in sys.argv[2:] else None
    try:
        link = open_serial(port)
    except OSError as err:
        print(f"cannot open {port}: {err}")
        print("Is the Arduino IDE serial monitor closed? Is your user in the dialout group?")
        sys.exit(1)
    print(f"Connected to {port}. Waiting 2 seconds for the UNO to restart.")
    print("Type !help for the bridge commands. Ctrl+C or !q to quit.")
    bridge = PlantLinkBridge(link, mirror)
    try:
        bridge.run(console_fd=sys.stdin.fileno(), settle_s=2.0)
    except KeyboardInterrupt:
        pass
    print("bridge stopped")


if __name__ == "__main__":
    main()
