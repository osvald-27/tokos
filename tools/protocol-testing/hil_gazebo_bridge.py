"""Experimental Sprint 2.5 USB-UART <-> Gazebo + Live Slider Control Panel.

Open http://<laptop-ip>:8090 on your laptop or phone browser for real-time sliders
(Hotend 0-260 C, Bed 0-120 C, Fan 0-6000 RPM, Fault triggers) and live X/Y/Z toolpath view.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import socket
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

SLIDER_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tokos HIL Plant & Gazebo Control</title>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; background:#0b1120; color:#f1f5f9; margin:0; padding:16px; }
  .wrap { max-width:560px; margin:0 auto; }
  h1 { font-size:1.25rem; margin:0 0 12px; display:flex; justify-content:space-between; align-items:center; }
  .pill { padding:4px 10px; border-radius:999px; font-size:0.8rem; background:#1e293b; border:1px solid #334155; }
  .card { background:#1e293b; border:1px solid #334155; border-radius:12px; padding:14px; margin-bottom:14px; }
  .row { margin-bottom:14px; }
  .row-hdr { display:flex; justify-content:space-between; font-size:0.9rem; margin-bottom:4px; }
  input[type=range] { width:100%; accent-color:#3b82f6; height:28px; }
  .btns { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; }
  button { padding:10px; border-radius:8px; border:1px solid #475569; background:#334155; color:#f8fafc; font-weight:600; cursor:pointer; }
  button.ok { background:#16a34a; border-color:#16a34a; }
  button.bad { background:#dc2626; border-color:#dc2626; }
  canvas { width:100%; height:220px; background:#0f172a; border-radius:8px; border:1px solid #334155; display:block; }
  .muted { color:#94a3b8; font-size:0.8rem; }
</style>
</head>
<body>
<div class="wrap">
  <h1>UNO Plant & Gazebo Twin <span class="pill" id="unoSt">UNO: --</span></h1>

  <div class="card">
    <div class="row">
      <div class="row-hdr"><span>Hotend Sensor Override (0 - 260 °C)</span><strong id="hotLbl">Physics Auto</strong></div>
      <input type="range" id="hotSl" min="0" max="260" step="1" value="25" oninput="setOv('hotend_c', Number(this.value))">
    </div>
    <div class="row">
      <div class="row-hdr"><span>Bed Sensor Override (0 - 120 °C)</span><strong id="bedLbl">Physics Auto</strong></div>
      <input type="range" id="bedSl" min="0" max="120" step="1" value="25" oninput="setOv('bed_c', Number(this.value))">
    </div>
    <div class="row" style="margin-bottom:8px;">
      <div class="row-hdr"><span>Fan Tach Override (0 - 6000 RPM)</span><strong id="fanLbl">Physics Auto</strong></div>
      <input type="range" id="fanSl" min="0" max="6000" step="100" value="0" oninput="setOv('fan_rpm', Number(this.value))">
    </div>
    <div class="btns">
      <button class="ok" onclick="setOv('clear', true)">Physics Auto</button>
      <button class="bad" onclick="setOv('thermistor_open', true)">Open Thermistor</button>
      <button class="bad" onclick="setOv('thermistor_short', true)">Short (MAXTEMP)</button>
      <button onclick="setOv('reset', true)" style="grid-column:1/-1">Reset UNO after a fault</button>
    </div>
  </div>

  <div class="card">
    <div class="row-hdr"><span>Test the UNO directly (no ESP32)</span></div>
    <div class="row"><div class="row-hdr"><span>X (mm)</span><strong id="Xv">0</strong></div>
      <input type="range" min="0" max="220" value="0" oninput="document.getElementById('Xv').textContent=this.value" onchange="setOv('gcode', ['G1 X'+this.value+' F3000'])"></div>
    <div class="row"><div class="row-hdr"><span>Y (mm)</span><strong id="Yv">0</strong></div>
      <input type="range" min="0" max="220" value="0" oninput="document.getElementById('Yv').textContent=this.value" onchange="setOv('gcode', ['G1 Y'+this.value+' F3000'])"></div>
    <div class="row"><div class="row-hdr"><span>Z (mm)</span><strong id="Zv">0</strong></div>
      <input type="range" min="0" max="200" value="0" oninput="document.getElementById('Zv').textContent=this.value" onchange="setOv('gcode', ['G1 Z'+this.value+' F600'])"></div>
    <div class="btns">
      <button class="ok" onclick="setOv('gcode', ['G28','G1 Z5 F600','G1 X50 Y50 F3000','G1 X170 Y50','G1 X170 Y170','G1 X50 Y170','G1 X50 Y50','G28'])">Print test square</button>
      <button onclick="setOv('gcode', ['G28'])">Home</button>
      <button class="bad" onclick="setOv('stop', true)">Stop</button>
    </div>
  </div>

  <div class="card">
    <div class="row-hdr"><span>Live Gazebo Toolhead Position (220 x 220 mm Bed)</span><strong id="xyzLbl">X:0 Y:0 Z:0</strong></div>
    <canvas id="bedCanvas" width="440" height="220"></canvas>
    <div class="muted" id="dutyLbl" style="margin-top:6px;">PID Duties -> Hotend: 0% | Bed: 0% | Fan: 0%</div>
  </div>
</div>
<script>
const trail = [];
async function setOv(key, val) {
  const body = {};
  body[key] = val;
  await fetch('/override', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
  poll();
}
function drawBed(pos) {
  const c = document.getElementById('bedCanvas');
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(0, 0, c.width, c.height);
  ctx.strokeStyle = '#1e293b';
  for (let i = 0; i <= 220; i += 20) {
    const x = (i / 220) * c.width;
    const y = c.height - (i / 220) * c.height;
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, c.height); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(c.width, y); ctx.stroke();
  }
  if (trail.length > 1) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    trail.forEach((p, idx) => {
      const px = (p[0] / 220) * c.width;
      const py = c.height - (p[1] / 220) * c.height;
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }
  const hx = (pos[0] / 220) * c.width;
  const hy = c.height - (pos[1] / 220) * c.height;
  ctx.fillStyle = '#f97316';
  ctx.beginPath(); ctx.arc(hx, hy, 6, 0, Math.PI * 2); ctx.fill();
}
async function poll() {
  try {
    const r = await fetch('/status');
    const d = await r.json();
    document.getElementById('unoSt').textContent = `UNO: ${d.uno_state === 'S' ? 'NOT ANSWERING' : (d.uno_state === 'H' ? 'HALTED' : 'RUN')} (seq ${d.seq})`;
    const ov = d.overrides;
    document.getElementById('hotLbl').textContent = ov.thermistor_open ? 'OPEN (nan)' : (ov.thermistor_short ? 'SHORT (1000°C)' : (ov.hotend_c !== null ? `${ov.hotend_c}°C (Manual)` : `${d.plant.hotend_c}°C (Physics)`));
    document.getElementById('bedLbl').textContent = ov.bed_c !== null ? `${ov.bed_c}°C (Manual)` : `${d.plant.bed_c}°C (Physics)`;
    document.getElementById('fanLbl').textContent = ov.fan_rpm !== null ? `${ov.fan_rpm} RPM (Manual)` : `${d.plant.fan_rpm} RPM (Physics)`;
    document.getElementById('dutyLbl').textContent = `PID Duties -> Hotend: ${Math.round(d.plant.hotend_duty*100)}% | Bed: ${Math.round(d.plant.bed_duty*100)}% | Fan: ${Math.round(d.plant.fan_pwm*100)}%`;
    const pos = d.position_mm;
    document.getElementById('xyzLbl').textContent = `X:${pos[0].toFixed(1)} Y:${pos[1].toFixed(1)} Z:${pos[2].toFixed(2)}`;
    if (!trail.length || trail[trail.length-1][0] !== pos[0] || trail[trail.length-1][1] !== pos[1]) {
      trail.push(pos);
      if (trail.length > 300) trail.shift();
    }
    drawBed(pos);
  } catch (e) {}
}
setInterval(poll, 400);
poll();
</script>
</body>
</html>
"""

def parse_position_frame(raw: str) -> tuple[float, float, float] | None:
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

def laptop_ip() -> str:
    """The address this laptop has right now, so nothing old is ever printed."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"

class GazeboJointSink:
    """Publishes target joint positions (metres) to native Gazebo or running Docker Gazebo."""

    def __init__(self, enabled: bool = False) -> None:
        self.mode = "off"
        self.container: str | None = None
        if enabled:
            if shutil.which("gz") is not None:
                self.mode = "native"
            elif shutil.which("docker") is not None:
                res = subprocess.run(
                    ["docker", "ps", "--format", "{{.Names}}"],
                    capture_output=True, text=True, check=False,
                )
                for name in res.stdout.splitlines():
                    if "sim" in name or "gazebo" in name or "tokos" in name:
                        self.mode = "docker"
                        self.container = name.strip()
                        break
        self.enabled = self.mode != "off"
        self.last_joints_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._lock = threading.Lock()
        self._dirty = False
        if self.enabled:
            threading.Thread(target=self._worker, daemon=True).start()

    def update_mm(self, x_mm: float, y_mm: float, z_mm: float) -> tuple[float, float, float]:
        joints = mm_to_joint_m(x_mm, y_mm, z_mm)
        with self._lock:
            self.last_joints_m = joints
            self._dirty = True
        return joints

    def _worker(self) -> None:
        topics = ("/tokos/x/cmd_pos", "/tokos/y/cmd_pos", "/tokos/z/cmd_pos")
        sent_at, warned = 0.0, False
        while True:
            time.sleep(0.05)
            with self._lock:
                # also resend every second, in case Gazebo started after the last move
                if not self._dirty and time.monotonic() - sent_at < 1.0:
                    continue
                sent_at = time.monotonic()
                joints = self.last_joints_m
                self._dirty = False
            for topic, val in zip(topics, joints):
                cmd = ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {val:.5f}"]
                if self.mode == "docker" and self.container:
                    # gz is only on PATH inside the container after ROS is sourced
                    cmd = ["docker", "exec", self.container, "bash", "-c",
                           'source /opt/ros/jazzy/setup.bash && exec "$@"', "gz"] + cmd
                try:
                    res = subprocess.run(cmd, capture_output=True, text=True, timeout=3.0, check=False)
                    if res.returncode and not warned:
                        warned = True
                        print(f"[gazebo] publish failed: {res.stderr.strip()}")
                except (OSError, subprocess.TimeoutExpired):
                    pass  # a slow Gazebo must not stop the updates for good

class HilGazeboSession:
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
        self.reset_requested = False
        self.heard_at = time.monotonic()   # last time the UNO answered
        self.gcode: list[str] = []   # lines typed on the web page, sent over USB
        self.waiting_ok = False
        self.uno_state = "R"
        self.last_hot_duty = 0.0
        self.last_bed_duty = 0.0
        self.last_fan_pwm = 0.0
        self.last_pos_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_uno_line: str = ""

    def step_and_build_sensor_frame(self, dt: float) -> str:
        with self.lock:
            if time.monotonic() - self.heard_at > 3.0:
                # a silent UNO cannot be driving heaters, so let the model cool
                if self.uno_state != "S":
                    print("[bridge] WARNING: the UNO stopped answering. Press Reset on the slider page.")
                self.uno_state = "S"
                self.last_hot_duty = self.last_bed_duty = self.last_fan_pwm = 0.0
                self.hot.set_duty(0.0)
                self.bed.set_duty(0.0)
                self.fan.set_pwm(0.0)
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
        if line == "ok" or line.startswith("Error:"):
            self.waiting_ok = False
        if line.startswith("Error:"):
            self.gcode.clear()
        if not line or line == "echo:busy: processing":
            return
        with self.lock:
            self.last_uno_line = line

        out = parse_output_frame(line)
        if out is not None:
            with self.lock:
                self.heard_at = time.monotonic()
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
            self.on_log(f"[move] X={pos[0]:.2f} Y={pos[1]:.2f} Z={pos[2]:.2f}")
            return

        self.on_log(f"[uno] {line}")

    def apply_override_dict(self, doc: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            ov = self.overrides
            if "hotend_c" in doc:
                ov.thermistor_open = False
                ov.thermistor_short = False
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
            if doc.get("gcode"):
                self.gcode.extend(str(g).strip() for g in doc["gcode"])
            if doc.get("stop"):
                self.gcode[:] = ["M410"]
                self.waiting_ok = False
            if doc.get("reset"):
                self.gcode.clear()
                self.waiting_ok = False
                self.reset_requested = True
            if doc.get("clear") or doc.get("reset"):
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

    def _send_bytes(self, code: int, ctype: str, raw: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _send_json(self, code: int, body: dict[str, Any]) -> None:
        self._send_bytes(code, "application/json", json.dumps(body).encode("utf-8"))

    def do_GET(self) -> None:
        if self.path == "/":
            self._send_bytes(200, "text/html; charset=utf-8", SLIDER_HTML.encode("utf-8"))
        elif self.path == "/status":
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

def main() -> None:
    parser = argparse.ArgumentParser(description="Tokos Sprint 2.5 USB-UART <-> Gazebo & Live Slider Control Panel")
    parser.add_argument("--port", default="/dev/ttyACM0", help="UNO USB serial device (default /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=9600, help="USB baud rate (default 9600)")
    parser.add_argument("--hz", type=float, default=5.0, help="Sensor update rate in Hz (default 5)")
    parser.add_argument("--gazebo", action="store_true", help="Publish X/Y/Z joint commands to Gazebo")
    parser.add_argument("--http-port", type=int, default=8090, help="Slider Web UI port (default 8090)")
    args = parser.parse_args()

    import serial  # pyserial

    sink = GazeboJointSink(enabled=args.gazebo)
    session = HilGazeboSession(joint_sink=sink, on_log=print)
    if args.gazebo and not sink.enabled:
        print("WARNING: Gazebo not found, the 3D printer will NOT move. Start run-gazebo.sh first.")

    httpd = ThreadingHTTPServer(("0.0.0.0", args.http_port), _OverrideHttpHandler)
    httpd.session = session  # type: ignore[attr-defined]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    ser = serial.Serial(args.port, baudrate=args.baud, timeout=0.02)
    print(f"Connected to UNO on {args.port} @ {args.baud} baud (Gazebo={sink.mode})")
    print(f"Open Slider & Live Gazebo Visualizer at: http://{laptop_ip()}:{args.http_port}")

    dt = 1.0 / max(1.0, args.hz)
    rx_buf = b""
    next_tick = time.monotonic()

    try:
        while True:
            chunk = ser.read(256)
            if chunk:
                rx_buf += chunk
                while b"\n" in rx_buf:
                    raw_line, rx_buf = rx_buf.split(b"\n", 1)
                    session.handle_uno_line(raw_line.decode("ascii", errors="replace"))

            if session.reset_requested:
                session.reset_requested = False
                ser.dtr = False          # real hardware reset, works even if frozen
                time.sleep(0.2)
                ser.dtr = True
                time.sleep(1.5)
                session.heard_at = time.monotonic()

            if session.gcode and not session.waiting_ok:
                g = session.gcode.pop(0)
                print(f"[web->uno] {g}")
                session.waiting_ok = True
                ser.write((g + "\n").encode("ascii", errors="ignore"))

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
