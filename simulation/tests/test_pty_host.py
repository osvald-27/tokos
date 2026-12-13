"""End to end over a serial device: ESP32 stand-in host to PtyBridge to UNO emulator to plant."""
import tempfile
import threading
import time
import os

from controller_emulator.pty_bridge import PtyBridge
from rig import Rig
from uno_host import UnoHost


def _run_sim(rig, bridge, stop):
    now = 0.0
    while not stop.is_set():
        rig.hot.step(rig.dt); rig.bed.step(rig.dt); rig.fan.step(rig.dt)
        now += rig.dt
        bridge.poll(now)
        if int(now / rig.dt) % 50 == 0:
            time.sleep(0.0005)


def _start():
    rig = Rig(dt=0.01)
    link = os.path.join(tempfile.mkdtemp(), "uno_tty")
    bridge = PtyBridge(rig.uno, link)
    stop = threading.Event()
    thread = threading.Thread(target=_run_sim, args=(rig, bridge, stop), daemon=True)
    thread.start()
    return rig, bridge, stop, thread, link


def test_host_streams_a_small_job_with_flow_control():
    rig, bridge, stop, thread, link = _start()
    try:
        host = UnoHost(link)
        job = ["M115", "G28", "M140 S40", "M104 S120", "M109 S120", "G1 X20 Y20 F6000",
               "G1 X40 Y20 E1 F3000", "M400", "M104 S0", "M140 S0", "M107"]
        assert host.stream(job, ok_timeout_s=120.0) == len(job)
        assert any(line.startswith("Cap:CANCEL:1") for line in host.trace)
        assert any(line.startswith("T:") for line in host.trace), "keep alive lines during M109"
        assert abs(rig.uno.pos[0] - 40.0) < 1e-6
        assert rig.uno.hotend_target == 0.0
        host.close()
    finally:
        stop.set(); thread.join(2); bridge.close()


def test_host_survives_a_corrupted_line_by_resending():
    rig, bridge, stop, thread, link = _start()
    try:
        host = UnoHost(link)
        host.stream([])
        import uno_host
        corrupted = uno_host.frame(1, "M105").replace("M105", "M106")
        host._write(corrupted)
        deadline = time.monotonic() + 5
        seen = []
        while time.monotonic() < deadline:
            line = host._readline(deadline)
            seen.append(line)
            if line == "ok":
                break
        assert any(l.startswith("Error:checksum mismatch") for l in seen)
        assert "Resend: 1" in seen
        replies = host.command("M105")
        assert replies[-1].startswith("ok T:")
        host.close()
    finally:
        stop.set(); thread.join(2); bridge.close()
