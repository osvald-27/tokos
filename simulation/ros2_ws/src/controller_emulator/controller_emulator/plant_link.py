"""Hardware-in-the-loop serial framing per contracts/protocols/pc-uno/plant-link.md."""
from __future__ import annotations

import math
from dataclasses import dataclass

from controller_emulator.uno_protocol import xor_checksum


def _fmt_temp(val: float | None) -> str:
    if val is None or math.isnan(val):
        return "nan"
    return f"{val:.2f}"


def format_sensor_frame(
    seq: int,
    hotend_c: float | None,
    bed_c: float | None,
    fan_rpm: float,
    ambient_c: float = 25.0,
) -> str:
    """Format `S <seq> <hotend_c> <bed_c> <fan_rpm> <ambient_c>*<checksum>`."""
    rpm_int = 0 if math.isnan(fan_rpm) else int(round(max(0.0, fan_rpm)))
    body = (
        f"S {seq} {_fmt_temp(hotend_c)} {_fmt_temp(bed_c)} "
        f"{rpm_int} {_fmt_temp(ambient_c)}"
    )
    return f"{body}*{xor_checksum(body)}"


@dataclass(frozen=True)
class OutputFrame:
    seq: int
    hotend_duty: float
    bed_duty: float
    fan_pwm: float
    state: str  # 'R' running, 'H' halted


def parse_output_frame(raw: str) -> OutputFrame | None:
    """Parse `A <seq> <hotend_duty> <bed_duty> <fan_pwm> <state>*<checksum>`."""
    text = raw.strip()
    if not text or text.startswith("#") or "*" not in text:
        return None
    body, _, tail = text.rpartition("*")
    if not tail.isdigit() or int(tail) != xor_checksum(body):
        return None
    parts = body.split()
    if len(parts) != 6 or parts[0] != "A":
        return None
    try:
        seq = int(parts[1])
        hot = float(parts[2])
        bed = float(parts[3])
        fan = float(parts[4])
    except ValueError:
        return None
    state = parts[5]
    if state not in ("R", "H"):
        return None
    if not (0.0 <= hot <= 1.0 and 0.0 <= bed <= 1.0 and 0.0 <= fan <= 1.0):
        return None
    return OutputFrame(seq=seq, hotend_duty=hot, bed_duty=bed, fan_pwm=fan, state=state)


class PlantLinkBridgeState:
    """Stateful 20 Hz HIL bridge logic with Rule 6 safety timeout (zero heaters if UNO silent > 1.0s)."""

    def __init__(self, timeout_s: float = 1.0) -> None:
        self.timeout_s = timeout_s
        self.seq = 0
        self.hotend_duty = 0.0
        self.bed_duty = 0.0
        self.fan_pwm = 0.0
        self.state = "R"
        self.last_ack_time_s: float | None = None
        self.last_rtt_ms: float | None = None
        self._sent_at: dict[int, float] = {}

    def next_sensor_line(
        self,
        now_s: float,
        hotend_c: float | None,
        bed_c: float | None,
        fan_rpm: float,
        ambient_c: float = 25.0,
    ) -> str:
        self.seq += 1
        self._sent_at[self.seq] = now_s
        if len(self._sent_at) > 64:
            oldest = min(self._sent_at)
            del self._sent_at[oldest]
        return format_sensor_frame(self.seq, hotend_c, bed_c, fan_rpm, ambient_c)

    def feed_uno_line(self, raw: str, now_s: float) -> OutputFrame | None:
        frame = parse_output_frame(raw)
        if frame is None:
            return None
        self.last_ack_time_s = now_s
        self.state = frame.state
        if frame.state == "H":
            self.hotend_duty = 0.0
            self.bed_duty = 0.0
            self.fan_pwm = 0.0
        else:
            self.hotend_duty = frame.hotend_duty
            self.bed_duty = frame.bed_duty
            self.fan_pwm = frame.fan_pwm
        if frame.seq in self._sent_at:
            self.last_rtt_ms = (now_s - self._sent_at[frame.seq]) * 1000.0
        return frame

    def enforce_timeout(self, now_s: float) -> bool:
        """Rule 6: if no valid output frame for > 1.0s, force simulated heaters to 0."""
        if self.last_ack_time_s is None or (now_s - self.last_ack_time_s) > self.timeout_s:
            self.hotend_duty = 0.0
            self.bed_duty = 0.0
            return True
        return False
