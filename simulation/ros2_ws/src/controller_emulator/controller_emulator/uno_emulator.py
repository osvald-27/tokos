"""Software model of the UNO controller. Pure Python, no ROS imports, driven by explicit time.

It models what the host (ESP32) can observe: line framing and numbering, ok and flow control,
a limited planner, heater PID loops, and safety halts. It does not model step pulses.
Heater safety numbers are SIMULATION DEFAULTS, not values for the real printer.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Deque, Optional, Protocol

from controller_emulator.uno_protocol import parse_line


class Hardware(Protocol):
    def read_hotend_c(self) -> Optional[float]: ...
    def read_bed_c(self) -> Optional[float]: ...
    def set_hotend_duty(self, duty: float) -> None: ...
    def set_bed_duty(self, duty: float) -> None: ...
    def set_fan_pwm(self, pwm: float) -> None: ...
    def set_joint_targets_mm(self, x: float, y: float, z: float) -> None: ...


@dataclass
class UnoConfig:
    planner_depth: int = 8
    rx_capacity: int = 4
    default_feed_mm_s: float = 50.0
    max_feed_mm_s: float = 150.0
    homing_feed_mm_s: float = 30.0
    hotend_max_c: float = 275.0
    bed_max_c: float = 120.0
    window_c: float = 2.0
    control_period_s: float = 0.1
    hotend_pid: tuple = (0.05, 0.004, 0.6)
    bed_pid: tuple = (0.10, 0.0005, 2.0)
    hotend_filter_s: float = 1.0
    bed_filter_s: float = 3.0
    watch_period_s: float = 40.0
    watch_increase_c: float = 4.0
    busy_interval_s: float = 1.0


class Pid:
    """PID on a low pass filtered measurement. Differentiating the raw reading would amplify
    quantisation noise (one ADC step per sample looks like a large slope)."""

    def __init__(self, kp: float, ki: float, kd: float, i_zone_c: float = 15.0, tau_s: float = 1.0) -> None:
        self.kp, self.ki, self.kd, self.i_zone, self.tau = kp, ki, kd, i_zone_c, tau_s
        self.integral = 0.0
        self._meas_f: float | None = None

    def reset(self) -> None:
        self.integral = 0.0
        self._meas_f = None

    def update(self, target: float, meas: float, dt: float) -> float:
        if self._meas_f is None:
            self._meas_f = meas
        prev = self._meas_f
        self._meas_f += (dt / (self.tau + dt)) * (meas - self._meas_f)
        slope = (self._meas_f - prev) / dt if dt > 0.0 else 0.0
        err = target - self._meas_f
        if abs(err) < self.i_zone:
            self.integral = max(0.0, min(1.0, self.integral + self.ki * err * dt))
        else:
            self.integral = 0.0
        out = self.kp * err + self.integral - self.kd * slope
        return max(0.0, min(1.0, out))


@dataclass
class Move:
    target: tuple  # x, y, z, e in mm
    feed_mm_s: float


@dataclass
class Deferred:
    kind: str
    cond: Callable[[], bool]
    on_done: Callable[[], None]


@dataclass
class _Watch:
    deadline: float = 0.0
    start_temp: float = 0.0
    active: bool = False


class UnoEmulator:
    def __init__(self, hw: Hardware, cfg: UnoConfig | None = None) -> None:
        self.hw = hw
        self.cfg = cfg or UnoConfig()
        self.out: Deque[str] = deque()
        self.halted: str | None = None
        self.last_line_no = 0
        self.hotend_target = 0.0
        self.bed_target = 0.0
        self.fan_pwm = 0.0
        self.hotend_duty = 0.0
        self.bed_duty = 0.0
        self.relative = False
        self.pos = [0.0, 0.0, 0.0, 0.0]
        self.plan_pos = [0.0, 0.0, 0.0, 0.0]
        self.planner: Deque[Move] = deque()
        self.current: Move | None = None
        self._rx: Deque[str] = deque()
        self._deferred: Deferred | None = None
        self._t: float | None = None
        self._ctl_acc = 0.0
        self._last_busy = 0.0
        self._hotend_t = 25.0
        self._bed_t = 25.0
        self._pid_hot = Pid(*self.cfg.hotend_pid, tau_s=self.cfg.hotend_filter_s)
        self._pid_bed = Pid(*self.cfg.bed_pid, tau_s=self.cfg.bed_filter_s)
        self._watch_hot = _Watch()
        self._watch_bed = _Watch()

    # Host side: what the ESP32 sees
    def feed(self, raw: str) -> None:
        text = raw.strip()
        if not text:
            return
        if parse_line(text).command.upper().startswith("M112"):
            self._halt("Emergency stop (M112)")
            return
        if len(self._rx) >= self.cfg.rx_capacity:
            self.out.append("Error:RX overflow, line dropped")
            return
        self._rx.append(text)
        if self._t is not None:
            self._service()

    def drain(self) -> list[str]:
        lines = list(self.out)
        self.out.clear()
        return lines

    # Time: called by the simulator clock
    def tick(self, now: float) -> None:
        if self._t is None:
            self._t = now
            self._last_busy = now
            self._service()
            return
        dt = now - self._t
        if dt <= 0.0:
            return
        self._t = now
        self._read_sensors()
        if self.halted is None:
            self._ctl_acc += dt
            if self._ctl_acc >= self.cfg.control_period_s:
                self._control(self._ctl_acc, now)
                self._ctl_acc = 0.0
            self._advance_motion(dt)
            self.hw.set_joint_targets_mm(self.pos[0], self.pos[1], self.pos[2])
            self._check_deferred(now)
        self._service()

    # Internals
    def _read_sensors(self) -> None:
        hot, bed = self.hw.read_hotend_c(), self.hw.read_bed_c()
        if self.halted is not None:
            return
        if hot is None or bed is None or math.isnan(hot) or math.isnan(bed):
            self._halt("Thermistor invalid (open circuit)")
            return
        if hot >= self.cfg.hotend_max_c:
            self._halt("MAXTEMP triggered (hotend)")
            return
        if bed >= self.cfg.bed_max_c:
            self._halt("MAXTEMP triggered (bed)")
            return
        self._hotend_t, self._bed_t = hot, bed

    def _control(self, dt: float, now: float) -> None:
        for name in ("hot", "bed"):
            target = self.hotend_target if name == "hot" else self.bed_target
            temp = self._hotend_t if name == "hot" else self._bed_t
            pid = self._pid_hot if name == "hot" else self._pid_bed
            watch = self._watch_hot if name == "hot" else self._watch_bed
            if target <= 0.0:
                pid.reset()
                duty = 0.0
                watch.active = False
            else:
                duty = pid.update(target, temp, dt)
                self._watch_heating(watch, temp, target, now, "hotend" if name == "hot" else "bed")
                if self.halted is not None:
                    return
            if name == "hot":
                self.hotend_duty = duty
                self.hw.set_hotend_duty(duty)
            else:
                self.bed_duty = duty
                self.hw.set_bed_duty(duty)
        self.hw.set_fan_pwm(self.fan_pwm)

    def _watch_heating(self, watch: _Watch, temp: float, target: float, now: float, name: str) -> None:
        if temp >= target - self.cfg.watch_increase_c:
            watch.active = False
            return
        if not watch.active:
            watch.active = True
            watch.deadline = now + self.cfg.watch_period_s
            watch.start_temp = temp
        elif now >= watch.deadline:
            if temp < watch.start_temp + self.cfg.watch_increase_c:
                self._halt(f"Heating failed ({name})")
            else:
                watch.deadline = now + self.cfg.watch_period_s
                watch.start_temp = temp

    def _halt(self, reason: str) -> None:
        if self.halted is not None:
            return
        self.halted = reason
        self.hotend_duty = self.bed_duty = 0.0
        self.hw.set_hotend_duty(0.0)
        self.hw.set_bed_duty(0.0)
        self.hotend_target = self.bed_target = 0.0
        self.planner.clear()
        self.current = None
        self._deferred = None
        self._rx.clear()
        self.out.append(f"Error:{reason}")
        self.out.append("Error:Printer halted. kill() called!")

    def _planner_idle(self) -> bool:
        return self.current is None and not self.planner

    def _enqueue(self, move: Move) -> None:
        self.planner.append(move)
        self.plan_pos = list(move.target)

    def _advance_motion(self, dt: float) -> None:
        while dt > 1e-12:
            if self.current is None:
                if not self.planner:
                    return
                self.current = self.planner.popleft()
            target, feed = self.current.target, max(self.current.feed_mm_s, 1e-6)
            dxyz = math.dist(self.pos[:3], target[:3])
            de = abs(target[3] - self.pos[3])
            length = dxyz if dxyz > 1e-9 else de
            if length <= 1e-9:
                self.pos = list(target)
                self.current = None
                continue
            need = length / feed
            if need <= dt:
                self.pos = list(target)
                self.current = None
                dt -= need
            else:
                frac = (feed * dt) / length
                self.pos = [p + (t - p) * frac for p, t in zip(self.pos, target)]
                dt = 0.0

    def _check_deferred(self, now: float) -> None:
        if self._deferred is None:
            return
        if self._deferred.cond():
            done = self._deferred
            self._deferred = None
            done.on_done()
        elif now - self._last_busy >= self.cfg.busy_interval_s:
            self._last_busy = now
            if self._deferred.kind in ("heat_hotend", "heat_bed"):
                self.out.append(self._temp_line())
            else:
                self.out.append("echo:busy: processing")

    def _temp_line(self) -> str:
        return (f"T:{self._hotend_t:.1f} /{self.hotend_target:.1f} B:{self._bed_t:.1f} "
                f"/{self.bed_target:.1f} @:{int(self.hotend_duty * 127)} B@:{int(self.bed_duty * 127)}")

    def _service(self) -> None:
        while self._deferred is None and self._rx:
            self._execute(self._rx.popleft())

    def _resend(self, why: str) -> None:
        self.out.append(f"Error:{why}, Last Line: {self.last_line_no}")
        self.out.append(f"Resend: {self.last_line_no + 1}")
        self.out.append("ok")

    def _execute(self, raw: str) -> None:
        p = parse_line(raw)
        if not p.command and p.line_no is None:
            return
        if self.halted is not None and not p.command.upper().startswith("M999"):
            self.out.append("Error:Printer halted. kill() called!")
            return
        words = p.command.split()
        code = words[0].upper() if words else ""
        if p.line_no is not None and p.checksum_ok is None:
            self._resend("No Checksum with line number")
            return
        if p.checksum_ok is False:
            self._resend("checksum mismatch")
            return
        if p.line_no is not None:
            if code == "M110":
                pass
            elif p.line_no != self.last_line_no + 1:
                self._resend("Line Number is not Last Line Number+1")
                return
            else:
                self.last_line_no = p.line_no
        params: dict[str, float] = {}
        for w in words[1:]:
            try:
                params[w[0].upper()] = float(w[1:])
            except (ValueError, IndexError):
                pass
        self._dispatch(code, params, p.command)

    def _target_from(self, params: dict[str, float]) -> list[float]:
        base = list(self.plan_pos)
        target = list(base)
        for i, axis in enumerate("XYZE"):
            if axis in params:
                target[i] = base[i] + params[axis] if self.relative else params[axis]
        return target

    def _dispatch(self, code: str, params: dict[str, float], text: str) -> None:
        ok = lambda: self.out.append("ok")
        if code in ("G0", "G1"):
            feed = self.cfg.default_feed_mm_s
            if "F" in params:
                feed = min(max(params["F"] / 60.0, 0.1), self.cfg.max_feed_mm_s)
            move = Move(tuple(self._target_from(params)), feed)
            if len(self.planner) >= self.cfg.planner_depth:
                self._deferred = Deferred(
                    "planner_slot",
                    lambda: len(self.planner) < self.cfg.planner_depth,
                    lambda: (self._enqueue(move), ok()))
            else:
                self._enqueue(move)
                ok()
        elif code == "G28":
            self._enqueue(Move((0.0, 0.0, 0.0, self.plan_pos[3]), self.cfg.homing_feed_mm_s))
            self._deferred = Deferred("planner_idle", self._planner_idle, ok)
        elif code == "G90":
            self.relative = False; ok()
        elif code == "G91":
            self.relative = True; ok()
        elif code == "G92":
            for i, axis in enumerate("XYZE"):
                if axis in params:
                    self.pos[i] = self.plan_pos[i] = params[axis]
            ok()
        elif code == "M104":
            self.hotend_target = params.get("S", 0.0); ok()
        elif code == "M140":
            self.bed_target = params.get("S", 0.0); ok()
        elif code == "M109":
            self.hotend_target = params.get("S", 0.0)
            self._deferred = Deferred("heat_hotend", lambda: self.hotend_target <= 0.0 or
                                      self._hotend_t >= self.hotend_target - self.cfg.window_c, ok)
        elif code == "M190":
            self.bed_target = params.get("S", 0.0)
            self._deferred = Deferred("heat_bed", lambda: self.bed_target <= 0.0 or
                                      self._bed_t >= self.bed_target - self.cfg.window_c, ok)
        elif code == "M105":
            self.out.append("ok " + self._temp_line())
        elif code == "M106":
            self.fan_pwm = max(0.0, min(1.0, params.get("S", 255.0) / 255.0)); self.hw.set_fan_pwm(self.fan_pwm); ok()
        elif code == "M107":
            self.fan_pwm = 0.0; self.hw.set_fan_pwm(0.0); ok()
        elif code == "M114":
            self.out.append(f"X:{self.pos[0]:.2f} Y:{self.pos[1]:.2f} Z:{self.pos[2]:.2f} E:{self.pos[3]:.2f}")
            ok()
        elif code == "M115":
            self.out.append("FIRMWARE_NAME:TokosUnoEmu 0.1 PROTOCOL_VERSION:1.0 EXTRUDER_COUNT:1")
            for cap in ("LINE_NUMBERS:1", "CHECKSUM:1", "TEMP_REPORT:1", "POS_REPORT:1", "CANCEL:1",
                        f"PLANNER_DEPTH:{self.cfg.planner_depth}"):
                self.out.append(f"Cap:{cap}")
            ok()
        elif code == "M110":
            self.last_line_no = int(params.get("N", self.last_line_no)); ok()
        elif code == "M400":
            self._deferred = Deferred("planner_idle", self._planner_idle, ok)
        elif code == "M410":
            self.planner.clear(); self.current = None; self.plan_pos = list(self.pos); ok()
        elif code == "M84":
            ok()
        elif code == "M999":
            self.halted = None; self.out.append("ok")
        else:
            self.out.append(f'echo:Unknown command: "{text}"')
            ok()
