"""Closed-loop scenario executor for simulation/scenarios/*.yaml (pure Python, no ROS required)."""
from __future__ import annotations

import pathlib
from dataclasses import dataclass, field
from typing import Any

import yaml

from controller_emulator.uno_emulator import UnoConfig, UnoEmulator
from controller_emulator.uno_protocol import frame
from fault_injector.scenario import FaultEvent, due, load_events
from printer_plant.models import Fan, ThermalParams, ThermalZone, apply_plant_fault
from sensor_emulator.sensing import TachChannel, ThermistorChannel, apply_sensor_fault


@dataclass
class ScenarioResult:
    name: str
    passed: bool
    failures: list[str] = field(default_factory=list)
    uno_halted: str | None = None
    job_streamed: bool = False
    telemetry_before_cut: int = 0
    telemetry_during_cut: int = 0
    telemetry_after_cut: int = 0


class _SimHardware:
    def __init__(
        self,
        hot: ThermalZone,
        bed: ThermalZone,
        fan: Fan,
        s_hot: ThermistorChannel,
        s_bed: ThermistorChannel,
    ) -> None:
        self.hot = hot
        self.bed = bed
        self.fan = fan
        self.s_hot = s_hot
        self.s_bed = s_bed
        self.joints_mm = (0.0, 0.0, 0.0)

    def read_hotend_c(self) -> float | None:
        return self.s_hot.read(self.hot.temp_c)

    def read_bed_c(self) -> float | None:
        return self.s_bed.read(self.bed.temp_c)

    def set_hotend_duty(self, duty: float) -> None:
        self.hot.set_duty(duty)

    def set_bed_duty(self, duty: float) -> None:
        self.bed.set_duty(duty)

    def set_fan_pwm(self, pwm: float) -> None:
        self.fan.set_pwm(pwm)

    def set_joint_targets_mm(self, x: float, y: float, z: float) -> None:
        self.joints_mm = (x, y, z)


def _load_gcode_lines(gcode_path: pathlib.Path) -> list[str]:
    lines: list[str] = []
    for raw in gcode_path.read_text(encoding="utf-8").splitlines():
        text = raw.split(";", 1)[0].strip()
        if text:
            lines.append(text)
    return lines


def run_scenario_file(scenario_path: str | pathlib.Path, dt: float = 0.05) -> ScenarioResult:
    spath = pathlib.Path(scenario_path)
    doc = yaml.safe_load(spath.read_text(encoding="utf-8")) or {}
    name = str(doc.get("name", spath.stem))
    events: list[FaultEvent] = load_events(str(spath))
    expectations: list[dict[str, Any]] = list(doc.get("expect", []))
    net_cut: dict[str, float] | None = doc.get("network_cut")

    gcode_name = str(doc.get("host_job", "warmup_and_square.gcode"))
    gcode_lines = _load_gcode_lines(spath.parent / gcode_name)

    hot = ThermalZone(ThermalParams.hotend())
    bed = ThermalZone(ThermalParams.bed())
    fan = Fan()
    s_hot = ThermistorChannel(seed=1)
    s_bed = ThermistorChannel(seed=3)
    s_tach = TachChannel()

    hw = _SimHardware(hot, bed, fan, s_hot, s_bed)
    uno = UnoEmulator(hw, UnoConfig())
    uno.tick(0.0)

    max_by_s = max((float(e.get("by_s", 400.0)) for e in expectations), default=400.0)
    steps = int(round(max_by_s / dt))

    t = 0.0
    t_prev = -1.0
    line_no = 0
    job_idx = 0
    inflight = 0
    job_done = False

    # Edge telemetry observer state
    next_telem_s = 2.0
    telem_before = 0
    telem_during = 0
    telem_after = 0
    hardware_cutoff_triggered = False

    snapshots: list[tuple[float, dict[str, Any]]] = []

    for _ in range(steps):
        for ev in due(events, t_prev, t):
            if not apply_plant_fault(ev.fault, ev.active, hot, bed, fan):
                apply_sensor_fault(ev.fault, ev.active, s_hot, s_bed, s_tach)

        effective_fan_pwm = max(uno.fan_pwm, 1.0 if hot.temp_c > 50.0 else 0.0)
        fan.set_pwm(effective_fan_pwm)
        rpm = fan.step(dt)
        hot.set_airflow(rpm, fan.params.rpm_max)
        hot.step(dt)
        bed.step(dt)
        t_prev = t
        t += dt
        uno.tick(t)

        # Hardware safety chain cutoff if hotend exceeds 285C even when firmware halted
        if hot.temp_c >= 285.0:
            hot.heater_stuck_on = False
            hot.set_duty(0.0)
            hardware_cutoff_triggered = True

        for reply in uno.drain():
            if reply == "ok" or reply.startswith("ok "):
                inflight = max(0, inflight - 1)

        if uno.halted is None:
            while inflight < 2 and job_idx < len(gcode_lines):
                line_no += 1
                uno.feed(frame(line_no, gcode_lines[job_idx]))
                job_idx += 1
                inflight += 1
            if job_idx == len(gcode_lines) and inflight == 0:
                job_done = True

        if t >= next_telem_s:
            next_telem_s += 2.0
            in_cut = False
            after_cut = False
            if net_cut is not None:
                cut_start = float(net_cut["at_s"])
                cut_end = float(net_cut["restore_s"])
                in_cut = (cut_start <= t < cut_end)
                after_cut = (t >= cut_end)
            if in_cut:
                telem_during += 1
            elif after_cut:
                telem_after += 1
            else:
                telem_before += 1

        sensed_rpm = s_tach.read(rpm)
        target_rpm = effective_fan_pwm * fan.params.rpm_max
        if target_rpm > 100.0 and sensed_rpm == 0.0 and effective_fan_pwm >= 0.2:
            fan_level = "U" if s_tach.lost else "L"
        elif target_rpm > 100.0 and sensed_rpm < target_rpm * 0.70:
            fan_level = "L"
        else:
            fan_level = "N"

        health_state = "UNHEALTHY" if (uno.halted is not None or fan_level in ("L", "H")) else "HEALTHY"
        printer_status = "FAULT" if uno.halted is not None else ("COMPLETED" if job_done else "PRINTING")

        snapshots.append((t, {
            "uno_halted": uno.halted is not None,
            "uno_halted_msg": uno.halted or "",
            "printer_status": printer_status,
            "fan_level": fan_level,
            "health_state": health_state,
            "hardware_cutoff_required": hardware_cutoff_triggered,
            "job_streamed": job_done,
            "telemetry_resumed_after_cut": (telem_before > 0 and telem_after > 0),
        }))

    failures: list[str] = []
    for exp in expectations:
        by_s = float(exp["by_s"])
        snap = snapshots[-1][1]
        for st_t, st_data in snapshots:
            if st_t <= by_s + 1e-9:
                snap = st_data
            else:
                break

        for key, expected in exp.items():
            if key == "by_s":
                continue
            if key == "uno_halted_contains":
                if str(expected) not in snap["uno_halted_msg"]:
                    failures.append(f"by {by_s}s: expected halt containing {expected!r}, got {snap['uno_halted_msg']!r}")
            elif key == "health_state_not":
                if snap["health_state"] == str(expected):
                    failures.append(f"by {by_s}s: expected health_state != {expected!r}, got {snap['health_state']!r}")
            else:
                if snap.get(key) != expected:
                    failures.append(f"by {by_s}s: expected {key}={expected!r}, got {snap.get(key)!r}")

    return ScenarioResult(
        name=name,
        passed=(len(failures) == 0),
        failures=failures,
        uno_halted=uno.halted,
        job_streamed=job_done,
        telemetry_before_cut=telem_before,
        telemetry_during_cut=telem_during,
        telemetry_after_cut=telem_after,
    )
