"""Physical models of the printer. Pure Python, no ROS imports.

All numbers are SIMULATION PLACEHOLDERS, not safety values and not measured values.
Replace them with values from a measured step response of the real printer.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class ThermalParams:
    ambient_c: float = 25.0
    heat_capacity_j_per_k: float = 12.0
    loss_w_per_k: float = 0.04
    fan_cooling_w_per_k: float = 0.0
    max_power_w: float = 40.0
    dead_time_s: float = 1.0

    @staticmethod
    def hotend() -> "ThermalParams":
        return ThermalParams(
            heat_capacity_j_per_k=12.0,
            loss_w_per_k=0.04,
            fan_cooling_w_per_k=0.025,
            max_power_w=40.0,
            dead_time_s=1.0,
        )

    @staticmethod
    def bed() -> "ThermalParams":
        return ThermalParams(
            heat_capacity_j_per_k=800.0,
            loss_w_per_k=1.2,
            fan_cooling_w_per_k=0.0,
            max_power_w=150.0,
            dead_time_s=3.0,
        )


class ThermalZone:
    """One heated body: C dT/dt = P * duty - (k + k_fan * fan_frac) * (T - ambient).

    The update uses the exact solution for one step, so it stays stable for any step size.
    """

    def __init__(self, params: ThermalParams, temp_c: float | None = None) -> None:
        self.params = params
        self.temp_c = params.ambient_c if temp_c is None else temp_c
        self.heater_fail = False
        self.heater_stuck_on = False
        self._duty = 0.0
        self._fan_frac = 0.0
        self._now = 0.0
        self._history: deque[tuple[float, float]] = deque()

    def set_duty(self, duty: float) -> None:
        self._duty = _clamp(duty, 0.0, 1.0)

    def set_airflow(self, fan_rpm: float, rpm_max: float = 5000.0) -> None:
        self._fan_frac = _clamp(fan_rpm / max(rpm_max, 1.0), 0.0, 1.0)

    def effective_duty(self) -> float:
        if self.heater_stuck_on:
            return 1.0
        if self.heater_fail:
            return 0.0
        target_t = self._now - self.params.dead_time_s
        if not self._history or self._history[0][0] > target_t:
            return 0.0
        return self._history[0][1]

    def step(self, dt: float) -> float:
        if dt <= 0.0:
            return self.temp_c
        self._history.append((self._now, self._duty))
        target_t = self._now - self.params.dead_time_s
        while len(self._history) > 1 and self._history[1][0] <= target_t:
            self._history.popleft()
        p = self.params
        power = p.max_power_w * self.effective_duty()
        effective_loss = p.loss_w_per_k + p.fan_cooling_w_per_k * self._fan_frac
        t_inf = p.ambient_c + power / effective_loss
        decay = math.exp(-effective_loss * dt / p.heat_capacity_j_per_k)
        self.temp_c = t_inf + (self.temp_c - t_inf) * decay
        self._now += dt
        return self.temp_c


@dataclass(frozen=True)
class FanParams:
    rpm_max: float = 5000.0
    min_start_pwm: float = 0.2
    tau_s: float = 0.6


class Fan:
    """First order speed response. A stalled fan decays to zero whatever the command is."""

    def __init__(self, params: FanParams | None = None) -> None:
        self.params = params or FanParams()
        self.rpm = 0.0
        self.pwm = 0.0
        self.stalled = False

    def set_pwm(self, pwm: float) -> None:
        self.pwm = _clamp(pwm, 0.0, 1.0)

    def step(self, dt: float) -> float:
        if dt <= 0.0:
            return self.rpm
        p = self.params
        if self.stalled:
            target = 0.0
        elif self.pwm >= p.min_start_pwm or (self.pwm > 0.0 and self.rpm > 1.0):
            target = self.pwm * p.rpm_max
        else:
            target = 0.0
        self.rpm += (target - self.rpm) * (1.0 - math.exp(-dt / p.tau_s))
        return self.rpm


PLANT_FAULTS = {
    "FAN_STALL", "HEATER_FAIL_HOTEND", "HEATER_FAIL_BED", "HEATER_STUCK_ON_HOTEND",
}


def apply_plant_fault(kind: str, active: bool, hotend: ThermalZone, bed: ThermalZone, fan: Fan) -> bool:
    """Apply one fault from contracts/enums/fault-kind.yaml. Returns True if this node owns it."""
    if kind == "FAN_STALL":
        fan.stalled = active
    elif kind == "HEATER_FAIL_HOTEND":
        hotend.heater_fail = active
    elif kind == "HEATER_FAIL_BED":
        bed.heater_fail = active
    elif kind == "HEATER_STUCK_ON_HOTEND":
        hotend.heater_stuck_on = active
    else:
        return False
    return True
