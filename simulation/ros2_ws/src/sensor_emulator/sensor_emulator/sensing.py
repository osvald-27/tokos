"""Sensing path between the true plant and the controllers. Pure Python, no ROS imports."""
from __future__ import annotations

import random

SHORT_READING_C = 1000.0


class ThermistorChannel:
    """Turns a true temperature into what the ADC path reports.

    open_circuit  -> None (the controller must treat it as an invalid reading)
    short_circuit -> a huge value (the controller sees MAXTEMP)
    """

    def __init__(self, noise_c: float = 0.15, quantum_c: float = 0.25, seed: int = 1) -> None:
        self.noise_c = noise_c
        self.quantum_c = quantum_c
        self.open_circuit = False
        self.short_circuit = False
        self._rng = random.Random(seed)

    def read(self, true_c: float) -> float | None:
        if self.open_circuit:
            return None
        if self.short_circuit:
            return SHORT_READING_C
        value = true_c + self._rng.gauss(0.0, self.noise_c)
        if self.quantum_c > 0.0:
            value = round(value / self.quantum_c) * self.quantum_c
        return value


class TachChannel:
    """Fan tachometer. When the signal is lost it reads zero while the fan may still spin."""

    def __init__(self, noise_rpm: float = 15.0, seed: int = 2) -> None:
        self.noise_rpm = noise_rpm
        self.lost = False
        self._rng = random.Random(seed)

    def read(self, true_rpm: float) -> float:
        if self.lost:
            return 0.0
        return max(0.0, true_rpm + self._rng.gauss(0.0, self.noise_rpm))


SENSOR_FAULTS = {
    "THERMISTOR_OPEN_HOTEND", "THERMISTOR_OPEN_BED", "THERMISTOR_SHORT_HOTEND", "FAN_TACH_LOST",
}


def apply_sensor_fault(kind: str, active: bool, hotend: ThermistorChannel,
                       bed: ThermistorChannel, tach: TachChannel) -> bool:
    if kind == "THERMISTOR_OPEN_HOTEND":
        hotend.open_circuit = active
    elif kind == "THERMISTOR_OPEN_BED":
        bed.open_circuit = active
    elif kind == "THERMISTOR_SHORT_HOTEND":
        hotend.short_circuit = active
    elif kind == "FAN_TACH_LOST":
        tach.lost = active
    else:
        return False
    return True
