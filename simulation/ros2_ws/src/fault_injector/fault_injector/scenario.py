"""Scenario files. Pure Python, no ROS imports. Faults are checked against the contract."""
from __future__ import annotations

from dataclasses import dataclass

import yaml

FAULT_KINDS = {
    "THERMISTOR_OPEN_HOTEND", "THERMISTOR_OPEN_BED", "THERMISTOR_SHORT_HOTEND",
    "FAN_TACH_LOST", "FAN_STALL", "HEATER_FAIL_HOTEND", "HEATER_FAIL_BED",
    "HEATER_STUCK_ON_HOTEND",
}


@dataclass(frozen=True)
class FaultEvent:
    at_s: float
    fault: str
    active: bool


def load_events(path: str) -> list[FaultEvent]:
    with open(path, "r", encoding="utf-8") as handle:
        doc = yaml.safe_load(handle) or {}
    events = []
    for item in doc.get("faults", []):
        fault = str(item["fault"])
        if fault not in FAULT_KINDS:
            raise ValueError(f"unknown fault kind {fault}")
        events.append(FaultEvent(float(item["at_s"]), fault, bool(item.get("active", True))))
    return sorted(events, key=lambda e: e.at_s)


def due(events: list[FaultEvent], t_prev: float, t_now: float) -> list[FaultEvent]:
    """Events with t_prev < at_s <= t_now. Each event is returned exactly once."""
    return [e for e in events if t_prev < e.at_s <= t_now]
