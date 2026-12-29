import pathlib

import pytest

from fault_injector.runner import run_scenario_file

SCENARIOS_DIR = pathlib.Path(__file__).resolve().parents[1] / "scenarios"


@pytest.mark.parametrize(
    "scenario_name",
    [
        "normal_heatup_and_move.yaml",
        "heater_failure_hotend.yaml",
        "heater_stuck_on.yaml",
        "thermistor_open_during_heatup.yaml",
        "fan_stall_mid_print.yaml",
        "tach_lost_fan_still_spinning.yaml",
        "network_cut_mid_print.yaml",
    ],
)
def test_all_simulation_scenarios_pass(scenario_name: str):
    res = run_scenario_file(SCENARIOS_DIR / scenario_name)
    assert res.passed, f"Scenario {scenario_name} failed: {res.failures}"
    if scenario_name == "network_cut_mid_print.yaml":
        assert res.job_streamed is True
        assert res.uno_halted is None
        assert res.telemetry_before_cut > 0
        assert res.telemetry_during_cut > 0
        assert res.telemetry_after_cut > 0
