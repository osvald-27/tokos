import math

from printer_plant.models import Fan, FanParams, ThermalParams, ThermalZone
from sensor_emulator.sensing import SHORT_READING_C, TachChannel, ThermistorChannel
from fault_injector.scenario import FAULT_KINDS, FaultEvent, due


def test_thermal_matches_exact_solution():
    p = ThermalParams(dead_time_s=0.0)
    z = ThermalZone(p)
    z.set_duty(1.0)
    for _ in range(600):
        z.step(0.1)
    t_inf = p.ambient_c + p.max_power_w / p.loss_w_per_k
    expected = t_inf + (p.ambient_c - t_inf) * math.exp(-p.loss_w_per_k * 60.0 / p.heat_capacity_j_per_k)
    assert abs(z.temp_c - expected) < 1e-6


def test_dead_time_delays_heating():
    z = ThermalZone(ThermalParams.hotend())
    z.set_duty(1.0)
    for _ in range(5):
        z.step(0.1)
    assert z.temp_c == z.params.ambient_c
    for _ in range(15):
        z.step(0.1)
    assert z.temp_c > z.params.ambient_c


def test_heater_faults():
    a = ThermalZone(ThermalParams.hotend()); a.heater_fail = True; a.set_duty(1.0)
    b = ThermalZone(ThermalParams.hotend()); b.heater_stuck_on = True; b.set_duty(0.0)
    for _ in range(3000):
        a.step(0.1); b.step(0.1)
    assert a.temp_c == a.params.ambient_c
    assert b.temp_c > a.temp_c + 50


def test_fan_start_threshold_and_stall():
    f = Fan(FanParams())
    f.set_pwm(0.1)
    for _ in range(100):
        f.step(0.1)
    assert f.rpm == 0.0
    f.set_pwm(0.8)
    for _ in range(100):
        f.step(0.1)
    assert abs(f.rpm - 0.8 * f.params.rpm_max) < 5
    f.stalled = True
    for _ in range(100):
        f.step(0.1)
    assert f.rpm < 1.0


def test_sensor_faults():
    ch = ThermistorChannel()
    assert abs(ch.read(100.0) - 100.0) < 2.0
    ch.open_circuit = True
    assert ch.read(100.0) is None
    ch.open_circuit = False; ch.short_circuit = True
    assert ch.read(100.0) == SHORT_READING_C
    tach = TachChannel(); tach.lost = True
    assert tach.read(3000.0) == 0.0


def test_scenario_events_fire_once():
    ev = [FaultEvent(5.0, "FAN_STALL", True), FaultEvent(9.0, "FAN_STALL", False)]
    seen = []
    t_prev = -1.0
    for t in [i * 0.1 for i in range(0, 120)]:
        seen += due(ev, t_prev, t)
        t_prev = t
    assert [e.at_s for e in seen] == [5.0, 9.0]


def test_fault_kinds_match_contract():
    import pathlib, yaml
    path = pathlib.Path(__file__).resolve().parents[2] / "contracts" / "enums" / "fault-kind.yaml"
    doc = yaml.safe_load(path.read_text())
    assert {v["name"] for v in doc["values"]} == FAULT_KINDS


def test_every_scenario_file_loads_and_uses_contract_faults():
    import pathlib
    from fault_injector.scenario import load_events
    scen = pathlib.Path(__file__).resolve().parents[1] / "scenarios"
    files = sorted(scen.glob("*.yaml"))
    assert len(files) >= 6
    for f in files:
        events = load_events(str(f))
        assert all(e.fault in FAULT_KINDS for e in events)
        assert [e.at_s for e in events] == sorted(e.at_s for e in events)


def test_fan_airflow_cools_hotend():
    p = ThermalParams(heat_capacity_j_per_k=12.0, loss_w_per_k=0.04, fan_cooling_w_per_k=0.025, dead_time_s=0.0)
    still = ThermalZone(p)
    cooled = ThermalZone(p)
    still.set_duty(0.5)
    cooled.set_duty(0.5)
    cooled.set_airflow(5000.0, 5000.0)
    for _ in range(3000):
        still.step(0.1)
        cooled.step(0.1)
    assert cooled.temp_c < still.temp_c - 50.0
