"""Headless closed loop: plant, sensors and UNO emulator without ROS."""
from printer_plant.models import Fan, ThermalParams, ThermalZone, apply_plant_fault
from sensor_emulator.sensing import TachChannel, ThermistorChannel, apply_sensor_fault
from controller_emulator.uno_emulator import UnoConfig, UnoEmulator


class Rig:
    def __init__(self, dt=0.01, cfg=None):
        self.dt = dt
        self.t = 0.0
        self.hot = ThermalZone(ThermalParams.hotend())
        self.bed = ThermalZone(ThermalParams.bed())
        self.fan = Fan()
        self.s_hot = ThermistorChannel(seed=1)
        self.s_bed = ThermistorChannel(seed=3)
        self.s_tach = TachChannel()
        self.joints_mm = (0.0, 0.0, 0.0)
        self.log = []
        self.max_hot = 0.0
        self.uno = UnoEmulator(self, cfg or UnoConfig())
        self.uno.tick(0.0)

    def read_hotend_c(self): return self.s_hot.read(self.hot.temp_c)
    def read_bed_c(self): return self.s_bed.read(self.bed.temp_c)
    def set_hotend_duty(self, d): self.hot.set_duty(d)
    def set_bed_duty(self, d): self.bed.set_duty(d)
    def set_fan_pwm(self, p): self.fan.set_pwm(p)
    def set_joint_targets_mm(self, x, y, z): self.joints_mm = (x, y, z)

    def inject(self, kind, active=True):
        if not apply_plant_fault(kind, active, self.hot, self.bed, self.fan):
            assert apply_sensor_fault(kind, active, self.s_hot, self.s_bed, self.s_tach)

    def send(self, line):
        self.uno.feed(line)
        self.collect()

    def collect(self):
        self.log.extend(self.uno.drain())

    def run(self, seconds):
        steps = int(round(seconds / self.dt))
        for _ in range(steps):
            self.hot.step(self.dt)
            self.bed.step(self.dt)
            self.fan.step(self.dt)
            self.t += self.dt
            self.uno.tick(self.t)
            self.max_hot = max(self.max_hot, self.hot.temp_c)
            self.collect()

    def run_until(self, predicate, limit_s):
        steps = int(round(limit_s / self.dt))
        for _ in range(steps):
            if predicate():
                return True
            self.run(self.dt)
        return predicate()

    def oks(self):
        return sum(1 for line in self.log if line == "ok" or line.startswith("ok "))
