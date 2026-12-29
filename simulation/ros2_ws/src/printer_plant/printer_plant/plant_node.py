"""ROS 2 wrapper around the plant models. Supports sim-time and real-time HIL."""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String

from printer_plant.models import Fan, FanParams, ThermalParams, ThermalZone, apply_plant_fault


class PlantNode(Node):
    def __init__(self) -> None:
        super().__init__("printer_plant")
        self.declare_parameter("rate_hz", 50.0)
        self.hotend = ThermalZone(ThermalParams.hotend())
        self.bed = ThermalZone(ThermalParams.bed())
        self.fan = Fan(FanParams())
        self._last = None

        self.create_subscription(Float64, "/tokos/plant/hotend_duty", lambda m: self.hotend.set_duty(m.data), 10)
        self.create_subscription(Float64, "/tokos/plant/bed_duty", lambda m: self.bed.set_duty(m.data), 10)
        self.create_subscription(Float64, "/tokos/plant/fan_pwm", lambda m: self.fan.set_pwm(m.data), 10)
        self.create_subscription(String, "/tokos/fault/cmd", self._on_fault, 10)

        self.pub_hotend = self.create_publisher(Float64, "/tokos/plant/hotend_temp_c", 10)
        self.pub_bed = self.create_publisher(Float64, "/tokos/plant/bed_temp_c", 10)
        self.pub_fan = self.create_publisher(Float64, "/tokos/plant/fan_rpm", 10)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    def _on_fault(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
            owned = apply_plant_fault(cmd["fault"], bool(cmd["active"]), self.hotend, self.bed, self.fan)
        except (ValueError, KeyError) as err:
            self.get_logger().warn(f"bad fault command: {err}")
            return
        if owned:
            self.get_logger().info(f"plant fault {cmd['fault']} active={cmd['active']}")

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last is None:
            self._last = now
            return
        dt = now - self._last
        if dt <= 0.0:
            return
        self._last = now
        rpm = self.fan.step(dt)
        self.hotend.set_airflow(rpm, self.fan.params.rpm_max)
        self.pub_hotend.publish(Float64(data=self.hotend.step(dt)))
        self.pub_bed.publish(Float64(data=self.bed.step(dt)))
        self.pub_fan.publish(Float64(data=rpm))


def main() -> None:
    rclpy.init()
    node = PlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
