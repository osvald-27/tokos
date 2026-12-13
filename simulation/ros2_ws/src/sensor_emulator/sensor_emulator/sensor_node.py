"""ROS 2 wrapper: plant truth in, sensor readings out. Invalid readings are published as NaN."""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String

from sensor_emulator.sensing import TachChannel, ThermistorChannel, apply_sensor_fault


class SensorNode(Node):
    def __init__(self) -> None:
        super().__init__("sensor_emulator")
        self.hotend_ch = ThermistorChannel(seed=1)
        self.bed_ch = ThermistorChannel(seed=3)
        self.tach_ch = TachChannel()
        self.ambient_c = 25.0

        self.pub_hotend = self.create_publisher(Float64, "/tokos/sensor/hotend_temp_c", 10)
        self.pub_bed = self.create_publisher(Float64, "/tokos/sensor/bed_temp_c", 10)
        self.pub_rpm = self.create_publisher(Float64, "/tokos/sensor/fan_rpm", 10)
        self.pub_ambient = self.create_publisher(Float64, "/tokos/sensor/ambient_temp_c", 10)

        self.create_subscription(Float64, "/tokos/plant/hotend_temp_c", self._on_hotend, 10)
        self.create_subscription(Float64, "/tokos/plant/bed_temp_c", self._on_bed, 10)
        self.create_subscription(Float64, "/tokos/plant/fan_rpm", self._on_rpm, 10)
        self.create_subscription(String, "/tokos/fault/cmd", self._on_fault, 10)
        self.create_timer(1.0, lambda: self.pub_ambient.publish(Float64(data=self.ambient_c)))

    @staticmethod
    def _out(value):
        return float("nan") if value is None else float(value)

    def _on_hotend(self, msg: Float64) -> None:
        self.pub_hotend.publish(Float64(data=self._out(self.hotend_ch.read(msg.data))))

    def _on_bed(self, msg: Float64) -> None:
        self.pub_bed.publish(Float64(data=self._out(self.bed_ch.read(msg.data))))

    def _on_rpm(self, msg: Float64) -> None:
        self.pub_rpm.publish(Float64(data=self.tach_ch.read(msg.data)))

    def _on_fault(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
            owned = apply_sensor_fault(cmd["fault"], bool(cmd["active"]),
                                       self.hotend_ch, self.bed_ch, self.tach_ch)
        except (ValueError, KeyError) as err:
            self.get_logger().warn(f"bad fault command: {err}")
            return
        if owned:
            self.get_logger().info(f"sensor fault {cmd['fault']} active={cmd['active']}")


def main() -> None:
    rclpy.init()
    node = SensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
