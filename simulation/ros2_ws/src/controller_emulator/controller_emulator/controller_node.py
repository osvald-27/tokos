"""ROS 2 wrapper: the emulator reads sensor topics, drives the plant and the Gazebo joints."""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

from controller_emulator.kinematics import mm_to_joint_m
from controller_emulator.pty_bridge import PtyBridge
from controller_emulator.uno_emulator import UnoConfig, UnoEmulator


class RosHardware:
    """Implements the Hardware port of the emulator with ROS topics."""

    def __init__(self, node: Node, bed_x_mm: float, bed_y_mm: float) -> None:
        self.hotend_c: float | None = 25.0
        self.bed_c: float | None = 25.0
        self.bed_x_mm, self.bed_y_mm = bed_x_mm, bed_y_mm
        node.create_subscription(Float64, "/tokos/sensor/hotend_temp_c", self._on_hotend, 10)
        node.create_subscription(Float64, "/tokos/sensor/bed_temp_c", self._on_bed, 10)
        self._hot = node.create_publisher(Float64, "/tokos/plant/hotend_duty", 10)
        self._bed = node.create_publisher(Float64, "/tokos/plant/bed_duty", 10)
        self._fan = node.create_publisher(Float64, "/tokos/plant/fan_pwm", 10)
        self._jx = node.create_publisher(Float64, "/tokos/x/cmd_pos", 10)
        self._jy = node.create_publisher(Float64, "/tokos/y/cmd_pos", 10)
        self._jz = node.create_publisher(Float64, "/tokos/z/cmd_pos", 10)

    def _on_hotend(self, msg: Float64) -> None:
        self.hotend_c = None if math.isnan(msg.data) else msg.data

    def _on_bed(self, msg: Float64) -> None:
        self.bed_c = None if math.isnan(msg.data) else msg.data

    def read_hotend_c(self):
        return self.hotend_c

    def read_bed_c(self):
        return self.bed_c

    def set_hotend_duty(self, duty: float) -> None:
        self._hot.publish(Float64(data=float(duty)))

    def set_bed_duty(self, duty: float) -> None:
        self._bed.publish(Float64(data=float(duty)))

    def set_fan_pwm(self, pwm: float) -> None:
        self._fan.publish(Float64(data=float(pwm)))

    def set_joint_targets_mm(self, x: float, y: float, z: float) -> None:
        jx, jy, jz = mm_to_joint_m(x, y, z, self.bed_x_mm, self.bed_y_mm)
        self._jx.publish(Float64(data=jx))
        self._jy.publish(Float64(data=jy))
        self._jz.publish(Float64(data=jz))


class ControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("controller_emulator")
        self.declare_parameter("tty_link", "/tmp/tokos/uno_tty")
        self.declare_parameter("bed_x_mm", 220.0)
        self.declare_parameter("bed_y_mm", 220.0)
        hw = RosHardware(self, float(self.get_parameter("bed_x_mm").value),
                         float(self.get_parameter("bed_y_mm").value))
        self.emulator = UnoEmulator(hw, UnoConfig())
        self.bridge = PtyBridge(self.emulator, str(self.get_parameter("tty_link").value))
        self.get_logger().info(f"UNO emulator serial device: {self.bridge.link_path}")
        self.create_timer(0.01, self._tick)

    def _tick(self) -> None:
        self.bridge.poll(self.get_clock().now().nanoseconds * 1e-9)

    def destroy_node(self) -> bool:
        self.bridge.close()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
