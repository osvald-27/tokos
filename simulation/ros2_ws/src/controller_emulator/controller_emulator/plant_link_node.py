"""ROS 2 Hardware-in-the-Loop serial bridge (contracts/protocols/pc-uno/plant-link.md)."""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String

from controller_emulator.plant_link import PlantLinkBridgeState


class PlantLinkNode(Node):
    def __init__(self) -> None:
        super().__init__("plant_link_bridge")
        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 9600)
        self.declare_parameter("rate_hz", 20.0)

        port = str(self.get_parameter("serial_port").value)
        baud = int(self.get_parameter("baud_rate").value)

        import serial  # pyserial, required only on physical HIL host

        self._ser = serial.Serial(port, baudrate=baud, timeout=0.0)
        self._rx_buf = b""
        self.bridge = PlantLinkBridgeState(timeout_s=1.0)

        self.hotend_c: float | None = 25.0
        self.bed_c: float | None = 25.0
        self.fan_rpm = 0.0
        self.ambient_c = 25.0

        self.create_subscription(Float64, "/tokos/sensor/hotend_temp_c", self._on_hotend, 10)
        self.create_subscription(Float64, "/tokos/sensor/bed_temp_c", self._on_bed, 10)
        self.create_subscription(Float64, "/tokos/sensor/fan_rpm", lambda m: setattr(self, "fan_rpm", m.data), 10)
        self.create_subscription(Float64, "/tokos/sensor/ambient_temp_c", lambda m: setattr(self, "ambient_c", m.data), 10)

        self.pub_hot = self.create_publisher(Float64, "/tokos/plant/hotend_duty", 10)
        self.pub_bed = self.create_publisher(Float64, "/tokos/plant/bed_duty", 10)
        self.pub_fan = self.create_publisher(Float64, "/tokos/plant/fan_pwm", 10)
        self.pub_state = self.create_publisher(String, "/tokos/hil/uno_state", 10)

        self.get_logger().info(f"HIL plant-link bridge open on {port} @ {baud} baud")
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    def _on_hotend(self, msg: Float64) -> None:
        self.hotend_c = None if math.isnan(msg.data) else msg.data

    def _on_bed(self, msg: Float64) -> None:
        self.bed_c = None if math.isnan(msg.data) else msg.data

    def _tick(self) -> None:
        now = time.monotonic()
        try:
            chunk = self._ser.read(512)
        except OSError:
            chunk = b""
        if chunk:
            self._rx_buf += chunk
            while b"\n" in self._rx_buf:
                raw_line, self._rx_buf = self._rx_buf.split(b"\n", 1)
                self.bridge.feed_uno_line(raw_line.decode("ascii", errors="replace"), now)

        self.bridge.enforce_timeout(now)
        self.pub_hot.publish(Float64(data=self.bridge.hotend_duty))
        self.pub_bed.publish(Float64(data=self.bridge.bed_duty))
        self.pub_fan.publish(Float64(data=self.bridge.fan_pwm))
        self.pub_state.publish(String(data=self.bridge.state))

        frame = self.bridge.next_sensor_line(now, self.hotend_c, self.bed_c, self.fan_rpm, self.ambient_c)
        try:
            self._ser.write((frame + "\n").encode("ascii"))
        except OSError:
            pass

    def destroy_node(self) -> bool:
        try:
            self._ser.close()
        except OSError:
            pass
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = PlantLinkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
