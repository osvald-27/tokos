"""ROS 2 wrapper: publishes scenario faults on /tokos/fault/cmd using simulation time."""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from fault_injector.scenario import due, load_events


class FaultNode(Node):
    def __init__(self) -> None:
        super().__init__("fault_injector")
        self.declare_parameter("scenario_file", "")
        path = str(self.get_parameter("scenario_file").value)
        self.events = load_events(path) if path else []
        self.pub = self.create_publisher(String, "/tokos/fault/cmd", 10)
        self._t0 = None
        self._t_prev = -1.0
        self.get_logger().info(f"loaded {len(self.events)} fault events from '{path}'")
        self.create_timer(0.1, self._tick)

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t0 is None:
            self._t0 = now
        t = now - self._t0
        for event in due(self.events, self._t_prev, t):
            self.pub.publish(String(data=json.dumps({"fault": event.fault, "active": event.active})))
            self.get_logger().info(f"t={t:.1f}s inject {event.fault} active={event.active}")
        self._t_prev = t


def main() -> None:
    rclpy.init()
    node = FaultNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
