"""ROS 2 wrapper subscribing to Gazebo /tokos/camera/image_raw."""
import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from vision_emulator.evaluator import ShapeEvaluator

class VisionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_emulator")
        self.evaluator = ShapeEvaluator(mask_w=32, mask_h=32, confirm_frames=3)
        self.pub_det = self.create_publisher(String, "/tokos/vision/detection", 10)
        self.create_subscription(Image, "/tokos/camera/image_raw", self._on_image, 10)

    def _on_image(self, msg: Image) -> None:
        if msg.encoding != "rgb8":
            return
        det = self.evaluator.step_rgb(bytes(msg.data), msg.width, msg.height)
        self.pub_det.publish(String(data=json.dumps({
            "shape": det.shape,
            "confidence": det.confidence,
            "layer_index": det.layer_index,
            "defect_category": det.defect_category,
        })))

def main() -> None:
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
