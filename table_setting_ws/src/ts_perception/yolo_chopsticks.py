"""ROS 2 node that annotates wooden chopsticks in raw camera images.

The default model path points to the completed test model next to this
``codes`` directory. Override ``model_path`` when moving the node elsewhere.
"""

from pathlib import Path

import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO


DEFAULT_MODEL_PATH = (
    Path(__file__).resolve().parent
    / "models"
    / "chopsticks_detector_best.pt"
)


class ChopsticksDetector(Node):
    def __init__(self):
        super().__init__("chopsticks_detector")

        self.declare_parameter("model_path", str(DEFAULT_MODEL_PATH))
        self.declare_parameter("input_topic", "/camera/color/image_raw")
        self.declare_parameter("output_topic", "/perception/chopsticks/annotated")
        self.declare_parameter("confidence", 0.5)
        self.declare_parameter("image_size", 960)

        model_path = Path(self.get_parameter("model_path").value).expanduser()
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.confidence = float(self.get_parameter("confidence").value)
        self.image_size = int(self.get_parameter("image_size").value)

        if not model_path.is_file():
            raise FileNotFoundError(f"Model file not found: {model_path}")
        if not 0.0 < self.confidence <= 1.0:
            raise ValueError("confidence must be in (0, 1]")
        if self.image_size <= 0:
            raise ValueError("image_size must be positive")

        self.model = YOLO(str(model_path))
        if self.model.task != "detect" or self.model.names != {0: "wooden_chopsticks"}:
            raise ValueError(
                f"Expected a one-class wooden_chopsticks detector; "
                f"got task={self.model.task}, names={self.model.names}"
            )

        self.device = 0 if torch.cuda.is_available() else "cpu"
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, output_topic, 10)
        self.subscription = self.create_subscription(
            Image, input_topic, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"Listening to {input_topic}; publishing {output_topic}; "
            f"model={model_path}; device={self.device}"
        )

    def on_image(self, message: Image) -> None:
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        result = self.model.predict(
            image,
            classes=[0],
            conf=self.confidence,
            imgsz=self.image_size,
            device=self.device,
            verbose=False,
        )[0]

        annotated = self.bridge.cv2_to_imgmsg(result.plot(), encoding="bgr8")
        annotated.header = message.header
        self.publisher.publish(annotated)


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = ChopsticksDetector()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
