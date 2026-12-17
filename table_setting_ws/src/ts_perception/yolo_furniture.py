import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO


INPUT_TOPIC = "/camera/color/image_raw"
OUTPUT_TOPIC = "/perception/furniture/annotated"
MODEL_PATH = "yolo11n.pt"


class FurnitureDetector(Node):
    def __init__(self):
        super().__init__("furniture_detector")
        self.bridge = CvBridge()
        self.model = YOLO(MODEL_PATH)
        self.device = 0 if torch.cuda.is_available() else "cpu"

        self.publisher = self.create_publisher(Image, OUTPUT_TOPIC, 10)
        self.subscription = self.create_subscription(
            Image, INPUT_TOPIC, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(f"Listening to {INPUT_TOPIC}; device={self.device}")

    def on_image(self, message):
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        result = self.model.predict(
            image,
            classes=[56, 60],  # chair, dining table
            conf=0.35,
            imgsz=640,
            device=self.device,
            verbose=False,
        )[0]

        annotated = self.bridge.cv2_to_imgmsg(result.plot(), encoding="bgr8")
        annotated.header = message.header
        self.publisher.publish(annotated)


def main():
    rclpy.init()
    node = FurnitureDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
