#!/usr/bin/env python3
"""ROS 2 detector for the team's one-class disposable-plate model.

Publishes an annotated sensor_msgs/Image and pixel detections as JSON in
std_msgs/String. Coordinates are image pixels, not robot grasp coordinates.
"""
from __future__ import annotations

import json
from pathlib import Path

import rclpy
import torch
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

CLASS_NAME = 'white_disposable_plate'
DEFAULT_MODEL_PATH = Path(__file__).resolve().parent / 'models' / 'white_disposable_plate_best.pt'


def detection_payload(result, header):
    """Return JSON-safe detection data, including an empty list when absent."""
    detections = []
    if result.boxes is not None:
        for xyxy, confidence, class_id in zip(
            result.boxes.xyxy.cpu().tolist(),
            result.boxes.conf.cpu().tolist(),
            result.boxes.cls.cpu().tolist(),
        ):
            x1, y1, x2, y2 = map(float, xyxy)
            detections.append({
                'class_id': int(class_id), 'class_name': result.names[int(class_id)],
                'confidence': float(confidence), 'bbox_xyxy': [x1, y1, x2, y2],
                'center_xy': [(x1 + x2) / 2, (y1 + y2) / 2],
            })
    height, width = result.orig_shape
    return {
        'header': {'frame_id': header.frame_id,
                   'stamp': {'sec': int(header.stamp.sec), 'nanosec': int(header.stamp.nanosec)}},
        'coordinate_units': 'pixels', 'image_width': int(width), 'image_height': int(height),
        'detections': detections,
    }


class PlateDetector(Node):
    def __init__(self):
        super().__init__('plate_detector')
        self.declare_parameter('model_path', str(DEFAULT_MODEL_PATH))
        self.declare_parameter('input_topic', '/camera/color/image_raw')
        self.declare_parameter('output_topic', '/perception/plate/annotated')
        self.declare_parameter('detections_topic', '/perception/plate/detections')
        self.declare_parameter('confidence', 0.5)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('device', 'auto')

        model_path = Path(self.get_parameter('model_path').value).expanduser()
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        detections_topic = self.get_parameter('detections_topic').value
        self.confidence = float(self.get_parameter('confidence').value)
        self.image_size = int(self.get_parameter('image_size').value)
        requested_device = str(self.get_parameter('device').value)
        self.device = (0 if torch.cuda.is_available() else 'cpu') if requested_device == 'auto' else requested_device
        if not model_path.is_file():
            raise FileNotFoundError(f'Model file not found: {model_path}')
        if not 0 < self.confidence <= 1:
            raise ValueError('confidence must be in (0, 1]')
        if self.image_size <= 0:
            raise ValueError('image_size must be positive')

        self.model = YOLO(str(model_path))
        if self.model.task != 'detect' or self.model.names != {0: CLASS_NAME}:
            raise ValueError(f'Expected one-class {CLASS_NAME} detector; got {self.model.task}, {self.model.names}')
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, output_topic, 10)
        self.detections_publisher = self.create_publisher(String, detections_topic, 10)
        self.subscription = self.create_subscription(Image, input_topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(
            f'input={input_topic}; annotated={output_topic}; detections={detections_topic}; '
            f'model={model_path}; device={self.device}'
        )

    def on_image(self, message: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            result = self.model.predict(frame, classes=[0], conf=self.confidence,
                                        imgsz=self.image_size, device=self.device, verbose=False)[0]
            annotated = self.bridge.cv2_to_imgmsg(result.plot(), encoding='bgr8')
            annotated.header = message.header
            detections = String()
            detections.data = json.dumps(detection_payload(result, message.header), ensure_ascii=False)
            self.publisher.publish(annotated)
            self.detections_publisher.publish(detections)
        except (CvBridgeError, ValueError, RuntimeError) as exc:
            self.get_logger().error(f'Plate inference failed: {exc}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PlateDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
