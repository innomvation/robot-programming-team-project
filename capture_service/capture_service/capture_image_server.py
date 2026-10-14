"""/capture_image 서비스: 요청을 받으면 가장 최근 카메라 이미지를 PNG로 저장한다.

- 구독: /TurtleBot3Burger/front_camera/image_color (sensor_msgs/Image)
- 서비스: /capture_image (std_srvs/srv/Trigger)
- 저장: ~/bt_captures/capture_YYYYMMDD_HHMMSS.png
- 응답: success=True면 message에 저장한 파일 경로, False면 실패 이유

팀원 ROS 버전(Jazzy, Humble)이 섞여 있으므로 Python 3.10 문법만 쓴다.
"""
import os
import time
from datetime import datetime

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger


class CaptureImageServer(Node):
    def __init__(self):
        super().__init__('capture_image_server')

        self.declare_parameter('image_topic', '/TurtleBot3Burger/front_camera/image_color')
        self.declare_parameter('save_dir', '~/bt_captures')
        # 마지막 이미지가 이보다 오래됐으면 카메라가 멈춘 것으로 보고 실패 처리 (0 이하면 검사 안 함)
        # dynamic_typing: -p max_image_age_sec:=0 처럼 정수로 넘겨도 받는다
        self.declare_parameter(
            'max_image_age_sec', 2.0, ParameterDescriptor(dynamic_typing=True))

        image_topic = self.get_parameter('image_topic').value
        self.save_dir = os.path.expanduser(self.get_parameter('save_dir').value)
        self.max_image_age_sec = float(self.get_parameter('max_image_age_sec').value)

        self.bridge = CvBridge()
        self._latest_image = None
        self._latest_received = 0.0  # time.monotonic() 기준 (sim time과 무관)

        # sensor_data QoS(best effort)는 reliable/best effort 퍼블리셔 모두와 연결된다
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_service(Trigger, '/capture_image', self._on_capture)

        self.get_logger().info(
            f'구독: {image_topic}, 서비스: /capture_image, 저장 위치: {self.save_dir}')

    def _on_image(self, msg):
        self._latest_image = msg
        self._latest_received = time.monotonic()

    def _on_capture(self, request, response):
        if self._latest_image is None:
            return self._fail(response, '아직 받은 카메라 이미지가 없습니다')

        age = time.monotonic() - self._latest_received
        if self.max_image_age_sec > 0 and age > self.max_image_age_sec:
            return self._fail(response, f'마지막 이미지가 {age:.1f}초 전 것입니다 (카메라 토픽 확인 필요)')

        try:
            frame = self.bridge.imgmsg_to_cv2(self._latest_image, desired_encoding='bgr8')
        except CvBridgeError as e:
            return self._fail(response, f'이미지 변환 실패: {e}')

        try:
            os.makedirs(self.save_dir, exist_ok=True)
        except OSError as e:
            return self._fail(response, f'저장 폴더를 만들 수 없습니다: {e}')

        path = self._next_path()
        if not cv2.imwrite(path, frame):
            return self._fail(response, f'파일 저장 실패: {path}')

        self.get_logger().info(f'사진 저장: {path}')
        response.success = True
        response.message = path
        return response

    def _next_path(self):
        stem = 'capture_' + datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.save_dir, stem + '.png')
        # 같은 초에 두 번 찍으면 덮어쓰지 않도록 _1, _2 ... 를 붙인다
        n = 1
        while os.path.exists(path):
            path = os.path.join(self.save_dir, f'{stem}_{n}.png')
            n += 1
        return path

    def _fail(self, response, reason):
        self.get_logger().warn(reason)
        response.success = False
        response.message = reason
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CaptureImageServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
