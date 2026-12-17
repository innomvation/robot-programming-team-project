#!/usr/bin/env python3
"""손목 카메라(/dev/video2)를 MJPG 그대로 sensor_msgs/CompressedImage 로 낸다 (디코딩 없이, 가볍게).
모방학습 시범 녹화용: rosbag 에 JPEG 로 저장되어 용량이 작다.
사용 (팔 컨테이너, Jazzy): python3 wrist_cam_pub.py [--dev 2] [--fps 30] [--w 640] [--h 480]
토픽: /wrist_cam/image/compressed"""
import argparse

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dev', type=int, default=2)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--w', type=int, default=640)
    ap.add_argument('--h', type=int, default=480)
    a = ap.parse_args()
    cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.h)
    cap.set(cv2.CAP_PROP_FPS, a.fps)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)       # MJPG 바이트를 그대로 받는다
    rclpy.init()
    n = Node('wrist_cam_pub')
    pub = n.create_publisher(CompressedImage, '/wrist_cam/image/compressed', 10)
    k = 0
    while rclpy.ok():
        ok, buf = cap.read()
        if not ok:
            continue
        m = CompressedImage()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = 'wrist_camera'
        m.format = 'jpeg'
        m.data = buf.tobytes()
        pub.publish(m)
        k += 1
        if k == 1:
            n.get_logger().info('first frame %d bytes' % len(m.data))
        rclpy.spin_once(n, timeout_sec=0)


if __name__ == '__main__':
    main()
