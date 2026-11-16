#!/usr/bin/env python3
"""시험용 가짜 로봇: cmd_vel 을 받아 자세를 적분하고, 그 자세에서 본 ArUco 마커 영상을 합성해 낸다.

실물 바퀴 없이 align_station (aruco_align.py align / serve) 이 수렴하는지 보는 용도. ROS 2 (rclpy) 필요.
  python3 fake_marker_robot.py [--stamped] [--start 0.03,0.01,2] [--scale 0.85] [--kick 0.03,0.01,2]
    --start  가르친 자리(벽에서 0.45 m, 벽 정면)에서 얼마나 떨어져 시작하는지: 앞 m, 왼쪽 m, 왼쪽 회전 °
    --scale  실제 움직임 = 명령 x scale (바퀴 미끄럼·덜 움직임 흉내)
    --kick   /navigate_to_pose 액션 goal 이 성공할 때마다 가르친 자리 + 무작위(±kick) 로 옮긴다 (BT 가짜 Nav2 도착 흉내)
  토픽: /fake_cam/image_raw (bgr8), /fake_cam/camera_info, 받는 것 cmd_vel (--topic, 기본 /cmd_vel)
  /fake_robot/set (std_msgs/String "앞 왼쪽 회전°") 로 자세를 바로 옮긴다 (가르친 자리 기준).
  1초마다 '참 오차'(가르친 자리 기준 앞뒤·좌우·회전)를 출력한다.
"""
import argparse
import math
import os
import random
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aruco_align as A  # noqa: E402

W, H = 1632, 1224
TAUGHT = np.array([0.45, 0.0, math.pi])   # 마커 기준 바닥 좌표 (X 벽에서 나오는 방향, Y 마커 x 축)


def marker_image(dict_name, mid, px=600):
    d = getattr(cv2.aruco, dict_name)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(d), mid, px)
    else:
        img = cv2.aruco.drawMarker(cv2.aruco.Dictionary_get(d), mid, px)
    return cv2.copyMakeBorder(img, px // 6, px // 6, px // 6, px // 6, cv2.BORDER_CONSTANT, value=255)


class Renderer:
    def __init__(self, cfg, mid=0):
        self.cfg = cfg
        self.K, _ = A.camera_matrix(cfg, W, H)
        self.mk = marker_image(cfg['dictionary'], mid)
        self.S = float(cfg['marker_size_m'])

    def render(self, pose):
        x, y, yaw = pose
        off = np.array([self.cfg['camera_offset_x_m'], self.cfg['camera_offset_y_m']])
        cam = np.array([x, y]) + A.rot2(yaw) @ off
        fz = np.array([math.cos(yaw), math.sin(yaw), 0])
        fx = np.array([math.sin(yaw), -math.cos(yaw), 0])
        fy = np.array([0, 0, -1.0])
        M = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.]])        # 바닥 좌표 -> 마커 좌표
        R = np.stack([M @ fx, M @ fy, M @ fz], axis=1).T
        t = -R @ (M @ np.array([cam[0], cam[1], 0.0]))
        n = self.mk.shape[0]
        T = self.S * n / (n * 6 / 8.0) / 2   # 흰 여백 포함 전체 반폭 (검은 네모 = 전체의 6/8)
        obj = np.array([[-T, T, 0], [T, T, 0], [T, -T, 0], [-T, -T, 0]])
        ip, _ = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], t, self.K, None)
        src = np.float32([[-0.5, -0.5], [n - 0.5, -0.5], [n - 0.5, n - 0.5], [-0.5, n - 0.5]])
        Hm = cv2.getPerspectiveTransform(src, ip.reshape(4, 2).astype(np.float32))
        out = cv2.warpPerspective(self.mk, Hm, (W, H), borderValue=150)
        out = cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)
        noise = np.random.normal(0, 2.0, out.shape)
        return np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)


def pose_from_offset(o):
    p = TAUGHT.copy()
    p[:2] += A.rot2(TAUGHT[2]) @ np.array([o[0], o[1]])
    p[2] += math.radians(o[2])
    return p


class FakeRobot(Node):
    def __init__(self, a, cfg):
        super().__init__('fake_marker_robot')
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
        self.Image, self.CameraInfo = Image, CameraInfo
        self.a = a
        self.r = Renderer(cfg, a.marker_id)
        self.pose = pose_from_offset(a.start)
        self.cmd = (0.0, 0.0)
        self.pub = self.create_publisher(Image, '/fake_cam/image_raw', 2)
        self.pinfo = self.create_publisher(CameraInfo, '/fake_cam/camera_info', 2)
        if a.stamped:
            from geometry_msgs.msg import TwistStamped
            self.create_subscription(TwistStamped, a.topic, lambda m: self.on_cmd(m.twist), 10)
        else:
            from geometry_msgs.msg import Twist
            self.create_subscription(Twist, a.topic, self.on_cmd, 10)
        self.create_subscription(String, '/fake_robot/set', self.on_set, 10)
        if a.kick:
            from action_msgs.msg import GoalStatusArray
            self.seen = set()
            self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_nav_status, 10)
        self.create_timer(0.02, self.step)
        self.create_timer(1.0 / a.fps, self.publish)
        self.create_timer(1.0, self.report)
        self.rng = random.Random(a.seed)

    def on_cmd(self, tw):
        self.cmd = (tw.linear.x, tw.angular.z)
        self.t_cmd = self.get_clock().now()

    def on_set(self, msg):
        self.pose = pose_from_offset([float(v) for v in msg.data.split()])
        self.get_logger().info('자세 옮김: %s' % msg.data)

    def on_nav_status(self, msg):
        for s in msg.status_list:
            gid = bytes(s.goal_info.goal_id.uuid)
            if s.status == 4 and gid not in self.seen:   # SUCCEEDED = 가짜 Nav2 도착
                self.seen.add(gid)
                k = self.a.kick
                o = [self.rng.uniform(-k[0], k[0]), self.rng.uniform(-k[1], k[1]), self.rng.uniform(-k[2], k[2])]
                self.pose = pose_from_offset(o)
                self.get_logger().info('Nav2 도착 흉내: 가르친 자리에서 앞 %+.3f m, 왼쪽 %+.3f m, 회전 %+.1f°' % tuple(o))

    def step(self):
        now = time.monotonic()
        dt = min(0.2, now - getattr(self, '_t_step', now))   # 영상 합성이 오래 걸려도 실제 경과 시간으로 적분
        self._t_step = now
        v, w = self.cmd
        s = self.a.scale
        th = self.pose[2]
        self.pose += dt * s * np.array([v * math.cos(th), v * math.sin(th), w])

    def publish(self):
        img = self.r.render(self.pose)
        m = self.Image()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'camera_color_optical_frame'
        m.height, m.width, m.encoding, m.step = H, W, 'bgr8', W * 3
        m.data = img.tobytes()
        self.pub.publish(m)
        if self.a.camera_info:
            i = self.CameraInfo()
            i.header = m.header
            i.width, i.height = W, H
            i.k = self.r.K.ravel().tolist()
            self.pinfo.publish(i)

    def report(self):
        e = A.relative(self.pose, TAUGHT)
        self.get_logger().info('참 오차: 앞뒤 %+.2f cm, 좌우 %+.2f cm, 회전 %+.2f° | 명령 v %+.3f w %+.3f' % (
            e[0] * 100, e[1] * 100, math.degrees(e[2]), self.cmd[0], self.cmd[1]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/cmd_vel')
    ap.add_argument('--stamped', action='store_true')
    ap.add_argument('--start', default='0,0,0', help='앞(m),왼쪽(m),회전(°) - 가르친 자리 기준')
    ap.add_argument('--scale', type=float, default=0.85)
    ap.add_argument('--fps', type=float, default=5.0)
    ap.add_argument('--kick', default=None, help='앞,왼쪽,회전 최대 무작위 크기 (Nav2 도착마다)')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--marker-id', dest='marker_id', type=int, default=0)
    ap.add_argument('--no-camera-info', dest='camera_info', action='store_false')
    a = ap.parse_args()
    a.start = [float(v) for v in a.start.split(',')]
    a.kick = [float(v) for v in a.kick.split(',')] if a.kick else None
    cfg = dict(A.DEFAULTS)
    rclpy.init()
    n = FakeRobot(a, cfg)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
