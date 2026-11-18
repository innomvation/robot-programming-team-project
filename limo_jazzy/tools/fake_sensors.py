#!/usr/bin/env python3
"""가짜 라이다·깊이·색 카메라 (데스크탑 시험용). 실물 LIMO 에는 쓰지 않는다.

/odometry/filtered (가짜 MCU + EKF 가 내는 자세) 를 받아, odom 평면에 놓은 벽(선분)을 보고
  /scan                       LaserScan 10 Hz, laser_link, ±110°, 248 빔 (호스트 실측과 같은 모양), 빈 빔 0.0
  /camera/depth/image_raw     16UC1 mm 640x480 15 Hz, camera_color_optical_frame (벽은 높이 무한, 바닥 없음)
  /camera/depth/camera_info   K = 호스트 값 (fx 490.9, cx 317.5, cy 217.4)
  /camera/color/image_raw/compressed  검은 jpg 5 Hz
를 낸다. 장애물 정지(safe_move drive, demo_runner) 와 토픽 연결을 시험하는 정도의 세상이다.

  python3 fake_sensors.py                      # 벽: LIMO 앞 x = 0.8 m (odom), y -2 ~ 2
  python3 fake_sensors.py --wall 1.2,-2,1.2,2 --wall 0,1.0,3,1.0   # 선분 여러 개 (x1,y1,x2,y2, odom m)
  python3 fake_sensors.py --world demo         # 식기함 윤곽 0.59x0.39 (앞 1.0 m) + 1번 식탁 윤곽 0.651x0.609 (오른쪽 뒤), 벽 없음
  python3 fake_sensors.py --rect 1.0,0,0.59,0.39,0 # 직사각형 윤곽 (가운데 x,y, 길이, 폭, 방향°)
"""
import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan

LASER_X = 0.103                  # base_link -> laser_link (LIMO URDF)
CAM = (0.230, 0.020)             # base_link -> camera_color_optical_frame (x, y), 11/18 LIMO tf
FX, CX, CY, W, H = 490.9, 317.5, 217.4, 640, 480
NBEAM, AMAX = 248, math.radians(110.0)


def ray_hit(ox, oy, a, walls, rmax):
    """(ox, oy) 에서 각 a 로 쏜 빛이 선분에 닿는 거리 (없으면 rmax 보다 큼)."""
    dx, dy = math.cos(a), math.sin(a)
    best = math.inf
    for x1, y1, x2, y2 in walls:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            continue
        t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best if best <= rmax else math.inf


class Fake(Node):
    def __init__(self, walls):
        super().__init__('fake_sensors')
        self.walls = walls
        self.pose = None
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
        self.jpg_pub = self.create_publisher(CompressedImage, '/camera/color/image_raw/compressed', qos_profile_sensor_data)
        try:
            import cv2
            self.jpg = bytes(cv2.imencode('.jpg', np.zeros((H, W, 3), np.uint8))[1])
        except ImportError:
            self.jpg = None
        self.create_timer(0.1, self.scan)
        self.create_timer(1 / 15, self.depth)
        self.create_timer(0.2, self.color)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def at(self, fx, fy):
        x, y, th = self.pose
        return x + fx * math.cos(th) - fy * math.sin(th), y + fx * math.sin(th) + fy * math.cos(th), th

    def scan(self):
        if self.pose is None:
            return
        ox, oy, th = self.at(LASER_X, 0.0)
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'laser_link'
        m.angle_min, m.angle_max = -AMAX, AMAX
        m.angle_increment = 2 * AMAX / (NBEAM - 1)
        m.scan_time, m.range_min, m.range_max = 0.1, 0.01, 64.0
        r = [ray_hit(ox, oy, th + m.angle_min + i * m.angle_increment, self.walls, 12.0) for i in range(NBEAM)]
        m.ranges = [0.0 if math.isinf(v) else float(v) for v in r]
        self.scan_pub.publish(m)

    def depth(self):
        if self.pose is None:
            return
        ox, oy, th = self.at(*CAM)
        cols = np.arange(W)
        z = np.zeros(W, np.uint16)
        for c in cols:
            a = -math.atan2(c - CX, FX)                       # 화면 오른쪽 = LIMO 오른쪽 (-y)
            d = ray_hit(ox, oy, th + a, self.walls, 3.2)
            if not math.isinf(d):
                z[c] = int(d * math.cos(a) * 1000)
        img = np.tile(z, (H, 1))
        stamp = self.get_clock().now().to_msg()
        m = Image()
        m.header.stamp, m.header.frame_id = stamp, 'camera_color_optical_frame'
        m.height, m.width, m.encoding, m.step = H, W, '16UC1', W * 2
        m.data = img.tobytes()
        self.depth_pub.publish(m)
        k = CameraInfo()
        k.header = m.header
        k.height, k.width = H, W
        k.k = [FX, 0.0, CX, 0.0, FX, CY, 0.0, 0.0, 1.0]
        self.info_pub.publish(k)

    def color(self):
        if self.jpg is None:
            return
        m = CompressedImage()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'camera_color_optical_frame'
        m.format, m.data = 'jpeg', self.jpg
        self.jpg_pub.publish(m)


def rect(cx, cy, length, width, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    pts = [(cx + c * x - s * y, cy + s * x + c * y)
           for x, y in ((length / 2, width / 2), (-length / 2, width / 2), (-length / 2, -width / 2), (length / 2, -width / 2))]
    return [(*pts[i], *pts[(i + 1) % 4]) for i in range(4)]


# test_demo_fake.py 의 크기 (식기함 스커트 0.59 x 0.39, 식탁 0.651 x 0.609). 위치는 LIMO 출발(odom 0,0,0) 기준 임의
WORLDS = {'demo': [(1.0, 0.0, 0.59, 0.39, 90.0), (-0.3, -1.3, 0.651, 0.609, 0.0)]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--wall', action='append', help='x1,y1,x2,y2 (odom m). 여러 번')
    ap.add_argument('--rect', action='append', help='cx,cy,길이,폭,방향deg (odom). 여러 번')
    ap.add_argument('--world', choices=sorted(WORLDS))
    a = ap.parse_args()
    walls = [tuple(float(v) for v in w.split(',')) for w in (a.wall or [])]
    for r in [tuple(float(v) for v in x.split(',')) for x in (a.rect or [])] + WORLDS.get(a.world, []):
        walls += rect(*r)
    if not walls:
        walls = [(0.8, -2.0, 0.8, 2.0)]
    rclpy.init()
    n = Fake(walls)
    n.get_logger().info('가짜 센서: 벽 %s' % walls)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
