#!/usr/bin/env python3
"""LIMO 상대 이동 (실물, odom 기준): "F 0.25 | T -90 | F -0.10"
F d = d m 직진 (음수 = 후진), T a = 제자리에서 a도 회전 (+ = 왼쪽).
차폭 감지 (2026-11-07, 앞 왼쪽 바퀴로 컵 피라미드를 민 뒤 추가): 라이다 점을 LIMO 몸체 사각형(32 x 22 cm, base_link 중심)과
비교한다. 직진 중 몸체 + MARGIN 안, 진행 방향으로 LOOK 앞까지 점이 들어오면 멈춘다. 회전 전에는 모서리가 휩쓰는 원
(반지름 0.194 m) + 0.03 m 안에 점이 있으면 돌지 않는다. 라이다는 앞쪽 220도만 보니 뒤쪽은 못 막는다 -> 후진은 느리게만.
환경변수: V(0.06 m/s) W(0.35 rad/s) MARGIN(0.05 m) LOOK(0.10 m)"""
import math, os, sys, time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

V = float(os.environ.get('V', '0.06'))
W = float(os.environ.get('W', '0.35'))
MARGIN = float(os.environ.get('MARGIN', '0.05'))
LOOK = float(os.environ.get('LOOK', '0.10'))
HX, HY, LASER_X = 0.16, 0.11, 0.103   # 몸체 반길이·반폭, base_link 에서 라이다 위치
rclpy.init()
n = Node('move_rel')
pub = n.create_publisher(Twist, '/cmd_vel', 10)
st = {'pts': np.zeros((0, 2))}


def od(m):
    q = m.pose.pose.orientation
    st['x'], st['y'], st['yaw'] = m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)


def scan(m):
    r = np.array(m.ranges)
    a = m.angle_min + m.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.02) & (r < 1.0)
    st['pts'] = np.c_[LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]   # base_link 기준 점


def blocked(direction):
    """direction +1 전진 / -1 후진 / 0 회전. 막히면 (x, y) 가장 가까운 점, 아니면 None"""
    p = st['pts']
    if not len(p):
        return None
    if direction == 0:
        hit = np.hypot(p[:, 0], p[:, 1]) < math.hypot(HX, HY) + 0.03
    else:
        x_lo, x_hi = (-HX - MARGIN, HX + MARGIN + LOOK) if direction > 0 else (-HX - MARGIN - LOOK, HX + MARGIN)
        hit = (p[:, 0] > x_lo) & (p[:, 0] < x_hi) & (abs(p[:, 1]) < HY + MARGIN)
    if not hit.any():
        return None
    q = p[hit][np.argmin(np.hypot(*p[hit].T))]
    return float(q[0]), float(q[1])


n.create_subscription(Odometry, '/odom', od, 10)
n.create_subscription(LaserScan, '/scan_fixed', scan, qos_profile_sensor_data)


def spin(s):
    t = time.time()
    while time.time() - t < s:
        rclpy.spin_once(n, timeout_sec=0.02)


def stop():
    for _ in range(6):
        pub.publish(Twist())
        spin(0.05)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


t0 = time.time()
while 'yaw' not in st and time.time() - t0 < 10:
    spin(0.1)
if 'yaw' not in st:
    print('STOP: odom 없음', flush=True)
    sys.exit(2)
for step in [s.strip() for s in sys.argv[1].split('|') if s.strip()]:
    kind, val = step.split()
    val = float(val)
    spin(0.3)
    if kind == 'T':
        goal = wrap(st['yaw'] + math.radians(val))
        b = blocked(0)
        if b:
            print('STOP: 돌면 모서리에 닿음 - 점 (%.2f, %.2f)' % b, flush=True)
            sys.exit(3)
        t0 = time.time()
        while time.time() - t0 < 20:
            e = wrap(goal - st['yaw'])
            if abs(e) < math.radians(1.5):
                break
            tw = Twist()
            tw.angular.z = math.copysign(max(0.18, min(W, 1.5 * abs(e))), e)
            pub.publish(tw)
            spin(0.05)
        stop()
        print('회전 %+.0f도 -> 오차 %.1f도' % (val, math.degrees(wrap(goal - st['yaw']))), flush=True)
    else:
        x0, y0, yaw0 = st['x'], st['y'], st['yaw']
        t0 = time.time()
        while time.time() - t0 < 20:
            d = (st['x'] - x0) * math.cos(yaw0) + (st['y'] - y0) * math.sin(yaw0)
            rest = val - d
            if abs(rest) < 0.005:
                break
            b = blocked(1 if val > 0 else -1)
            if b:
                stop()
                print('STOP: 차폭 안에 물체 - 점 (%.2f, %.2f) [base_link, x 앞 y 왼쪽]' % b, flush=True)
                sys.exit(3)
            tw = Twist()
            tw.linear.x = math.copysign(max(0.025, min(V, 1.2 * abs(rest))), rest)
            tw.angular.z = max(-0.3, min(0.3, 2.0 * wrap(yaw0 - st['yaw'])))
            pub.publish(tw)
            spin(0.05)
        stop()
        d = (st['x'] - x0) * math.cos(yaw0) + (st['y'] - y0) * math.sin(yaw0)
        print('직진 %+.3f m -> 실제 %+.3f m' % (val, d), flush=True)
print('DONE', flush=True)
