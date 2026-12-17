#!/usr/bin/env python3
"""라이다 5장을 모아 LIMO 앞 상자 (x 0.15~0.50 m, |y| < 0.10 m) 안의 점을 찍는다 = 팔이 내민 물체가 라이다에 보이는지. 읽기만 한다.
어디서: LIMO 호스트 (Humble, /scan).  usage: python3 lidar_held.py [이름표]  → JSON 한 줄
"""
import rclpy, numpy as np, time, json, sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('ts_held_scan'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
t0 = time.time()
while len(got) < 5 and time.time() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
pts = []
for m in got:
    r = np.array(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.02)
    x = r[ok] * np.cos(a[ok]) + 0.103; y = r[ok] * np.sin(a[ok])
    box = (x > 0.15) & (x < 0.50) & (np.abs(y) < 0.10)
    pts += [[round(float(p), 3), round(float(q), 3)] for p, q in zip(x[box], y[box])]
print(json.dumps({'tag': sys.argv[1] if len(sys.argv) > 1 else '', 'scans': len(got), 'n_pts': len(pts), 'pts': pts[:40]}))
