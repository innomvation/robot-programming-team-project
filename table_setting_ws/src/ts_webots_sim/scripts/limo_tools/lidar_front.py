#!/usr/bin/env python3
"""라이다 몇 장에서 앞 ±60도의 가장 가까운 거리를 15도씩 찍고, 0.30 m 안 점 (팔·쥔 물건이 라이다를 가리는지) 을 센다. 읽기만 한다.
어디서: LIMO 호스트 (Humble, /scan).  usage: python3 lidar_front.py
"""
import rclpy, numpy as np, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('ts_front'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
t0 = time.time()
while len(got) < 5 and time.time() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
m = got[-1]; L = min(len(g.ranges) for g in got); R = np.array([list(g.ranges)[:L] for g in got], float); r = np.nanmin(np.where(np.isfinite(R) & (R > 0.02), R, np.nan), axis=0)
a = np.degrees(m.angle_min + np.arange(len(r)) * m.angle_increment)
print('스캔 %d 장, 각도 %.0f ~ %.0f 도' % (len(got), a[0], a[-1]))
for lo in range(-60, 60, 15):
    q = (a >= lo) & (a < lo + 15) & np.isfinite(r)
    if q.any(): print('  %4d ~ %4d 도: 가장 가까운 %.2f m' % (lo, lo + 15, np.nanmin(r[q])))
near = np.isfinite(r) & (r < 0.30) & (np.abs(a) < 60)
print('앞 ±60도 안 0.30 m 보다 가까운 점: %d 개 %s' % (near.sum(), ('(각도 %.0f ~ %.0f 도)' % (a[near].min(), a[near].max())) if near.any() else ''))
