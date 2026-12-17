#!/usr/bin/env python3
"""라이다 한 번 읽어 오른쪽 면 (식탁·식기함 옆면) 의 각도·거리와 앞·주변 여유를 찍는다. 읽기만 한다.
어디서: LIMO 호스트 (Humble, /scan).  usage: python3 lidar_side.py
"""
import rclpy, numpy as np, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('ts_side'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
t0 = time.time()
while not got and time.time() - t0 < 5: rclpy.spin_once(n, timeout_sec=0.1)
m = got[-1]; r = np.array(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
ok = np.isfinite(r) & (r > 0.05) & (r < 3.0)
x = r * np.cos(a) + 0.103; y = r * np.sin(a)
s = ok & (y < -0.12) & (y > -0.45) & (x < 0.9)
if s.sum() >= 6:
    k, b = np.polyfit(x[s], y[s], 1)
    print('오른쪽 면: 점 %d, x %.2f ~ %.2f m, 리모와 %.1f 도 (+ = 앞이 면 쪽), 중심에서 %.3f m' % (s.sum(), x[s].min(), x[s].max(), np.degrees(np.arctan(k)), abs(b) / np.hypot(1, k)))
else:
    print('오른쪽 면: 점 %d 개뿐 (옆에 면 없음)' % s.sum())
f = ok & (np.abs(y) < 0.14) & (x > 0)
print('앞 %.2f m' % (x[f].min() if f.any() else 9), '| 가장 가까운 점 %.2f m at (%.2f, %.2f)' % (np.hypot(x[ok], y[ok]).min(), x[ok][np.argmin(np.hypot(x[ok], y[ok]))], y[ok][np.argmin(np.hypot(x[ok], y[ok]))]))
for lo in range(-105, 106, 30):
    q = ok & (np.degrees(a) >= lo) & (np.degrees(a) < lo + 30)
    if q.any(): print('  %4d..%4d 도: 최소 %.2f m' % (lo, lo + 30, r[q].min()))
