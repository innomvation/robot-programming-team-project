#!/usr/bin/env python3
"""라이다에서 가장 큰 가까운 묶음 (식기함 옆면) 을 직선으로 맞추고, 그 면을 오른쪽에 두고 간격 GAP 으로 나란히 서는 자리까지의
경로 (돌기 → 가기 → 돌기 → 가기) 를 계산해 JSON 으로 낸다. 움직이지 않는다 (읽기만, 11/18 식기함 붙기 시험).
어디서: LIMO 호스트 (Humble, /scan).  usage: python3 lidar_face.py [옆면 간격 m=0.10]
"""
import rclpy, numpy as np, time, sys, json, math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
GAP = float(sys.argv[1]) if len(sys.argv) > 1 else 0.10      # 옆면 간격 m
rclpy.init(); n = Node('ts_face'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
t0 = time.time()
while len(got) < 3 and time.time() - t0 < 5: rclpy.spin_once(n, timeout_sec=0.1)
m = got[-1]; r = np.array(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
ok = np.isfinite(r) & (r > 0.05) & (r < 1.5)
x = r * np.cos(a) + 0.103; y = r * np.sin(a)
idx = np.where(ok)[0]; cl = []; cur = [idx[0]]
for i, j in zip(idx[:-1], idx[1:]):
    if np.hypot(x[j] - x[i], y[j] - y[i]) > 0.06: cl.append(cur); cur = []
    cur.append(j)
cl.append(cur)
c = np.array(max(cl, key=len)); P = np.c_[x[c], y[c]]
mu = P.mean(0); u, s, vt = np.linalg.svd(P - mu); d = vt[0]            # 면 방향 단위 벡터
t = (P - mu) @ d; e0, e1 = mu + d * t.min(), mu + d * t.max()
res = float(np.sqrt(np.mean(((P - mu) @ vt[1]) ** 2)))
nrm = vt[1] if (mu @ vt[1]) < 0 else -vt[1]                            # 면에서 리모 쪽을 보는 법선
# 면을 오른쪽에 두려면 진행 방향 h 는 법선을 왼쪽으로 90도 돌린 것의 반대: 오른쪽(-y') 에 면 → h = 법선을 시계 방향 90도... 두 후보 중 '면이 오른쪽' 인 것
h = np.array([nrm[1], -nrm[0]])
if (h[0] * (-nrm[1]) - h[1] * (-nrm[0])) > 0:       # h × (면 쪽 = -nrm) 의 z 가 + 면 면이 왼쪽 → 뒤집는다
    h = -h
mid = (e0 + e1) / 2
goal = mid + nrm * (0.11 + GAP)
lo, hi = sorted([(e0 - mid) @ h, (e1 - mid) @ h])
pre = goal + h * (lo - 0.40)                          # 면 끝에서 0.40 m 뒤 (나란한 선 위) → 여기서 돌고 곧게 들어간다
out = {'n': int(len(c)), 'len_m': round(float(t.max() - t.min()), 3), 'residual_m': round(res, 4), 'end0': [round(float(v), 3) for v in e0], 'end1': [round(float(v), 3) for v in e1],
       'dist_center_to_face': round(float(abs(mu @ nrm)), 3), 'face_heading_deg': round(math.degrees(math.atan2(h[1], h[0])), 1),
       'goal': [round(float(v), 3) for v in goal], 'pre': [round(float(v), 3) for v in pre],
       'step1_turn_deg': round(math.degrees(math.atan2(pre[1], pre[0])), 1), 'step2_drive_m': round(float(np.hypot(*pre)), 3),
       'step3_turn_deg': round(math.degrees(math.atan2(math.sin(math.atan2(h[1], h[0]) - math.atan2(pre[1], pre[0])), math.cos(math.atan2(h[1], h[0]) - math.atan2(pre[1], pre[0])))), 1),
       'step4_drive_m': round(float(np.hypot(*(goal - pre))), 3)}
print(json.dumps(out, ensure_ascii=False))
