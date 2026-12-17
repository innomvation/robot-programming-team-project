#!/usr/bin/env python3
"""가르치는 동안 팔 관절값(데몬 소켓)과 LIMO 앞 상자 (몸 중심 기준 x 0.15~0.50 m, |y| < 0.10 m) 안의 라이다 점 수를 0.25 s 마다 함께 기록.
쥔 물건을 라이다로 확인할 수 있는 팔 자세를 찾을 때 썼다 (11/18: 라이다 높이 약 11.6 cm, 쥔 컵을 그 높이로 내밀어야 보임). 읽기만 한다.
어디서: LIMO 호스트 (Humble, /scan) — 데몬 소켓 47800 이 호스트에 열려 있어야 함.
usage: python3 teach_lidar.py <초=150> [저장 파일=/tmp/teach_lidar.jsonl]
"""
import rclpy, numpy as np, time, json, os, socket, sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 150
rclpy.init(); n = Node('ts_teach_lidar'); last = [None]
n.create_subscription(LaserScan, '/scan', lambda m: last.__setitem__(0, m), qos_profile_sensor_data)
def arm():
    s = socket.create_connection(('127.0.0.1', int(os.environ.get('ARMD_PORT', '47800'))), timeout=1.0); s.sendall(b'{"cmd": "status"}\n'); buf = b''
    while not buf.endswith(b'\n'):
        c = s.recv(65536)
        if not c: break
        buf += c
    s.close(); st = json.loads(buf); return st.get('q'), st.get('g')
out = open(sys.argv[2] if len(sys.argv) > 2 else '/tmp/teach_lidar.jsonl', 'w'); t0 = time.time()
while time.time() - t0 < dur:
    t1 = time.time()
    while time.time() - t1 < 0.25: rclpy.spin_once(n, timeout_sec=0.05)
    m = last[0]; npts = None; pts = []
    if m is not None:
        r = np.array(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment; ok = np.isfinite(r) & (r > 0.02)
        x = r[ok] * np.cos(a[ok]) + 0.103; y = r[ok] * np.sin(a[ok]); b = (x > 0.15) & (x < 0.50) & (np.abs(y) < 0.10)
        npts = int(b.sum()); pts = [[round(float(p), 3), round(float(q), 3)] for p, q in zip(x[b][:8], y[b][:8])]
    try:
        q, g = arm()
    except Exception as e:
        q, g = None, None
    out.write(json.dumps({'t': round(time.time() - t0, 2), 'q': q, 'g': g, 'n': npts, 'pts': pts}) + '\n'); out.flush()
