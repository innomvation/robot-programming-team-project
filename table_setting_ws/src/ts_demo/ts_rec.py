#!/usr/bin/env python3
"""LIMO 안에서 도는 사진 모으기 (읽기 전용: 구독만, 아무것도 보내지 않음).
몸통 컬러(jpg) + 깊이(16bit png, mm) + /scan + /odometry/filtered 를 RATE Hz 로 한 묶음씩 저장.
usage: python3 ts_rec.py OUTDIR [RATE=2] [MINUTES=60]
멈춤: Ctrl+C 또는 kill -INT PID. 데스크탑으로 가져오기: rsync -a wego@LIMO:OUTDIR ~/ts_furniture_data/real/
"""
import json
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan

out = sys.argv[1]
rate = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
minutes = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
os.makedirs(out, exist_ok=True)

rclpy.init()
n = rclpy.create_node('ts_rec_readonly')
d = {}
n.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', lambda m: d.__setitem__('rgb', (time.time(), m)), qos_profile_sensor_data)
n.create_subscription(Image, '/camera/depth/image_raw', lambda m: d.__setitem__('depth', (time.time(), m)), qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan', lambda m: d.__setitem__('scan', (time.time(), m)), qos_profile_sensor_data)
n.create_subscription(Odometry, '/odometry/filtered', lambda m: d.__setitem__('odom', (time.time(), m)), 10)
n.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: d.__setitem__('K', list(m.k)), qos_profile_sensor_data)
n.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: d.__setitem__('Kd', list(m.k)), qos_profile_sensor_data)

k = 0
t_end = time.time() + minutes * 60
t_next = time.time()
last_rgb = None
try:
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.02)
        now = time.time()
        if now < t_next or not all(x in d for x in ('rgb', 'depth', 'scan', 'odom')):
            continue
        t_next = now + 1.0 / rate
        tr, mr = d['rgb']
        if last_rgb == tr or now - tr > 0.5 or now - d['depth'][0] > 0.5 or now - d['scan'][0] > 0.5:
            continue                                   # 오래된 묶음은 저장 안 함
        last_rgb = tr
        k += 1
        base = os.path.join(out, 'f_%06d' % k)
        with open(base + '.jpg', 'wb') as f:
            f.write(bytes(mr.data))
        md = d['depth'][1]
        dep = np.frombuffer(bytes(md.data), dtype=np.uint16).reshape(md.height, md.width)
        cv2.imwrite(base + '_depth.png', dep)
        s = d['scan'][1]
        p = d['odom'][1].pose.pose
        meta = {'t': tr, 't_depth': d['depth'][0], 't_scan': d['scan'][0], 'K': d.get('K'), 'K_depth': d.get('Kd'),
                'odom': [p.position.x, p.position.y, p.orientation.z, p.orientation.w],
                'scan': {'angle_min': s.angle_min, 'inc': s.angle_increment,
                         'ranges': [float(r) if np.isfinite(r) else None for r in s.ranges]}}
        with open(base + '.json', 'w') as f:
            json.dump(meta, f)
        if k % 50 == 0:
            print('%s %d 장' % (time.strftime('%H:%M:%S'), k), flush=True)
except KeyboardInterrupt:
    pass
print('끝 %d 장 -> %s' % (k, out), flush=True)
