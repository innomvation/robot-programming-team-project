#!/usr/bin/env python3
"""Drive the LIMO straight for a fixed distance using odom (no Nav2). Sim or real: scripts/robot_io.py (ROBOT_MODE).

usage: drive_distance.py <distance_m> [max_speed_m_s]
Ramps the speed up and down gently (a held chopstick must not slip) and prints the odom distance.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_io import RobotIO  # noqa: E402

target = float(sys.argv[1])
vmax = float(sys.argv[2]) if len(sys.argv) > 2 else 0.05
ACC = float(os.environ.get('DRIVE_ACC', 0.05))   # m/s^2, gentle ramp (11-02 cups: 0.10-0.15 in the sim)
rio = RobotIO('drive_distance')
pose = rio.pose
if not rio.wait_odom():
    print('drive: no odom'); sys.exit(1)
x0, y0 = pose['x'], pose['y']
sign = 1.0 if target >= 0 else -1.0
dist = 0.0
v = 0.0
dt = 0.05
deadline = time.time() + abs(target) / max(vmax, 1e-3) * 3 + 10
failure = None
while time.time() < deadline:
    rio.spin_once(0.0)
    if not rio.dry and (rio.last_odom_at is None or time.monotonic() - rio.last_odom_at > 1.0):
        failure = 'odom updates stopped during drive'
        break
    dist = math.hypot(pose['x'] - x0, pose['y'] - y0)
    remaining = abs(target) - dist
    if remaining <= 0.002:
        break
    v_stop = math.sqrt(max(0.0, 2 * ACC * remaining))   # speed that still allows a gentle stop
    v = min(vmax, v + ACC * dt, max(v_stop, 0.01))
    rio.cmd_vel(sign * v, 0.0)
    time.sleep(dt)
rio.stop(10, dt)
for _ in range(20):
    rio.spin_once(0.05)
dist = math.hypot(pose['x'] - x0, pose['y'] - y0)
print('drive: target=%+.3f m  odom_distance=%.4f m  odom_end x=%.4f y=%.4f' % (target, dist, pose['x'], pose['y']))
if failure is None and dist < abs(target) - 0.01:
    failure = 'drive stopped before target (timeout or insufficient progress)'
rio.close()
if failure:
    print('drive: FAIL: ' + failure, file=sys.stderr)
    sys.exit(2)
