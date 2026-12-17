#!/usr/bin/env python3
"""Move the LIMO to an odom pose (x, y, yaw) with turn -> straight -> turn, using odom. Sim or real: scripts/robot_io.py.

usage: go_to_pose.py X Y YAW_DEG [max_speed_m_s] [max_rate_rad_s]
No Nav2, no obstacle check: only for short moves in free space (the approach lane and the way home).
If the goal is behind the robot it drives backwards (fewer half turns: turning in place slips on the skid-steer
LIMO, so every turn adds odom drift). Prints the odom pose at the end.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_io import RobotIO  # noqa: E402

gx, gy, gyaw = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))
VMAX = float(sys.argv[4]) if len(sys.argv) > 4 else 0.05
WMAX = float(sys.argv[5]) if len(sys.argv) > 5 else 0.3
ACC, WACC, LAG, dt = 0.05, 0.3, 0.25, 0.05   # same ramps / lag as drive_distance.py and turn_angle.py
OVERSHOOT = 0.013   # the LIMO rolls on ~1.3-1.5 cm after the stop command (measured: lane goal -0.350 -> odom -0.363/-0.364)
rio = RobotIO('go_to_pose')
pose = rio.pose
if not rio.wait_odom():
    print('go_to_pose: no odom'); sys.exit(1)
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))


def stop():
    rio.stop(10, dt)
    for _ in range(20):
        rio.spin_once(0.05)


def turn_to(target, wlim):
    for attempt in range(4):
        err = wrap(target - pose['yaw'])
        if abs(err) <= math.radians(0.5):
            return
        sign, w = (1.0 if err > 0 else -1.0), 0.0
        deadline = time.time() + abs(err) / max(wlim, 1e-3) * 3 + 10
        while time.time() < deadline:
            rio.spin_once(0.0)
            rem = sign * wrap(target - pose['yaw'])
            if rem <= max(math.radians(0.3), w * LAG):
                break
            w = min(wlim, w + WACC * dt, max(math.sqrt(max(0.0, 2 * WACC * rem)), 0.03))
            rio.cmd_vel(0.0, sign * w); time.sleep(dt)
        stop()
        wlim = 0.06


def drive(dist):
    x0, y0, sign, v = pose['x'], pose['y'], (1.0 if dist >= 0 else -1.0), 0.0
    deadline = time.time() + abs(dist) / max(VMAX, 1e-3) * 3 + 10
    while time.time() < deadline:
        rio.spin_once(0.0)
        rem = abs(dist) - math.hypot(pose['x'] - x0, pose['y'] - y0)
        if rem <= 0.002 + OVERSHOOT:
            break
        v = min(VMAX, v + ACC * dt, max(math.sqrt(max(0.0, 2 * ACC * rem)), 0.01))
        rio.cmd_vel(sign * v, 0.0); time.sleep(dt)
    stop()


dx, dy = gx - pose['x'], gy - pose['y']
d = math.hypot(dx, dy)
if d > 0.01:
    b = math.atan2(dy, dx)
    if abs(wrap(b - pose['yaw'])) > math.pi / 2:      # goal behind: face away from it and back up
        turn_to(wrap(b + math.pi), WMAX); drive(-math.hypot(gx - pose['x'], gy - pose['y']))
    else:
        turn_to(b, WMAX); drive(math.hypot(gx - pose['x'], gy - pose['y']))
turn_to(gyaw, WMAX)
print('go_to_pose: goal x=%.4f y=%.4f yaw=%.2f  odom_end x=%.4f y=%.4f yaw=%.2f' % (
    gx, gy, math.degrees(gyaw), pose['x'], pose['y'], math.degrees(pose['yaw'])))
rio.close()
