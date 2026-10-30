#!/usr/bin/env python3
"""Drive the sim LIMO straight for a fixed distance using /diffdrive_controller/odom (no Nav2).

usage: drive_distance.py <distance_m> [max_speed_m_s]
Ramps the speed up and down gently (a held chopstick must not slip) and prints the odom distance.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

target = float(sys.argv[1])
vmax = float(sys.argv[2]) if len(sys.argv) > 2 else 0.05
ACC = 0.05            # m/s^2, gentle ramp
rclpy.init()
node = rclpy.create_node('drive_distance')
pub = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
pose = {}
node.create_subscription(Odometry, '/diffdrive_controller/odom',
                         lambda m: pose.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y), 10)
t_end = time.time() + 10
while 'x' not in pose and time.time() < t_end:
    rclpy.spin_once(node, timeout_sec=0.1)
if 'x' not in pose:
    print('drive: no odom'); sys.exit(1)
x0, y0 = pose['x'], pose['y']
sign = 1.0 if target >= 0 else -1.0
dist = 0.0
v = 0.0
dt = 0.05
deadline = time.time() + abs(target) / max(vmax, 1e-3) * 3 + 10
while time.time() < deadline:
    rclpy.spin_once(node, timeout_sec=0.0)
    dist = math.hypot(pose['x'] - x0, pose['y'] - y0)
    remaining = abs(target) - dist
    if remaining <= 0.002:
        break
    v_stop = math.sqrt(max(0.0, 2 * ACC * remaining))   # speed that still allows a gentle stop
    v = min(vmax, v + ACC * dt, max(v_stop, 0.01))
    msg = TwistStamped()
    msg.twist.linear.x = sign * v
    pub.publish(msg)
    time.sleep(dt)
for _ in range(10):
    pub.publish(TwistStamped())
    time.sleep(dt)
for _ in range(20):
    rclpy.spin_once(node, timeout_sec=0.05)
dist = math.hypot(pose['x'] - x0, pose['y'] - y0)
print('drive: target=%+.3f m  odom_distance=%.4f m  odom_end x=%.4f y=%.4f' % (target, dist, pose['x'], pose['y']))
node.destroy_node()
rclpy.shutdown()
