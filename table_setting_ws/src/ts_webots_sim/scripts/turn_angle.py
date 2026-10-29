#!/usr/bin/env python3
"""Turn the sim LIMO in place by a relative angle using the /diffdrive_controller/odom heading (no Nav2).

usage: turn_angle.py <angle_deg> [max_rate_rad_s]
Ramps the turn rate up and down gently (a held chopstick must not slip) and prints the odom pose.
The LIMO is a four-wheel skid-steer base: turning in place slips, so the odom heading can differ from the
real heading; check_ik_pick_place.sh compares it with the supervisor probe (limo_yaw_deg).
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

target = math.radians(float(sys.argv[1]))
wmax = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
ACC = 0.3             # rad/s^2
rclpy.init()
node = rclpy.create_node('turn_angle')
pub = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
pose = {}


def on_odom(m):
    q = m.pose.pose.orientation
    pose.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


node.create_subscription(Odometry, '/diffdrive_controller/odom', on_odom, 10)
t_end = time.time() + 10
while 'yaw' not in pose and time.time() < t_end:
    rclpy.spin_once(node, timeout_sec=0.1)
if 'yaw' not in pose:
    print('turn: no odom'); sys.exit(1)
yaw0 = pose['yaw']
dt = 0.05
LAG = 0.25            # s: odom + controller delay (measured: a 0.3 rad/s turn overshot ~5 deg without it)


def turned():
    return math.atan2(math.sin(pose['yaw'] - yaw0), math.cos(pose['yaw'] - yaw0))


def run(goal, wlim):
    """Turn until the odom heading change reaches goal (rad), stopping early by the predicted lag."""
    sign = 1.0 if goal - turned() >= 0 else -1.0
    w = 0.0
    deadline = time.time() + abs(goal - turned()) / max(wlim, 1e-3) * 3 + 10
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.0)
        remaining = sign * (goal - turned())
        if remaining <= max(math.radians(0.3), w * LAG):
            break
        w_stop = math.sqrt(max(0.0, 2 * ACC * remaining))
        w = min(wlim, w + ACC * dt, max(w_stop, 0.03))
        msg = TwistStamped()
        msg.twist.angular.z = sign * w
        pub.publish(msg)
        time.sleep(dt)
    for _ in range(10):
        pub.publish(TwistStamped())
        time.sleep(dt)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)


if abs(target) > 1e-4:
    run(target, wmax)
    for _ in range(3):                      # slow corrections if the heading is still off by > 0.5 deg
        if abs(target - turned()) <= math.radians(0.5):
            break
        run(target, 0.06)
print('turn: target=%+.2f deg  odom_turned=%+.2f deg  odom_end x=%.4f y=%.4f yaw=%.2f' % (
    math.degrees(target), math.degrees(turned()), pose['x'], pose['y'], math.degrees(pose['yaw'])))
node.destroy_node()
rclpy.shutdown()
