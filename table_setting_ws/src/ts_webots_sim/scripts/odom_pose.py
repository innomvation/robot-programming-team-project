#!/usr/bin/env python3
"""Print the current /diffdrive_controller/odom pose as "x y yaw_deg" (one message, rclpy).

`ros2 topic echo --once` sometimes prints "A message was lost!!!" lines into the YAML, so this reads it directly.
"""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node('odom_pose')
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
    print('nan nan nan'); sys.exit(1)
print('%.4f %.4f %.3f' % (pose['x'], pose['y'], math.degrees(pose['yaw'])))
node.destroy_node()
rclpy.shutdown()
