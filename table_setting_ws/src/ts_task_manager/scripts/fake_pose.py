#!/usr/bin/env python3
"""시험용 고정 자세: /ts/localizer/map_to_odom (원점) 과 /odometry/filtered (FAKE_POSE="x:y:yaw도") 를 10 Hz 로 낸다 (test_stage.py)."""
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

x, y, yd = (float(v) for v in os.environ.get('FAKE_POSE', '0:0:0').split(':'))
rclpy.init()
n = rclpy.create_node('fake_pose')
po = n.create_publisher(Odometry, '/odometry/filtered', 10)
pm = n.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)


def tick():
    o = Odometry()
    o.header.frame_id = 'odom'
    o.pose.pose.position.x, o.pose.pose.position.y = x, y
    o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(math.radians(yd) / 2), math.cos(math.radians(yd) / 2)
    po.publish(o)
    m = PoseStamped()
    m.header.frame_id, m.pose.orientation.w = 'map', 1.0
    pm.publish(m)


n.create_timer(0.1, tick)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
