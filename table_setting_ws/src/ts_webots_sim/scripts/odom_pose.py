#!/usr/bin/env python3
"""Print the current odom pose as "x y yaw_deg" (one message, rclpy; topic from scripts/robot_io.py, ROBOT_MODE).

`ros2 topic echo --once` sometimes prints "A message was lost!!!" lines into the YAML, so this reads it directly.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_io import RobotIO  # noqa: E402

rio = RobotIO('odom_pose')
pose = rio.pose
if not rio.wait_odom():
    print('nan nan nan'); sys.exit(1)
print('%.4f %.4f %.3f' % (pose['x'], pose['y'], math.degrees(pose['yaw'])))
rio.close()
