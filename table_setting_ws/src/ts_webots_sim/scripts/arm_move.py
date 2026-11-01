#!/usr/bin/env python3
"""Move the OMX-F arm (joint1..5) to one pose and wait. Sim or real: scripts/robot_io.py (ROBOT_MODE, DRY_RUN).

usage: arm_move.py "[q1, q2, q3, q4, q5]" [T_seconds]
Refuses poses outside the real joint limits (omx_ik.check_limits). Replaces the old
`ros2 topic pub -r 2 -t 3 /arm_controller/joint_trajectory ...; sleep T` in the check scripts.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_io import RobotIO  # noqa: E402

q = [float(v) for v in sys.argv[1].strip('[] ').replace(',', ' ').split()]
t = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
rio = RobotIO('arm_move', odom=False)
try:
    rio.arm(q, t)
except ValueError as e:
    rio.log('REFUSED: %s' % e)
    sys.exit(2)
finally:
    rio.close()
