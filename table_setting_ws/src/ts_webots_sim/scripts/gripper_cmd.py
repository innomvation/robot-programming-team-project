#!/usr/bin/env python3
"""Open / close the OMX-F gripper (gripper_joint_1, rad, + = open), then wait 1 s. Sim or real: scripts/robot_io.py.

usage: gripper_cmd.py G1 [G2]     (G2 only for the sim forward controller, default -G1)
Replaces the old `ros2 topic pub -r 5 -t 5 /gripper_controller/commands ...; sleep 1`.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_io import RobotIO  # noqa: E402

g1 = float(sys.argv[1])
g2 = float(sys.argv[2]) if len(sys.argv) > 2 else None
rio = RobotIO('gripper_cmd', odom=False)
try:
    rio.gripper(g1, g2)
    if not rio.dry:
        time.sleep(1.0)
except ValueError as e:
    rio.log('REFUSED: %s' % e)
    sys.exit(2)
finally:
    rio.close()
