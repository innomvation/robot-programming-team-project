#!/usr/bin/env python3
"""Lay-down placement poses for a vertically held chopstick (ts_webots_sim, OMX-F on LIMO).

The stick is grasped standing (gripper pointing down, stick along the gripper axis): the tool point
is GRIP_TO_BOTTOM above the bottom end and STICK_LEN - GRIP_TO_BOTTOM below the top end. Turning the
gripper to pitch 0 (pointing outward, horizontal) lays the stick along the arm's radial direction:
bottom end ahead of the tool point, so the stick centre is CENTER_AHEAD = GRIP_TO_BOTTOM - L/2 ahead.
With q5 = 0 the fingers close horizontally (across the stick), so the finger pads hang only 9 mm
below the stick axis (pad 18 mm tall) and do not touch the table before the stick does.

usage: lay_place.py CX CY ZTOOL HX HY HZ
  CX CY  wanted stick centre on the table (base frame)
  ZTOOL  tool-point height at release (base frame)
  HX HY HZ  carry tool point (base frame, gripper vertical) to tilt from
prints: q1_deg tool_x tool_y and the poses, one per line "NAME [q..]", in execution order:
        TILT60 TILT30 TILT0 (turn the held stick horizontal at the carry height while moving over the
        release point), DOWN1..n (lower in DOWN_STEP steps, gripper horizontal), PRE, PLACE;
        after opening: UP, RAISE1..n (back up to the carry height, still horizontal).
        or "ERROR <reason>" (exit 1)
"""
import math
import sys
sys.path.insert(0, __file__.rsplit('/', 1)[0])
import omx_ik as k

import os
STICK_LEN = 0.21
# tool point -> stick bottom while held. 0.1567 = old grasp (5.3 cm below the top end); the near-top grasp
# (2026-10-31, check_two_seats.sh, tool 2.5 cm below the top end) uses 0.185 via the GRIP_TO_BOTTOM environment.
GRIP_TO_BOTTOM = float(os.environ.get('GRIP_TO_BOTTOM', 0.1567))
CENTER_AHEAD = GRIP_TO_BOTTOM - STICK_LEN / 2      # 0.0517 m (old grasp), 0.080 m (near-top grasp)
PRE_DZ = 0.04
UP_DZ = 0.04
DOWN_STEP = 0.03                                    # Cartesian steps keep the IK branch continuous


def poses(cx, cy, ztool, hx, hy, hz, center_ahead=None):
    ca = CENTER_AHEAD if center_ahead is None else center_ahead
    q1 = math.atan2(cy, cx - k.J1[0])                 # radial direction of the stick centre
    tx, ty = cx - ca * math.cos(q1), cy - ca * math.sin(q1)
    out = []
    # tilt at the carry height, moving the tool from the carry point to above the release point
    for name, frac, pitch in (('TILT60', 1 / 3, math.radians(60)), ('TILT30', 2 / 3, math.radians(30)), ('TILT0', 1.0, 0.0)):
        x, y = hx + (tx - hx) * frac, hy + (ty - hy) * frac
        yaw = math.atan2(y, x - k.J1[0])             # q5 = 0: fingers close horizontally across the stick
        out.append((name, k.ik(x, y, hz, yaw=yaw, pitch=pitch)))
    zs, z = [], hz - DOWN_STEP
    while z > ztool + PRE_DZ + 1e-9:
        zs.append(z)
        z -= DOWN_STEP
    for i, z in enumerate(zs):
        out.append(('DOWN%d' % (i + 1), k.ik(tx, ty, z, yaw=q1, pitch=0.0)))
    for name, z in (('PRE', ztool + PRE_DZ), ('PLACE', ztool), ('UP', ztool + UP_DZ)):
        out.append((name, k.ik(tx, ty, z, yaw=q1, pitch=0.0)))
    for i, z in enumerate(list(reversed(zs)) + [hz]):
        out.append(('RAISE%d' % (i + 1), k.ik(tx, ty, z, yaw=q1, pitch=0.0)))
    return q1, tx, ty, out


if __name__ == '__main__':
    try:
        v = list(map(float, sys.argv[1:7]))
        q1, tx, ty, ps = poses(*v)
    except Exception as e:  # out of reach, bad args
        print('ERROR', e)
        sys.exit(1)
    print('Q1_DEG %.2f TOOL %.4f %.4f' % (math.degrees(q1), tx, ty))
    for n, q in ps:
        print(n, '[' + ', '.join('%.4f' % a for a in q) + ']')
