#!/usr/bin/env python3
"""Analytic IK / FK for the OMX-F arm mounted on the Webots LIMO (ts_webots_sim).

Frame: LIMO base (body origin, = the LimoOmx PROTO translation), x forward, y left, z up.
Geometry from the OMX-F URDF (open_manipulator_description, omx_f) + the mount in protos/LimoOmx.proto:
  arm mount      (0, 0, 0.06)            # LimoOmx armSlot (height is still an estimate)
  joint1 (yaw)   +(-0.01125, 0, 0.034)
  joint2 (pitch) +(0, 0, 0.0635)
  joint3 (pitch) +(0.0415, 0, 0.11315)
  joint4 (pitch) +(0.162, 0, 0)
  joint5 (roll)  +(0.0287, 0, 0)
  tool point     +(0.09193, -0.0016, 0)  # end_effector_link (between the fingertips)
Pitch joints rotate about +y, so a positive angle tips the link downwards.
IK keeps the gripper pointing straight down (pitch = pi/2, i.e. q2+q3+q4 = pi/2). With the gripper
vertical, joint5 (roll) turns the fingers about the vertical axis, so q5 = q1 - yaw keeps the finger
closing direction at a fixed yaw in the base frame (yaw = object yaw; 0 = fingers close along base y).
Without this the fingers squeeze a square stick at an angle and it slips (run 2, trials 3-5).

usage: omx_ik.py X Y Z [YAW]    -> prints "[q1, q2, q3, q4, q5]" for the tool point (base frame)
       omx_ik.py --selftest
"""
import math
import sys

MOUNT_Z = 0.06
J1 = (-0.01125, 0.034)          # x, z offset of joint1 from the mount
J2_Z = 0.0635
A = (0.0415, 0.11315)           # joint2 -> joint3 in link2 frame (x, z)
L2 = 0.162                      # joint3 -> joint4
TOOL = 0.0287 + 0.09193         # joint4 -> tool point along the gripper
TOOL_Y = -0.0016
SHOULDER_Z = MOUNT_Z + J1[1] + J2_Z
L1 = math.hypot(*A)
BETA = math.atan2(A[0], A[1])


def fk(q):
    """Tool point in the base frame. The small tool y offset is rotated by the finger yaw q1 - q5,
    which is exact when the gripper is vertical (q2+q3+q4 = pi/2) and a <=1.6 mm approximation otherwise."""
    q1, q2, q3, q4, q5 = q
    q23, q234 = q2 + q3, q2 + q3 + q4
    r = (A[0] * math.cos(q2) + A[1] * math.sin(q2)) + L2 * math.cos(q23) + TOOL * math.cos(q234)
    z = (-A[0] * math.sin(q2) + A[1] * math.cos(q2)) - L2 * math.sin(q23) - TOOL * math.sin(q234)
    yaw = q1 - q5
    x = J1[0] + r * math.cos(q1) - TOOL_Y * math.sin(yaw)
    y = r * math.sin(q1) + TOOL_Y * math.cos(yaw)
    return x, y, SHOULDER_Z + z


def ik(x, y, z, yaw=0.0, pitch=math.pi / 2):
    # remove the tool y offset (it points along the finger yaw, independent of q1), then aim joint1
    px = x - J1[0] + TOOL_Y * math.sin(yaw)
    py = y - TOOL_Y * math.cos(yaw)
    r = math.hypot(px, py)
    if r < 1e-6:
        raise ValueError('target on the joint1 axis')
    q1 = math.atan2(py, px)
    zr = z - SHOULDER_Z
    rw, zw = r - TOOL * math.cos(pitch), zr + TOOL * math.sin(pitch)   # joint4 position
    d2 = rw * rw + zw * zw
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1.0 <= c <= 1.0:
        raise ValueError('out of reach (d=%.3f m)' % math.sqrt(d2))
    s = math.sqrt(1 - c * c)                  # elbow-up branch (matches the hand-tuned poses)
    rel = math.atan2(s, c)                     # b - a
    gamma = math.atan2(rw, zw)                 # angle of the wrist point from vertical
    a = gamma - math.atan2(L2 * math.sin(rel), L1 + L2 * math.cos(rel))
    b = a + rel
    q2 = a - BETA
    q3 = (b - math.pi / 2) - q2
    q4 = pitch - (q2 + q3)
    return [q1, q2, q3, q4, q1 - yaw]


def _selftest():
    ok = True
    for name, q in (('GRASP', [0.0, 0.665, -0.123, 1.028, 0.0]), ('LIFT', [0.0, 0.414, -0.183, 1.339, 0.0])):
        p = fk(q)
        qi = ik(*p, yaw=q[0] - q[4])
        e = max(abs(a - b) for a, b in zip(fk(qi), p))
        print('%-5s q=%s  fk=(%.4f, %.4f, %.4f)  ik=%s  roundtrip_err=%.2e m' % (
            name, q, *p, '[' + ', '.join('%.3f' % v for v in qi) + ']', e))
        ok &= e < 1e-6
    return ok


if __name__ == '__main__':
    if sys.argv[1:] == ['--selftest']:
        sys.exit(0 if _selftest() else 1)
    v = list(map(float, sys.argv[1:5]))
    q = ik(*v[:3], yaw=v[3] if len(v) > 3 else 0.0)
    print('[' + ', '.join('%.4f' % v for v in q) + ']')
