#!/usr/bin/env python3
"""Analytic IK / FK for the OMX-F arm mounted on the Webots LIMO (ts_webots_sim).

Frame: LIMO base (body origin, = the LimoOmx PROTO translation), x forward, y left, z up.
Geometry from the OMX-F URDF (open_manipulator_description, omx_f) + the mount in protos/LimoOmx.proto:
  arm mount      (mount_x, mount_y, mount_z) from config/environment.yaml (D1, D2, D3; sim default 0, 0, 0.06)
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
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import env_config  # noqa: E402

_D = env_config.derived()
MOUNT_Z = _D['mount_z']          # config D1 - LIMO body origin height (sim 0.06, an estimate)
# joint1 axis in the base frame (x) and its z offset from the mount: config D2 (sim -0.01125 = URDF offset)
J1 = (_D['joint1_x'], env_config.JOINT1_FROM_MOUNT[1])
J1_Y = _D['joint1_y']            # config D3 (sim 0)
J2_Z = 0.0635
A = (0.0415, 0.11315)           # joint2 -> joint3 in link2 frame (x, z)
L2 = 0.162                      # joint3 -> joint4
TOOL = 0.0287 + 0.09193         # joint4 -> tool point along the gripper
TOOL_Y = -0.0016
SHOULDER_Z = MOUNT_Z + J1[1] + J2_Z

# Joint position limits of the real OMX-F follower (rad, 2026-10-30).
# Source: ROBOTIS open_manipulator (jazzy) open_manipulator_description/ros2_control/omx_f.ros2_control.xacro,
# Dynamixel "Min/Max Position Limit" registers, converted with the dynamixel_hardware_interface model files
# (xl430_w250.model / xl330_m288.model: rad = tick * 0.0015339807878856412 - pi).
#   joint2 ID12: 830..3129 -> -1.8684..1.6582      joint3 ID13: 1024..3140 -> -1.5708..1.6751
#   joint4 ID14 / joint5 ID15: 0..4095 -> -3.1416..3.1401 (full turn)
#   joint1 ID11: Operating Mode 4 (extended position) -> no register limit. ASSUMPTION: +-pi (cables).
# The MoveIt joint_limits.yaml of omx_f has no position limits. Assumes the motor zero equals the URDF zero
# (no Homing Offset in the xacro, state_following_offset 0.0).
# 11-02 our follower: see docs/setup/limo_omx_teleop.md "11-02" (ID12 min 950, ID14 homing +860 and 860..3040).
LIMITS = {
    'joint1': (-2.6047, 2.6047),   # 11-02: ID11 switched to position mode 3, limits 353..3743 (cable wound in extended mode)
    'joint2': (-1.6843, 1.6582),   # 11-02: min register 830 -> 950 (shoulder overload when folded back)
    'joint3': (-1.5708, 1.6751),
    'joint4': (-1.8224, 1.5217),   # 11-02: wrist ID14 Homing Offset +860, limits 860..3040 (mechanical end ~ -1.94 / +1.65)
    'joint5': (-3.1416, 3.1401),
}


def check_limits(q):
    for name, v in zip(('joint1', 'joint2', 'joint3', 'joint4', 'joint5'), q):
        lo, hi = LIMITS[name]
        if not lo <= v <= hi:
            raise ValueError('joint limit: %s=%.4f outside [%.4f, %.4f] (out of reach for the real arm)' % (name, v, lo, hi))
    return q
def q1_of(x, y):
    """Heading of a base-frame point seen from the joint1 axis."""
    return math.atan2(y - J1_Y, x - J1[0])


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
    y = J1_Y + r * math.sin(q1) + TOOL_Y * math.cos(yaw)
    return x, y, SHOULDER_Z + z


def ik(x, y, z, yaw=0.0, pitch=math.pi / 2):
    # remove the tool y offset (it points along the finger yaw, independent of q1), then aim joint1
    px = x - J1[0] + TOOL_Y * math.sin(yaw)
    py = y - J1_Y - TOOL_Y * math.cos(yaw)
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
    q5 = q1 - yaw
    q5 = math.atan2(math.sin(q5), math.cos(q5))   # same wrist roll, wrapped into the motor's +-pi range
    return check_limits([q1, q2, q3, q4, q5])


def ik_q5(x, y, z, q5, pitch):
    """IK with the wrist roll fixed to q5 (no wrapping), any pitch. Used by the side grasp (q5 = 0) and the
    lay-down after rolling the held stick over (q5 near -pi). The tool y offset follows the finger yaw q1 - q5,
    exact for q5 = 0 or +-pi at any pitch (the offset stays horizontal)."""
    q1 = q1_of(x, y)
    for _ in range(3):
        q = ik(x, y, z, yaw=q1 - q5, pitch=pitch)
        q1 = q[0]
    q[4] = q5
    return check_limits(q)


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
