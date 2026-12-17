"""MuJoCo model of the OMX-F on the LIMO (same frame as scripts/omx_ik.py: LIMO base, x forward, y left, z up).

Kinematics, masses and inertias: OMX-F URDF (open_manipulator_description/urdf/omx_f/omx_f_arm.urdf.xacro).
Colliders: the simple shapes of protos/OmxFArm.proto (Webots), LIMO body = its box 0.13 x 0.12 x 0.10.
Motors: position servos with the Webots maxTorque (joint1-3 1.5 Nm, joint4-5 / grippers 0.52 Nm).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_SCRIPTS = os.path.abspath(os.path.join(HERE, '..', '..', 'ts_webots_sim', 'scripts'))
sys.path.insert(0, SIM_SCRIPTS)
import omx_ik  # noqa: E402

LIMITS = [omx_ik.LIMITS['joint%d' % i] for i in range(1, 6)]
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
KP = 40.0          # servo stiffness (Nm/rad); with maxTorque it gives a slightly soft, Dynamixel-like servo
# paper cup collision shape (report 4-8):
#   box  = 12-sided ring of thin boxes + base disc (default; all trained policies so far)
#   mesh = one solid convex 48-sided frustum (2.7x faster on GPU, 1.5x on CPU)
#   sdf  = one hollow curved shell (signed distance field; 6x slower on GPU, kept only to reproduce the test)
CUP_SHAPE = os.environ.get('TS_CUP_SHAPE', 'box')
CUP_R_RIM, CUP_R_BASE, CUP_HEIGHT = 0.035, 0.0265, 0.092


def _inertial(pos, mass, diag):
    return '<inertial pos="%s" mass="%g" diaginertia="%s"/>' % (pos, mass, diag)


def _cup_mesh(shape, n=48, t=0.0012):
    """Vertices (and faces for the shell) of the cup, mouth down, cup frame z = -0.046 (rim) .. +0.046 (base)."""
    import numpy as np
    z0, z1 = -CUP_HEIGHT / 2, CUP_HEIGHT / 2
    a = 2 * np.pi * np.arange(n) / n
    ring = lambda r, z: np.stack([r * np.cos(a), r * np.sin(a), np.full(n, z)], 1)
    if shape == 'mesh':        # MuJoCo uses the convex hull -> a solid frustum
        return np.concatenate([ring(CUP_R_RIM, z0), ring(CUP_R_BASE, z1)]), None
    # sdf: closed shell = outer wall, inner wall (t thick), rim ring, base disc (t thick)
    dr = t / np.cos(np.arctan2(CUP_R_RIM - CUP_R_BASE, CUP_HEIGHT))
    zi = z1 - t
    rin = lambda z: CUP_R_RIM + (CUP_R_BASE - CUP_R_RIM) * (z - z0) / CUP_HEIGHT - dr
    V = np.concatenate([ring(CUP_R_RIM, z0), ring(CUP_R_BASE, z1), ring(rin(z0), z0), ring(rin(zi), zi), [[0, 0, z1], [0, 0, zi]]])
    O0, O1, I0, I1, CT, CI = 0, n, 2 * n, 3 * n, 4 * n, 4 * n + 1
    F, want = [], []
    for i in range(n):
        j = (i + 1) % n
        rad = np.array([np.cos(a[i] + np.pi / n), np.sin(a[i] + np.pi / n), 0])
        for p, q, r, w, d in ((O0, O0, O1, O1, rad), (I0, I0, I1, I1, -rad), (O0, O0, I0, I0, np.array([0, 0, -1]))):
            F += [[p + i, q + j, r + j], [p + i, r + j, w + i]]
            want += [d, d]
        F += [[CT, O1 + i, O1 + j], [CI, I1 + i, I1 + j]]
        want += [np.array([0, 0, 1]), np.array([0, 0, -1])]
    F = np.array(F)
    for k, f in enumerate(F):  # every face normal points out of the solid
        if np.cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]]) @ want[k] < 0:
            F[k] = f[[0, 2, 1]]
    return V, F


def mjcf(cup=False, mount_z=None, cup_shape=None):
    shape = cup_shape or CUP_SHAPE
    assert shape in ('box', 'mesh', 'sdf'), shape
    mz = omx_ik.MOUNT_Z if mount_z is None else mount_z
    lo = LIMITS
    cup_xml = ''
    if cup:
        # paper cup, mouth down (as in the demo pyramid): frustum approximated by a 12-sided ring of boxes + top disc
        # height 9.2 cm, rim (bottom when inverted) 7 cm, base (top when inverted) 5.3 cm, 5 g
        import math
        n, rm = 12, (0.035 + 0.0265) / 2
        tilt = math.atan2(0.035 - 0.0265, 0.092)    # wall leans in: radius 3.5 cm at the rim (down) -> 2.65 cm at the base (up)
        walls = []
        for i in range(n):
            a = 2 * math.pi * i / n
            walls.append('<geom type="box" size="0.0085 0.0465 0.0006" pos="%.4f %.4f 0" xyaxes="%.4f %.4f 0 %.4f %.4f %.4f" '
                         'mass="0.00033" class="cupg"/>' % (rm * math.cos(a), rm * math.sin(a), -math.sin(a), math.cos(a),
                                                          -math.sin(tilt) * math.cos(a), -math.sin(tilt) * math.sin(a), math.cos(tilt)))
        geoms = '\n      '.join(walls) + '\n      <geom type="cylinder" size="0.0265 0.0006" pos="0 0 0.046" mass="0.001" class="cupg"/>'
        if shape != 'box':     # one geom; same mass, centre of mass and inertia as the box cup
            geoms = ('<inertial pos="0 0 0.0093" mass="0.005" diaginertia="6.624e-6 6.624e-6 4.209e-6"/>\n      '
                     '<geom type="%s" mesh="cupshell" class="cupg"/>' % shape)
        body = lambda name, x: '''
    <body name="%s" pos="%.3f 0 0.1">
      <freejoint name="%s"/>
      %s
      <site name="%s_c" pos="0 0 0" size="0.003"/>
    </body>''' % (name, x, name, geoms, name)
        # cup = the one to pick; cupA / cupB = the two bottom cups of the demo pyramid (parked far away when unused)
        cup_xml = body('cup', 0.25) + body('cupA', 1.0) + body('cupB', 1.2) + '''
    <body name="stand" pos="0.25 0 0.0">
      <geom name="stand" type="box" size="0.08 0.08 0.004" pos="0 0 -0.004" rgba=".6 .5 .4 1"/>
    </body>'''
    asset = ''
    if cup and shape != 'box':
        V, F = _cup_mesh(shape)
        face = '' if F is None else ' face="%s"' % ' '.join(str(int(x)) for x in F.ravel())
        asset = '<asset><mesh name="cupshell" vertex="%s"%s/></asset>' % (' '.join('%.6f' % x for x in V.ravel()), face)
    return f'''<mujoco model="limo_omx">
  {asset}
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <joint damping="0.05" armature="0.005"/>
    <geom contype="1" conaffinity="1" condim="3" friction="1 0.01 0.001" rgba=".7 .7 .7 1"/>
    <position kp="{KP}" kv="0.5"/>
    <default class="cupg"><geom rgba=".95 .95 .9 1" condim="4" friction="1.0 0.02 0.001" solref="0.004 1"/></default>
    <default class="pad"><geom rgba=".2 .2 .2 1" condim="4" friction="1.2 0.02 0.001" solref="0.004 1"/></default>
  </default>
  <worldbody>
    <light pos="0 0 1.5"/>
    <geom name="limo_body" type="box" size="0.065 0.06 0.05" pos="0 0 0" rgba=".3 .3 .35 1"/>
    <geom name="floor" type="plane" size="1 1 0.01" pos="0 0 -0.145" rgba=".9 .9 .9 1"/>
    <site name="goal" pos="0.2 0 0.2" size="0.008" rgba="0 1 0 .6" type="sphere"/>
    <body name="link0" pos="0 0 {mz}">
      <inertial pos="-0.0144 -0.0031 0.0193" mass="0.2239" diaginertia="3.6e-4 3.6e-4 3.6e-4"/>
      <body name="link1" pos="-0.01125 0 0.034">
        <joint name="joint1" axis="0 0 1" range="{lo[0][0]} {lo[0][1]}"/>
        <inertial pos="0 0.0006 0.0474" mass="0.06599" diaginertia="2.17e-5 2.0e-5 1.5e-5"/>
        <geom name="g_link1" type="box" size="0.0175 0.025 0.035" pos="0 0 0.035"/>
        <body name="link2" pos="0 0 0.0635">
          <joint name="joint2" axis="0 1 0" range="{lo[1][0]} {lo[1][1]}"/>
          <inertial pos="0.0181 0.0003 0.0990" mass="0.08722" diaginertia="1.03e-4 1.0e-4 2.0e-5"/>
          <geom name="g_link2" type="capsule" size="0.014 0.045" pos="0.02075 0 0.05658" euler="0 0.3515 0"/>
          <body name="link3" pos="0.0415 0 0.11315">
            <joint name="joint3" axis="0 1 0" range="{lo[2][0]} {lo[2][1]}"/>
            <inertial pos="0.0874 0.0004 -0.0036" mass="0.08376" diaginertia="1.5e-5 1.0e-4 1.0e-4"/>
            <geom name="g_link3" type="capsule" size="0.013 0.06" pos="0.081 0 0" euler="0 1.5708 0"/>
            <body name="link4" pos="0.162 0 0">
              <joint name="joint4" axis="0 1 0" range="{lo[3][0]} {lo[3][1]}"/>
              <inertial pos="0.0232 0.0001 0.0060" mass="0.02998" diaginertia="5.1e-6 1.0e-5 1.0e-5"/>
              <geom name="g_link4" type="box" size="0.015 0.0175 0.015" pos="0.0145 0 0"/>
              <body name="link5" pos="0.0287 0 0">
                <joint name="joint5" axis="1 0 0" range="{lo[4][0]} {lo[4][1]}"/>
                <inertial pos="0.0281 0 0.0135" mass="0.04381" diaginertia="2.4e-5 2.3e-5 7.2e-6"/>
                <geom name="g_link5" type="box" size="0.017 0.017 0.013" pos="0.017 0 0"/>
                <site name="tool" pos="0.09193 -0.0016 0" size="0.004" rgba="1 0 0 1"/>
                <body name="link6" pos="0.0295 0.0075 0">
                  <joint name="gripper_joint_1" axis="0 0 1" range="-0.2 1.0"/>
                  <inertial pos="0.0162 0.0013 0.0003" mass="0.01209" diaginertia="2.7e-6 6.9e-6 4.7e-6"/>
                  <geom name="pad1" class="pad" type="box" size="0.006 0.003 0.009" pos="0.059 -0.006 0"/>
                </body>
                <body name="link7" pos="0.0295 -0.0108 0">
                  <joint name="gripper_joint_2" axis="0 0 1" range="-1.0 0.2"/>
                  <inertial pos="0.0162 0.0013 0.0003" mass="0.01209" diaginertia="2.7e-6 6.9e-6 4.7e-6"/>
                  <geom name="pad2" class="pad" type="box" size="0.006 0.003 0.009" pos="0.059 0.006 0"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>{cup_xml}
  </worldbody>
  <contact>
    <exclude body1="world" body2="link1"/>
    <exclude body1="link1" body2="link2"/>
    <exclude body1="link2" body2="link3"/>
    <exclude body1="link3" body2="link4"/>
    <exclude body1="link4" body2="link5"/>
    <exclude body1="link5" body2="link6"/>
    <exclude body1="link5" body2="link7"/>
    <exclude body1="link6" body2="link7"/>
  </contact>
  <actuator>
    <position name="a1" joint="joint1" ctrlrange="{lo[0][0]} {lo[0][1]}" forcerange="-1.5 1.5"/>
    <position name="a2" joint="joint2" ctrlrange="{lo[1][0]} {lo[1][1]}" forcerange="-1.5 1.5"/>
    <position name="a3" joint="joint3" ctrlrange="{lo[2][0]} {lo[2][1]}" forcerange="-1.5 1.5"/>
    <position name="a4" joint="joint4" ctrlrange="{lo[3][0]} {lo[3][1]}" forcerange="-0.52 0.52" kp="15"/>
    <position name="a5" joint="joint5" ctrlrange="{lo[4][0]} {lo[4][1]}" forcerange="-0.52 0.52" kp="5"/>
    <position name="g1" joint="gripper_joint_1" ctrlrange="-0.2 1.0" forcerange="-0.52 0.52" kp="2" kv="0.02"/>
    <position name="g2" joint="gripper_joint_2" ctrlrange="-1.0 0.2" forcerange="-0.52 0.52" kp="2" kv="0.02"/>
  </actuator>
</mujoco>'''


def load(cup=False, cup_shape=None):
    import mujoco
    return mujoco.MjModel.from_xml_string(mjcf(cup=cup, cup_shape=cup_shape))
