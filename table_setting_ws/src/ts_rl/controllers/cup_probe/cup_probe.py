"""Supervisor for the cup-policy check in the paper-cup demo world (worlds/limo_omx_cup_demo.wbt).

At start it shifts the holder and the cups by DX (default -0.6 m) so they sit where they are at the demo's pick spot
(LIMO parked at x 0.6), without driving. CUP_MODE:
  lower2 / lower3 : keep only the bottom cup CUP2 (0.185 m left of joint1) or CUP3 (0.256 m), the other cups go to the floor
                    far away -> one cup on the holder top (11.4 cm), the same height as in training
  top             : keep the pyramid, target = the top cup CUP1 (the real demo task, 9 cm higher than in training)
Every step (10 ms) it publishes /rl_cup/state (Float64MultiArray, LIMO base frame):
  [t, cup centre xyz, cup up axis xyz, tool point xyz, cup spot xyz, LIMO world xyz,
   wrist camera position xyz, wrist camera rotation (3x3, row-major, camera x = optical axis, y left, z up)]
  (cup centre = rim plane centre + 4.6 cm along the cup axis; the wrist camera pose is the true one = perfect FK)
and logs the same to $CUP_LOG (CSV) for the result."""
import math
import os

import rclpy
from controller import Supervisor
from std_msgs.msg import Empty, Float64MultiArray

TOOL = (0.09193, -0.0016, 0.0)
# wrist_camera mount in LINK5 (protos/OmxFArm.proto): translation, then rotation about y by 0.6435 rad (36.9 deg down)
CAM_T, CAM_PITCH = (0.0491, -0.0003, 0.0361), 0.6435
HALF = 0.046
sup = Supervisor()
dt = int(sup.getBasicTimeStep())
mode = os.environ.get('CUP_MODE', 'lower2')
dx = float(os.environ.get('DX', '-0.6'))
dy = float(os.environ.get('DY', '0'))       # extra shift toward the LIMO (= parking the LIMO closer), e.g. -0.056
limo = sup.getFromDef('LIMO')
link5 = limo.getField('armSlot').getMFNode(0).getFromProtoDef('LINK5')
cups = {k: sup.getFromDef(k) for k in ('CUP1', 'CUP2', 'CUP3')}
target = {'lower2': 'CUP2', 'lower3': 'CUP3', 'top': 'CUP1'}[mode]
holder = sup.getFromDef('HOLDER')
table = sup.getFromDef('TABLE')
# the small table moves by DX too (the demo picks at park_x 0.6, then drives place_dx 0.5 to the table), not by DY.
# Cup spot on the table = table centre + (-0.115, +0.0835) (cups.py plan CUP_SPOT_DX/DY), top 0.114 m above its origin.
tt = table.getField('translation').getSFVec3f()
table.getField('translation').setSFVec3f([tt[0] + dx, tt[1], tt[2]])
table.resetPhysics()
SPOT, TABLE_TOP = (-0.115, 0.0835), 0.114
for node in [holder] + list(cups.values()):
    t = node.getField('translation').getSFVec3f()
    node.getField('translation').setSFVec3f([t[0] + dx, t[1] + dy, t[2]])
    node.resetPhysics()
if mode != 'top':
    for i, (k, node) in enumerate(cups.items()):
        if k != target:
            node.getField('translation').setSFVec3f([2.0, 1.0 + 0.3 * i, 0.0])
            node.resetPhysics()
cup = cups[target]
home_t = cup.getField('translation').getSFVec3f()
home_r = cup.getField('rotation').getSFRotation()
rclpy.init()
ros = rclpy.create_node('cup_probe')


def put_back(_msg):
    # /rl_cup/reset (LOOP=1 replay): the target cup goes back on the holder where it started
    cup.getField('translation').setSFVec3f(home_t)
    cup.getField('rotation').setSFRotation(home_r)
    cup.resetPhysics()


ros.create_subscription(Empty, '/rl_cup/reset', put_back, 10)
pub = ros.create_publisher(Float64MultiArray, '/rl_cup/state', 10)
f = open(os.environ.get('CUP_LOG', '/tmp/cup_probe.csv'), 'w')
f.write('t,cx,cy,cz,ux,uy,uz,tx,ty,tz,tilt_deg,mode\n')


def to_base(p, lp, lm):
    d = [p[i] - lp[i] for i in range(3)]
    return [sum(lm[3 * i + j] * d[i] for i in range(3)) for j in range(3)]


# REC_DIR: save the recording camera every REC_EVERY steps as JPG (no window; scripts/check_webots_cup.sh makes the mp4)
rec_dir, rec_every = os.environ.get('REC_DIR'), int(os.environ.get('REC_EVERY', '4'))
cam, k = None, 0
if rec_dir:
    os.makedirs(rec_dir, exist_ok=True)
    cam = sup.getDevice('rec_cam')
    cam.enable(dt * rec_every)

while sup.step(dt) != -1:
    if cam and k % rec_every == 0:
        cam.saveImage(os.path.join(rec_dir, 'f%06d.jpg' % (k // rec_every)), 90)
    k += 1
    lp, lm = limo.getPosition(), limo.getOrientation()
    p, m = link5.getPosition(), link5.getOrientation()
    tool = [p[i] + m[3 * i] * TOOL[0] + m[3 * i + 1] * TOOL[1] + m[3 * i + 2] * TOOL[2] for i in range(3)]
    cp, cm = cup.getPosition(), cup.getOrientation()
    up_w = [cm[2], cm[5], cm[8]]                       # cup local z (rim -> base) in the world
    centre = [cp[i] + HALF * up_w[i] for i in range(3)]
    c, t = to_base(centre, lp, lm), to_base(tool, lp, lm)
    u = [sum(lm[3 * i + j] * up_w[i] for i in range(3)) for j in range(3)]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_w[2]))))
    msg = Float64MultiArray()
    tp = table.getPosition()
    spot = to_base([tp[0] + SPOT[0], tp[1] + SPOT[1], tp[2] + TABLE_TOP], lp, lm)
    cam_w = [p[i] + sum(m[3 * i + j] * CAM_T[j] for j in range(3)) for i in range(3)]
    cy_, sy_ = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    ry = [[cy_, 0, sy_], [0, 1, 0], [-sy_, 0, cy_]]
    rw = [[sum(m[3 * i + k] * ry[k][j] for k in range(3)) for j in range(3)] for i in range(3)]   # camera axes in world
    cam_b = to_base(cam_w, lp, lm)
    rb = [[sum(lm[3 * k + i] * rw[k][j] for k in range(3)) for j in range(3)] for i in range(3)]  # in the base frame
    msg.data = [sup.getTime(), *c, *u, *t, *spot, *lp, *cam_b, *[v for row in rb for v in row]]
    # (spot = cup spot on the table: x, y, table-top z, base frame)
    pub.publish(msg)
    rclpy.spin_once(ros, timeout_sec=0)
    f.write('%.3f,%s,%.2f,%s\n' % (sup.getTime(), ','.join('%.5f' % v for v in c + u + t), tilt, mode))
    f.flush()
