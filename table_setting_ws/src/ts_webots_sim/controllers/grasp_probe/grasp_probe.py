"""Supervisor probe for the grasp tests: logs LIMO, chopstick and tool-point poses to a CSV.

Reads the scene. Optional (only when TRIAL_XY is set): at start it moves the chopstick holder
(DEF HOLDER) and the chopstick (DEF CHOP) to the given x,y (world frame) and resets their physics.
Output file: $GRASP_LOG (default /tmp/grasp_probe.csv).
Columns: t, limo x y z, chop x y z, chop_tilt_deg, tool x y z (world, NaN if the arm is not found), chop_yaw_deg
(chop_yaw_deg = heading of the stick's long axis in the world xy plane, meaningful when it lies down)
"""
import math
import os

from controller import Supervisor

TOOL = (0.09193, -0.0016, 0.0)   # end_effector_link in the link5 frame (OMX-F URDF)

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
chop = sup.getFromDef('CHOP')
holder = sup.getFromDef('HOLDER')
link5 = None
try:
    arm = limo.getField('armSlot').getMFNode(0)
    link5 = arm.getFromProtoDef('LINK5')
except Exception:
    link5 = None

trial = os.environ.get('TRIAL_XY')
if trial and chop and holder:
    tx, ty = map(float, trial.split(','))
    hz = holder.getField('translation').getSFVec3f()[2]
    cz = chop.getField('translation').getSFVec3f()[2]
    holder.getField('translation').setSFVec3f([tx, ty, hz])
    chop.getField('translation').setSFVec3f([tx, ty, cz])
    chop.getField('rotation').setSFRotation([0, 0, 1, 0])
    holder.resetPhysics()
    chop.resetPhysics()

path = os.environ.get('GRASP_LOG', '/tmp/grasp_probe.csv')
f = open(path, 'w')
f.write('t,limo_x,limo_y,limo_z,chop_x,chop_y,chop_z,chop_tilt_deg,tool_x,tool_y,tool_z,chop_yaw_deg\n')
k = 0
while sup.step(dt) != -1:
    k += 1
    if k % 5:          # every 5 steps (50 ms at 10 ms)
        continue
    nan3 = [float('nan')] * 3
    lp = limo.getPosition() if limo else nan3
    cp = chop.getPosition() if chop else nan3
    tilt = yaw = float('nan')
    if chop:
        m = chop.getOrientation()          # 3x3 row-major; local z axis = column 2
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, m[8]))))
        yaw = math.degrees(math.atan2(m[5], m[2]))   # long axis heading (sign is arbitrary: a stick has two ends)
    tp = nan3
    if link5:
        p, m = link5.getPosition(), link5.getOrientation()
        tp = [p[i] + m[3 * i] * TOOL[0] + m[3 * i + 1] * TOOL[1] + m[3 * i + 2] * TOOL[2] for i in range(3)]
    f.write('%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.4f,%.4f,%.4f,%.1f\n' % (sup.getTime(), *lp, *cp, tilt, *tp, yaw))
    f.flush()
