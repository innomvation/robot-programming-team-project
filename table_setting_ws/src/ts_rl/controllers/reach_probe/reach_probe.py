"""Supervisor probe for the RL reach test: logs sim time and the tool point (end_effector_link) in the LIMO base frame.
Output: $REACH_LOG (CSV: t, tool_x, tool_y, tool_z, limo_x, limo_y, limo_z, limo_yaw_deg), every 20 ms."""
import math
import os

from controller import Supervisor

TOOL = (0.09193, -0.0016, 0.0)   # end_effector_link in the link5 frame (OMX-F URDF), same as grasp_probe.py
sup = Supervisor()
dt = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
link5 = limo.getField('armSlot').getMFNode(0).getFromProtoDef('LINK5')
f = open(os.environ.get('REACH_LOG', '/tmp/reach_probe.csv'), 'w')
f.write('t,tool_x,tool_y,tool_z,limo_x,limo_y,limo_z,limo_yaw_deg\n')
k = 0
while sup.step(dt) != -1:
    k += 1
    if k % 2:
        continue
    p, m = link5.getPosition(), link5.getOrientation()
    w = [p[i] + m[3 * i] * TOOL[0] + m[3 * i + 1] * TOOL[1] + m[3 * i + 2] * TOOL[2] for i in range(3)]
    lp, lm = limo.getPosition(), limo.getOrientation()
    d = [w[i] - lp[i] for i in range(3)]
    b = [sum(lm[3 * i + j] * d[i] for i in range(3)) for j in range(3)]   # R^T d -> LIMO base frame
    f.write('%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f\n' % (sup.getTime(), *b, *lp, math.degrees(math.atan2(lm[3], lm[0]))))
    f.flush()
