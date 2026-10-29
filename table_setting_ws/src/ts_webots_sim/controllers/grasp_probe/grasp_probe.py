"""Supervisor probe for the grasp test: logs LIMO and chopstick poses to a CSV.

Only reads the scene (no forces, no edits). Output file: $GRASP_LOG
(default /tmp/grasp_probe.csv). Columns: sim_time, limo x y z, chop x y z, chop_tilt_deg
"""
import math
import os

from controller import Supervisor

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
chop = sup.getFromDef('CHOP')
path = os.environ.get('GRASP_LOG', '/tmp/grasp_probe.csv')
f = open(path, 'w')
f.write('t,limo_x,limo_y,limo_z,chop_x,chop_y,chop_z,chop_tilt_deg\n')
k = 0
while sup.step(dt) != -1:
    k += 1
    if k % 5:          # every 5 steps (50 ms at 10 ms)
        continue
    lp = limo.getPosition() if limo else [float('nan')] * 3
    cp = chop.getPosition() if chop else [float('nan')] * 3
    tilt = float('nan')
    if chop:
        m = chop.getOrientation()          # 3x3 row-major; local z axis = column 2
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, m[8]))))
    f.write('%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f\n' % (sup.getTime(), *lp, *cp, tilt))
    f.flush()
