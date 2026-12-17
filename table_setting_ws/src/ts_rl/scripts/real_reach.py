#!/usr/bin/env python3
"""Reach policy on the REAL OMX-F (plan step, run only together with the team lead). All commands go through
ts_webots_sim/scripts/robot_io.py (ROBOT_MODE=real, DRY_RUN=1 prints and sends nothing, 'yes' prompt, Ctrl+C stop).

Safety outside the policy (the policy only proposes a joint change):
  - deterministic numpy actor (= SB3 deterministic=True), one change <= DQ rad per step
  - every command: clip to the limits, then omx_ik.check_limits (robot_io.arm refuses anything outside)
  - real step period = 0.05 s x arm_time_scale (real 1.5 -> 0.075 s, joint speed <= 0.67 rad/s)
  - short runs: max 5 s of policy per goal, then back to HOME and rest REST_S s (shoulder ID12 overload when stretched)
  - goals: only "less stretched" ones (joint1 axis radius <= R_MAX, IK holding torque <= TAU_MAX in MuJoCo)
In DRY_RUN there are no joint states: the measured position is taken = the command (perfect tracking), so the printed
sequence is what the policy would send if the arm followed exactly.
usage: real_reach.py POLICY_NPZ GOALS_CSV OUT_CSV [N]
"""
import csv
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
SIM_SCRIPTS = os.path.abspath(os.path.join(HERE, '..', '..', 'ts_webots_sim', 'scripts'))
sys.path.insert(0, SIM_SCRIPTS)
import omx_ik  # noqa: E402
import robot_io  # noqa: E402
from ts_rl.np_policy import NpPolicy  # noqa: E402

DQ, PERIOD, N_STEPS = 0.05, 0.05, 100
HOME = [0.0, -1.0, 0.7, 0.9, 0.0]
R_MAX = float(os.environ.get('R_MAX', 0.22))
TAU_MAX = float(os.environ.get('TAU_MAX', 0.30))
REST_S = float(os.environ.get('REST_S', 5.0))
LO = np.array([omx_ik.LIMITS['joint%d' % i][0] for i in range(1, 6)])
HI = np.array([omx_ik.LIMITS['joint%d' % i][1] for i in range(1, 6)])
NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


def pick_goals(path, n):
    out = []
    for r in csv.DictReader(open(path)):
        g = np.array([float(r['gx']), float(r['gy']), float(r['gz'])])
        rad = math.hypot(g[0] - omx_ik.J1[0], g[1] - omx_ik.J1_Y)
        if rad <= R_MAX and float(r['ik_tau2_hold']) <= TAU_MAX:
            out.append((int(r['i']), g))
    return out[:n]


def main():
    pol = NpPolicy(sys.argv[1])
    goals = pick_goals(sys.argv[2], int(sys.argv[4]) if len(sys.argv) > 4 else 10)
    rio = robot_io.RobotIO('rl_reach_real', odom=False)
    s = rio.s
    period = PERIOD * float(s['arm_time_scale'])
    rio.log('mode %s, arm topic %s, step %.3f s, %d goals (R_MAX %.2f m, TAU_MAX %.2f Nm)' % (
        s['mode'], s['arm_topic'], period, len(goals), R_MAX, TAU_MAX))
    box = {}
    if not rio.dry:
        from sensor_msgs.msg import JointState
        rio.node.create_subscription(JointState, s.get('joint_states_topic', '/joint_states'),
                                     lambda m: box.update(q=dict(zip(m.name, m.position)), t=time.time()), 10)
    rows, q_prev, t_prev = [], None, None

    def measured(cmd):
        if rio.dry:
            return np.array(cmd)
        rio.rclpy.spin_once(rio.node, timeout_sec=0.0)
        if 'q' not in box or time.time() - box['t'] > 0.5:
            raise RuntimeError('no fresh /joint_states (stopping)')
        return np.array([box['q'][n] for n in NAMES])

    for gi, g in goals:
        rio.arm(HOME, 3.0)                              # slow move to the start pose (scaled by arm_time_scale)
        cmd = np.array(HOME)
        q_prev, t_prev = measured(cmd), time.time()
        nxt = time.time()
        for k in range(N_STEPS):
            while time.time() < nxt:
                time.sleep(0.002)
            nxt += period
            q = measured(cmd)
            now = time.time()
            qd = (q[:4] - q_prev[:4]) / max(now - t_prev, 1e-3) if not rio.dry else np.zeros(4)
            q_prev, t_prev = q, now
            a = pol(np.concatenate([q[:4], 0.1 * qd, g]))
            cmd[:4] = np.clip(cmd[:4] + DQ * a, LO[:4], HI[:4])
            if k % 20 == 0 or k == N_STEPS - 1:
                rio.log('goal %d step %3d cmd [%s]' % (gi, k, ', '.join('%.3f' % v for v in cmd)))
            omx_ik.check_limits(list(cmd))             # also in DRY_RUN; raises -> process stops (robot_io stops it)
            if not rio.dry:
                rio.arm(list(cmd), period, wait=False)
        time.sleep(0.5 if not rio.dry else 0.0)
        q = measured(cmd)
        fk = omx_ik.fk(list(q))
        rows.append([gi, *np.round(g, 4), *np.round(q, 4), *np.round(fk, 4), round(1e3 * float(np.linalg.norm(np.array(fk) - g)), 1)])
        rio.log('goal %d done: fk of measured joints -> err %.1f mm (measure the tool tip with a ruler too)' % (gi, rows[-1][-1]))
        rio.arm(HOME, 3.0)
        if not rio.dry:
            time.sleep(REST_S)                          # shoulder rest
    with open(sys.argv[3], 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['i', 'gx', 'gy', 'gz', 'q1', 'q2', 'q3', 'q4', 'q5', 'fk_x', 'fk_y', 'fk_z', 'fk_err_mm'])
        w.writerows(rows)
    rio.log('DONE %d goals -> %s' % (len(rows), sys.argv[3]))


if __name__ == '__main__':
    main()
