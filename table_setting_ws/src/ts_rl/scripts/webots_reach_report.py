#!/usr/bin/env python3
"""Compare Webots (probe ground truth) with MuJoCo for the same goals. usage: webots_reach_report.py RUN_DIR [ik]
Writes RUN_DIR/webots/compare.csv and prints a summary (json)."""
import csv
import json
import math
import os
import sys

run = sys.argv[1]
IK = len(sys.argv) > 2 and sys.argv[2] == 'ik'
W = os.path.join(run, 'webots_ik' if IK else 'webots')
probe = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(os.path.join(W, 'probe.csv')))]
runner = list(csv.DictReader(open(os.path.join(W, 'runner.csv'))))
mj = {int(r['i']): r for r in csv.DictReader(open(os.path.join(run, 'eval_goals.csv')))}


def at(t):
    return min(probe, key=lambda r: abs(r['t'] - t))


rows = []
for r in runner:
    i = int(r['i'])
    g = [float(r['gx']), float(r['gy']), float(r['gz'])]
    p = at(float(r['t_meas']))
    wt = [p['tool_x'], p['tool_y'], p['tool_z']]
    fk = [float(r['fk_x']), float(r['fk_y']), float(r['fk_z'])]
    e = math.dist(wt, g)
    rows.append({'i': i, 'webots_err_mm': round(e * 1e3, 2), 'webots_fk_err_mm': round(math.dist(fk, g) * 1e3, 2),
                 'probe_vs_fk_mm': round(math.dist(wt, fk) * 1e3, 2), 'mujoco_err_mm': float(mj[i]['ik_err_mm' if IK else 'rl_err_mm']),
                 'q_diff_max_rad': (round(max(abs(float(r['q%d' % j]) - float(mj[i]['rl_q%d' % j])) for j in range(1, 5)), 4)
                                    if not IK and 'rl_q1' in mj[i] else None),
                 'refused': 1 - int(r['ok']),
                 'limo_xy_drift_mm': round(math.hypot(p['limo_x'], p['limo_y']) * 1e3, 2)})
with open(os.path.join(W, 'compare.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
n = len(rows)
mean = lambda k: sum(r[k] for r in rows) / n  # noqa: E731
s = {'n': n, 'webots_success_1cm': sum(r['webots_err_mm'] < 10 for r in rows) / n,
     'webots_success_2cm': sum(r['webots_err_mm'] < 20 for r in rows) / n,
     'webots_err_mean_mm': mean('webots_err_mm'), 'webots_err_max_mm': max(r['webots_err_mm'] for r in rows),
     'mujoco_err_mean_mm_same_goals': mean('mujoco_err_mm'),
     'mujoco_success_1cm_same_goals': sum(r['mujoco_err_mm'] < 10 for r in rows) / n,
     'diff_mean_mm': mean('webots_err_mm') - mean('mujoco_err_mm'),
     'probe_vs_fk_mean_mm': mean('probe_vs_fk_mm'), 'refused': sum(r['refused'] for r in rows)}
json.dump(s, open(os.path.join(W, 'summary.json'), 'w'), indent=1)
for r in rows:
    print(r)
print(json.dumps(s, indent=1))
