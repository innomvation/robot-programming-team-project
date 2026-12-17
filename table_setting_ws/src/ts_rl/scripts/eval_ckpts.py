#!/usr/bin/env python3
"""Success rate of every Reach checkpoint on the same 100 eval goals (RL only). usage: eval_ckpts.py RUN_DIR
-> RUN_DIR/ckpt_curve.csv (steps, success_1cm, success_2cm, err_mean_mm, tau2_hold_mean_Nm)"""
import csv
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from ts_rl.np_policy import NpPolicy  # noqa: E402
from ts_rl.reach_env import ReachEnv, sample_goal  # noqa: E402
from eval_reach import run, summarize  # noqa: E402

r = sys.argv[1]
rng = np.random.default_rng(12345)
goals = [sample_goal(rng) for _ in range(100)]
env = ReachEnv(init_noise=0.0)
rows = []
for c in sorted(os.listdir(os.path.join(r, 'ckpt'))):
    d = os.path.join(r, 'ckpt', c)
    if not os.path.exists(os.path.join(d, 'policy_np.npz')):
        subprocess.run([sys.executable, os.path.join(HERE, 'export_policy.py'), d], check=True, capture_output=True)
    pol = NpPolicy(os.path.join(d, 'policy_np.npz'))
    s = summarize([run(env, g, lambda o, e: pol(o), i) for i, g in enumerate(goals)])
    rows.append([int(c), s['success_1cm'], s['success_2cm'], round(s['err_mean_mm'], 2), round(s['tau2_hold_mean_Nm'], 3)])
    print(rows[-1], flush=True)
with open(os.path.join(r, 'ckpt_curve.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['steps', 'success_1cm', 'success_2cm', 'err_mean_mm', 'tau2_hold_mean_Nm'])
    w.writerows(rows)
