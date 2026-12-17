#!/usr/bin/env python3
"""Compare the PPO Reach policy (deterministic) with the IK baseline on the same 100 goals in MuJoCo.

IK baseline = omx_ik.ik with the first gripper pitch from 90 deg down that passes the real limits (the scripted demo
rule), commanded through the same servo and the same rate limit (DQ rad per 50 ms step), then held.
Both are measured at the end of the 5 s episode. Shoulder torque = joint2 actuator torque (Nm, max 1.5).
usage: eval_reach.py RUN_DIR [--n 100] [--seed 12345]  -> RUN_DIR/eval.json, eval_goals.csv
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl.np_policy import NpPolicy  # noqa: E402
from ts_rl.reach_env import DQ, EP_LEN, ReachEnv, ik_baseline, sample_goal  # noqa: E402


def run(env, goal, act, seed):
    obs, _ = env.reset(seed=seed, options={'goal': goal})
    d_hist, tau_hist, contacts, t2 = [], [], 0, None
    for k in range(EP_LEN):
        obs, _, _, _, info = env.step(act(obs, env))
        d_hist.append(info['dist'])
        tau_hist.append(info['tau2'])
        contacts += info['contacts'] > 0
        if t2 is None and info['dist'] < 0.02:
            t2 = (k + 1) * 0.05
    last = slice(-20, None)    # last 1 s
    return {'err': d_hist[-1], 'tau2_end': abs(tau_hist[-1]), 'tau2_hold_mean': float(np.mean(np.abs(tau_hist[last]))),
            'tau2_max': float(np.max(np.abs(tau_hist))), 'contact_steps': contacts, 't_2cm': t2,
            'q_end': env.d.qpos[:5].round(4).tolist()}


def summarize(rs):
    e = np.array([r['err'] for r in rs])
    t = [r['t_2cm'] for r in rs if r['t_2cm'] is not None]
    return {'n': len(rs), 'success_1cm': float(np.mean(e < 0.01)), 'success_2cm': float(np.mean(e < 0.02)),
            'err_mean_mm': float(e.mean() * 1e3), 'err_median_mm': float(np.median(e) * 1e3),
            'err_p90_mm': float(np.percentile(e, 90) * 1e3), 'err_max_mm': float(e.max() * 1e3),
            'tau2_hold_mean_Nm': float(np.mean([r['tau2_hold_mean'] for r in rs])),
            'tau2_max_mean_Nm': float(np.mean([r['tau2_max'] for r in rs])),
            'episodes_with_contact': int(sum(r['contact_steps'] > 0 for r in rs)),
            't_2cm_mean_s': float(np.mean(t)) if t else None}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--n', type=int, default=100)
    ap.add_argument('--seed', type=int, default=12345)
    a = ap.parse_args()
    pol = NpPolicy(os.path.join(a.run, 'policy_np.npz'))
    env = ReachEnv(init_noise=0.0)       # start exactly at HOME, like the Webots test
    rng = np.random.default_rng(a.seed)
    goals = [sample_goal(rng) for _ in range(a.n)]

    def rl(obs, env):
        return pol(obs)

    def ik_act(target):
        def f(obs, env):
            return np.clip((target[:4] - env.cmd[:4]) / DQ, -1, 1)
        return f

    res_rl, res_ik = [], []
    for i, g in enumerate(goals):
        res_rl.append(run(env, g, rl, i))
        q, pitch = ik_baseline(g)
        r = run(env, g, ik_act(q), i)
        r['pitch_deg'] = float(np.degrees(pitch))
        res_ik.append(r)
    out = {'rl': summarize(res_rl), 'ik': summarize(res_ik), 'seed': a.seed}
    json.dump(out, open(os.path.join(a.run, 'eval.json'), 'w'), indent=1)
    with open(os.path.join(a.run, 'eval_goals.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['i', 'gx', 'gy', 'gz', 'rl_err_mm', 'rl_tau2_hold', 'ik_err_mm', 'ik_tau2_hold', 'ik_pitch_deg',
                    'rl_q1', 'rl_q2', 'rl_q3', 'rl_q4'])
        for i, (g, r, k) in enumerate(zip(goals, res_rl, res_ik)):
            w.writerow([i, *np.round(g, 4), round(r['err'] * 1e3, 2), round(r['tau2_hold_mean'], 3),
                        round(k['err'] * 1e3, 2), round(k['tau2_hold_mean'], 3), k['pitch_deg'],
                        *r['q_end'][:4]])
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
