#!/usr/bin/env python3
"""Evaluate a cup-lift checkpoint (deterministic) on fixed cup positions. usage: eval_cup.py CKPT_DIR [--n 50]
--residual: ResidualCupEnv; CKPT_DIR "ik" = action 0 = the hand-made IK grasp alone (the baseline).
Prints success rate (>= 3 cm for 1 s), best lift, how often both pads touched the cup, closest tool distance."""
import argparse
import json
import os
import pickle
import sys

import numpy as np
from stable_baselines3 import PPO

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl.cup_env import CupLiftEnv  # noqa: E402
from ts_rl.residual_env import ResidualCupEnv  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('ckpt')
ap.add_argument('--n', type=int, default=50)
ap.add_argument('--x', type=float, nargs=2, default=None, help='cup x range for the test')
ap.add_argument('--shake', type=float, default=0.0, help='random base acceleration after lifting (m/s^2), 250-step episodes')
ap.add_argument('--pyramid', type=int, default=0, help='1 = demo pyramid, pick the top cup')
ap.add_argument('--residual', action='store_true', help='residual env (IK grasp + RL correction)')
ap.add_argument('--est-sigma', type=float, default=0.015, help='residual: cup estimate error sigma (m)')
ap.add_argument('--fast', action='store_true', help='end at the BT handoff (as trained with --fast)')
ap.add_argument('--dq', type=float, default=0.05)
ap.add_argument('--k', type=float, default=1.0, help='fixed servo stiffness scale (arm + gripper), 1 = nominal')
a = ap.parse_args()
ik = a.ckpt == 'ik'
if not ik:
    model = PPO.load(os.path.join(a.ckpt, 'model.zip'), device='cpu')
    vn = pickle.load(open(os.path.join(a.ckpt, 'vecnorm.pkl'), 'rb'))
env = (ResidualCupEnv if a.residual else CupLiftEnv)(**({'est_sigma': a.est_sigma} if a.residual else {}), shake=a.shake, pyramid=float(a.pyramid), fast=a.fast, dq=a.dq, **({'x_range': tuple(a.x)} if a.x else {}))
env.m.actuator_gainprm[:7, 0] = env.kp0 * a.k
env.m.actuator_biasprm[:7, 1] = -env.kp0 * a.k
env.m.actuator_biasprm[:7, 2] = env.kv0 * np.sqrt(a.k)
t_end, bot_bad, jerk, held_end, succ, dzmax, both, dmin, tilted, gmin, tl, t3 = [], [], [], [], [], [], [], [], [], [], [], []
for i in range(a.n):
    obs, _ = env.reset(seed=10_000 + i)
    done, best, nb, dm, gm, tmax, first, jk, ap = False, 0.0, 0, 1.0, 1.0, 0.0, None, 0.0, np.zeros(5)
    while not done:
        act = np.zeros(5) if ik else model.predict(vn.normalize_obs(obs), deterministic=True)[0]
        obs, _, te, tr, info = env.step(act)
        jk, ap = jk + float(np.sum((np.clip(act, -1, 1) - ap) ** 2)), np.clip(act, -1, 1)
        done = te or tr
        best, nb, dm, gm = max(best, info['dz']), nb + info['both'], min(dm, info['dist']), min(gm, env.g)
        if info['dz'] >= 0.03:
            tmax = max(tmax, info['tilt'])
            first = first if first is not None else env.t * 0.05
    t_end.append(env.t * 0.05 if info['is_success'] else None)
    bot_bad.append(info['bottom_disp'] > 0.02 or info['bottom_tilt'] > 20)
    jerk.append(jk / max(env.t, 1))
    held_end.append(info['dz'] >= 0.03 and info['tilt'] < 30)
    succ.append(info['is_success'])
    dzmax.append(best)
    both.append(nb)
    dmin.append(dm)
    tilted.append(te)
    gmin.append(gm)
    tl.append(tmax)
    t3.append(first)
out = {'ckpt': a.ckpt, 'fast': a.fast, 'dq': a.dq, 'time_to_handoff_s_mean': float(np.mean([t for t in t_end if t is not None])) if a.fast and any(t is not None for t in t_end) else None, 'residual': a.residual, 'est_sigma': a.est_sigma if a.residual else None, 'n': a.n, 'k': a.k, 'shake': a.shake, 'held_at_end': float(np.mean(held_end)), 'pyramid': a.pyramid, 'bottom_knocked': int(sum(bot_bad)), 'action_change_mean': float(np.mean(jerk)), 'x': a.x, 'success': float(np.mean(succ)), 'best_lift_cm_mean': float(np.mean(dzmax) * 100),
       'episodes_both_pads': int(sum(b > 0 for b in both)), 'both_pad_steps_mean': float(np.mean(both)),
       'closest_tool_to_grasp_mm_mean': float(np.mean(dmin) * 1e3), 'knocked_over': int(sum(tilted)),
       'min_gripper_cmd_mean': float(np.mean(gmin)),
       'max_tilt_while_lifted_deg_mean': float(np.mean(tl)), 'max_tilt_while_lifted_deg_max': float(np.max(tl)),
       'time_to_3cm_s_mean': float(np.mean([t for t in t3 if t is not None])) if any(t is not None for t in t3) else None}
print(json.dumps(out, indent=1))
