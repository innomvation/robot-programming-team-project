#!/usr/bin/env python3
"""Evaluate an SB3 cup checkpoint in GpuCupEnv (thousands of episodes at once, deterministic actions).

usage: eval_gpu.py CKPT [--n 4096] [--pyramid 1] [--k 1] [--torsion 1]
  --k: fixed servo stiffness scale for all worlds (as eval_cup.py --k); --k 0 = random 1..30 as in training
  --torsion: fixed torsional friction scale; -1 = random U(0, 1) as in training
Counts one episode per world (the first one), so n episodes in one 150-step run.
"""
import argparse
import json
import os
import pickle
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import numpy as np  # noqa: E402
import torch  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402

from ts_rl.gpu_cup_env import GpuCupEnv  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('ckpt')
ap.add_argument('--n', type=int, default=4096)
ap.add_argument('--pyramid', type=float, default=1.0)
ap.add_argument('--k', type=float, default=1.0)
ap.add_argument('--torsion', type=float, default=1.0)
ap.add_argument('--bank', type=int, default=8192)
ap.add_argument('--seed', type=int, default=123)
ap.add_argument('--cam', type=float, nargs=3, default=None, metavar=('BIAS', 'NOISE', 'HIDE'),
                help='camera-like cup estimate (gpu_cup_env.py), e.g. 0.01 0.003 0.06; frame every 2 steps, 2 steps old')
a = ap.parse_args()

env = GpuCupEnv(a.n, pyramid=a.pyramid, dr=a.k == 0, kmax=30.0, torsion_dr=a.torsion < 0, bank=a.bank, seed=a.seed, desync=False,
                **({'cam': True, 'cam_bias': a.cam[0], 'cam_noise': a.cam[1], 'cam_hide': a.cam[2]} if a.cam else {}))
if a.k > 0:
    env.gain[:, :7, 0] = env.kp0 * a.k
    env.bias[:, :7, 1] = -env.kp0 * a.k
    env.bias[:, :7, 2] = env.kv0 * np.sqrt(a.k)
if a.torsion >= 0:
    env.fric[:, :, 1] = env.tors0 * a.torsion
model = PPO.load(os.path.join(a.ckpt, 'model.zip'), device='cuda')
vn = pickle.load(open(os.path.join(a.ckpt, 'vecnorm.pkl'), 'rb'))
mean = torch.as_tensor(vn.obs_rms.mean, dtype=torch.float32, device='cuda')
std = torch.sqrt(torch.as_tensor(vn.obs_rms.var, dtype=torch.float32, device='cuda') + 1e-8)
first = torch.ones(a.n, dtype=torch.bool, device='cuda')        # still in its first episode
succ = torch.zeros(a.n, dtype=torch.bool, device='cuda')
tipped = torch.zeros_like(succ)
bottom = torch.zeros_like(succ)
pyr = env.pyr.clone()
with torch.no_grad():
    for t in range(env.ep_len):
        act = model.policy._predict(((env.obs - mean) / std).clamp(-10, 10), deterministic=True)
        _, _, term, trunc, info = env.step(act)
        d = info['done'] & first
        succ |= d & info['success']
        tipped |= d & term & (info['tilt'] > 30)
        bottom |= d & term & ~(info['tilt'] > 30) & ~info['success']
        first &= ~info['done']
out = {'ckpt': a.ckpt, 'cam': a.cam, 'n': a.n, 'k': a.k, 'torsion': a.torsion, 'pyramid_frac': float(pyr.float().mean()),
       'success': float(succ.float().mean()), 'success_pyramid': float(succ[pyr].float().mean()) if pyr.any() else None,
       'tipped_over': int(tipped.sum()), 'ended_bottom_cup_moved': int(bottom.sum())}
print(json.dumps(out))
