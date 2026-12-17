#!/usr/bin/env python3
"""Watch a run while it trains: MuJoCo window, reloads the newest checkpoint every episode (deterministic actions).
usage: watch.py RUN_DIR [--task reach|cup]"""
import argparse
import glob
import os
import pickle
import sys
import time

import mujoco
import mujoco.viewer
from stable_baselines3 import PPO

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl.cup_env import CupLiftEnv  # noqa: E402
from ts_rl.reach_env import ReachEnv  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('run')
ap.add_argument('--task', choices=['reach', 'cup'], default='reach')
a = ap.parse_args()
env = ReachEnv() if a.task == 'reach' else CupLiftEnv()


def latest():
    c = sorted(glob.glob(os.path.join(a.run, 'ckpt', '*')))
    return c[-1] if c else None


with mujoco.viewer.launch_passive(env.m, env.d) as v:
    ep = 0
    while v.is_running():
        ck = latest()
        if ck is None:
            print('waiting for the first checkpoint ...')
            time.sleep(10)
            continue
        model = PPO.load(os.path.join(ck, 'model.zip'), device='cpu')
        vn = pickle.load(open(os.path.join(ck, 'vecnorm.pkl'), 'rb'))
        obs, _ = env.reset(seed=ep)
        ep += 1
        done, info = False, {}
        while not done and v.is_running():
            act, _ = model.predict(vn.normalize_obs(obs), deterministic=True)
            obs, _, te, tr, info = env.step(act)
            done = te or tr
            v.sync()
            time.sleep(0.05)
        msg = 'dist %.1f mm' % (info.get('dist', 0) * 1e3) if a.task == 'reach' else \
            'dz %.1f cm success %s' % (info.get('dz', 0) * 100, info.get('is_success'))
        print('ckpt %s steps, episode %d: %s' % (os.path.basename(ck), ep, msg), flush=True)
