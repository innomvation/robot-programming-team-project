#!/usr/bin/env python3
"""Why does a Reach policy behave differently in Webots? Replay it in MuJoCo with different servo models on the same goals.
  mujoco  : the training servo (kp 40, torque limits, gravity sag and lag)
  ideal   : joints follow the command exactly (q = command, velocity = finite difference), like the Webots servo
  stiff   : MuJoCo physics with 10x stiffer servos
usage: servo_test.py POLICY_NPZ [N] -> mean / max final error (mm) and success within 1 cm per servo model"""
import os
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl.np_policy import NpPolicy  # noqa: E402
from ts_rl.reach_env import DQ, EP_LEN, HI, LO, ReachEnv, sample_goal  # noqa: E402

pol = NpPolicy(sys.argv[1])
n = int(sys.argv[2]) if len(sys.argv) > 2 else 50
rng = np.random.default_rng(12345)
goals = [sample_goal(rng) for _ in range(n)]


def run(mode):
    env = ReachEnv(init_noise=0.0)
    if mode == 'stiff':
        env.m.actuator_gainprm[:5, 0] *= 10
        env.m.actuator_biasprm[:5, 1] *= 10
    errs = []
    for i, g in enumerate(goals):
        obs, _ = env.reset(seed=i, options={'goal': g})
        prev = env.d.qpos[:4].copy()
        for _ in range(EP_LEN):
            a = pol(obs)
            if mode == 'ideal':
                cmd = np.clip(env.cmd[:4] + DQ * a, LO[:4], HI[:4])
                env.cmd[:4] = cmd
                env.d.qpos[:4] = cmd
                env.d.qvel[:] = 0
                mujoco.mj_forward(env.m, env.d)
                obs = np.concatenate([cmd, 0.1 * (cmd - prev) / 0.05, g]).astype(np.float32)
                prev = cmd.copy()
            else:
                obs, _, _, _, _ = env.step(a)
        errs.append(np.linalg.norm(env.tool_pos() - g))
    e = np.array(errs) * 1e3
    return '%-7s mean %6.1f mm  max %6.1f mm  within 1 cm %3.0f%%' % (mode, e.mean(), e.max(), 100 * np.mean(e < 10))


for m in ('mujoco', 'stiff', 'ideal'):
    print(run(m), flush=True)
