#!/usr/bin/env python3
"""PPO (Stable-Baselines3). usage: train.py [--task reach|cup] [--steps N] [--envs N] [--no-torque] [--out DIR]"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import torch  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from ts_rl.caps_ppo import CapsPPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback  # noqa: E402
from stable_baselines3.common.env_util import make_vec_env  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize  # noqa: E402

from ts_rl.cup_env import CupLiftEnv  # noqa: E402
from ts_rl.reach_env import ReachEnv  # noqa: E402
from ts_rl.residual_env import ResidualCupEnv  # noqa: E402



class Ckpt(BaseCallback):
    """Save model + obs normalisation every `every` steps (for the success-vs-steps curve)."""
    def __init__(self, out, every):
        super().__init__()
        self.out, self.every, self.next = out, every, every

    def _on_step(self):
        if self.num_timesteps >= self.next:
            d = os.path.join(self.out, 'ckpt', '%08d' % self.num_timesteps)
            os.makedirs(d, exist_ok=True)
            self.model.save(os.path.join(d, 'model'))
            self.model.get_env().save(os.path.join(d, 'vecnorm.pkl'))
            self.next += self.every
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task', choices=['reach', 'cup', 'residual'], default='reach')
    ap.add_argument('--steps', type=int, default=10_000_000)
    ap.add_argument('--envs', type=int, default=32)
    ap.add_argument('--no-torque', action='store_true')
    ap.add_argument('--dr', action='store_true', help='randomise the servo stiffness per episode')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--ckpt', type=int, default=1_000_000)
    ap.add_argument('--ent', type=float, default=0.0)
    ap.add_argument('--cup-version', type=int, default=3)
    ap.add_argument('--cup-x', type=float, nargs=2, default=None, help='cup x range (m), default 0.18 0.26')
    ap.add_argument('--cup-y', type=float, nargs=2, default=None, help='cup y range (m), default -0.08 0.08')
    ap.add_argument('--shake', type=float, default=0.0, help='cup: random base acceleration (m/s^2) after lifting, training only')
    ap.add_argument('--pyramid', type=float, default=0.0, help='cup: chance of a demo-pyramid episode (pick the top cup)')
    ap.add_argument('--est-sigma', type=float, default=0.015, help='residual: cup position estimate error sigma (m)')
    ap.add_argument('--fast', action='store_true', help='cup: end at the BT handoff with the hold value (earlier = better)')
    ap.add_argument('--dq', type=float, default=0.05, help='cup: max joint change per step (rad)')
    ap.add_argument('--kmax', type=float, default=10.0, help='cup: servo stiffness randomisation 1..kmax (with --dr)')
    ap.add_argument('--torsion-dr', action='store_true', help='cup: torsional friction x U(0,1) per episode')
    ap.add_argument('--grip-z', type=float, default=0.0, help='cup: reward for pinching at the centre-of-mass height')
    ap.add_argument('--smooth', type=float, default=0.0, help='cup: weight of the action-change penalty')
    ap.add_argument('--caps-t', type=float, default=0.0, help='CAPS temporal smoothness weight (Mysore et al. ICRA 2021)')
    ap.add_argument('--caps-s', type=float, default=0.0, help='CAPS spatial smoothness weight')
    ap.add_argument('--caps-sigma', type=float, default=0.05, help='CAPS spatial noise (normalised obs units)')
    ap.add_argument('--init', default=None, help='fine-tune from a checkpoint dir (model.zip + vecnorm.pkl)')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'runs', 'reach'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    torch.set_num_threads(2)
    venv = make_vec_env({'reach': ReachEnv, 'cup': CupLiftEnv, 'residual': ResidualCupEnv}[a.task], n_envs=a.envs, seed=a.seed, vec_env_cls=SubprocVecEnv,
        env_kwargs=dict(torque_penalty=not a.no_torque, dr=a.dr, **({'version': a.cup_version, 'shake': a.shake, 'pyramid': a.pyramid, 'smooth': a.smooth, 'fast': a.fast, 'dq': a.dq, 'kmax': a.kmax, 'torsion_dr': a.torsion_dr, 'grip_z': a.grip_z, **({'x_range': tuple(a.cup_x)} if a.cup_x else {}), **({'y_range': tuple(a.cup_y)} if a.cup_y else {}),
                                                                         **({'est_sigma': a.est_sigma} if a.task == 'residual' else {})} if a.task != 'reach' else {})))
    Algo = CapsPPO if (a.caps_t > 0 or a.caps_s > 0) else PPO
    if a.init:
        venv = VecNormalize.load(os.path.join(a.init, 'vecnorm.pkl'), venv)
        venv.training = True
        model = Algo.load(os.path.join(a.init, 'model'), env=venv, device=a.device, ent_coef=a.ent,
                         tensorboard_log=os.path.join(a.out, 'tb'))
    else:
        venv = VecNormalize(venv, norm_obs=True, norm_reward=True, gamma=0.99)
        model = Algo('MlpPolicy', venv, n_steps=256, batch_size=2048, n_epochs=10, learning_rate=3e-4, gamma=0.99,
                    gae_lambda=0.95, clip_range=0.2, ent_coef=a.ent, vf_coef=0.5, max_grad_norm=0.5,
                    policy_kwargs=dict(net_arch=dict(pi=[256, 256], vf=[256, 256]), log_std_init=-0.5),
                    tensorboard_log=os.path.join(a.out, 'tb'), seed=a.seed, device=a.device, verbose=0)
    if Algo is CapsPPO:
        model.caps_t, model.caps_s, model.caps_sigma = a.caps_t, a.caps_s, a.caps_sigma
    t0 = time.time()
    model.learn(total_timesteps=a.steps, progress_bar=False, callback=Ckpt(a.out, a.ckpt))
    dt = time.time() - t0
    model.save(os.path.join(a.out, 'model'))
    venv.save(os.path.join(a.out, 'vecnorm.pkl'))
    json.dump({'init': a.init, 'task': a.task, 'steps': a.steps, 'envs': a.envs, 'torque_penalty': not a.no_torque, 'ent_coef': a.ent, 'dr': a.dr, 'cup_version': a.cup_version, 'cup_x': a.cup_x, 'shake': a.shake, 'pyramid': a.pyramid, 'smooth': a.smooth, 'fast': a.fast, 'dq': a.dq, 'kmax': a.kmax, 'torsion_dr': a.torsion_dr, 'grip_z': a.grip_z, 'est_sigma': a.est_sigma if a.task == 'residual' else None, 'caps': [a.caps_t, a.caps_s, a.caps_sigma], 'cup_y': a.cup_y, 'seed': a.seed,
               'device': a.device, 'train_seconds': dt}, open(os.path.join(a.out, 'train_info.json'), 'w'), indent=1)
    print('done %.1f s -> %s' % (dt, a.out))


if __name__ == '__main__':
    main()
