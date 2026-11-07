#!/usr/bin/env python3
"""PPO on the GPU for the paper-cup task: GpuCupEnv (MuJoCo Warp, thousands of worlds) + PPO in PyTorch.

Same algorithm as train.py (Stable-Baselines3 PPO + VecNormalize, optional CAPS), reimplemented so that the rollout
never leaves the GPU. The policy network IS an SB3 ActorCriticPolicy and checkpoints are saved in the SB3 format
(model.zip + vecnorm.pkl), so eval_cup.py, export_policy.py and the Webots scripts work on them unchanged.

What matches SB3: obs normalisation (running mean / var, clip 10) and reward scaling by the running std of the
discounted return (clip 10), truncated episodes bootstrapped with gamma * V(last obs), GAE(0.99, 0.95), clipped
surrogate 0.2, advantage normalised per minibatch, value MSE x 0.5, entropy coef, grad-norm clip 0.5, Adam.
CAPS (caps_ppo.py): spatial term on the minibatch, temporal term on random same-episode (s_t, s_t+1) pairs.
What differs (on purpose, for thousands of worlds): rollout length / minibatch size / epochs (defaults below).

usage: train_gpu.py --envs 4096 --steps 8000000 --init runs/cup_pyr_caps/ckpt/12000000 --out runs/cup_grip_gpu
"""
import argparse
import json
import os
import pickle
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import numpy as np  # noqa: E402
import torch  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize  # noqa: E402
from torch.utils.tensorboard import SummaryWriter  # noqa: E402

from ts_rl.cup_env import CupLiftEnv  # noqa: E402
from ts_rl.gpu_cup_env import GpuCupEnv  # noqa: E402


class RMS:
    """running mean / var (same update as SB3 RunningMeanStd), on the GPU"""
    def __init__(self, shape, dev):
        self.mean = torch.zeros(shape, dtype=torch.float64, device=dev)
        self.var = torch.ones(shape, dtype=torch.float64, device=dev)
        self.count = 1e-4

    def update(self, x):
        x = x.double()
        bm, bv, bc = x.mean(0), x.var(0, unbiased=False), x.shape[0]
        d, tot = bm - self.mean, self.count + bc
        self.mean = self.mean + d * bc / tot
        self.var = (self.var * self.count + bv * bc + d ** 2 * self.count * bc / tot) / tot
        self.count = tot

    def load(self, r):
        self.mean = torch.as_tensor(r.mean, dtype=torch.float64, device=self.mean.device)
        self.var = torch.as_tensor(r.var, dtype=torch.float64, device=self.mean.device)
        self.count = float(r.count)

    def to_sb3(self, r):
        r.mean, r.var, r.count = self.mean.cpu().numpy(), self.var.cpu().numpy(), self.count


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--envs', type=int, default=4096)
    ap.add_argument('--steps', type=int, default=8_000_000)
    ap.add_argument('--n-steps', type=int, default=32, help='rollout length per world')
    ap.add_argument('--minibatches', type=int, default=4)
    ap.add_argument('--epochs', type=int, default=5)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--ent', type=float, default=0.002)
    ap.add_argument('--gamma', type=float, default=0.99)
    ap.add_argument('--pyramid', type=float, default=0.7)
    ap.add_argument('--no-dr', action='store_true')
    ap.add_argument('--kmax', type=float, default=30.0)
    ap.add_argument('--no-torsion-dr', action='store_true')
    ap.add_argument('--grip-z', type=float, default=1.0)
    ap.add_argument('--smooth', type=float, default=0.0)
    ap.add_argument('--fast', action='store_true')
    ap.add_argument('--caps-t', type=float, default=0.2)
    ap.add_argument('--caps-s', type=float, default=0.1)
    ap.add_argument('--caps-sigma', type=float, default=0.05)
    ap.add_argument('--cam', action='store_true', help='policy sees a camera-like cup estimate (gpu_cup_env.py)')
    ap.add_argument('--cam-bias', type=float, default=0.01)
    ap.add_argument('--cam-noise', type=float, default=0.003)
    ap.add_argument('--cam-every', type=int, default=2)
    ap.add_argument('--cam-delay', type=int, default=2)
    ap.add_argument('--cam-hide', type=float, default=0.06)
    ap.add_argument('--bank', type=int, default=32768, help='CPU-settled start states')
    ap.add_argument('--init', default=None, help='fine-tune from an SB3 checkpoint dir (model.zip + vecnorm.pkl)')
    ap.add_argument('--ckpt', type=int, default=1_000_000)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    torch.manual_seed(a.seed)
    dev = torch.device('cuda')

    t_init = time.time()
    env = GpuCupEnv(a.envs, pyramid=a.pyramid, dr=not a.no_dr, kmax=a.kmax, torsion_dr=not a.no_torsion_dr,
                    grip_z=a.grip_z, smooth=a.smooth, fast=a.fast, bank=a.bank, seed=a.seed,
                    cam=a.cam, cam_bias=a.cam_bias, cam_noise=a.cam_noise, cam_every=a.cam_every, cam_delay=a.cam_delay, cam_hide=a.cam_hide)
    # SB3 objects only for the network, the optimiser and the saved format
    dummy = DummyVecEnv([lambda: CupLiftEnv()])
    vn = VecNormalize(dummy, norm_obs=True, norm_reward=True, gamma=a.gamma)
    if a.init:
        model = PPO.load(os.path.join(a.init, 'model.zip'), device=dev)
        old = pickle.load(open(os.path.join(a.init, 'vecnorm.pkl'), 'rb'))
    else:
        model = PPO('MlpPolicy', dummy, learning_rate=a.lr, policy_kwargs=dict(net_arch=dict(pi=[256, 256], vf=[256, 256]), log_std_init=-0.5),
                    seed=a.seed, device=dev)
        old = None
    pol = model.policy
    pol.set_training_mode(True)
    opt = pol.optimizer
    for g in opt.param_groups:
        g['lr'] = a.lr
    obs_rms, ret_rms = RMS((env.obs_dim,), dev), RMS((), dev)
    if old is not None:
        obs_rms.load(old.obs_rms)
        ret_rms.load(old.ret_rms)
    norm_o = lambda o: ((o.double() - obs_rms.mean) / torch.sqrt(obs_rms.var + 1e-8)).clamp(-10, 10).float()
    print('init %.1f s (start-state bank %d)' % (time.time() - t_init, a.bank), flush=True)

    N, T = a.envs, a.n_steps
    B_obs = torch.zeros(T, N, env.obs_dim, device=dev)
    B_act = torch.zeros(T, N, env.act_dim, device=dev)
    B_logp, B_val, B_rew, B_start = (torch.zeros(T, N, device=dev) for _ in range(4))
    ret = torch.zeros(N, device=dev)
    ep_start = torch.ones(N, device=dev)
    ep_ret, ep_len = torch.zeros(N, device=dev), torch.zeros(N, device=dev)
    tb = SummaryWriter(os.path.join(a.out, 'tb'))
    steps, it, next_ck = 0, 0, a.ckpt
    t0 = time.time()
    hist = []

    def save(d):
        os.makedirs(d, exist_ok=True)
        model.save(os.path.join(d, 'model'))
        obs_rms.to_sb3(vn.obs_rms)
        ret_rms.to_sb3(vn.ret_rms)
        vn.save(os.path.join(d, 'vecnorm.pkl'))

    while steps < a.steps:
        # ---- rollout ----
        done_succ, done_n, done_pyr_succ, done_pyr_n, done_ret = 0.0, 0.0, 0.0, 0.0, []
        with torch.no_grad():
            for t in range(T):
                o = env.obs
                obs_rms.update(o)
                on = norm_o(o)
                act, val, logp = pol(on)
                B_obs[t], B_act[t], B_val[t], B_logp[t], B_start[t] = on, act, val.flatten(), logp, ep_start
                o2, r, term, trunc, info = env.step(act)
                ep_ret += r
                ep_len += 1
                ret = ret * a.gamma + r
                ret_rms.update(ret[:, None])
                rn = (r / torch.sqrt(ret_rms.var.float() + 1e-8)).clamp(-10, 10)
                if trunc.any():   # SB3: bootstrap time-limit ends with gamma * V(last obs)
                    v_last = pol.predict_values(norm_o(info['final_obs'])).flatten()
                    rn = torch.where(trunc, rn + a.gamma * v_last, rn)
                B_rew[t] = rn
                done = info['done']
                ret = torch.where(done, 0.0, ret)
                ep_start = done.float()
                if done.any():
                    s = info['success'][done].float()
                    py = info['pyramid'][done]
                    done_succ += s.sum().item()
                    done_n += float(done.sum().item())
                    done_pyr_succ += s[py].sum().item()
                    done_pyr_n += float(py.sum().item())
                    done_ret.append(ep_ret[done])
                    ep_ret = torch.where(done, 0.0, ep_ret)
                    ep_len = torch.where(done, 0.0, ep_len)
            last_v = pol.predict_values(norm_o(env.obs)).flatten()
        steps += N * T
        # ---- GAE (SB3 compute_returns_and_advantage) ----
        adv = torch.zeros(T, N, device=dev)
        last = torch.zeros(N, device=dev)
        for t in reversed(range(T)):
            nonterm = 1.0 - (ep_start if t == T - 1 else B_start[t + 1])
            nv = last_v if t == T - 1 else B_val[t + 1]
            delta = B_rew[t] + a.gamma * nv * nonterm - B_val[t]
            last = delta + a.gamma * 0.95 * nonterm * last
            adv[t] = last
        rets = adv + B_val
        # CAPS temporal pairs: (s_t, s_t+1) of the same episode
        ok = B_start[1:] == 0
        s0, s1 = B_obs[:-1][ok], B_obs[1:][ok]
        # ---- update ----
        fo, fa, fl, fv, fr = B_obs.reshape(-1, env.obs_dim), B_act.reshape(-1, env.act_dim), B_logp.flatten(), adv.flatten(), rets.flatten()
        nb = fo.shape[0]
        mb = nb // a.minibatches
        pls, vls, cls, kls, clipf = [], [], [], [], []
        for _ in range(a.epochs):
            perm = torch.randperm(nb, device=dev)
            for k in range(a.minibatches):
                i = perm[k * mb:(k + 1) * mb]
                v, lp, ent = pol.evaluate_actions(fo[i], fa[i])
                v = v.flatten()
                ad = fv[i]
                ad = (ad - ad.mean()) / (ad.std() + 1e-8)
                ratio = torch.exp(lp - fl[i])
                pl = -torch.min(ad * ratio, ad * ratio.clamp(0.8, 1.2)).mean()
                vl = torch.nn.functional.mse_loss(fr[i], v)
                loss = pl + a.ent * (-ent.mean()) + 0.5 * vl
                caps = torch.zeros((), device=dev)
                if a.caps_s > 0 or a.caps_t > 0:
                    mu = pol.get_distribution(fo[i]).distribution.mean
                    if a.caps_s > 0:
                        mub = pol.get_distribution(fo[i] + a.caps_sigma * torch.randn_like(fo[i])).distribution.mean
                        caps = caps + a.caps_s * torch.linalg.vector_norm(mu - mub, dim=1).mean()
                    if a.caps_t > 0 and len(s0):
                        j = torch.randint(0, len(s0), (len(i),), device=dev)
                        m0 = pol.get_distribution(s0[j]).distribution.mean
                        m1 = pol.get_distribution(s1[j]).distribution.mean
                        caps = caps + a.caps_t * torch.linalg.vector_norm(m0 - m1, dim=1).mean()
                    loss = loss + caps
                opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(pol.parameters(), 0.5)
                opt.step()
                with torch.no_grad():
                    pls.append(pl.detach()); vls.append(vl.detach()); cls.append(caps.detach())
                    kls.append(((ratio - 1) - torch.log(ratio)).mean().detach())
                    clipf.append(((ratio - 1).abs() > 0.2).float().mean().detach())
        it += 1
        model.num_timesteps = steps
        fps = steps / (time.time() - t0)
        st = lambda x: torch.stack(x).mean().item()
        rec = {'steps': steps, 'fps': fps, 'policy_loss': st(pls), 'value_loss': st(vls), 'caps_loss': st(cls),
               'approx_kl': st(kls), 'clip_fraction': st(clipf), 'std': torch.exp(pol.log_std).mean().item()}
        if done_n:
            rec['success_rate'] = done_succ / done_n
            rec['ep_return'] = torch.cat(done_ret).mean().item()
        if done_pyr_n:
            rec['success_rate_pyramid'] = done_pyr_succ / done_pyr_n
        for k, v in rec.items():
            if k != 'steps':
                tb.add_scalar(('rollout/' if k.startswith(('success', 'ep_')) else 'train/') + k, v, steps)
        hist.append(rec)
        if it % 5 == 0 or steps >= a.steps:
            print(' '.join('%s %.4g' % (k, v) for k, v in rec.items()), flush=True)
        if steps >= next_ck:
            save(os.path.join(a.out, 'ckpt', '%08d' % steps))
            next_ck += a.ckpt
    dt = time.time() - t0
    save(a.out)
    info = dict(vars(a), train_seconds=dt, trainer='train_gpu.py', cup_shape=os.environ.get('TS_CUP_SHAPE', 'box'), final=hist[-1])
    json.dump(info, open(os.path.join(a.out, 'train_info.json'), 'w'), indent=1)
    print('done %.1f s -> %s' % (dt, a.out))


if __name__ == '__main__':
    main()
