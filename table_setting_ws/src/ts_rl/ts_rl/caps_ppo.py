"""PPO + CAPS smoothness regularisation (Mysore et al., "Regularizing Action Policies for Smooth Control with
Reinforcement Learning", ICRA 2021, arXiv:2012.06644).

CAPS adds two terms to the policy loss, on the policy's mean action mu(s):
  temporal  L_T = | mu(s_t) - mu(s_t+1) |      consecutive states of the same episode -> consecutive actions close
  spatial   L_S = | mu(s) - mu(s + noise) |     nearby states -> close actions (the paper: helps with domain shift)
  loss = PPO loss + lambda_T * L_T + lambda_S * L_S
Here: the Euclidean distance as in the paper, states are the VecNormalize-normalised observations the policy sees,
noise ~ N(0, sigma) in those units, the (s_t, s_t+1) pairs come from the current rollout buffer (pairs across an
episode boundary are skipped).

Implementation: SB3's PPO.train is reused unchanged except for one inserted line right after the PPO loss is
formed (`loss = loss + self._caps_loss(rollout_data.observations)`), so a newer SB3 that renames that line fails
loudly at import instead of silently training without CAPS.
"""
import inspect
import textwrap

import numpy as np
import torch as th
from stable_baselines3 import PPO
from stable_baselines3.ppo import ppo as _ppo_mod

_ANCHOR = 'loss = policy_loss + self.ent_coef * entropy_loss + self.vf_coef * value_loss'


def _patched_train():
    src = textwrap.dedent(inspect.getsource(PPO.train))
    if _ANCHOR not in src:
        raise RuntimeError('caps_ppo: SB3 PPO.train changed, CAPS hook line not found')
    line = next(ln for ln in src.splitlines() if _ANCHOR in ln)
    indent = line[:len(line) - len(line.lstrip())]
    src = src.replace(line, line + '\n' + indent + 'loss = loss + self._caps_loss(rollout_data.observations)', 1)
    ns = {}
    exec(compile(src, _ppo_mod.__file__, 'exec'), vars(_ppo_mod).copy(), ns)
    return ns['train']


_TRAIN = _patched_train()


class CapsPPO(PPO):
    caps_t = 0.0
    caps_s = 0.0
    caps_sigma = 0.05

    def _mean_action(self, obs):
        return self.policy.get_distribution(obs).distribution.mean

    def _caps_loss(self, obs):
        if self.caps_t <= 0 and self.caps_s <= 0:
            return 0.0
        mu = self._mean_action(obs)
        loss = 0.0
        if self.caps_s > 0:
            mu_bar = self._mean_action(obs + self.caps_sigma * th.randn_like(obs))
            loss = loss + self.caps_s * th.linalg.vector_norm(mu - mu_bar, dim=1).mean()
        if self.caps_t > 0 and self._pairs is not None:
            s0, s1 = self._pairs
            idx = th.randint(0, s0.shape[0], (obs.shape[0],), device=obs.device)
            loss = loss + self.caps_t * th.linalg.vector_norm(self._mean_action(s0[idx]) - self._mean_action(s1[idx]),
                                                              dim=1).mean()
        self._caps_log.append(float(loss.detach()) if th.is_tensor(loss) else float(loss))
        return loss

    def train(self):
        buf = self.rollout_buffer
        obs = buf.observations                                  # (n_steps, n_envs, obs_dim), normalised
        ok = buf.episode_starts[1:] == 0                        # s_t+1 belongs to the same episode as s_t
        s0, s1 = obs[:-1][ok], obs[1:][ok]
        self._pairs = (th.as_tensor(s0, device=self.device), th.as_tensor(s1, device=self.device)) if len(s0) else None
        self._caps_log = []
        _TRAIN(self)
        if self._caps_log:
            self.logger.record('train/caps_loss', float(np.mean(self._caps_log)))
