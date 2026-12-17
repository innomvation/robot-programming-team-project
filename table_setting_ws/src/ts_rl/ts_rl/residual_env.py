"""Residual RL for the paper-cup pick (Johannink et al., "Residual Reinforcement Learning for Robot Control",
ICRA 2019, arXiv:1812.03201): command = hand-made controller + small RL correction.

Hand-made part (the 'base', like the demo's cups.py side grasp, all through omx_ik):
  the cup position it gets is the true one plus an estimate error (default sigma 1.5 cm in x/y, 0.5 cm in z,
  clipped to 3 cm) - as a camera / YOLO estimate would be. With it the base plans, in joint space:
    home -> pre-grasp (6 cm before the grasp point, back towards joint1) -> grasp point -> close -> lift 7 cm, hold
  gripper level-ish (first pitch of PITCHES that passes the real joint limits), q5 = 0 (fingers close across the
  arm's radial direction, as in the demo).
RL part: action a in [-1, 1]^5 -> joint1-4 offset RES * a (rad, NOT accumulated, so the policy can never wander off)
  and gripper offset 0.3 * a[4]. a = 0 is exactly the hand-made controller (that is the 'IK only' baseline).
Observation: the CupLiftEnv observation built from the SAME estimate (cup and grasp point shifted by the error, as the
  robot would only know the estimate), + the base command for this step, + episode phase t/EP_LEN  -> 21 + 5 + 1.
  So the policy has to find the error from what it feels: gripper opening (blocked by the cup or not), joint motion.
Reward / termination / pyramid / smoothness: CupLiftEnv (v3).
"""
import math

import gymnasium as gym
import numpy as np

from . import model as M
from .cup_env import CupLiftEnv
from .reach_env import HI, HOME, LO

K = M.omx_ik
RES = 0.06                     # max joint offset from the base (rad)
PITCHES = [0.2, 0.0, 0.4, 0.6, 0.8]
PRE, LIFT = 0.06, 0.07


class ResidualCupEnv(CupLiftEnv):
    def __init__(self, est_sigma=0.015, **kw):
        super().__init__(**kw)
        self.est_sigma = est_sigma
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (27,), np.float32)

    def _plan(self, gp):
        """Joint / gripper command per control step, from the (estimated) grasp point gp."""
        a = math.atan2(gp[1] - K.J1_Y, gp[0] - K.J1[0])
        pre = gp - PRE * np.array([math.cos(a), math.sin(a), 0.0])
        for p in PITCHES:
            try:
                qs = [np.array(K.ik_q5(*w, 0.0, p)) for w in (pre, gp, gp + [0, 0, LIFT])]
                break
            except ValueError:
                continue
        else:
            return None
        q_home = HOME.copy()
        seg = lambda q0, q1, n: [q0 + (q1 - q0) * (i + 1) / n for i in range(n)]  # noqa: E731
        q = seg(q_home, qs[0], 35) + seg(qs[0], qs[1], 25) + [qs[1]] * 15 + seg(qs[1], qs[2], 30)
        g = [0.7] * 60 + list(np.linspace(0.7, -0.05, 15)) + [-0.05] * 30
        n = self.ep_len
        q += [qs[2]] * (n - len(q))
        g += [-0.05] * (n - len(g))
        return np.array(q[:n]), np.array(g[:n])

    def reset(self, seed=None, options=None):
        obs, info = super().reset(seed=seed, options=options)
        for _ in range(20):
            err = np.clip(self.np_random.normal(0, 1, 3) * [self.est_sigma, self.est_sigma, self.est_sigma / 3], -0.03, 0.03)
            plan = self._plan(self.grasp_point() + err)
            if plan is not None:
                break
        else:
            err, plan = np.zeros(3), self._plan(self.grasp_point())
        self.err = err
        self.base_q, self.base_g = plan
        self.base_q[:, :4] = np.clip(self.base_q[:, :4], LO[:4], HI[:4])
        return self._robs(obs), info

    def _robs(self, obs):
        o = obs.copy()
        o[12:15] += self.err                     # cup centre as estimated (the grasp - tool term below too)
        o[18:21] += self.err
        t = min(self.t, len(self.base_q) - 1)
        return np.concatenate([o, self.base_q[t, :4], [self.base_g[t]], [self.t / self.ep_len]]).astype(np.float32)

    def _apply(self, a):
        t = min(self.t, len(self.base_q) - 1)
        self.cmd[:4] = np.clip(self.base_q[t, :4] + RES * a[:4], LO[:4], HI[:4])
        self.g = float(np.clip(self.base_g[t] + 0.3 * a[4], -0.05, 0.75))

    def step(self, a):
        obs, r, term, trunc, info = super().step(a)
        info['est_err_mm'] = float(np.linalg.norm(self.err) * 1000)
        return self._robs(obs), r, term, trunc, info
