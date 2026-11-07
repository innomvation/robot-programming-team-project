"""GPU version of CupLiftEnv (cup_env.py, version 3): N worlds in MuJoCo Warp, obs / reward / reset in PyTorch.

Same task, obs (21), action (5), reward and endings as CupLiftEnv(version=3) with the options used by the latest
policy (dr + kmax, torsion_dr, grip_z, pyramid, smooth, fast). shake is not ported.

Differences from the CPU env (on purpose, all small):
- Physics in float32 (CPU: float64).
- Start states: CupLiftEnv.reset() (random stand / cup / arm, cup settled on the stand) is run on the CPU in advance
  for `bank` episodes; each GPU reset copies one at random. The servo stiffness / torsion randomisation is drawn on
  the GPU at reset, as in the CPU env (the settle steps themselves use nominal servos; the arm only holds still there).
- The 25 physics steps of one control step run as one captured CUDA graph.
"""
import math
import os
from multiprocessing import Pool

import mujoco
import numpy as np
import torch
import warp as wp
import mujoco_warp as mjw

from . import model as M
from .cup_env import CUP_HALF, GRIP_BELOW_TOP, CupLiftEnv
from .reach_env import DQ, HI, LO, SUBSTEPS

wp.config.quiet = True


def _bank_part(args):
    seed, n, pyramid = args
    env = CupLiftEnv(pyramid=pyramid)
    out = {k: [] for k in ('qpos', 'qvel', 'stand', 'pyr', 'z0', 'bot0', 'cmd')}
    for i in range(n):
        env.reset(seed=seed + i)
        out['qpos'].append(env.d.qpos.copy())
        out['qvel'].append(env.d.qvel.copy())
        out['stand'].append(env.m.body('stand').pos.copy())
        out['pyr'].append(env.pyr)
        out['z0'].append(env.z0)
        out['bot0'].append(np.stack(env.bot0))
        out['cmd'].append(env.cmd.copy())
    return {k: np.array(v) for k, v in out.items()}


def make_bank(n, pyramid, seed=0, procs=8):
    """n settled start states from CupLiftEnv.reset (CPU, `procs` processes)."""
    per = math.ceil(n / procs)
    with Pool(procs) as p:
        parts = p.map(_bank_part, [(seed + 1_000_000 * k, per, pyramid) for k in range(procs)])
    return {k: np.concatenate([q[k] for q in parts])[:n] for k in parts[0]}


class GpuCupEnv:
    obs_dim, act_dim = 21, 5

    def __init__(self, n, pyramid=0.7, dr=True, kmax=30.0, torsion_dr=True, grip_z=1.0, smooth=0.0, fast=False,
                 dq=DQ, torque_penalty=True, bank=32768, seed=0, nconmax=160, njmax=720, procs=8, desync=True,
                 cam=False, cam_bias=0.01, cam_noise=0.003, cam_every=2, cam_delay=2, cam_hide=0.06):
        self.n, self.dev = n, torch.device('cuda')
        # PyTorch and Warp share one (non-default) CUDA stream, so their kernels run in order without syncs
        wp.init()
        if not hasattr(GpuCupEnv, '_stream'):
            GpuCupEnv._stream = torch.cuda.Stream()
            torch.cuda.set_stream(GpuCupEnv._stream)
            wp.set_stream(wp.stream_from_torch(GpuCupEnv._stream))
        self.dr, self.kmax, self.torsion_dr, self.grip_z, self.smooth, self.fast, self.dq = \
            dr, kmax, torsion_dr, grip_z, smooth, fast, dq
        self.w_t = 0.05 if torque_penalty else 0.0
        # cam: the policy sees the cup position as a camera (YOLO + depth) would report it, not the true one:
        #   per-episode offset N(0, cam_bias) per axis + per-frame jitter N(0, cam_noise), a new frame every
        #   cam_every control steps, cam_delay steps old, frozen while the tool is within cam_hide of the cup
        #   (the gripper hides it), and no tilt (the cup axis is always reported upright).
        #   The reward and the endings still use the true cup state. Values are assumptions until measured.
        self.cam, self.cam_bias, self.cam_noise = cam, cam_bias, cam_noise
        self.cam_every, self.cam_delay, self.cam_hide = cam_every, cam_delay, cam_hide
        self.gen = torch.Generator(device=self.dev).manual_seed(seed)
        # the stand is a static body; Warp computes static geom positions once, so here it is a mocap body instead
        # (same geometry, moved per world through mocap_pos)
        xml = M.mjcf(cup=True)
        assert xml.count('<body name="stand"') == 1
        m = self.m = mujoco.MjModel.from_xml_string(xml.replace('<body name="stand"', '<body name="stand" mocap="true"'))
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        T = lambda x, dt=torch.float32: torch.as_tensor(np.asarray(x), dtype=dt, device=self.dev)
        # ids (same as CupLiftEnv)
        self.tool = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'tool')
        self.cup_b = m.body('cup').id
        self.bot_b = [m.body('cupA').id, m.body('cupB').id]
        self.stand_b = m.body('stand').id
        self.gq = m.joint('gripper_joint_1').qposadr[0]
        gb = m.geom_bodyid
        self.is_pad1 = T(np.arange(m.ngeom) == m.geom('pad1').id, torch.bool)
        self.is_pad2 = T(np.arange(m.ngeom) == m.geom('pad2').id, torch.bool)
        self.is_cup = T(gb == self.cup_b, torch.bool)
        self.is_arm = T(np.isin(np.arange(m.ngeom), [m.geom(k).id for k in ('g_link1', 'g_link2', 'g_link3', 'g_link4', 'g_link5')]), torch.bool)
        self.cup_com_h = float(m.body_ipos[self.cup_b][2])
        self.lo, self.hi = T(LO[:4]), T(HI[:4])
        # start-state bank (CPU)
        b = make_bank(bank, pyramid, seed=seed, procs=procs)
        self.bank = {k: T(v, torch.bool if k == 'pyr' else torch.float32) for k, v in b.items()}
        # GPU model / data; per-world servo gains and friction (stand position: mocap_pos)
        bs = {'actuator_gainprm': n, 'actuator_biasprm': n, 'geom_friction': n}
        self.mw = mjw.put_model(m, batch_sizes=bs)
        self.dw = mjw.put_data(m, d, nworld=n, nconmax=nconmax, nccdmax=nconmax, njmax=njmax)
        tt = wp.to_torch
        self.qpos, self.qvel, self.ctrl = tt(self.dw.qpos), tt(self.dw.qvel), tt(self.dw.ctrl)
        self.qacc_ws, self.time = tt(self.dw.qacc_warmstart), tt(self.dw.time)
        self.xpos, self.xmat, self.site = tt(self.dw.xpos), tt(self.dw.xmat), tt(self.dw.site_xpos)
        self.afrc = tt(self.dw.actuator_force)
        self.c_geom, self.c_wid, self.nacon = tt(self.dw.contact.geom), tt(self.dw.contact.worldid), tt(self.dw.nacon)
        self.gain, self.bias = tt(self.mw.actuator_gainprm), tt(self.mw.actuator_biasprm)
        self.fric, self.mocap = tt(self.mw.geom_friction), tt(self.dw.mocap_pos)
        self.kp0, self.kv0 = self.gain[0, :7, 0].clone(), self.bias[0, :7, 2].clone()
        self.tors0 = self.fric[0, :, 1].clone()
        self.cidx = torch.arange(self.c_geom.shape[0], device=self.dev)
        # episode state
        z = lambda *s: torch.zeros(*s, device=self.dev)
        self.cmd, self.g, self.a_prev = z(n, 5), z(n), z(n, 5)
        self.t = torch.zeros(n, dtype=torch.long, device=self.dev)
        self.held, self.up_n = torch.zeros_like(self.t), torch.zeros_like(self.t)
        self.success = torch.zeros(n, dtype=torch.bool, device=self.dev)
        self.pyr = torch.zeros_like(self.success)
        self.z0, self.bot0 = z(n), z(n, 2, 3)
        self.ep_len = 150
        self.cam_buf = z(cam_delay + 1, n, 3)     # true cup positions of the last cam_delay + 1 steps
        self.cam_est, self.cam_b = z(n, 3), z(n, 3)
        self.cam_upright = torch.tensor([0.0, 0.0, 1.0], device=self.dev).expand(n, 3)
        # one control step = SUBSTEPS physics steps, captured once
        mjw.step(self.mw, self.dw)
        wp.synchronize()
        with wp.ScopedCapture() as cap:
            for _ in range(SUBSTEPS):
                mjw.step(self.mw, self.dw)
        self.graph = cap.graph
        all_ = torch.arange(n, device=self.dev)
        self.reset_idx(all_)
        self.obs = self._bank_obs(all_)
        # desync: start the first episodes at a random time step, so the worlds do not all start / end together.
        # Otherwise every successful episode ends at step 150 at the same moment, and a short rollout sees only one
        # phase of the task (all reaching, then all lifting, ...) per update.
        if desync:
            self.t[:] = torch.randint(0, self.ep_len, (n,), generator=self.gen, device=self.dev)

    # --- helpers -------------------------------------------------------------------------------------------------
    def _u(self, *s):
        return torch.rand(*s, generator=self.gen, device=self.dev)

    def _cup_pos(self):
        return self.xpos[:, self.cup_b]

    def _cup_up(self):
        return self.xmat[:, self.cup_b, :, 2]

    def _cam_reset(self, idx):
        cp = self._cup_pos()[idx]
        self.cam_buf[:, idx] = cp
        self.cam_b[idx] = self.cam_bias * torch.randn(len(idx), 3, generator=self.gen, device=self.dev)
        self.cam_est[idx] = cp + self.cam_b[idx] + self.cam_noise * torch.randn(len(idx), 3, generator=self.gen, device=self.dev)

    def _cam_step(self):
        cp, tool = self._cup_pos(), self.site[:, self.tool]
        self.cam_buf = torch.roll(self.cam_buf, 1, 0)
        self.cam_buf[0] = cp
        seen = self.cam_buf[-1] + self.cam_b + self.cam_noise * torch.randn(self.n, 3, generator=self.gen, device=self.dev)
        frame = (self.t % self.cam_every == 0) & (torch.linalg.vector_norm(tool - cp, dim=1) > self.cam_hide)
        self.cam_est = torch.where(frame[:, None], seen, self.cam_est)

    def _obs(self):
        tool, cp, up = self.site[:, self.tool], self._cup_pos(), self._cup_up()
        if self.cam:
            cp, up = self.cam_est, self.cam_upright
        gp = cp + up * (CUP_HALF - GRIP_BELOW_TOP)
        return torch.cat([self.qpos[:, :4], 0.1 * self.qvel[:, :4], self.qpos[:, self.gq:self.gq + 1], tool, cp, up, gp - tool], 1)

    def _contacts(self):
        valid = self.cidx < self.nacon[0]
        g0, g1 = self.c_geom[:, 0].long(), self.c_geom[:, 1].long()
        wid = torch.where(valid, self.c_wid.long(), 0)
        cup0, cup1 = self.is_cup[g0], self.is_cup[g1]
        f = lambda flag: torch.zeros(self.n, device=self.dev).index_add_(0, wid, (flag & valid).float()) > 0
        p1 = f((self.is_pad1[g0] & cup1) | (self.is_pad1[g1] & cup0))
        p2 = f((self.is_pad2[g0] & cup1) | (self.is_pad2[g1] & cup0))
        arm = f((self.is_arm[g0] & cup1) | (self.is_arm[g1] & cup0))
        return p1, p2, arm

    # --- API -----------------------------------------------------------------------------------------------------
    def reset_idx(self, idx):
        if len(idx) == 0:
            return
        k = torch.randint(0, self.bank['qpos'].shape[0], (len(idx),), generator=self.gen, device=self.dev)
        B = self.bank
        self.qpos[idx] = B['qpos'][k]
        self.qvel[idx] = B['qvel'][k]
        self.qacc_ws[idx] = 0.0
        self.time[idx] = 0.0
        self.mocap[idx, 0] = B['stand'][k]
        self.cmd[idx] = B['cmd'][k]
        self.g[idx] = 0.7
        self.ctrl[idx, :5] = self.cmd[idx]
        self.ctrl[idx, 5], self.ctrl[idx, 6] = 0.7, -0.7
        self.pyr[idx], self.z0[idx], self.bot0[idx] = B['pyr'][k], B['z0'][k], B['bot0'][k]
        if self.dr:   # servo stiffness x k, k log-uniform in [1, kmax]
            kk = torch.exp(self._u(len(idx)) * math.log(self.kmax))[:, None]
            self.gain[idx, :7, 0] = self.kp0 * kk
            self.bias[idx, :7, 1] = -self.kp0 * kk
            self.bias[idx, :7, 2] = self.kv0 * kk.sqrt()
        if self.torsion_dr:
            self.fric[idx, :, 1] = self.tors0 * self._u(len(idx), 1)
        self.a_prev[idx] = 0.0
        self.t[idx], self.held[idx], self.up_n[idx] = 0, 0, 0
        self.success[idx] = False

    @torch.no_grad()
    def step(self, a):
        """a: (n, 5) raw policy actions. Returns obs, reward, terminated, truncated, info (dict of tensors).
        Finished worlds are reset; their returned obs is the new episode's first obs, the last obs is in
        info['final_obs'] (for bootstrapping truncated episodes)."""
        a = a.clamp(-1, 1)
        self.cmd[:, :4] = torch.clamp(self.cmd[:, :4] + self.dq * a[:, :4], self.lo, self.hi)
        self.g = 0.35 + 0.4 * a[:, 4]
        self.ctrl[:, :5] = self.cmd
        self.ctrl[:, 5], self.ctrl[:, 6] = self.g, -self.g
        wp.capture_launch(self.graph)
        self.t += 1
        if self.cam:
            self._cam_step()
        tool, cp, up = self.site[:, self.tool], self._cup_pos(), self._cup_up()
        gp = cp + up * (CUP_HALF - GRIP_BELOW_TOP)
        dist = torch.linalg.vector_norm(gp - tool, dim=1)
        p1, p2, arm = self._contacts()
        both = p1 & p2
        dz = cp[:, 2] - self.z0
        tilt = torch.rad2deg(torch.acos(up[:, 2].clamp(-1, 1)))
        lifted = dz >= 0.03
        self.held = torch.where(lifted, self.held + 1, 0)
        self.success |= self.held >= 20
        tau2 = self.afrc[:, 1]
        near = (dist < 0.015).float()
        close = ((0.75 - self.g) / 0.3).clamp(0, 1)
        upr = (tilt < 15).float()
        bf = both.float()
        r = (1 - torch.tanh(10 * dist)) + near * close + 2.0 * bf * upr \
            + 5.0 * bf * upr * (dz / 0.03).clamp(0, 1.5) + 5.0 * lifted.float() * upr - tilt / 30.0
        r = r - 0.01 * (a[:, :4] ** 2).sum(1) - self.w_t * (tau2 / 1.5) ** 2 - 0.2 * arm.float()
        if self.grip_z > 0:
            h = ((tool - cp) * up).sum(1)
            r = r + bf * self.grip_z * (1.0 - ((h - self.cup_com_h).abs() / 0.02).clamp(max=1.0))
        if self.smooth > 0:
            r = r - self.smooth * ((a - self.a_prev) ** 2).sum(1)
        self.a_prev = a.clone()
        bp = self.xpos[:, self.bot_b]                                   # (n, 2, 3)
        bdisp = torch.linalg.vector_norm(bp - self.bot0, dim=2).amax(1)
        btilt = torch.rad2deg(torch.acos(self.xmat[:, self.bot_b, 2, 2].clamp(-1, 1))).amax(1)
        pf = self.pyr.float()
        r = r - pf * (2.0 * (bdisp / 0.01).clamp(max=1.0) + btilt / 10.0)
        bad = self.pyr & ((bdisp > 0.02) | (btilt > 20))
        r = r - 5.0 * bad.float()
        term = bad.clone()
        self.up_n = torch.where(lifted & (tilt < 15), self.up_n + 1, 0)
        if self.fast:
            hand = (self.up_n >= 10) & ~term
            self.success |= hand
            r = torch.where(hand, r / (1 - 0.99), r)
            term |= hand
        tipped = tilt > 30
        r = r - 5.0 * tipped.float()
        term |= tipped
        trunc = (self.t >= self.ep_len) & ~term
        obs = self._obs()
        done = term | trunc
        info = {'final_obs': obs.clone(), 'success': self.success.clone(), 'dz': dz, 'both': both, 'tilt': tilt,
                'pyramid': self.pyr.clone(), 'done': done}
        idx = done.nonzero().squeeze(1)
        if len(idx):
            self.reset_idx(idx)
            obs[idx] = self._bank_obs(idx)
        self.obs = obs
        return obs, r, term, trunc, info

    def _bank_obs(self, idx):
        """first obs of the episodes just reset in `idx` (one forward pass on the CPU-settled state)."""
        if not hasattr(self, '_fwd'):
            with wp.ScopedCapture() as cap:
                mjw.forward(self.mw, self.dw)
            self._fwd = cap.graph
        # forward is cheap and does not change qpos/qvel; it refreshes positions for all worlds
        wp.capture_launch(self._fwd)
        if self.cam:
            self._cam_reset(idx)
        return self._obs()[idx]
