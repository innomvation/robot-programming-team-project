"""Paper-cup lift: one cup (9.2 cm high, rim 7 cm, base 5.3 cm, 5 g) mouth down on a flat stand whose top is at the
table-top height (0.114 m above the floor = z -0.031 in the LIMO base frame), like the demo cup holder.

Success = cup lifted >= 3 cm above its start and kept there for 1 s (20 control steps).
obs    = joint1-4 pos, joint1-4 vel x0.1, gripper pos, tool xyz, cup xyz, cup up-axis, (grasp point - tool)  -> 21
action = joint1-4 position change (DQ rad/step, clipped to the real limits) + gripper target in [-0.05, 0.75] rad
reward (v2) = reach (1 - tanh(10 d)) + closing the gripper while within 1.5 cm + 2 both pads on cup
         + 5 x lift fraction (only while both pads touch) + 5 while lifted >= 3 cm   (v1: 0.5 / 2 / 2, no closing term), - small action / shoulder-torque penalties; knocked over (tilt > 45 deg, v3: 30) -> -5, end.
         v3: contact / lift terms only while the cup is upright (< 15 deg), - tilt/30 per step
"""
import math

import gymnasium as gym
import mujoco
import numpy as np

from . import model as M
from .reach_env import DQ, HOME, HI, LO, SUBSTEPS

EP_LEN = 150                  # 7.5 s
STAND_TOP = -0.031
CUP_HALF = 0.046
GRIP_BELOW_TOP = 0.016        # grasp point: pad centre 1.6 cm below the (inverted) cup's top (base)
X_RANGE, Y_RANGE = (0.18, 0.26), (-0.08, 0.08)
# demo pyramid (cups.py): two bottom cups one behind the other along the arm's radial direction, rims 1 mm apart
# (centres 7.1 cm apart), the top cup resting on their upturned bases. Top cup centre range (policy frame):
PYR_X, PYR_Y, PYR_GAP = (0.20, 0.24), (-0.05, 0.05), 0.071
CUP_H = 0.092


class CupLiftEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, torque_penalty=True, version=3, dr=False, x_range=X_RANGE, y_range=Y_RANGE, shake=0.0, pyramid=0.0, smooth=0.0, fast=False, dq=DQ, kmax=10.0, torsion_dr=False, grip_z=0.0):
        self.m = M.load(cup=True)
        self.d = mujoco.MjData(self.m)
        self.tool = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'tool')
        self.cup_body = self.m.body('cup').id
        self.ci = self.m.joint('cup').qposadr[0]
        self.pads = {self.m.geom('pad1').id: 0, self.m.geom('pad2').id: 1}
        self.cup_geoms = {g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == self.cup_body}
        self.arm_geoms = {self.m.geom(n).id for n in ('g_link1', 'g_link2', 'g_link3', 'g_link4', 'g_link5')}
        self.w_t = 0.05 if torque_penalty else 0.0
        self.version = version
        # dr: the v3 policy closed the gripper on time in MuJoCo (slow servos) but overshot in Webots (servos follow the
        # command exactly) and knocked the cup over. Each episode draws arm + gripper servo stiffness 1-10x (log-uniform).
        self.dr = dr
        self.x_range, self.y_range = x_range, y_range
        # shake (training only, m/s^2): once the cup has been up for 0.5 s, the base 'drives' with a random, smoothly
        # changing acceleration up to this size (as if the LIMO moved / bumped while the cup is held). A base
        # acceleration a is the same as gravity g - a, so only the gravity vector changes. Episodes run 250 steps.
        self.shake = shake
        # pyramid: chance that an episode is the demo pyramid (pick the TOP cup; moving / tipping a bottom cup costs,
        # > 2 cm or > 20 deg ends the episode). smooth: weight of |a - a_prev|^2 (less jerky commands, a 'hand tremor'
        # in Webots).
        self.pyramid, self.smooth = pyramid, smooth
        # fast: end the episode at the BT handoff (cup >= 3 cm and < 15 deg for 10 steps, as webots_cup.py HANDOFF=1)
        # with r / (1 - gamma) = the value of holding there forever, so ending early costs nothing and the discount
        # alone makes an earlier handoff worth more. dq: max joint change per step (rad), 0.05 = 1 rad/s.
        self.fast, self.dq = fast, dq
        # Webots 11-07: the same policy pinched the top cup 1-2 cm lower than in MuJoCo (below the centre of mass) and
        # the cup turned up to 45 deg between the fingers. kmax: servo stiffness randomisation up to kmax x (Webots
        # servos are very stiff). torsion_dr: torsional friction of the pads / cup x U(0, 1) per episode (Webots' ODE
        # has none). grip_z: reward while both pads touch, for the pad centre near the cup's centre of mass height.
        self.kmax, self.torsion_dr, self.grip_z = kmax, torsion_dr, grip_z
        self.cup_com_h = float(self.m.body_ipos[self.m.body('cup').id][2])
        self.bot = [self.m.body(n).id for n in ('cupA', 'cupB')]
        self.bot_q = [self.m.joint(n).qposadr[0] for n in ('cupA', 'cupB')]
        self.g0 = self.m.opt.gravity.copy()
        self.ep_len = 250 if shake else EP_LEN
        self.kp0 = self.m.actuator_gainprm[:7, 0].copy()
        self.kv0 = self.m.actuator_biasprm[:7, 2].copy()
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (21,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (5,), np.float32)

    def cup_pos(self):
        return self.d.xpos[self.cup_body].copy()

    def cup_up(self):
        return self.d.xmat[self.cup_body].reshape(3, 3)[:, 2].copy()

    def grasp_point(self):
        return self.cup_pos() + self.cup_up() * (CUP_HALF - GRIP_BELOW_TOP)

    def contacts(self):
        pad = [False, False]
        arm_cup = 0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g = (c.geom1, c.geom2)
            for a, b in (g, g[::-1]):
                if a in self.pads and b in self.cup_geoms:
                    pad[self.pads[a]] = True
                if a in self.arm_geoms and b in self.cup_geoms:
                    arm_cup += 1
        return pad, arm_cup

    def _obs(self):
        tool = self.d.site_xpos[self.tool]
        return np.concatenate([self.d.qpos[:4], 0.1 * self.d.qvel[:4], [self.d.qpos[self.m.joint('gripper_joint_1').qposadr[0]]],
                               tool, self.cup_pos(), self.cup_up(), self.grasp_point() - tool]).astype(np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.m, self.d)
        if self.dr:
            k = math.exp(self.np_random.uniform(0.0, math.log(self.kmax)))
            self.m.actuator_gainprm[:7, 0] = self.kp0 * k
            self.m.actuator_biasprm[:7, 1] = -self.kp0 * k
            self.m.actuator_biasprm[:7, 2] = self.kv0 * math.sqrt(k)
        if self.torsion_dr:
            if not hasattr(self, 'tors0'):
                self.tors0 = self.m.geom_friction[:, 1].copy()
            self.m.geom_friction[:, 1] = self.tors0 * self.np_random.uniform(0.0, 1.0)
        opt = options or {}
        self.pyr = bool(opt.get('pyramid', self.np_random.random() < self.pyramid))
        x = opt.get('cup_xy')
        if x is None:
            x = (self.np_random.uniform(*PYR_X), self.np_random.uniform(*PYR_Y)) if self.pyr else \
                (self.np_random.uniform(*self.x_range), self.np_random.uniform(*self.y_range))
        self.m.body('stand').pos[:] = [x[0], x[1], STAND_TOP]
        q0 = HOME.copy()
        q0[:4] += self.np_random.uniform(-0.1, 0.1, 4)
        q0 = np.clip(q0, LO, HI)
        self.d.qpos[:5] = q0
        self.d.ctrl[:5] = q0
        self.cmd = q0.copy()
        self.g = 0.7
        self.d.ctrl[5], self.d.ctrl[6] = self.g, -self.g
        self.d.qpos[self.m.joint('gripper_joint_1').qposadr[0]] = self.g
        self.d.qpos[self.m.joint('gripper_joint_2').qposadr[0]] = -self.g
        if self.pyr:
            for j, qa in enumerate(self.bot_q):
                self.d.qpos[qa:qa + 7] = [x[0] + (j - 0.5) * PYR_GAP, x[1], STAND_TOP + CUP_HALF + 0.0007, 1, 0, 0, 0]
            self.d.qpos[self.ci:self.ci + 7] = [x[0], x[1], STAND_TOP + CUP_H + CUP_HALF + 0.002, 1, 0, 0, 0]
        else:
            for j, qa in enumerate(self.bot_q):         # unused: on the floor, far away
                self.d.qpos[qa:qa + 7] = [0.8 + 0.2 * j, 0.6, -0.145 + CUP_HALF + 0.001, 1, 0, 0, 0]
            self.d.qpos[self.ci:self.ci + 7] = [x[0], x[1], STAND_TOP + CUP_HALF + 0.0007, 1, 0, 0, 0]
        mujoco.mj_forward(self.m, self.d)
        for _ in range(100 if self.pyr else 50):                       # let the cup settle on the stand
            mujoco.mj_step(self.m, self.d)
        self.z0 = self.cup_pos()[2]
        self.bot0 = [self.d.xpos[b].copy() for b in self.bot]
        self.a_prev = np.zeros(5)
        self.up_n = 0
        self.t = 0
        self.held = 0
        self.success = False
        self.m.opt.gravity[:] = self.g0
        self.acc = np.zeros(3)
        self.amp = self.np_random.uniform(0.3, 1.0) * self.shake
        self.shaking = False
        return self._obs(), {}

    def _apply(self, a):
        # action -> joint / gripper command (the residual env overrides this)
        self.cmd[:4] = np.clip(self.cmd[:4] + self.dq * a[:4], LO[:4], HI[:4])
        self.g = 0.35 + 0.4 * a[4]

    def step(self, a):
        a = np.clip(np.asarray(a, dtype=float), -1, 1)
        self._apply(a)
        self.d.ctrl[:5] = self.cmd
        self.d.ctrl[5], self.d.ctrl[6] = self.g, -self.g
        if self.shaking:
            # smooth random acceleration (about 0.5 s correlation), vertical part half as large
            self.acc += -0.1 * self.acc + self.np_random.normal(0, 0.45 * self.amp, 3) * np.array([1, 1, 0.5])
            self.acc = np.clip(self.acc, -self.amp, self.amp)
            self.m.opt.gravity[:] = self.g0 - self.acc
        for _ in range(SUBSTEPS):
            mujoco.mj_step(self.m, self.d)
        self.t += 1
        tool = self.d.site_xpos[self.tool]
        dist = float(np.linalg.norm(self.grasp_point() - tool))
        pad, arm_cup = self.contacts()
        both = pad[0] and pad[1]
        dz = self.cup_pos()[2] - self.z0
        tilt = math.degrees(math.acos(np.clip(self.cup_up()[2], -1, 1)))
        lifted = dz >= 0.03
        self.held = self.held + 1 if lifted else 0
        if self.held >= 20:
            self.success = True
        if self.shake and self.held >= 10:
            self.shaking = True
        tau2 = float(self.d.actuator_force[1])
        if self.version == 1:
            r = (1 - math.tanh(10 * dist)) + 0.5 * both + 2.0 * both * float(np.clip(dz / 0.03, 0, 1.5)) + 2.0 * lifted
        elif self.version == 2:
            # v2: v1 learned to park the open gripper on the grasp point (reach reward only). Reward closing when the
            # tool is within 1.5 cm, and make touching with both pads and lifting worth much more than reaching.
            near = dist < 0.015
            close = float(np.clip((0.75 - self.g) / 0.3, 0, 1))      # 0 = wide open, 1 = at the cup contact angle
            r = (1 - math.tanh(10 * dist)) + 1.0 * near * close + 2.0 * both \
                + 5.0 * both * float(np.clip(dz / 0.03, 0, 1.5)) + 5.0 * lifted
        else:
            # v3: v2 pinched the cup's top edge and tipped it ~40 deg (just under the 45 deg end), which raises the
            # cup centre 1.1 cm. Contact / lift rewards now only count while the cup is upright (< 15 deg), tilt costs,
            # and the episode ends at 30 deg.
            near = dist < 0.015
            close = float(np.clip((0.75 - self.g) / 0.3, 0, 1))
            up = tilt < 15
            r = (1 - math.tanh(10 * dist)) + 1.0 * near * close + 2.0 * both * up \
                + 5.0 * both * up * float(np.clip(dz / 0.03, 0, 1.5)) + 5.0 * lifted * up - tilt / 30.0
        r -= 0.01 * float(a[:4] @ a[:4]) + self.w_t * (tau2 / 1.5) ** 2 + 0.2 * (arm_cup > 0)
        if self.grip_z > 0 and both:
            h = float((tool - self.cup_pos()) @ self.cup_up())          # pad centre height along the cup axis
            r += self.grip_z * (1.0 - min(abs(h - self.cup_com_h) / 0.02, 1.0))
        r -= self.smooth * float((a - self.a_prev) @ (a - self.a_prev))
        self.a_prev = a.copy()
        term = False
        bdisp, btilt = 0.0, 0.0
        if self.pyr:
            for b, p0 in zip(self.bot, self.bot0):
                bdisp = max(bdisp, float(np.linalg.norm(self.d.xpos[b] - p0)))
                btilt = max(btilt, math.degrees(math.acos(np.clip(self.d.xmat[b][8], -1, 1))))
            r -= 2.0 * min(bdisp / 0.01, 1.0) + btilt / 10.0
            if bdisp > 0.02 or btilt > 20:
                r -= 5.0
                term = True
        self.up_n = self.up_n + 1 if (lifted and tilt < 15) else 0
        if self.fast and self.up_n >= 10 and not term:
            self.success = True
            r = r / (1 - 0.99)
            term = True
        if tilt > (45 if self.version < 3 else 30):
            r -= 5.0
            term = True
        info = {'dist': dist, 'dz': dz, 'both': both, 'tilt': tilt, 'tau2': tau2, 'is_success': self.success, 'shaking': self.shaking, 'pyramid': self.pyr, 'bottom_disp': bdisp, 'bottom_tilt': btilt}
        return self._obs(), r, term, self.t >= self.ep_len, info
