"""Reach task: put the OMX-F tool point (end_effector_link) on a goal point. LIMO base frame, metres.

obs    = joint1-4 position (rad), joint1-4 velocity (rad/s, x0.1), goal xyz (m)       -> 11 numbers
action = joint1-4 position change, a in [-1, 1] x DQ rad per step, applied to the commanded position and
         clipped to the real-arm limits (omx_ik.LIMITS). joint5 stays at 0 (it only rolls the gripper).
reward = -W_D*distance - W_A*|a|^2 - W_T*(joint2 torque / 1.5 Nm)^2 - W_C*arm-contact + bonus (1 cm: +1, 2 cm: +0.5)
20 Hz control (25 MuJoCo steps of 2 ms), 100 steps = 5 s per episode.
"""
import math

import gymnasium as gym
import mujoco
import numpy as np

from . import model as M

DQ = 0.05
SUBSTEPS = 25
EP_LEN = 100
HOME = np.array([0.0, -1.0, 0.7, 0.9, 0.0])     # folded, gripper forward-down (collision free, all inside LIMITS)
W_D, W_A, W_T, W_C = 5.0, 0.01, 0.05, 1.0
LO = np.array([l for l, _ in M.LIMITS])
HI = np.array([h for _, h in M.LIMITS])

# goal region (base frame): in front of the robot, from the joint1 axis r 0.12-0.30 m, yaw +-90 deg, z -0.02..0.20
# (table top 0.114 m above the floor = z -0.031 in the base frame). Only goals the IK baseline can reach are used.
R_RANGE, YAW_RANGE, Z_RANGE = (0.12, 0.30), (-math.pi / 2, math.pi / 2), (-0.02, 0.20)
IK_PITCHES = [math.radians(p) for p in range(90, -1, -5)]


def ik_baseline(p):
    """Same rule as the scripted demo: first gripper pitch from 90 deg (vertical) down that passes the real limits."""
    for pitch in IK_PITCHES:
        try:
            q = M.omx_ik.ik(*p, yaw=0.0, pitch=pitch)
        except ValueError:
            continue
        q = list(q)
        q[4] = 0.0      # joint5 fixed (the reach task does not care about the finger yaw)
        return np.array(q), pitch
    return None, None


def sample_goal(rng):
    while True:
        r, yaw, z = rng.uniform(*R_RANGE), rng.uniform(*YAW_RANGE), rng.uniform(*Z_RANGE)
        p = np.array([M.omx_ik.J1[0] + r * math.cos(yaw), M.omx_ik.J1_Y + r * math.sin(yaw), z])
        q, _ = ik_baseline(p)
        if q is not None:
            # q5 = 0 changes the tool y offset direction a little; use the exact FK point of the IK pose as the goal
            return np.array(M.omx_ik.fk(q))


class ReachEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, torque_penalty=True, init_noise=0.15, dr=False):
        self.m = M.load()
        self.d = mujoco.MjData(self.m)
        self.tool = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'tool')
        self.goal_site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'goal')
        self.arm_geoms = {mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, n)
                          for n in ('g_link1', 'g_link2', 'g_link3', 'g_link4', 'g_link5', 'pad1', 'pad2')}
        self.w_t = W_T if torque_penalty else 0.0
        self.init_noise = init_noise
        # dr (domain randomisation, 11-06): the first policy fitted the training servo's sag and lag and missed by
        # ~9 cm in Webots, whose servo follows the command exactly. With dr every episode draws a servo stiffness of
        # 1-10x (log-uniform), damping x sqrt, so the policy cannot rely on one servo response.
        self.dr = dr
        self.kp0 = self.m.actuator_gainprm[:5, 0].copy()
        self.kv0 = self.m.actuator_biasprm[:5, 2].copy()
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (11,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (4,), np.float32)
        self.goal = np.zeros(3)

    # -- helpers
    def tool_pos(self):
        return self.d.site_xpos[self.tool].copy()

    def shoulder_torque(self):
        return float(self.d.actuator_force[1])

    def arm_contacts(self):
        n = 0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if c.geom1 in self.arm_geoms or c.geom2 in self.arm_geoms:
                n += 1
        return n

    def _obs(self):
        return np.concatenate([self.d.qpos[:4], 0.1 * self.d.qvel[:4], self.goal]).astype(np.float32)

    def set_goal(self, g):
        self.goal = np.asarray(g, dtype=float)
        self.m.site_pos[self.goal_site] = self.goal

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.m, self.d)
        if self.dr:
            k = math.exp(self.np_random.uniform(0.0, math.log(10.0)))
            self.m.actuator_gainprm[:5, 0] = self.kp0 * k
            self.m.actuator_biasprm[:5, 1] = -self.kp0 * k
            self.m.actuator_biasprm[:5, 2] = self.kv0 * math.sqrt(k)
        q0 = HOME.copy()
        q0[:4] += self.np_random.uniform(-self.init_noise, self.init_noise, 4)
        q0 = np.clip(q0, LO, HI)
        self.d.qpos[:5] = q0
        self.d.ctrl[:5] = q0
        self.cmd = q0.copy()
        g = (options or {}).get('goal')
        self.set_goal(g if g is not None else sample_goal(self.np_random))
        mujoco.mj_forward(self.m, self.d)
        self.t = 0
        return self._obs(), {}

    def apply_cmd(self, cmd):
        self.cmd = np.clip(cmd, LO, HI)
        self.d.ctrl[:5] = self.cmd
        for _ in range(SUBSTEPS):
            mujoco.mj_step(self.m, self.d)

    def step(self, a):
        a = np.clip(np.asarray(a, dtype=float), -1, 1)
        cmd = self.cmd.copy()
        cmd[:4] += DQ * a
        self.apply_cmd(cmd)
        self.t += 1
        dist = float(np.linalg.norm(self.tool_pos() - self.goal))
        tau2 = self.shoulder_torque()
        nc = self.arm_contacts()
        r = -W_D * dist - W_A * float(a @ a) - self.w_t * (tau2 / 1.5) ** 2 - W_C * (nc > 0)
        r += 1.0 * (dist < 0.01) + 0.5 * (dist < 0.02)
        info = {'dist': dist, 'tau2': tau2, 'contacts': nc}
        return self._obs(), r, False, self.t >= EP_LEN, info
