#!/usr/bin/env python3
"""Run the exported Reach policy (numpy, deterministic) in the Webots LIMO + OMX-F sim through ROS 2.

Runs with the system ROS 2 Jazzy Python (no torch needed). Same loop as the MuJoCo env: 20 Hz, obs = joint1-4 position,
joint1-4 velocity x0.1 (finite difference of /joint_states, the Webots ros2_control exposes position only), goal;
command += DQ * action, clipped to the limits, then omx_ik.check_limits (a refused command stops the run).
Each goal: go to HOME (3 s), settle 1 s, 100 policy steps (5 s), settle 0.5 s. The tool point is measured by the
Webots supervisor (controllers/reach_probe) and matched by sim time afterwards (scripts/webots_reach_report.py).
usage: webots_reach.py POLICY_NPZ GOALS_CSV OUT_CSV [N] [ik]
  ik = IK baseline instead of the policy (same rate limit DQ per step, omx_ik.ik with the first passing pitch)
"""
import csv
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl import model as M  # noqa: E402  (only for omx_ik; does not import mujoco)
from ts_rl.np_policy import NpPolicy  # noqa: E402

DQ, PERIOD, N_STEPS = 0.05, 0.05, 100
HOME = [0.0, -1.0, 0.7, 0.9, 0.0]
LO = np.array([l for l, _ in M.LIMITS])
HI = np.array([h for _, h in M.LIMITS])
NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


def ik_q(g):
    for p in range(90, -1, -5):
        try:
            q = list(M.omx_ik.ik(*g, yaw=0.0, pitch=math.radians(p)))
        except ValueError:
            continue
        q[4] = 0.0
        return np.array(q)
    raise ValueError('IK: no pitch reaches %s' % g)


class Runner(Node):
    def __init__(self, pol, goals, out, ik=False):
        super().__init__('rl_reach_runner', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pol, self.goals, self.out, self.ik = pol, goals, out, ik
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.js, 10)
        self.q = None
        self.prev = None          # (t, q) for the velocity estimate
        self.qd = np.zeros(4)
        self.rows = []
        self.refused = 0

    def js(self, m):
        if not m.name:
            return
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in NAMES):
            return
        q = np.array([m.position[idx[n]] for n in NAMES])
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.prev is not None and t - self.prev[0] > 1e-4:
            self.qd = (q[:4] - self.prev[1][:4]) / (t - self.prev[0])
        self.prev = (t, q)
        self.q = q

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, s):
        t0 = self.now()
        while rclpy.ok() and self.now() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, q, t):
        M.omx_ik.check_limits(list(q))          # raises ValueError -> refused
        msg = JointTrajectory()
        msg.joint_names = NAMES
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points = [p]
        self.pub.publish(msg)

    def run(self):
        while rclpy.ok() and (self.q is None or self.now() <= 0):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.wait(2.0)
        for i, g in enumerate(self.goals):
            self.send(HOME, 2.0)
            self.wait(3.0)
            cmd = np.array(HOME)
            self.wait(1.0)
            t_start = self.now()
            ok = True
            nxt = t_start
            for k in range(N_STEPS):
                while rclpy.ok() and self.now() < nxt:
                    rclpy.spin_once(self, timeout_sec=0.005)
                nxt += PERIOD
                obs = np.concatenate([self.q[:4], 0.1 * self.qd, g])
                if self.ik:
                    a = np.clip((ik_q(g)[:4] - cmd[:4]) / DQ, -1, 1)
                else:
                    a = self.pol(obs)
                cmd[:4] = np.clip(cmd[:4] + DQ * a, LO[:4], HI[:4])
                try:
                    self.send(cmd, PERIOD)
                except ValueError as e:
                    self.refused += 1
                    ok = False
                    self.get_logger().error('refused: %s' % e)
                    break
            t_end = self.now()
            self.wait(0.5)
            fk = M.omx_ik.fk(list(self.q))
            self.rows.append([i, *np.round(g, 5), round(t_start, 3), round(t_end, 3), round(self.now(), 3),
                              *np.round(self.q, 4), *np.round(cmd, 4), *np.round(fk, 5), int(ok)])
            self.get_logger().info('goal %d done (fk err %.1f mm)' % (i, 1e3 * np.linalg.norm(np.array(fk) - g)))
        with open(self.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['i', 'gx', 'gy', 'gz', 't_start', 't_end', 't_meas', 'q1', 'q2', 'q3', 'q4', 'q5',
                        'c1', 'c2', 'c3', 'c4', 'c5', 'fk_x', 'fk_y', 'fk_z', 'ok'])
            w.writerows(self.rows)
        print('REFUSED %d' % self.refused)


def main():
    pol = NpPolicy(sys.argv[1])
    goals = [np.array([float(r['gx']), float(r['gy']), float(r['gz'])]) for r in csv.DictReader(open(sys.argv[2]))]
    n = int(sys.argv[4]) if len(sys.argv) > 4 else 10
    rclpy.init()
    node = Runner(pol, goals[:n], sys.argv[3], ik=len(sys.argv) > 5 and sys.argv[5] == 'ik')
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
