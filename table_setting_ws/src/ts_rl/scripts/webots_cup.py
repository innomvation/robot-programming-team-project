#!/usr/bin/env python3
"""Run the exported cup-lift policy (numpy, deterministic) in the Webots paper-cup demo world through ROS 2.

The policy was trained with the cup in front of the robot (joint1 near 0). In the demo the cups are on the left
(joint1 near +90 deg), so the observation is turned by ROT about the joint1 axis (positions, the cup axis and joint1);
the arm itself has the same reach in every joint1 direction (the LIMO body and the holder are not turned).
Cup state comes from controllers/cup_probe (/rl_cup/state, ground truth, no camera). 20 Hz, 150 steps (7.5 s), then
0.5 s more. Arm: /arm_controller/joint_trajectory (each command passes omx_ik.check_limits), gripper:
/gripper_controller/commands [g, -g].
usage: webots_cup.py POLICY_NPZ OUT_CSV [ROT_DEG]"""
import csv
import math
import os
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl import model as M  # noqa: E402
from ts_rl.np_policy import NpPolicy  # noqa: E402

DQ, PERIOD, N_STEPS = 0.05, 0.05, 150
HOME = [0.0, -1.0, 0.7, 0.9, 0.0]
LO = np.array([l for l, _ in M.LIMITS])
HI = np.array([h for _, h in M.LIMITS])
NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
AX = np.array([M.omx_ik.J1[0], M.omx_ik.J1_Y, 0.0])


class Runner(Node):
    def __init__(self, pol, out, rot):
        super().__init__('rl_cup_runner', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pol, self.out, self.rot = pol, out, rot
        c, s = math.cos(-rot), math.sin(-rot)
        self.R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])     # base frame -> policy frame
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.js, 10)
        self.create_subscription(Float64MultiArray, '/rl_cup/state', self.cs, 10)
        self.q = self.g = self.state = self.prev = None
        self.qd = np.zeros(4)

    def js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in NAMES + ['gripper_joint_1']):
            return
        q = np.array([m.position[idx[n]] for n in NAMES])
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.prev is not None and t - self.prev[0] > 1e-4:
            self.qd = (q[:4] - self.prev[1][:4]) / (t - self.prev[0])
        self.prev = (t, q)
        self.q, self.g = q, m.position[idx['gripper_joint_1']]

    def cs(self, m):
        self.state = np.array(m.data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, s):
        t0 = self.now()
        while rclpy.ok() and self.now() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, q, t, g):
        M.omx_ik.check_limits(list(q))
        msg = JointTrajectory()
        msg.joint_names = NAMES
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points = [p]
        self.arm.publish(msg)
        self.grip.publish(Float64MultiArray(data=[float(g), -float(g)]))

    def obs(self):
        st = self.state
        cup, up, tool = st[1:4], st[4:7], st[7:10]
        P = lambda p: self.R @ (p - AX) + AX  # noqa: E731
        cup_p, up_p, tool_p = P(cup), self.R @ up, P(tool)
        grasp = cup_p + up_p * (0.046 - 0.016)
        q = self.q[:4].copy()
        q[0] -= self.rot
        return np.concatenate([q, 0.1 * self.qd, [self.g], tool_p, cup_p, up_p, grasp - tool_p])

    def run(self):
        while rclpy.ok() and (self.q is None or self.state is None or self.now() <= 0):
            rclpy.spin_once(self, timeout_sec=0.1)
        home = list(HOME)
        home[0] += self.rot
        self.wait(1.0)
        self.send(home, 3.0, 0.7)
        self.wait(4.0)
        cmd = np.array(home)
        z0 = self.state[3]
        rows, nxt = [], self.now()
        # HANDOFF=1: what a BT would do. Once the cup is up (>= 3 cm, upright < 15 deg) for 10 steps, stop the policy,
        # keep the gripper at its tightest command so far, and do a slow 'carry' move with joint1 (CARRY rad over 3 s).
        handoff, carry = os.environ.get('HANDOFF', '0') == '1', float(os.environ.get('CARRY', '-0.6'))
        up_n, k_hand, g_min, g, grip_lock = 0, None, 1.0, 0.7, False
        for k in range(N_STEPS + (80 if handoff else 10)):
            while rclpy.ok() and self.now() < nxt:
                rclpy.spin_once(self, timeout_sec=0.005)
            nxt += PERIOD
            if k_hand is not None:
                c = cmd.copy()
                c[0] += carry * min(1.0, (k - k_hand) / 60.0)
                self.send(c, PERIOD, g_min)
                g = g_min
            elif k < N_STEPS:
                a = self.pol(self.obs())
                cmd[:4] = np.clip(cmd[:4] + DQ * a[:4], LO[:4], HI[:4])
                g = 0.35 + 0.4 * float(a[4])
                if handoff and grip_lock:
                    g = min(g, g_min)          # cup is off the holder: the gripper may close more but never open again
                self.send(cmd, PERIOD, g)
            st = self.state
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, st[6]))))
            g_min = min(g_min, g)
            # lock only on a real grasp: cup 1 cm up AND the fingers are blocked by the cup (actual > command by 0.15 rad)
            grip_lock = grip_lock or (st[3] - z0 >= 0.01 and self.g - g > 0.15)
            up_n = up_n + 1 if (st[3] - z0 >= 0.03 and tilt < 15) else 0
            if handoff and k_hand is None and up_n >= 10:
                k_hand = k
                print('HANDOFF at step %d (policy stopped, gripper held at %.3f, carry joint1 %+.2f rad)' % (k, g_min, carry))
            rows.append([k, round(self.now(), 3), round(st[3] - z0, 4), round(tilt, 1), round(self.g, 3), round(g, 3),
                         *np.round(self.q, 3)])
        with open(self.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['k', 't', 'dz', 'tilt_deg', 'grip', 'grip_cmd', 'q1', 'q2', 'q3', 'q4', 'q5'])
            w.writerows(rows)
        dz = np.array([r[2] for r in rows])
        run_, best = 0, 0
        for v in dz:
            run_ = run_ + 1 if v >= 0.03 else 0
            best = max(best, run_)
        print('RESULT max_dz %.1f cm, longest >=3 cm %.2f s, final dz %.1f cm, max tilt %.0f deg -> %s' % (
            100 * dz.max(), best * PERIOD, 100 * dz[-1], max(r[3] for r in rows), 'PASS' if best >= 20 else 'FAIL'))


def main():
    rot = math.radians(float(sys.argv[3])) if len(sys.argv) > 3 else math.pi / 2
    rclpy.init()
    node = Runner(NpPolicy(sys.argv[1]), sys.argv[2], rot)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
