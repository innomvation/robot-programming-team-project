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
import subprocess
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ts_rl import model as M  # noqa: E402
from ts_rl.np_policy import NpPolicy  # noqa: E402

PERIOD, N_STEPS = 0.05, 150
DQ = float(os.environ.get('DQ', '0.05'))      # must match the policy's training --dq
SPEED = float(os.environ.get('SPEED', '1'))   # BT arm moves after the handoff this many times faster
DRIVE_V = os.environ.get('DRIVE_V', '0.10')         # LIMO speed while carrying (m/s)
DRIVE_ACC = os.environ.get('DRIVE_ACC', '0.10')     # and its ramp (m/s^2)
OVERLAP = os.environ.get('OVERLAP', '0') == '1'      # drive while the arm swings to the side
HANDOFF_TILT = float(os.environ.get('HANDOFF_TILT', '35'))  # hand over once lifted, even if still swinging
SETTLE_S = float(os.environ.get('SETTLE_S', '1.5'))        # then hold still up to this long for the swing to die
GRIP_ASSIST = float(os.environ.get('GRIP_ASSIST', '0.45'))  # once the fingers stop on the cup, squeeze this much
                                                             # below where they stopped and never open again (0 = off)
HANDOFF_DZ = float(os.environ.get('HANDOFF_DZ', '0.015'))  # hand over once the cup is this high (m) ...
HANDOFF_N = int(os.environ.get('HANDOFF_N', '2'))           # ... for this many steps (11-07: 3 cm x 10 steps let the
                                                            # policy fling the cup to 20 cm and it swung)
LEAD = float(os.environ.get('LEAD', '0.05'))  # policy command horizon (s). 0.1 looked smoother but lost cups (11-06: 2/5)
# CAM="BIAS,NOISE,HIDE" (e.g. 0.01,0.003,0.06): the policy sees a camera-like cup estimate as in training with
# train_gpu.py --cam (gpu_cup_env.py): per-run offset N(0, BIAS) per axis, frame jitter N(0, NOISE), a new frame every
# 2 steps, 2 steps old, frozen while the tool is within HIDE of the cup, cup axis reported upright. CAM_SEED picks
# the offset. The BT part (handoff, place) still uses the true cup state.
CAM = [float(x) for x in os.environ['CAM'].split(',')] if os.environ.get('CAM') else None
# WRIST_CAM=1: the policy gets the cup position from ONE wrist-camera image taken at the look pose (arm turned to the
# cups, before the policy starts), computed by wrist_cup_locate.py (known cup size + known height), never updated, cup
# axis reported upright. The camera pose comes from cup_probe (= perfect FK). The BT part still uses the true state.
WRIST_CAM = os.environ.get('WRIST_CAM', '0') == '1'
# BT_BLIND=1 (with WRIST_CAM=1): the BT part decides only from what the robot itself measures: the tool point from
# the joint angles (omx_ik.fk), the gripper opening and the wrist-camera cup estimate. The true cup state is then
# used only to grade the run (RESULT / PLACE lines). Changes: a grasp = the fingers stay open wider than commanded
# (blocked by the cup); lift = how far the TOOL rose since then; handoff without the tilt check; a fixed settle wait;
# where the cup sits in the hand = camera estimate minus the tool at the grasp. The cup spot on the table is still
# given (in the full system it comes from the table pose on the map).
BT_BLIND = os.environ.get('BT_BLIND', '0') == '1'
# WRIST_RES=320x240: shrink the wrist image before locating the cup (to try a lower-resolution camera; in the sim
# 320x240 and 160x120 were as accurate as 640x480, report 4-11). Default: the camera's own resolution (640x480).
_wr = os.environ.get('WRIST_RES', 'full')
WRIST_RES = None if _wr == 'full' else tuple(int(v) for v in _wr.split('x'))
SETTLE_BLIND = float(os.environ.get('SETTLE_BLIND', '0.6'))
CAM_EVERY, CAM_DELAY = 2, 2
HOME = [0.0, -1.0, 0.7, 0.9, 0.0]
LO = np.array([l for l, _ in M.LIMITS])
HI = np.array([h for _, h in M.LIMITS])
NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
AX = np.array([M.omx_ik.J1[0], M.omx_ik.J1_Y, 0.0])


class Runner(Node):
    def __init__(self, pol, out, rot):
        super().__init__('rl_cup_runner', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pol, self.out, self.rot = pol, out, rot
        self.cam_rng = np.random.default_rng(int(os.environ.get('CAM_SEED', '0')))
        self.cam_k, self.cam_buf, self.cam_est = 0, None, None
        c, s = math.cos(-rot), math.sin(-rot)
        self.R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])     # base frame -> policy frame
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.reset_pub = self.create_publisher(Empty, '/rl_cup/reset', 10)
        self.create_subscription(JointState, '/joint_states', self.js, 10)
        self.create_subscription(Float64MultiArray, '/rl_cup/state', self.cs, 10)
        self.img, self.wrist_est = None, None
        if WRIST_CAM:
            from sensor_msgs.msg import Image
            self.create_subscription(Image, '/camera1/image_raw', lambda m: setattr(self, 'img', m), 5)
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

    def cam(self, cup, tool):
        """camera-like estimate of the cup position (base frame), one call per policy step"""
        bias, noise, hide = CAM
        if self.cam_buf is None:
            self.cam_b = self.cam_rng.normal(0, bias, 3)
            self.cam_buf = [cup.copy()] * (CAM_DELAY + 1)
            self.cam_est = cup + self.cam_b + self.cam_rng.normal(0, noise, 3)
        else:
            self.cam_k += 1
            self.cam_buf = [cup.copy()] + self.cam_buf[:-1]
            if self.cam_k % CAM_EVERY == 0 and np.linalg.norm(tool - cup) > hide:
                self.cam_est = self.cam_buf[-1] + self.cam_b + self.cam_rng.normal(0, noise, 3)
        return self.cam_est.copy(), np.array([0.0, 0.0, 1.0])

    def tool_fk(self):
        return np.array(M.omx_ik.fk(list(self.q[:5])))

    def wrist_look(self):
        """cup position from wrist-camera images at the look pose (mean of 3 frames)"""
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import wrist_cup_locate as L
        est, t_last = [], None
        while rclpy.ok() and len(est) < 3:
            rclpy.spin_once(self, timeout_sec=0.05)
            m = self.img
            if m is None or m.header.stamp == t_last or self.state is None or len(self.state) < 28:
                continue
            t_last = m.header.stamp
            rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
            if m.encoding.lower().startswith('bgr'):
                rgb = rgb[..., ::-1]
            if WRIST_RES:                                   # e.g. 320x240: a lower-resolution camera
                from PIL import Image as PI
                rgb = np.asarray(PI.fromarray(np.ascontiguousarray(rgb)).resize(WRIST_RES, PI.BOX))
            r = L.locate(rgb, list(self.state))
            if r is not None:
                est.append(r['est'])
        self.wrist_est = np.mean(est, 0)
        err = (self.wrist_est - self.state[1:4]) * 1e3
        print('WRIST_CAM estimate %s, error mm %s' % (np.round(self.wrist_est, 4), np.round(err, 1)), flush=True)

    def obs(self):
        st = self.state
        cup, up, tool = st[1:4], st[4:7], st[7:10]
        if CAM:
            cup, up = self.cam(np.asarray(cup), np.asarray(tool))
        if self.wrist_est is not None:
            cup, up = self.wrist_est, np.array([0.0, 0.0, 1.0])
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
        if WRIST_CAM:
            self.wrist_look()
        cmd = np.array(home)
        z0 = self.state[3]
        rows, nxt = [], self.now()
        # HANDOFF=1: what a BT would do. Once the cup is up (>= 3 cm, upright < 15 deg) for 10 steps, stop the policy,
        # keep the gripper at its tightest command so far, and do a slow 'carry' move with joint1 (CARRY rad over 3 s).
        handoff, carry = os.environ.get('HANDOFF', '0') == '1', float(os.environ.get('CARRY', '-0.6'))
        place = handoff and os.environ.get('PLACE', '0') == '1'      # PLACE=1: after the handoff run place() instead
        up_n, k_hand, g_min, g, grip_lock = 0, None, 1.0, 0.7, False
        self.hold = None   # BT_BLIND: (tool point, step) when the fingers first stayed blocked by the cup
        g_sq, g_hist = None, []   # grip assist: squeeze target once the fingers stalled on the cup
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
                # Webots 11-07: the policy starts lifting ~0.1 s after it starts closing, with the fingers stopped on
                # the cup at ~0.60 and only 0.35 commanded; the cup then swings or slips. Squeeze once contact is seen.
                g_hist = (g_hist + [self.g])[-2:]
                stalled = len(g_hist) == 2 and abs(g_hist[1] - g_hist[0]) < 0.015   # fingers not moving for 50 ms
                if GRIP_ASSIST > 0 and g_sq is None and stalled and self.g < 0.68 and self.g - g > 0.03:
                    g_sq = max(-0.05, self.g - GRIP_ASSIST)
                    print('GRIP assist at step %d: fingers stopped at %.2f, squeeze to %.2f' % (k, self.g, g_sq))
                if g_sq is not None:
                    g = min(g, g_sq)
                self.send(cmd, LEAD, g)        # LEAD > PERIOD: the next command arrives before the arm stops
            st = self.state
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, st[6]))))
            g_min = min(g_min, g)
            if BT_BLIND:
                blocked = self.g - g > 0.15                       # fingers held open by the cup
                if blocked and self.hold is None:
                    self.hold = (self.tool_fk(), k)
                elif not blocked and self.hold is not None and k_hand is None and not grip_lock:
                    self.hold = None                              # let go again before lifting: not a grasp
                lift = self.tool_fk()[2] - self.hold[0][2] if self.hold is not None else 0.0
                grip_lock = grip_lock or (blocked and lift >= 0.01)
                up_n = up_n + 1 if (self.hold is not None and lift >= HANDOFF_DZ) else 0
            else:
                # lock only on a real grasp: cup 1 cm up AND the fingers are blocked by the cup (actual > command by 0.15 rad)
                grip_lock = grip_lock or (st[3] - z0 >= 0.01 and self.g - g > 0.15)
                up_n = up_n + 1 if (st[3] - z0 >= HANDOFF_DZ and tilt < HANDOFF_TILT) else 0
            if handoff and k_hand is None and up_n >= HANDOFF_N:
                k_hand = k
                print('HANDOFF at step %d (policy stopped, gripper held at %.3f, carry joint1 %+.2f rad)' % (k, g_min, carry))
            rows.append([k, round(self.now(), 3), round(st[3] - z0, 4), round(tilt, 1), round(self.g, 3), round(g, 3),
                         *np.round(self.q, 3)])
            if place and k_hand is not None:
                break
        if place:
            self.place_result = 'PLACE skipped (no handoff)' if k_hand is None else self.place(cmd, g_min, z0, rows, k + 1)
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
        if place:
            print(self.place_result, flush=True)

    def send_traj(self, seq, g):
        """The whole move as ONE trajectory (a point every PERIOD): the controller blends through the points instead
        of stopping at each 50 ms command (that stop-and-go looked like a hand tremor)."""
        msg = JointTrajectory()
        msg.joint_names = NAMES
        for i, q in enumerate(seq):
            M.omx_ik.check_limits(list(q))
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            t = PERIOD * (i + 1)
            p.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)))
            msg.points.append(p)
        self.arm.publish(msg)
        self.grip.publish(Float64MultiArray(data=[float(g), -float(g)]))

    def play(self, seq, g, z0, rows, k):
        """Play joint poses at 20 Hz (one trajectory) with gripper g, log like the policy loop. Returns the next step."""
        self.send_traj(seq, g)
        nxt = self.now()
        for q in seq:
            while rclpy.ok() and self.now() < nxt:
                rclpy.spin_once(self, timeout_sec=0.005)
            nxt += PERIOD
            st = self.state
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, st[6]))))
            rows.append([k, round(self.now(), 3), round(st[3] - z0, 4), round(tilt, 1), round(self.g, 3), round(g, 3),
                         *np.round(self.q, 3)])
            k += 1
        return k

    def place(self, cmd, g_hold, z0, rows, k):
        """BT part after the RL lift (the same steps as the cup demo, cups.py): raise the cup to the carry height, swing
        to the right (joint1 -90 deg) along an arc, drive place_dx 0.5 m (drive_distance.py 0.10 m/s, 0.10 m/s^2),
        go above the cup spot on the table, down until the rim is place_drop 4 mm above the top, open to release_cmd
        RELEASE (0.70 = real gripper_open_max), back up. The gripper keeps the RL pitch (q2+q3+q4) and q5 = 0; every pose goes through omx_ik (limits)."""
        K = M.omx_ik
        # the policy lifts fast and the cup swings 20-30 deg between the fingers in Webots (11-07); hold the arm still
        # until it hangs upright (< 10 deg for 0.2 s) before measuring how it is held
        t0, calm = self.now(), 0
        if BT_BLIND:
            self.wait(SETTLE_BLIND)          # cannot see the cup swing: wait a fixed time
        while not BT_BLIND and rclpy.ok() and self.now() - t0 < SETTLE_S and calm < 4:
            self.wait(PERIOD)
            calm = calm + 1 if math.degrees(math.acos(max(-1.0, min(1.0, self.state[6])))) < 10 else 0
        print('place: settled %.2f s, tilt %.0f deg (true, for the log)' % (self.now() - t0, math.degrees(math.acos(max(-1.0, min(1.0, self.state[6]))))))
        st = self.state
        pitch = float(cmd[1] + cmd[2] + cmd[3])
        if BT_BLIND and self.hold is not None and self.wrist_est is not None:
            # the cup sits in the hand where the camera saw it relative to the tool at the grasp (upright, no slip)
            tool_h = self.hold[0]
            tool = self.tool_fk()
            off = tool_h[2] - (self.wrist_est[2] - 0.046)            # tool height above the rim, as grasped
            d0 = self.wrist_est[:2] - tool_h[:2]                      # rim centre = cup centre (upright)
            print('place: BT_BLIND hold at step %d, tool %s, off %.3f, cup from tool %s' % (
                self.hold[1], np.round(tool_h, 3), off, np.round(d0, 3)))
        else:
            tool, cen, up = st[7:10].copy(), st[1:4].copy(), st[4:7].copy()
            off = tool[2] - (cen[2] - 0.046 * up[2])           # tool height above the cup rim, as grasped
            # where the cup will touch the table (rim centre) from the tool, horizontally. The rim, not the centre: a
            # cup held tilted (~20 deg) has its centre ~1.5 cm to the side of its rim (11-07: placed 16-17 mm off)
            ref = cen - 0.046 * up if os.environ.get('PLACE_REF', 'rim') == 'rim' else cen
            d0 = ref[:2] - tool[:2]
        q1h = float(cmd[0])
        zc = float(os.environ.get('PLACE_RIM_CARRY', '0.03')) + off
        # the top cup of the pyramid starts ~9 cm higher: never carry it LOWER than where it was grasped (+2 cm),
        # or the swing hits the two bottom cups (11-07: tilted 34 deg)
        zc0, zc = zc, max(zc, float(tool[2]) + float(os.environ.get('CARRY_UP', '0.02')))
        P = lambda x, y, z: np.array(K.ik_q5(x, y, z, 0.0, pitch))  # noqa: E731
        S = lambda n: max(4, int(round(n / SPEED)))  # noqa: E731  (steps of 50 ms)
        # minimum-jerk timing (Flash & Hogan 1985): start and stop with zero velocity and acceleration, so the cup
        # does not swing at the ends of a move
        mj = lambda n: [10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5 for u in np.linspace(0, 1, n + 1)[1:]]  # noqa: E731
        lin = lambda a, b, n: [a + (b - a) * f for f in mj(n)]  # noqa: E731
        # the policy sometimes swings joint1 far after lifting (up to the 2.6 rad limit): lift at joint1 <= 2.4
        r0 = math.hypot(tool[0] - K.J1[0], tool[1] - K.J1_Y)
        a0 = min(max(math.atan2(tool[1] - K.J1_Y, tool[0] - K.J1[0]), -2.4), 2.4)
        # swing to the right: min-jerk peak speed is 1.875 x the mean, keep joint1 under ARC_W rad/s (11-07: at ~3
        # rad/s the cup slipped out). The swing runs while the LIMO drives (OVERLAP=1), so it costs little time.
        n_arc = max(S(80), int(math.ceil(1.875 * abs(-math.pi / 2 - a0) / float(os.environ.get('ARC_W', '1.0')) / PERIOD)))
        while True:                                   # highest carry height the arm can reach along the whole swing
            try:
                q_up = P(K.J1[0] + r0 * math.cos(a0), K.J1_Y + r0 * math.sin(a0), zc)
                arc = [P(K.J1[0] + r0 * math.cos(a), K.J1_Y + r0 * math.sin(a), zc)
                       for a in q_up[0] + (-math.pi / 2 - q_up[0]) * np.array(mj(n_arc))]
                break
            except ValueError:
                if zc - 0.01 < zc0 - 1e-6:
                    return 'PLACE FAIL (no reachable carry height)'
                zc -= 0.01
        print('place: carry height %.3f (asked %.3f), swing %.1f s' % (zc, max(zc0, float(tool[2]) + 0.02), n_arc * PERIOD))
        try:
            # LIFT_S: first lift off the pyramid (s). 1.5 s was not better than 0.75 s (11-07: 5/6 vs 6/6), the turn of
            # the cup between the fingers comes from where it is pinched, not from the lift speed
            n_lift = int(float(os.environ['LIFT_S']) / PERIOD) if os.environ.get('LIFT_S') else S(30)
            k = self.play(lin(np.array(cmd), q_up, n_lift), g_hold, z0, rows, k)
            env = dict(os.environ, DRIVE_ACC=DRIVE_ACC, ROBOT_MODE='sim')   # never the real robot from this test
            drv_cmd = [sys.executable, os.path.join(os.path.dirname(K.__file__), 'drive_distance.py'), '0.5', DRIVE_V]
            if OVERLAP:
                drv = subprocess.Popen(drv_cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            k = self.play(arc, g_hold, z0, rows, k)
            self.wait(0.5 / SPEED)
            print('place: before drive LIMO world %s, cup dz %.3f' % (np.round(self.state[13:16], 3), self.state[3] - z0))
            if OVERLAP:
                out_s = drv.communicate(timeout=60)[0]
            else:
                out_s = subprocess.run(drv_cmd, env=env, capture_output=True, text=True, timeout=60).stdout
            print('drive:', (out_s.strip().splitlines() or ['?'])[-1])
            self.state = None
            while rclpy.ok() and self.state is None:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.wait(1.0 / SPEED)
            st = self.state
            print('place: after drive LIMO world %s, cup dz %.3f' % (np.round(st[13:16], 3), st[3] - z0))
            spot = st[10:13].copy()
            a = float(arc[-1][0]) - q1h
            d = np.array([math.cos(a) * d0[0] - math.sin(a) * d0[1], math.sin(a) * d0[0] + math.cos(a) * d0[1]])
            tx, ty = spot[0] - d[0], spot[1] - d[1]
            print('place: pitch %.3f off %.3f zc %.3f spot %s tool %s d %s -> tool target %.3f %.3f' % (
                pitch, off, zc, np.round(spot, 3), np.round(st[7:10], 3), np.round(d, 3), tx, ty))
            print('place: LIMO world %s' % np.round(st[13:16], 3))
            t_now = self.tool_fk() if BT_BLIND else st[7:10]
            over = [P(t_now[0] + (tx - t_now[0]) * f, t_now[1] + (ty - t_now[1]) * f, zc) for f in mj(S(40))]
            k = self.play(over, g_hold, z0, rows, k)
            zp = spot[2] + 0.004 + off
            down = [P(tx, ty, zc + (zp - zc) * f) for f in mj(S(40))]
            k = self.play(down, g_hold, z0, rows, k)
            # open wide: the top cup is gripped at its wide part, the fingers already stand at ~0.60 (11-07: 0.60 never
            # opened them and the cup came back up with the hand)
            rel = float(os.environ.get('RELEASE', '0.70'))   # real cap: robot_io.yaml gripper_open_max 0.70
            k = self.play([down[-1]] * S(20), rel, z0, rows, k)
            k = self.play(list(reversed(down)), rel, z0, rows, k)
        except ValueError as e:
            return 'PLACE FAIL (IK / joint limit: %s)' % e
        took = self.now() - rows[0][1]              # policy start -> hand out of the cup
        self.wait(2.0)
        st = self.state
        cen, up, spot = st[1:4], st[4:7], st[10:13]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))
        rim_gap = (cen[2] - 0.046 * up[2]) - spot[2]
        err = 1000 * math.hypot(cen[0] - spot[0], cen[1] - spot[1])
        ok = tilt < 10 and abs(rim_gap) < 0.01 and err < 20
        return 'PLACE %s: cup centre %.0f mm from the cup spot, tilt %.0f deg, rim %.0f mm above the table top, %.1f s' % (
            'PASS' if ok else 'FAIL', err, tilt, 1000 * rim_gap, took)


def main():
    rot = math.radians(float(sys.argv[3])) if len(sys.argv) > 3 else math.pi / 2
    rclpy.init()
    node = Runner(NpPolicy(sys.argv[1]), sys.argv[2], rot)
    try:
        if os.environ.get('LOOP', '0') == '1':
            # endless replay in one Webots session: run, arm home, drive back 0.5 m, cup back on the holder, again
            base_out, i, x_start = node.out, 0, None
            while rclpy.ok():
                i += 1
                node.out = base_out.replace('.csv', '_%03d.csv' % i)
                print('=== round %d' % i, flush=True)
                while rclpy.ok() and node.state is None:
                    rclpy.spin_once(node, timeout_sec=0.1)
                x_start = node.state[13] if x_start is None else x_start
                node.run()
                home = list(HOME)
                home[0] += node.rot
                node.send(home, 3.0, 0.7)
                node.wait(3.5)
                node.state = None
                while rclpy.ok() and node.state is None:
                    rclpy.spin_once(node, timeout_sec=0.1)
                back = x_start - node.state[13]          # drive back only as far as the LIMO actually went
                if abs(back) > 0.01:
                    subprocess.run([sys.executable, os.path.join(os.path.dirname(M.omx_ik.__file__), 'drive_distance.py'),
                                    '%.3f' % back, '0.10'], env=dict(os.environ, DRIVE_ACC='0.10', ROBOT_MODE='sim'),
                                   capture_output=True, timeout=60)
                node.reset_pub.publish(Empty())
                node.state = None
                node.wait(2.0)
        else:
            node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
