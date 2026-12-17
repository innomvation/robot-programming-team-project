#!/usr/bin/env python3
"""팔을 작은 걸음으로 움직이며 걸음마다 실제 관절 각도를 확인한다 (실물 OMX-F 팔로워, 컨테이너 안에서 실행).

왜: 실물에서 팔이 물체에 막혔는데 명령을 계속 보내 어깨 ID 12가 과부하(0x20)로 꺼졌다 (2026-11-07, 이슈 #36).
그래서 한 번에 큰 동작을 보내지 않고, 걸음마다 실제 각도(/arm_controller/controller_state feedback)와 명령의 차이를 본다.
차이가 TOL을 넘으면 = 어딘가에 막힘 → 지금 실제 자세에서 멈추고(힘 빼기), 지나온 걸음을 거꾸로 밟아 빠진다.

사용 (컨테이너 안, Jazzy):
  python3 safe_arm.py "A [q1,q2,q3,q4,q5] | A [...] | G 0.30 | A [...]"
    A = 팔 목표(rad, joint1..5), G = 그리퍼(gripper_joint_1, + = 벌림)
  환경변수: TOPIC(/leader/joint_trajectory) STEP(0.04 rad) DT(0.25 s) TOL(0.10 rad) BACK(12 걸음) DRY_RUN=1
종료 코드: 0 = 끝까지 감, 3 = 막혀서 멈추고 빠짐, 2 = 관절 상태를 못 읽음
"""
import json, os, sys, time

import rclpy
from rclpy.node import Node
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
TOPIC = os.environ.get('TOPIC', '/leader/joint_trajectory')
STEP = float(os.environ.get('STEP', '0.04'))
DT = float(os.environ.get('DT', '0.25'))
TOL = float(os.environ.get('TOL', '0.10'))
TOL_WRIST = float(os.environ.get('TOL_WRIST', '0.18'))
VMAX = float(os.environ.get('VMAX', '0.35'))   # 가장 많이 도는 관절의 평균 속도 (rad/s)


def mj(s):
    """최소 저크 보간 0..1 (출발·정지가 부드럽다)"""
    return s * s * s * (10 - 15 * s + 6 * s * s)
BACK = int(os.environ.get('BACK', '12'))
DRY = os.environ.get('DRY_RUN', '0') == '1'
# 실물 팔 관절 한계 (docs/setup/limo_omx_teleop.md, omx_ik.LIMITS 와 같음)
LIM = [(-2.6047, 2.6047), (-1.6843, 1.6582), (-1.5708, 1.6751), (-1.8224, 1.5217), (-3.1416, 3.1401)]


class SafeArm(Node):
    def __init__(self):
        super().__init__('safe_arm')
        self.q = None
        self.g = None
        # 실제 각도는 팔 컨트롤러의 feedback 에서만 읽는다. /joint_states 에는 LIMO 쪽 joint_state_publisher 가
        # 팔 관절을 모두 0 으로 내보내는 메시지가 섞여 있다 (2026-11-07 이 때문에 팔이 0 자세로 움직임)
        self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', self.cs, 10)
        self.create_subscription(JointState, '/joint_states', self.js, 10)
        self.pub = self.create_publisher(JointTrajectory, TOPIC, 10)

    def cs(self, m):
        d = dict(zip(m.joint_names, m.feedback.positions))
        if all(k in d for k in ARM):
            self.q = [d[k] for k in ARM]
            self.g = d.get('gripper_joint_1', self.g)

    def js(self, m):
        pass   # 쓰지 않음 (위 설명)

    def spin(self, s):
        t = time.time()
        while time.time() - t < s:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send_path(self, names, pts, times):
        msg = JointTrajectory()
        msg.joint_names = list(names)
        for q, t in zip(pts, times):
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            msg.points.append(p)
        self.pub.publish(msg)

    def send(self, names, pos, t):
        if DRY:
            print('[DRY] %s %s in %.2f s' % (names, [round(v, 3) for v in pos], t), flush=True)
            return
        msg = JointTrajectory()
        msg.joint_names = list(names)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in pos]
        p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points = [p]
        self.pub.publish(msg)


def main():
    plan = [s.strip() for s in sys.argv[1].split('|') if s.strip()]
    rclpy.init()
    n = SafeArm()
    t0 = time.time()
    while n.q is None and time.time() - t0 < 5:
        n.spin(0.1)
    if n.q is None:
        print('STOP: 팔 각도(controller_state)를 못 읽음', flush=True)
        sys.exit(2)
    # 궤적은 한 번만 보낸다 -> 팔 컨트롤러와 연결되기 전에 보내면 사라진다. 연결을 기다린다
    t0 = time.time()
    while n.pub.get_subscription_count() == 0 and time.time() - t0 < 5:
        n.spin(0.1)
    n.spin(0.5)
    path = [list(n.q)]                 # 지나온 명령 자세 (빠질 때 거꾸로 밟음)
    cmd = list(n.q)
    for s in plan:
        kind, arg = s.split(None, 1)
        if kind == 'G':
            g = float(arg.split()[0])
            n.send(['gripper_joint_1'], [g], 1.0)
            n.spin(1.3)
            print('그리퍼 명령 %.2f -> 실제 %s' % (g, 'n/a' if n.g is None else '%.2f' % n.g), flush=True)
            continue
        goal = json.loads(arg)
        for i, (lo, hi) in enumerate(LIM):
            if not lo <= goal[i] <= hi:
                print('STOP: joint%d=%.3f 한계 밖 [%.2f, %.2f]' % (i + 1, goal[i], lo, hi), flush=True)
                sys.exit(3)
        start = list(cmd)
        # 부드럽게: 한 구간을 이어진 궤적 하나로 보낸다 (최소 저크 = 천천히 출발·정지). 걸음마다 멈추지 않는다.
        T = max(1.0, max(abs(g - c) for g, c in zip(goal, start)) / VMAX)
        ref = lambda t: [c + (g - c) * mj(min(1.0, t / T)) for c, g in zip(start, goal)]
        if DRY:
            print('[DRY] %s -> %s in %.1f s' % ([round(v, 3) for v in start], [round(v, 3) for v in goal], T), flush=True)
            cmd = list(goal)
            continue
        n.send_path(ARM, [ref(T * i / 20) for i in range(1, 21)], [T * i / 20 for i in range(1, 21)])
        # 움직이는 동안 초당 20번: 실제 각도와 '지금 있어야 할 각도'의 차이. 넘는 상태가 0.4 s 이어지면 막힘.
        # 손목 joint4 는 원래 0.1~0.15 rad 덜 간다 (limo_omx_teleop.md) -> 허용 오차를 따로 둔다
        tol = [TOL, TOL, TOL, TOL_WRIST, TOL]
        t0 = time.time(); bad_since = None
        while time.time() - t0 < T + 1.0:
            n.spin(0.05)
            r = ref(time.time() - t0)
            over = [abs(a - c) - t for a, c, t in zip(n.q, r, tol)]
            if max(over) > 0:
                bad_since = bad_since or time.time()
                if time.time() - bad_since > 0.4:
                    w = max(range(5), key=lambda i: over[i])
                    print('STOP: 막힘 - joint%d 있어야 할 각도 %.3f 실제 %.3f. 지금 자세에서 멈추고 빠짐'
                          % (w + 1, r[w], n.q[w]), flush=True)
                    here = list(n.q)
                    n.send(ARM, here, 0.3)        # 실제 자세를 목표로 = 더 밀지 않음
                    n.spin(0.6)
                    Tb = max(1.0, max(abs(a - b) for a, b in zip(here, start)) / VMAX)   # 이 구간 출발 자세로 부드럽게
                    n.send_path(ARM, [[h + (s0 - h) * mj(i / 20) for h, s0 in zip(here, start)] for i in range(1, 21)],
                                [Tb * i / 20 for i in range(1, 21)])
                    n.spin(Tb + 0.5)
                    print('빠진 뒤 실제 %s' % [round(v, 3) for v in n.q], flush=True)
                    sys.exit(3)
            else:
                bad_since = None
            if time.time() - t0 > T and max(over) <= 0:
                break
        cmd = list(goal)
        print('도착 %s (명령과 최대 차이 %.3f)' % ([round(v, 3) for v in n.q],
              max(abs(a - g) for a, g in zip(n.q, goal))), flush=True)
    print('DONE', flush=True)


if __name__ == '__main__':
    main()
