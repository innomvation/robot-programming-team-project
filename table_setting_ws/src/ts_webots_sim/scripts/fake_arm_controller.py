#!/usr/bin/env python3
"""TEST ONLY: 실물 OMX-F 팔 컨트롤러 흉내 (check_arm_daemon.py 가 쓴다). 화면 없음, GPU 안 씀.

JointTrajectory (FAKE_TOPIC, 기본 /leader/joint_trajectory = follower_ai) 를 받아 joint1..5 + gripper_joint_1 를 움직이고
  /arm_controller/controller_state (JointTrajectoryControllerState, 100 Hz) 와 /joint_states (50 Hz) 를 낸다.
- 받은 궤적은 FAKE_DELAY 뒤 시작, 포인트 사이는 직선 보간 (positions 만 있는 JTC 처럼), 실제 값은 1차 지연 (FAKE_TAU)
- 새 궤적은 진행 중 궤적을 버린다 (JTC: "The current implementation just forgets the old trajectory."
  https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html#trajectory-replacement )
- 이름이 없는 관절 (partial goal, follower_ai 는 allow_partial_joints_goal: true) 은 받은 순간의 '명령값'(보간 중이면 그 중간값)으로
  모든 포인트를 채운다 = 진행 중이던 그 관절의 궤적은 거기서 멈춘다. JTC 4.42.1 (Jazzy) fill_partial_goal():
  https://github.com/ros-controls/ros2_controllers/blob/4.42.1/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L1522
  (문서 userdoc 에는 빠진 관절을 어떻게 하는지 없어서 소스가 근거)
- 새 궤적의 시작점은 '실제 값' (JTC 기본 interpolate_from_desired_state: false → state_current_, 같은 파일 L300-L313).
  FAKE_FROM_DESIRED=1 이면 지금 명령값에서 시작 (interpolate_from_desired_state: true 흉내)
- 컨트롤러 관절에 없는 이름이 오면 궤적을 버린다 (JTC 처럼 거부, "REJECT" 출력)
- 손목 joint4 는 목표보다 FAKE_WRIST_SHORT (0.12) 덜 간다 (실물 기록: 0.1~0.15 덜 감)
- /joint_states 에 FAKE_ZERO_EVERY 번째마다 팔 관절이 전부 0 인 잘못된 메시지를 섞는다 (실물 기록)
- FAKE_OBJECT=0.42: 그리퍼가 닫히다가 이 값에서 막힌다 (물건). FAKE_NO_CS=1: controller_state 를 안 낸다
- FAKE_GRIPPER_ACTION=1: 그리퍼는 GripperCommand 액션 /gripper_controller/gripper_cmd (omx_f.launch.py 흉내).
  팔 컨트롤러(5관절)와 따로라서 팔 궤적이 그리퍼를 안 건드린다. 막힘(stall)으로 끝난 goal 은 명령을 그대로 두고,
  취소되면 지금 실제 값을 명령으로 (GripperActionController cancel_callback → set_hold_position, "CANCEL" 출력)
- FAKE_DJS=1: /dynamic_joint_states (control_msgs/DynamicJointState, 10 Hz) 에 관절 + gpio dxl11..dxl16 (Present Position/Velocity,
  Present Temperature, Hardware Error Status, Present Load = raw 65497 (-39)). 온도·오류는 FAKE_MOTOR_FILE 의 줄
  "dxl12 temp 50" / "dxl12 err 32" 로 바꾼다 (매번 다시 읽음, 기본 온도 30, 오류 0). 온도 경보 시험용
받은 궤적마다 "RX n names=... T=... end=..." 를 찍는다 (시험이 개수와 마지막 목표를 본다).
"""
import os
import random
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from control_msgs.action import GripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
G = 'gripper_joint_1'
J = ARM + [G]
E = os.environ.get
TOPIC = E('FAKE_TOPIC', '/leader/joint_trajectory')
TAU = float(E('FAKE_TAU', '0.08'))
DELAY = float(E('FAKE_DELAY', '0.03'))
SHORT = float(E('FAKE_WRIST_SHORT', '0.12'))
ZERO_EVERY = int(E('FAKE_ZERO_EVERY', '5'))
NO_CS = E('FAKE_NO_CS', '0') == '1'
OBJ = float(E('FAKE_OBJECT')) if E('FAKE_OBJECT') else None
GACT = E('FAKE_GRIPPER_ACTION', '0') == '1'
FROM_DESIRED = E('FAKE_FROM_DESIRED', '0') == '1'
CTRL = ARM if GACT else J        # arm_controller 관절
DJS = E('FAKE_DJS', '0') == '1'
MOTOR_FILE = E('FAKE_MOTOR_FILE', '')
INIT = [float(v) for v in E('FAKE_INIT', '0.0,-1.0,1.3,0.6,0.0,0.55').split(',')]
DT = 0.01


class Fake:
    def __init__(self):
        self.n = rclpy.create_node('fake_arm_controller')
        self.lock = threading.Lock()
        self.ref = list(INIT)        # 지금 명령(보간된 목표)
        self.act = list(INIT)        # 실제 값
        self.traj = None             # arm_controller: (시작 시각, 시작점 6개, [(t, {CTRL 관절: 값})])
        self.gtraj = None            # GACT 그리퍼: (시작 시각, 시작 값, 목표)
        self.rx = 0
        self.k = 0
        cb = ReentrantCallbackGroup()
        self.n.create_subscription(JointTrajectory, TOPIC, self.on_traj, 10, callback_group=cb)
        self.pub_cs = self.n.create_publisher(JointTrajectoryControllerState, '/arm_controller/controller_state', 10)
        self.pub_js = self.n.create_publisher(JointState, '/joint_states', 10)
        if DJS:
            from control_msgs.msg import DynamicJointState
            self.pub_djs = self.n.create_publisher(DynamicJointState, '/dynamic_joint_states', 10)
        if GACT:
            ActionServer(self.n, GripperCommand, '/gripper_controller/gripper_cmd', self.on_grip, callback_group=cb,
                         cancel_callback=self.on_cancel)
        self.n.create_timer(DT, self.tick, callback_group=cb)
        self.n.get_logger().info('fake arm: topic %s tau %.2f wrist short %.2f zero every %d object %s no_cs %s gripper %s'
                                 % (TOPIC, TAU, SHORT, ZERO_EVERY, OBJ, NO_CS, 'action' if GACT else 'arm_joint'))

    def on_traj(self, m):
        bad = [n for n in m.joint_names if n not in CTRL]
        if bad or not m.points:
            print('REJECT names=%s (컨트롤러 관절 %s)' % (list(m.joint_names), CTRL), flush=True)
            return
        with self.lock:
            fill = {j: self.ref[J.index(j)] for j in CTRL if j not in m.joint_names}   # fill_partial_goal: 지금 명령값
            pts = []
            for p in m.points:
                t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                pts.append((t, dict(zip(m.joint_names, p.positions), **fill)))
            self.rx += 1
            self.traj = (time.monotonic() + DELAY, list(self.ref if FROM_DESIRED else self.act), pts)
        end = ','.join('%s=%.3f' % (j, pts[-1][1][j]) for j in CTRL)
        print('RX %d names=%s T=%.2f end=%s' % (self.rx, list(m.joint_names), pts[-1][0], end), flush=True)

    def on_cancel(self, gh):
        with self.lock:
            self.gtraj = None
            self.ref[5] = self.act[5]       # set_hold_position(): 지금 실제 값을 명령으로
        print('CANCEL gripper goal -> hold %.3f' % self.ref[5], flush=True)
        return CancelResponse.ACCEPT

    def on_grip(self, gh):
        g = gh.request.command.position
        with self.lock:
            self.gtraj = (time.monotonic() + DELAY, self.ref[5], g)
        print('GRIP goal %.3f' % g, flush=True)
        t0, last, still = time.monotonic(), None, 0.0
        while time.monotonic() - t0 < 3.0:     # 목표 도착 또는 0.3 s 동안 안 움직임 (막힘) 이면 끝 (명령은 그대로)
            time.sleep(0.05)
            if gh.is_cancel_requested:
                gh.canceled()
                return GripperCommand.Result()
            with self.lock:
                x = self.act[5]
            if abs(x - g) < 0.01:
                break
            still = still + 0.05 if last is not None and abs(x - last) < 0.002 else 0.0
            last = x
            if time.monotonic() - t0 > 1.0 and still >= 0.3:
                break
        gh.succeed()
        r = GripperCommand.Result()
        r.position = self.act[5]
        r.reached_goal = abs(self.act[5] - g) < 0.02
        r.stalled = not r.reached_goal
        return r

    def tick(self):
        now = time.monotonic()
        with self.lock:
            if self.traj:
                t0, start, pts = self.traj
                t = now - t0
                if t >= 0:
                    for j in CTRL:
                        k = J.index(j)
                        prev_k, prev_t, val = start[k], 0.0, None
                        for pt, d in pts:
                            if t <= pt:
                                a = (t - prev_t) / (pt - prev_t) if pt > prev_t else 1.0
                                val = prev_k + (d[j] - prev_k) * a
                                break
                            prev_k, prev_t = d[j], pt
                        self.ref[k] = val if val is not None else prev_k
            if self.gtraj:
                t0, g0, g = self.gtraj
                t = now - t0
                if t >= 0:
                    self.ref[5] = g0 + (g - g0) * min(1.0, t / 1.0)
            a = DT / TAU
            for k in range(6):
                target = self.ref[k]
                if k == 3:     # 손목: 목표보다 SHORT 덜 감 (데드밴드)
                    target = min(max(self.act[3], self.ref[3] - SHORT), self.ref[3] + SHORT)
                if k == 5 and OBJ is not None and self.act[5] >= OBJ - 0.01:
                    target = max(target, OBJ)    # 닫히다가 물건에 막힘
                self.act[k] += (target - self.act[k]) * a
            act = [v + random.uniform(-2e-4, 2e-4) for v in self.act]   # 정확히 0 이 안 나오게 (실물 값처럼)
            ref = list(self.ref)
        stamp = self.n.get_clock().now().to_msg()
        names = J if not GACT else ARM
        if not NO_CS:
            cs = JointTrajectoryControllerState()
            cs.header.stamp = stamp
            cs.joint_names = names
            cs.feedback = JointTrajectoryPoint(positions=act[:len(names)])
            cs.reference = JointTrajectoryPoint(positions=ref[:len(names)])
            cs.error = JointTrajectoryPoint(positions=[r - x for r, x in zip(ref, act)][:len(names)])
            self.pub_cs.publish(cs)
        self.k += 1
        if self.k % 2 == 0:
            js = JointState()
            js.header.stamp = stamp
            if ZERO_EVERY and (self.k // 2) % ZERO_EVERY == 0:
                js.name, js.position = list(ARM), [0.0] * 5     # 잘못된 메시지 (LIMO joint_state_publisher 흉내)
            else:
                js.name, js.position = list(J), act
            self.pub_js.publish(js)
        if DJS and self.k % 10 == 0:
            self.pub_djs.publish(self.djs(stamp, act))

    def djs(self, stamp, act):
        from control_msgs.msg import DynamicJointState, InterfaceValue
        temp, err = {}, {}
        try:
            with open(MOTOR_FILE) as f:
                for line in f:
                    a = line.split()
                    if len(a) == 3:
                        (temp if a[1] == 'temp' else err)[a[0]] = float(a[2])
        except OSError:
            pass
        m = DynamicJointState()
        m.header.stamp = stamp
        for j, v in zip(J, act):
            m.joint_names.append(j)
            m.interface_values.append(InterfaceValue(interface_names=['position', 'velocity'], values=[v, 0.0]))
        for i, v in zip(range(11, 17), act):
            n = 'dxl%d' % i
            m.joint_names.append(n)
            m.interface_values.append(InterfaceValue(
                interface_names=['Present Position', 'Present Velocity', 'Present Temperature', 'Hardware Error Status',
                                 'Present Load'],
                values=[v, 0.0, temp.get(n, 30.0), err.get(n, 0.0), 65497.0]))
        return m


def main():
    rclpy.init()
    f = Fake()
    ex = MultiThreadedExecutor(num_threads=3) if GACT else SingleThreadedExecutor()   # 액션은 기다리는 콜백이라 MT
    ex.add_node(f.n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
