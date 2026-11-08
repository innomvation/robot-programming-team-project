#!/usr/bin/env python3
"""ACT 실행기 (LIMO 팔 컨테이너, Jazzy). 손목 영상과 팔로워 각도를 데스크탑 act_server.py 로 보내고,
돌아온 행동 묶음을 30 Hz 로 팔로워에 보낸다. 리더 텔레오퍼레이션은 꺼져 있어야 한다(같은 토픽을 쓴다).

안전장치:
- 팔로워 관절 한계로 자름 (리더 명령은 한계를 넘는 값이 있었다: 어깨 -2.17 < -1.69)
- 한 스텝(1/30 s)에 움직일 수 있는 양 제한 (MAX_STEP rad, 그리퍼 MAX_GRIP)
- 막힘 감지: 실제 각도가 보낸 명령과 TOL(손목 TOL_WRIST) 넘게 0.5 s 이어지면 그 자리에 멈추고 끝냄
- 행동이 떨어졌는데 서버 답이 1 s 넘게 없으면 그 자리에 멈춤 / 전체 시간 제한 DURATION
- DRY_RUN=1: 팔에 보내지 않고 출력만
사용: python3 act_client.py HOST [--port 5555] [--duration 40]
"""
import argparse
import json
import os
import socket
import struct
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
LIM = [(-2.6047, 2.6047), (-1.6843, 1.6582), (-1.5708, 1.6751), (-1.8224, 1.5217), (-3.1416, 3.1401), (0.0, 0.9)]
FPS = 30
MAX_STEP = float(os.environ.get('MAX_STEP', '0.05'))     # rad / 스텝 = 1.5 rad/s
MAX_GRIP = float(os.environ.get('MAX_GRIP', '0.05'))
TOL = float(os.environ.get('TOL', '0.25'))
TOL_WRIST = float(os.environ.get('TOL_WRIST', '0.40'))
REQ_BELOW = int(os.environ.get('REQ_BELOW', '40'))         # 남은 행동이 이보다 적으면 새 묶음 요청
DRY = os.environ.get('DRY_RUN', '0') == '1'


def send_msg(s, b):
    s.sendall(struct.pack('>I', len(b)) + b)


def recv_exact(s, n):
    buf = b''
    while len(buf) < n:
        c = s.recv(n - len(buf))
        if not c:
            raise ConnectionError('closed')
        buf += c
    return buf


def recv_msg(s):
    return recv_exact(s, struct.unpack('>I', recv_exact(s, 4))[0])


class Runner(Node):
    def __init__(self):
        super().__init__('act_client')
        self.jpg = None
        self.q = None
        self.leader_seen = False
        self.create_subscription(CompressedImage, '/wrist_cam/image/compressed', lambda m: setattr(self, 'jpg', bytes(m.data)), 2)
        self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', self.cs, 10)
        self.create_subscription(JointState, '/leader/joint_states', lambda m: setattr(self, 'leader_seen', True), 10)
        self.pub = self.create_publisher(JointTrajectory, '/leader/joint_trajectory', 10)   # 팔로워 명령 토픽 (follower_ai remap)

    def cs(self, m):
        d = dict(zip(m.joint_names, m.feedback.positions))
        if all(j in d for j in JOINTS):
            self.q = [d[j] for j in JOINTS]

    def send(self, pos, t=0.1):
        if DRY:
            return
        msg = JointTrajectory()
        msg.joint_names = list(JOINTS)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in pos]
        p.time_from_start = Duration(sec=0, nanosec=int(t * 1e9))
        msg.points = [p]
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('host')
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--duration', type=float, default=40.0)
    a = ap.parse_args()
    rclpy.init()
    n = Runner()
    t0 = time.time()
    while (n.q is None or n.jpg is None) and time.time() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.q is None or n.jpg is None:
        print('STOP: 팔 각도 또는 손목 영상이 없음 (follower launch, wrist_cam_pub.py 확인)', flush=True)
        return
    n.spin = lambda s: [rclpy.spin_once(n, timeout_sec=0.01) for _ in range(int(s / 0.01))]
    n.spin(1.0)
    if n.leader_seen:
        print('STOP: 리더 텔레오퍼레이션이 켜져 있음 (같은 명령 토픽) — follower 만 켜고 다시', flush=True)
        return
    t0 = time.time()
    while n.pub.get_subscription_count() == 0 and time.time() - t0 < 5:
        n.spin(0.1)
    s = socket.create_connection((a.host, a.port), timeout=5)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    st = {'queue': [], 'busy': False, 'last_reply': time.time(), 'err': None, 'reset': True}

    def request(state, jpg):
        try:
            t_req = time.time()
            send_msg(s, json.dumps({'state': state, 'reset': st['reset']}).encode())
            send_msg(s, jpg)
            r = json.loads(recv_msg(s))
            st['reset'] = False
            lag = int(round((time.time() - t_req) * FPS))           # 오는 동안 지난 스텝은 버린다
            st['queue'] = r['actions'][lag:]
            st['last_reply'] = time.time()
            print('chunk: infer %.0f ms, round trip %.0f ms, skip %d' % (r['ms'], (time.time() - t_req) * 1000, lag), flush=True)
        except Exception as e:
            st['err'] = e
        st['busy'] = False

    cmd = list(n.q)
    bad_since = None
    t_start = time.time()
    tick = 1.0 / FPS
    print('RUN %s (DRY_RUN=%d), %.0f s' % (a.host, DRY, a.duration), flush=True)
    try:
        while time.time() - t_start < a.duration:
            t_tick = time.time()
            rclpy.spin_once(n, timeout_sec=0)
            if st['err']:
                print('STOP: 서버 통신 오류', st['err'], flush=True)
                break
            if not st['busy'] and len(st['queue']) < REQ_BELOW:
                st['busy'] = True
                threading.Thread(target=request, args=(list(n.q), n.jpg), daemon=True).start()
            if st['queue']:
                tgt = st['queue'].pop(0)
                new = []
                for i, (c, g) in enumerate(zip(cmd, tgt)):
                    m = MAX_GRIP if i == 5 else MAX_STEP
                    v = c + max(-m, min(m, g - c))
                    new.append(max(LIM[i][0], min(LIM[i][1], v)))
                cmd = new
                n.send(cmd)
            elif time.time() - st['last_reply'] > 1.0:
                print('STOP: 서버 답 없음 1 s — 멈춤', flush=True)
                break
            over = [abs(q - c) - (TOL_WRIST if i == 3 else TOL) for i, (q, c) in enumerate(zip(n.q[:5], cmd[:5]))]
            if max(over) > 0:
                bad_since = bad_since or time.time()
                if time.time() - bad_since > 0.5:
                    w = max(range(5), key=lambda i: over[i])
                    print('STOP: 막힘 - joint%d 명령 %.3f 실제 %.3f' % (w + 1, cmd[w], n.q[w]), flush=True)
                    break
            else:
                bad_since = None
            time.sleep(max(0.0, tick - (time.time() - t_tick)))
    except KeyboardInterrupt:
        print('Ctrl+C', flush=True)
    rclpy.spin_once(n, timeout_sec=0.05)
    n.send(n.q, 0.3)                       # 지금 실제 자세를 목표로 = 그 자리에 멈춤
    print('END 실제 %s' % [round(v, 3) for v in n.q], flush=True)
    s.close()


if __name__ == '__main__':
    main()
