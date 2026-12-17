#!/usr/bin/env python3
"""닫힌 고리 맛보기 (Webots 컨트롤러, LIMO 에 extern): 시뮬 손목 카메라 -> postproc.realize (실물처럼) -> JPEG ->
정책 서버(ts_imitation/scripts/act_server.py, 수정 없이 실행만, TCP) -> 행동 묶음 -> Webots 팔 (30 Hz, 시뮬 시간).
시뮬 시간은 답을 기다리는 동안 멈춘다 (동기식: 추론 지연 없음 = 실물보다 쉬운 조건).
묶음 요청: act_client.py 기본과 같게 남은 행동 < REQ_BELOW(40) 이면 (SmolVLA 묶음 50 이면 CHUNK_THR 로 바꿀 수 있음), 겹침 = 새 것으로.
  webots-controller --port=P --robot-name=LIMO closed_loop.py PORT TRIALS.json OUT.jsonl
TRIALS.json = [{"name":..., "limo": [x, y, yaw], "start": [6], "obj": "CUP1", "secs": 15, "video": "dir 또는 생략"}]
판정: 끝날 때 물건이 처음보다 3 cm 넘게 떠 있으면 성공. 튐 = 새 묶음 첫 행동 - 그 스텝에 하려던 옛 행동 (팔 5관절 최대, rad)."""
import json
import os
import socket
import struct
import sys

import cv2
import numpy as np
from controller import Supervisor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import postproc  # noqa: E402

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
port, trials, outf = int(sys.argv[1]), json.load(open(sys.argv[2])), sys.argv[3]
REQ_BELOW = int(os.environ.get('REQ_BELOW', '40'))
CHUNK_THR = float(os.environ.get('CHUNK_THR', '0'))
r = Supervisor()
dt = int(r.getBasicTimeStep())
CTRL = int(round(1000 / 30 / dt))          # 30 Hz 제어 = 기본 스텝 몇 번 (10 ms -> 3 = 33.3 ms)
mot = {j: r.getDevice(j) for j in JOINTS}
g2 = r.getDevice('gripper_joint_2')
sen = {j: r.getDevice(j + '_sensor') for j in JOINTS}
for s in sen.values():
    s.enable(dt)
cam = r.getDevice('wrist_camera')
cam.enable(dt * CTRL)
me = r.getSelf()
cfg = postproc.cfg()
rng = np.random.RandomState(0)
init = {}


def send(s, b):
    s.sendall(struct.pack('>I', len(b)) + b)


def recv(s):
    def ex(n):
        b = b''
        while len(b) < n:
            c = s.recv(n - len(b))
            if not c:
                raise ConnectionError
            b += c
        return b
    return ex(struct.unpack('>I', ex(4))[0])


def command(q):
    for j, v in zip(JOINTS, q):
        lo, hi = mot[j].getMinPosition(), mot[j].getMaxPosition()
        mot[j].setPosition(min(max(v, lo + 1e-3), hi - 1e-3) if hi > lo else v)
    g2.setPosition(-min(max(q[5], -0.199), 0.999))


def frame():
    a = np.frombuffer(cam.getImage(), np.uint8).reshape(cam.getHeight(), cam.getWidth(), 4)[..., :3].copy()
    return postproc.realize(a, cfg, rng, jpeg=False)


for tr in trials:
    sock = socket.create_connection(('127.0.0.1', port))
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    x, y, yaw = tr['limo']
    me.getField('translation').setSFVec3f([x, y, me.getField('translation').getSFVec3f()[2]])
    me.getField('rotation').setSFRotation([0, 0, 1, yaw])
    objs = tr['obj'] if isinstance(tr['obj'], list) else [tr['obj']]
    P0 = {}
    for name in objs:                            # 물건을 처음 자리로 (앞 시험에서 옮겨졌을 수 있음)
        o = r.getFromDef(name)
        P0[name] = list(init.setdefault(name, o.getField('translation').getSFVec3f()))
        o.getField('translation').setSFVec3f(P0[name])
        o.getField('rotation').setSFRotation([0, 0, 1, 0])
        o.resetPhysics()
    me.resetPhysics()
    command(tr['start'])
    for _ in range(150):                         # 시작 자세까지 1.5 s
        r.step(dt)
    Z0 = {name: r.getFromDef(name).getField('translation').getSFVec3f()[2] for name in objs}
    queue, jumps, chunks, close_t, first = [], [], 0, None, True
    vid = tr.get('video')
    if vid:
        os.makedirs(vid, exist_ok=True)
    n = int(tr.get('secs', 15) * 30)
    for k in range(n):
        st = [float(sen[j].getValue()) for j in JOINTS]
        left = len(queue)
        need = left <= CHUNK_THR * 100 if CHUNK_THR > 0 else left < REQ_BELOW
        if need or not queue:
            img = frame()
            jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(cfg['jpeg'])])[1].tobytes()
            send(sock, json.dumps({'state': st, 'reset': first}).encode())
            send(sock, jpg)
            first = False
            new = json.loads(recv(sock))['actions']
            if queue:
                jumps.append(float(np.max(np.abs(np.array(new[0][:5]) - np.array(queue[0][:5])))))
            queue = list(new)
            chunks += 1
            if vid:
                cv2.imwrite('%s/%04d.jpg' % (vid, k), img)
        a = queue.pop(0)
        if close_t is None and a[5] < 0.2:
            close_t = k / 30
        command(a)
        for _ in range(CTRL):
            r.step(dt)
    lift = {name: r.getFromDef(name).getField('translation').getSFVec3f()[2] - Z0[name] for name in objs}
    mv = {name: float(np.hypot(*(np.array(r.getFromDef(name).getField('translation').getSFVec3f()[:2]) - P0[name][:2]))) for name in objs}
    best = max(lift, key=lift.get)
    res = {'name': tr['name'], 'success': lift[best] > 0.03, 'obj': best, 'lift_m': round(lift[best], 3), 'close_s': close_t,
           'chunks': chunks, 'jump_mean': round(float(np.mean(jumps)), 3) if jumps else None,
           'jump_max': round(float(np.max(jumps)), 3) if jumps else None, 'moved_m': {k: round(v, 3) for k, v in mv.items()}}
    print('RESULT', json.dumps(res), flush=True)
    with open(outf, 'a') as f:
        f.write(json.dumps(res) + '\n')
    sock.close()
    command(tr['start'])
    for _ in range(200):
        r.step(dt)
print('DONE', flush=True)
r.simulationSetMode(r.SIMULATION_MODE_PAUSE)
