#!/usr/bin/env python3
"""LIMO 없이 act_target_server.py 를 점검한다. 녹화 에피소드를 LIMO 클라이언트가 보내는 것처럼 서버에 흘려 넣는다.

- 영상을 30 fps 로 스트림 포트에 보내고, act_client.py 와 같은 방식(첫 요청은 reset, 이후 약 60스텝마다)으로
  제어 포트에 요청한다. 로봇·ROS 는 쓰지 않으며 서버가 준 행동을 어디에도 보내지 않는다.
- 서버의 목표 표시 상태 변화와, 서버가 돌려준 행동 앞 30스텝을 녹화된 사람 명령과 비교한 오차(MAE, rad)를 출력한다.

  python3 replay_limo_stream.py --video <에피소드 mp4> --parquet <에피소드 parquet> [--host 127.0.0.1] [--port 5555]
"""
import argparse
import json
import socket
import struct
import threading
import time
from collections import Counter

import cv2
import numpy as np
import pyarrow.parquet as pq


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--video', required=True)
    ap.add_argument('--parquet', required=True)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--jpeg-quality', type=int, default=90, help='카메라 JPEG 압축을 흉내 낸다')
    ap.add_argument('--seconds', type=float, default=12.0, help='재생할 길이')
    ap.add_argument('--fps', type=float, default=30.0)
    a = ap.parse_args()

    table = pq.read_table(a.parquet, columns=['observation.state', 'action'])
    states = np.asarray(table['observation.state'].to_pylist(), dtype=np.float32)
    actions = np.asarray(table['action'].to_pylist(), dtype=np.float32)
    cap = cv2.VideoCapture(a.video)
    frames = []
    for _ in range(min(len(states), int(a.seconds * a.fps))):
        ok, f = cap.read()
        if not ok:
            break
        frames.append(cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, a.jpeg_quality])[1].tobytes())
    cap.release()

    ctrl = socket.create_connection((a.host, a.port), timeout=30)
    strm = socket.create_connection((a.host, a.port + 1), timeout=30)
    for s in (ctrl, strm):
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    status = {'cur': None, 'hist': Counter(), 'changes': []}
    cur_frame = {'i': 0}

    def reader():
        try:
            while True:
                m = json.loads(recv_msg(strm))
                if m['s'] != status['cur']:
                    status['changes'].append((cur_frame['i'], m['s'], m.get('fps')))
                    status['cur'] = m['s']
                status['hist'][m['s']] += 1
        except (ConnectionError, OSError):
            pass

    threading.Thread(target=reader, daemon=True).start()
    t0 = time.time()
    next_req, first, maes, stop = 0, True, [], None

    def sender():
        for i, jpg in enumerate(frames):
            while time.time() - t0 < i / a.fps:
                time.sleep(0.001)
            cur_frame['i'] = i
            try:
                send_msg(strm, jpg)
            except OSError:
                return

    threading.Thread(target=sender, daemon=True).start()
    time.sleep(0.5)    # 첫 프레임이 서버에 도착한 뒤 reset 요청을 보낸다
    while cur_frame['i'] < len(frames) - 1 and stop is None:
        i = cur_frame['i']
        if i >= next_req:
            send_msg(ctrl, json.dumps({'state': states[i].tolist(), 'reset': first}).encode())
            send_msg(ctrl, frames[i])
            r = json.loads(recv_msg(ctrl))
            first = False
            if r.get('stop'):
                stop = (i, r['stop'])
                break
            pred = np.asarray(r['actions'], dtype=np.float32)
            end = min(len(actions), i + 30)
            mae = float(np.abs(pred[:end - i] - actions[i:end]).mean())
            maes.append(mae)
            print('프레임 %4d  상태 %-22s 추론 %4.0f ms  앞 30스텝 MAE %.3f rad' % (i, r.get('status'), r['ms'], mae), flush=True)
            next_req = i + 60     # 실제 클라이언트처럼 약 60스텝(2 s)마다 새 묶음을 요청
        time.sleep(0.01)
    print('--- 요약')
    print('상태 변화(프레임, 상태, 추적 fps):', status['changes'])
    print('상태별 프레임 수:', dict(status['hist']))
    print('서버 멈춤 요청:', stop)
    if maes:
        print('요청 %d회, 앞 30스텝 MAE 평균 %.3f rad (사람 시범 대비, 접시를 실제로 집는지와는 무관)' % (len(maes), sum(maes) / len(maes)))


if __name__ == '__main__':
    main()
