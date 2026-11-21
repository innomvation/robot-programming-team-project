#!/usr/bin/env python3
"""목표 표시 ACT 서버 (우분투 노트북). YOLO로 접시를 찾아 학습 때와 같은 규칙으로 표시하고, 표시된 영상으로 ACT를 돌린다.

LIMO의 act_client.py(--stream)가 손목 영상(JPEG)을 **매 프레임** 스트림 포트로 보내고, 행동이 필요할 때 제어 포트로
팔로워 각도와 요청을 보낸다. 서버는 스트림에서 목표를 추적하고(학습 때 30 fps 추적과 같은 조건),
요청이 오면 가장 최근에 표시된 프레임으로 ACT를 돌려 다음 행동 묶음을 돌려준다.

포트 (TCP, 메시지마다 4바이트 길이 + 내용):
  제어 --port        클라이언트 -> 서버: JSON {"state":[6], "reset":bool} 다음 메시지로 JPEG(무시됨; 호환용)
                     서버 -> 클라이언트: JSON {"actions":[[6]xN], "ms":..., "status":...}
                     목표를 놓쳤거나 영상이 끊기면 {"stop":"사유", "actions":[]} 를 돌려준다. 클라이언트는 멈춰야 한다.
  스트림 --port + 1  클라이언트 -> 서버: JPEG 바이트(프레임마다)
                     서버 -> 클라이언트: JSON {"s":상태, "ok":bool, "e":표시종료여부, "n":프레임번호, "fps":추적속도}

reset 요청을 받으면 그 시점의 프레임에서 **가장 왼쪽 접시**를 목표로 고른다. 이 서버는 접시 한 종류만 다룬다.

사용 (우분투 노트북):
  python3 act_target_server.py <pretrained_model 폴더> --yolo <plate best.pt> [--port 5555] [--device cuda]
          [--preview] [--record 폴더]
필요: torch, lerobot 0.7.0, ultralytics, opencv-python, pillow (오프라인이면 미리 설치해 둔다)
"""
import argparse
import json
import socket
import struct
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import torch

from target_marking import TargetTracker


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


class Marker:
    """스트림에서 받은 프레임을 가장 최근 것만 처리해 표시한다. YOLO가 느려도 프레임이 쌓여 지연이 커지지 않는다."""

    def __init__(self, tracker, record_dir=None):
        self.tracker = tracker
        self.cond = threading.Condition()
        self.pending = None          # (jpg, 받은 시각)
        self.want_start = False
        self.start_done = threading.Event()
        self.latest = None           # {'rgb','info','t'}
        self.sock = None
        self.frames_in = 0
        self.processed = 0
        self.t_rate = time.time()
        self.rate = 0.0
        self.writer = None
        self.log = None
        if record_dir:
            record_dir = Path(record_dir)
            record_dir.mkdir(parents=True, exist_ok=True)
            self.record_dir = record_dir
            self.log = (record_dir / 'frames.jsonl').open('w', encoding='utf-8')

    def push(self, jpg):
        with self.cond:
            self.pending = (jpg, time.time())
            self.frames_in += 1
            self.cond.notify()

    def request_start(self, timeout=3.0):
        self.start_done.clear()
        with self.cond:
            self.want_start = True
            self.cond.notify()
        return self.start_done.wait(timeout)

    def worker(self):
        while True:
            with self.cond:
                while self.pending is None:
                    self.cond.wait(0.2)
                jpg, t_recv = self.pending
                self.pending = None
                start = self.want_start
                self.want_start = False
            frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)   # BGR, 학습 때 영상 읽기와 같다
            if frame is None:
                continue
            marked, info = self.tracker.start(frame) if start else self.tracker.update(frame)
            self.processed += 1
            if time.time() - self.t_rate >= 1.0:
                self.rate = self.processed / (time.time() - self.t_rate)
                self.processed, self.t_rate = 0, time.time()
            with self.cond:
                self.latest = {'rgb': cv2.cvtColor(marked, cv2.COLOR_BGR2RGB), 'info': info, 't': t_recv}
            if start:
                self.start_done.set()
            self._record(marked, info)
            self._send_status(info)

    def _record(self, marked, info):
        if not self.log:
            return
        if self.writer is None:
            h, w = marked.shape[:2]
            self.writer = cv2.VideoWriter(str(self.record_dir / 'target_marked.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 30, (w, h))
        self.writer.write(marked)
        self.log.write(json.dumps({**info, 't': round(time.time(), 3)}, ensure_ascii=False) + '\n')
        self.log.flush()

    def _send_status(self, info):
        s = self.sock
        if s is None:
            return
        try:
            send_msg(s, json.dumps({'s': info['status'], 'ok': info['ok'], 'e': info['cue_ended'],
                                    'n': info['frame_index'], 'fps': round(self.rate, 1)}).encode())
        except OSError:
            self.sock = None

    def close(self):
        if self.writer:
            self.writer.release()
        if self.log:
            self.log.close()


def stream_listener(marker, port):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', port))
    srv.listen(1)
    while True:
        c, addr = srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print('영상 스트림 연결:', addr, flush=True)
        marker.tracker.reset()
        marker.latest = None
        marker.sock = c
        try:
            while True:
                marker.push(recv_msg(c))
        except (ConnectionError, OSError) as e:
            print('영상 스트림 끊김:', e, flush=True)
        marker.sock = None
        c.close()


def control_loop(marker, pol, pre, post, img_key, args):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', args.port))
    srv.listen(1)
    print('ACT 목표 표시 서버: 제어 :%d, 영상 :%d (%s, chunk %d)' % (args.port, args.port + 1, img_key, pol.config.chunk_size), flush=True)
    while True:
        c, addr = srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print('제어 연결:', addr, flush=True)
        pol.reset()
        try:
            while True:
                hdr = json.loads(recv_msg(c))
                recv_msg(c)     # JPEG: 호환용. 스트림에서 표시된 프레임을 쓴다.
                reply = handle(marker, pol, pre, post, img_key, args, hdr)
                send_msg(c, json.dumps(reply).encode())
        except (ConnectionError, OSError) as e:
            print('제어 연결 끊김:', e, flush=True)
            c.close()


def handle(marker, pol, pre, post, img_key, args, hdr):
    if marker.sock is None:
        return {'stop': 'no_stream', 'actions': []}
    if hdr.get('reset'):
        pol.reset()
        if not marker.request_start():
            return {'stop': 'stream_stale', 'actions': []}
        print('목표 선택:', marker.latest['info'], flush=True)
    with marker.cond:
        latest = marker.latest
    if latest is None or time.time() - latest['t'] > args.max_frame_age:
        return {'stop': 'stream_stale', 'actions': []}
    info = latest['info']
    if not info['ok']:
        return {'stop': 'target_' + info['status'], 'actions': []}
    t = time.time()
    img = torch.from_numpy(latest['rgb']).permute(2, 0, 1).float()[None] / 255.0
    batch = {'observation.state': torch.tensor([hdr['state']], dtype=torch.float32), img_key: img, 'task': ['']}
    with torch.no_grad():
        act = post(pol.predict_action_chunk(pre(batch)))
    ms = (time.time() - t) * 1000
    return {'actions': act.cpu().numpy()[0].round(5).tolist(), 'ms': ms,
            'status': info['status'], 'cue_ended': info['cue_ended'], 'frame': info['frame_index']}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model', help='ACT pretrained_model 폴더')
    ap.add_argument('--yolo', required=True, help='접시 단일 클래스 YOLO best.pt')
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu', help='ACT 장치')
    ap.add_argument('--yolo-device', default=None, help='YOLO 장치(기본: --device와 같게)')
    ap.add_argument('--handoff-width-ratio', type=float, default=0.40)
    ap.add_argument('--max-missed', type=int, default=5, help='탐지가 잠깐 끊겨도 직전 박스를 유지할 최대 프레임(0이면 학습 규칙 그대로)')
    ap.add_argument('--max-frame-age', type=float, default=0.5, help='이보다 오래된 프레임이면 멈춘다(s)')
    ap.add_argument('--preview', action='store_true', help='표시된 영상을 창으로 본다')
    ap.add_argument('--record', help='표시된 영상과 프레임별 기록을 저장할 폴더')
    a = ap.parse_args()

    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    from ultralytics import YOLO

    pol = ACTPolicy.from_pretrained(a.model).to(a.device).eval()
    pre, post = make_pre_post_processors(pol.config, pretrained_path=a.model,
                                         preprocessor_overrides={'device_processor': {'device': a.device}})
    img_key = [k for k in pol.config.input_features if 'image' in k][0]
    ydev = a.yolo_device or ('0' if a.device == 'cuda' else 'cpu')
    tracker = TargetTracker(YOLO(a.yolo), device=ydev, handoff_width_ratio=a.handoff_width_ratio, max_missed_frames=a.max_missed)
    marker = Marker(tracker, a.record)
    # 첫 추론은 느리다. 실행 전에 한 번 데워 둔다.
    with torch.no_grad():
        warm = {'observation.state': torch.zeros(1, 6), img_key: torch.full((1, 3, 480, 640), 0.5), 'task': ['']}
        pol.reset()
        post(pol.predict_action_chunk(pre(warm)))
        pol.reset()
    # YOLO도 데워 둔다. 첫 추론이 느려서 시작 직후 추적이 늦거나 첫 요청이 시간 제한에 걸리는 것을 막는다.
    blank = np.zeros((480, 640, 3), np.uint8)
    for _ in range(3):
        tracker.model.predict(blank, imgsz=tracker.image_size, conf=tracker.confidence, verbose=False, device=ydev)
    threading.Thread(target=marker.worker, daemon=True).start()
    threading.Thread(target=stream_listener, args=(marker, a.port + 1), daemon=True).start()
    threading.Thread(target=control_loop, args=(marker, pol, pre, post, img_key, a), daemon=True).start()
    try:
        while True:
            if a.preview:
                with marker.cond:
                    latest = marker.latest
                if latest is not None:
                    shown = cv2.cvtColor(latest['rgb'], cv2.COLOR_RGB2BGR)
                    cv2.putText(shown, '%s  track %.0f fps' % (latest['info']['status'], marker.rate), (8, 24),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                    cv2.imshow('target marker (q: quit)', shown)
                if cv2.waitKey(30) & 0xFF == ord('q'):
                    break
            else:
                time.sleep(0.5)
            if marker.rate and marker.rate < 15 and marker.sock is not None and int(time.time()) % 5 == 0:
                print('경고: 추적 속도 %.1f fps (학습은 30 fps 추적). 프레임이 건너뛰어 추적이 끊길 수 있다.' % marker.rate, flush=True)
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    marker.close()


if __name__ == '__main__':
    main()
