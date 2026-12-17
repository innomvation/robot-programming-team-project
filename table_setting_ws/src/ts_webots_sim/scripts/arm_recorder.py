#!/usr/bin/env python3
"""팔 데몬 traj 의 record:true 녹화 (표준 라이브러리만 — 팔 컨테이너에 pandas·pyarrow·ffmpeg 가 있는지 모르므로).

데몬은 LIMO 위 open_manipulator 컨테이너(host 네트워크)에서 돈다. 손목 카메라는 LIMO 호스트 /dev/video2 를
~/mjpeg_server.py 가 :8090 에서 MJPEG(640x480) 로 내보낸다 → 컨테이너에서 http://127.0.0.1:8090/... 로 읽는다 (경로는 rec_mjpeg_url,
LIMO 의 mjpeg_server.py 에서 확인 필요).
rec_fps(30) 로 한 줄씩: 그 순간 마지막 JPEG 를 frames/%06d.jpg 로, follower 관절값(observation.state 6개)과
보낸 명령(action 6개 = /arm_controller/controller_state 의 reference = 컨트롤러가 모터에 보내는 follower 명령; 없으면 데몬이 기억한
마지막 목표)을 rows.jsonl 에. 끝나면 meta.json.
LeRobot v2.1 데이터셋으로 바꾸기는 데스크탑에서: scripts/rec_to_lerobot.py (pandas·pyarrow·ffmpeg 필요).
"""
import json
import os
import threading
import time
import urllib.request

ARM6 = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']


class Recorder:
    def __init__(self, daemon, out_dir, url, fps, task, max_s, meta=None):
        self.d, self.dir, self.url, self.fps, self.task, self.max_s = daemon, out_dir, url, fps, task, max_s
        self.meta = dict(meta or {})
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.jpeg = None          # (t, bytes)
        self.n_jpeg = 0
        self.cam_err = None
        self.rows = 0
        self.no_frame_rows = 0
        self.t0 = None

    def info(self):
        return {'ok': True, 'dir': self.dir, 'url': self.url, 'fps': self.fps}

    def start(self):
        os.makedirs(os.path.join(self.dir, 'frames'))
        self.t0 = time.monotonic()
        self.th_cam = threading.Thread(target=self._cam, daemon=True)
        self.th_row = threading.Thread(target=self._rows, daemon=True)
        self.th_cam.start()
        self.th_row.start()

    def _cam(self):
        """MJPEG multipart 를 읽어 JPEG (FFD8 … FFD9) 를 잘라 낸다. 끊기면 0.5 s 뒤 다시."""
        while not self.stop_evt.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=2.0) as r:
                    buf = b''
                    while not self.stop_evt.is_set():
                        chunk = r.read(16384)
                        if not chunk:
                            break
                        buf += chunk
                        while True:
                            a = buf.find(b'\xff\xd8')
                            b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1
                            if a < 0 or b < 0:
                                buf = buf[a:] if a >= 0 else buf[-1:]
                                break
                            with self.lock:
                                self.jpeg = (time.monotonic(), buf[a:b + 2])
                                self.n_jpeg += 1
                            buf = buf[b + 2:]
                        if len(buf) > 4 << 20:
                            buf = b''
            except Exception as e:
                self.cam_err = repr(e)
                self.stop_evt.wait(0.5)

    def _action(self, q, g):
        ref = self.d.cmd_ref
        if ref and time.monotonic() - ref[0] < 0.5 and all(j in ref[1] for j in ARM6[:5]):
            a = [ref[1][j] for j in ARM6[:5]]
            ga = ref[1].get('gripper_joint_1', self.d.grip_goal)
            return a + [ga if ga is not None else (g if g is not None else 0.0)], 'controller_reference'
        return list(q) + [self.d.grip_goal if self.d.grip_goal is not None else (g or 0.0)], 'state_fallback'

    def _rows(self):
        dt = 1.0 / self.fps
        nxt = time.monotonic()
        last = None
        with open(os.path.join(self.dir, 'rows.jsonl'), 'w') as f:
            while not self.stop_evt.is_set() and time.monotonic() - self.t0 < self.max_s:
                nxt += dt
                q, g, _, _ = self.d.state()
                if q is not None:
                    with self.lock:
                        jp = self.jpeg
                    if jp is not None and time.monotonic() - jp[0] < 1.0:
                        last = jp[1]
                    if last is None:
                        self.no_frame_rows += 1
                    else:
                        a, src = self._action(q, g)
                        with open(os.path.join(self.dir, 'frames', '%06d.jpg' % self.rows), 'wb') as fj:
                            fj.write(last)
                        f.write(json.dumps({'i': self.rows, 't': round(time.monotonic() - self.t0, 4),
                                            'state': [round(v, 5) for v in list(q) + [g if g is not None else 0.0]],
                                            'action': [round(v, 5) for v in a], 'action_src': src}) + '\n')
                        self.rows += 1
                time.sleep(max(0.0, nxt - time.monotonic()))

    def stop(self):
        self.stop_evt.set()
        self.th_row.join(2.0)
        self.th_cam.join(3.0)
        info = dict(self.info(), frames=self.rows, jpeg_received=self.n_jpeg, rows_without_frame=self.no_frame_rows,
                    camera_error=self.cam_err, duration_s=round(time.monotonic() - self.t0, 2), task=self.task)
        info['ok'] = self.rows > 0
        with open(os.path.join(self.dir, 'meta.json'), 'w') as f:
            json.dump(dict(info, meta=self.meta, features=ARM6), f, ensure_ascii=False, indent=1)
        return info
