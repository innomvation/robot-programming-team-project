#!/usr/bin/env python3
"""손목 카메라 상주 노드: YOLO 인식 + 화면 맞추기(visual_align.servo)를 한 프로세스에서 한다. LIMO 의 physical_ai_server 컨테이너에서 돈다
(/opt/venv python: torch+CUDA, ultralytics(/tmp/wy_yolo/pylib), rclpy). 손목 카메라는 한 프로세스만 열 수 있어서 여기서만 연다.
팔 명령은 보내지 않는다 — 결과만 낸다. 팔은 ROS MCP 가 /ts/arm/traj 로 움직인다. 켜기/끄기: scripts/wrist_vision.sh.

토픽 (std_msgs/String JSON, rosbridge 9092 허용 목록 /ts/arm/* 안):
  /ts/arm/vision_req  요청  {"id": "v1", "cmd": "look", "object": "plate", "u": [dx 옮긴 양 m, joint1 돌린 양 rad], "reset": true,
                             "src": "yolo"|"blob", "wait_motion": true, "timeout_s": 25}
        look   = (wait_motion 이면 팔이 움직였다 멈출 때까지 기다린 뒤) 한 장 찍어 특징을 찾고 servo 한 걸음 계산. reset = 새 자리에서 처음 볼 때
        detect = 지금 한 장에서 특징만
        ("both": true 면 같은 사진에서 다른 src 의 특징도 feature_other 로 준다. teach 에 "target": {"x", "y"} 를 주면 그 값을 기준으로 쓴다)
        teach  = 지금 한 장의 특징을 그 물체의 기준으로 저장 {"dx_ok": 이 자리에서 잡히는 dx, "dj1_ok": 잡히는 joint1 보정, "u": 지금 자세} (J 는 있던 값 또는 접시 값으로 시작, servo 가 고친다)
  /ts/arm/vision      결과 (마지막 결과를 5 Hz 로 되풀이: ROS MCP subscribe_once 가 0.5 s 안에 받게). id 로 어느 요청의 답인지 본다.
특징: YOLO 상자의 왼쪽 변 x 와 세로 가운데 y (화면 가로 = 팔 앞뒤, 세로 = 좌우. arm_daemon.md 9-10). src "blob" = 흰 덩어리 (접시만).
"""
import json
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
YOLO_DIR = os.environ.get('WV_YOLO_DIR', '/tmp/wy_yolo')
sys.path.insert(0, os.path.join(YOLO_DIR, 'pylib'))
sys.path.insert(0, HERE)

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import visual_align as va  # noqa: E402

MODELS = {   # 물체 → (모델 파일, imgsz). 근거: 11/18 손목 사진 학습 (메인 세션 보고: 접시 99~100 %, 숟가락 79 %, 젓가락 85 %)
    'plate': ('white_disposable_plate_wrist_1118.pt', 640),
    'spoon': ('spoon_detector_wrist_1118.pt', 640),
    'chopsticks': ('chopsticks_detector_wrist_1118.pt', 960),
    'cup': (os.environ.get('WV_CUP_MODEL', 'cup_detector_wrist_1118.pt'), 960),
}
TEACH_DIR = os.environ.get('WV_TEACH_DIR', os.path.join(HERE, '..', 'config', 'visual_teach'))
OUT_DIR = os.environ.get('WV_OUT_DIR', '/tmp/ts_vision')
CONF_MIN = float(os.environ.get('WV_CONF', 0.5))
DEFAULT_J = {'dx': [-6650.0, 975.0], 'j1': [60.0, 900.0]}      # 접시에서 잰 값 (11/18). 다른 물체는 이 값으로 시작해 servo 가 고친다


class Vision(Node):
    def __init__(self):
        super().__init__('wrist_vision')
        self.pub = self.create_publisher(String, '/ts/arm/vision', 10)
        self.create_subscription(String, '/ts/arm/vision_req', self.on_req, 10)
        self.create_timer(0.2, self.repub)
        self.last = {'id': None, 'ok': True, 'note': 'ready', 't': time.time()}
        self.model = None; self.model_name = None
        self.state = {}                      # 물체 → servo state
        self.frame = None; self.still_since = None; self.last_motion = 0.0; self.bad = 0
        self.lock = threading.Lock(); self.busy = False
        os.makedirs(OUT_DIR, exist_ok=True)
        threading.Thread(target=self.cam_loop, daemon=True).start()

    # ---- 카메라: 계속 읽으며 마지막 사진과 '멈춘 지 얼마나 됐나' 를 갖고 있다
    def cam_loop(self):
        dev = int(os.environ.get('WV_DEV', 2)); cap = None; prev = None
        while rclpy.ok():
            if cap is None or not cap.isOpened():
                cap = cv2.VideoCapture(dev, cv2.CAP_V4L2); cap.set(3, 640); cap.set(4, 480); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, f = cap.read()
            if not ok:
                self.bad += 1; cap.release(); cap = None; time.sleep(0.5); continue
            g = cv2.cvtColor(cv2.resize(f, (160, 120)), cv2.COLOR_BGR2GRAY).astype(np.int16)
            d = 0.0 if prev is None else float(np.abs(g - prev).mean()); prev = g; now = time.time()
            with self.lock:
                self.frame = f
                if d > 4.0:
                    self.last_motion = now; self.still_since = None
                elif d < 1.5 and self.still_since is None:
                    self.still_since = now
            time.sleep(0.01)

    def repub(self):
        self.pub.publish(String(data=json.dumps(self.last, ensure_ascii=False)))

    def on_req(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            self.last = {'id': None, 'ok': False, 'why': 'JSON 이 아님', 't': time.time()}; return
        if self.busy:
            self.last = {'id': req.get('id'), 'ok': False, 'why': '앞 요청 처리 중', 't': time.time()}; return
        self.busy = True
        threading.Thread(target=self._serve, args=(req,), daemon=True).start()

    def _serve(self, req):
        t0 = time.time(); out = {'id': req.get('id'), 'cmd': req.get('cmd'), 'object': req.get('object', 'plate')}
        self.last = dict(out, ok=None, note='working', t=t0)
        try:
            out.update(self.run(req, t0))
        except Exception as e:     # 노드는 죽지 않고 이유를 낸다
            out.update(ok=False, why=repr(e))
        out['t_s'] = round(time.time() - t0, 2); out['t'] = time.time(); out['bad_reads'] = self.bad
        self.last = out; self.busy = False

    def wait_still(self, t0, timeout, need_motion):
        """팔이 (요청 뒤에) 움직였다가 0.8 s 멈출 때까지. 반환 (사진, 움직임을 봤나)."""
        while time.time() - t0 < timeout:
            with self.lock:
                moved = self.last_motion >= t0
                still = self.still_since is not None and time.time() - self.still_since >= 0.8
                f = None if self.frame is None else self.frame.copy()
            if f is not None and still and (moved or not need_motion):
                return f, moved
            time.sleep(0.05)
        with self.lock:
            return (None if self.frame is None else self.frame.copy()), self.last_motion >= t0

    def feature(self, obj, img, src):
        if src == 'blob':
            f = va.plate_feature(img)
            return (dict(f, src='blob') if f else None), []
        if self.model_name != obj:
            import torch
            from ultralytics import YOLO
            path, _ = MODELS[obj]
            self.model = None; torch.cuda.empty_cache()       # 메모리가 빠듯해 (Orin Nano 8 GB) 모델은 하나만 올린다
            self.model = YOLO(os.path.join(YOLO_DIR, 'models', path)); self.model_name = obj
        r = self.model.predict(img, imgsz=MODELS[obj][1], device=0, half=True, conf=0.25, verbose=False)[0]
        boxes = [[round(float(v), 1) for v in b] + [round(float(c), 2)] for b, c in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy())]
        good = [b for b in boxes if b[4] >= CONF_MIN]
        if not good:
            return None, boxes
        b = max(good, key=lambda b: b[4])
        return {'x': b[0], 'y': round((b[1] + b[3]) / 2, 1), 'conf': b[4], 'box': b[:4], 'src': 'yolo'}, boxes

    def teach_path(self, obj, src):
        return os.path.join(TEACH_DIR, '%s%s.json' % (obj if obj != 'plate' or src == 'yolo' else 'plate_1', '_yolo' if src == 'yolo' else ''))

    def save_teach(self, obj, src, req, tg):
        tp = self.teach_path(obj, src)
        t = {'target': {'x': tg['x'], 'y': tg['y']}, 'dx_ok': float(req['dx_ok']), 'dj1_ok': float(req.get('dj1_ok', 0.0)),
             'u_at_teach': req.get('u', [0, 0]), 'J': DEFAULT_J, 'src': src,
             'note': '기준 = 이 화면일 때 잡기 dx 는 dx_ok, joint1 보정은 dj1_ok (그 사진을 찍은 high 자세가 u_at_teach). %s' % time.strftime('%F %T')}
        if os.path.exists(tp):
            t['J'] = json.load(open(tp)).get('J', DEFAULT_J)
        if req.get('J'):
            t['J'] = req['J']
        json.dump(t, open(tp, 'w'), indent=1, ensure_ascii=False)
        return {'ok': True, 'taught': tp, 'target': t['target']}

    def run(self, req, t0):
        cmd, obj, src = req.get('cmd', 'look'), req.get('object', 'plate'), req.get('src', 'yolo')
        if obj not in MODELS:
            return {'ok': False, 'why': '모르는 물체 %r (%s)' % (obj, ', '.join(MODELS))}
        if cmd == 'teach' and req.get('target'):      # 앞서 찍은 사진의 특징으로 기준을 기록 (지금 사진은 안 본다)
            return self.save_teach(obj, src, req, req['target'])
        img, moved = self.wait_still(t0, float(req.get('timeout_s', 25)), bool(req.get('wait_motion', cmd == 'look')))
        if img is None:
            return {'ok': False, 'why': '카메라에서 사진을 못 읽음'}
        t1 = time.time(); f, boxes = self.feature(obj, img, src); infer_ms = round((time.time() - t1) * 1000, 1)
        im = img.copy()
        for b in boxes:
            cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 255), 2)
        if f:
            cv2.circle(im, (int(f['x']), int(f['y'])), 6, (0, 0, 255), -1)
        cv2.imwrite(os.path.join(OUT_DIR, 'last.jpg'), im); cv2.imwrite(os.path.join(OUT_DIR, '%s.jpg' % (req.get('id') or 'last')), im)
        out = {'ok': f is not None, 'feature': f, 'boxes': boxes[:5], 'moved': moved, 'infer_ms': infer_ms, 'src': src}
        if req.get('both'):                     # 같은 사진에서 다른 방법의 특징도 (blob 으로 맞춘 자리에서 YOLO 기준을 기록할 때)
            out['feature_other'] = self.feature(obj, img, 'blob' if src == 'yolo' else 'yolo')[0]
        if f is None:
            out['why'] = '%s 를 못 찾음 (신뢰도 %.2f 이상 없음)' % (obj, CONF_MIN)
            return out
        if cmd == 'detect':
            return out
        tp = self.teach_path(obj, src)
        if cmd == 'teach':
            return dict(out, **self.save_teach(obj, src, req, f))
        if not os.path.exists(tp):
            return dict(out, ok=False, why='기준 파일 없음: %s (먼저 teach)' % tp)
        t = json.load(open(tp)); key = obj + ':' + src
        if req.get('reset'):
            self.state.pop(key, None)
        u0 = t.get('u_at_teach', [0, 0]); u = [float(v) for v in req.get('u', [0, 0])]
        step, st = va.servo(t, self.state.get(key), img, [u[0] - u0[0], u[1] - u0[1]], feature=f)
        if st:
            self.state[key] = st
        for k in ('u', 'next_u'):                     # 기준을 찍은 자세만큼 되돌려 '기준 high 에서 옮긴 양' 으로 돌려준다
            if k in step:
                step[k] = [round(step[k][0] + u0[0], 4), round(step[k][1] + u0[1], 4)]
        if step.get('done'):
            step['grasp_dx'] = round(t['dx_ok'] + u[0] - u0[0], 4); step['grasp_dj1'] = round(t.get('dj1_ok', 0.0) + u[1] - u0[1], 4)
        out.update(step)
        return out


def main():
    rclpy.init()
    n = Vision()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
