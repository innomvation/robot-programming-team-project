#!/usr/bin/env python3
"""운반 중 손목 사진 + YOLO 쥠 기록 (시험용, 12/16 리드). 아무것도 보내지 않고 판정에도 안 쓴다.

/ts/phase 가 drive 인 동안 PERIOD 초마다 손목 노드에 snap 을 부탁하고 (/ts/arm/vision_req, id grec_*),
돌아온 /ts/arm/wrist_photo 에 쥔 접시 YOLO 모델을 돌려 장마다 기록한다:
  인식 여부·확신도·상자 (화면 비율 cx, cy, w, h)·앞 장과의 상자 이동·그리퍼 값 g.
쥐고 있으면 접시 상자가 화면 안 같은 자리에 계속 나온다 (움직이지 않는 부분), 빈손이면 안 나오거나 움직인다.
drive 구간 하나 = 한 판 → OUT/<시각>/frames.csv + 사진, 끝나면 한 줄 요약 (log.txt 와 표준 출력).

physical_ai_server 안에서:  /opt/venv/bin/python -u grip_recorder.py
환경 변수: GREC_PERIOD (1.0), GREC_MODEL (쥔 접시 모델), GREC_CONF (0.25), GREC_OUT (/workspace/ts_grip_rec/out)
"""
import csv, json, os, sys, threading, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import edge_judge   # noqa: E402  (12/16 리드: 기준점 테두리 판정)

YOLO_DIR = os.environ.get('WV_YOLO_DIR', '/tmp/wy_yolo')
sys.path.insert(0, os.path.join(YOLO_DIR, 'pylib'))   # 손목 노드와 같은 ultralytics
MODEL = os.environ.get('GREC_MODEL', os.path.join(YOLO_DIR, 'models', 'white_disposable_plate_wrist_1207_held.pt'))
PERIOD = float(os.environ.get('GREC_PERIOD', 1.0))
USE_YOLO = os.environ.get('GREC_YOLO', '0') == '1'   # 12/16 실물: LIMO GPU 메모리 부족 (CUDA OOM) → 기본은 사진·g 만, YOLO 는 데스크탑 (analyze.py)
CONF = float(os.environ.get('GREC_CONF', 0.25))
OUT = os.environ.get('GREC_OUT', '/workspace/ts_grip_rec/out')
# 12/16 리드: '움직여도 안 바뀌는 부분' 판정. 최근 N 장 (160x120 흑백, 살짝 흐림) 에서 픽셀마다 최대-최소 < STILL_T 면 '안 바뀜'.
#   still_pct = 안 바뀐 픽셀 % (쥔 물건이 있으면 높음), bg_pct = 바뀐 픽셀 % (배경이 충분히 움직였나).
#   bg_pct < BG_MIN 이면 배경이 거의 안 움직여 빈손도 '안 바뀜' 으로 보이므로 판정 안 함 (judge 빈칸). 아직 시험값, 보내지 않음
STILL_N = int(os.environ.get('GREC_STILL_N', 5))
STILL_T = float(os.environ.get('GREC_STILL_T', 18))
BG_MIN = float(os.environ.get('GREC_BG_MIN', 40))
GRASP_S = float(os.environ.get('GREC_GRASP_S', 15))   # 12/16 리드: 주행 없이 '집기 + 쥠 판정' 만. 그리퍼가 닫히면 (g 0.3 위 → 0.1 아래) 이 초만큼 자동 기록
HELD_MIN = float(os.environ.get('GREC_HELD_MIN', 8))
COLS = ['k', 't', 'phase_s', 'still_pct', 'bg_pct', 'judge', 'why', 'seen', 'conf', 'cx', 'cy', 'w', 'h', 'move', 'g', 'n_boxes', 'infer_ms', 'photo']


class GripRecorder(Node):
    def __init__(self):
        super().__init__('grip_recorder')
        self.yolo = None
        if USE_YOLO:
            from ultralytics import YOLO
            self.yolo = YOLO(MODEL, task='detect')
        self.req = self.create_publisher(String, '/ts/arm/vision_req', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/ts/phase', self.on_phase, latched)
        self.create_subscription(String, '/ts/arm/status', self.on_arm, 10)
        self.create_subscription(CompressedImage, '/ts/arm/wrist_photo', self.on_photo, 10)
        # 12/16 리드: 주행 없이 팔만 쓸 때 손으로 켜고 끔. data "start 이름" (예: start held) / "stop"
        self.create_subscription(String, '/ts/grip_rec/cmd', self.on_cmd, 10)
        self.phase, self.g, self.sess, self.k, self.prev, self.rows = None, None, None, 0, None, []
        self.lock = threading.Lock()
        self.small = []
        self.create_timer(PERIOD, self.tick)
        self.say('켜짐: YOLO %s, %.1f 초마다, 기록 %s' % (os.path.basename(MODEL) if USE_YOLO else '끔 (사진만)', PERIOD, OUT))

    def say(self, s):
        print('[grip_rec] ' + s, flush=True)
        if self.__dict__.get('sess'):
            with open(os.path.join(self.sess['dir'], 'log.txt'), 'a') as f:
                f.write(time.strftime('%T ') + s + '\n')

    def on_arm(self, m):
        try:
            g = json.loads(m.data).get('g')
        except ValueError:
            return
        if g is None:
            return
        g = float(g)
        now = time.time()
        with self.lock:
            # 12/16 리드: 컵은 몸통이 넓어 그리퍼가 0.4 근처에서 멈춘다 (16:51 기록 빠짐).
            # 0.3 위에 있던 그리퍼가 0.1 아래로 가거나, 내려가다가 1 초 동안 0.03 안에서 멈추면 (0.6 아래) 닫힘으로 본다.
            hist = [(t0, g0) for t0, g0 in self.__dict__.get('g_hist', []) if now - t0 <= 1.0] + [(now, g)]
            self.g_hist = hist
            stopped = (len(hist) >= 3 and now - hist[0][0] >= 0.8 and g < 0.6
                       and max(x for _, x in hist) - min(x for _, x in hist) <= 0.03)
            if self.__dict__.get('g_hi') and (g < 0.1 or stopped) and self.sess is None:
                self.start('그리퍼 닫힘 g %.2f' % g, 'grasp')
                self.sess['until'] = time.time() + GRASP_S
                self.g_hi = False
            if g > 0.3 and not stopped:
                self.g_hi = True
            elif g < 0.1:
                self.g_hi = False
        self.g = g

    def start(self, why, label=''):
        name = time.strftime('%m%d_%H%M%S') + ('_' + label if label else '')
        d = os.path.join(OUT, name); os.makedirs(d, exist_ok=True)
        self.small, self.feats = [], []
        self.sess, self.k, self.prev, self.rows = {'name': name, 'dir': d, 't0': time.time(), 'manual': why == '손'}, 0, None, []
        self.say('시작 %s (%s)' % (name, why))

    def on_cmd(self, m):
        w = m.data.split()
        with self.lock:
            if w and w[0] == 'start':
                if self.sess is not None:
                    self.finish('새 start')
                self.start('손', w[1] if len(w) > 1 else '')
            elif w and w[0] == 'stop' and self.sess is not None:
                self.finish('stop')

    def on_phase(self, m):
        p = m.data
        if p == self.phase:
            return
        self.phase = p
        with self.lock:
            if p == 'drive' and self.sess is None:
                self.start('단계 drive')
            elif p != 'drive' and self.sess is not None and not self.sess.get('manual') and not self.sess.get('until'):
                self.finish(p)

    def tick(self):
        with self.lock:
            if self.sess is None:
                return
            if self.sess.get('until') and time.time() > self.sess['until']:
                self.finish('집기 기록 %.0f 초 끝' % GRASP_S)
                return
            self.k += 1
            rid = 'grec_%s_%03d' % (self.sess['name'], self.k)
        self.req.publish(String(data=json.dumps({'cmd': 'snap', 'id': rid})))

    def on_photo(self, m):
        fid = m.header.frame_id or ''
        if not fid.startswith('grec_'):
            return
        with self.lock:
            s = self.sess
            if s is None or not fid.startswith('grec_' + s['name']):
                return
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        cv2.imwrite(os.path.join(s['dir'], fid), img)
        t = time.time()
        st = self.still(img)
        if len(self.feats) == edge_judge.WIN:          # 12/16 리드: 판정 선 그린 사진도 같이 저장 (20 px 간격)
            try:
                cv2.imwrite(os.path.join(s['dir'], 'judge_' + fid), edge_judge.overlay(self.feats, img, st.get('judge', '')))
            except Exception as e:  # noqa: BLE001  그림 실패가 기록을 막지 않게
                print('[grip_rec] 판정 그림 실패: %s' % e, flush=True)
        if self.yolo is None:
            row = {'k': int(fid.rsplit('_', 1)[-1].split('.')[0]), 't': time.strftime('%T'), 'phase_s': round(t - s['t0'], 1),
                   'seen': '', 'conf': '', 'cx': '', 'cy': '', 'w': '', 'h': '', 'move': '', 'g': self.g, 'n_boxes': '', 'infer_ms': '', 'photo': fid}
            row.update(st)
            return self.write(s, row)
        r = self.yolo.predict(img, imgsz=640, device=0, half=True, conf=CONF, verbose=False)[0]
        ms = (time.time() - t) * 1000
        H, W = img.shape[:2]
        row = {'k': int(fid.rsplit('_', 1)[-1].split('.')[0]), 't': time.strftime('%T'), 'phase_s': round(t - s['t0'], 1),
               'seen': 0, 'conf': '', 'cx': '', 'cy': '', 'w': '', 'h': '', 'move': '', 'g': self.g,
               'n_boxes': len(r.boxes), 'infer_ms': round(ms), 'photo': fid}
        row.update(st)
        if len(r.boxes):
            i = int(r.boxes.conf.argmax())
            x1, y1, x2, y2 = [float(v) for v in r.boxes.xyxy[i]]
            box = ((x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)
            row.update(seen=1, conf=round(float(r.boxes.conf[i]), 3), cx=round(box[0], 3), cy=round(box[1], 3),
                       w=round(box[2], 3), h=round(box[3], 3))
            if self.prev is not None:
                row['move'] = round(float(np.hypot(box[0] - self.prev[0], box[1] - self.prev[1])), 3)
            self.prev = box
        else:
            self.prev = None
        self.write(s, row)

    def still(self, img):
        g = cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img, (160, 120)), cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.int16)
        self.small = (self.small + [g])[-STILL_N:]
        if len(self.small) < STILL_N:
            self.feats = (self.feats + [edge_judge.feats(img)])[-edge_judge.WIN:]
            return {'still_pct': '', 'bg_pct': '', 'judge': '', 'why': ''}
        a = np.stack(self.small)
        rng = a.max(0) - a.min(0)
        still = float((rng < STILL_T).mean() * 100)
        bg = 100.0 - still
        self.feats = (self.feats + [edge_judge.feats(img)])[-edge_judge.WIN:]
        judge, why = '', ''
        if bg >= BG_MIN and len(self.feats) == edge_judge.WIN:      # 배경이 움직였을 때만 (안 움직이면 빈손도 '같은 자리')
            judge, o = edge_judge.judge(self.feats)
            why = ' '.join('%s %d/%d' % (k, v[0], v[1]) for k, v in o.items() if v[1])
        return {'still_pct': round(still, 1), 'bg_pct': round(bg, 1), 'judge': judge, 'why': why}

    def write(self, s, row):
        with self.lock:
            if self.sess is not s:
                return
            self.rows.append(row)
            new = not os.path.exists(os.path.join(s['dir'], 'frames.csv'))
            with open(os.path.join(s['dir'], 'frames.csv'), 'a', newline='') as f:
                w = csv.DictWriter(f, COLS)
                if new:
                    w.writeheader()
                w.writerow(row)

    def finish(self, why):
        s, rows = self.sess, self.rows
        n = len(rows); seen = [r for r in rows if r['seen']]
        mv = [r['move'] for r in rows if r['move'] != '']
        if self.yolo is None:
            js = [r['judge'] for r in rows if r.get('judge')]
            sv = [r['still_pct'] for r in rows if r.get('still_pct') != '']
            self.say('끝 %s (%s): 사진 %d 장, %.0f 초, 안 바뀜 %% 중앙 %s, 판정 held %d · empty %d · 배경 정지 %d' % (
                s['name'], why, n, time.time() - s['t0'], round(float(np.median(sv)), 1) if sv else '-',
                js.count('held'), js.count('empty'), len(sv) - len(js)))
            if js:   # 12/16: 쥔 채 움직이면 같은 자리 테두리가 2 창 이상 나온다 (팔이 빨리 움직이는 창은 흔들려 empty 가 섞임)
                self.say('→ 쥠 판정: %s (held %d / empty %d, 기준 held 2 창 이상)' % ('쥠' if js.count('held') >= 2 else '빈손', js.count('held'), js.count('empty')))
            else:
                self.say('→ 쥠 판정: 못 함 (배경이 거의 안 움직임)')
            self.sess = None
            return
        self.say('끝 %s (단계 %s): %d 장 중 %d 장 접시 인식 (%.0f %%), 확신도 평균 %s, 상자 이동 평균 %s (화면 비율), %.0f 초' % (
            s['name'], why, n, len(seen), 100.0 * len(seen) / n if n else 0,
            round(float(np.mean([r['conf'] for r in seen])), 2) if seen else '-',
            round(float(np.mean(mv)), 3) if mv else '-', time.time() - s['t0']))
        self.sess = None


def main():
    rclpy.init()
    n = GripRecorder()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
