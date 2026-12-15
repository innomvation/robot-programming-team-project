#!/usr/bin/env python3
"""손목 카메라 상주 노드: YOLO 인식 + 화면 맞추기(visual_align.servo)를 한 프로세스에서 한다. LIMO 의 physical_ai_server 컨테이너에서 돈다
(/opt/venv python: torch+CUDA, ultralytics(/tmp/wy_yolo/pylib), rclpy). 손목 카메라는 한 프로세스만 열 수 있어서 여기서만 연다.
look·detect·teach 는 결과만 낸다 (팔은 ROS MCP 가 움직임). pick 은 노드가 /ts/arm/traj 로 팔 명령도 보낸다. 켜기/끄기: scripts/wrist_vision.sh.

토픽 (std_msgs/String JSON, rosbridge 9092 허용 목록 /ts/arm/* 안):
  /ts/arm/vision_req  요청  {"id": "v1", "cmd": "look", "object": "plate", "u": [dx 옮긴 양 m, joint1 돌린 양 rad], "reset": true,
                             "src": "yolo"|"blob", "wait_motion": true, "timeout_s": 25}
        look   = (wait_motion 이면 팔이 움직였다 멈출 때까지 기다린 뒤) 한 장 찍어 특징을 찾고 servo 한 걸음 계산. reset = 새 자리에서 처음 볼 때
        detect = 지금 한 장에서 특징만
        approach = 표준 접근 자세로 {"object_id": ...}: 쥘 자리 바로 위 9 cm·숙임 1.0 rad 에서 멈춤 (approach_pose 정의, 모방학습 녹화·ACT 를 거기서 시작, 11/21·11/22)
        grip_check = 그리퍼만 열기·닫기 3회, 위치·전류·유격 기록 (11/21)
        get    = 모든 물건 공통 입구 {"object": ...}: 그 물건에 있는 자료(손으로 가르친 자세 > 카메라 기준)로 같은 규칙(닿는지 검사·need_move·쥐자마자 판단·다시 잡기)으로 잡는다
        taught_pick = 사람이 손으로 잡아 준 자세(config/visual_teach/<preset>_taught.json)로 잡기. 쥐자마자 그리퍼 값으로 판단, 못 잡았으면 옮겨서 다시 (LIMO 혼자).
        calib  = 물체가 제자리에 있을 때 그 물체(preset)의 기준 화면과 화면→팔 관계를 한 번에 잰다 (보기 3번, 그 뒤 스스로 든 자세로). 새 물체는 이것부터.
        place  = 쥔 물건을 놓는다: {"side": "left"|"right", "x", "y" (LIMO base_link 기준 물건 가운데 m), "z_top": 0.162 (놓을 면 높이 m)}. pick 에 "mode": "carry" 를 주면
                 되놓지 않고 쥔 채 든 기본 자세에서 끝나므로, 그다음에 place 를 보낸다.
        (pick 은 시작 자세에서 물체가 안 보이면 둘레를 훑고, 신뢰도 0.25 이상인 상자가 보이면 그쪽으로 다가가 다시 본다. 잡기 직전에는 0.5 이상이어야 한다)
        (기준 파일에 "fixed": true 가 있으면 pick 은 보지 않고 기록한 dx_ok·dj1_ok·open_g 로 바로 잡는다: 자리가 늘 같은 물체용. "look": true 로 강제로 보기)
        pick   = LIMO 혼자 끝까지: high 에서 보기 → 보정 (최대 max_looks 번) → 잡기 → 3 s 들기 → 정해진 자리에 되놓기 → 든 자세.
                 {"object": "plate", "preset": "plate_1", "tol_px": 25, "speed": 0.8, "fresh": false}. fresh = 지난번 잡힌 자세를 안 쓰고 처음부터. 이때만 노드가 /ts/arm/traj 로 팔 명령을 보낸다 (팔 데몬의 검사를 그대로 거친다).
                 결과: held (그리퍼 값으로 판단), looks (걸음마다 화면 오차), n_looks, grasp_s. 멈추려면 /ts/arm/stop.
        ("both": true 면 같은 사진에서 다른 src 의 특징도 feature_other 로 준다. teach 에 "target": {"x", "y"} 를 주면 그 값을 기준으로 쓴다)
        (teach 의 "yref": "y1"|"y2"|"yc" = 세로 특징으로 상자의 위 변 / 아래 변 / 가운데 중 무엇을 쓸지. 상자가 잘리는 물체는 안 잘리는 변)
        teach  = 지금 한 장의 특징을 그 물체의 기준으로 저장 {"dx_ok": 이 자리에서 잡히는 dx, "dj1_ok": 잡히는 joint1 보정, "u": 지금 자세} (J 는 있던 값 또는 접시 값으로 시작, servo 가 고친다)
  /ts/arm/vision      결과 (마지막 결과를 5 Hz 로 되풀이: ROS MCP subscribe_once 가 0.5 s 안에 받게). id 로 어느 요청의 답인지 본다.
특징: YOLO 상자의 왼쪽 변 x 와 세로 가운데 y (화면 가로 = 팔 앞뒤, 세로 = 좌우. arm_daemon.md 9-10). src "blob" = 흰 덩어리 (접시만).
"""
import json
import math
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
from sensor_msgs.msg import CompressedImage  # noqa: E402

import visual_align as va  # noqa: E402

MODELS = {   # 물체 → (모델 파일, imgsz). 근거: 11/18 손목 사진 학습 (메인 세션 보고: 접시 99~100 %, 숟가락 79 %, 젓가락 85 %)
    # 12/11: 쥔 접시도 보는 새 모델 (white_disposable_plate_wrist_1207_held.pt, 정후 12/10 배포 요청서) 을 환경 변수로 고름. 기본은 예전 파일 (되돌리기 쉽게)
    'plate': (os.environ.get('WV_PLATE_MODEL', 'white_disposable_plate_wrist_1207_held.pt'), 640),
    # 숟가락·젓가락 방향 상자(OBB) 모델을 학습하면 파일 이름만 바꿔 넣는다 (WV_SPOON_MODEL·WV_CHOP_MODEL). 노드는 결과에 obb 가 있으면 방향을 읽는다
    # 11/19 다시 학습한 모델 (검토: robot-programming-team-project feature/wrist-yolo-review-1119 docs/status/2026-11-19-wrist-yolo-review.md):
    # 숟가락 검출 49 → 74 %, 젓가락 68 → 87 %, 종이컵 89 → 99 % (컵은 입력 960 → 640). 옛 1118 파일은 LIMO 에 남겨 둠 (환경 변수로 되돌림)
    'spoon': (os.environ.get('WV_SPOON_MODEL', 'spoon_detector_wrist_1119.engine'), int(os.environ.get('WV_SPOON_IMGSZ', 640))),
    'chopsticks': (os.environ.get('WV_CHOP_MODEL', 'chopsticks_detector_wrist_1119.engine'), int(os.environ.get('WV_CHOP_IMGSZ', 960))),
    # 11/19: 같은 onnx(1119)로 LIMO 에서 만든 FP16 TensorRT 엔진이 기본. 손목 사진 24장 비교에서 .pt 와 상자·conf 가 같고 (컵 conf 0.401 경계 상자 1개만 차이)
    # 처리 시간 컵 38 → 20 ms, 숟가락 37 → 17 ms, 젓가락 43 → 35 ms. 엔진 파일이 없으면 같은 이름의 .pt 로 (로그에 남김)
    'cup': (os.environ.get('WV_CUP_MODEL', 'paper_cup_detector_wrist_1119.engine'), int(os.environ.get('WV_CUP_IMGSZ', 640))),
}
TEACH_DIR = os.environ.get('WV_TEACH_DIR', os.path.join(HERE, '..', 'config', 'visual_teach'))
GRASP_DZ = {'plate': -0.03}
# 물건별 '쥠' 판정 그리퍼 기준 (이보다 크면 쥠). 가르친 자세 파일 값(컵 0.10)보다 먼저. 11/26 실물: 접시를 실제로 쥐었는데 얇아서
# 그리퍼가 0.10 아래까지 닫혀 '빈손' 으로 보고 접은 뒤 다시 집으러 감. 허공 닫힘은 -0.14 → 접시는 그 사이 -0.11
GRIP_HELD_MIN = {'plate': -0.11}
# 손목 카메라로 쥠 확인 (11/26 리드: "손목 카메라로 집는 걸 확인하면 안 되니"). 쥐고 든 직후 사진에서 그 물건 상자가 화면의
# 이만큼 넘게 차지하면 쥠. 얇아서 그리퍼 값으로는 빈손과 구별이 어려운 물건만 (값은 첫 실물 기록으로 맞출 것: 확인 필요)
CAM_HELD_MIN_AREA = {'plate': float(os.environ.get('WV_CAM_HELD_PLATE', 0.12))}   # 물건별 쥐는 높이 보정 m (가르친 쥐기 자세가 컵 것이라 접시는 낮춤, 11/26 리드)
OUT_DIR = os.environ.get('WV_OUT_DIR', '/tmp/ts_vision')
CONF_MIN = float(os.environ.get('WV_CONF', 0.5))
# 물체마다 '이 정도면 그 물체' 로 보는 신뢰도 (LIMO ~/ts_models/wy_yolo_backup_1118/README.txt 의 추천값: 숟가락·젓가락은 실제 물체도 0.4~0.55 로 낮게 나온다)
# 11/30: 컵 0.4 → 0.25 (실물: 식기함 반대편의 진짜 컵이 0.27~0.31 이라 버려짐)
CONF_OBJ = {'plate': 0.5, 'cup': 0.25, 'spoon': 0.25, 'chopsticks': 0.25}   # 숟가락·젓가락 0.25: 받침 컵 안 수저까지 넣어 다시 채점한 결과 (검토 문서 b951541) — 0.4 면 쥐기 직전 숟가락 17/17 → 15/17, 0.25 의 오탐 4/73 은 흰 컵 안쪽이라 다가가 다시 볼 때 걸러짐
CONF_SEARCH = float(os.environ.get('WV_CONF_SEARCH', 0.25))   # 찾는 동안은 이 정도면 '그쪽에 뭔가 있다' 로 보고 다가가서 다시 본다 (잡기 직전에는 CONF_MIN)
SCAN = [(0.0, 0.2), (0.0, -0.2), (0.04, 0.0), (0.04, 0.2), (0.04, -0.2), (-0.03, 0.0), (0.0, 0.4), (0.04, 0.4)]   # 아무것도 안 보일 때 시작 자세에서 옮겨 볼 (dx m, joint1 rad)
DEFAULT_J = {'dx': [-6650.0, 975.0], 'j1': [60.0, 900.0]}      # 접시에서 잰 값 (11/18). 다른 물체는 이 값으로 시작해 servo 가 고친다


class Vision(Node):
    def __init__(self):
        super().__init__('wrist_vision')
        self.pub = self.create_publisher(String, '/ts/arm/vision', 10)
        self.create_subscription(String, '/ts/arm/vision_req', self.on_req, 10)
        self.create_timer(0.2, self.repub)
        # 11/26 리드: LIMO 부하 때문에 주행과 팔을 번갈아 쓴다. BT 의 /ts/phase 가 drive 면 놀 때 YOLO(식기 자동 찍기)를 쉬고
        # 카메라는 연 채 천천히(5 장/초) 읽는다. 요청이 오면 phase 와 상관없이 바로 원래대로 처리한다
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.phase = 'arm'
        self.create_subscription(String, os.environ.get('WV_PHASE_TOPIC', '/ts/phase'), self.on_phase,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.traj_pub = self.create_publisher(String, '/ts/arm/traj', 10)       # pick 때만 쓴다 (데몬의 검사를 거치는 입구)
        # 저장한 손목 사진을 같은 이름으로 토픽에도 낸다 (header.frame_id = 파일 이름). 실행기(ts_apps 컨테이너)는 docker cp 를 못 쓰고,
        # 이 컨테이너(ROBOTIS physical_ai_server)에 공유 폴더를 붙이려면 컨테이너를 새로 만들어야 해서, Jazzy 한 그래프 위의 토픽으로 넘긴다 (11/19).
        self.photo_pub = self.create_publisher(CompressedImage, '/ts/arm/wrist_photo', 20)
        # 실행기가 팔 동작과 주행을 겹치게 (11/19 실행기 요청): 잡음·놓음·비킴 순간을 따로 낸다. 형식은 docs/setup/arm_daemon.md 9-19
        self.phase_pub = self.create_publisher(String, '/ts/arm/vision_events', 20)
        self.watch = {}             # traj id → {'role': grasp|lift|place, 'rid': 노드 요청 id, 'gmin', 'carry'}
        self.queued = None          # 바쁠 때 받아 둔 다음 요청 하나
        self.phases = {}            # 노드 요청 id → 지금까지 낸 순간들
        self.arm_events = {}        # traj id → 데몬 단계 이벤트 목록 (임시책 C2: 단계 진행을 값으로 짐작하지 않고 이벤트로 안다)
        self.create_subscription(String, '/ts/arm/events', self.on_arm_event, 50)
        self.create_subscription(String, '/ts/arm/status', self.on_arm, 10)
        self.arm = None; self.arm_t = 0.0
        self.create_subscription(String, '/ts/arm/result', self.on_result, 10)
        self.results = {}           # traj id → 결과 (거부 포함). status 의 last_result 는 마지막 것만 남아 이어 보낸 traj 의 거부를 놓친다
        self.last = {'id': None, 'ok': True, 'note': 'ready', 't': time.time()}
        self.model = None; self.model_name = None
        self.models = {}                     # 12/11: 물건 → 올린 모델 (켤 때 다 올리고 내리지 않음, WV_ONE_MODEL=1 이면 예전처럼 하나만)
        self.state = {}                      # 물체 → servo state
        self.frame = None; self.still_since = None; self.last_motion = 0.0; self.bad = 0
        import collections
        self.clip_buf = collections.deque(maxlen=int(4 * float(os.environ.get('WV_CLIP_S', 60))))
        self.lock = threading.Lock(); self.busy = False; self.qlock = threading.Lock()
        os.makedirs(OUT_DIR, exist_ok=True)
        threading.Thread(target=self.cam_loop, daemon=True).start()
        threading.Thread(target=self.preload, daemon=True).start()
        # RViz·휴대폰 앱용 식기 도형 /ts/arm/object_markers (11/19 메인·팀장 요청, object_markers.py). 실패해도 잡기는 그대로
        try:
            from object_markers import ObjectMarkers
            self.markers = ObjectMarkers(self, TEACH_DIR, MODELS, CONF_OBJ)
        except Exception as e:
            self.markers = None; self.get_logger().warn('식기 마커 끔: %r' % e)

    def on_phase(self, msg):
        ph = (msg.data or '').strip().lower()
        if ph in ('drive', 'arm', 'idle') and ph != self.phase:
            self.get_logger().info('phase %s -> %s' % (self.phase, ph))
            self.phase = ph

    def lean(self):
        """주행 중·대기 중이고 요청을 처리하지 않을 때만 가볍게.
        12/15 리드: 주문 없을 때 (idle) 도 YOLO 자동 찍기를 쉼 (대기 중 CPU 16 %). 요청이 오면 phase 와 상관없이 바로 처리"""
        return self.phase in ('drive', 'idle') and not self.busy

    # ---- 카메라: 계속 읽으며 마지막 사진과 '멈춘 지 얼마나 됐나' 를 갖고 있다
    def cam_loop(self):
        # WV_DEV: 번호(0) 또는 경로. 경로는 /dev/v4l/by-id/... 를 권장 — 번호는 꽂는 순서·Orbbec 드라이버에 따라 바뀐다 (11/18 video2 → video0, Jazzy 포팅 뒤에도 바뀔 수 있음)
        dv = os.environ.get('WV_DEV', '0'); dev = int(dv) if dv.isdigit() else os.path.realpath(dv); cap = None; prev = None
        while rclpy.ok():
            if cap is None or not cap.isOpened():
                cap = cv2.VideoCapture(dev, cv2.CAP_V4L2); cap.set(3, 640); cap.set(4, 480); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            t_req = time.time()
            ok, f = cap.read()
            if not ok:
                self.bad += 1; cap.release(); cap = None; time.sleep(0.5); continue
            g = cv2.cvtColor(cv2.resize(f, (160, 120)), cv2.COLOR_BGR2GRAY).astype(np.int16)
            d = 0.0 if prev is None else float(np.abs(g - prev).mean()); prev = g; now = time.time()
            # 블랙박스: 최근 CLIP_S 초를 4 장/초, 320x240 JPEG 로 메모리에 담아 둔다 → 실패하면 그 직전을 GIF 로 (11/19 리드:
            # "실패하기 직전을 GIF 로 찍어 판별"). 팔 관절·그리퍼 값도 같이 적어 어느 구간에서 부딪혔는지 본다
            if now - getattr(self, 'clip_last', 0.0) >= (1.0 if self.lean() else 0.25):
                self.clip_last = now
                okj, buf = cv2.imencode('.jpg', cv2.resize(f, (320, 240)), [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                if okj:
                    a = self.arm or {}
                    self.clip_buf.append((now, buf.tobytes(), a.get('q'), a.get('g'), a.get('ros_run_id')))
            with self.lock:
                self.frame = f
                self.frame_t = t_req          # 이 사진은 적어도 이 시각 뒤에 찍힌 것 (읽기를 시작한 시각)
                if d > 4.0:
                    self.last_motion = now; self.still_since = None
                elif d < 1.5 and self.still_since is None:
                    self.still_since = now
            time.sleep(0.2 if self.lean() else 0.01)

    def on_arm(self, msg):
        try:
            self.arm = json.loads(msg.data); self.arm_t = time.time()
        except ValueError:
            pass

    def preload(self):
        """켜질 때 모델을 미리 올린다: 안 하면 첫 집기에서 팔이 든 자세로 약 7 s 기다린다 (11/18 리드: "왜 가만히 있냐")."""
        objs = [o.strip() for o in os.environ.get('WV_PRELOAD', 'plate,cup,chopsticks,spoon').split(',') if o.strip() in MODELS]
        with self.qlock:                     # 요청 처리와 같은 잠금 (11/19 검토 #7: 미리 올리는 중 받아 둔 요청이 버려지지 않게)
            if self.busy:
                return
            self.busy = True
        try:
            for obj in objs:                 # 12/11: 쓸 모델을 켤 때 다 올리고 한 번씩 돌려 둠 (TensorRT 준비까지)
                self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')
            self.last = {'id': None, 'ok': True, 'note': 'ready (%s 모델 올림)' % ','.join(objs), 't': time.time()}
        except Exception as e:
            self.last = {'id': None, 'ok': False, 'why': '모델 미리 올리기 실패: %r' % e, 't': time.time()}
        finally:
            with self.qlock:
                nxt, self.queued = self.queued, None
                if nxt is None:
                    self.busy = False
            if nxt is not None:
                self._serve(nxt)

    def on_result(self, msg):
        try:
            r = json.loads(msg.data)
            if r.get('id') is not None:
                self.results[r['id']] = r
                if len(self.results) > 50:
                    self.results.pop(next(iter(self.results)))
        except ValueError:
            pass

    def save_clip(self, name, t_from=None, last_s=None, step=1):
        """블랙박스에서 [t_from, 지금] (또는 최근 last_s 초) 를 OUT_DIR/clips/<name>.gif 로. 칸마다 시각·실행 id·그리퍼·관절을 적는다."""
        from PIL import Image
        now = time.time()
        t_from = (now - float(last_s)) if last_s else (t_from or now - 30)
        rows = [r for r in list(self.clip_buf) if r[0] >= t_from][::max(1, int(step))]
        if not rows:
            return None
        frames = []
        for t, jpg, q, g, rid in rows:
            im = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            txt1 = '%+.1fs %s g=%s' % (t - rows[-1][0], rid or '', '-' if g is None else '%.2f' % g)
            txt2 = 'q=' + ('-' if not q else ' '.join('%.2f' % v for v in q))
            for y, tx in ((14, txt1), (30, txt2)):
                cv2.putText(im, tx, (4, y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 3)
                cv2.putText(im, tx, (4, y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
            frames.append(Image.fromarray(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)))
        d = os.path.join(OUT_DIR, 'clips'); os.makedirs(d, exist_ok=True)
        p = os.path.join(d, '%s.gif' % name)
        frames[0].save(p, save_all=True, append_images=frames[1:], duration=250 * max(1, int(step)), loop=0)
        return p

    def save(self, fname, img):
        """손목 사진을 OUT_DIR/fname 에 쓰고 /ts/arm/wrist_photo 로도 낸다 (실행기가 받아 로그에 저장)."""
        cv2.imwrite(os.path.join(OUT_DIR, fname), img)
        try:
            ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if ok:
                m = CompressedImage(format='jpeg', data=buf.tobytes())
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = fname
                self.photo_pub.publish(m)
        except Exception as e:      # 사진 내기가 실패해도 집기는 계속
            self.get_logger().warn('손목 사진 토픽 실패 %s: %r' % (fname, e))

    def repub(self):
        self.pub.publish(String(data=json.dumps(self.last, ensure_ascii=False)))

    def on_req(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            self.last = {'id': None, 'ok': False, 'why': 'JSON 이 아님', 't': time.time()}; return
        with self.qlock:
            # 같은 id 를 다시 받으면 무시 (11/19: vision_cli 가 닿았는지 확인될 때까지 같은 요청을 다시 보낸다 → 두 번 실행 막기)
            seen = getattr(self, 'seen_ids', None)
            if seen is None:
                seen = self.seen_ids = []
            rid = req.get('id')
            if rid is not None and rid in seen:
                return
            if rid is not None:
                seen.append(rid); del seen[:-50]
            if self.busy:
                # 바쁘면 하나는 받아 두었다가 지금 것이 끝나면 바로 한다 (11/19 실행기 요청). 둘째부터는 거부하되 무엇 때문에 바쁜지 알린다
                cur = self.last or {}
                if self.queued is None:
                    self.queued = req
                    self.emit(req.get('id'), 'queued', after=cur.get('id'))
                    return
                self.emit(req.get('id'), 'refused', why='busy: %s 처리 중 (%.0f s 째, %s), 대기열도 참 (%s)' % (
                    cur.get('id'), time.time() - float(cur.get('t') or time.time()), cur.get('note', ''), self.queued.get('id')))
                return
            self.busy = True
        threading.Thread(target=self._serve, args=(req,), daemon=True).start()

    def emit(self, rid, phase, **kw):
        """/ts/arm/vision_events 한 줄 + 지금 상태(self.last)에도 남긴다 (5 Hz /ts/arm/vision 으로도 보이게)."""
        d = dict(kw, id=rid, phase=phase, t=round(time.time(), 3))
        self.phase_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        self.phases.setdefault(rid, []).append(phase)
        if getattr(self, 'markers', None) is not None:
            try:
                self.markers.on_phase(phase, (self.last or {}).get('object', 'cup'), kw.get('held'))
            except Exception as e:
                self.get_logger().warn('식기 마커 실패: %r' % e)
        if (self.last or {}).get('id') == rid:
            self.last = dict(self.last, phase=phase, phases=list(self.phases[rid]))

    def ev_wait(self, tid, pred, timeout, what, first_s=8.0):
        """데몬 이벤트 중 pred 를 만족하는 것을 기다려 돌려준다. 그 traj 의 이벤트가 first_s 안에 하나도 안 오면 None (옛 데몬 → 예전 방식으로).
        traj 가 실패로 끝나면 RuntimeError."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            evs = self.arm_events.get(tid) or []
            for e in evs:
                if pred(e):
                    return e
            if any(e.get('phase') == 'end' for e in evs):
                end = next(e for e in evs if e.get('phase') == 'end')
                raise RuntimeError('%s 전에 traj %s 가 끝남 (ok %s code %s)' % (what, tid, end.get('ok'), end.get('code')))
            if not evs and time.time() - t0 > first_s:
                return None
            time.sleep(0.05)
        raise RuntimeError('%s 시간 초과 (%s, %.0f s)' % (what, tid, timeout))

    def grip_close_ev(self, tid, phase, timeout=90):
        """그 traj 의 쥐기(닫기) 단계 시작 또는 끝 이벤트."""
        e = self.ev_wait(tid, lambda e: e.get('phase') == phase and e.get('op') == 'G' and e.get('closing'), timeout, '쥐기 ' + phase)
        if e is not None and phase == 'step_end' and not e.get('ok'):
            # 멈춤·실패로 끝난 쥐기: 열린 그리퍼 값이 '잡음' 으로 보여 들기를 보내면 안 된다 (11/19 2차 검토 #1)
            raise RuntimeError('쥐기 단계가 실패/멈춤으로 끝남 (%s): %s' % (tid, e.get('why')))
        return e

    def grip_log(self, obj, preset, rid, g, held, gmin, photo=None, **kw):
        """잡기 판단 표본 하나를 TEACH_DIR/grip_log.jsonl 에 덧붙인다 (임시책 D1: 기준 −0.04·0.30 은 표본 4~6개로 정했다).
        나중에 사진을 보고 실제로 잡았는지 (truth) 를 적으면 물체별 분포로 기준을 다시 정할 수 있다. 기준 파일과 같은 곳이라 다시 올려도 남는다."""
        try:
            with open(os.path.join(TEACH_DIR, 'grip_log.jsonl'), 'a') as f:
                f.write(json.dumps(dict(kw, t=time.strftime('%F %T'), object=obj, preset=preset, id=rid, grip=g, held=held, gmin=gmin,
                                        photo=photo, truth=None), ensure_ascii=False) + '\n')
        except OSError as e:
            self.get_logger().warn('grip_log 쓰기 실패: %r' % e)

    def mark(self, tr, role, rid, gmin=None, carry=True):
        """이 traj 의 데몬 단계 이벤트를 실행기용 순간(held·grasped·released·clear)으로 바꾸도록 적어 둔다."""
        self.watch[tr['id']] = {'role': role, 'rid': rid, 'gmin': gmin, 'carry': carry}
        return tr

    def on_arm_event(self, msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        lst = self.arm_events.setdefault(e.get('id'), [])
        lst.append(e)
        if len(self.arm_events) > 60:                       # 오래된 traj 것은 버린다
            for k in list(self.arm_events)[:20]:
                self.arm_events.pop(k, None)
        w = self.watch.get(e.get('id'))
        if not w:
            return
        role, rid, ph = w['role'], w['rid'], e.get('phase')
        if ph == 'step_end' and role in ('grasp', 'lift') and e.get('op') == 'J':
            g = e.get('g'); held = None if g is None or w['gmin'] is None else bool(g > float(w['gmin']))
            w['held'] = held
            self.emit(rid, 'held', held=held, grip=g, traj=e['id'])            # 쥔 채 들어 올림 (아직 식기함 위)
        elif ph == 'step_end' and role == 'place' and e.get('op') == 'G' and not e.get('closing') and e.get('ok'):
            self.emit(rid, 'released', grip=e.get('g'), traj=e['id'])           # 놓고 그리퍼를 연 순간 (팔은 아직 식탁 위)
        elif ph == 'end':
            self.watch.pop(e['id'], None)
            if not e.get('ok'):
                return
            if role in ('grasp', 'lift') and w['carry']:
                self.emit(rid, 'grasped', held=w.get('held'), traj=e['id'])    # 쥔 채 운반 자세에 들어감
            if e.get('fold_done'):                    # 접기를 실제로 끝냈을 때만 '주행해도 됨' (11/19 검토 #3)
                self.emit(rid, 'clear', traj=e['id'])                           # 팔이 가구에서 빠짐 → 주행해도 됨

    def _serve(self, req):
        t0 = time.time(); out = {'id': req.get('id'), 'cmd': req.get('cmd'), 'object': req.get('object', 'plate')}
        if getattr(self, 'markers', None) is not None and req.get('cmd') in ('place', 'overview_place'):
            self.markers.place_where = 'table' if req.get('cmd') == 'place' else 'holder'
        self.last = dict(out, ok=None, note='working', t=t0)
        try:
            out.update(self.run(req, t0))
        except Exception as e:     # 노드는 죽지 않고 이유를 낸다
            out.update(ok=False, why=repr(e))
        out['t_s'] = round(time.time() - t0, 2); out['t'] = time.time(); out['bad_reads'] = self.bad
        # 놓기는 성공 판정이어도 남긴다 (11/19: 그리퍼는 열렸는데 컵이 넘어진 놓기 실패를 로봇이 몰랐다)
        if req.get('cmd') in ('overview_pick', 'overview_place', 'taught_pick') and (not out.get('ok') or req.get('clip') or req.get('cmd') == 'overview_place'):
            try:      # 실패(또는 clip 요청, 놓기)면 이 요청 동안의 손목 영상을 GIF 로 (길면 2 장마다 1 장)
                out['clip'] = self.save_clip('%s' % req.get('id'), t_from=t0 - 1.0, step=1 if out['t_s'] < 40 else 2)
            except Exception as e:
                out['clip_err'] = repr(e)
        out['phases'] = self.phases.pop(req.get('id'), [])
        self.last = out
        with self.qlock:
            nxt, self.queued = self.queued, None
            if nxt is not None and not out.get('ok'):
                # 앞 요청이 실패·멈춤으로 끝났으면 받아 둔 요청은 실행하지 않는다 (멈춤 직후 팔이 다시 움직이지 않게, 11/19 검토 #1)
                self.emit(nxt.get('id'), 'refused', why='앞 요청 %s 가 실패/멈춤으로 끝나 받아 둔 요청을 버림' % out.get('id'))
                nxt = None
            if nxt is None:
                self.busy = False
        if nxt is not None:
            self._serve(nxt)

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

    def feature(self, obj, img, src, conf_min=None, near=None, q_at=None):
        if src == 'blob':
            f = va.plate_feature(img)
            return (dict(f, src='blob') if f else None), []
        if self.model_name != obj:
            # 12/11: 예전에는 물건이 바뀔 때마다 앞 모델을 내리고 새로 올렸다. 주문 도중 (팔·ACT·Nav2 가 메모리를 다 쓴 때) 에 올리다가
            # 'CUDA out of memory' 로 컵 찾기가 두 번 실패 (12/11 13:47, 빈 메모리 150 MB). YOLO11n 은 모델 하나가 몇 MB 라
            # 켤 때 (메모리가 남을 때) 모두 올려 두고 바꿔 쓰기만 한다. WV_ONE_MODEL=1 이면 예전처럼 하나만
            if obj not in self.models:
                import torch
                from ultralytics import YOLO
                path, _ = MODELS[obj]
                if os.environ.get('WV_ONE_MODEL', '0') == '1':
                    self.models.clear(); self.model = None; torch.cuda.empty_cache()
                mp = os.path.join(YOLO_DIR, 'models', path)
                if mp.endswith('.engine') and not os.path.exists(mp):
                    print('엔진 %s 없음 → .pt 로' % mp, flush=True); mp = mp[:-len('.engine')] + '.pt'
                self.models[obj] = YOLO(mp, task='detect')
                print('모델 올림: %s ← %s (지금 %d 개)' % (obj, os.path.basename(mp), len(self.models)), flush=True)
            self.model = self.models[obj]; self.model_name = obj
        r = self.model.predict(img, imgsz=MODELS[obj][1], device=0, half=True, conf=0.25, verbose=False)[0]
        r = self.drop_huge_cup(obj, r, img, q_at or (self.arm or {}).get('q'))
        out = self.pick_box(r, obj, conf_min, near)
        if getattr(self, 'markers', None) is not None and out[1]:      # 상자가 있을 때만 (미리 올리기의 검은 사진은 상자가 없다)
            try:
                self.markers.on_detect(obj, out[1], q_at or (self.arm or {}).get('q'))   # q_at: 사진을 찍을 때의 관절값 (scan 은 접은 뒤 돌림)
            except Exception as e:
                self.get_logger().warn('식기 마커 실패: %r' % e)
        return out

    def drop_huge_cup(self, obj, r, img, q):
        """식기함 전체 보기 자세에서 화면의 12 % 넘는 컵 상자는 버린다 (같은 날 16 %·13 % 가짜 상자도 나옴, 진짜 컵 7~8 %) (11/30 실물: 판 전체를 덮는 상자를 컵 0.44 로 잡아 BT 가 컵 자리를 반대로 앎).
        전체 보기에서 진짜 컵은 화면의 10 % 안쪽. 가까이서 보는 자세 (컵 보정 cup_refine) 는 컵이 크게 보이므로 건드리지 않는다.
        자세 비교는 어깨·팔꿈치·손목 숙임만 (joint1 은 보는 방향에 따라 다름)."""
        ov = self.markers.overview_q() if getattr(self, 'markers', None) is not None else None
        if obj != 'cup' or ov is None or q is None or r.boxes is None or len(r.boxes) == 0 \
                or max(abs(float(a) - float(b)) for a, b in zip(q[1:4], ov[1:4])) > 0.15:
            return r
        wh = r.boxes.xywh
        keep = (wh[:, 2] * wh[:, 3]) <= 0.12 * img.shape[0] * img.shape[1]
        if not bool(keep.all()):
            print('전체 보기에서 너무 큰 컵 상자 %d 개 버림' % int((~keep).sum()), flush=True)
        return r[keep]

    @staticmethod
    def obb_angle(w, h, rot):
        """OBB (가로 w, 세로 h, 회전 rot rad) 의 긴 축 방향을 (-π/2, π/2] 로. 숟가락·젓가락은 앞뒤가 같다고 보고 180° 를 같은 것으로 둔다."""
        a = rot if w >= h else rot + math.pi / 2
        while a > math.pi / 2:
            a -= math.pi
        while a <= -math.pi / 2:
            a += math.pi
        return a

    def pick_box(self, r, obj, conf_min=None, near=None):
        """YOLO 결과 하나에서 물체 특징을 고른다. 방향 상자(OBB) 모델이면 긴 축 각도 'angle' (rad, 화면 기준) 도 넣는다 (숟가락·젓가락 준비, 11/19)."""
        obb = getattr(r, 'obb', None)
        if obb is not None and not len(obb):     # 방향 상자 모델인데 아무것도 못 찾음 (이때 r.boxes 는 없다, 11/19 검토 #9)
            return None, []
        if obb is not None and len(obb):
            xyxy, conf, xywhr = obb.xyxy.cpu().numpy(), obb.conf.cpu().numpy(), obb.xywhr.cpu().numpy()
            boxes = [[round(float(v), 1) for v in b] + [round(float(c), 2), round(self.obb_angle(float(x[2]), float(x[3]), float(x[4])), 4)]
                     for b, c, x in zip(xyxy, conf, xywhr)]
        else:
            boxes = [[round(float(v), 1) for v in b] + [round(float(c), 2)] for b, c in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy())]
        good = [b for b in boxes if b[4] >= (CONF_OBJ.get(obj, CONF_MIN) if conf_min is None else conf_min)]
        if not good:
            return None, boxes
        if near is None:
            b = max(good, key=lambda b: b[4])
        else:   # 같은 물체가 여럿 보이면 (컵 두 개) 기준 위치에 가까운 상자: 신뢰도가 높은 옆 컵을 고르는 일이 있었다 (11/18)
            b = min(good, key=lambda b: ((b[0] + b[2]) / 2 - near[0]) ** 2 + ((b[1] + b[3]) / 2 - near[1]) ** 2)
        f = {'x': b[0], 'y': round((b[1] + b[3]) / 2, 1), 'conf': b[4], 'box': b[:4], 'src': 'yolo'}
        if len(b) > 5:
            f['angle'] = b[5]
        return f, boxes

    @staticmethod
    def box_line(img, box):
        """YOLO 상자 안에서 숟가락·젓가락의 긴 축을 선으로 맞춘다 (새 모델 없이 기울기 재기, 11/19 OBB 필요 여부 판단용).
        상자 안 가장자리(Canny) 점들의 주성분 방향 → 기울기 (도, 화면 세로 기준, 오른쪽으로 기울면 +), 그리고 선의 위쪽 끝 (손잡이 윗부분 px).
        반환 None (점이 너무 적음) 또는 {'tilt_deg', 'top': [x, y], 'n'}."""
        x1, y1, x2, y2 = [int(round(v)) for v in box[:4]]
        x1, y1 = max(0, x1), max(0, y1)
        roi = img[y1:y2, x1:x2]
        if roi.size == 0:
            return None
        g = cv2.GaussianBlur(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        e = cv2.Canny(g, 40, 120)
        ys, xs = np.nonzero(e)
        if len(xs) < 30:
            return None
        P = np.c_[xs, ys].astype(float); mu = P.mean(0)
        _, _, vt = np.linalg.svd(P - mu, full_matrices=False)
        d = vt[0] if vt[0][1] < 0 else -vt[0]                  # 위쪽(화면 y 작은 쪽)을 향하게
        t = (P - mu) @ d
        top = mu + d * t.max()
        return {'tilt_deg': round(float(np.degrees(np.arctan2(d[0], -d[1]))), 1),
                'top': [round(float(top[0] + x1), 1), round(float(top[1] + y1), 1)], 'n': int(len(xs))}

    def measure(self, req):
        """지금 손목 사진 한 장에서 물체 상자 + 상자 안 선 맞추기 → 기울기·손잡이 윗부분을 기록 (팔은 안 움직임).
        {"cmd": "measure", "object": "spoon", "tag": "re3"} → TEACH_DIR/utensil_log.jsonl 에 한 줄, 사진 <id>.jpg.
        수저를 수저통에 다시 꽂을 때마다 한 번씩 → 위치 흔들림(px → cm 는 기준 J 나 자로 환산)과 기울기 흔들림."""
        obj, rid = req.get('object', 'spoon'), req.get('id') or 'm'
        self.arm_settle(1.0)
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is None:
            return {'ok': False, 'why': '사진 없음'}
        f, boxes = self.feature(obj, img, 'yolo', conf_min=CONF_SEARCH)
        line = self.box_line(img, f['box']) if f else None
        out = {'object': obj, 'tag': req.get('tag'), 'feature': f and {k: f[k] for k in ('box', 'conf') if k in f}, 'line': line,
               'q': (self.arm or {}).get('q'), 't': time.strftime('%F %T'), 'photo': '%s.jpg' % rid}
        self.save('%s.jpg' % rid, img)
        with open(os.path.join(TEACH_DIR, 'utensil_log.jsonl'), 'a') as fh:
            fh.write(json.dumps(out, ensure_ascii=False) + '\n')
        return dict(out, ok=f is not None and line is not None, why='' if f else '%s 안 보임 (상자 %s)' % (obj, boxes[:2]))

    def teach_path(self, key, src):
        """key = preset 이름 (plate_1 만 옛 이름 plate 를 쓴다). 물체가 놓인 자리마다 보는 자세·잡는 값이 달라 preset 마다 따로 기록한다."""
        key = 'plate' if key in ('plate', 'plate_1') else key
        return os.path.join(TEACH_DIR, '%s%s.json' % (key if src == 'yolo' else 'plate_1', '_yolo' if src == 'yolo' else ''))

    @staticmethod
    def refs(f, t):
        """기준 파일의 xref·yref (x1 왼쪽 변, x2 오른쪽 변, xc 가운데 / y1 위, y2 아래, yc 가운데) 로 특징 (x, y) 를 고른다.
        상자가 화면 밖으로 잘리는 물체는 안 잘리는 변을 써야 한다 (접시: x1, y2). 기본은 접시 때 값 (x1, yc)."""
        if f is None or 'box' not in f:
            return f
        b = f['box']; v = {'x1': b[0], 'x2': b[2], 'xc': (b[0] + b[2]) / 2, 'y1': b[1], 'y2': b[3], 'yc': (b[1] + b[3]) / 2}
        return dict(f, x=round(v[t.get('xref', 'x1')], 1), y=round(v[t.get('yref', 'yc')], 1))

    # ---- pick: LIMO 혼자 보고 → 고치고 → 잡고 → 정해진 자리에 되놓기 (리드 결정 11/18: 시험이 아닐 때는 노드가 팔 명령을 보내도 된다)
    def arm_wait(self, cond, timeout, what, rid=None):
        """rid 를 주면 그 traj 가 거부·실패로 끝난 순간 바로 멈춘다 (기다리다 시간 초과 나지 않게)."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            r = self.results.get(rid) if rid else None
            if r is not None and not r.get('ok'):
                raise RuntimeError('팔이 %s 를 못 함: code %s %s' % (rid, r.get('code'), r.get('why')))
            a = self.arm
            if a is not None and time.time() - self.arm_t < 1.5 and cond(a):
                return a
            time.sleep(0.05)
        raise RuntimeError('팔 기다리다 시간 초과: %s' % what)

    def arm_settle(self, timeout=2.0):
        """상태(5 Hz)의 관절값이 연달아 두 번 거의 안 변할 때까지 → 그 뒤에 찍기 시작한 사진이 들어올 때까지 (임시책 A4, 11/19).
        예전에는 마지막에 0.2 s 를 그냥 기다려, 카메라가 늦으면 멈추기 전 사진을 쓸 수 있었다."""
        t0 = time.time(); time.sleep(0.2); prev = None; calm = 0
        while time.time() - t0 < timeout and calm < 2:
            q = list(self.arm['q'])
            calm = calm + 1 if prev is not None and max(abs(x - y) for x, y in zip(q, prev)) < 0.003 else 0
            prev = q; time.sleep(0.21)
        t_still = time.time()
        while time.time() - t_still < 1.0:
            if getattr(self, 'frame_t', 0.0) > t_still:
                return
            time.sleep(0.02)
        self.get_logger().warn('팔이 멈춘 뒤 1 s 안에 새 손목 사진이 안 들어옴 (카메라 확인)')

    def arm_send(self, req, timeout):
        """traj 를 보내고 끝날 때까지. 반환 last_result. 팔이 바쁘거나 잠겨 있으면 보내지 않는다."""
        self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 5, '팔이 바쁨/잠김')
        self.traj_pub.publish(String(data=json.dumps(req)))
        a = self.arm_wait(lambda a: (a.get('last_result') or {}).get('id') == req['id'] and not a.get('busy'), timeout, '%s 끝' % req['id'])
        r = a['last_result']
        if not r.get('ok'):
            raise RuntimeError('팔이 %s 를 못 함: code %s %s' % (req['id'], r.get('code'), r.get('why')))
        return r

    def pick(self, req, t0):
        import visual_req as vr
        obj, preset = req.get('object', 'plate'), req.get('preset', 'plate_1')
        tp = self.teach_path(preset, 'yolo')
        if not os.path.exists(tp):
            return {'ok': False, 'why': '기준 파일 없음: %s' % tp}
        t = json.load(open(tp)); u0 = t.get('u_at_teach', [0, 0])
        # 지난번 잡힌 자세와 그때까지 고쳐진 화면→팔 관계(J)에서 시작한다: 처음부터 하면 매번 같은 만큼 어긋난 데서 3~4번 봐야 했다 (11/18)
        mp = tp[:-5] + '_last.json'; mem = json.load(open(mp)) if os.path.exists(mp) and not req.get('fresh') else {}
        if mem.get('J'):
            J = mem['J']; t = dict(t, J={'dx': [J[0][0], J[1][0]], 'j1': [J[0][1], J[1][1]]})
        u = [float(v) for v in (req.get('u') or mem.get('u') or [0, 0])]
        rid = req.get('id') or 'pick'; st = None; looks = []
        if t.get('fixed') and not req.get('look'):
            # 자리가 늘 같은 물체 (컵·수저통): 화면으로 맞추지 않고 기록한 값으로 바로 잡는다. 컵은 카메라가 비스듬히 보고 팔이 닿는 끝자락이라
            # 화면 맞추기가 오히려 어긋났다 (11/18). 사람이 같은 자리에 놓는다는 전제 → 자리가 바뀌면 다시 teach.
            return self.pick_fixed(req, t, obj, preset, rid)
        self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')      # 모델을 먼저 올려 둔다 (처음 7 s 걸려 hold 창 3 s 를 넘김)
        self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 5, '팔이 바쁨/잠김')
        # 왕복 없이: high 로 가서 본다 → 어긋났으면 그 자리에서 조금 옮겨 다시 본다 → 맞으면 그 자리에서 바로 내려가 잡는다.
        # 각 traj 는 hold 3 s (chain) 로 끝나고, 그 안에 다음 traj 를 보낸다. 못 보내면 데몬이 스스로 든 자세로 돌아간다.
        u_start = list(u); scan = list(SCAN)
        for it in range(int(req.get('max_looks', 10))):
            tr = vr.look('%s_look%d' % (rid, it), u[0], u[1], speed=1.0, chain='first' if it == 0 else 'next', name=preset,
                         dq3=float(t.get('look_dq3', 0.0)), open_g=float(t.get('open_g', 0.55)), ref_u=t.get('u_at_teach'))
            qh = tr['waypoints'][-1]['q']
            (self.traj_pub.publish(String(data=json.dumps(tr))) if it == 0 else self.send_chained(tr))   # 앞 look 의 hold 창이 열리기 전이면 busy → 다시 보냄 (11/18 22:10)
            # 도착은 느슨하게(0.2 rad) 보고 멈춘 것은 arm_settle 로 확인한다: 팔을 멀리 뻗으면 처져서 목표와 0.08 rad 넘게 차이 나 '도착' 이 안 났다 (11/18 18:46)
            self.arm_wait(lambda a: max(abs(x - y) for x, y in zip(a['q'], qh)) < 0.2 and a.get('ros_run_id') == tr['id'], 20, 'high 도착', rid=tr['id'])
            self.arm_settle()                                # 팔이 실제로 멈춘 뒤에 찍는다 (작은 옮김은 '도착' 이 먼저 참이 돼 움직이는 중에 찍혔다, 11/18)
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
            f, boxes = self.feature(obj, img, 'yolo', conf_min=CONF_SEARCH, near=(t['target']['x'], t['target']['y']))
            f = self.refs(f, t)
            self.save('%s_look%d.jpg' % (rid, it), img)
            if f is None:
                # 적극 찾기: 이 자세에서 안 보이면 시작 자세 둘레를 훑는다 (11/18 리드: "안 보이면 적극적으로 찾아라"). 그 자리에서 조금 옮기는 것이라 왕복은 없다.
                looks.append({'u': [round(v, 4) for v in u], 'found': False, 'boxes': boxes[:2]})
                if not scan:
                    return {'ok': False, 'why': '%s 를 못 찾음 (둘레 %d 곳을 훑음)' % (obj, len(looks)), 'looks': looks}
                d = scan.pop(0); u = [u_start[0] + d[0], u_start[1] + d[1]]; st = None
                self.last = {'id': rid, 'cmd': 'pick', 'ok': None, 'note': 'search %d' % it, 'looks': looks, 't': time.time()}
                continue
            step, st = va.servo(t, st, img, [u[0] - u0[0], u[1] - u0[1]], feature=f, tol_px=float(req.get('tol_px', 25)), adapt=False,
                                max_dx=0.30, max_j1=1.2)    # 큰 한계: 실제로 닿는지는 아래 grasp_feasible 이 본다
            looks.append({'u': [round(v, 4) for v in u], 'err_px': step.get('err_px'), 'conf': f.get('conf')})
            self.last = {'id': rid, 'cmd': 'pick', 'ok': None, 'note': 'look %d' % it, 'looks': looks, 't': time.time()}
            if step.get('done') and f['conf'] >= CONF_OBJ.get(obj, CONF_MIN):
                break
            if step.get('done'):                             # 자리는 맞는데 신뢰도가 낮다 → 그 자리에서 한 번 더 본다 (다른 물건일 수 있어 그대로 잡지 않는다)
                continue
            if not step.get('ok'):
                return {'ok': False, 'why': step.get('why'), 'looks': looks}
            nu = [step['next_u'][0] + u0[0], step['next_u'][1] + u0[1]]
            # 이 보정으로 잡을 수 있나 (팔 데몬과 같은 검사). 못 잡으면 LIMO 가 얼마나 움직여야 하는지를 낸다 → 실행기가 다시 세우고 다시 요청
            gdx_n, gj1_n = t['dx_ok'] + nu[0] - u0[0], t.get('dj1_ok', 0.0) + nu[1] - u0[1]
            why = vr.grasp_feasible(preset, gdx_n, gj1_n, mode='carry' if req.get('mode') == 'carry' else 'put')
            if why:
                mv = vr.need_move(preset, gdx_n, gj1_n, t['dx_ok'], t.get('dj1_ok', 0.0))
                return {'ok': False, 'why': '팔이 닿지 않음: %s' % why, 'need_move': mv, 'looks': looks,
                        'note': 'LIMO 를 앞 %+.3f m, 왼쪽 %+.3f m 옮기면 기준 자리' % (mv['dx'], mv['dy'])}
            k = max(1.0, abs(nu[0] - u[0]) / 0.05, abs(nu[1] - u[1]) / 0.25)      # 한 걸음은 5 cm·0.25 rad 까지: 멀리서 본 값으로 한 번에 가면 화면 밖으로 나간다
            u = [u[0] + (nu[0] - u[0]) / k, u[1] + (nu[1] - u[1]) / k]
        else:
            return {'ok': False, 'why': '보기 %d 번 안에 화면이 안 맞음' % len(looks), 'looks': looks}
        gdx = round(t['dx_ok'] + u[0] - u0[0], 4); gj1 = round(t.get('dj1_ok', 0.0) + u[1] - u0[1], 4)
        self.last = {'id': rid, 'cmd': 'pick', 'ok': None, 'note': 'grasp dx %.4f dj1 %.4f' % (gdx, gj1), 'looks': looks, 't': time.time()}
        mode = 'carry' if req.get('mode') == 'carry' else 'put'      # carry = 되놓지 않고 쥔 채 든 기본 자세에서 끝 (그다음 place)
        put = (0.03, 0.0) if preset == 'plate_1' else (None, None)       # 접시는 정해진 자리에 되놓는다 (잡은 자리에 놓으면 매번 밀려남). 다른 물체는 잡은 자리에
        gr = vr.grasp(rid + '_grasp', preset, gdx, gj1, mode, put[0], put[1], from_high=True, open_g=t.get('open_g'))
        gr['speed_scale'] = float(req.get('speed', 0.8))
        self.mark(gr, 'grasp', rid, {'plate': -0.04, 'cup': 0.30}.get(obj), carry=(mode == 'carry'))
        self.send_chained(gr)                                    # 앞 look 의 hold 창으로 들어가 그 자리에서 이어진다
        self.arm_wait(lambda a: gr['id'] in self.results and not a.get('busy'), 110, '잡기 끝', rid=gr['id'])
        r = self.results[gr['id']]
        g = r.get('grip_pos')
        # 그리퍼 값으로 잡음 판단: 접시 > -0.04 (11/18: 잡음 -0.022 ~ +0.015, 빈손 -0.058 ~ -0.075), 컵 >= 0.30 (시범 0.38 ~ 0.46, 빈손 약 -0.06, arm_daemon.md 9-6).
        # 숟가락·젓가락은 쥔 값이 빈손과 겹쳐 판단 못 함 → held null (사진으로 확인해야 함)
        gmin = req.get('grip_held_min', {'plate': -0.04, 'cup': 0.30}.get(obj))
        held = None if g is None or gmin is None else bool(g > float(gmin))
        self.grip_log(obj, preset, rid, g, held, gmin, how='pick')
        if held:
            json.dump({'u': u, 't': time.strftime('%F %T')}, open(mp, 'w'))
        return {'ok': True, 'held': held, 'mode': mode, 'grip_pos': g, 'grasp_dx': gdx, 'grasp_dj1': gj1, 'looks': looks, 'n_looks': len(looks),
                'grasp_s': r.get('total_s')}

    def pick_fixed(self, req, t, obj, preset, rid):
        """자리가 거의 정해진 물체 (컵): LIMO 가 스스로 판단해 잡는다.
        ① 기준을 찍은 보는 자세(u_at_teach)로 가서 한 장 → 물체가 기준 화면 위치에서 몇 px 벗어났는지 → J 로 dx·joint1 보정량
           (보는 자세를 옮기지 않고 늘 같은 자세에서 한 번만 본다: 옮겨 가며 맞추면 카메라 높이·기울기가 같이 바뀌어 빗나갔다, 11/18)
        ② 보정이 max_fix (3 cm / 0.12 rad) 안이면 그 자리에서 바로 내려가 잡는다. 넘거나 안 보이면 잡지 않고 이유를 낸다
        ③ 그리퍼 값으로 잡았는지 판단 → 못 잡았으면 다시 보고 한 번 더 (tries 기본 2). 결과에 시도마다 화면 오차·보정·그리퍼 값."""
        import visual_req as vr
        u0 = [float(v) for v in t.get('u_at_teach', [0, 0])]; dq3 = float(t.get('look_dq3', 0.0)); og = float(t.get('open_g', 0.55))
        J = np.array([t['J']['dx'], t['J']['j1']]).T
        mode = 'carry' if req.get('mode') == 'carry' else 'put'
        gmin = req.get('grip_held_min', {'plate': -0.04, 'cup': 0.30}.get(obj))
        tries = []
        self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')
        for k in range(int(req.get('tries', 2))):
            self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 10, '팔이 바쁨/잠김')
            tr = vr.look('%s_see%d' % (rid, k), u0[0], u0[1], speed=1.0, chain='first', name=preset, dq3=dq3, open_g=og)
            qh = tr['waypoints'][-1]['q']
            self.traj_pub.publish(String(data=json.dumps(tr)))
            self.arm_wait(lambda a: max(abs(x - y) for x, y in zip(a['q'], qh)) < 0.2 and a.get('ros_run_id') == tr['id'], 25, '보는 자세 도착', rid=tr['id'])
            self.arm_settle()
            with self.lock:
                img = self.frame.copy()
            f, boxes = self.feature(obj, img, 'yolo', near=(t['target']['x'], t['target']['y']))
            f = self.refs(f, t)
            self.save('%s_see%d.jpg' % (rid, k), img)
            if f is None:
                return {'ok': False, 'why': '%s 가 기억한 자리 근처에 안 보임 → 잡지 않음' % obj, 'tries': tries, 'boxes': boxes[:3]}
            e = np.array([t['target']['x'] - f['x'], t['target']['y'] - f['y']])
            # 카메라를 du 옮기면 가만있는 물체가 화면에서 J du 만큼 움직인다 → 물체가 팔 기준으로 D 만큼 옮겨 있으면 화면에서 -J D 만큼 옮겨 보인다.
            # 보이는 어긋남 (지금 - 기준) = -e = -J D → D = J⁻¹ e. (처음에 부호를 반대로 써서 어긋남의 두 배로 빗나갔다, 11/18 20:25)
            du = np.linalg.solve(J, e)
            # 숫자 한계 대신 팔이 실제로 닿는지 (모든 물건 공통 규칙, 11/18 리드)
            why_nf = vr.grasp_feasible(preset, float(t['dx_ok'] + du[0]), float(t.get('dj1_ok', 0.0) + du[1]), mode, open_g=og) if t.get('grasp') != 'side' else None
            ok_fix = why_nf is None
            rec = {'err_px': [round(float(v), 1) for v in -e], 'fix': [round(float(du[0]), 4), round(float(du[1]), 4)], 'conf': f.get('conf')}
            tries.append(rec)
            self.last = {'id': rid, 'cmd': 'pick', 'ok': None, 'note': 'see %d' % k, 'tries': tries, 't': time.time()}
            if not ok_fix:
                return {'ok': False, 'why': '팔이 닿지 않음: %s' % why_nf, 'tries': tries,
                        'need_move': vr.need_move(preset, float(t['dx_ok'] + du[0]), float(t.get('dj1_ok', 0.0) + du[1]), float(t['dx_ok']), float(t.get('dj1_ok', 0.0)))}
            gdx, gj1 = float(t['dx_ok'] + du[0]), float(t.get('dj1_ok', 0.0) + du[1])
            if t.get('grasp') == 'side':      # 옆에서 잡기 (리드 11/18): 위에서 잡을 때의 손끝 = 컵 축, 거기에 보정을 더한 축을 옆에서 쥔다
                cx, cy = vr.cup_axis(preset, gdx, gj1)
                gr = vr.side('%s_grasp%d' % (rid, k), cx, cy, mode, h=float(t.get('side_h', 0.07)), open_g=og, name=preset, from_see=qh)
            else:
                gr = vr.grasp('%s_grasp%d' % (rid, k), preset, gdx, gj1, mode, from_high=True, open_g=og)
            gr['speed_scale'] = float(req.get('speed', 0.6)); gr['timeout_s'] = 110
            self.mark(gr, 'grasp', rid, gmin, carry=(mode == 'carry'))
            self.traj_pub.publish(String(data=json.dumps(gr)))       # 보는 자세의 hold 창으로 이어진다 (왕복 없음)
            try:
                if self.grip_close_ev(gr['id'], 'step_start', 60) is None:
                    self.arm_wait(lambda a: a.get('ros_run_id') == gr['id'] and (a.get('grip_goal') or 1.0) < 0.0, 60, '쥐기 시작', rid=gr['id'])
                for name, wait in (('at_grasp', 0.0), ('lift', 2.5)):
                    time.sleep(wait)
                    with self.lock:
                        im2 = None if self.frame is None else self.frame.copy()
                    if im2 is not None:
                        self.save('%s_%d_%s.jpg' % (rid, k, name), im2)
            except RuntimeError:
                pass
            self.arm_wait(lambda a: gr['id'] in self.results and not a.get('busy'), 110, '잡기 끝', rid=gr['id'])
            r = self.results[gr['id']]
            if not r.get('ok'):
                return {'ok': False, 'why': '팔이 잡기를 못 함: code %s %s' % (r.get('code'), r.get('why')), 'tries': tries}
            g = r.get('grip_pos'); held = None if g is None or gmin is None else bool(g > float(gmin))
            rec.update(grip_pos=g, held=held, grasp=[round(gdx, 4), round(gj1, 4)], grasp_s=r.get('total_s'))
            self.grip_log(obj, preset, rid, g, held, gmin, photo='%s_%d_at_grasp.jpg' % (rid, k), how='pick_fixed', try_k=k)
            if held or held is None or mode == 'carry' and held:
                break
        return {'ok': True, 'held': tries[-1].get('held'), 'mode': mode, 'n_tries': len(tries), 'tries': tries}

    def send_chained(self, tr, tries=20):
        """앞 traj 에 이어 보낸다. 데몬이 chain traj 를 시작부터 대기열로 받으므로 (9-18) 한 번만 보낸다 (11/19 2차 검토 #1·#3).
        예전처럼 busy 면 다시 보내면, 멈춤·실패로 앞 traj 가 끝난 뒤 새 traj 로 받아들여져 멈춘 팔이 다시 움직이거나 같은 traj 가 두 번 돌았다.
        거부되면 (busy 포함) 바로 예외. tries 는 옛 호출과 맞추려고 남긴 인자 (안 씀)."""
        self.results.pop(tr['id'], None)
        self.traj_pub.publish(String(data=json.dumps(tr)))
        t0 = time.time()
        while time.time() - t0 < 3.0:
            r = self.results.get(tr['id'])
            if r is not None and not r.get('ok'):
                raise RuntimeError('%s 이어 보내기 거부: %s' % (tr['id'], r.get('why')))
            a = self.arm or {}
            if a.get('ros_run_id') == tr['id'] or a.get('chain_queued') == tr['id'] or (r is not None and r.get('ok')):
                return True
            time.sleep(0.05)
        raise RuntimeError('%s 를 3 s 안에 데몬이 받지 않음 (chain_queued·ros_run_id 에 안 보임)' % tr['id'])

    def taught_see(self, T, obj, used=(0.0, 0.0)):
        """보기 자세 look (리드가 손으로 잡아 준 ⑤, 쓴 보정 used 만큼 옮긴)에서 한 장 → 기준 화면(T['see'])과 비교해 물체가 팔 기준으로 얼마나 옮겨 있는지 (dr m, dj1 rad).
        같은 자세에서 본 화면 차이만 쓰므로 카메라 각도 문제가 없다. 물체가 D 만큼 옮겨 있으면 화면에서 -J D 만큼 보인다 → D = J⁻¹ (기준 - 지금).
        보정해서 옮긴 보기 자세 (used) 에서 봤으면 카메라도 used 만큼 옮겨 있으므로 D = used + J⁻¹ (기준 - 지금). 반환 (D, 특징, 이유)."""
        see = T.get('see')
        self.arm_settle()
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is None or not see:
            return None, None, '사진 없음' if img is None else '기준 화면 없음 (taught_calib 먼저)'
        f, boxes = self.feature(obj, img, 'yolo', conf_min=CONF_SEARCH, near=(see['target']['x'], see['target']['y']))
        f = self.refs(f, see)
        if f is None:
            return None, None, '%s 가 안 보임 (상자 %s)' % (obj, boxes[:2])
        J = np.array([see['J']['dr'], see['J']['dj1']]).T
        e = np.array([see['target']['x'] - f['x'], see['target']['y'] - f['y']])
        J_used = J @ np.array(used[:2], float)      # 카메라를 used 만큼 옮겨서 보이는 차이를 빼고 계산
        D = np.linalg.solve(J, e + J_used)
        out = [float(D[0]), float(D[1])]
        if see.get('angle') is not None and see.get('q5_gain') and f.get('angle') is not None:
            # 방향 (OBB): 기준 때와 지금의 화면 각도 차이 × 손목 비율 (기준 잴 때 손목을 돌려 잰 값) = 손목을 돌릴 양.
            # 앞뒤가 같은 물체라 차이는 (-π/2, π/2] 로 접는다
            da = self.obb_angle(1.0, 0.0, f['angle'] - see['angle'])
            lim = float(T.get('dq5_max', 0.8))
            out.append(max(-lim, min(lim, float(see['q5_gain']) * da)))   # 비율이 크게 잡혀도 손목을 크게 돌리지 않게 (11/19 검토 #12)
        return out, f, None

    def taught_calib(self, req):
        """물체가 잡히는 자리에 있을 때: 보기 자세 look 에서 한 장 (기준 화면) → dj1 을 probe_j1 만큼, dr 을 probe_dr 만큼 옮긴 look 에서 한 장씩 → J. 자세 파일의 'see' 에 쓴다.
        {"cmd": "taught_calib", "preset": "cup_2", "xref": "xc", "yref": "yc"}
        보기 자세는 리드가 손으로 잡아 준 것만 쓴다 (taught_set key look). 11/18 처음에는 pre 에서 찍었는데, pre 는 그리퍼가 위로 들려 컵이 화면 밖이었다.
        계산으로 만든 보기 자세 (down 에서 3~5 cm 뒤) 는 아래팔이 LIMO 몸통 보호 상자에 걸려 쓰지 않는다 (11/19 계산)."""
        import visual_req as vr
        preset = req.get('preset', 'cup_2'); rid = req.get('id') or 'tc'
        tp = os.path.join(TEACH_DIR, '%s_taught.json' % preset); T = json.load(open(tp)); obj = T.get('object', 'cup')
        if not T.get('look'):
            return {'ok': False, 'why': '%s 에 보기 자세(look)가 없음 → 리드가 손으로 잡아 준 뒤 {"cmd":"taught_set","preset":"%s","key":"look"} 먼저' % (os.path.basename(tp), preset)}
        refs = {'xref': req.get('xref', 'xc'), 'yref': req.get('yref', 'yc')}
        pj1, pdr = float(req.get('probe_j1', 0.06)), float(req.get('probe_dr', 0.015))   # 앞(+)으로 옮겨 잼 — 리드 11/19 '위쪽이나 앞쪽으로' (뒤로 빼려면 음수)
        self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')
        self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 10, '팔이 바쁨/잠김')
        fs = []
        for k, (dr, dj1) in enumerate(((0.0, 0.0), (0.0, pj1), (pdr, 0.0))):
            lq = vr.shift_pose(T['look'], dr, dj1)
            # 두 번째부터는 리드 방식으로 옮긴다: joint1 이 바뀌면 운반 모양으로 올라가 돌고 내려온다 (11/19: 낮은 곳에서 돌아 컵·수저통을 쳤다)
            tr = (vr.taught_look('%s_%d' % (rid, k), T, self.look_q(T, 'look', lq), start_q=list(self.arm['q'])) if k == 0 else
                  vr.taught_shift('%s_%d' % (rid, k), T, list(self.arm['q']), self.look_q(T, 'look', lq)))
            self.settled(tr, T)
            (self.traj_pub.publish(String(data=json.dumps(tr))) if k == 0 else self.send_chained(tr))
            self.arm_wait(lambda a: a.get('ros_run_id') == tr['id'] and max(abs(x - y) for x, y in zip(a['q'], lq)) < 0.2, 60, '보기 자세 도착', rid=tr['id'])
            self.arm_settle()
            _, sag_err = self.reach_exact(T, 'look', lq, '%s_%d' % (rid, k), tp)
            with self.lock:
                img = self.frame.copy()
            self.save('%s_%d.jpg' % (rid, k), img)
            f, boxes = self.feature(obj, img, 'yolo', near=None if not fs else (fs[0]['x'], fs[0]['y']))
            f = self.refs(f, refs)
            if f is None:
                return {'ok': False, 'why': '%s 가 안 보임 (보기 %d, 상자 %s)' % (obj, k, boxes[:2])}
            f['sag_err'] = sag_err
            fs.append(f)
        J = {'dj1': [round((fs[1]['x'] - fs[0]['x']) / pj1, 1), round((fs[1]['y'] - fs[0]['y']) / pj1, 1)],
             'dr': [round((fs[2]['x'] - fs[0]['x']) / pdr, 1), round((fs[2]['y'] - fs[0]['y']) / pdr, 1)]}
        det = J['dr'][0] * J['dj1'][1] - J['dr'][1] * J['dj1'][0]
        if abs(det) < 1e5:
            return {'ok': False, 'why': 'J 가 이상함 (det %.0f): %s' % (det, J)}
        extra = {}
        if fs[0].get('angle') is not None:
            # 방향 상자 모델 (숟가락·젓가락): 손목을 probe_q5 만큼 돌려 화면 각도가 얼마나 변하는지 잰다. 카메라가 그리퍼에 붙어 같이 돌지만
            # 그리퍼 축에서 49° 기울어 있어 1:1 이 아니다 → 잰 비율을 쓴다
            pq5 = float(req.get('probe_q5', 0.3))
            lq = vr._rot5(T['look'], pq5)
            tr = vr._taught_req('%s_q5' % rid, [{'q': lq, 'tag': 'see_q5'}], T=T, hold_s=6.0)
            self.send_chained(tr)
            self.arm_wait(lambda a: a.get('ros_run_id') == tr['id'] and max(abs(x - y) for x, y in zip(a['q'], lq)) < 0.2, 30, '손목 돌린 보기 자세', rid=tr['id'])
            self.arm_settle()
            with self.lock:
                img = self.frame.copy()
            self.save('%s_q5.jpg' % rid, img)
            f5, boxes = self.feature(obj, img, 'yolo', near=(fs[0]['x'], fs[0]['y']))
            if f5 is None or f5.get('angle') is None:
                return {'ok': False, 'why': '손목을 돌린 뒤 %s 방향을 못 읽음 (상자 %s)' % (obj, boxes[:2])}
            da = self.obb_angle(1.0, 0.0, f5['angle'] - fs[0]['angle'])
            if abs(da) < 0.05:
                return {'ok': False, 'why': '손목을 %.2f rad 돌려도 화면 각도가 거의 안 변함 (%.3f rad)' % (pq5, da)}
            # 물체가 화면에서 +a 만큼 돌아 보이면 손목을 -(a × 비율) ... 부호는 잰 값이 정한다: 손목 +pq5 → 화면 da 이므로 물체 각도 차 x 를 따라가려면 손목 -x·pq5/da
            extra = {'angle': fs[0]['angle'], 'q5_gain': round(-pq5 / da, 4)}
        T['see'] = dict(refs, target={'x': fs[0]['x'], 'y': fs[0]['y']}, J=J, t=time.strftime('%F %T'), **extra)
        json.dump(T, open(tp, 'w'), indent=1, ensure_ascii=False)
        return {'ok': True, 'see': T['see'], 'features': [{k: f[k] for k in ('x', 'y', 'conf')} for f in fs]}

    def taught_set(self, req):
        """리드가 손으로 잡아 준 지금 팔 자세를 자세 파일의 한 칸에 저장 (JSON 을 손으로 고치지 않게, 11/19).
        {"cmd": "taught_set", "preset": "cup_2", "key": "look"}  key: look (보기 자세 ⑤) · carry · pre · down · grasp
        순서: 토크 끄고 손으로 자세 → arm_cli.py stop (목표를 지금 자세로) → 토크 켜기 → 이 명령. 저장 전에 모터 한계·몸통 충돌을 보고, 걸리면 저장하지 않는다."""
        import visual_req as vr
        import arm_traj
        preset, key = req.get('preset', 'cup_2'), req.get('key', 'look')
        if key not in ('look', 'carry', 'pre', 'down', 'grasp'):
            return {'ok': False, 'why': 'key 는 look·carry·pre·down·grasp 중 하나'}
        tp = os.path.join(TEACH_DIR, '%s_taught.json' % preset)
        if not os.path.exists(tp):
            return {'ok': False, 'why': '자세 파일 없음: %s' % tp}
        if not self.arm or not self.arm.get('q') or time.time() - self.arm_t > 2.0:
            return {'ok': False, 'why': '팔 상태(/ts/arm/status)가 안 들어옴'}
        q = [round(float(x), 4) for x in self.arm['q']]
        T = json.load(open(tp))
        c, _, _ = vr._cfg()
        bad = arm_traj.check_limits(q) or arm_traj.pose_bad(q, dict(c, traj_body_margin=float(T.get('body_margin', c['traj_body_margin']))))
        if bad:
            return {'ok': False, 'q': q, 'why': '저장 안 함 (그 자세가 %s) → 조금 안쪽으로 다시 잡아 주세요' % bad}
        old = T.get(key); T[key] = q
        T['note'] = (T.get('note') or '') + ' | %s: %s 저장 (taught_set)' % (time.strftime('%F %T'), key)
        if key == 'look':
            T.pop('see', None)   # 보기 자세가 바뀌면 그 자세에서 잰 기준은 무효 → taught_calib 다시
        json.dump(T, open(tp, 'w'), indent=1, ensure_ascii=False)
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is not None:
            self.save('set_%s_%s.jpg' % (preset, key), img)
        f = None
        if img is not None and key == 'look':
            f, _ = self.feature(T.get('object', 'cup'), img, 'yolo', conf_min=CONF_SEARCH)
        return {'ok': True, 'key': key, 'q': q, 'old': old, 'photo': 'set_%s_%s.jpg' % (preset, key),
                'seen': None if f is None else {k: f[k] for k in ('x', 'y', 'conf') if k in f},
                'next': 'taught_calib (물체를 잡히는 자리에 두고)' if key == 'look' else ''}

    def reach_exact(self, T, key, q_target, rid, tp=None, tol=0.012, n=3, gain=1.2):
        """보기 자세에 '실제로' 서게 한다 (임시책 A1 ② 처짐 보상, 11/19 실물: look 에서 joint2·3·4 가 0.02~0.04 rad 씩 같은 쪽으로 처져
        카메라가 컵에 붙어 기준을 못 잡음). 도착 뒤 실제 자세를 읽어 목표와의 차이만큼 더 준 목표로 다시 보낸다 (최대 n 번).
        찾은 보정값은 자세 파일 sag[key] 에 남겨 다음에는 처음부터 더해 보낸다. 반환 (실제 자세, 남은 최대 오차)."""
        import visual_req as vr
        off = list((T.get('sag') or {}).get(key) or [0.0] * 5)
        q = list(self.arm['q']); err = max(abs(a - b) for a, b in zip(q_target, q))
        for i in range(n):
            if err <= tol:
                break
            off = [o + gain * (a - b) for o, a, b in zip(off, q_target, q)]   # 처진 만큼보다 조금 더 (1.2 배) 올려 보낸다 (리드 11/19)
            cmd = [round(a + o, 4) for a, o in zip(q_target, off)]
            tr = vr._taught_req('%s_sag%d' % (rid, i), [{'q': cmd, 'tag': key + '_fix'}], T=T, hold_s=6.0)
            # 명령값은 처질 것을 미리 더한 값이라 팔은 그만큼 못 미친 채 선다 (그게 목표) → 허용 오차 대신 '멈췄으면 도착' 으로 (11/19 실물: 0.064 > 0.06 로 실패)
            tr['arrive'] = 'settled'
            self.send_chained(tr)
            self.arm_wait(lambda a: a.get('ros_run_id') == tr['id'] and max(abs(x - y) for x, y in zip(a['q'], cmd)) < 0.2, 20, '처짐 보정', rid=tr['id'])
            self.arm_settle()
            q = list(self.arm['q']); err = max(abs(a - b) for a, b in zip(q_target, q))
        if tp and any(abs(o) > 1e-4 for o in off):
            T.setdefault('sag', {})[key] = [round(o, 4) for o in off]
            try:
                json.dump(T, open(tp, 'w'), indent=1, ensure_ascii=False)
            except OSError:
                pass
        return q, round(err, 4)

    @staticmethod
    def settled(tr, T, key='look'):
        """처짐 보정을 더한 목표로 가는 traj: 팔은 그만큼 못 미친 채 서는 게 정상이라 '멈췄으면 도착' 으로 (11/19 실물: 0.069 > 0.06 시간 초과)."""
        if (T.get('sag') or {}).get(key):
            tr['arrive'] = 'settled'
        return tr

    def look_q(self, T, key, q):
        """보기 자세 명령값 = 가르친 자세 + 기억한 처짐 보정."""
        off = (T.get('sag') or {}).get(key) or [0.0] * 5
        return [round(a + o, 4) for a, o in zip(q, off)]

    def taught_verify(self, T, D, rid, k):
        """내려가기 전 확인 (리드 원칙, 임시책 B1·B2 근본 해결, 11/19). 보기 자세에서 잰 보정 D 가 허용 오차(mm)보다 크면,
        보기 자세를 D 만큼 수평으로만 옮겨 (높이·숙임 그대로 → 같은 J) 다시 찍는다. 다시 잰 값과의 차이가 허용 오차 안이면 확인된 것.
        허용 오차는 화면 px 가 아니라 손끝이 물체에서 벗어나도 쥐어지는 거리 (자세 파일 tol_mm, 기본 8 mm — 손가락 사이 여유로 정할 것, 확인 필요).
        verify_max 번 안에 안 맞으면 내려가지 않는다 (빗나가 컵을 치느니 멈춘다). 반환 (확인된 D 또는 None, 기록, 이유)."""
        import visual_req as vr
        tol, nmax, obj = float(T.get('tol_mm', 8.0)), int(T.get('verify_max', 2)), T.get('object', 'cup')
        mm = lambda d: 1000.0 * math.hypot(*vr.need_move_q(T['grasp'], d[0], d[1]).values())  # noqa: E731
        checks = [{'D': [round(D[0], 4), round(D[1], 4)], 'mm': round(mm(D), 1)}]
        if checks[0]['mm'] <= tol:
            return D, checks, None                       # 기준 자리 그대로 → 옮겨 볼 것 없음
        for v in range(nmax):
            try:
                lq = vr.shift_pose(T['look'], D[0], D[1])
            except ValueError as e:
                return None, checks, '보기 자세를 %s 만큼 옮길 수 없음: %s' % (D, e)
            tr = vr.taught_shift('%s_v%d_%d' % (rid, k, v), T, list(self.arm['q']), self.look_q(T, 'look', lq))   # 옆으로 옮길 땐 올라가 돌고 내려옴
            self.settled(tr, T)
            self.send_chained(tr)
            self.arm_wait(lambda a: a.get('ros_run_id') == tr['id'] and max(abs(x - y) for x, y in zip(a['q'], lq)) < 0.2, 30, '옮긴 보기 자세 도착', rid=tr['id'])
            D2, _, why = self.taught_see(T, obj, D)
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
            if img is not None:
                self.save('%s_%d_verify%d.jpg' % (rid, k, v), img)
            if D2 is None:
                return None, checks, '확인 사진에서 %s' % why
            resid = mm([D2[0] - D[0], D2[1] - D[1]])
            checks.append({'D': [round(D2[0], 4), round(D2[1], 4)], 'resid_mm': round(resid, 1)})
            D = D2
            if resid <= tol:
                return D, checks, None
        return None, checks, '%d 번 옮겨 봐도 %.0f mm 안으로 안 맞음 → 내려가지 않음' % (nmax, tol)

    _CAL = None

    @classmethod
    def und(cls, pts):
        """화면 점들(N×2) 에서 손목 카메라 렌즈 왜곡을 뺀다 (visual_teach/wrist_cam_calib.json, 11/19 체커보드 보정 RMS 0.18 px).
        보정 파일이 없으면 그대로."""
        if cls._CAL is None:
            try:
                c = json.load(open(os.path.join(TEACH_DIR, 'wrist_cam_calib.json')))
                cls._CAL = (np.array(c['K'], np.float64), np.array(c['D'], np.float64))
            except (OSError, ValueError, KeyError):
                cls._CAL = False
        p = np.asarray(pts, np.float32).reshape(-1, 1, 2)
        if not cls._CAL:
            return p.reshape(-1, 2)
        K, D = cls._CAL
        return cv2.undistortPoints(p, K, D, P=K).reshape(-1, 2)

    @staticmethod
    def scene_shift(ref_path, img, min_inliers=25):
        """기준 사진 → 지금 사진 장면 맞추기. 반환 (H: 지금 → 기준 좌표, 맞은 특징점 수). 못 맞추면 (None, 수)."""
        ref = cv2.imread(ref_path)
        if ref is None:
            return None, 0
        orb = cv2.ORB_create(2000)
        g1, g2 = cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY), cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        k1, d1 = orb.detectAndCompute(g1, None); k2, d2 = orb.detectAndCompute(g2, None)
        if d1 is None or d2 is None:
            return None, 0
        ms = sorted(cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d2, d1), key=lambda m: m.distance)[:400]
        if len(ms) < min_inliers:
            return None, len(ms)
        src = Vision.und([k2[m.queryIdx].pt for m in ms]).reshape(-1, 1, 2); dst = Vision.und([k1[m.trainIdx].pt for m in ms]).reshape(-1, 1, 2)   # 왜곡을 뺀 좌표에서 맞춘다
        # 이동·회전·크기만 (4 자유도). 처음에는 호모그래피(8 자유도)를 썼는데, 특징점이 오른쪽·위(접시·수저통)에 몰려 왼쪽 끝(첫 번째 컵)이
        # 크게 휘어 같은 사진도 1.5 cm ↔ 5.5 cm 로 달라졌다 (11/19 실물 자동 루틴 2회차). 보기 자세 차이는 처짐 몇 cm 라 이것으로 충분하다
        A, mask = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC, ransacReprojThreshold=4.0, maxIters=5000, confidence=0.999)
        n = int(mask.sum()) if mask is not None else 0
        H = None if A is None else np.vstack([A, [0.0, 0.0, 1.0]])
        return (H if H is not None and n >= min_inliers else None), n

    _HE = None

    @classmethod
    def hand_eye(cls):
        """손-눈 보정 (visual_teach/hand_eye.json: 카메라 → link5). 없으면 None."""
        if cls._HE is None:
            try:
                h = json.load(open(os.path.join(TEACH_DIR, 'hand_eye.json')))
                cls._HE = (np.array(h['R_cam2link5'], np.float64), np.array(h['t_cam2link5'], np.float64).reshape(3))
            except (OSError, ValueError, KeyError):
                cls._HE = False
        return cls._HE or None

    def cam_project(self, he, q, pw):
        """바닥 기준 점 pw (LIMO 좌표 m) 가 관절값 q 일 때 손목 카메라 화면 (왜곡 뺀 px) 어디에 보이나."""
        import arm_geom
        R5, p5 = arm_geom.frames(list(q))['j5']; R5 = np.array(R5); p5 = np.array(p5)
        Rc, tc = he; Rw = R5 @ Rc; tw = R5 @ tc + p5
        pc = Rw.T @ (np.array(pw, np.float64) - tw)
        K = self._CAL[0]
        return (K[0, 0] * pc[0] / pc[2] + K[0, 2], K[1, 1] * pc[1] / pc[2] + K[1, 2])

    def overview_locate(self, ov, ref_px, obj, rid, k, key=None):
        """전체 보기 자세에서 사진 한 장 → (컵이 기준에서 옮겨진 바닥 평면 m [dx, dy], 기록). 못 찾으면 (None, 기록)."""
        self.arm_settle()
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is None:
            return None, {'why': '사진 없음'}
        self.save('%s_%d_overview.jpg' % (rid, k), img)
        f, boxes = self.feature(obj, img, 'yolo', near=tuple(ref_px))
        if f is None:
            return None, {'why': '전체 보기에서 %s 를 못 찾음 (상자 %s)' % (obj, boxes[:3])}
        bx = f['box']; u, v = (bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2
        self.und([[0.0, 0.0]])                     # 렌즈 보정 파일을 먼저 읽는다 (안 읽은 채 확인하면 없는 것으로 보고 옛 방식으로 갔다, 11/19)
        if ov.get('direct') and self._CAL and ov.get('map_u') and key:
            # 기준 사진을 실제 실행과 같은 자세(명령한 전체 보기 자세에서 멈춘 뒤)로 찍었으면 카메라 차이를 뺄 필요가 없다 (11/19 근본 원인:
            # 처음 기준 사진은 손으로 잡아 준 자세에서 움직이는 도중에 찍혀 실행 때마다 장면이 37~50 px 밀려 보였다). 왜곡만 빼고 바로 비교 →
            # 식기함·LIMO 가 실제로 옮겨진 만큼이 그대로 나온다
            m = ov['map_u']; a_ = complex(*m['a']); rp = m[key]
            pu = self.und([[u, v]])[0]
            dw = a_ * (complex(pu[0], -pu[1]) - complex(rp[0], -rp[1]))
            return [dw.real, dw.imag], {'px_raw': [round(u, 1), round(v, 1)], 'px_und': [round(float(pu[0]), 1), round(float(pu[1]), 1)],
                                        'q_now': [round(x, 4) for x in self.arm['q']], 'moved_cm': [round(dw.real * 100, 1), round(dw.imag * 100, 1)], 'how': 'direct'}
        he = self.hand_eye()
        if he is not None and self._CAL and ov.get('map_u') and ov.get('q_actual') and key:
            # 카메라가 처진 만큼만 뺀다 (11/19): 기준 사진을 찍을 때와 지금의 실제 관절값으로 카메라 위치 차이를 계산하고 (손-눈 보정),
            # 그 차이로 생기는 화면 밀림만 컵 위치에서 뺀다. 식기함·LIMO 가 실제로 옮겨진 것은 그대로 남는다
            # (예전 장면 맞추기는 식기함이 옮겨진 것까지 지워 버렸다). 절대 위치가 아니라 작은 차이만 쓰므로 팔 모델 오차(약 2 cm)가 거의 지워진다
            m = ov['map_u']; a_ = complex(*m['a']); b_ = complex(*m['b']); rp = m[key]
            q_now = list(self.arm['q'])
            pu = self.und([[u, v]])[0]
            z = float(ov.get('cup_z', {}).get(key, 0.075))
            w = a_ * complex(pu[0], -pu[1]) + b_
            for _ in range(2):
                s0 = self.cam_project(he, ov['q_actual'], [w.real, w.imag, z]); s1 = self.cam_project(he, q_now, [w.real, w.imag, z])
                pc = complex(pu[0] - (s1[0] - s0[0]), -(pu[1] - (s1[1] - s0[1])))
                w = a_ * pc + b_
            dw = a_ * (pc - complex(rp[0], -rp[1]))
            info = {'px_raw': [round(u, 1), round(v, 1)], 'cam_shift_px': [round(s1[0] - s0[0], 1), round(s1[1] - s0[1], 1)], 'q_now': [round(x, 4) for x in q_now],
                    'moved_cm': [round(dw.real * 100, 1), round(dw.imag * 100, 1)], 'how': 'hand_eye'}
            return [dw.real, dw.imag], info
        # 손-눈 보정이 없으면 예전 방식: 기준 사진과 장면 맞추기(ORB)로 처짐을 뺀다 (식기함이 옮겨지면 틀림)
        H, nin = self.scene_shift(os.path.join(TEACH_DIR, ov.get('photo', 'overview_ref.jpg')), img)
        info = {'px_raw': [round(u, 1), round(v, 1)], 'scene_inliers': nin}
        if H is None:
            return None, dict(info, why='기준 사진과 지금 사진을 맞추지 못함 (특징점 %s)' % nin)
        pt = cv2.perspectiveTransform(self.und([[u, v]]).reshape(1, 1, 2), H)[0][0]     # 왜곡 뺀 지금 좌표 → 기준 사진 좌표 (왜곡 뺀)
        m = ov.get('map_u') if (self._CAL and ov.get('map_u')) else ov['map']; a = complex(*m['a'])
        ref_px = m.get(key, ref_px) if key else ref_px            # 대응 표와 같은 좌표계(왜곡 뺀 / 원래)의 기준 자리
        dw = a * (complex(float(pt[0]), -float(pt[1])) - complex(ref_px[0], -ref_px[1]))
        info.update(px_in_ref=[round(float(pt[0]), 1), round(float(pt[1]), 1)], moved_cm=[round(dw.real * 100, 1), round(dw.imag * 100, 1)])
        return [dw.real, dw.imag], info

    def grasp_check(self, T, obj, rid, k, tol_mm=8.0, diam_m=0.07):
        """쥐기 자세에서 (그리퍼 연 채) 손목 사진을 리드가 잡아 준 쥐기 기준 사진(grasp_ref)과 비교. 컵 상자 가운데 x·위 변 y 차이를
        컵 폭(기준 상자 폭 = 컵 지름 약 diam_m)으로 mm 로 바꿔 tol_mm 안이면 통과. 반환 (통과?, 기록)."""
        ref = (T.get('grasp_ref') or {}).get('box')
        self.arm_settle()
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is None or not ref:
            return False, {'why': '사진 없음' if img is None else 'grasp_ref 상자 없음'}
        self.save('%s_%d_atgrasp.jpg' % (rid, k), img)
        rc = ((ref[0] + ref[2]) / 2, ref[1])
        f, boxes = self.feature(obj, img, 'yolo', near=rc)
        if f is None:
            return False, {'why': '쥐기 자세에서 %s 가 안 보임 (상자 %s)' % (obj, boxes[:2])}
        bx = f['box']; mm_per_px = diam_m * 1000.0 / max(1.0, ref[2] - ref[0])
        ex, ey = ((bx[0] + bx[2]) / 2 - rc[0]) * mm_per_px, (bx[1] - rc[1]) * mm_per_px
        info = {'err_mm': [round(ex, 1), round(ey, 1)], 'box': bx, 'ref_box': ref}
        return (abs(ex) <= tol_mm and abs(ey) <= tol_mm * 1.5), info

    def overview_pick(self, req):
        """전체 보기로 잡기 + 쥐기 직전 사진 확인 + 다시 잡기 (11/19 리드 방식).
        ① 전체 보기 자세에서 사진 한 장 → 컵이 기준에서 옮겨진 만큼 리드의 쥐기 자세를 옮김 (3 cm 넘으면 잡지 않고 알림)
        ② 컵 위 → 수직으로 쥐기 자세까지 내려가 그리퍼를 연 채 멈춤 → 손목 사진을 리드의 쥐기 기준 사진과 비교
        ③ 맞으면 쥐고 → 판단 → 수직으로 들기 → 접기. 안 맞거나 빈손이면 그리퍼를 열고 수직으로 올라와 전체 보기로 가서 다시 (최대 tries 번)
        {"cmd": "overview_pick", "object": "cup", "preset": "cup_1", "tries": 3}"""
        import visual_req as vr
        preset, rid, obj = req.get('preset', 'cup_1'), req.get('id') or 'ovp', req.get('object', 'cup')
        ov = json.load(open(os.path.join(TEACH_DIR, 'overview_ref.json')))
        # 목표 물체 방식 (11/19 리드 '식기함 어디서든 집기'): {"object_id": "paper_cup#3"} 이면 그 물체의 저장 자리(odom)를 지금 팔 기준으로 바꿔
        # 전체 보기 사진에서 그 근처 상자를 다시 찾고, 손끝이 가장 가까운 가르친 쥐기 자세(*_taught.json grasp_ref)를 그 자리로 옮겨 쥔다.
        # 숙임·손목 굴림은 그대로라 컵이 제자리면 쥐기 직전 손목 사진이 가르친 기준 사진과 같게 보인다 → 쥐기 확인을 어디서든 그대로 쓴다.
        target = None
        if req.get('object_id'):
            target = self.target_of(req['object_id'])
            if 'why' in target:
                return dict(target, ok=False)
            obj = target['obj']
            T, gref, preset = self.nearest_taught(target['xy'])
            if T is None:
                return {'ok': False, 'why': '%s 를 쥘 가르친 자세(grasp_ref)가 없음' % obj}
        else:
            T = json.load(open(os.path.join(TEACH_DIR, '%s_taught.json' % preset)))
            gref = (T.get('grasp_ref') or {}).get('q')
        if not gref:
            return {'ok': False, 'why': '%s 에 grasp_ref (리드가 잡아 준 쥐기 자세) 가 없음' % preset}
        ref_px = ov['map'].get('%s_px' % preset.replace('_', ''))
        sp, max_move, gmin = float(req.get('speed', 0.5)), float(req.get('max_move', 0.05)), float(T.get('grip_held_min', 0.10))
        self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')               # 모델을 먼저 올림
        self.arm_wait(lambda s_: not s_.get('busy') and not s_.get('locked'), 10, '팔이 바쁨/잠김')
        g_now = (self.arm or {}).get('g')
        if g_now is not None and 0.2 < float(g_now) < 0.55:
            # 쥔 채로 전체 보기로 가면 접은 모양으로 당길 때 물건이 LIMO 에 부딪히거나, 컵 위에서 그리퍼를 열어 떨어뜨린다 (11/19 실물)
            return {'ok': False, 'why': '그리퍼 %.2f: 무언가 쥐고 있음 → 먼저 놓기 (overview_place) 또는 사람이 빼기' % float(g_now)}
        ovq = [round(float(v), 4) for v in ov['q']]
        if max(abs(x - y) for x, y in zip(self.arm['q'], ovq)) > 0.08:
            go = vr.overview_go('%s_go_%s' % (rid, time.strftime('%H%M%S')), ov['q'], list(self.arm['q']), speed=sp)
            self.traj_pub.publish(String(data=json.dumps(go)))
            ovq = go['waypoints'][-1]['q']
            self.arm_wait(lambda s_: s_.get('ros_run_id') == go['id'] and max(abs(x - y) for x, y in zip(s_['q'], ovq)) < 0.2, 60, '전체 보기 자세 도착', rid=go['id'])
        # 이미 전체 보기 자세면 움직이지 않고 그 자리에서 찍는다 (11/19: 같은 자리로 다시 보내니 접은 모양으로 당겼다 나와 그 사이에 LIMO 몸통을 찍음)
        tries = []; dxy_fix = [0.0, 0.0]
        for k in range(int(req.get('tries', 3))):
            if target is not None:
                dxy, info, T, gref, preset = self.locate_target(target, obj, rid, k)
                tries.append(info)
                if dxy is None:
                    return dict({'ok': False, 'tries': tries, 'why': info.get('why')}, **({'need_move': info['need_move']} if 'need_move' in info else {}))
                gmin = float(GRIP_HELD_MIN.get(obj, T.get('grip_held_min', 0.10)))
                info['grip_held_min'] = gmin
            else:
                dxy, info = self.overview_locate(ov, ref_px, obj, rid, k, key='%s_px' % preset.replace('_', ''))
                tries.append(info)
            if dxy is None:
                return {'ok': False, 'tries': tries, 'why': info.get('why')}
            if target is None and abs(complex(*dxy)) > max_move:
                return {'ok': False, 'tries': tries, 'why': '컵이 기준에서 %.1f cm 옮겨져 있음 (한도 %.0f cm) → 잡지 않음, LIMO 를 옮기거나 컵을 제자리에' % (abs(complex(*dxy)) * 100, max_move * 100)}
            d = [dxy[0] + dxy_fix[0], dxy[1] + dxy_fix[1]]
            try:
                gq = vr.shift_by_world(gref, d)
                # 물건마다 쥐는 높이 보정 (11/26 리드: 접시는 컵의 가르친 자세 높이라 손끝이 위에서 닫힘 → 3 cm 아래).
                # req 의 grasp_dz 가 먼저, 없으면 GRASP_DZ (접시 -0.03). 손끝만 수직으로 옮기고 숙임·손목은 그대로
                gdz = float(req['grasp_dz']) if req.get('grasp_dz') is not None else GRASP_DZ.get(obj, 0.0)
                if gdz:
                    gq = vr.shift_z(gq, gdz)
                    info['grasp_dz'] = gdz
                dn = vr.overview_descend('%s_d%d' % (rid, k), ovq, gq, speed=sp, obj=obj)
            except ValueError as e:
                out = {'ok': False, 'tries': tries, 'why': '쥐기 길을 못 만듦 (팔이 안 닿음): %s' % e}
                if target is not None:
                    ax, ay = self.anchor_of(preset, gref)
                    out['need_move'] = self.need_move_to(ax + d[0], ay + d[1])
                return out
            self.send_chained(dn)
            gqr = dn['waypoints'][-1]['q']
            self.arm_wait(lambda s_: s_.get('ros_run_id') == dn['id'] and max(abs(x - y) for x, y in zip(s_['q'], gqr)) < 0.12, 60, '쥐기 자세 도착', rid=dn['id'])
            okc, cinfo = self.grasp_check(T, obj, rid, k, float(req.get('tol_mm', 8.0)))
            info['check'] = cinfo
            if okc:
                cl = vr.overview_close('%s_c%d' % (rid, k), gq, speed=sp, obj=obj)
                self.mark(cl, 'grasp', rid, gmin, carry=True)
                self.send_chained(cl)
                self.arm_wait(lambda s_: cl['id'] in self.results and not s_.get('busy'), 90, '쥐기·들기 끝', rid=cl['id'])
                r = self.results[cl['id']]; held = r.get('holding_object')
                info.update(held=held, grip=r.get('grip_pos'))
                if obj in CAM_HELD_MIN_AREA:
                    cam = self.held_by_camera(obj, rid, k)
                    info['cam'] = cam
                    g_now = r.get('grip_pos')
                    if cam.get('held') is not None and not (g_now is not None and float(g_now) < -0.13):   # 허공 끝까지 닫힘은 카메라보다 먼저 빈손
                        held = cam['held']
                        info['held'] = held
                if held:
                    return {'ok': True, 'held': True, 'n_tries': k + 1, 'tries': tries, 'grasp_q': gq}
                g_end = r.get('grip_pos')
                if g_end is not None and float(g_end) > 0.05:
                    # '못 잡음' 인데 그리퍼가 끝까지 안 닫힘 = 무언가 걸려 있을 수 있음 → 다시 하지 않고 멈춤 (11/19 실물: 그대로 다시 하다 컵 위에서 그리퍼를 열어 떨어뜨림)
                    return {'ok': False, 'held': None, 'n_tries': k + 1, 'tries': tries, 'why': '못 잡음 판정인데 그리퍼 %.2f (끝까지 안 닫힘) → 걸려 있을 수 있어 멈춤, 사람이 확인' % float(g_end)}
                # 빈손으로 접힘 → 다음 시도는 처음부터 (전체 보기로)
                go = vr.overview_go('%s_go%d' % (rid, k + 1), ov['q'], list(self.arm['q']), speed=sp)
                self.traj_pub.publish(String(data=json.dumps(go)))
                self.arm_wait(lambda s_: s_.get('ros_run_id') == go['id'] and max(abs(x - y) for x, y in zip(s_['q'], ovq)) < 0.2, 60, '전체 보기 자세 도착', rid=go['id'])
                continue
            # 쥐기 사진이 기준과 안 맞음 → 쥐지 않고 그리퍼를 연 채 수직으로 올라와 전체 보기에서 다시 찍는다.
            # 11/19 '어디서든 집기': 어긋난 만큼을 손-눈 보정으로 바닥 이동량으로 바꿔 다음 시도에 더한다 (전에는 같은 자리로 다시 가서 같은 결과)
            fix = self.check_fix(gq, cinfo)
            info['fix_cm'] = None if fix is None else [round(fix[0] * 100, 1), round(fix[1] * 100, 1)]
            if fix is not None:
                dxy_fix = [dxy_fix[0] + fix[0], dxy_fix[1] + fix[1]]
            bk = vr.overview_back('%s_b%d' % (rid, k), gq, ovq, speed=sp)
            self.send_chained(bk)
            self.arm_wait(lambda s_: s_.get('ros_run_id') == bk['id'] and max(abs(x - y) for x, y in zip(s_['q'], ovq)) < 0.2, 60, '전체 보기로 돌아옴', rid=bk['id'])
        return {'ok': False, 'held': False, 'tries': tries, 'why': '%d 번 다 못 잡음 (쥐기 사진 확인 또는 빈손)' % len(tries)}

    def held_by_camera(self, obj, rid, k):
        """쥐고 든 직후 손목 사진으로 쥠 확인 → {'held': True|False|None, 'area': 화면 비율, 'conf', 'box', 'photo'}.
        사진은 OUT_DIR/<rid>_held<k>.jpg 로 남긴다 (기준값 맞추기용). 사진이나 모델이 없으면 held None (그리퍼 판정을 그대로 씀)."""
        try:
            self.arm_settle(1.5)
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
            if img is None:
                return {'held': None, 'why': '사진 없음'}
            name = '%s_held%d.jpg' % (rid, k)
            self.save(name, img)
            m, self.markers = getattr(self, 'markers', None), None     # 손에 든 물건을 식기함 목록에 넣지 않게 잠깐 끔
            try:
                _, boxes = self.feature(obj, img, 'yolo', conf_min=0.25)
            finally:
                self.markers = m
            h, w = img.shape[:2]
            best = max(boxes, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]), default=None)
            area = 0.0 if best is None else (best[2] - best[0]) * (best[3] - best[1]) / float(w * h)
            held = area >= CAM_HELD_MIN_AREA[obj]
            out = {'held': held, 'area': round(area, 3), 'conf': None if best is None else best[4],
                   'box': None if best is None else best[:4], 'n': len(boxes), 'photo': name, 'min_area': CAM_HELD_MIN_AREA[obj]}
            self.get_logger().info('카메라 쥠 확인 %s: %s (상자 %d 개, 가장 큰 것 화면 %.1f %%, 기준 %.0f %%) %s' % (
                obj, '쥠' if held else '빈손', len(boxes), area * 100, CAM_HELD_MIN_AREA[obj] * 100, name))
            return out
        except Exception as e:
            self.get_logger().warn('카메라 쥠 확인 실패: %r' % e)
            return {'held': None, 'why': repr(e)}

    # ---- '어디서든 집기' 도움 함수 (11/19)
    def target_of(self, tid):
        """물체 id → {'obj', 'xy' (지금 base_link), 'id'} 또는 {'why'}."""
        m = getattr(self, 'markers', None)
        t = m and m.find(tid)
        if not t:
            return {'why': '모르는 물체 id %s (/ts/arm/objects 에 없음, 전체 보기에서 먼저 보여야 함)' % tid}
        if t.get('state') != 'seen' or t.get('where') != 'holder':
            return {'why': '%s 는 %s 상태 (%s) → 식기함에 보이는 물체만 집음' % (tid, t.get('state'), t.get('where'))}
        b = m.to_base(t['frame'], *t['odom'][:3])
        if b is None:
            return {'why': 'TF %s → base_link 없음: 물체 자리를 지금 팔 기준으로 못 바꿈' % t['frame']}
        return {'obj': t['obj'], 'xy': (b[0], b[1]), 'id': tid}

    @staticmethod
    def anchor_of(preset, q):
        """가르친 쥐기 자세의 '기준 자리' (base_link x, y): 전체 보기 보정식(map_u)으로 그 자세의 기준 화면 점(<preset>_px)을 바꾼 값.
        FK 손끝이 아니라 이것을 쓴다 — 기존 방식도 '기준 화면 점에서 옮겨진 만큼' 만 쓰므로 보정식과 FK 의 차이(cup_2 약 2 cm, 11/19 계산)가
        지워진다. 같은 원점을 써야 목표 물체 방식도 같은 정확도가 된다. 기준 화면 점이 없으면 FK."""
        import omx_ik
        try:
            ov = json.load(open(os.path.join(TEACH_DIR, 'overview_ref.json'))); m = ov['map_u']; rp = m['%s_px' % preset.replace('_', '')]
            w = complex(*m['a']) * complex(rp[0], -rp[1]) + complex(*m['b'])
            return w.real, w.imag
        except (OSError, ValueError, KeyError, TypeError):
            return tuple(omx_ik.fk(list(q))[:2])

    @staticmethod
    def nearest_taught(xy):
        """기준 자리가 xy 에 가장 가까운 가르친 쥐기 자세 → (T, grasp_ref q, preset). 없으면 (None, None, None)."""
        import glob
        best = (None, None, None, 9.0)
        for f in glob.glob(os.path.join(TEACH_DIR, '*_taught.json')):
            try:
                T = json.load(open(f)); q = (T.get('grasp_ref') or {}).get('q')
            except (OSError, ValueError):
                continue
            if q and T.get('object', 'cup') == 'cup':
                pre = os.path.basename(f)[:-len('_taught.json')]
                d = math.dist(Vision.anchor_of(pre, q), xy)
                if d < best[3]:
                    best = (T, q, pre, d)
        return best[:3]

    @staticmethod
    def reach_info(x, y):
        """base_link 바닥 점 (x, y) 의 컵을 지금 쥘 수 있나 + 못 쥐면 LIMO 가 옆면을 따라(앞뒤 = base_link x) 얼마나 가야 하나 (11/19 메인 요청:
        식기함 옆면에 3 cm 간격으로 평행 주차하므로 옆으로 다가가기 대신 앞뒤 이동량). 실제 IK (쥐기·14 cm 위·높이 들기 자세) 로 확인한다.
        along_x_m: 닿게 되는 가장 작은 앞(+)/뒤(−) 이동. along_x_to_taught_m: 가장 가까운 가르친 자리와 앞뒤가 같아지는 이동 (가장 검증된 자리).
        LIMO 가 앞으로 s 가면 물체는 팔 기준 x − s 로 보인다."""
        import visual_req as vr
        T, q, pre = Vision.nearest_taught((x, y))
        if T is None:
            return {'ok': False, 'why': '가르친 쥐기 자세 없음'}

        def ok_at(xx):
            T2, q2, p2 = Vision.nearest_taught((xx, y))
            ax, ay = Vision.anchor_of(p2, q2)
            try:
                gq = vr.shift_by_world(q2, [xx - ax, y - ay]); vr.above_grasp(gq); vr.high_above(gq)
                return True
            except ValueError:
                return False
        ax, ay = Vision.anchor_of(pre, q)
        out = {'ok': ok_at(x), 'nearest_taught': pre, 'along_x_to_taught_m': round(x - ax, 3)}
        if out['ok']:
            out['along_x_m'] = 0.0
            return out
        for k in range(1, 41):                  # 1 cm 씩 40 cm 까지, 앞뒤 중 가까운 쪽
            for sgn in (1, -1):
                if ok_at(x - sgn * 0.01 * k):
                    out['along_x_m'] = round(sgn * 0.01 * k, 3)
                    return out
        out['along_x_m'] = None
        out['why'] = '앞뒤로 40 cm 안에서는 안 닿음 (옆으로 %.2f m, 식기함 옆면에 더 붙거나 다른 옆면에서)' % y
        return out

    @staticmethod
    def need_move_to(x, y, reach=0.33):
        """팔이 안 닿는 자리 → LIMO 가 그쪽으로 얼마나 다가가야 하나 (팔 축에서의 거리 − 컵 쥐는 숙임의 도달 약 0.33 m, 11/19 격자 계산)."""
        import omx_ik
        r = math.hypot(x - omx_ik.J1[0], y - omx_ik.J1_Y)
        ri = Vision.reach_info(x, y)
        return {'target_base_xy': [round(x, 3), round(y, 3)], 'from_joint1_m': round(r, 3), 'closer_m': round(max(0.0, r - reach), 3),
                'along_x_m': ri.get('along_x_m'), 'along_x_to_taught_m': ri.get('along_x_to_taught_m'),
                'note': 'along_x_m: 옆면을 따라 앞(+)/뒤(−)로 이만큼 가면 닿음 (IK 확인). closer_m: 물체 쪽으로 다가가기 (추정)'}

    def locate_target(self, target, obj, rid, k, tol=0.06, clear=0.08):
        """전체 보기 사진 한 장에서 목표 물체를 다시 찾는다 → (손끝 이동량 [dx, dy], 기록, T, grasp_ref, preset). 못 찾으면 dxy None.
        다시 찾기는 locate_seen, 그다음 가장 가까운 가르친 쥐기 자세(컵)의 기준 자리와의 차이를 낸다 (get 이 씀, 동작은 11/21 과 같음)."""
        w, info = self.locate_seen(target, obj, rid, k, tol, clear)
        if w is None:
            return None, info, None, None, None
        T, gref, preset = self.nearest_taught(w[:2])
        gx, gy = self.anchor_of(preset, gref)
        info.update(preset=preset, moved_cm=[round((w[0] - gx) * 100, 1), round((w[1] - gy) * 100, 1)])
        return [w[0] - gx, w[1] - gy], info, T, gref, preset

    def locate_seen(self, target, obj, rid, k, tol=0.06, clear=0.08):
        """전체 보기 사진 한 장에서 목표 물체를 다시 찾는다 → (본 자리 (x, y, yaw) base_link, 기록). 못 찾으면 (None, 기록{'why'}).
        가르친 자세를 쓰지 않는다 (approach 는 이 절대 자리로 표준 접근 자세를 만든다, 11/22)."""
        self.arm_settle()
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is None:
            return None, {'why': '사진 없음'}
        self.save('%s_%d_overview.jpg' % (rid, k), img)
        self.markers.set_photo('%s_%d_overview.jpg' % (rid, k), img)
        self.und([[0.0, 0.0]])
        f, boxes = self.feature(obj, img, 'yolo')            # 목록(/ts/arm/objects) 도 이것으로 갱신된다
        good = [b for b in boxes if b[4] >= CONF_OBJ.get(obj, CONF_MIN)]
        if obj == 'cup':          # 접시를 컵으로 잡은 상자는 뺀다 (object_markers.PLATE_CUP, 11/19 실물 scan)
            import object_markers as om_
            plates = [(x, y) for (t, x, y, c) in self.markers.recent.get('plate', []) if time.time() - t < 120]
            good = [b for b in good if not any(math.dist((self.markers.box_world(b) or (9, 9, 0))[:2], p) < om_.PLATE_CUP for p in plates)]
        ws = [self.markers.box_world(b) for b in good]
        cands = sorted((math.dist(w[:2], target['xy']), i) for i, w in enumerate(ws) if w)
        if len(cands) == 1:
            # 11/26 실물: 같은 종류가 하나뿐인데 scan 때 자리와 6.9 cm 달라 (scan 확신도 0.50) 못 찾음 → 하나뿐이면 10 cm 까지 그것으로 본다
            tol = max(tol, 0.10)
        if not cands or cands[0][0] > tol:
            return (None, {'why': '전체 보기에서 %s 를 %s 근처 %.0f cm 안에서 못 찾음 (가장 가까운 것 %s)' % (
                target['id'], [round(v, 3) for v in target['xy']], tol * 100, cands and '%.1f cm' % (cands[0][0] * 100)), 'boxes': good[:4]})
        i = cands[0][1]; w = ws[i]
        self.get_logger().info('locate_seen %s: 후보 %d 개, 가장 가까운 것 %.1f cm (허용 %.0f cm)' % (target['id'], len(cands), cands[0][0] * 100, tol * 100))
        near = [round(math.dist(w2[:2], w[:2]) * 100, 1) for j, w2 in enumerate(ws) if w2 and j != i and math.dist(w2[:2], w[:2]) < clear]
        info = {'target': target['id'], 'seen_xy': [round(w[0], 3), round(w[1], 3)], 'box': good[i][:5], 'how': 'target'}
        if near:
            return (None, dict(info, why='옆 물체가 %s cm 로 너무 가까움 (한도 %.0f cm) → 손가락이 부딪힐 수 있어 집지 않음' % (near, clear * 100)))
        return w, info

    SCAN_BEARING_MAX = math.radians(25.0)     # board_bearing_deg 로 side 기본 방향에서 더 돌리는 최대 각
    SCAN_J1_LIMIT = 2.5                         # 팔로워 joint1 한계 ±2.60 rad 보다 조금 안쪽

    @classmethod
    def scan_view(cls, ov, req):
        """scan 요청의 side·board_bearing_deg → 전체 보기 joint1 (11/24, docs/status/2026-11-23-arm-scan-side-request.md).
        가르친 전체 보기(overview_ref.json)는 판이 왼쪽일 때 자세다. side 가 right 면 joint1 부호를 바꾼 거울 방향,
        left·없음이면 그대로. board_bearing_deg 가 있으면 그 방향(앞 0, 왼쪽 +)으로 맞추되 side 기본 방향에서 ±25° 안에서만 돈다.
        모르는 side 값은 무시 (이전 실행기 호환)."""
        q_ref = float(ov['q'][0])
        side = req.get('side')
        q0 = -q_ref if side == 'right' else q_ref
        bd = req.get('board_bearing_deg')
        used_bearing = False
        if bd is not None:
            try:
                tb = math.radians(float(bd))
                q0 = q0 + max(-cls.SCAN_BEARING_MAX, min(cls.SCAN_BEARING_MAX, tb - q0))
                used_bearing = True
            except (TypeError, ValueError):
                pass
        q0 = max(-cls.SCAN_J1_LIMIT, min(cls.SCAN_J1_LIMIT, q0))
        return {'side': side if side in ('left', 'right') else None, 'board_bearing_deg': bd if used_bearing else None,
                'q0': round(q0, 4), 'rot_deg': round(math.degrees(q0 - q_ref), 1)}

    def scan(self, req):
        """식기함을 한 장 찍어 물체 목록(/ts/arm/objects)을 채운다 (앱에서 고르기 전에). {"cmd": "scan", "objects": [...], "hold_s": 2}
        11/23: "approach": {"kind", "rule", ...} 를 주면 인식 직후 접지 않고 바로 그 물체로 접근한다 (hold_s 를 8 로 줘야 인식이 끝날 때까지 팔이 선 채로 기다린다).
        전체 보기 자세로 가서 멈춘 사진 한 장 → 팔은 hold_s 뒤 데몬이 스스로 접는다 (뻗은 채 오래 기다리지 않음, ID12 과부하 방지).
        네 모델은 그 사진 한 장에 차례로 돌린다 (모델 바꾸기가 몇 초씩이라 팔을 그동안 세워 두지 않는다)."""
        import visual_req as vr
        m = getattr(self, 'markers', None)
        if m is None:
            return {'ok': False, 'why': '식기 목록(object_markers) 이 꺼져 있음 (노드 로그)'}
        rid = req.get('id') or 'scan'
        ov = json.load(open(os.path.join(TEACH_DIR, 'overview_ref.json')))
        self.arm_wait(lambda s_: not s_.get('busy') and not s_.get('locked'), 10, '팔이 바쁨/잠김')
        g_now = (self.arm or {}).get('g')
        if g_now is not None and 0.2 < float(g_now) < 0.55:
            return {'ok': False, 'why': '그리퍼 %.2f: 무언가 쥐고 있음 → 쥔 채 전체 보기로 가지 않음' % float(g_now)}
        view = self.scan_view(ov, req)
        m.set_view(view['q0'] if view['rot_deg'] else None)
        ovq = [round(float(v), 4) for v in m.overview_q()]
        if not m.at_overview(self.arm['q']):
            go = vr.overview_go('%s_go_%s' % (rid, time.strftime('%H%M%S')), ovq, list(self.arm['q']), speed=float(req.get('speed', 0.5)))
            go['hold_s'] = min(8.0, float(req.get('hold_s', 2.0)))
            self.traj_pub.publish(String(data=json.dumps(go)))
            ovq = go['waypoints'][-1]['q']
            self.arm_wait(lambda s_: s_.get('ros_run_id') == go['id'] and max(abs(x - y) for x, y in zip(s_['q'], ovq)) < 0.2, 60, '전체 보기 자세 도착', rid=go['id'])
        self.arm_settle()
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        q = list(self.arm['q'])
        if img is None:
            return {'ok': False, 'why': '사진 없음'}
        if not m.at_overview(q):
            return {'ok': False, 'why': '전체 보기 자세에 못 섬 (관절 차이 %.3f rad)' % max(abs(a - b) for a, b in zip(q, ovq)), 'view': view}
        self.save('%s_overview.jpg' % rid, img)
        m.set_photo('%s_overview.jpg' % rid, img)          # 앱용: 이 사진 + 상자 (objects 의 photo·box_px)
        counts = {}
        for obj in req.get('objects') or ['cup', 'plate', 'spoon', 'chopsticks']:
            if obj in MODELS:
                _, boxes = self.feature(obj, img, 'yolo', q_at=q)
                counts[obj] = sum(1 for b in boxes if b[4] >= CONF_OBJ.get(obj, CONF_MIN))
        with m.lock:
            ts = [dict(t) for t in m.tracks.values() if t.get('state') == 'seen']
        reach = {t['id']: self.reach_info(*t['base']) for t in ts if t['obj'] == 'cup' and t.get('base')}
        res = {'ok': True, 'counts': counts, 'seen': sorted(t['id'] for t in ts), 'reach': reach, 'view': view}
        ap = req.get('approach')
        if ap:
            # 11/23 정후: scan 직후 팔이 전체 보기에 있는 채로 (접지 않고) 바로 접근한다. 사진·인식 뒤 hold 창 안에 접근 요청이 와야 해서
            # 대상 고르기를 이 노드 안에서 한다 (밖에서 목록을 읽어 고르면 4 s 걸려 창 (hold_s 최대 8 s) 을 놓친다).
            # 요청: "approach": {"kind": "cup|plate|spoon|chopsticks", "rule": "leftmost|rightmost|only", "object_id": 선택, ...approach 인자 (speed, pitch, h0 ...)}
            import approach_plan as APL
            with m.lock:
                tracks = {k: dict(v) for k, v in m.tracks.items()}
            target, how = APL.pick_target(tracks, ap.get('kind'), ap.get('rule', 'leftmost'), ap.get('object_id'))
            res['select'] = {'target': target and target['id'], 'how': how}
            if target is None:
                res['approach'] = {'ok': False, 'why': '대상 못 고름: %s' % how}
            else:
                req2 = {k: v for k, v in ap.items() if k not in ('kind', 'rule')}
                req2.update(object_id=target['id'], id='%s_ap' % rid)
                try:
                    res['approach'] = self.approach(req2)
                except RuntimeError as e:
                    res['approach'] = {'ok': False, 'why': str(e)}
        return res

    def check_fix(self, gq, cinfo, max_fix=0.03):
        """쥐기 직전 사진의 어긋남 (상자 가운데 x, 위 변 y; 기준 사진 대비 px) → 컵이 실제로 있는 바닥 이동량 [dx, dy] m.
        손-눈 보정으로 컵 윗면 가운데를 x·y 로 1 cm 옮겼을 때 화면이 얼마나 움직이는지(야코비안)를 계산해 풀었다. 보정이 없거나 3 cm 넘으면 None."""
        bx, ref = (cinfo or {}).get('box'), (cinfo or {}).get('ref_box')
        he = self.hand_eye(); self.und([[0.0, 0.0]])
        if not bx or not ref or he is None or not self._CAL:
            return None
        import omx_ik
        x, y, z = omx_ik.fk(list(gq)); P = np.array([x, y, z + 0.018])
        s0 = np.array(self.cam_project(he, gq, P))
        J = np.column_stack([(np.array(self.cam_project(he, gq, P + dv)) - s0) / 0.01 for dv in (np.array([0.01, 0, 0]), np.array([0, 0.01, 0]))])
        cur = self.und([[(bx[0] + bx[2]) / 2, bx[1]]])[0]; rf = self.und([[(ref[0] + ref[2]) / 2, ref[1]]])[0]
        try:
            d = np.linalg.solve(J, np.array(cur) - np.array(rf))
        except np.linalg.LinAlgError:
            return None
        return None if float(np.hypot(*d)) > max_fix else [float(d[0]), float(d[1])]

    def overview_place(self, req):
        """쥔 컵을 원래 자리 근처에 다시 놓는다 (루틴용). {"cmd": "overview_place", "preset": "cup_1", "spread": 0.02} → 쥐기 기준 자세를
        반지름 spread m 안에서 무작위로 옮긴 자리. 놓은 자리(옮긴 양)를 결과에 남긴다."""
        import random
        import visual_req as vr
        preset, rid, obj = req.get('preset', 'cup_1'), req.get('id') or 'ovpl', req.get('object', 'cup')
        T = json.load(open(os.path.join(TEACH_DIR, '%s_taught.json' % preset)))
        gref = (T.get('grasp_ref') or {}).get('q')
        sp = float(req.get('spread', 0.02))
        # 다른 컵 쪽으로는 옮겨 놓지 않는다 (11/19: 두 번째 컵을 첫 번째 컵 쪽 0.9 cm 에 놓다가 첫 번째 컵을 쳐 기울였고,
        # 다음 회차에 기운 컵을 얕게 쥐어 들다 빠짐). 다른 쥐기 기준들의 손끝 자리에서 원래보다 가까워지는 옮김은 버린다
        import glob, omx_ik
        me = omx_ik.fk(list(gref))[:2]; others = []
        for f in glob.glob(os.path.join(TEACH_DIR, '*_taught.json')):
            if os.path.basename(f) == '%s_taught.json' % preset:
                continue
            try:
                oq = (json.load(open(f)).get('grasp_ref') or {}).get('q')
                if oq:
                    others.append(omx_ik.fk(list(oq))[:2])
            except Exception:
                pass
        for _ in range(40):
            r, a = sp * math.sqrt(random.random()), random.uniform(0, 2 * math.pi)
            d = [r * math.cos(a), r * math.sin(a)]
            if any(math.dist((me[0] + d[0], me[1] + d[1]), o) < math.dist(me, o) for o in others):
                continue
            try:
                pq = vr.shift_by_world(gref, d); tr = vr.overview_place(rid, pq, speed=float(req.get('speed', 0.5)), obj=obj)
                break
            except ValueError:
                continue
        else:
            return {'ok': False, 'why': '놓을 자리를 못 만듦'}
        self.arm_wait(lambda s_: not s_.get('busy') and not s_.get('locked'), 10, '팔이 바쁨/잠김')
        self.mark(tr, 'place', rid)
        r_ = self.arm_send(tr, 120)
        return {'ok': bool(r_.get('ok')), 'placed_offset_cm': [round(d[0] * 100, 1), round(d[1] * 100, 1)], 'why': r_.get('why', '')}

    def taught_pick(self, req):
        """사람이 손으로 잡아 준 자세로 잡기 — LIMO 혼자 판단하고 다시 잡는다 (11/18 리드: "못 잡았으면 바로 리플랜").
        {"cmd": "taught_pick", "preset": "cup_2", "tries": 3}. 자세 파일: config/visual_teach/<preset>_taught.json (carry, pre, down, grasp, open_g, grip_held_min, retry).
        ① (지금 자세 →) 운반 자세 → pre → down → grasp 에서 쥐기 → 그 자리에서 3 s 기다림
        ② 쥐자마자 그리퍼 값으로 판단 (들어 올리기 전에): 잡았으면 쥔 채 pre → 운반 자세
        ③ 못 잡았으면 그 자리에서 그리퍼를 열고 pre 로 올라가 손목 사진을 남기고, retry 의 다음 (dr m, dj1 rad) 만큼 옮겨 다시 내려간다
        ④ tries 번 안에 못 잡으면 pre 에서 멈춘 뒤 데몬이 스스로 접고, 이유를 낸다. 쥐는 순간 사진: <id>_<k>_grasp.jpg, 다시 볼 때 <id>_<k>_pre.jpg
        그리퍼 값으로 판단 못 하는 물체 (grip_held_min 이 없음: 숟가락·젓가락) 는 held null 로 두고 다시 잡지 않는다 (손목 사진으로 확인해야 함)."""
        import visual_req as vr
        preset = req.get('preset', 'cup_2'); rid = req.get('id') or 'tp'
        tp = os.path.join(TEACH_DIR, '%s_taught.json' % preset)
        if not os.path.exists(tp):
            return {'ok': False, 'why': '손으로 잡아 준 자세 파일 없음: %s' % tp}
        T = json.load(open(tp)); gmin = T.get('grip_held_min'); retry = T.get('retry') or [[0.0, 0.0]]
        tries = []; from_pre = False; use_see = bool(T.get('see')) and bool(T.get('look')) and not req.get('no_see'); used = [0.0, 0.0]
        if use_see:   # 팔을 움직이기 전에 모델을 올린다: 보기 자세에서 올리면 약 7 s 라 6 s 기다림을 넘겨 팔이 접혔다 (11/19 검토 #6)
            self.feature(T.get('object', 'cup'), np.zeros((480, 640, 3), np.uint8), 'yolo')
        self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 10, '팔이 바쁨/잠김')
        for k in range(min(int(req.get('tries', 3)), len(retry))):
            dr, dj1 = float(retry[k][0]), float(retry[k][1])
            if use_see:
                # 카메라로 보고 고치기 (11/18 리드: 다시 잡기가 컵 쪽으로 못 간다): 매번 리드가 가르친 보기 자세(look)로 가서 보고, 옮겨 있는 만큼 고쳐
                # 리드가 보여 준 길 (look → pre → down → grasp) 로 내려간다. 처음이면 운반 자세에서, 다시 잡을 때는 물러난 pre 에서 look 으로 간다
                lq = list(T['look'])
                go = vr.taught_look('%s_look%d' % (rid, k), T, self.look_q(T, 'look', lq), start_q=None if from_pre else list(self.arm['q']))
                self.settled(go, T)
                (self.send_chained(go) if from_pre else self.traj_pub.publish(String(data=json.dumps(go))))
                self.arm_wait(lambda a: a.get('ros_run_id') == go['id'] and max(abs(x - y) for x, y in zip(a['q'], lq)) < 0.2, 60, '보기 자세 도착', rid=go['id'])
                self.arm_settle()
                self.reach_exact(T, 'look', lq, '%s_look%d' % (rid, k), tp)
                from_pre = True; used = [0.0, 0.0]
                D, f, why = self.taught_see(T, T.get('object', 'cup'), used)
                with self.lock:
                    img = None if self.frame is None else self.frame.copy()
                if img is not None:
                    self.save('%s_%d_look.jpg' % (rid, k), img)
                if D is None:
                    return {'ok': False, 'held': False, 'why': why, 'tries': tries}
                D, checks, why = self.taught_verify(T, D, rid, k)
                if D is None:
                    return {'ok': False, 'held': False, 'why': why, 'tries': tries, 'checks': checks}
                why_nf = vr.taught_feasible(T, D[0], D[1], dq5=D[2] if len(D) > 2 else 0.0)   # 숫자 한계 대신 팔이 실제로 닿는지 (모든 물건 공통 규칙)
                if why_nf:
                    return {'ok': False, 'held': False, 'why': '팔이 닿지 않음: %s' % why_nf, 'tries': tries, 'need_move': vr.need_move_q(T['grasp'], D[0], D[1])}
                dr, dj1 = D[0] + (0.0 if k == 0 else dr * 0), D[1]
                dq5 = D[2] if len(D) > 2 else 0.0
            if not use_see:
                why_nf = vr.taught_feasible(T, dr, dj1)
                if why_nf:
                    tries.append({'dr': dr, 'dj1': dj1, 'skipped': why_nf[:80]}); continue
            ap = vr.taught_approach('%s_a%d' % (rid, k), T, dr, dj1, start_q=None if from_pre else list(self.arm['q']), from_pre=from_pre,
                                    speed=float(req.get('speed', 0.4)), dq5=dq5 if use_see else 0.0)
            gq = ap['waypoints'][-1]['q']
            if from_pre:
                self.send_chained(ap)
            else:
                self.traj_pub.publish(String(data=json.dumps(ap)))
            self.last = {'id': rid, 'cmd': 'taught_pick', 'ok': None, 'note': 'try %d (dr %.3f dj1 %.3f)' % (k, dr, dj1), 'tries': tries, 't': time.time()}
            # 쥐기가 시작되면 (그리퍼 목표가 닫힘) 그리퍼가 멎을 때까지 보고 판단한다
            # 앞 동작에서 그리퍼가 닫힌 채로 끝났으면 grip_goal 이 처음부터 음수라 바로 '쥐기 시작' 으로 착각했다 (11/18 21:51) → pre 에서 연 것을 먼저 본 뒤 닫히기를 기다린다
            # 쥐기 끝 = 데몬의 쥐기 단계 끝 이벤트 (그리퍼가 닿아 멎거나 목표에 닿음). 그 값으로 판단한다 (임시책 C2)
            e = self.grip_close_ev(ap['id'], 'step_end')
            if e is not None:
                g = e.get('g')
            else:                                                     # 옛 데몬 (이벤트 없음): 그리퍼 목표 값을 보고 짐작
                self.arm_wait(lambda a: a.get('ros_run_id') == ap['id'] and (a.get('grip_goal') or 0.0) > 0.3, 90, 'pre 에서 그리퍼 열기', rid=ap['id'])
                self.arm_wait(lambda a: a.get('ros_run_id') == ap['id'] and (a.get('grip_goal') or 1.0) < 0.0, 90, '쥐기 시작', rid=ap['id'])
                t1 = time.time(); prev = None
                while time.time() - t1 < 3.0:
                    time.sleep(0.25); g = self.arm.get('g')
                    if prev is not None and g is not None and abs(g - prev) < 0.005 and time.time() - t1 > 1.0:
                        break
                    prev = g
                g = self.arm.get('g')
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
            if img is not None:
                self.save('%s_%d_grasp.jpg' % (rid, k), img)
            held = None if gmin is None or g is None else bool(g > float(gmin))
            rec = {'dr': round(dr, 4), 'dj1': round(dj1, 4), 'grip': None if g is None else round(g, 3), 'held': held, 'seen': use_see}; tries.append(rec); used = [0.0, dj1]
            self.grip_log(T.get('object', 'cup'), preset, rid, g, held, gmin, photo='%s_%d_grasp.jpg' % (rid, k), how='taught_pick', try_k=k)
            self.last = {'id': rid, 'cmd': 'taught_pick', 'ok': None, 'note': 'try %d 판단: %s' % (k, '잡음' if held else '못 잡음'), 'tries': tries, 't': time.time()}
            if held or held is None:
                lf = vr.taught_lift('%s_lift' % rid, T, gq, dj1, speed=float(req.get('speed', 0.4)))
                self.mark(lf, 'lift', rid, gmin)
                self.send_chained(lf)                                         # 쥔 자리의 hold 창으로 이어진다
                self.arm_wait(lambda a: lf['id'] in self.results and not a.get('busy'), 90, '들기 끝', rid=lf['id'])
                r = self.results[lf['id']]
                return {'ok': bool(r.get('ok')), 'held': held, 'grip_after_lift': r.get('grip_pos'), 'n_tries': len(tries), 'tries': tries,
                        'why': '' if held else '그리퍼 값으로 판단 못 하는 물체 → 손목 사진으로 확인 필요'}
            # 못 잡음 → 열고 pre 로 올라가 다시
            rt = vr.taught_retreat('%s_r%d' % (rid, k), T, gq, dj1, speed=float(req.get('speed', 0.4)))
            self.send_chained(rt)
            pq = rt['waypoints'][-1]['q']
            self.arm_wait(lambda a: a.get('ros_run_id') == rt['id'] and max(abs(x - y) for x, y in zip(a['q'], pq)) < 0.2, 40, 'pre 로 올라감', rid=rt['id'])
            self.arm_settle()
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
            if img is not None:
                self.save('%s_%d_pre.jpg' % (rid, k), img)
            from_pre = True
        return {'ok': False, 'held': False, 'n_tries': len(tries), 'tries': tries, 'why': '%d 번 다 못 잡음 → pre 에서 멈춘 뒤 스스로 접음' % len(tries)}

    def get(self, req):
        """모든 물건 공통 입구: {"cmd": "get", "object": "plate"|"cup"|"spoon"|"chopsticks", "preset": 선택, "mode": "put"|"carry"}.
        그 물건에 있는 자료로 고른다 — 손으로 가르친 자세 (<preset>_taught.json) > 카메라 기준 (<preset>_yolo.json, fixed 면 한 번 보고 고쳐 잡기, 아니면 화면 맞추기).
        어느 경로든 같은 규칙: 팔 데몬과 같은 검사로 닿는지 보고, 안 닿으면 need_move (LIMO 이동량), 쥐자마자 판단, 못 잡으면 다시 보고 다시.
        자료가 없는 물건은 무엇을 가르쳐야 하는지 이유로 낸다."""
        if req.get('object_id'):        # 앱에서 고른 물체 하나 (11/19): 그 자리로 전체 보기 방식 집기
            m = getattr(self, 'markers', None)
            if m is not None:
                m.picking = req['object_id']
            try:
                return dict(self.overview_pick(req), path='object_id')
            finally:
                if m is not None:
                    m.picking = None
        obj = req.get('object', 'plate')
        preset = req.get('preset') or {'plate': 'plate_1', 'cup': 'cup_1', 'spoon': 'spoon_1', 'chopsticks': 'chopsticks_1'}.get(obj, obj)
        r = dict(req, object=obj, preset=preset)
        # 전체 보기 기준(overview_ref.json 에 이 물건 자리)과 쥐기 기준(grasp_ref)이 있으면 그 방식이 먼저 (11/19 컵 10/10 성공 방식, 실행기 get 도 이것으로)
        try:
            ov = json.load(open(os.path.join(TEACH_DIR, 'overview_ref.json')))
            T = json.load(open(os.path.join(TEACH_DIR, '%s_taught.json' % preset)))
            if (ov.get('map') or {}).get('%s_px' % preset.replace('_', '')) and (T.get('grasp_ref') or {}).get('q'):
                return dict(self.overview_pick(r), path='overview')
        except (OSError, ValueError):
            pass
        if os.path.exists(os.path.join(TEACH_DIR, '%s_taught.json' % preset)):
            return dict(self.taught_pick(r), path='taught')
        if os.path.exists(self.teach_path(preset, 'yolo')):
            return dict(self.pick(r, time.time()), path='yolo')
        return {'ok': False, 'why': '%s (%s) 를 잡을 자료가 없음 → 손으로 자세 가르치기 (taught) 또는 카메라 기준 기록 (calib/teach) 이 먼저' % (obj, preset)}

    def calib(self, req):
        """물체가 제자리에 놓인 상태에서 기준을 기록한다: high 에서 한 장 (기준 화면) → dx 를 probe_dx 만큼 → joint1 을 probe_j1 만큼 옮겨 한 장씩.
        화면이 얼마나 움직였는지로 J (px/m, px/rad) 를 재서 기준 파일에 같이 쓴다 — 물체마다 손목 굴림이 달라 화면의 가로·세로가 팔의 어느 쪽인지가 다르다.
        {"cmd": "calib", "object": "cup", "preset": "cup_1", "dx_ok": 0.0, "dj1_ok": 0.0, "xref": "xc", "yref": "yc"} — dx_ok = 이 자리에서 잡히는 dx (모르면 0 으로 재고, 잡아 본 뒤 고친다)."""
        import visual_req as vr
        obj, preset = req.get('object', 'plate'), req.get('preset', 'plate_1')
        rid = req.get('id') or 'calib'; pdx, pj1 = float(req.get('probe_dx', 0.02)), float(req.get('probe_j1', 0.1))
        t = {'xref': req.get('xref', 'xc'), 'yref': req.get('yref', 'yc')}
        self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')
        self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 5, '팔이 바쁨/잠김')
        us = [float(v) for v in req.get('u', [0.0, 0.0])]; dq3 = float(req.get('look_dq3', 0.0)); og = float(req.get('open_g', 0.55))
        near = req.get('near')
        fs = []
        for it, du in enumerate(([0.0, 0.0], [pdx, 0.0], [0.0, pj1])):
            u = [us[0] + du[0], us[1] + du[1]]
            tr = vr.look('%s_look%d' % (rid, it), u[0], u[1], speed=1.0, chain='first' if it == 0 else 'next', name=preset, dq3=dq3, open_g=og, ref_u=us)
            qh = tr['waypoints'][-1]['q']
            self.traj_pub.publish(String(data=json.dumps(tr)))
            self.arm_wait(lambda a: max(abs(x - y) for x, y in zip(a['q'], qh)) < 0.2 and a.get('ros_run_id') == tr['id'], 20, 'high 도착', rid=tr['id'])
            self.arm_settle()
            with self.lock:
                img = self.frame.copy()
            f, boxes = self.feature(obj, img, 'yolo', near=near if it == 0 else (fs[0]['box'][0] / 2 + fs[0]['box'][2] / 2, fs[0]['box'][1] / 2 + fs[0]['box'][3] / 2))
            self.save('%s_look%d.jpg' % (rid, it), img)
            if f is None:
                return {'ok': False, 'why': '%s 를 못 찾음 (보기 %d, 상자 %s)' % (obj, it, boxes[:2])}
            fs.append(self.refs(f, t))
        J = {'dx': [round((fs[1]['x'] - fs[0]['x']) / pdx, 1), round((fs[1]['y'] - fs[0]['y']) / pdx, 1)],
             'j1': [round((fs[2]['x'] - fs[0]['x']) / pj1, 1), round((fs[2]['y'] - fs[0]['y']) / pj1, 1)]}
        det = J['dx'][0] * J['j1'][1] - J['dx'][1] * J['j1'][0]
        if abs(det) < 1e5:          # 두 움직임이 화면에서 거의 같은 방향이거나 거의 안 움직임 → 이 J 로는 못 맞춘다
            return {'ok': False, 'why': 'J 가 이상함 (det %.0f): %s' % (det, J), 'features': fs}
        out = self.save_teach(obj, 'yolo', dict(req, u=us, dx_ok=req.get('dx_ok', 0.0), J=J, xref=t['xref'], yref=t['yref'], look_dq3=dq3, open_g=og), fs[0])
        return dict(out, J=J, features=[{k: f[k] for k in ('x', 'y', 'conf', 'box')} for f in fs])

    def grasp(self, req):
        """보정값을 직접 주고 잡아 본다 (기준을 만들기 전, 값을 찾을 때). 쥐는 순간의 손목 사진을 남긴다.
        {"cmd": "grasp", "object": "cup", "preset": "cup_2", "dx": 0.0, "dj1": 0.05, "mode": "put"|"carry", "speed": 0.6}
        사진 (컨테이너 /tmp/ts_vision): <id>_at_grasp.jpg (닫기 직전), <id>_closed.jpg (닫은 뒤), <id>_lift.jpg (든 뒤)."""
        import visual_req as vr
        obj, preset = req.get('object', 'plate'), req.get('preset', 'plate_1'); rid = req.get('id') or 'g'
        gr = vr.grasp(rid + '_grasp', preset, float(req.get('dx', 0.0)), float(req.get('dj1', 0.0)), req.get('mode', 'put'), open_g=req.get('open_g'))
        gr['speed_scale'] = float(req.get('speed', 0.6)); gr['timeout_s'] = 110
        qg = next(w['q'] for w in gr['waypoints'] if w.get('tag') == 'grasp')
        self.arm_wait(lambda a: not a.get('busy') and not a.get('locked'), 5, '팔이 바쁨/잠김')
        self.traj_pub.publish(String(data=json.dumps(gr)))
        # 쥐는 순간 = 데몬이 그리퍼 목표를 닫는 값(음수)으로 바꾼 때. 관절값으로 '도착' 을 보면 팔이 뻗어 처질 때 0.07 rad 안에 안 들어와 놓쳤다 (11/18)
        if self.grip_close_ev(gr['id'], 'step_start', 80) is None:
            self.arm_wait(lambda a: a.get('ros_run_id') == gr['id'] and (a.get('grip_goal') or 1.0) < 0.0, 80, '쥐기 시작', rid=gr['id'])
        shots = []
        for name, wait in (('at_grasp', 0.0), ('closed', 1.3), ('lift', 2.2)):
            time.sleep(wait)
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
            if img is not None:
                self.save('%s_%s.jpg' % (rid, name), img); shots.append('%s_%s.jpg' % (rid, name))
        self.arm_wait(lambda a: gr['id'] in self.results and not a.get('busy'), 110, '잡기 끝', rid=gr['id'])
        r = self.results[gr['id']]; g = r.get('grip_pos')
        gmin = req.get('grip_held_min', {'plate': -0.04, 'cup': 0.30}.get(obj))
        return {'ok': True, 'held': None if g is None or gmin is None else bool(g > float(gmin)), 'grip_pos': g, 'shots': shots, 'grasp_s': r.get('total_s')}

    def place(self, req):
        """쥔 물건을 놓는다 (pick mode carry 다음). {"cmd": "place", "side": "left"|"right", "x", "y", "z_top": 0.162, "preset": "plate_1", "at": "center"|"tip", "speed": 0.5}"""
        import visual_req as vr
        try:      # 전체 보기로 쥔 물건 (운반 자세) 이면 그 쥐기 자세 숙임·굴림 그대로 식탁에 놓기 (11/19)
            T = json.load(open(os.path.join(TEACH_DIR, '%s_taught.json' % req.get('preset', 'plate_1'))))
            gq = (T.get('grasp_ref') or {}).get('q')
        except (OSError, ValueError):
            gq = None
        if gq:
            if req.get('at', 'tip') == 'center' and req.get('object') == 'plate':
                return {'ok': False, 'why': '접시 at=center 놓기는 전체 보기 방식에서 아직 안 함 (at=tip 으로)'}
            tr = vr.table_place((req.get('id') or 'place') + '_place', req['side'], float(req['x']), float(req['y']), gq,
                                float(req.get('z_top', 0.162)), speed=float(req.get('speed', 0.5)), obj=req.get('object', 'cup'))
            self.mark(tr, 'place', req.get('id'))
            r = self.arm_send(tr, 120)
            return {'ok': bool(r.get('ok', True)), 'placed': tr['place'], 'place_s': r.get('total_s'), 'grip_after': (self.arm or {}).get('g'), 'path': 'overview'}
        tr = vr.place((req.get('id') or 'place') + '_place', req['side'], float(req['x']), float(req['y']), float(req.get('z_top', 0.162)),
                      req.get('preset', 'plate_1'), float(req.get('radius', 0.07)), req.get('at', 'center'), float(req.get('speed', 0.5)))
        self.mark(tr, 'place', req.get('id'))
        r = self.arm_send(tr, 80)
        return {'ok': True, 'placed': tr['place'], 'place_s': r.get('total_s'), 'grip_after': (self.arm or {}).get('g')}

    def save_teach(self, obj, src, req, tg):
        tp = self.teach_path(req.get('preset', obj), src)
        t = {'target': {'x': tg['x'], 'y': tg['y']}, 'dx_ok': float(req['dx_ok']), 'dj1_ok': float(req.get('dj1_ok', 0.0)),
             'u_at_teach': req.get('u', [0, 0]), 'J': DEFAULT_J, 'src': src, 'xref': req.get('xref', 'x1'), 'yref': req.get('yref', 'yc'),
             'look_dq3': float(req.get('look_dq3', 0.0)), 'open_g': float(req.get('open_g', 0.55)), 'fixed': bool(req.get('fixed', False)),
             'grasp': req.get('grasp', 'top'), 'side_h': float(req.get('side_h', 0.07)),
             'note': '기준 = 이 화면일 때 잡기 dx 는 dx_ok, joint1 보정은 dj1_ok (그 사진을 찍은 high 자세가 u_at_teach). %s' % time.strftime('%F %T')}
        if os.path.exists(tp):
            t['J'] = json.load(open(tp)).get('J', DEFAULT_J)
        if req.get('J'):
            t['J'] = req['J']
        json.dump(t, open(tp, 'w'), indent=1, ensure_ascii=False)
        return {'ok': True, 'taught': tp, 'target': t['target']}

    # ---- 녹화 시작 자세로 가기 (11/21 팀장·정후 통화: IK 로 물체 바로 위까지 자동, 거기서부터 사람이 리더 팔로 집는 부분만 녹화)
    BOARD_Z_FIXED = -0.145 + 0.16       # 식기함 판 높이 (base_link m). object_markers.surface_z 가 있으면 그것 (가르친 쥐기 자세에서 잰 값)
    BOARD_Z_TOL = 0.03                  # 깊이로 잰 board_z 가 고정값과 이만큼 넘게 다르면 믿지 않고 고정값을 쓴다

    def board_z(self, req):
        """(판 높이, 출처, 경고). 깊이로 잰 req['board_z'] 가 고정값 ±3 cm 안이면 그것, 아니면 고정값."""
        fixed = float(getattr(getattr(self, 'markers', None), 'surface_z', None) or self.BOARD_Z_FIXED)
        bz = req.get('board_z')
        if bz is None:
            return fixed, 'fixed', None
        bz = float(bz)
        if abs(bz - fixed) > self.BOARD_Z_TOL:
            return fixed, 'fixed', '깊이 board_z %.3f 가 고정값 %.3f 와 %.0f cm 넘게 달라 고정값을 씀 (확인 필요)' % (bz, fixed, self.BOARD_Z_TOL * 100)
        return bz, 'depth', None

    def others_in_view(self, q, tid, bz, margin=20):
        """시작 자세 q 의 손목 화면 (640×480, 가장자리 margin px 안쪽까지) 에 들어오는 다른 식기 id 목록. 손-눈 보정·카메라 보정이 없으면 None."""
        he = self.hand_eye()
        self.und([[0.0, 0.0]])
        m = getattr(self, 'markers', None)
        if he is None or not self._CAL or m is None:
            return None
        out = []
        with m.lock:
            tracks = {k: dict(v) for k, v in m.tracks.items()}
        for k, t in tracks.items():
            if k == tid or t.get('state') != 'seen' or t.get('where') != 'holder':
                continue
            b = m.to_base(t['frame'], *t['odom'][:3])
            if b is None:
                continue
            try:
                u, v = self.cam_project(he, q, [b[0], b[1], bz])
            except (ZeroDivisionError, ValueError, FloatingPointError):
                continue
            if -margin <= u <= 640 + margin and -margin <= v <= 480 + margin:
                out.append(k)
        return out

    def approach(self, req):
        """표준 접근 자세로 가서 멈춘다 (11/22 정후: 603c4b7 을 approach_pose 정의로 맞춤, 계산은 approach_plan.py).
        {"cmd": "approach", "object_id": "paper_cup#1", "board_z": 선택(깊이, base_link m), "hold_s": 3, "dry": false,
         "only_target": true (11/23: 안 주면 젓가락·숟가락은 false, 나머지는 true), "speed": 0.5, "open_g": 0.60 (11/23: 0.55 는 쥠 점검에 걸려 0.60, 이미 더 열려 있으면 그 값 유지),
         선택(표준과 다르게 할 때만, 경고가 남음): "h0": 0.09 (11/23: 안 주면 젓가락·숟가락은 0.18, 나머지는 0.09), "pitch": 1.0, "yaw": null, "grasp_z": null, "grasp_offset_rt": [앞, 왼] m}
        ① 물체 자리: 기본은 scan 목록에 저장된 자리 그대로 (11/23 정후: 다시 찍지 않고 접은 자세에서 접근 자세까지 한 번에 감).
           "relocate": true 면 예전처럼 전체 보기 사진에서 다시 찾는다 (locate_seen: 6 cm 안, 옆 물체 8 cm 거부). dry 는 항상 저장된 자리.
        ② 쥘 자리: 물체 가운데 (+ 물체별 오프셋) 손끝 x, y, 쥐는 높이 z (컵 = 판 + 컵 높이 − 1.8 cm, 납작한 것 = 판 + 1~2 cm)
        ③ 표준 접근 자세: 쥘 자리 바로 위 h0 0.09 m, 숙임 1.0 rad, q5 0, elbow-up (approach_pose.approach_q = 시범 자르기와 같은 정의).
           안 닿으면 숙임을 바꾸지 않고 need_move (옆면 따라 앞뒤 이동량) 를 돌려준다. 가르친 쥐기 자세를 쓰지 않으므로 접시·수저도 된다.
        ④ 데몬 traj: 전체 보기 → 접근 자세 6 cm 위 대기점 (그리퍼 0.55 로 열며) → 수직으로 접근 자세 → hold (최대 10 s, chain).
           가는 길에 손끝이 접근 자세보다 2 cm 넘게 낮아지면 거부. 다른 식기가 그 자세의 손목 화면에 들어오면 거부 (only_target, 손-눈 보정 필요).
           hold 안에 넘겨받지 않으면 데몬이 스스로 접는다.
        결과 meta 는 에피소드 메타 (모방학습 녹화·ACT 시작) 로 그대로 남긴다."""
        import omx_ik
        import visual_req as vr
        import approach_plan as APL
        import approach_pose as AP
        rid, tid = req.get('id') or 'appr', req.get('object_id')
        if not tid:
            return {'ok': False, 'why': 'object_id 가 필요 (scan 결과의 id, 예 paper_cup#1)'}
        target = self.target_of(tid)
        if 'why' in target:
            return dict(target, ok=False)
        obj, dry = target['obj'], bool(req.get('dry'))
        open_g, sp = float(req.get('open_g', 0.60)), float(req.get('speed', 0.5))   # 11/23: 0.55 → 0.60 (쥠 점검 0.2<g<0.55 에 걸리지 않게 완전히 연다)
        # 11/23 정후: 그리퍼가 이미 open_g 보다 열려 있으면 그 값을 그대로 둔다. 데몬은 목표가 현재보다 0.02 넘게 작으면 '닫는 중' 으로 보고
        # (arm_traj.plan: closing = g < g_cur - 0.02) 쥠 상태(maybe_holding)로 기록해 접지 않는다 (0.595 → 0.55 = 닫기, 가짜 팔로 재현). 열려 있는데 닫지 않는다.
        g_cur = (self.arm or {}).get('g')
        if g_cur is not None and float(g_cur) > open_g:
            open_g = round(float(g_cur), 4)
        hold_s = max(0.0, min(10.0, float(req.get('hold_s', 3.0))))     # 11/23: 기다릴 이유가 없어 10 → 3 s (뻗은 채 오래 두면 ID12 과부하)
        off = req.get('grasp_offset_rt')
        kw = {'h0': None if req.get('h0') is None else float(req['h0']), 'pitch': float(req.get('pitch', AP.PITCH0)),
              'yaw': None if req.get('yaw') is None else float(req['yaw']),
              'grasp_z': None if req.get('grasp_z') is None else float(req['grasp_z']),
              'offset_rt': None if off is None else (float(off[0]), float(off[1]))}
        bz, bz_src, bz_warn = self.board_z(req)
        warnings = [bz_warn] if bz_warn else []
        relocate = bool(req.get('relocate', False))      # 11/23: 기본은 scan 목록의 저장된 자리를 그대로 씀 (다시 찍어 찾으려면 relocate=true)
        merged_go = None
        if 'h' in req:
            warnings.append('h 는 더 안 씀 (11/22: 판 위 h 대신 쥐는 높이 위 h0 = %.2f m)' % (kw['h0'] if kw['h0'] is not None else APL.h0_of(obj)))
        ov = json.load(open(os.path.join(TEACH_DIR, 'overview_ref.json')))
        ovq = [round(float(v), 4) for v in ov['q']]
        # 팔을 움직이기 전에 저장된 자리로 먼저 계산해 본다: 안 닿으면 전체 보기로 뻗지 않고 바로 need_move (어깨 ID12 부담 줄임)
        p0 = APL.plan(obj, target['xy'], bz, q_from=ovq, **kw)
        if not p0['ok']:
            return dict({'ok': False, 'why': p0['why'] + ' (저장된 자리 기준, 팔 안 움직임)', 'where': 'stored'},
                        **({'need_move': p0['need_move']} if 'need_move' in p0 else {}))
        st = self.arm or {}
        al = st.get('alarm') or {}
        if dry:
            seen_xy, info, p = list(target['xy']), {'how': 'stored'}, p0
        else:
            if al.get('state') == 'alarm':        # 55 °C·하드웨어 오류: 데몬도 거부하지만 전체 보기로 가기 전에 먼저 멈춘다
                return {'ok': False, 'why': '팔 경보: %s' % ' / '.join(al.get('reasons') or [])}
            warnings += list(al.get('warnings') or [])
            if al.get('state') == 'unknown':
                warnings.append('모터 온도 값이 안 옴 (alarm unknown) → ID12 온도를 따로 확인')
            self.feature(obj, np.zeros((480, 640, 3), np.uint8), 'yolo')
            # 11/23: scan 의 hold 창 (chain_open) 이 열려 있으면 바쁨이어도 이어 받는다 (scan → 접지 않고 접근, scan 의 approach 옵션)
            self.arm_wait(lambda s_: (not s_.get('busy') or bool(s_.get('chain_open'))) and not s_.get('locked'), 10, '팔이 바쁨/잠김')
            g_now = (self.arm or {}).get('g')
            if g_now is not None and 0.2 < float(g_now) < 0.55:
                return {'ok': False, 'why': '그리퍼 %.2f: 무언가 쥐고 있음 → 먼저 놓기' % float(g_now)}
            # 11/23 정후: 접근 전 점검 — 직전에 접기가 실패했거나 (쥔 채라 접지 않음 등) 팔이 접힌 자세도 전체 보기 자세도 아니면 뻗지 않는다.
            # 접기 실패를 넘기고 접근해 ID12 과부하가 났던 일 (11/23 18:38) 을 막는다.
            lr = (self.arm or {}).get('last_result') or {}
            lf = lr.get('fold')
            if isinstance(lf, dict) and lf.get('done') is False and not lf.get('chained'):
                return {'ok': False, 'why': '직전 접기 실패 (%s) → 팔이 뻗은 채일 수 있어 접근 안 함 (먼저 접기, 데몬 재시작)' % (lf.get('why') or '이유 없음')}
            fq = vr._cfg()[1]
            qn = list((self.arm or {}).get('q') or [])
            if qn and max(abs(a - b) for a, b in zip(qn, fq)) > 0.25 and max(abs(a - b) for a, b in zip(qn, ovq)) > 0.12:
                return {'ok': False, 'why': '팔이 접힌 자세도 전체 보기 자세도 아님 → 먼저 접기 (지금 q %s)' % [round(float(v), 2) for v in qn]}
            if not relocate:
                # 11/23 정후: scan 직후라 사진을 다시 찍어 찾을 필요가 없다. 저장된 자리로 바로 계산하고, 팔은 전체 보기에서 멈추지 않고
                # 접은 자세 → 전체 보기 → 대기점 → 접근 자세를 궤적 하나로 한 번에 간다 (아래 tr 에서 이어 붙임).
                seen_xy, info, p = list(target['xy']), {'how': 'stored'}, p0
                if max(abs(x - y) for x, y in zip(self.arm['q'], ovq)) > 0.08:
                    merged_go = vr.overview_go('%s_go_%s' % (rid, time.strftime('%H%M%S')), ov['q'], list(self.arm['q']), speed=sp)
            else:
                if max(abs(x - y) for x, y in zip(self.arm['q'], ovq)) > 0.08:
                    go = vr.overview_go('%s_go_%s' % (rid, time.strftime('%H%M%S')), ov['q'], list(self.arm['q']), speed=sp)
                    self.traj_pub.publish(String(data=json.dumps(go)))
                    ovq = go['waypoints'][-1]['q']
                    self.arm_wait(lambda s_: s_.get('ros_run_id') == go['id'] and max(abs(x - y) for x, y in zip(s_['q'], ovq)) < 0.2, 60, '전체 보기 자세 도착', rid=go['id'])
                w, info = self.locate_seen(target, obj, rid, 0)
                if w is None:
                    return {'ok': False, 'why': info.get('why'), 'locate': info}
                seen_xy = [float(w[0]), float(w[1])]
                p = APL.plan(obj, seen_xy, bz, q_from=list(self.arm['q']), **kw)
                if not p['ok']:
                    return dict({'ok': False, 'why': p['why'], 'locate': info}, **({'need_move': p['need_move']} if 'need_move' in p else {}))
        warnings += p['warnings']
        sq, pre = p['start_q'], p['pre_q']
        others = self.others_in_view(sq, tid, bz)
        if others is None:
            warnings.append('손-눈·카메라 보정이 없어 다른 물체가 화면에 들어오는지 확인 못 함')
        elif others and req.get('only_target', obj not in APL.NO_OTHERS_CHECK):
            return {'ok': False, 'why': '접근 자세 손목 화면에 다른 식기 %s 가 들어옴 → 멈춤 (only_target=false 로 무시 가능)' % others, 'start_q': sq}
        elif others:
            # 11/23: 젓가락·숟가락은 점검을 끄고 (컵 안 이웃이 늘 보임, 옛 id 가 섞임) 보이는 것만 경고로 남긴다
            warnings.append('다른 식기 %s 가 접근 자세 화면에 들어오지만 점검을 끔 (only_target=false: 요청에서 껐거나 %s 의 기본값)' % (others, obj))
        tip = p['tip_start_xyz']
        jx, jy = omx_ik.J1[0], omx_ik.J1_Y
        a = math.atan2(tip[1] - jy, tip[0] - jx)
        rel = (seen_xy[0] - tip[0], seen_xy[1] - tip[1])
        trk = self.markers.find(tid) or {}
        meta = {'t': round(time.time(), 3), 'id': rid, 'object_id': tid, 'kind': obj, 'start_q': sq, 'pre_q': pre, 'start_g': open_g,
                'approach': {'def': 'approach_pose', 'h0': p['h0'], 'pitch': p['pitch'], 'yaw': kw['yaw'], 'pre_up': APL.PRE_UP},
                'grasp_xyz': p['grasp_xyz'], 'r_from_joint1': p['r_from_joint1'], 'path_min_z': p.get('path_min_z'),
                'board_z': round(bz, 4), 'board_z_src': bz_src,
                'tip_start_xyz': tip, 'obj_base_xy': [round(v, 4) for v in seen_xy],
                'obj_rel_tip_xy': [round(v, 4) for v in rel],
                # 팔 축 기준 (앞 = 손끝이 뻗은 방향, 왼 = 그 왼쪽): joint1 값이 달라도 같은 기준으로 비교하려고
                'obj_rel_tip_rt': [round(rel[0] * math.cos(a) + rel[1] * math.sin(a), 4), round(-rel[0] * math.sin(a) + rel[1] * math.cos(a), 4)],
                'joint1': sq[0], 'obj_odom': trk.get('odom'), 'others_in_view': others, 'locate': info, 'dry': dry}
        if dry:
            return {'ok': True, 'dry': True, 'start_q': sq, 'pre_q': pre, 'meta': meta, 'warnings': warnings}
        tr = vr.approach_go('%s_s' % rid, ovq, sq, pre_q=pre, open_g=open_g, hold_s=hold_s, speed=sp, obj=obj)
        if merged_go is not None:        # 접은 자세 → 전체 보기까지의 길을 앞에 붙여 팔이 한 번에 움직이게 (사진을 다시 찍지 않는 대신)
            tr['waypoints'] = merged_go['waypoints'] + tr['waypoints']
            tr['timeout_s'] = max(float(tr.get('timeout_s', 90)), float(merged_go.get('timeout_s', 90))) + 60
        self.send_chained(tr)
        self.arm_wait(lambda s_: s_.get('ros_run_id') == tr['id'] and max(abs(x - y) for x, y in zip(s_['q'], sq)) < 0.12, 60, '접근 자세 도착', rid=tr['id'])
        # 11/23 정후: '도착' 판정은 목표의 0.12 rad 안이라 아직 움직이는 중일 수 있다 (실물: 컵 접근에서 손끝이 목표보다 2.5~2.9 cm 낮게 기록됨).
        # 팔이 멈출 때까지 (0.2 s 사이 관절 변화가 0.004 rad 아래) 기다린 뒤 사진을 찍고 도착 자세를 기록한다. hold 안에서만 기다림.
        t_settle = time.time() + max(0.4, min(1.8, hold_s - 0.8))
        prev_q, settled = list(self.arm['q']), False
        while time.time() < t_settle:
            time.sleep(0.2)
            cur_q = list(self.arm['q'])
            if max(abs(a - b) for a, b in zip(cur_q, prev_q)) < 0.004:
                settled = True
                break
            prev_q = cur_q
        meta['settled'] = settled
        meta['q_arrived'] = [round(float(v), 4) for v in self.arm['q']]
        meta['g_arrived'] = self.arm.get('g')
        meta['tip_arrived_xyz'] = [round(v, 4) for v in omx_ik.fk(meta['q_arrived'][:5])]
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is not None:
            self.save('%s_start.jpg' % rid, img)
            meta['start_photo'] = '%s_start.jpg' % rid
        os.makedirs(os.path.join(OUT_DIR, 'approach'), exist_ok=True)
        mp = os.path.join(OUT_DIR, 'approach', '%s.json' % rid)
        with open(mp, 'w') as f:
            json.dump(meta, f, ensure_ascii=False, indent=1)
        self.last_approach = dict(meta, path=mp)
        self.emit(rid, 'at_start', traj=tr['id'], hold_s=hold_s)
        return {'ok': True, 'at_start': True, 'start_q': sq, 'traj': tr['id'], 'hold_s': hold_s, 'meta_path': mp, 'meta': meta,
                'warnings': warnings, 'note': 'hold_s 안에 넘겨받지 않으면 데몬이 스스로 접음'}

    def grip_check(self, req):
        """그리퍼 점검 (11/21 정후: 오른쪽이 덜걱거림). 팔은 접은 자세 그대로, 그리퍼만 열기·닫기 cycles(3) 번.
        {"cmd": "grip_check", "cycles": 3, "wiggle_s": 5, "open_g": 0.60, "close_g": -0.14}
        기록: 단계마다 끝 위치·명령과의 차이·멈춰 있을 때 흔들림, 전류 (드라이버가 Present Current 를 낼 때만), 흔들기 창의 위치 변화 (유격).
        흔들기 창(wiggle) 동안 사람이 오른쪽 손가락을 살짝 흔든다. 결과는 OUT_DIR/grip_check/<id>.json, 표본은 .csv."""
        import visual_req as vr
        from sensor_msgs.msg import JointState
        rid = req.get('id') or 'gchk'
        st = self.arm or {}
        if st.get('busy') or st.get('locked'):
            return {'ok': False, 'why': '팔이 바쁨/잠김'}
        if (st.get('alarm') or {}).get('state') == 'alarm':
            return {'ok': False, 'why': '팔 경보: %s' % ' / '.join(st['alarm'].get('reasons') or [])}
        fq = vr._cfg()[1]
        if not st.get('q') or max(abs(a - b) for a, b in zip(st['q'], fq)) > 0.15:
            return {'ok': False, 'why': '팔이 접은 자세가 아님 → 먼저 접기 (그리퍼만 움직이는 점검이라 접은 자세에서만)'}
        g_now = st.get('g')
        if g_now is not None and 0.2 < float(g_now) < 0.55:
            return {'ok': False, 'why': '그리퍼 %.2f: 무언가 쥐고 있음 → 먼저 빼기' % float(g_now)}
        open_g, close_g = float(req.get('open_g', 0.60)), float(req.get('close_g', -0.14))
        samples, js_lock = [], threading.Lock()

        def cur():
            o = ((self.arm or {}).get('alarm') or {}).get('other') or {}
            for k in ('dxl16', 'gripper_joint_1'):
                if k in o and 'Present Current' in o[k]:
                    return o[k]['Present Current']
            return None

        def on_js(m):
            if 'gripper_joint_1' in m.name:
                with js_lock:
                    samples.append((time.time(), float(m.position[m.name.index('gripper_joint_1')]), cur(), 'js'))
        sub = self.create_subscription(JointState, '/joint_states', on_js, 50)
        tr = vr.grip_check('%s_g' % rid, int(req.get('cycles', 3)), open_g, close_g, float(req.get('still_s', 1.5)), float(req.get('wiggle_s', 5.0)))
        self.traj_pub.publish(String(data=json.dumps(tr)))
        t0 = time.time()
        try:
            while time.time() - t0 < float(tr['timeout_s']):
                if tr['id'] in self.results and not (self.arm or {}).get('busy'):
                    break
                with js_lock:
                    if not samples or samples[-1][3] != 'js' or time.time() - samples[-1][0] > 0.3:   # /joint_states 가 안 오면 status (5 Hz) 로
                        g = (self.arm or {}).get('g')
                        if g is not None:
                            samples.append((time.time(), float(g), cur(), 'status'))
                time.sleep(0.2)
        finally:
            self.destroy_subscription(sub)
        res = self.results.get(tr['id']) or {}
        ev = [e for e in self.arm_events.get(tr['id'], []) if e.get('phase') == 'step_start']
        # 데몬 tag 는 '웨이포인트 3 (close0)' 꼴 → 괄호 안 이름만
        edges = [(e['t'], (e.get('tag') or '').rsplit('(', 1)[-1].rstrip(')')) for e in ev] + [(time.time(), 'end')]
        phases = {}
        for (ta, tag), (tb, _) in zip(edges, edges[1:]):
            xs = [s for s in samples if ta <= s[0] < tb]
            if not xs:
                continue
            ps = [s[1] for s in xs]; cs = [s[2] for s in xs if s[2] is not None]
            tail = [s[1] for s in xs if s[0] >= tb - 0.5] or ps[-1:]
            phases[tag] = {'n': len(xs), 'end_pos': round(sum(tail) / len(tail), 4), 'range': round(max(ps) - min(ps), 4),
                           'cur_mean': round(sum(cs) / len(cs), 1) if cs else None, 'cur_max': max(cs, key=abs) if cs else None}
        n = int(req.get('cycles', 3))

        def col(pre, key):
            return [phases[pre + str(k)][key] for k in range(n) if pre + str(k) in phases]
        opens, closes = col('open_still', 'end_pos'), col('close_still', 'end_pos')
        summ = {'open_end': opens, 'close_end': closes,
                'open_err': [round(v - open_g, 4) for v in opens], 'close_err': [round(v - close_g, 4) for v in closes],
                'open_spread': round(max(opens) - min(opens), 4) if opens else None,
                'close_spread': round(max(closes) - min(closes), 4) if closes else None,
                'still_jitter_max': max(col('open_still', 'range') + col('close_still', 'range') or [None]),
                'wiggle_range': col('wiggle', 'range'), 'close_cur_mean': col('close_still', 'cur_mean'),
                'current_known': any(s[2] is not None for s in samples), 'src': sorted({s[3] for s in samples})}
        summ['read'] = ('흔들기 창 위치 변화 %s rad: 0.02 넘게 변하면 모터·기어 쪽 유격, 손가락이 눈에 띄게 흔들렸는데 거의 안 변하면 링크·나사 쪽 유격 (나사 조이기)'
                        % summ['wiggle_range'])
        os.makedirs(os.path.join(OUT_DIR, 'grip_check'), exist_ok=True)
        base = os.path.join(OUT_DIR, 'grip_check', '%s_%s' % (rid, time.strftime('%m%d_%H%M%S')))
        with open(base + '.csv', 'w') as f:
            f.write('t,g,current,src\n')
            for s in samples:
                f.write('%.3f,%.4f,%s,%s\n' % (s[0], s[1], '' if s[2] is None else s[2], s[3]))
        out = {'ok': bool(res.get('ok')), 'summary': summ, 'phases': phases, 'traj_result': {k: res.get(k) for k in ('ok', 'code', 'why', 'fail')},
               'files': [base + '.json', base + '.csv']}
        with open(base + '.json', 'w') as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
        return out

    def run(self, req, t0):
        cmd, obj, src = req.get('cmd', 'look'), req.get('object', 'plate'), req.get('src', 'yolo')
        if req.get('object_id') and getattr(self, 'markers', None) is not None:
            t = self.markers.find(req['object_id'])
            obj = req['object'] = (t or {}).get('obj', 'cup')
            self.last = dict(self.last, object=obj)
        if obj not in MODELS:
            return {'ok': False, 'why': '모르는 물체 %r (%s)' % (obj, ', '.join(MODELS))}
        if cmd == 'get':
            return self.get(req)
        if cmd == 'approach':
            return self.approach(req)
        if cmd == 'grip_check':
            return self.grip_check(req)
        if cmd == 'held_check':   # 12/04: ACT 실행기가 쥐고 든 뒤 부른다. 접시는 그리퍼 값으로 쥠을 모르므로 손목 사진으로 본다
            if obj not in CAM_HELD_MIN_AREA:
                return {'ok': True, 'held': None, 'why': '%s 는 카메라 쥠 확인 기준이 없음' % obj}
            return dict(self.held_by_camera(obj, req.get('id') or 'heldchk', 0), ok=True)
        if cmd == 'pick':
            return self.pick(req, t0)
        if cmd == 'place':
            return self.place(req)
        if cmd == 'calib':
            return self.calib(req)
        if cmd == 'taught_pick':
            return self.taught_pick(req)
        if cmd == 'taught_set':
            return self.taught_set(req)
        if cmd == 'overview_pick':
            return self.overview_pick(req)
        if cmd == 'overview_place':
            return self.overview_place(req)
        if cmd == 'scan':
            return self.scan(req)
        if cmd == 'measure':
            return self.measure(req)
        if cmd == 'clip':     # 최근 last_s 초(기본 30) 손목 영상을 GIF 로 (11/19)
            p = self.save_clip(req.get('id') or 'clip_%s' % time.strftime('%H%M%S'), last_s=float(req.get('last_s', 30)), step=int(req.get('step', 1)))
            return {'ok': p is not None, 'clip': p, 'why': '' if p else '담긴 영상 없음'}
        if cmd == 'snap':     # 손목 사진 한 장 그대로 (상자 안 그림) → 파일 + /ts/arm/wrist_photo. ACT 정책 실행기가 쓴다 (11/19)
            with self.lock:
                img = None if self.frame is None else self.frame.copy()
                ft = getattr(self, 'frame_t', 0.0)
            if img is None:
                return {'ok': False, 'why': '사진 없음'}
            self.save('%s.jpg' % (req.get('id') or 'snap'), img)
            return {'ok': True, 'frame_t': ft, 'q': (self.arm or {}).get('q'), 'g': (self.arm or {}).get('g')}
        if cmd == 'taught_calib':
            return self.taught_calib(req)
        if cmd == 'grasp':
            return self.grasp(req)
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
        cv2.imwrite(os.path.join(OUT_DIR, 'last.jpg'), im); self.save('%s.jpg' % (req.get('id') or 'last'), im)
        out = {'ok': f is not None, 'feature': f, 'boxes': boxes[:5], 'moved': moved, 'infer_ms': infer_ms, 'src': src}
        if req.get('both'):                     # 같은 사진에서 다른 방법의 특징도 (blob 으로 맞춘 자리에서 YOLO 기준을 기록할 때)
            out['feature_other'] = self.feature(obj, img, 'blob' if src == 'yolo' else 'yolo')[0]
        if f is None:
            out['why'] = '%s 를 못 찾음 (신뢰도 %.2f 이상 없음)' % (obj, CONF_OBJ.get(obj, CONF_MIN))
            return out
        if cmd == 'detect':
            return out
        tp = self.teach_path(req.get('preset', obj), src)
        if cmd == 'teach':
            return dict(out, **self.save_teach(obj, src, req, f))
        if not os.path.exists(tp):
            return dict(out, ok=False, why='기준 파일 없음: %s (먼저 teach)' % tp)
        t = json.load(open(tp)); key = obj + ':' + src
        if src == 'yolo':     # 상자가 화면 밖으로 잘리면 가운데가 반만 움직인다 → 기준 파일이 정한 안 잘린 변을 쓴다 (11/18 접시: 위가 잘림 → 아래 변 y2)
            f = self.refs(f, t); out['feature'] = f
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
