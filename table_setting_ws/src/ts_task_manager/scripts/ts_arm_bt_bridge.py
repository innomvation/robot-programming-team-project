#!/usr/bin/env python3
"""BT ↔ 진짜 팔 다리 (11/26 리드 결정). BT 가 부르는 팔 인터페이스를 진짜 팔 쪽 JSON 약속으로 바꿔 준다.
흉내 서버 (mock_servers.py) 와 같은 이름·타입을 띄우므로 둘을 같이 켜면 안 된다 (run_bt_limo.sh 가 하나만 켠다).

BT 쪽 (bt_nodes.py names, mock_servers.py 와 같은 타입):
  액션  /ts/find_object (FindObject), /ts/pick_object (PickObject), /ts/place_object (PlaceObject)
  서비스 /ts/fold_arm, /ts/carry_arm (std_srvs/Trigger), /ts/check_setting (CheckSetting), /ts/relocalize (Trigger)
  /ts/park_along_side 는 띄우지 않는다: 트리가 Nav2 도킹 (Dock) 으로 바뀌어 아무 XML 도 Park 를 안 쓴다 (11/25).
팔 쪽 (하민 arm_daemon.py · wrist_vision_node.py, feature/arm-scan-side·arm-phase-lean 의 약속, 실행기 demo_runner.py 가 쓰던 것):
  /ts/arm/vision_req (String JSON) → 손목 노드: scan {objects, side, board_bearing_deg} · get {object_id|object, mode: carry, side}
                                     · place {object, preset, side, x, y (base_link m), z_top, at, yaw, board_bearing_deg}
  /ts/arm/vision (결과, id 로 짝, ok=None 이면 working) · /ts/arm/vision_events (queued·refused·held·grasped·released·clear)
  /ts/arm/objects (scan 뒤 식기 목록, xyz = odom) · /ts/arm/traj (팔 데몬 궤적, 접기에 씀) · /ts/arm/stop (Empty)
  /ts/arm/status (busy, locked, lock_reasons, enabled, alarm.state, q, g, grip_goal, last_result, ros_run_id)
안전 (실행기 arm_wait_idle·arm_drive_check·arm_holding 을 옮김):
  - 명령 전에 팔이 쉬는지 본다 (busy·손목 working 이면 idle_wait_s 까지 기다림). 경보·잠김·꺼짐·상태 안 옴이면 보내지 않고 이유와 함께 실패.
  - 팔 명령은 한 번에 하나 (찾기·집기·놓기·접기 모두 같은 잠금). 다른 것이 진행 중이면 goal 을 거절한다.
  - 진행 중 경보 (alarm.state 멈춤) 나 꺼짐이 오면 /ts/arm/stop 을 보내고 멈출 때까지 본 뒤 ERR_ARM_ALARM 으로 끝낸다.
  - 쥠 판정: 손목 결과 held > 다리 기억 (집기 성공 ~ 놓기 성공) > status grip_goal·last_result·g (실행기 arm_holding).
팔 끔 (ARM_OFF=1, 실행기 --no-arm): /ts/arm/* 퍼블리셔를 만들지도 않는다. 찾기·집기·놓기는 실패, 접기는 "팔 끔" 성공 (BT 도 팔 끔이면 부르지 않음).
기록: 팔에 보내는 것은 "ARM> ..." 줄, 받은 결과는 "ARM< ..." 줄로 남긴다 (시험이 이 줄을 본다).
"""
import itertools
import json
import math
import os
import threading
import time

import urllib.request
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from ts_interfaces.action import FindObject, PickObject, PlaceObject
from ts_interfaces.srv import CheckSetting

HERE = os.path.dirname(os.path.realpath(__file__))
DEFAULTS = {
    'ik_place_objects': [],          # 12/03: 이 물건은 우리 IK 놓기 (ACT 실행기 /place) 로 놓는다. 빈 목록 = 예전 손목 노드 place
    'ik_place_timeout_s': 200.0,
    'idle_wait_s': 20.0, 'status_wait_s': 10.0, 'status_fresh_s': 2.0, 'scan_timeout_s': 40.0, 'get_timeout_s': 120.0,
    'place_timeout_s': 90.0, 'stop_wait_s': 15.0, 'objects_wait_s': 3.0, 'holder_side': 'left', 'table_side': 'left',
    'z_top': 0.162, 'place_at': 'tip',
    'presets': {'plate': 'plate_1', 'cup': 'cup_1', 'spoon': 'spoon_1', 'chopsticks': 'chopsticks_1'},
    'arm_kind': {'cup': 'paper_cup', 'plate': 'plate', 'spoon': 'spoon', 'chopsticks': 'chopsticks'},
    'grip_open': 0.0184, 'grip_open_tol': 0.01, 'fold_min_t': 6.0,
    'drive_safe_poses': {'fold': {'label': '접기', 'q': [0.0, -0.798, 0.983, 0.939, 0.0], 'tol': [0.2, 0.15, 0.15, 0.35, 0.3]}},
    'relearn_service': '/ts/furniture/relearn', 'relearn_wait_s': 2.0, 'relearn_timeout_s': 18.0,
    'grip_close_g': 0.02, 'grip_close_ramp_s': 1.5, 'grip_half_open': [0.2, 0.55],
    'odom_topic': '/odometry/filtered', 'map_to_odom_topic': '/ts/localizer/map_to_odom',
    'furniture_topic': '/ts/localizer/furniture_list',
    'arm_off': False,
}
OK_ALARM = (None, 'ok', 'warn', 'unknown')       # 실행기 arm_drive_check: ok·warn 통과, unknown 은 통과하되 로그


def load_cfg():
    c = json.loads(json.dumps(DEFAULTS))
    p = os.environ.get('TS_ARM_BRIDGE_FILE') or os.path.join(HERE, '..', 'config', 'arm_bridge.yaml')
    if os.path.exists(p):
        with open(p) as f:
            c.update(yaml.safe_load(f) or {})
    if os.environ.get('TS_ARM_BRIDGE_CFG'):
        c.update(json.loads(os.environ['TS_ARM_BRIDGE_CFG']))
    if any(os.environ.get(k, '0') not in ('', '0', 'false') for k in ('ARM_OFF', 'TS_ARM_OFF')):
        c['arm_off'] = True
    return c


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class Stopped(Exception):
    """팔 명령이 끝나기 전에 멈춤 (취소·경보·시간 초과). kind = canceled | alarm | timeout | refused | ready"""

    def __init__(self, kind, why):
        super().__init__(why)
        self.kind, self.why = kind, why


class Bridge(Node):
    def __init__(self, cfg):
        super().__init__('ts_arm_bt_bridge')
        self.c = cfg
        self.off = bool(cfg['arm_off'])
        self.cb = ReentrantCallbackGroup()
        self.d = {'status': None, 'vision': None, 'objects': None, 'odom': None, 'm2o': None, 'furn': None}
        self.events = {}                      # 요청 id → 손목 순간 알림 목록
        self.lock = threading.Lock()
        self.active = None                    # 지금 팔을 쓰는 일 (이름). 팔 명령은 한 번에 하나
        self.held = None                      # 다리가 아는 쥔 물건 (집기 성공 ~ 놓기 성공)
        self.chosen = {}                      # 물건 → 찾기로 고른 물체 id (집기 get object_id 에 씀)
        self.placed = {}                      # 자리 → 놓은 물건 (완료 확인용 기억)
        self.task_results, self.task_running = {}, set()
        self.ids = itertools.count(1)
        js = lambda k: (lambda m: self._js(k, m))  # noqa: E731
        self.create_subscription(String, '/ts/arm/status', js('status'), 10, callback_group=self.cb)
        self.create_subscription(String, '/ts/arm/vision', js('vision'), 10, callback_group=self.cb)
        self.create_subscription(String, '/ts/arm/objects', js('objects'), 10, callback_group=self.cb)
        self.create_subscription(String, '/ts/arm/vision_events', self._on_event, 50, callback_group=self.cb)
        self.arm_closes = []                  # 팔 데몬 단계 알림 중 그리퍼 닫기 (traj id). get 동안 닫기가 실제로 있었나 보려고
        self.create_subscription(String, '/ts/arm/events', self._on_arm_event, 50, callback_group=self.cb)
        self.t_pose = {'odom': None, 'm2o': None}      # 받은 시각 (기록용: 물체 map 자리를 어느 자세로 바꿨나)

        def on_odom(m):
            if not self.pose_active:
                return
            self.d['odom'] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
            self.t_pose['odom'] = time.time()

        def on_m2o(m):
            if not self.pose_active:
                return
            self.d['m2o'] = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
            self.t_pose['m2o'] = time.time()
        # 12/15 리드: 대기 (/ts/phase = idle) 이고 일이 없으면 odom·map→odom 구독을 지운다 (대기 중 CPU 17~18 %, py-spy: 시간 대부분이
        # rclpy 가 깨어나 메시지를 보는 곳). 일 (찾기·집기·놓기) 이 오면 pose_on() 이 다시 만들고 새 값을 잠깐 기다린다
        self._pose_cb = (on_odom, on_m2o); self._pose_topics = (cfg['odom_topic'], cfg['map_to_odom_topic']); self.pose_subs = None; self.pose_lock = threading.Lock(); self.n_jobs = 0
        # 12/15 리드: 구독을 지웠다 다시 만들면 실행기가 쓰는 중인 구독을 지워 InvalidHandle 로 다리가 죽음 (오늘 2 번).
        #   구독은 한 번만 만들고 대기 중에는 받은 값만 무시한다 (pose_active)
        self.pose_active = True
        self.pose_subs = (self.create_subscription(Odometry, self._pose_topics[0], on_odom, 20, callback_group=self.cb),
                          self.create_subscription(PoseStamped, self._pose_topics[1], on_m2o, 10, callback_group=self.cb))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/ts/phase', self._on_phase_lean, latched, callback_group=self.cb)
        self.create_subscription(String, cfg['furniture_topic'], js('furn'), latched, callback_group=self.cb)
        # 팔 끔이면 팔 명령 토픽은 만들지도 않는다 (실행기 --no-arm 과 같음)
        self.req_pub = self.traj_pub = self.stop_pub = None
        if not self.off:
            self.req_pub = self.create_publisher(String, '/ts/arm/vision_req', 10)
            self.traj_pub = self.create_publisher(String, '/ts/arm/traj', 10)
            self.stop_pub = self.create_publisher(Empty, '/ts/arm/stop', 10)
            self.run_pub = self.create_publisher(String, '/ts/arm/run', 10)     # 팔 데몬 묶음 (그리퍼 닫기 "G 0.02 1.5")
        self.servers = [
            ActionServer(self, FindObject, '/ts/find_object', execute_callback=self.find, goal_callback=lambda g: self.accept('find', g),
                         cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=self.cb),
            ActionServer(self, PickObject, '/ts/pick_object', execute_callback=lambda h: self.task(h, 'pick', self.pick),
                         goal_callback=lambda g: self.accept('pick', g), cancel_callback=lambda _h: CancelResponse.ACCEPT,
                         callback_group=self.cb),
            ActionServer(self, PlaceObject, '/ts/place_object', execute_callback=lambda h: self.task(h, 'place', self.place),
                         goal_callback=lambda g: self.accept('place', g), cancel_callback=lambda _h: CancelResponse.ACCEPT,
                         callback_group=self.cb),
        ]
        self.create_service(Trigger, '/ts/fold_arm', lambda q, r: self.safe_pose('fold', r), callback_group=self.cb)
        self.create_service(Trigger, '/ts/carry_arm', lambda q, r: self.safe_pose('carry', r), callback_group=self.cb)
        self.create_service(CheckSetting, '/ts/check_setting', self.check, callback_group=self.cb)
        self.create_service(Trigger, '/ts/relocalize', self.relocalize, callback_group=self.cb)
        self.relearn = self.create_client(Trigger, cfg['relearn_service'], callback_group=self.cb)
        # 사람 확인 (BT 잠금 해제와 같은 신호): 쥐고 있던 물건을 사람이 받았다고 보고 기억을 지운다 (park_only 뒤)
        self.create_subscription(String, '/ts/human_ok', self._on_human_ok, 10, callback_group=self.cb)
        # 앱 멈춤: 팔 동작을 바로 멈추고 (/ts/arm/stop), 새 주문 (/ts/order) 이 올 때까지 새 팔 goal 을 거절한다
        self.stop_req = False
        self.create_subscription(Empty, '/ts/demo/stop', self._on_demo_stop, 10, callback_group=self.cb)
        self.create_subscription(String, '/ts/order', self._on_order_reset, 10, callback_group=self.cb)
        # 12/11: /ts/order 한 번을 놓치면 (명령줄 pub --once 가 이 노드와 연결되기 전에 끝남) BT 는 주문을 시작했는데 여기서는 찾기를
        #   '앱 멈춤 뒤 새 주문 전' 으로 계속 거절했다 (15:04 컵 주문). BT 가 새 주문을 받아들였다는 진행 문장 ('주문: …') 으로도 푼다
        self.create_subscription(String, '/ts/status', self._on_bt_status, 10, callback_group=self.cb)

    def _on_bt_status(self, m):
        if self.stop_req and (m.data or '').startswith('주문:'):
            self.stop_req = False
            self.log('BT 가 새 주문을 시작함 (/ts/status) → 앱 멈춤 거절 풂')

    # ------------------------------------------------------------ 받기
    def _js(self, k, m):
        try:
            self.d[k] = (time.time(), json.loads(m.data))
        except ValueError:
            pass

    def _on_demo_stop(self, _m):
        self.stop_req = True
        if self.stop_pub is not None:
            self.stop_arm('앱 멈춤 /ts/demo/stop')

    def _on_order_reset(self, _m):
        """새 주문: 앱 멈춤을 풀고, 12/15 리드: 팔 데몬이 빈손이면 다리의 '쥐고 있음' 기억도 자동으로 지운다."""
        self.stop_req = False
        if self.held:
            a = self.status() or {}
            if a.get('holding') is False:
                self.log(f'새 주문: 다리는 {self.held} 를 쥐었다고 기억하지만 팔 데몬은 빈손 → 다리 기억 지움')
                self.held = None
            else:
                self.log(f'새 주문: {self.held} 를 쥔 채 (팔 데몬 holding={a.get("holding")}) → 기억 유지', 'warning')

    def _on_human_ok(self, _m):
        if self.held:
            self.log(f'/ts/human_ok → 쥐고 있던 {self.held} 를 사람이 받은 것으로 봄 (기억 지움)')
        self.held = None

    def _on_arm_event(self, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        if e.get('op') == 'G' and e.get('closing'):
            self.arm_closes.append(str(e.get('id')))
            del self.arm_closes[:-100]

    def close_ran(self, rid, phases, out=None):
        """이 get 에서 그리퍼 닫기가 실제로 있었나: 손목 노드 순간 알림 held·grasped, 결과의 held (닫은 뒤 판단), 또는 팔 데몬의
        G 닫기 단계 (traj id 가 이 요청 id 로 시작). 없으면 쥘 수 없다 (11/26 실물: 내려가지도 않고 실패했는데 grip_goal 로 '쥐고 있음')."""
        return bool({'held', 'grasped'} & set(phases)) or (out is not None and out.get('held') is not None) \
            or any(i.startswith(rid) for i in self.arm_closes)

    def _on_event(self, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        lst = self.events.setdefault(e.get('id'), [])
        lst.append(e)
        if len(self.events) > 50:
            for k in list(self.events)[:10]:
                self.events.pop(k, None)

    def log(self, text, level='info'):
        # rclpy 는 한 줄(호출 위치)에서 심각도를 바꾸면 에러를 내서 심각도마다 따로 부른다 (bt_nodes.say 와 같음)
        lg = self.get_logger()
        if level == 'error':
            lg.error(text)
        elif level == 'warning':
            lg.warning(text)
        else:
            lg.info(text)

    def status(self):
        s = self.d['status']
        return None if s is None or time.time() - s[0] > float(self.c['status_fresh_s']) else s[1]

    def map_pose(self):
        """map → base_link (위치 추정 노드의 map->odom ∘ odom, BT map_pose 와 같은 규칙). 모르면 None."""
        if self.d['m2o'] is None or self.d['odom'] is None:
            return None
        return compose(self.d['m2o'], self.d['odom'])

    # ------------------------------------------------------------ 팔 상태 (실행기 arm_idle·arm_wait_idle)
    @staticmethod
    def problem(a, vision=None):
        """(수준, 이유). 수준 None = 준비됨, 'wait' = 일하는 중 (기다림), 'fatal' = 경보·잠김·꺼짐 (보내지 않음), 'nostatus'."""
        if a is None:
            return 'nostatus', '팔 상태(/ts/arm/status)가 안 옴'
        al = a.get('alarm') if isinstance(a.get('alarm'), dict) else {}
        if al.get('state') not in OK_ALARM:
            return 'fatal', '팔 경보 %s (%s)' % (al.get('state'), ', '.join(map(str, al.get('reasons') or [])) or '이유 없음')
        if a.get('locked'):
            return 'fatal', '팔 데몬 잠김 (%s)' % (', '.join(map(str, a.get('lock_reasons') or [])) or 'locked')
        if a.get('enabled') is False:
            return 'fatal', '팔이 꺼져 있음 (enabled false)'
        if a.get('busy'):
            return 'wait', '팔이 움직이는 중 (busy)'
        if vision is not None and vision.get('ok') is None and vision.get('note') == 'working':
            return 'wait', '손목 노드가 일하는 중'
        return None, ''

    def vision_now(self):
        v = self.d['vision']
        return None if v is None or time.time() - v[0] > float(self.c['status_fresh_s']) else v[1]

    def wait_ready(self, what, gh=None, limit=None):
        """팔이 쉴 때까지 기다린다. 준비되면 None, 아니면 Stopped 를 던진다."""
        lim = float(self.c['idle_wait_s'] if limit is None else limit)
        t0, said = time.time(), False
        while True:
            lvl, why = self.problem(self.status(), self.vision_now())
            if lvl is None:
                if said:
                    self.log(f'팔 일 끝남 ({time.time() - t0:.1f} s 기다림) → {what}')
                return
            if lvl == 'fatal':
                raise Stopped('ready', why)
            if gh is not None and gh.is_cancel_requested:
                raise Stopped('canceled', '보내기 전에 취소됨')
            el = time.time() - t0
            if lvl == 'nostatus' and el > float(self.c['status_wait_s']):
                raise Stopped('ready', why)
            if lvl == 'wait' and el > lim:
                raise Stopped('timeout', f'{why} ({lim:.0f} s 기다려도)')
            if not said:
                self.log(f'{what} 전: {why} → 끝날 때까지 기다림 (최대 {lim:.0f} s)')
                said = True
            time.sleep(0.1)

    def holding_evidence(self, a):
        """쥐고 있다고 볼 근거 (문자열) 또는 ''. 실행기 arm_holding 을 옮김 (실물 status 에는 holding 필드가 없다, 11/23)."""
        if self.held:
            return f'다리 기억: {self.held} 를 집은 뒤 아직 안 놓음'
        a = a or {}
        op, tol = float(self.c['grip_open']), float(self.c['grip_open_tol'])
        gg = a.get('grip_goal')
        if isinstance(gg, (int, float)) and abs(float(gg) - op) > tol:
            return 'grip_goal %.4f 가 열림 아님' % float(gg)
        lr = a.get('last_result') if isinstance(a.get('last_result'), dict) else {}
        if lr.get('held') is True or lr.get('holding_object'):
            return 'last_result 가 held'
        if isinstance(gg, (int, float)) or lr.get('held') is False:
            return ''
        g = a.get('g')
        if not isinstance(g, (int, float)):
            return '그리퍼 위치 g 가 안 옴 (열림을 확인 못 함)'
        if abs(float(g) - op) > tol:
            return 'g %.4f 가 열림 (%.4f) 근처가 아님' % (float(g), op)
        return ''

    def safe_pose_of(self, a):
        """지금 관절이 주행해도 되는 자세 중 하나면 그 이름, 아니면 None (실행기 arm_drive_check)."""
        q = (a or {}).get('q')
        if not q or len(q) < 5 or any(v is None for v in q[:5]):
            return None
        for k, p in (self.c['drive_safe_poses'] or {}).items():
            pq, tol = p.get('q') or [], p.get('tol') or []
            if len(pq) >= 5 and len(tol) >= 5 and all(abs(float(q[i]) - float(pq[i])) <= float(tol[i]) for i in range(5)):
                return p.get('label', k)
        return None

    # ------------------------------------------------------------ 팔에 보내기
    def new_id(self, kind):
        return 'bt_%s_%d_%s' % (kind, next(self.ids), time.strftime('%H%M%S'))

    def stop_arm(self, why):
        self.log(f'ARM> /ts/arm/stop ({why})', 'warning')
        for _ in range(3):
            self.stop_pub.publish(Empty())
            time.sleep(0.05)

    def settle(self, why):
        """멈춤을 보낸 뒤 팔이 멈추고 (데몬이 스스로 접고) busy 가 풀릴 때까지. 풀리면 True."""
        t0 = time.time()
        while time.time() - t0 < float(self.c['stop_wait_s']):
            a = self.status()
            v = self.vision_now() or {}
            if a is not None and not a.get('busy') and not (v.get('ok') is None and v.get('note') == 'working'):
                self.log(f'팔 멈춤 확인 ({why}, {time.time() - t0:.1f} s)')
                return True
            time.sleep(0.1)
        self.log(f'팔이 {self.c["stop_wait_s"]:g} s 안에 안 멈춤 ({why})', 'error')
        return False

    def vision_call(self, req, timeout, gh=None, on_event=None):
        """손목 노드에 요청 하나를 보내고 결과를 기다린다. 결과 dict 또는 Stopped (그 경우 이미 멈춤을 보내고 멈출 때까지 봄)."""
        rid = req['id']
        self.log('ARM> vision_req ' + json.dumps(req, ensure_ascii=False))
        self.req_pub.publish(String(data=json.dumps(req, ensure_ascii=False)))
        t0, seen = time.time(), 0
        while True:
            v = self.d['vision']
            if v is not None and v[1].get('id') == rid and v[1].get('ok') is not None:
                out = v[1]
                self.log('ARM< %s ok=%s held=%s why=%s (%.1f s)' % (req['cmd'], out.get('ok'), out.get('held'), out.get('why'), time.time() - t0))
                return out
            evs = self.events.get(rid) or []
            for e in evs[seen:]:
                if e.get('phase') == 'refused':
                    raise Stopped('refused', '손목 노드가 거절: %s' % e.get('why'))
                if on_event is not None:
                    on_event(e)
            seen = len(evs)
            kind, why = None, None
            if gh is not None and gh.is_cancel_requested:
                kind, why = 'canceled', 'BT 취소'
            elif self.stop_req:
                kind, why = 'canceled', '앱 멈춤 (/ts/demo/stop)'
            else:
                a = self.status()
                al = (a or {}).get('alarm') if isinstance((a or {}).get('alarm'), dict) else {}
                if a is not None and al.get('state') not in OK_ALARM:
                    kind, why = 'alarm', '진행 중 팔 경보 %s (%s)' % (al.get('state'), ', '.join(map(str, al.get('reasons') or [])))
                elif a is not None and a.get('enabled') is False:
                    kind, why = 'alarm', '진행 중 팔이 꺼짐'
                elif time.time() - t0 > timeout:
                    kind, why = 'timeout', f'{req["cmd"]} 시간 초과 {timeout:g} s'
            if kind:
                self.stop_arm(why)
                self.settle(why)
                raise Stopped(kind, why)
            time.sleep(0.05)

    def act_http(self, path, body=None):
        url = self.c.get('act_url', 'http://127.0.0.1:8765') + path
        data = None if body is None else json.dumps(body).encode()
        try:
            with urllib.request.urlopen(urllib.request.Request(url, data=data), timeout=3.0) as r:
                return json.loads(r.read())
        except (OSError, ValueError) as e:
            return {'error': str(e)}

    def act_call(self, rid, obj, oid, timeout, gh=None):
        """ACT 실행기 (ts_act_runner.py) 에 집기 하나를 시키고 기다린다. vision_call 과 같은 모양의 결과 dict 또는 Stopped."""
        self.log(f'ACT> pick {obj} {oid} ({rid})')
        r = self.act_http('/pick', {'id': rid, 'obj': obj, 'object_id': oid})
        if not r.get('ok'):
            raise Stopped('refused', 'ACT 실행기가 안 받음: %s' % (r.get('error') or r.get('why')))
        t0, lost = time.time(), 0
        while True:
            j = self.act_http('/job?id=' + rid)
            if j.get('state') == 'done':
                out = j['result']
                self.log('ACT< ok=%s held=%s why=%s (%.1f s)' % (out.get('ok'), out.get('held'), out.get('why'), time.time() - t0))
                return out
            lost = lost + 1 if j.get('state') != 'running' else 0
            kind, why = None, None
            if gh is not None and gh.is_cancel_requested:
                kind, why = 'canceled', 'BT 취소'
            elif self.stop_req:
                kind, why = 'canceled', '앱 멈춤 (/ts/demo/stop)'
            else:
                a = self.status()
                al = (a or {}).get('alarm') if isinstance((a or {}).get('alarm'), dict) else {}
                if a is not None and al.get('state') not in OK_ALARM:
                    kind, why = 'alarm', '진행 중 팔 경보 %s (%s)' % (al.get('state'), ', '.join(map(str, al.get('reasons') or [])))
                elif a is not None and a.get('enabled') is False:
                    kind, why = 'alarm', '진행 중 팔이 꺼짐'
                elif lost >= 20:
                    kind, why = 'timeout', 'ACT 실행기 응답 없음: %s' % j
                elif time.time() - t0 > timeout:
                    kind, why = 'timeout', f'ACT 시간 초과 {timeout:g} s'
            if kind:
                self.act_http('/stop', {})
                self.stop_arm(why)
                self.settle(why)
                raise Stopped(kind, why)
            time.sleep(0.2)

    def ik_place_call(self, obj, b, gh=None):
        """12/03: ACT 실행기 /place (IK 놓기) 를 시키고 끝날 때까지 기다린다. act_call 과 같은 규칙 (취소·멈춤·경보·응답 끊김·시간 초과 → 멈추고 Stopped).
        결과 dict (ok, released, why, grip_after ...) 는 place() 의 손목 노드 결과와 같은 키로 읽는다."""
        rid = self.new_id('ikplace')
        self.log(f'ACT> place {obj} base_link ({b[0]:.3f}, {b[1]:.3f}) ({rid})')
        r = self.act_http('/place', {'id': rid, 'obj': obj, 'x': round(b[0], 4), 'y': round(b[1], 4), 'z_top': float(self.c['z_top']), 'yaw': round(b[2], 4)})
        if not r.get('ok'):
            raise Stopped('refused', 'IK 놓기 실행기가 안 받음: %s' % (r.get('error') or r.get('why')))
        t0, lost = time.time(), 0
        timeout = float(self.c.get('ik_place_timeout_s', 200.0))
        while True:
            j = self.act_http('/job?id=' + rid)
            if j.get('state') == 'done':
                out = j['result']
                self.log('ACT< place ok=%s released=%s why=%s (%.1f s)' % (out.get('ok'), out.get('released'), out.get('why'), time.time() - t0))
                return out
            lost = lost + 1 if j.get('state') != 'running' else 0
            kind, why = None, None
            if gh is not None and gh.is_cancel_requested:
                kind, why = 'canceled', 'BT 취소'
            elif self.stop_req:
                kind, why = 'canceled', '앱 멈춤 (/ts/demo/stop)'
            else:
                a = self.status()
                al = (a or {}).get('alarm') if isinstance((a or {}).get('alarm'), dict) else {}
                if a is not None and al.get('state') not in OK_ALARM:
                    kind, why = 'alarm', '진행 중 팔 경보 %s (%s)' % (al.get('state'), ', '.join(map(str, al.get('reasons') or [])))
                elif a is not None and a.get('enabled') is False:
                    kind, why = 'alarm', '진행 중 팔이 꺼짐'
                elif lost >= 20:
                    kind, why = 'timeout', 'IK 놓기 실행기 응답 없음: %s' % j
                elif time.time() - t0 > timeout:
                    kind, why = 'timeout', f'IK 놓기 시간 초과 {timeout:g} s'
            if kind:
                self.act_http('/stop', {})
                self.stop_arm(why)
                self.settle(why)
                raise Stopped(kind, why)
            time.sleep(0.2)

    def alarm_after_fail(self, why):
        """손목 노드가 실패로 끝났을 때 그 원인이 팔 경보였나 (데몬이 궤적을 먼저 멈추면 결과가 status 의 경보보다 빨리 온다).
        경보면 혹시 남은 동작·대기열이 이어지지 않게 /ts/arm/stop 을 보내고 멈춤을 본 뒤 이유를 돌려준다. 아니면 None."""
        t0 = time.time()
        while time.time() - t0 < 1.0:
            a = self.status() or {}
            al = a.get('alarm') if isinstance(a.get('alarm'), dict) else {}
            if al.get('state') not in OK_ALARM or a.get('enabled') is False:
                r = '팔 경보 %s (%s) → %s' % (al.get('state'), ', '.join(map(str, al.get('reasons') or [])), why)
                self.stop_arm(r)
                self.settle(r)
                return r
            time.sleep(0.1)
        return None

    def holder_note(self):
        f = self.d['furn']
        items = (f[1] if isinstance(f[1], list) else (f[1] or {}).get('furniture') or []) if f else []
        h = [x for x in items if isinstance(x, dict) and x.get('kind') == 'holder' and x.get('center')]
        if not h:
            return '식기함 등록 없음'
        return '식기함 가운데 (%.3f, %.3f) yaw %.1f° dims %s' % (h[0]['center'][0], h[0]['center'][1], math.degrees(float(h[0].get('yaw', 0.0))),
                                                         h[0].get('dims'))

    def log_object(self, o, fr, base, mp):
        """물체 자리 기록 (11/26 실물 4차: 예측 자리가 10~20 cm 어긋나 원인을 찾으려고): 팔 목록 xyz·틀·나이, base_link, map,
        바꿀 때 쓴 자세 (받은 지 몇 초), 식기함 등록 자리."""
        now = time.time()
        ob = self.d['objects']
        age = lambda k: '없음' if self.t_pose[k] is None else '%.2f s 전' % (now - self.t_pose[k])  # noqa: E731
        self.log('[find] %s 자리: 팔 목록 xyz %s (틀 %s, 목록 %s, age_s %s) → base_link %s → map %s | 자세 odom %s %s, map_to_odom %s %s | 지금 LIMO map %s | %s' % (
            o.get('id'), o.get('xyz'), fr, '없음' if ob is None else '%.2f s 전' % (now - ob[0]), o.get('age_s'),
            None if base is None else '(%.3f, %.3f)' % tuple(base[:2]), None if mp is None else '(%.3f, %.3f)' % tuple(mp[:2]),
            self.d['odom'] and '(%.3f, %.3f, %.1f°)' % (self.d['odom'][0], self.d['odom'][1], math.degrees(self.d['odom'][2])), age('odom'),
            self.d['m2o'] and '(%.3f, %.3f, %.1f°)' % (self.d['m2o'][0], self.d['m2o'][1], math.degrees(self.d['m2o'][2])), age('m2o'),
            (lambda p: p and '(%.3f, %.3f, %.1f°)' % (p[0], p[1], math.degrees(p[2])))(self.map_pose()), self.holder_note()))

    def base_to_map(self, xy):
        """base_link (지금 LIMO, 팔 일 동안 바퀴는 안 움직임) 점 → map. 지도 자리를 모르면 None."""
        p = self.map_pose()
        if p is None or xy is None or len(xy) < 2:
            return None
        return compose(p, (float(xy[0]), float(xy[1]), 0.0))[:2]

    def close_half_open_gripper(self, gh=None):
        """빈손인데 그리퍼가 반쯤 열려 (g 가 grip_half_open 안) 있으면 scan 전에 닫는다. 손목 노드 scan 은 이 값을 '쥐고 있음' 으로 보고
        거부한다 (11/26 실물 2차: 앞 시험이 그리퍼를 반쯤 열어 둠). 팔 데몬 묶음 "G 0.02 1.5" (/ts/arm/run). 닫았거나 할 일 없으면 None, 실패면 이유."""
        a = self.status() or {}
        g = a.get('g')
        lo, hi = (float(x) for x in self.c['grip_half_open'])
        if self.held or not isinstance(g, (int, float)) or not lo < float(g) < hi:
            return None
        rid = self.new_id('grip')
        req = {'id': rid, 'seq': 'G %g %g' % (float(self.c['grip_close_g']), float(self.c['grip_close_ramp_s']))}
        self.log(f'빈손인데 그리퍼 g {float(g):.3f} (반쯤 열림) → scan 전에 닫음: ARM> /ts/arm/run ' + json.dumps(req))
        self.run_pub.publish(String(data=json.dumps(req)))
        t0 = time.time()
        while time.time() - t0 < float(self.c['grip_close_ramp_s']) + 8.0:
            b = self.status() or {}
            lr = b.get('last_result') if isinstance(b.get('last_result'), dict) else {}
            if lr.get('id') == rid and not b.get('busy'):
                if lr.get('ok') is False:
                    return '그리퍼 닫기 실패: %s' % (lr.get('why') or lr.get('code'))
                return None
            if gh is not None and gh.is_cancel_requested:
                return '취소'
            time.sleep(0.1)
        return '그리퍼 닫기 시간 초과'

    def side_fields(self, kind):
        """팔 요청에 실을 가구 쪽 {side, board_bearing_deg}. bearing = 가장 가까운 그 종류 가구 가운데가 base_link 에서 보이는 방향 (앞 0, 왼쪽 +).
        가구 목록·지도 자리를 모르면 side 만 (손목 노드는 모르는 필드는 무시, 실행기 furniture_side_fields)."""
        out = {'side': self.c['holder_side' if kind == 'holder' else 'table_side']}
        p, f = self.map_pose(), self.d['furn']
        if p is None or f is None:
            return out
        items = f[1] if isinstance(f[1], list) else (f[1] or {}).get('furniture') or []
        cands = [x for x in items if isinstance(x, dict) and x.get('kind') == kind and x.get('center')]
        if not cands:
            return out
        x = min(cands, key=lambda x: math.hypot(x['center'][0] - p[0], x['center'][1] - p[1]))
        rel = compose(inv(p), (float(x['center'][0]), float(x['center'][1]), 0.0))
        out['board_bearing_deg'] = round(math.degrees(math.atan2(rel[1], rel[0])), 1)
        if kind == 'holder':
            # 12/16 리드: 식기함 옆면 도킹이면 스캔 방향을 옆 90° 로 고정 (가운데 방향 계산은 110° 까지 넘어가 팔이 과하게 돎)
            calc = out['board_bearing_deg']
            out['board_bearing_deg'] = 90.0 if out['side'] == 'left' else -90.0
            self.log(f'[side] 식기함 방향 계산 {calc:+.1f}° → 옆면 고정 {out["board_bearing_deg"]:+.1f}°')
        return out

    # ------------------------------------------------------------ goal 받기 (팔은 하나)
    def accept(self, kind, goal):
        if self.stop_req:
            self.log(f'[{kind}] 거절: 앱 멈춤 뒤 새 주문 전', 'warning')
            return GoalResponse.REJECT
        with self.lock:
            tid = getattr(goal, 'task_id', '')
            if kind in ('pick', 'place') and tid and tid in self.task_results:
                return GoalResponse.ACCEPT                 # 같은 task_id: 움직이지 않고 처음 결과
            if kind in ('pick', 'place') and tid and tid in self.task_running:
                self.log(f'[{kind}] 거절: task_id {tid} 진행 중', 'warning')
                return GoalResponse.REJECT
            if self.active is not None:
                self.log(f'[{kind}] 거절: 팔 사용 중 ({self.active})', 'warning')
                return GoalResponse.REJECT
            self.active = kind
            if tid:
                self.task_running.add(tid)
        return GoalResponse.ACCEPT

    def release(self, tid=''):
        with self.lock:
            self.active = None
            self.task_running.discard(tid)

    def pose_on(self):
        """받은 값 쓰기 켬. 꺼져 있었으면 True (새 값을 기다려야 함)."""
        with self.pose_lock:
            if not self.pose_active:
                self.pose_active = True
                return True
        return False

    def pose_off(self):
        """대기: 구독은 두고 받은 값만 무시 (구독을 지우지 않음)."""
        with self.pose_lock:
            if self.pose_active and self.n_jobs == 0:
                self.pose_active = False

    def _on_phase_lean(self, m):
        if m.data == 'idle':
            self.pose_off()
        else:
            self.pose_on()

    def job_begin(self):
        """찾기·집기·놓기 시작: 구독이 꺼져 있었으면 켜고 새 odom·map→odom 을 최대 1 s 기다린다"""
        with self.pose_lock:
            self.n_jobs += 1
        if self.pose_on():
            t0 = time.time()
            while time.time() - t0 < 1.0 and not all(self.t_pose[k] and self.t_pose[k] > t0 for k in ('odom', 'm2o')):
                time.sleep(0.02)

    def job_end(self):
        with self.pose_lock:
            self.n_jobs = max(0, self.n_jobs - 1)

    def task(self, gh, kind, fn):
        self.job_begin()
        try:
            return self._task(gh, kind, fn)
        finally:
            self.job_end()

    def _task(self, gh, kind, fn):
        """집기·놓기 공통: task_id 규칙 (pick-place-contract) + 팔 잠금 풀기."""
        tid = gh.request.task_id
        typ = PickObject if kind == 'pick' else PlaceObject
        cached = self.task_results.get(tid) if tid else None
        if cached is not None:
            res = typ.Result()
            for k in ('success', 'holding_object', 'message', 'error_code', 'held_object_id', 'judged_by_gripper', 'gripper_position'):
                setattr(res, k, getattr(cached, k))
            res.duplicate = True
            gh.succeed()
            return res
        try:
            res = fn(gh)
        finally:
            self.release(tid)
        if tid and not gh.is_cancel_requested:
            self.task_results[tid] = res
        return res

    # ------------------------------------------------------------ 찾기 = scan → 물체 고르기
    def find(self, gh):
        self.job_begin()
        try:
            return self._find(gh)
        finally:
            self.job_end()

    def _find(self, gh):
        g, res = gh.request, FindObject.Result()
        try:
            if self.off:
                res.message = '팔 끔 (ARM_OFF): scan 안 함'
                gh.succeed()
                return res
            self.wait_ready('찾기 (scan)', gh)
            why = self.close_half_open_gripper(gh)
            if why:
                raise Stopped('ready', why)
            self.wait_ready('찾기 (scan)', gh)
            req = dict({'id': self.new_id('scan'), 'cmd': 'scan', 'objects': [g.object]}, **self.side_fields('holder'))
            out = self.vision_call(req, float(self.c['scan_timeout_s']), gh)
        except Stopped as e:
            res.message = e.why
            if e.kind == 'canceled':
                gh.canceled()
            else:
                gh.succeed()
            return res
        finally:
            self.release()
        if not out.get('ok'):
            res.message = 'scan 실패: %s' % out.get('why')
            gh.succeed()
            return res
        cands, counts = self.candidates(g.object, out, time.time())
        res.candidates_total = min(255, len(cands))
        res.item_absent = not cands and int(counts.get(self.kind(g.object), counts.get(g.object, 0)) or 0) == 0
        i = int(g.candidate_index)
        if i >= len(cands):
            res.message = '식기함에 없음' if res.item_absent else f'후보 {i}번 없음 (후보 {len(cands)}개)'
            gh.succeed()
            return res
        o = cands[i]
        self.chosen[g.object] = None if o.get('unlocated') else o['id']
        res.found, res.confidence = True, float(o.get('conf') or 0.5)
        r = o.get('reach') or {}
        if o.get('xyz') is None:
            self.log(f'[find] {o["id"]} 위치 (xyz) 없음 ({self.last_objects_note}) → 자세 틀 모름. 집기가 need_move 로 알려 주면 그 자리로 옆면을 고름',
                     'warning')
        if o.get('xyz') is not None:
            xyz = (float(o['xyz'][0]), float(o['xyz'][1]), 0.0)
            m2o, od = self.d['m2o'], self.d['odom']
            fr = o.get('frame') or 'odom'           # 손목 노드: TF (odom→base_link) 가 없으면 base_link 그대로 낸다 (object_markers.to_frame)
            if fr in ('base_link', 'base_footprint'):
                base = xyz[:2]
                p = self.base_to_map(base)
                res.pose.header.frame_id = 'map' if p else 'base_link'
                p = p or base
            elif m2o is not None:                    # odom → BT 가 바로 쓰는 map 으로
                p = compose(m2o, xyz)
                base = compose(inv(od), xyz)[:2] if od is not None else None
                res.pose.header.frame_id = 'map'
            elif od is not None:
                p = compose(inv(od), xyz)
                base = p[:2]
                res.pose.header.frame_id = 'base_link'
            else:
                p, base = None, None
                self.log('[find] 지도 자리·odom 을 모름 → 물체 자세 못 냄 (%s · %s)' % (self.c['map_to_odom_topic'], self.c['odom_topic']), 'warning')
            self.log_object(o, fr, base, p if res.pose.header.frame_id == 'map' else None)
            if p is not None:
                res.pose.pose.position.x, res.pose.pose.position.y = p[0], p[1]
                res.pose.pose.position.z = float(o['xyz'][2]) if len(o['xyz']) > 2 else 0.0
                res.pose.pose.orientation.w = 1.0
        # 맨 앞 reach=ok|no|unknown: 팔이 실제 IK 로 본 "지금 자리에서 닿나" (BT ReachHere 가 자기 예측보다 먼저 쓴다)
        res.message = 'reach=%s %s (%s)' % ('ok' if r.get('ok') else ('no' if r else 'unknown'), o['id'], 'reach ok' if r.get('ok') else (
            'along %s / 가르친 자리 %s' % (r.get('along_x_m'), r.get('along_x_to_taught_m')) if r else 'reach 없음'))
        self.log(f'[find] {g.object} 후보 {i}/{len(cands)}: {res.message}, 자세 틀 {res.pose.header.frame_id or "모름"}')
        gh.succeed()
        return res

    def kind(self, obj):
        return (self.c['arm_kind'] or {}).get(obj, obj)

    def candidates(self, obj, out, t_done):
        """scan 결과 + /ts/arm/objects → 그 물건 후보 목록 (실행기 holder_scan·pick_choice 를 줄임).
        순서: 팔이 지금 닿는다고 한 것 (가르친 자리에 가까운 순) → 옮기면 닿는 것 (옮길 양이 작은 순) → reach 없음."""
        objs = None
        self.last_objects_note = '/ts/arm/objects 안 옴'
        while time.time() - t_done < float(self.c['objects_wait_s']):
            o = self.d['objects']
            if o is not None and o[0] >= t_done - 0.6:
                objs = list((o[1] or {}).get('objects') or [])
                self.last_objects_note = '/ts/arm/objects 목록에 xyz 없음'
                break
            time.sleep(0.1)
        if objs is not None:               # 12/12 리드: 이번 스캔에서 본 것만 (손목 노드 목록에는 몇 분 전 물체도 남아 있다. 12/12 21:55 실물: 400 s 전 자리로 집으러 감)
            lim = float(self.c.get('fresh_age_s', 5.0)) + max(0.0, time.time() - t_done)
            old = [o for o in objs if isinstance(o.get('age_s'), (int, float)) and float(o['age_s']) > lim]
            if old:
                self.log('[find] 오래된 목록 %d 개 버림 (이번 스캔 것 아님): %s' % (
                    len(old), ', '.join('%s age_s %.0f' % (o.get('id'), float(o['age_s'])) for o in old)))
                objs = [o for o in objs if o not in old]
            old_ids = {o.get('id') for o in old}
        else:
            old_ids = set()
        if objs is None:                   # 목록을 못 받음: scan 결과의 seen 으로
            objs = [{'id': i, 'kind': str(i).split('#')[0], 'state': 'seen', 'where': 'holder'} for i in out.get('seen') or []]
        reach = out.get('reach') if isinstance(out.get('reach'), dict) else {}
        want = self.kind(obj)
        res, have = [], set()
        for o in objs:
            k = o.get('kind') or str(o.get('id', '')).split('#')[0]
            if k != want or o.get('state', 'seen') != 'seen' or o.get('where', 'holder') != 'holder':
                continue
            res.append(dict(o, reach=dict(reach.get(o.get('id')) or o.get('reach') or {})))
            have.add(o.get('id'))
        for i in out.get('seen') or []:     # 11/23 실물: scan 의 seen 에는 있는데 목록에 없는 물체도 넣는다
            if str(i).split('#')[0] == want and i not in have and i not in old_ids:
                res.append({'id': i, 'kind': want, 'reach': dict(reach.get(i) or {})})
                have.add(i)
        counts = out.get('counts') or {}
        n_want = int(counts.get(want, counts.get(obj, 0)) or 0)
        for j in range(max(0, n_want - len(res))):
            res.append({'id': '%s#?%d' % (want, j + 1), 'kind': want, 'reach': {}, 'unlocated': True})

        def rank(o):
            r = o.get('reach') or {}
            if r.get('ok'):
                return (0, abs(float(r.get('along_x_to_taught_m') or 0.0)))
            if r.get('along_x_m') is not None:
                return (1, abs(float(r['along_x_m'])))
            return (2, 0.0)
        return sorted(res, key=rank), counts

    # ------------------------------------------------------------ 집기 = get (carry)
    def pick(self, gh):
        g, res = gh.request, PickObject.Result()
        res.judged_by_gripper, res.gripper_position = True, float('nan')

        def fb(stage, text):
            f = PickObject.Feedback()
            f.stage, f.state = stage, text
            gh.publish_feedback(f)

        phases = []

        def on_event(e):
            phases.append(e.get('phase'))
            st = {'queued': (0, '손목 노드 대기열'), 'held': (3, '쥔 채 들어 올림'), 'grasped': (4, '쥔 채 운반 자세'),
                  'clear': (5, '팔이 식기함에서 빠짐')}.get(e.get('phase'))
            if st:
                fb(*st)
        if self.off:
            res.error_code, res.message = PickObject.Result.ERR_INTERNAL, '팔 끔 (ARM_OFF): 집기 안 함'
            gh.succeed()
            return res
        if self.held:
            a = self.status() or {}
            if a.get('holding') is False:
                # 12/15 리드: 쥐고 있음 판단은 팔 데몬 (실제 그리퍼) 기준. 데몬이 빈손이면 다리 기억을 지우고 집기 진행
                self.log(f'[pick] 다리는 {self.held} 를 쥐었다고 기억하지만 팔 데몬은 빈손 → 다리 기억 지우고 집기 진행')
                self.held = None
        if self.held:
            res.holding_object, res.held_object_id = True, self.held
            res.error_code, res.message = PickObject.Result.ERR_INTERNAL, f'이미 {self.held} 를 쥐고 있음 → 집지 않음 (사람이 받은 뒤 /ts/human_ok)'
            self.log(f'[pick] {res.message}', 'warning')
            gh.succeed()
            return res
        oid = self.chosen.pop(g.object, None)
        req = {'id': self.new_id('get'), 'cmd': 'get', 'mode': 'carry'}
        req.update({'object_id': oid} if oid else {'object': g.object})
        if self.c['holder_side'] == 'right':         # 실행기: 오른쪽 주차일 때만 side 를 실음 (팔 기본은 왼쪽)
            req.update(self.side_fields('holder'))
        use_act = g.object in (self.c.get('act_objects') or [])     # 11/30 리드: 접시·컵은 모방학습 (ACT 실행기). 빼면 예전 손목 노드 get
        try:
            self.wait_ready('집기 (get)', gh)
            fb(PickObject.Feedback.STAGE_APPROACH, '다가가기 (%s)' % ('ACT' if use_act else '손목 노드 get'))
            out = self.act_call(req['id'], g.object, oid, float(self.c.get('act_timeout_s', 140)), gh) if use_act \
                else self.vision_call(req, float(self.c['get_timeout_s']), gh, on_event)
        except Stopped as e:     # ACT 는 닫기 알림이 없어 멈추면 닫았을 수 있다고 보고 status 로 판정
            return self._stopped(gh, res, e, PickObject, g.object, closed=use_act or self.close_ran(req['id'], phases))
        held = out.get('held')
        closed = bool(out.get('closed')) if use_act else self.close_ran(req['id'], phases, out)
        if isinstance(out.get('grip_pos'), (int, float)):
            res.gripper_position = float(out['grip_pos'])
        alarm = None if out.get('ok') else self.alarm_after_fail(out.get('why'))
        if alarm:
            return self._stopped(gh, res, Stopped('alarm', alarm), PickObject, g.object, closed=closed)
        if out.get('ok') and held is not False:
            fb(PickObject.Feedback.STAGE_VERIFY, '쥠 확인 (손목 노드 held)')
            self.held = g.object
            res.success, res.holding_object, res.held_object_id = True, True, g.object
            res.message = 'get 성공 (%s)' % (out.get('path') or 'get')
        elif isinstance(out.get('need_move'), dict):
            res.error_code = PickObject.Result.ERR_UNREACHABLE
            nm = out['need_move']
            w = self.base_to_map(nm.get('target_base_xy'))
            self.log('[pick] need_move: 팔이 본 자리 base_link %s → map %s (지금 LIMO map %s) | %s' % (
                nm.get('target_base_xy'), None if w is None else '(%.3f, %.3f)' % w,
                (lambda p: p and '(%.3f, %.3f, %.1f°)' % (p[0], p[1], math.degrees(p[2])))(self.map_pose()), self.holder_note()))
            # 맨 앞 target_map=(x, y): 팔이 본 물체 자리 (map). BT 가 그 자리에 닿는 다른 옆면을 고른다 (ChooseSide)
            res.message = ('target_map=(%.3f, %.3f) ' % w if w else 'target_map=없음 ') + \
                '팔이 닿지 않음: need_move %s (%s)' % (json.dumps(nm, ensure_ascii=False), out.get('why'))
        elif not closed:
            # 그리퍼 닫기가 한 번도 없었다 (찾기·접근 단계에서 실패, 예: "전체 보기에서 … 못 찾음") → 그리퍼 값과 상관없이 빈손
            res.error_code = PickObject.Result.ERR_NOT_FOUND if '못 찾' in str(out.get('why')) else PickObject.Result.ERR_INTERNAL
            res.message = 'get 실패 (그리퍼 닫기 전, 빈손): %s' % out.get('why')
        else:
            if held is None:                          # 손목 노드가 판단 못 함 → status 로 (그리퍼를 열지 않는 쪽으로)
                try:
                    self.wait_ready('쥠 판정', limit=float(self.c['stop_wait_s']))
                except Stopped:
                    pass                              # 판정만 하므로 기다림이 안 끝나도 지금 status 로 본다
                held = bool(self.holding_evidence(self.status()))
            res.holding_object = bool(held)
            res.held_object_id = g.object if held else ''
            if held:
                self.held = g.object
            res.error_code = PickObject.Result.ERR_INTERNAL if held else PickObject.Result.ERR_EMPTY_GRASP
            res.message = 'get 실패: %s' % out.get('why')
        if not isinstance(out.get('grip_pos'), (int, float)):
            g_now = (self.status() or {}).get('g')
            res.gripper_position = float(g_now) if isinstance(g_now, (int, float)) else float('nan')
        if res.success:
            # 12/15 리드: ACT 집기 궤적·쥔 채 유지가 끝나기 전에 BT 가 빠지기를 보내면 주행 다리가 '팔 바쁨' 으로 버려
            #   빠지기 3 번 0 m → 포기 (20:58 컵). 팔이 쉴 때까지 기다린 뒤 결과를 돌려준다
            try:
                self.wait_ready('집기 뒤 주행', limit=40.0)
            except Stopped as e:
                self.log(f'[pick] 집기 뒤 팔이 안 쉼 ({e}) → 그대로 결과 돌려줌', 'warning')
        self.log(f'[pick] {g.object}: success={res.success} holding={res.holding_object} code={res.error_code} {res.message}')
        gh.succeed()
        return res

    def _stopped(self, gh, res, e, typ, obj, closed=True):
        """집기·놓기가 끝나기 전에 멈춤 → 오류 코드 + 지금 쥐었는지 (status 로). 취소면 canceled (멈춤을 본 뒤).
        closed=False (집기에서 그리퍼 닫기가 없었음) 면 빈손."""
        code = {'canceled': typ.Result.ERR_CANCELED, 'alarm': typ.Result.ERR_ARM_ALARM, 'ready': typ.Result.ERR_ARM_ALARM,
                'timeout': typ.Result.ERR_TIMEOUT, 'refused': typ.Result.ERR_INTERNAL}[e.kind]
        ev = self.holding_evidence(self.status()) if closed else ''
        res.holding_object = bool(ev)
        res.held_object_id = obj if ev else ''
        res.error_code, res.message = code, e.why + (f' (쥠 판정: {ev})' if ev else '')
        self.log(f'[{typ.__name__}] {obj}: 멈춤 {e.kind}: {res.message}', 'warning')
        if e.kind == 'canceled':
            gh.canceled()
        else:
            gh.succeed()
        return res

    # ------------------------------------------------------------ 놓기 = place (map 목표 → base_link)
    def place(self, gh):
        g, res = gh.request, PlaceObject.Result()
        res.judged_by_gripper, res.gripper_position = True, float('nan')
        if self.off:
            res.error_code, res.message = PlaceObject.Result.ERR_INTERNAL, '팔 끔 (ARM_OFF): 놓기 안 함'
            gh.succeed()
            return res
        a = self.status()
        if not self.holding_evidence(a) and a is not None:
            res.error_code, res.message = PlaceObject.Result.ERR_NOT_HOLDING, '시작할 때 쥐고 있지 않음 (다리 기억·grip_goal)'
            gh.succeed()
            return res
        t = g.target
        ty = yaw_of(t.pose.orientation)
        if t.header.frame_id in ('base_link', 'base_footprint'):
            b = (t.pose.position.x, t.pose.position.y, ty)
        else:
            p = self.map_pose()
            if p is None:
                res.holding_object, res.held_object_id = True, g.object
                res.error_code = PlaceObject.Result.ERR_INTERNAL
                res.message = '지도 자리 모름 (%s · %s 안 옴) → 놓을 곳을 LIMO 기준으로 못 바꿈, 그리퍼 안 엶' % (
                    self.c['map_to_odom_topic'], self.c['odom_topic'])
                gh.succeed()
                return res
            b = compose(inv(p), (t.pose.position.x, t.pose.position.y, ty))
        req = dict({'id': self.new_id('place'), 'cmd': 'place', 'object': g.object,
                    'preset': (self.c['presets'] or {}).get(g.object, g.object), 'x': round(b[0], 4), 'y': round(b[1], 4),
                    'z_top': float(self.c['z_top']), 'at': self.c['place_at'], 'yaw': round(b[2], 4)}, **self.side_fields('table'))
        released = {'v': False}

        def on_event(e):
            if e.get('phase') == 'released':
                released['v'] = True
        try:
            self.wait_ready('놓기 (place)', gh)
            if g.object in (self.c.get('ik_place_objects') or []):      # 12/03: 우리 IK 놓기 (ACT 실행기 /place)
                out = self.ik_place_call(g.object, b, gh)
                released['v'] = bool(out.get('released'))
            else:
                out = self.vision_call(req, float(self.c['place_timeout_s']), gh, on_event)
        except Stopped as e:
            if released['v']:
                self.held = None
            return self._stopped(gh, res, e, PlaceObject, g.object)
        if isinstance(out.get('grip_after'), (int, float)):
            res.gripper_position = float(out['grip_after'])
        alarm = None if out.get('ok') else self.alarm_after_fail(out.get('why'))
        if alarm:
            if released['v']:
                self.held = None
            return self._stopped(gh, res, Stopped('alarm', alarm), PlaceObject, g.object)
        if out.get('ok'):
            self.held = None
            self.placed.setdefault(g.seat, set()).add(g.object)
            res.success, res.message = True, 'place 성공 (base_link x %.3f y %.3f)' % (b[0], b[1])
        elif released['v']:
            self.held = None                          # 놓은 뒤 실패: 빈손
            res.error_code, res.message = PlaceObject.Result.ERR_PLACED_WRONG, 'place 실패 (그리퍼는 엶): %s' % out.get('why')
        elif '안 닿음' in str(out.get('why')) or '방향이 안 맞음' in str(out.get('why')):
            # 손목 노드 IK 가 거부 (visual_req.table_place ValueError): 움직이지 않음, 아직 쥐고 있음
            res.holding_object, res.held_object_id = True, g.object
            res.error_code, res.message = PlaceObject.Result.ERR_UNREACHABLE, 'place 거부 (IK, 그리퍼 안 엶): %s' % out.get('why')
        else:
            res.holding_object, res.held_object_id = True, g.object
            res.error_code, res.message = PlaceObject.Result.ERR_COLLISION, 'place 실패 (그리퍼 안 엶): %s' % out.get('why')
        self.log(f'[place] {g.object} → {g.seat}: success={res.success} holding={res.holding_object} {res.message}')
        gh.succeed()
        return res

    # ------------------------------------------------------------ 접기·쥔 채 이동 자세 (Trigger)
    def safe_pose(self, kind, res):
        """팔을 주행해도 되는 자세로. 이미 그 자세면 움직이지 않는다. 아니면 팔 데몬 fold_q 로 궤적 하나 (그리퍼는 그대로 = 쥔 것은 계속 쥠).
        경보·꺼짐·상태 안 옴·시간 초과면 실패 (→ BT 안전 잠금). 데몬 잠김 (lock_reasons) 이어도 이미 주행 자세면 성공 (움직일 필요 없음)."""
        if self.off:
            res.success, res.message = True, '팔 끔 (ARM_OFF): 팔을 움직이지 않음'
            return res
        with self.lock:
            if self.active is not None:
                res.success, res.message = False, f'팔 사용 중 ({self.active})'
                return res
            self.active = kind
        try:
            a = self.status()
            lvl, why = self.problem(a, self.vision_now())
            if lvl == 'nostatus':
                self.wait_ready(kind)               # 상태가 올 때까지 (status_wait_s) — 안 오면 Stopped
                a = self.status()
                lvl, why = self.problem(a, self.vision_now())
            # 잠김 (데몬이 궤적을 안 받음) + 이미 주행 자세면 움직일 일이 없으므로 성공. 경보·꺼짐은 자세와 상관없이 실패 (실행기: 경보면 주행 안 함)
            if lvl == 'fatal' and a.get('locked') and not a.get('busy') and self.safe_pose_of(a) \
                    and (a.get('alarm') or {}).get('state') in OK_ALARM and a.get('enabled') is not False:
                res.success, res.message = True, f'이미 주행 자세 ({self.safe_pose_of(a)}), 하지만 {why}'
                self.log(f'[{kind}] {res.message}', 'warning')
                return res
            if lvl is not None:
                self.wait_ready(kind)
                a = self.status()
            pose = self.safe_pose_of(a)
            if pose:
                res.success, res.message = True, f'이미 주행 자세 ({pose})'
                return res
            q = [float(x) for x in a['q'][:5]]
            fq = [float(x) for x in next(iter(self.c['drive_safe_poses'].values()))['q']]
            dur = max(float(self.c['fold_min_t']), abs(fq[0] - q[0]) / 0.4)
            rid = self.new_id(kind)
            # 12/04: 스캔 자세 (joint1 ~1.7 rad 옆) 에서 한 번에 접으면 데몬 검사 (traj_max_step 1.3 rad) 가 거부 -> BT 안전 잠금.
            # 관절마다 한 구간 0.9 rad 아래가 되게 똑같이 나눈 중간 웨이포인트를 넣는다 (시간도 나눔).
            n = max(1, int(math.ceil(max(abs(f - c) for f, c in zip(fq, q)) / 0.9)))
            wps = [{'q': [round(c + (f - c) * k / n, 4) for f, c in zip(fq, q)], 't': round(dur / n, 2)} for k in range(1, n + 1)]
            tr = {'id': rid, 'waypoints': wps, 'end': 'fold', 'speed_scale': 1.0}
            self.log('ARM> traj ' + json.dumps(tr))
            self.traj_pub.publish(String(data=json.dumps(tr)))
            t0 = time.time()
            while time.time() - t0 < dur + 10.0:
                b = self.status() or {}
                al = b.get('alarm') if isinstance(b.get('alarm'), dict) else {}
                if al.get('state') not in OK_ALARM or b.get('enabled') is False:
                    self.stop_arm('접는 중 팔 경보')
                    res.success, res.message = False, '접는 중 팔 경보·꺼짐'
                    return res
                lr = b.get('last_result') if isinstance(b.get('last_result'), dict) else {}
                if lr.get('id') == rid and lr.get('ok') is False:
                    res.success, res.message = False, '팔 데몬이 접기 궤적을 거부·실패: %s' % (lr.get('why') or lr.get('code'))
                    return res
                if not b.get('busy') and self.safe_pose_of(b) and (b.get('ros_run_id') == rid or lr.get('id') == rid):
                    res.success, res.message = True, f'{self.safe_pose_of(b)} 자세 ({time.time() - t0:.1f} s)'
                    self.log(f'ARM< [{kind}] {res.message}')
                    return res
                time.sleep(0.1)
            self.stop_arm('접기 시간 초과')
            res.success, res.message = False, f'{dur + 10:.0f} s 안에 주행 자세에 못 감'
            return res
        except Stopped as e:
            res.success, res.message = False, e.why
            return res
        finally:
            self.release()

    # ------------------------------------------------------------ 완료 확인 · 위치 다시 맞추기
    def check(self, req, res):
        """완료 확인. 아직 식탁을 보는 인식이 없어 다리가 놓기 성공으로 기억한 것만 본다 (카메라 확인 아님)."""
        have = self.placed.get(req.seat, set())
        res.missing = [it for it in req.expected if it not in have]
        res.complete = not res.missing
        res.message = '놓기 성공 기록 기준 (카메라 확인 아님)'
        self.log(f'[check] {req.seat}: 빠진 것 {res.missing or "없음"} ({res.message})')
        return res

    def relocalize(self, req, res):
        """위치 다시 맞추기 = 가구 찾기 노드의 다시 배우기 (relearn_service). 서비스가 없으면 '없음' 으로 실패만 (가구 찾기 노드는 안 고침)."""
        name = self.c['relearn_service']
        # 11/26: 없는 서비스를 2 s 기다리던 것 → 이미 발견돼 있지 않으면 바로 '없음' (BT 가 그 동안 가만히 서 있었음)
        if not self.relearn.service_is_ready():
            res.success, res.message = False, f'{name} 없음 (가구 다시 배우기 서비스가 아직 없음)'
            self.log(f'[relocalize] {res.message}', 'warning')
            return res
        fut = self.relearn.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < float(self.c['relearn_timeout_s']):
            time.sleep(0.05)
        if not fut.done():
            res.success, res.message = False, f'{name} 시간 초과 {self.c["relearn_timeout_s"]:g} s'
        else:
            r = fut.result()
            res.success, res.message = bool(r and r.success), f'{name}: {getattr(r, "message", "")}'
        self.log(f'[relocalize] {res.message}')
        return res


def main():
    rclpy.init()
    cfg = load_cfg()
    node = Bridge(cfg)
    if node.off:
        node.get_logger().warning('##### 팔-BT 다리: 팔 끔 (ARM_OFF) — /ts/arm/* 에 아무것도 안 보냄 #####')
    else:
        node.get_logger().info('팔-BT 다리 켜짐: 진짜 팔 (arm_daemon·손목 노드) 로 찾기·집기·놓기·접기')
    # 12/15 리드: 8 → 3. py-spy 로 대기 중 시간의 88 % 가 실행기 일꾼 스레드 (rclpy MultiThreadedExecutor 는 스레드가 많을수록
    # 깨어날 때마다 비용이 큼). 동시에 필요한 것: 긴 액션 1 개 (집기·놓기) + 그 안에서 부르는 서비스 응답 대기 1 개 + 구독 처리 1 개
    ex = MultiThreadedExecutor(num_threads=int(os.environ.get('ARM_BRIDGE_THREADS', '3')))
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
