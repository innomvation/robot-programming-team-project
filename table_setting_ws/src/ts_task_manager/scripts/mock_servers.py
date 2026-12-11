#!/usr/bin/env python3
"""BT 시험용 가짜 서버. 진짜 서버(Nav2, 찾기·집기·놓기·맞추기·완료 확인)가 생기기 전에 BT 흐름만 확인한다.
진짜 서버가 생기면 그 부분만 끄면 된다 (MOCK_ONLY 로 고르기).

띄우는 것 (이름은 config.yaml table_setting.names 기본값과 같다):
  액션  /navigate_to_pose (nav2_msgs/NavigateToPose, feedback 에 남은 거리), /ts/park_along_side (ts_interfaces/ParkAlongSide),
        /ts/align_to_station, /ts/find_object, /ts/pick_object, /ts/place_object
  서비스 /ts/fold_arm, /ts/carry_arm (std_srvs/Trigger), /ts/check_setting (ts_interfaces/CheckSetting),
        /global_costmap/clear_entirely_global_costmap, /local_costmap/clear_entirely_local_costmap (nav2_msgs/ClearEntireCostmap),
        /ts/relocalize (std_srvs/Trigger, 위치 다시 맞추기 + 가구 다시 찾기. MOTION 줄을 남긴다)
  토픽  /ts/gripper_holding (std_msgs/Bool, 가짜 그리퍼 쥠 판정, 10 Hz), /ts/mock_battery (std_msgs/Float32, MOCK_BATTERY 일 때)

환경 변수 (시간 N 은 모두 "가짜 시간" 초. 실제로는 N × MOCK_TIME 초):
  MOCK_TIME=1.0           걸리는 시간 배율 (0.1 이면 10배 빠르게)
  MOCK_FAIL="find:0.3"    단계별 실패 확률: nav, align, find,
                          pick (빈손 실패), pick_hold (쥔 채 실패),
                          place (놓기 전 실패 = 계속 쥠), place_drop (놓은 뒤 실패 = 빈손)
  MOCK_SEED=1             난수 시드 (같은 결과 재현)
  MOCK_LOSE="cup@table1_seat1"   완료 확인 때 한 번 '빠졌다'고 답할 것 (다시 가져오기 시험)
  MOCK_ONLY="find,pick"   이것만 띄움 (기본: 전부)
  -- 정지 보장 시험용 (11/16) --
  MOCK_SLOW_ACCEPT="pick:3"   goal 을 받았다는 응답을 N 초 늦게 보낸다
  MOCK_SLOW_CANCEL="pick:3"   취소 요청을 받은 뒤에도 N 초 더 "움직이다가" 멈춘다
  MOCK_IGNORE_CANCEL="pick"   취소 요청을 받아도 멈추지 않는다 (끝 상태를 영영 안 보냄)
  MOCK_HANG="pick:1"          그 서버의 처음 N 개 goal 은 스스로 끝나지 않는다 (취소해야 멈춤). 시간 초과 시험용
  MOCK_ARM=missing|fail|slow  /ts/fold_arm·/ts/carry_arm 을 안 띄움 / success=false 로 답함 / 아주 오래 걸림 (200 초)
  -- 리플랜 시험용 (11/16). 위치 이름은 places.yaml (TS_PLACES 로 바꿈) 을 읽어 Nav2 목표점과 맞춰 본다 --
  MOCK_EMPTY="spoon"          식기함에 그 물건이 없다 (찾기: found=false, item_absent=true)
  MOCK_REFILL="spoon:40"      처음 찾은 뒤 N 초가 지나면 채워진다 (MOCK_EMPTY 와 같이)
  MOCK_BAD_CANDIDATE="cup:0"  그 물건의 N 번 후보는 집을 수 없다 (식기함에 붙어 있다고 가정. 집기 빈손 실패, 그 후보는 계속 남음)
  MOCK_STOCK="cup:3"          식기함에 있는 개수 (기본 물건마다 4). 찾기의 candidates_total 이 된다
  MOCK_BLOCK="table1_seat1:2" 그 자리로 가는 처음 N 번의 이동이 실패한다 (Nav2 abort)
  MOCK_OBJ_W="cup:0.30:0.15" 물체의 map 위치 (식기함 위). 찾기 결과를 지금 선 옆면 기준(base_link)으로 바꿔 준다 (물건 위치 시나리오 ①~④).
                              없으면 예전처럼 LIMO 앞 0.22 m.
  MOCK_OBJ_REL="plate:0:-0.13;cup:0:0.13;spoon:0.23:0;chopsticks:-0.23:0"
                              물체 위치를 식기함 틀로 (u, v m, 식기함 가운데 기준). 찾기 때마다 그 주문에 등록된 식기함 자리로 바꾼다
                              (가구 지도 /ts/localizer/furniture_list 의 식기함 center·yaw. 목록이 없으면 places.yaml holder_spots).
                              틀은 BT 옆면 이름에 맞춘다: +v = ② holder_s2 쪽 (먼 긴 옆면), -v = ① holder_s1 쪽 (출발에서 가까운 긴 옆면),
                              +u = ③ holder_s3 쪽 (출발에서 먼 짧은 옆면), -u = ④ holder_s4 쪽. 결과 자세는 map 틀 (BT object_world 가 그대로 씀).
                              MOCK_OBJ_W 보다 먼저 본다. 판 60×40 이면 옆면 안쪽 7 cm = 긴 옆면 v ±0.13, 짧은 옆면 u ±0.23.
  MOCK_BAD_POSE="holder_s1:1"  그 서는 자리에 처음 N 번 "보통으로" 도착했을 때 자세가 안 맞아 집기가 계속 빈손 실패한다.
                              경유점(approach_alt 또는 places.yaml 에 없는 점)을 들렀다가 다시 들어오면 맞는 자세가 된다.
                              같은 자리에 그대로 다시 오면(예전 방식의 다시 시도) 계속 안 맞는다.
  -- PPA 시험용 (11/19) --
  MOCK_NAV_STALL="holder_s1:1" 그곳으로 가는 처음 N 번의 Nav2 가 제자리걸음 (남은 거리 feedback 이 줄지 않고 스스로 안 끝남)
  MOCK_NAV_NEAR="home:1"       그곳으로 가는 처음 N 번의 Nav2 가 남은 거리 0.05 m 에서 멈춘 채 안 끝남 (11/26 실물: 방향만 남아 제자리걸음)
  MOCK_PARK_FAIL="holder_s1:1" 그곳의 처음 N 번 주차가 실패 (옆면 못 찾음)
  MOCK_DROP="cup:1"           그 물건을 쥐고 이동하는 처음 N 번, 이동 중간에 떨어뜨린다 (/ts/gripper_holding 이 false)
  MOCK_BATTERY="12.0"         /ts/mock_battery 로 이 전압을 보낸다
  MOCK_BATTERY_LOW_AT_NAV="3:9.0"  N 번째 Nav2 goal 이 시작되면 그때부터 전압을 9.0 으로
  -- 스피커 안내 시험용 (11/16) --
  MOCK_PERSON="5:2,9:2"       /ts/person_near (std_msgs/Bool) 에 이 서버가 켜진 뒤 5~7 초, 9~11 초(실제 초)에 true, 나머지는 false 를
                              0.2 초마다 보낸다. BT 의 person_near_topic 을 같은 이름으로 켜야 쓴다

집기·놓기 서버 규칙 (11/18, docs/design/pick-place-contract.md, PickObject.action 머리말) 을 흉내 낸다:
  - 같은 task_id 를 다시 받으면 움직이지 않고 처음 결과를 돌려준다 (duplicate=true). 진행 중인 task_id 와 같으면 거절
  - 집기·놓기 중 하나가 진행 중이면 새 집기·놓기 goal 은 거절 (팔은 하나) → "MOTION 거절" 줄
  - 취소: 멈춘 뒤 빈손이면 접기, 쥐고 있으면 carry 자세 (fold 시간만큼) 를 하고 나서 canceled (error_code ERR_CANCELED)
  - feedback stage (다가가기 → 쥐기 → 들기 → carry → 쥠 확인 / 놓을 곳 위 → 내려놓기 → 열기 → 빠지기 → 접기)
  - 결과에 error_code, held_object_id, judged_by_gripper, gripper_position

시험용 기록: BT 가 /ts/say 로 보낸 문장을 "SAY t=... 문장" 줄로 남긴다 (스피커 대신 받아 적기).

시험용 기록: 움직이는 서버(nav, align, find, pick, place, fold, carry)는 아래 형식의 줄을 남긴다.
  MOTION 시작 pick#3 t=1731740000.123 ...
  MOTION 취소요청 pick#3 t=...
  MOTION 정지 pick#3 t=... (취소됨 | 성공 | 실패 | abort)
  시험(test_safety.sh)은 이 줄로 "한 동작이 멈추기 전에 다른 동작이 시작되지 않았나"를 확인한다.
"""
import itertools
import math
import os
import random
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

import yaml
import json
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import DockRobot, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from ts_interfaces.action import AlignToStation, FindObject, ParkAlongSide, PickObject, PlaceObject
from ts_interfaces.srv import CheckSetting


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _pairs(name, cast=float):
    return {k: cast(v) for k, v in (x.split(':', 1) for x in os.environ.get(name, '').split(',') if ':' in x)}


def _set(name):
    return {x for x in os.environ.get(name, '').split(',') if x}


SCALE = float(os.environ.get('MOCK_TIME', '1.0'))
FAIL = _pairs('MOCK_FAIL')
ONLY = _set('MOCK_ONLY')
LOSE = {x for x in os.environ.get('MOCK_LOSE', '').split(',') if '@' in x}
SLOW_ACCEPT = _pairs('MOCK_SLOW_ACCEPT')
SLOW_CANCEL = _pairs('MOCK_SLOW_CANCEL')
IGNORE_CANCEL = _set('MOCK_IGNORE_CANCEL')
HANG = _pairs('MOCK_HANG', int)
ARM = os.environ.get('MOCK_ARM', '')
EMPTY = _set('MOCK_EMPTY')
REFILL = _pairs('MOCK_REFILL')
BAD_CAND = {}
for _k, _v in _pairs('MOCK_BAD_CANDIDATE', int).items():
    BAD_CAND.setdefault(_k, set()).add(_v)
STOCK = _pairs('MOCK_STOCK', int)
BLOCK = _pairs('MOCK_BLOCK', int)
BAD_POSE = _pairs('MOCK_BAD_POSE', int)
NAV_STALL = _pairs('MOCK_NAV_STALL', int)
NAV_NEAR = _pairs('MOCK_NAV_NEAR', int)
PARK_FAIL = _pairs('MOCK_PARK_FAIL', int)
OBJ_W = {k: tuple(float(x) for x in v.split(':')) for k, v in _pairs('MOCK_OBJ_W', str).items()}
OBJ_REL = {x.split(':')[0]: (float(x.split(':')[1]), float(x.split(':')[2]))
           for x in os.environ.get('MOCK_OBJ_REL', '').replace(';', ',').split(',') if x.count(':') == 2}
DROP = _pairs('MOCK_DROP', int)
BATTERY = os.environ.get('MOCK_BATTERY')
BATTERY_LOW = os.environ.get('MOCK_BATTERY_LOW_AT_NAV', '')
PERSON = [(float(a), float(b)) for a, b in _pairs('MOCK_PERSON', str).items()]
_PLACES_FILE = os.environ.get('TS_PLACES') or os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'places.yaml')
with open(_PLACES_FILE) as _f:
    PLACES = yaml.safe_load(_f)


STAGE_M = float(os.environ.get('MOCK_STAGE_M', '1.0'))


def _named_points():
    """places.yaml 의 이름 붙은 점 목록 [(이름, x, y)]. Nav2 목표점이 어디인지 알아보는 데 쓴다."""
    pts = [('home', PLACES['home']), ('holder', PLACES['holder'])]
    for spot, e in (PLACES.get('holder_spots') or {}).items():
        pts.append((spot, e['approach']))
        if e.get('approach_alt'):
            pts.append((spot + '.alt', e['approach_alt']))
    for t, te in PLACES.get('tables', {}).items():
        for n, se in te['seats'].items():
            pts.append((f'table{t}_seat{n}', se['approach']))
    out = [(n, float(p['x']), float(p['y'])) for n, p in pts]
    # Nav2 도킹 (11/25): 대기 자리 = 주차 자리 뒤 1 m (BT dock.stage_m), 이름 '<서는 곳>.stage'. 막힘·제자리걸음 시험은 서는 곳 이름으로 건다
    for n, p in pts:
        if n not in ('home', 'holder') and not n.endswith('.alt'):
            yaw = math.radians(float(p.get('yaw_deg', 0.0)))
            out.append((n + '.stage', float(p['x']) - STAGE_M * math.cos(yaw), float(p['y']) - STAGE_M * math.sin(yaw)))
    return out


POINTS = _named_points()


def place_name(x, y):
    for n, px, py in POINTS:
        if math.hypot(x - px, y - py) < 0.02:
            return n
    return 'other'
rng = random.Random(int(os.environ.get('MOCK_SEED', '0')))
lock = threading.Lock()
DURATION = {'nav': 4.0, 'park': 2.0, 'dock': 2.0, 'spin': 1.0, 'align': 1.5, 'find': 2.0, 'pick': 8.0, 'place': 6.0, 'fold': 2.0}
ARM_SLOW_S = 200.0
_ids = itertools.count(1)


def fails(kind):
    with lock:
        return rng.random() < FAIL.get(kind, 0.0)


def take_hang(kind):
    with lock:
        if HANG.get(kind, 0) > 0:
            HANG[kind] -= 1
            return True
        return False


class Mock(Node):
    def __init__(self):
        super().__init__('ts_mock_servers')
        self.cb = ReentrantCallbackGroup()
        self.placed = {}          # seat -> set(items)
        self.lost = set(LOSE)
        self.at = 'home'          # 마지막으로 도착한 곳 (이름)
        self.pose_bad = {}        # 서는 자리 -> 지금 자세가 안 맞나 (MOCK_BAD_POSE)
        self.bad_left = dict(BAD_POSE)
        self.block_left = dict(BLOCK)
        self.first_find = {}      # 물건 -> 처음 찾은 시각 (MOCK_REFILL)
        self.stock = {}           # 물건 -> 남은 개수
        self.last_cand = {}       # 물건 -> 마지막 찾기의 후보 번호
        self.arm_busy = None      # 진행 중인 집기·놓기 (kind, task_id)
        self.task_results = {}    # task_id -> 끝난 결과 (같은 task_id 재요청에 그대로)
        self.task_running = set()
        self.holding = False      # 가짜 팔이 지금 쥐고 있나 (취소 뒤 접기/carry 고르기, /ts/gripper_holding)
        self.held = ''            # 쥔 물건 이름 (MOCK_DROP)
        self.nav_count = 0        # 시작한 Nav2 goal 수 (MOCK_BATTERY_LOW_AT_NAV)
        self.park_left = dict(PARK_FAIL)
        self.stall_left = dict(NAV_STALL)
        self.near_left = dict(NAV_NEAR)
        self.drop_left = dict(DROP)
        self.held_at_start = {}   # 놓기 goal 번호 -> 시작할 때 쥐고 있었나
        specs = [('nav', NavigateToPose, '/navigate_to_pose'), ('park', ParkAlongSide, '/ts/park_along_side'),
                 ('dock', DockRobot, '/dock_robot'), ('spin', Spin, '/spin'),
                 ('align', AlignToStation, '/ts/align_to_station'),
                 ('find', FindObject, '/ts/find_object'), ('pick', PickObject, '/ts/pick_object'),
                 ('place', PlaceObject, '/ts/place_object')]
        self.servers = []
        for kind, typ, name in specs:
            if ONLY and kind not in ONLY:
                continue
            self.servers.append(ActionServer(
                self, typ, name, execute_callback=lambda h, k=kind, t=typ: self.execute(k, t, h),
                goal_callback=lambda g, k=kind: self.accept(k, g),
                cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=self.cb))
        if (not ONLY or 'fold' in ONLY) and ARM != 'missing':
            self.create_service(Trigger, '/ts/fold_arm', lambda q, r: self.arm('fold', r), callback_group=self.cb)
            self.create_service(Trigger, '/ts/carry_arm', lambda q, r: self.arm('carry', r), callback_group=self.cb)
        if not ONLY or 'check' in ONLY:
            self.create_service(CheckSetting, '/ts/check_setting', self.check, callback_group=self.cb)
        if not ONLY or 'clear' in ONLY:
            for n in ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap'):
                self.create_service(ClearEntireCostmap, n, lambda q, r, n=n: self.clear(n, r), callback_group=self.cb)
        if not ONLY or 'relocalize' in ONLY:
            self.create_service(Trigger, '/ts/relocalize', lambda q, r: self.relocalize(r), callback_group=self.cb)
        if OBJ_REL:
            # 식기함 틀 물체 위치 (MOCK_OBJ_REL): 그 주문의 식기함 자리와 출발 자리를 받아 둔다 (찾기 때 바꿈)
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.furn, self.m2o, self.odom, self.start = None, None, None, None
            self.create_subscription(String, '/ts/localizer/furniture_list', self._on_furn, latched, callback_group=self.cb)
            self.create_subscription(PoseStamped, '/ts/localizer/map_to_odom', lambda m: setattr(
                self, 'm2o', (m.pose.position.x, m.pose.position.y, _yaw(m.pose.orientation))), 10, callback_group=self.cb)
            self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(
                self, 'odom', (m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation))), 10, callback_group=self.cb)
            self.create_subscription(String, '/ts/order', self._on_order, 10, callback_group=self.cb)
        self.grip_pub = self.create_publisher(Bool, '/ts/gripper_holding', 10)
        self.create_timer(0.1, lambda: self.grip_pub.publish(Bool(data=bool(self.holding))), callback_group=self.cb)
        self.batt_low = None
        if BATTERY:
            n, v = (BATTERY_LOW.split(':') + ['9.0'])[:2] if BATTERY_LOW else (None, None)
            self.batt_low = (int(n), float(v)) if n else None
            self.batt_pub = self.create_publisher(Float32, '/ts/mock_battery', 10)
            self.create_timer(0.1, self.battery_tick, callback_group=self.cb)
        knobs = {k: v for k, v in [('느린 응답', SLOW_ACCEPT), ('느린 취소', SLOW_CANCEL), ('취소 무시', IGNORE_CANCEL),
                                   ('안 끝남', HANG), ('팔', ARM), ('없음', EMPTY), ('채움', REFILL), ('나쁜 후보', BAD_CAND),
                                   ('막힘', BLOCK), ('나쁜 자세', BAD_POSE), ('제자리걸음', NAV_STALL), ('주차 실패', PARK_FAIL),
                                   ('떨어뜨림', DROP), ('배터리', BATTERY)] if v}
        # 스피커 대신 /ts/say 를 받아 적는다 (시험이 문장과 횟수를 본다).
        # 한 번에 하나씩 처리하는 그룹에 둔다. 여러 스레드가 동시에 받으면 적는 순서가 바뀔 수 있다
        self.create_subscription(String, '/ts/say', lambda m: self.get_logger().info(f'SAY t={time.time():.3f} {m.data}'),
                                 10, callback_group=MutuallyExclusiveCallbackGroup())
        if PERSON:
            self.t_start = time.monotonic()
            self.person_pub = self.create_publisher(Bool, '/ts/person_near', 10)
            self.create_timer(0.2, self.person_tick, callback_group=self.cb)
        self.get_logger().info(f'가짜 서버 준비 (시간 x{SCALE}, 실패 {FAIL or "없음"}, 빠짐 {LOSE or "없음"}, {knobs or ""})')

    def _on_furn(self, m):
        try:
            self.furn = json.loads(m.data)
        except ValueError:
            pass

    def _on_order(self, _m):
        # BT 와 같은 규칙: 출발 자리 = 주문을 받은 순간의 map 자리 (BT OrderReceived → dock.start_xy)
        if self.m2o is not None and self.odom is not None:
            c, s_ = math.cos(self.m2o[2]), math.sin(self.m2o[2])
            self.start = (self.m2o[0] + c * self.odom[0] - s_ * self.odom[1], self.m2o[1] + s_ * self.odom[0] + c * self.odom[1])

    def holder_frame(self):
        """(가운데, u 단위, v 단위, 출처) 식기함 틀. BT apply_furniture·places.yaml 의 옆면 이름에 맞춘다:
        +v = holder_s2 (출발에서 먼 긴 옆면) 쪽, +u = holder_s3 (출발에서 먼 짧은 옆면) 쪽. 모르면 None."""
        hs = [f for f in (self.furn or []) if isinstance(f, dict) and f.get('kind') == 'holder' and f.get('center')]
        if hs:
            f = hs[0]
            cx, cy, yaw = float(f['center'][0]), float(f['center'][1]), float(f['yaw'])
            u, n = (math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))
            st = self.start or (float(PLACES['home']['x']), float(PLACES['home']['y']))
            # 먼 긴 옆면 = n 쪽과 -n 쪽 중 출발에서 먼 쪽, 먼 짧은 옆면 = u 쪽과 -u 쪽 중 먼 쪽 (BT 와 같은 거리 비교)
            sv = 1.0 if (st[0] - cx) * n[0] + (st[1] - cy) * n[1] < 0 else -1.0
            su = 1.0 if (st[0] - cx) * u[0] + (st[1] - cy) * u[1] < 0 else -1.0
            return (cx, cy), (su * u[0], su * u[1]), (sv * n[0], sv * n[1]), '가구 지도'
        sp = PLACES.get('holder_spots') or {}
        if all(k in sp for k in ('holder_s1', 'holder_s2', 'holder_s3')):
            a1, a2, a3 = (sp[k]['approach'] for k in ('holder_s1', 'holder_s2', 'holder_s3'))
            cx, cy = (float(a1['x']) + float(a2['x'])) / 2, (float(a1['y']) + float(a2['y'])) / 2
            vx, vy = float(a2['x']) - cx, float(a2['y']) - cy
            nv = math.hypot(vx, vy) or 1.0
            v = (vx / nv, vy / nv)
            u = (v[1], -v[0])
            if (float(a3['x']) - cx) * u[0] + (float(a3['y']) - cy) * u[1] < 0:
                u = (-u[0], -u[1])
            return (cx, cy), u, v, 'places.yaml'
        return None

    def battery_tick(self):
        v = float(BATTERY)
        if self.batt_low and self.nav_count >= self.batt_low[0]:
            v = self.batt_low[1]
        self.batt_pub.publish(Float32(data=v))

    def relocalize(self, res):
        gid = next(_ids)
        self.motion('시작', 'reloc', gid)
        time.sleep(1.0 * SCALE)
        self.at = 'other'          # 제자리 회전으로 위치를 다시 맞춤 (도착 기록은 지움)
        res.success, res.message = True, '위치·가구 다시 찾음 (가짜)'
        self.motion('정지', 'reloc', gid, '(성공)')
        return res

    def clear(self, name, res):
        self.get_logger().info(f'CLEAR {name}')
        return res

    def person_tick(self):
        t = time.monotonic() - self.t_start
        self.person_pub.publish(Bool(data=any(a <= t < a + d for a, d in PERSON)))

    def motion(self, event, kind, gid, extra=''):
        self.get_logger().info(f'MOTION {event} {kind}#{gid} t={time.time():.3f} {extra}')

    def accept(self, kind, goal=None):
        d = SLOW_ACCEPT.get(kind, 0.0) * SCALE
        if d > 0:
            self.get_logger().info(f'[{kind}] goal 응답을 {d:.2f} s 늦게 보냄')
            time.sleep(d)
        if kind in ('pick', 'place'):
            tid = getattr(goal, 'task_id', '') if goal is not None else ''
            with lock:
                if tid and tid in self.task_results:
                    return GoalResponse.ACCEPT          # 같은 task_id: 움직이지 않고 처음 결과 (execute)
                if tid and tid in self.task_running:
                    self.motion('거절', kind, 0, f'task_id {tid} 진행 중')
                    return GoalResponse.REJECT
                if self.arm_busy is not None:
                    self.motion('거절', kind, 0, f'팔 사용 중 ({self.arm_busy[0]} {self.arm_busy[1]})')
                    return GoalResponse.REJECT
                self.arm_busy = (kind, tid)
                if tid:
                    self.task_running.add(tid)
        return GoalResponse.ACCEPT

    def feedback(self, kind, typ, handle, stage, state):
        fb = typ.Feedback()
        fb.stage, fb.state = stage, state
        handle.publish_feedback(fb)

    def execute(self, kind, typ, handle):
        if kind in ('pick', 'place'):
            tid = handle.request.task_id
            with lock:
                cached = self.task_results.get(tid) if tid else None
            if cached is not None:
                res = typ.Result()
                for k in ('success', 'holding_object', 'message', 'error_code', 'held_object_id', 'judged_by_gripper',
                          'judged_by_wrist_camera', 'judged_by_body_camera', 'gripper_position'):
                    setattr(res, k, getattr(cached, k))
                res.duplicate = True
                self.get_logger().info(f'[{kind}] task_id {tid} 재요청 → 움직이지 않고 처음 결과 (success={res.success})')
                handle.succeed()
                return res
            try:
                res = self._execute(kind, typ, handle)
            finally:
                with lock:
                    if self.arm_busy is not None and self.arm_busy[0] == kind:
                        self.arm_busy = None
                    self.task_running.discard(tid)
            with lock:
                if tid:
                    self.task_results[tid] = res
            return res
        return self._execute(kind, typ, handle)

    def _execute(self, kind, typ, handle):
        g = handle.request
        gid = next(_ids)
        what = {'nav': lambda: f'({g.pose.pose.position.x:.2f}, {g.pose.pose.position.y:.2f})',
                'park': lambda: g.station, 'dock': lambda: place_name(g.dock_pose.pose.position.x, g.dock_pose.pose.position.y),
                'spin': lambda: f'{math.degrees(g.target_yaw):+.0f}°', 'align': lambda: g.station, 'find': lambda: g.object, 'pick': lambda: g.object,
                'place': lambda: f'{g.object} → {g.seat}'}[kind]()
        hang = take_hang(kind)
        if kind == 'place':
            self.held_at_start[gid] = bool(self.holding)
        stall = False
        if kind == 'nav':
            name = place_name(g.pose.pose.position.x, g.pose.pose.position.y).replace('.stage', '')
            with lock:
                self.nav_count += 1
                if self.stall_left.get(name, 0) > 0:
                    self.stall_left[name] -= 1
                    stall = hang = True
                elif self.near_left.get(name, 0) > 0:
                    self.near_left[name] -= 1
                    stall = hang = 'near'
            if stall:
                self.get_logger().info(f'[nav] {name}: 제자리걸음 (가짜, 남은 거리가 안 줄고 안 끝남)')
        self.motion('시작', kind, gid, what + (' (스스로 안 끝남)' if hang else ''))
        drop_at = None
        if kind == 'nav' and self.holding:
            with lock:
                if self.drop_left.get(self.held, 0) > 0:
                    self.drop_left[self.held] -= 1
                    drop_at = time.monotonic() + 0.3 * DURATION['nav'] * SCALE
        t_fb = 0.0
        t_start = time.monotonic()
        end = t_start + DURATION[kind] * SCALE
        cancel_t = None
        stages = {'pick': [(0.0, 1, '다가가기'), (0.4, 2, '쥐기'), (0.55, 3, '들기'), (0.7, 4, 'carry 자세로'), (0.9, 5, '쥠 확인')],
                  'place': [(0.0, 1, '놓을 곳 위로'), (0.35, 2, '내려놓기'), (0.6, 3, '그리퍼 열기'), (0.7, 4, '위로 빠지기'), (0.85, 5, '접기')]}.get(kind, [])
        sent = 0
        while True:
            now = time.monotonic()
            if kind == 'nav' and cancel_t is None and now - t_fb >= 0.05:
                t_fb = now
                fb = NavigateToPose.Feedback()
                fb.distance_remaining = 0.05 if stall == 'near' else 1.0 if stall else max(0.0, (end - now) / (DURATION['nav'] * SCALE))
                handle.publish_feedback(fb)
            if drop_at is not None and now >= drop_at:
                drop_at = None
                self.holding = False
                self.get_logger().info(f'[nav] 운반 중 {self.held} 떨어뜨림 (가짜)')
            while sent < len(stages) and cancel_t is None and now >= t_start + stages[sent][0] * DURATION[kind] * SCALE:
                if kind == 'place' and stages[sent][1] == 3:
                    self.holding = False
                if kind == 'pick' and stages[sent][1] == 2:
                    self.holding = True
                self.feedback(kind, typ, handle, stages[sent][1], stages[sent][2])
                sent += 1
            if cancel_t is None and handle.is_cancel_requested:
                cancel_t = now
                self.motion('취소요청', kind, gid, '(무시함)' if kind in IGNORE_CANCEL else
                            (f'({SLOW_CANCEL[kind] * SCALE:.2f} s 더 움직인 뒤 멈춤)' if kind in SLOW_CANCEL else ''))
            if cancel_t is not None and kind not in IGNORE_CANCEL and now >= cancel_t + SLOW_CANCEL.get(kind, 0.0) * SCALE:
                res = typ.Result()
                if kind in ('pick', 'place'):
                    # 규칙: 멈춘 뒤 빈손이면 접기, 쥐고 있으면 그리퍼를 열지 않고 carry 자세. 그게 끝난 뒤에 canceled
                    held = self.holding
                    self.feedback(kind, typ, handle, 6, '멈춤 → ' + ('carry 자세 (쥔 채)' if held else '접기'))
                    self.get_logger().info(f'[{kind}] 취소 → 멈춤 → {"쥔 채 carry 자세" if held else "접기"}')
                    time.sleep(DURATION['fold'] * SCALE)
                    res.error_code, res.holding_object = typ.Result.ERR_CANCELED, held
                    res.held_object_id = g.object if held else ''
                    res.message = '취소됨 (' + ('쥔 채 carry 자세' if held else '접은 자세') + ')'
                handle.canceled()
                self.motion('정지', kind, gid, '(취소됨)')
                return res
            if cancel_t is None and not hang and now >= end:
                break
            time.sleep(0.02)
        res = typ.Result()
        bad = fails(kind)
        if kind == 'nav':
            full = place_name(g.pose.pose.position.x, g.pose.pose.position.y)
            name = full.replace('.stage', '')
            with lock:
                if self.block_left.get(name, 0) > 0:
                    self.block_left[name] -= 1
                    bad = True
                    self.get_logger().info(f'[nav] {name} 가는 길 막힘 (가짜, 남은 {self.block_left[name]}번)')
            if bad:
                res.error_code = 208 if name in BLOCK else 105    # 막힘 = NO_VALID_PATH, 그 밖 = FAILED_TO_MAKE_PROGRESS (진짜 Nav2 와 같은 꼴)
                handle.abort()
                self.motion('정지', kind, gid, '(abort)')
                return res
            self.arrive(full)
            if getattr(self, '_fake_base', None) is not None:
                q = g.pose.pose.orientation
                self._fake_base.place(g.pose.pose.position.x, g.pose.pose.position.y, 2 * math.atan2(q.z, q.w))
        elif kind == 'park':
            with lock:
                pf = self.park_left.get(g.station, 0) > 0
                if pf:
                    self.park_left[g.station] -= 1
            bad = bad or pf
            res.success = not bad
            res.error_code = ParkAlongSide.Result.ERR_NO_EDGE if bad else ParkAlongSide.Result.ERR_NONE
            res.gap_m, res.along_error_m, res.yaw_error_deg = (0.031, 0.01, 1.0) if not bad else (0.0, 0.0, 0.0)
            res.message = '옆면 못 찾음 (가짜)' if bad else ''
            if pf:
                self.get_logger().info(f'[park] {g.station}: 주차 실패 (가짜, 남은 {self.park_left[g.station]}번)')
        elif kind == 'dock':
            # Nav2 도킹 (11/25). 주차 자리 이름은 places.yaml approach 와 맞춰 본다. MOCK_PARK_FAIL 을 같이 쓴다
            name = place_name(g.dock_pose.pose.position.x, g.dock_pose.pose.position.y)
            with lock:
                pf = self.park_left.get(name, 0) > 0
                if pf:
                    self.park_left[name] -= 1
            bad = bad or pf
            res.success = not bad
            res.error_code = 905 if bad else 0
            if pf:
                self.get_logger().info(f'[dock] {name}: 도킹 실패 (가짜, 남은 {self.park_left[name]}번)')
            if not bad:
                self.arrive(name)
        elif kind == 'spin':
            pass
        elif kind == 'align':
            res.success, res.distance_error_m, res.angle_error_deg = not bad, 0.012, 1.5
        elif kind == 'find':
            item = g.object
            total = self.stock_of(item)
            if item in EMPTY:
                t0 = self.first_find.setdefault(item, time.monotonic())
                if item in REFILL and time.monotonic() >= t0 + REFILL[item] * SCALE:
                    EMPTY.discard(item)
                    self.get_logger().info(f'[find] {item} 채워짐 (가짜)')
                else:
                    total = 0
            res.candidates_total = total
            res.item_absent = total == 0
            if not bad and not res.item_absent and g.candidate_index >= total:
                bad = True
                res.message = f'후보 {g.candidate_index}번 없음 (후보 {total}개)'
            res.found = not bad and not res.item_absent
            self.last_cand[item] = g.candidate_index
            res.confidence = 0.85 if res.found else 0.0
            res.pose.header.frame_id = 'base_link'
            res.pose.pose.position.x, res.pose.pose.position.z = 0.22, 0.05
            spot = (PLACES.get('holder_spots') or {}).get(self.at)
            hf = self.holder_frame() if item in OBJ_REL else None
            if hf is not None:
                (cx, cy), u, v, src = hf
                du, dv = OBJ_REL[item]
                res.pose.header.frame_id = 'map'
                res.pose.pose.position.x, res.pose.pose.position.y = cx + du * u[0] + dv * v[0], cy + du * u[1] + dv * v[1]
                self.get_logger().info(f'[find] {item} 식기함 틀 (u {du:+.2f}, v {dv:+.2f}) → map ({res.pose.pose.position.x:.2f}, '
                                       f'{res.pose.pose.position.y:.2f}) (식기함 {src} 가운데 ({cx:.2f}, {cy:.2f}))')
            elif item in OBJ_W and spot:
                a = spot['approach']
                yaw = math.radians(float(a.get('yaw_deg', 0.0)))
                dx, dy = OBJ_W[item][0] - float(a['x']), OBJ_W[item][1] - float(a['y'])
                res.pose.pose.position.x = math.cos(yaw) * dx + math.sin(yaw) * dy
                res.pose.pose.position.y = -math.sin(yaw) * dx + math.cos(yaw) * dy
                self.get_logger().info(f'[find] {item} 는 {self.at} 기준 앞 {res.pose.pose.position.x:+.2f} m, 왼쪽 {res.pose.pose.position.y:+.2f} m')
                # 손목 노드처럼 닿는지 알림: 판 안쪽 깊이 (왼쪽 거리 - 반폭 0.11 - 간격 0.03) 16 cm 이하이고 앞뒤가 옆면 안
                lim = float(spot.get('side_len_m', 0.6)) / 2 - 0.05
                ok_ = res.pose.pose.position.y - 0.14 <= 0.16 and abs(res.pose.pose.position.x) <= lim
                res.message = 'reach=ok' if ok_ else 'reach=no'
                self.reach_no = None if ok_ else (OBJ_W[item][0], OBJ_W[item][1])
            if not res.found:
                res.message = res.message or ('식기함에 없음' if res.item_absent else '후보 없음')
                bad = True
        elif kind == 'pick':
            why = None
            if self.pose_bad.get(self.at):
                why = f'{self.at} 에서 자세가 안 맞아 못 집음 (가짜)'
            elif self.last_cand.get(g.object, 0) in BAD_CAND.get(g.object, set()):
                why = f'후보 {self.last_cand.get(g.object, 0)}번은 집을 수 없음 (가짜)'
            elif getattr(self, 'reach_no', None) is not None:
                why = 'target_map=(%.3f, %.3f) 팔이 닿지 않음: need_move {"along_x_m": null} (가짜)' % self.reach_no
                res.message = why
            if why:
                self.get_logger().info(f'[pick] {why}')
                bad = True
            hold_fail = not bad and fails('pick_hold')
            res.success = not bad and not hold_fail
            if res.success:
                with lock:
                    self.stock[g.object] = self.stock_of(g.object) - 1
            res.holding_object = not bad
            self.holding = res.holding_object
            self.held = g.object if res.holding_object else ''
            res.message = '' if res.success else (why or '그리퍼 끝까지 닫힘 (빈손)' if bad else '쥐었지만 이동 자세로 못 감')
            res.error_code = (PickObject.Result.ERR_NONE if res.success else
                              PickObject.Result.ERR_EMPTY_GRASP if bad else PickObject.Result.ERR_INTERNAL)
            res.held_object_id = g.object if res.holding_object else ''
            res.judged_by_gripper, res.gripper_position = True, 0.40 if res.holding_object else -0.14
            bad = bad or hold_fail
        elif kind == 'place' and not self.held_at_start.get(gid, True):
            # 쥔 것이 없는데 놓으라고 함 (떨어뜨린 뒤): 규칙대로 ERR_NOT_HOLDING
            res.success, res.holding_object, res.error_code = False, False, PlaceObject.Result.ERR_NOT_HOLDING
            res.message, bad = '시작할 때 쥐고 있지 않음', True
        elif kind == 'place':
            drop_fail = not bad and fails('place_drop')
            res.success = not bad and not drop_fail
            res.holding_object = bad                     # 놓기 전 실패면 아직 쥐고 있음
            self.holding = res.holding_object
            res.message = '' if res.success else ('놓을 곳 막힘, 그리퍼 안 엶' if bad else '놓았지만 방향 틀림')
            res.error_code = (PlaceObject.Result.ERR_NONE if res.success else
                              PlaceObject.Result.ERR_COLLISION if bad else PlaceObject.Result.ERR_PLACED_WRONG)
            res.held_object_id = g.object if res.holding_object else ''
            res.judged_by_gripper, res.gripper_position = True, 0.40 if res.holding_object else 1.39
            if res.success:
                self.placed.setdefault(g.seat, set()).add(g.object)
            bad = bad or drop_fail
        handle.succeed()
        self.motion('정지', kind, gid, '(실패)' if bad else '(성공)')
        return res

    def stock_of(self, item):
        return self.stock.setdefault(item, STOCK.get(item, 4))

    def arrive(self, name):
        """도착 기록. MOCK_BAD_POSE: 보통으로 도착하면 처음 N 번은 자세가 안 맞고, 경유점을 들렀다 오면 맞는다."""
        prev = self.at
        if name in BAD_POSE and prev != name:
            if prev in (name + '.alt', 'other'):
                self.pose_bad[name] = False
                self.get_logger().info(f'[nav] {name}: 경유점({prev})을 들렀다가 다시 들어옴 → 자세 맞음 (가짜)')
            elif self.bad_left.get(name, 0) > 0:
                self.bad_left[name] -= 1
                self.pose_bad[name] = True
                self.get_logger().info(f'[nav] {name}: 도착했지만 자세가 안 맞음 (가짜, 남은 {self.bad_left[name]}번)')
            else:
                self.pose_bad[name] = False
        self.at = name

    def arm(self, kind, res):
        gid = next(_ids)
        self.motion('시작', kind, gid)
        if ARM == 'slow':
            self.get_logger().info(f'[{kind}] 아주 오래 걸림 ({ARM_SLOW_S * SCALE:.0f} s)')
            time.sleep(ARM_SLOW_S * SCALE)
        else:
            time.sleep(DURATION['fold'] * SCALE)
        if ARM == 'fail':
            res.success, res.message = False, '관절 과부하 (가짜)'
        else:
            res.success, res.message = True, '이동 자세' if kind == 'fold' else '쥔 채 이동 자세'
        self.motion('정지', kind, gid, '(성공)' if res.success else '(실패)')
        return res

    def check(self, req, res):
        have = set(self.placed.get(req.seat, set()))
        for x in list(self.lost):
            item, seat = x.split('@')
            if seat == req.seat and item in have:
                have.discard(item)
                self.placed[req.seat].discard(item)
                self.lost.discard(x)
        res.missing = [it for it in req.expected if it not in have]
        res.complete = not res.missing
        self.get_logger().info(f'[check] {req.seat}: 빠진 것 {res.missing or "없음"}')
        return res


class FakeBase:
    """12/11 우리 단순 도킹 제어기 (dock.ctrl simple) 시험용 바퀴·라이다 흉내 (map = odom).
    흉내 이동이 끝나면 그 자리에 놓고, /cmd_vel_nav 를 적분해 /odometry/filtered 를 낸다. /ts/dock/expected 가 오면 그 자리를
    /detected_dock_pose 로 낸다. MOCK_PARK_FAIL 인 자리는 감지를 안 보내 도킹이 실패한다. MOTION dock 시작·정지를 DockRobot 흉내처럼 적는다.
    MOCK_DOCK_LAT: 접근 시작 때 로봇을 가구 쪽 (+) 으로 이만큼 옮김 (후진 보정 시험)."""

    RATE = max(1.0, min(3.0, 1.0 / max(SCALE, 1e-3)))     # 흉내 동작 시간 (MOCK_TIME) 처럼 빨리 감기 (최대 3배)

    def __init__(self, owner):
        from rclpy.executors import SingleThreadedExecutor
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        # 흉내 동작 (잠자며 도는 콜백) 에 밀리지 않게 자기 노드·스레드를 쓴다
        node = rclpy.create_node('ts_fake_base')
        self.node, self.own, self.P, self.O = owner, node, PoseStamped, Odometry
        self.gid = None
        self.x = self.y = self.h = self.v = self.w = 0.0
        self.t_cmd, self.t, self.dock, self.active = 0.0, time.monotonic(), None, None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Twist, '/cmd_vel_nav', self.on_cmd, 10)
        node.create_subscription(PoseStamped, '/ts/dock/expected', self.on_expected, latched)
        self.odom = node.create_publisher(Odometry, '/odometry/filtered', 10)
        self.det = node.create_publisher(PoseStamped, 'detected_dock_pose', 10)
        self.m2o = node.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
        self.k = 0
        node.create_timer(0.05, self.tick)
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()

    def place(self, x, y, h):
        self.x, self.y, self.h, self.v, self.w = x, y, h, 0.0, 0.0

    def on_cmd(self, m):
        self.v, self.w, self.t_cmd = m.linear.x, m.angular.z, time.monotonic()
        if self.active:                                     # 움직이다가 0 이 오면 도킹이 끝난 것 (BT 가 섬: 성공·취소·실패)
            if m.linear.x or m.angular.z:
                self.moved = True
            elif self.moved:
                self.stop_dock('(멈춤)')

    def stop_dock(self, why):
        gid, name = self.active
        self.active = None
        dx, dy, h = self.dock
        if (self.x - dx) * math.cos(h) + (self.y - dy) * math.sin(h) >= -0.06:
            self.node.arrive(name)
            why = '(성공)'
        self.node.motion('정지', 'dock', gid, why)

    def on_expected(self, m):
        x, y = m.pose.position.x, m.pose.position.y
        h = 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)
        name = place_name(x, y)
        if self.active:
            self.stop_dock('(새 요청)')
        gid = next(_ids)
        self.node.motion('시작', 'dock', gid, name)
        bad = fails('dock')                                 # DockRobot 흉내처럼 무작위 실패 순서를 하나 씀
        with lock:
            pf = self.node.park_left.get(name, 0) > 0
            if pf:
                self.node.park_left[name] -= 1
        if pf or bad:
            self.dock, self.active = None, None
            self.node.get_logger().info(f'[dock] {name}: 도킹 실패 (가짜, 남은 {self.node.park_left[name]}번)')
            self.node.motion('정지', 'dock', gid, '(실패)')
            return
        lat = float(os.environ.get('MOCK_DOCK_LAT', '0'))
        if lat:
            self.x, self.y = self.x - lat * math.sin(h), self.y + lat * math.cos(h)
        self.dock, self.active, self.moved = (x, y, h), (gid, name), False

    def tick(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        if now - self.t_cmd < 0.3:
            dt *= self.RATE
            self.x += self.v * dt * math.cos(self.h)
            self.y += self.v * dt * math.sin(self.h)
            self.h += self.w * dt
        o = self.O()
        o.header.stamp = self.own.get_clock().now().to_msg()
        o.header.frame_id = 'odom'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.h / 2), math.cos(self.h / 2)
        self.odom.publish(o)
        m = self.P()
        m.header.frame_id = 'map'
        m.pose.orientation.w = 1.0
        self.m2o.publish(m)
        if self.active:
            dx, dy, h = self.dock
            if (self.x - dx) * math.cos(h) + (self.y - dy) * math.sin(h) >= -0.012:
                self.stop_dock('(성공)')
        self.k += 1
        if self.dock and self.k % 2 == 0:
            d = self.P()
            d.header.frame_id = 'odom'
            d.pose.position.x, d.pose.position.y = self.dock[0], self.dock[1]
            d.pose.orientation.z, d.pose.orientation.w = math.sin(self.dock[2] / 2), math.cos(self.dock[2] / 2)
            self.det.publish(d)


def main():
    rclpy.init()
    node = Mock()
    if not ONLY or 'dock' in ONLY:
        node._fake_base = FakeBase(node)
    # 실물에서 켜져 있는 것을 바로 알아보게 크게 남긴다 (11/26: 실물 LIMO 에서 흉내 팔 서버가 같이 켜졌음)
    node.get_logger().warning('##### 흉내 서버 (mock_servers.py) 켜짐: %s — 진짜 로봇·팔이 아님 #####' % (','.join(sorted(ONLY)) if ONLY else '전부'))
    ex = MultiThreadedExecutor(num_threads=8)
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
