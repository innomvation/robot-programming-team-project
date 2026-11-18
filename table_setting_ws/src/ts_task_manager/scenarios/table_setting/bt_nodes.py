"""자리 세팅 BT 노드 (py_bt_ros 시나리오).

흐름: 주문 받기 → (물건 × 자리) 작업마다 [시도 계획 → 식기함 앞 이동 → 맞추기 → 찾기 → 집기 → 자리 앞 이동 → 맞추기 → 놓기]
      → 작업 결과마다 남은 작업 다시 짜기 (리플랜) → 완료 확인 → 빠진 것만 다시 → 홈 복귀.
안전: 움직이는 명령은 앞 동작이 멈춘 것을 확인한 뒤에만 보낸다 ("정지 보장" 절). 리플랜은 이 규칙과 중단 규칙을 바꾸지 않는다.
각 단계는 ROS 액션/서비스를 부르기만 한다. 실제 기능은 서버 쪽(김정후·권혁신)이 만들고, 지금은 scripts/mock_servers.py 가 대신한다.
인터페이스: ts_interfaces (액션 FindObject, PickObject, PlaceObject, AlignToStation / 서비스 CheckSetting), Nav2 NavigateToPose,
std_srvs/Trigger (/ts/fold_arm). 숫자·이름은 config.yaml 의 table_setting 아래에서 바꾼다 (상수로 박지 않는다).
"""

import itertools
import json
import math
import os
import re
import threading
import time
from datetime import datetime
from copy import deepcopy

import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from ts_interfaces.action import AlignToStation
# 액션 타입 이름이 BT 노드 이름(FindObject 등)과 겹쳐서 끝에 _ 를 붙여 가져온다
from ts_interfaces.action import FindObject as FindObject_
from ts_interfaces.action import PickObject as PickObject_
from ts_interfaces.action import PlaceObject as PlaceObject_
from ts_interfaces.srv import CheckSetting

from modules.base_bt_nodes import (  # noqa: F401  (XML에서 이름으로 찾는다)
    AlwaysFailure,
    AlwaysSuccess,
    BTNodeList,
    Fallback,
    Node,
    Parallel,
    ReactiveFallback,
    ReactiveSequence,
    Sequence,
    Status,
)
from modules.base_bt_nodes_ros import ActionWithROSAction
from modules.utils import config

BTNodeList.ACTION_NODES.extend([
    'GoTo', 'Align', 'FindObject', 'PickObject', 'PlaceObject', 'SafeArm', 'CheckAndRequeue', 'ReportDone',
    'PlanAttempt', 'Replan',
])
BTNodeList.CONDITION_NODES.extend(['OrderReceived', 'BatteryOk', 'Holding'])
BTNodeList.DECORATOR_NODES.extend(['ForceSuccess'])
# ForEachTask 는 자식이 2개(작업 하나 서브트리, Replan)라 제어 노드로 등록한다 (데코레이터는 자식 1개만 받는다)
BTNodeList.CONTROL_NODES.extend(['ForEachTask'])

HERE = os.path.dirname(os.path.realpath(__file__))
DEFAULTS = {
    'places_file': os.path.join(HERE, '..', '..', 'config', 'places.yaml'),
    'items': ['cup'],                      # 우선순위 순서 (피드백 11: plate → cup → spoon → chopsticks)
    'max_attempts': 3,                     # 작업 하나를 몇 번까지 해 보나 (실패하면 건너뛰고 다음 작업). 시도마다 방법을 바꾼다 (replan)
    'recheck_rounds': 1,                   # 완료 확인 뒤 빠진 것을 다시 가져오는 횟수
    'use_align': True,                     # 마지막 맞추기 (AlignToStation) 사용
    # 물건별 식기함 앞 서는 자리 (ADR-9 6번: holder_a = 접시 자리, holder_b = 컵·수저 자리). places.yaml 에 holder_spots 가 없으면 holder 하나를 쓴다
    'item_spot': {'plate': 'holder_a',
                  'cup': 'holder_b',       # 11/16 팀장 확정
                  'spoon': 'holder_b', 'chopsticks': 'holder_b'},
    # 리플랜 = 실패 원인에 따라 다음 시도를 다르게 하고, 남은 작업 순서를 다시 짠다 (README "리플랜"). Nav2 경로 재계획과는 다르다
    'replan': {
        'enabled': True,                   # false (또는 환경 변수 TS_REPLAN=0) 면 예전 방식: 같은 방법으로 다시, 순서 고정
        'order': 'seat_first',             # seat_first: 한 자리를 다 차리고 다음 자리 (기본, 11/18 팀장) | item_first: 접시를 자리마다 → 컵 → …
        # 실패한 단계 → 다음 시도에 쓸 방법 (앞에서부터, 이 작업에서 이미 쓴 방법은 건너뜀. 다 썼으면 normal)
        'strategies': {
            'find': ['reapproach', 'next_candidate'], 'pick': ['reapproach', 'next_candidate'],
            'align_holder': ['reapproach', 'alt_approach'], 'nav_holder': ['alt_approach', 'reapproach'],
        },
        'backoff_m': 0.30,                 # approach_alt 가 없을 때 서는 방향 반대로 이만큼 물러났다가 다시 들어온다 (확인 필요: 식기함 앞 공간)
        'empty_after': 2,                  # 식기함에 없다는 보고가 이 횟수면 "비었음"으로 보고 그 물건을 맨 뒤로 미룬다
        'seat_block_after': 2,             # 자리로 가는 이동·맞추기가 이 횟수 실패하면 "막힘"으로 보고 그 자리를 뒤로 미룬다
        'recheck_attempts': 1,             # 완료 확인에서 빠졌다고 나온 작업에 줄 시도 횟수 (안 쓴 방법부터)
        'time_budget_s': None,             # 주문 하나에 쓸 시간 (초). 넘을 것 같으면 우선순위 낮은 물건부터 뺀다. None 이면 안 봄
        'home_reserve_s': 20.0,            # 시간 계산 때 홈 복귀에 남겨 둘 시간 (확인 필요)
        'battery_drop_v': None,            # 이 전압 아래면 남은 작업을 빼고 홈으로 (battery_min_v 보다 높게). None 이면 안 봄
        'rules': {'empty': True, 'seat': True, 'budget': True, 'requeue': True},   # 규칙별 켜기/끄기
    },
    'battery_topic': None,                 # 예: /battery_voltage (std_msgs/Float32). None 이면 확인 안 함 (토픽 확인 필요)
    'battery_min_v': 10.0,                 # LIMO는 9.4 V 에서 꺼진다
    'server_wait_s': 5.0,                  # 서버가 이 시간 안에 안 뜨면 실패
    'timeouts_s': {'nav': 120.0, 'align': 30.0, 'find': 30.0, 'pick': 45.0, 'place': 45.0, 'fold': 20.0, 'carry': 20.0, 'check': 15.0},
    # 취소(cancel)를 보낸 뒤 서버가 "멈췄다"(goal 이 끝난 상태)고 알려 줄 때까지 기다리는 최대 시간.
    # 이 안에 확인이 안 오면 중단하고 사람을 부른다. 실제 서버가 멈추는 데 걸리는 시간은 확인 필요
    'stop_confirm_timeout_s': 5.0,
    'names': {
        'order': '/ts/order', 'status': '/ts/status', 'nav': '/navigate_to_pose', 'align': '/ts/align_to_station',
        'find': '/ts/find_object', 'pick': '/ts/pick_object', 'place': '/ts/place_object',
        'fold': '/ts/fold_arm', 'carry': '/ts/carry_arm', 'check': '/ts/check_setting',
        'say': '/ts/say',                  # 스피커로 말할 문장 (std_msgs/String). ts_voice 의 say_node 가 받아 소리로 낸다
        'human_ok': '/ts/human_ok',        # 사람이 로봇을 확인했다는 신호 (std_msgs/String, 내용 상관없음). 중단 잠금을 푼다
    },
    # 스피커 안내 문장 (docs/design/speaker.md 표). /ts/say 로 한 번씩 보낸다. 빈 문자열이면 그 안내는 말하지 않는다.
    # {table} = 테이블 번호, {people} = 인원. 인원은 주문의 자리 수와 같다 ("1 2" = 1번 테이블 2자리 = 2명)
    'speech': {
        'order_ok': '{table}번 테이블 {people}명 세팅 주문을 확인했습니다.',   # 주문을 받아들였을 때
        'start': '{table}번 테이블 세팅을 시작합니다.',                    # 바로 이어서 작업을 시작할 때
        'done': '{table}번 테이블 세팅을 완료했습니다.',                   # 모든 자리를 다 놓았고 중단이 없을 때만
        'person_near': '사람이 가까이에 있습니다. 잠시 멈추겠습니다.',       # person_near_topic 이 false → true 로 바뀔 때 한 번
    },
    # 사람 가까이 신호 (std_msgs/Bool). 아직 사람 감지 기능이 없어 기본은 꺼짐 (None). 감지가 생기면 그 토픽 이름을 넣는다.
    # BT 는 이 신호로 말만 한다. 실제 정지는 주행 제어가 맡는다 (음성이 안 나와도 정지는 그대로)
    'person_near_topic': None,
    'item_names': {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'},   # 말할 때 쓰는 이름
    'stage_names': {'nav': '이동', 'align': '맞추기', 'find': '찾기', 'pick': '집기', 'place': '놓기',
                    'fold': '팔 접기', 'carry': '쥔 채 이동 자세'},
    'log_dir': '~/.ros/ts_runs',           # 주문마다 결과 한 줄을 runs.jsonl 에 남긴다 (성공률·시간·도움 횟수 집계용). None 이면 안 남김
                                           # 시험 때는 TS_LOG_DIR 환경 변수로 다른 폴더를 쓴다 (~/.ros/ts_runs 를 더럽히지 않게)
    # 자체 채점표 (RoboCup@Home Set the Table 채점표를 참고해 정한 임시 점수. docs/design/evaluation.md)
    'score': {'pick': 50, 'place': 100, 'all_bonus': 250, 'help': -100, 'drop': -40},
}


def _merge(dst, src):
    """설정 덮어쓰기. 사전(dict)은 안쪽까지 합치고, 나머지는 바꾼다."""
    for k, v in (src or {}).items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = v
    return dst


def _cfg():
    c = deepcopy(DEFAULTS)
    _merge(c, config.get('table_setting') or {})
    if os.environ.get('TS_CFG'):               # 시험용: TS_CFG='{"timeouts_s": {"pick": 2}}' (JSON, config.yaml 위에 덮어씀)
        _merge(c, json.loads(os.environ['TS_CFG']))
    if os.environ.get('TS_ITEMS'):             # 시험용: TS_ITEMS=plate,cup
        c['items'] = [x for x in os.environ['TS_ITEMS'].split(',') if x]
    if os.environ.get('TS_LOG_DIR'):           # 시험용: 결과 기록 폴더
        c['log_dir'] = os.environ['TS_LOG_DIR']
    if os.environ.get('TS_REPLAN') is not None:   # A/B 시험용: TS_REPLAN=0 이면 리플랜 끔
        c['replan']['enabled'] = os.environ['TS_REPLAN'] not in ('0', 'false', 'False', '')
    if not os.path.isabs(c['places_file']):
        c['places_file'] = os.path.join(HERE, c['places_file'])
    return c


CFG = _cfg()
with open(os.environ.get('TS_PLACES') or CFG['places_file']) as f:
    PLACES = yaml.safe_load(f)

_status_pub = None


def say(agent, text, level='info'):
    """로그 + /ts/status 로 진행 상황 한 줄."""
    global _status_pub
    node = agent.ros_bridge.node
    if _status_pub is None:
        _status_pub = node.create_publisher(String, CFG['names']['status'], 10)
    log = node.get_logger()
    # rclpy 는 한 줄(호출 위치)에서 심각도를 바꾸면 에러를 내서 심각도마다 따로 부른다
    if level == 'error':
        log.error(text)
    elif level == 'warn':
        log.warning(text)
    else:
        log.info(text)
    _status_pub.publish(String(data=text))


_say_pub = None


def speak(agent, text, level='info', tag='안내'):
    """스피커로 말할 문장을 /ts/say 로 한 번 보내고, 같은 내용을 로그에도 남긴다.
    /ts/say 는 전달 확인이 없다. 그래서 안전 동작은 이 함수의 결과에 기대지 않는다."""
    global _say_pub
    if _say_pub is None:
        _say_pub = agent.ros_bridge.node.create_publisher(String, CFG['names']['say'], 10)
    _say_pub.publish(String(data=text))
    say(agent, f'{tag}: {text}', level)


def announce(agent, key, **values):
    """config 의 speech[key] 문장에 값을 넣어 말한다. 문장이 비어 있으면 말하지 않는다."""
    tmpl = (CFG.get('speech') or {}).get(key)
    if not tmpl:
        return
    try:
        text = tmpl.format(**values)
    except (KeyError, IndexError, ValueError) as e:
        say(agent, f'안내 문장 설정이 틀림 ({key}: {e}) → 말하지 않음', 'warn')
        return
    speak(agent, text)


_person_sub = None


def watch_person_near(agent):
    """사람 가까이 신호를 듣는 자리. person_near_topic 이 없으면 아무것도 하지 않는다.
    true 가 계속 들어와도 false → true 로 바뀐 순간(진입)에만 한 번 말한다. 멈추는 동작은 하지 않는다."""
    global _person_sub
    topic = CFG.get('person_near_topic')
    if not topic or _person_sub is not None:
        return
    state = {'near': False}

    def on_msg(msg):
        if msg.data and not state['near']:
            announce(agent, 'person_near')
        state['near'] = bool(msg.data)

    _person_sub = agent.ros_bridge.node.create_subscription(Bool, topic, on_msg, 10)


def ko_item(item):
    return CFG['item_names'].get(item, item)


def ko_seat(seat):
    m = re.fullmatch(r'table(\d+)_seat(\d+)', seat or '')
    return f'{m.group(1)}번 테이블 {m.group(2)}번 자리' if m else str(seat)


def ask_help(agent, bb, text):
    """사람에게 도움 요청. 무엇이 안 됐고 무엇을 해 주면 되는지 한 문장으로 말한다 (스피커용 /ts/say + 로그).
    요청 횟수는 blackboard['helps'] 에 쌓여 결과 기록과 점수에 들어간다."""
    bb.setdefault('helps', []).append(text)
    speak(agent, text, 'error', '도움 요청')


def make_pose(p, frame=None):
    msg = PoseStamped()
    msg.header.frame_id = frame or PLACES.get('frame', 'map')
    msg.pose.position.x = float(p['x'])
    msg.pose.position.y = float(p['y'])
    yaw = math.radians(float(p.get('yaw_deg', 0.0)))
    msg.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.orientation.w = math.cos(yaw / 2)
    return msg


def seat_entry(seat):
    m = re.fullmatch(r'table(\d+)_seat(\d+)', seat)
    return PLACES['tables'][int(m.group(1))]['seats'][int(m.group(2))]


def ko_stage(key):
    return CFG['stage_names'].get(key, key)


# ---------------------------------------------------------------- 정지 보장 (동작 잠금) ------------------------------------------
# 결론: 로봇을 움직이는 명령(주행·맞추기·찾기·집기·놓기·팔 접기)은 한 번에 하나만 보낸다. 앞 명령이 "끝났다"는 확인을
#       서버에서 받기 전에는 다음 명령을 보내지 않는다. 확인이 끝내 안 오면 중단하고 사람을 부른다.
# 어떻게:
#  1. 명령을 보낼 때 MOTION.begin() 으로 표(token)를 하나 받는다. 표가 하나라도 안 끝났으면 다른 노드는 명령을 못 보내고 기다린다.
#  2. 시간 초과·상위 단계 중단(halt) 때는 MOTION.request_stop() 으로 취소를 보내고, 그 표는 "멈추는 중"이 된다.
#     표는 서버가 goal 의 끝 상태(취소됨·실패·성공 결과)를 돌려줘야 지워진다. 취소를 보냈다는 것만으로는 지우지 않는다.
#  3. goal 응답(받아들임)이 늦게 와서, 이미 포기한 goal 의 핸들이 나중에 도착하면 그 자리에서 바로 취소하고 끝날 때까지 지켜본다.
#     응답은 표 번호로 찾아가므로 옛 goal 의 응답이 새 goal 이나 노드 상태를 바꾸지 못한다 (노드 상태는 BT tick 에서만 바꾼다).
#  4. "멈추는 중"인 표가 stop_confirm_timeout_s 안에 안 끝나면 bb['abort'] 를 남기고 잠금(LATCH)을 건다.
#     잠금이 걸리면 어떤 노드도 움직이는 명령을 보내지 않는다 (팔 정리·주행·다시 시도 모두). 사람이 /ts/human_ok 를 보내야 풀린다.
# halt() 는 프레임워크에서 동기(바로 끝나야 함)라서 그 안에서 기다릴 수 없다. 그래서 기다림은 "다음에 움직이려는 노드"가 한다.

LATCH = {'reason': None, 'kind': None}   # 사람 확인 전까지 모든 동작을 막는 잠금 (정지 확인 실패, 팔 정리 실패)


def latch(kind, reason):
    if not LATCH['reason']:
        LATCH.update(kind=kind, reason=reason)


def blocked_reason(bb):
    """움직이는 명령을 보내면 안 되는 이유 (없으면 None)."""
    if LATCH['reason']:
        return LATCH['reason']
    if bb.get('arm_state') == 'unknown':
        return '팔 상태 모름'
    return None


class MotionLock:
    def __init__(self):
        self._lock = threading.RLock()
        self._entries = {}       # token -> 표 (dict)
        self._next = 0
        self._events = []        # 콜백 스레드에서 생긴 일. BT tick 에서 say() 로 내보낸다 (로그 함수를 한 곳에서만 부르려고)

    def begin(self, name, key, kind='action'):
        with self._lock:
            self._next += 1
            tk = self._next
            self._entries[tk] = {'name': name, 'key': key, 'kind': kind, 'handle': None, 'result_future': None,
                                 'future': None, 'rejected': False, 'done': False, 'status': None, 'result': None,
                                 'stopping': False, 't_stop': None, 'stuck': False, 'owned': True}
            return tk

    def get(self, tk):
        with self._lock:
            e = self._entries.get(tk)
            if e is not None:
                self._check(e)
            return e

    def _check(self, e):
        if e['done']:
            return True
        if e['rejected']:
            e['done'] = True
        elif e['result_future'] is not None and e['result_future'].done():
            r = e['result_future'].result()
            e['status'], e['result'] = (r.status, r.result) if r is not None else (None, None)
            e['done'] = True
        elif e['kind'] == 'service' and e['future'] is not None and e['future'].done():
            e['done'] = True
        return e['done']

    def on_goal_response(self, tk, future):
        """goal 응답 콜백 (ROS 스레드). 노드 상태는 건드리지 않고 표만 고친다."""
        cancel = None
        with self._lock:
            e = self._entries.get(tk)
            try:
                handle = future.result()
            except Exception as ex:  # noqa: BLE001
                handle = None
                self._events.append(('warn', f'{e["name"] if e else tk}: goal 응답 오류 {ex}'))
            if e is None:
                return
            if handle is None or not handle.accepted:
                e['rejected'] = True
                return
            e['handle'] = handle
            e['result_future'] = handle.get_result_async()
            if e['stopping']:
                # 이미 포기한 goal 의 응답이 늦게 왔다 → 바로 취소하고 끝날 때까지 지켜본다
                cancel = handle
                self._events.append(('warn', f'{e["name"]}: 포기한 뒤에 goal 응답이 늦게 옴 → 바로 취소'))
        if cancel is not None:
            cancel.cancel_goal_async()

    def attach_future(self, tk, future):
        with self._lock:
            self._entries[tk]['future'] = future

    def request_stop(self, tk, why):
        """취소를 보내고 '멈추는 중'으로 둔다. 표는 서버가 끝 상태를 알려 줄 때 지워진다."""
        cancel = None
        with self._lock:
            e = self._entries.get(tk)
            if e is None or self._check(e) or e['stopping']:
                return
            e['stopping'], e['t_stop'] = True, time.monotonic()
            if e['handle'] is not None:
                cancel = e['handle']
                self._events.append(('warn', f'{e["name"]}: 정지 요청 ({why}) — 멈춤 확인 전에는 다음 동작을 보내지 않음'))
            elif e['kind'] == 'action':
                self._events.append(('warn', f'{e["name"]}: 정지 요청 ({why}) — goal 응답이 아직 없음. 오면 바로 취소'))
            else:
                self._events.append(('warn', f'{e["name"]}: 서비스는 취소할 수 없어 끝날 때까지 기다림 ({why})'))
        if cancel is not None:
            cancel.cancel_goal_async()

    def release(self, tk, owned=False):
        """노드가 표를 놓는다. 끝난 표는 지우고, 안 끝난 표는 주인 없이 '멈추는 중'으로 남긴다."""
        with self._lock:
            e = self._entries.get(tk)
            if e is None:
                return
            if self._check(e):
                del self._entries[tk]
            else:
                e['owned'] = owned

    def busy(self, exclude=None):
        """끝나지 않은 동작 이름 목록 (있으면 새 동작을 보내지 않는다)."""
        with self._lock:
            names = []
            for tk, e in list(self._entries.items()):
                if tk == exclude:
                    continue
                if self._check(e) and not e['owned']:
                    self._events.append(('info', f'{e["name"]}: 멈춤 확인됨 (상태 {e["status"]})'))
                    del self._entries[tk]
                    continue
                if not e['done']:
                    names.append(e['name'])
            return names

    def poll(self, agent, bb):
        """BT tick 에서 부른다: 콜백 소식을 로그로 내보내고, 정지 확인 시간을 넘긴 표가 있으면 중단·잠금."""
        self.busy()
        limit = float(CFG['stop_confirm_timeout_s'])
        stuck = []
        with self._lock:
            ev, self._events = self._events, []
            for e in self._entries.values():
                if e['stopping'] and not e['done'] and not e['stuck'] and time.monotonic() - e['t_stop'] > limit:
                    e['stuck'] = True
                    stuck.append(e)
        for level, text in ev:
            say(agent, text, level)
        for e in stuck:
            msg = f'{ko_stage(e["key"])} 정지 확인 실패 — 사람 확인'
            say(agent, f'{e["name"]}: 취소 뒤 {limit:.0f} s 안에 멈춤 확인이 안 옴 → 모든 동작 잠금, 제자리 정지', 'error')
            if not LATCH['reason']:
                bb['abort'], bb['abort_kind'] = msg, 'stuck'
                latch('stuck', msg)
            if e['key'] in ('find', 'pick', 'place', 'fold', 'carry'):
                bb['arm_state'] = 'unknown'
            if e['key'] in ('pick', 'place', 'carry'):
                bb['holding'] = None

    def is_stuck(self, tk):
        with self._lock:
            e = self._entries.get(tk)
            return bool(e and e['stuck'])

    def clear(self):
        with self._lock:
            self._entries.clear()


MOTION = MotionLock()


def wait_for_motion_slot(node, agent, bb, exclude=None):
    """움직이는 명령을 보내도 되나. 안 되면 이유를 한 번 말하고 False (노드는 RUNNING 으로 기다린다)."""
    busy = MOTION.busy(exclude)
    if busy:
        if not getattr(node, '_said_wait', False):
            say(agent, f'{node.name}: 앞 동작({", ".join(busy)})이 멈춘 것을 확인할 때까지 기다림')
            node._said_wait = True
        return False
    node._said_wait = False
    return True


# ---------------------------------------------------------------- 리플랜: 세계 모델 · 결정 ---------------------------------------
# 리플랜은 두 층이다 (README "리플랜").
#  ① 시도 계획 (PlanAttempt, 작업 서브트리 맨 앞): 직전 실패 단계를 보고 이번 시도를 "어떻게" 할지 고른다 → bb['plan']
#  ② 작업 목록 다시 짜기 (Replan, ForEachTask 안): 작업 결과가 나올 때마다 다시 할지·미룰지·포기할지 정하고 남은 순서를 다시 정렬한다
# 판단 근거는 blackboard 의 세계 모델이다 (주문마다 새로 만든다):
#  supply[물건]   = {status: unknown|available|empty, not_found_count, bad_candidates, candidates_total, gave_up, told}
#  seat_state[자리] = {nav_fail_count, blocked, final_try, gave_up}
#  history['물건@자리'] = 시도마다 {attempt, strategy, candidate, stage, reason, holding, result}
# 쥐고 있거나(holding) 쥐었는지 모르거나 중단(abort)·잠금이면 이 결정들이 안전 규칙을 바꾸지 않는다: 미루기·순서 바꾸기는 빈손일 때만,
# 쥔 채로는 같은 물건이 필요한 작업으로만 넘긴다(retarget), 중단은 그대로 중단.


def RP():
    return CFG['replan']


def replan_on():
    return bool(RP().get('enabled'))


def rule_on(name):
    return replan_on() and RP().get('rules', {}).get(name, True)


def tkey(t):
    return f'{t["item"]}@{t["seat"]}'


def josa(word, pair):
    """받침 따라 조사 고르기: josa('숟가락', '을를') → '숟가락을'."""
    ch = word[-1] if word else ''
    has = '가' <= ch <= '힣' and (ord(ch) - 0xAC00) % 28 != 0
    return word + (pair[0] if has else pair[1])


def init_world(bb):
    bb['supply'] = {it: {'status': 'unknown', 'not_found_count': 0, 'bad_candidates': [], 'candidates_total': 0,
                         'gave_up': False, 'told': False} for it in CFG['items']}
    bb['seat_state'] = {s: {'nav_fail_count': 0, 'blocked': False, 'final_try': False, 'gave_up': False} for s in bb['seats']}
    bb['history'] = {}
    bb['replans'] = []
    bb['dropped'] = []
    bb['plan'] = None


def note_replan(agent, bb, rule, text):
    """리플랜 결정 하나를 로그("리플랜: …")와 결과 기록(bb['replans'])에 남긴다."""
    bb.setdefault('replans', []).append({'t': round(time.monotonic() - bb.get('t0', time.monotonic()), 1),
                                         'time': datetime.now().isoformat(timespec='seconds'), 'rule': rule, 'text': text})
    say(agent, f'리플랜: {text}')


def spot_of(item):
    if PLACES.get('holder_spots'):
        return CFG['item_spot'].get(item, next(iter(PLACES['holder_spots'])))
    return 'holder'


def spot_pose(spot):
    if spot in (PLACES.get('holder_spots') or {}):
        return PLACES['holder_spots'][spot]['approach']
    return PLACES['holder']


def spot_alt_pose(spot):
    """다시 들어올 때 들르는 경유점: places.yaml 의 approach_alt, 없으면 서는 방향 반대로 backoff_m 물러난 점."""
    e = (PLACES.get('holder_spots') or {}).get(spot) or {}
    if e.get('approach_alt'):
        return e['approach_alt'], 'approach_alt'
    p = spot_pose(spot)
    yaw = math.radians(float(p.get('yaw_deg', 0.0)))
    d = float(RP()['backoff_m'])
    return {'x': float(p['x']) - d * math.cos(yaw), 'y': float(p['y']) - d * math.sin(yaw), 'yaw_deg': p.get('yaw_deg', 0.0)}, \
        f'{d:.2f} m 뒤'


def first_candidate(bb, item):
    sup = bb['supply'][item]
    i = 0
    while i in sup['bad_candidates']:
        i += 1
    if sup['candidates_total'] and i >= sup['candidates_total']:
        i = 0      # 후보를 다 써 봤다 → 처음부터 (확인 필요: 실제 인식 서버의 후보 수)
    return i


def sort_queue(bb):
    """남은 작업 순서: 미룬 것(막힌 자리 < 빈 물건)은 뒤로, 나머지는 replan.order 대로. 같은 조건이면 원래 순서."""
    items, seats = CFG['items'], bb['seats']
    seat_first = replan_on() and RP().get('order') == 'seat_first'

    def key(t):
        ss = bb['seat_state'].get(t['seat'], {})
        rank = 0
        if ss.get('blocked') and not ss.get('final_try'):
            rank = 1
        if bb['supply'].get(t['item'], {}).get('status') == 'empty':
            rank = 2
        ip = items.index(t['item']) if t['item'] in items else len(items)
        si = seats.index(t['seat']) if t['seat'] in seats else len(seats)
        return (rank, si, ip) if seat_first else (rank, ip, si)
    bb['queue'].sort(key=key)


def make_queue(seats):
    if replan_on() and RP().get('order') == 'seat_first':
        return [{'item': it, 'seat': s} for s in seats for it in CFG['items']]
    # 물건 우선순위가 바깥 반복: 접시를 자리마다 다 놓고 → 컵 → 수저 (세팅 순서는 상관없어 우선순위 방식, 피드백 11)
    return [{'item': it, 'seat': s} for it in CFG['items'] for s in seats]


def budget_check(agent, bb, just_done_s=None):
    """R-budget: 시간이 모자랄 것 같거나 배터리가 낮으면 우선순위 낮은 물건부터 남은 작업을 뺀다 (실패가 아니라 dropped)."""
    if not rule_on('budget') or not bb.get('queue') or bb.get('abort'):
        return
    why, keep = None, None
    v, vmin = bb.get('battery_v'), RP().get('battery_drop_v')
    if v is not None and vmin is not None and v < float(vmin):
        why, keep = f'배터리 {v:.1f} V < {float(vmin):.1f} V', 0
    budget = RP().get('time_budget_s')
    if why is None and budget:
        elapsed = time.monotonic() - bb['t0']
        times = [r['time_s'] for r in bb.get('records', []) if r['result'] == 'success']
        if just_done_s is not None:          # 방금 끝난 작업 (아직 records 에 안 들어감)
            times.append(just_done_s)
        if not times:
            return
        per = sum(times) / len(times)
        left = float(budget) - elapsed - float(RP().get('home_reserve_s') or 0)
        k = max(0, int(left // per))
        if k >= len(bb['queue']):
            return
        why, keep = f'남은 시간 {max(0, left):.0f} s, 작업당 약 {per:.0f} s → {k}개만 가능', k
    if why is None:
        return
    items = CFG['items']
    by_prio = sorted(bb['queue'], key=lambda t: (items.index(t['item']) if t['item'] in items else 99))
    kept, drop = by_prio[:keep], by_prio[keep:]
    bb['queue'] = [t for t in bb['queue'] if any(t is k for k in kept)]
    for t in drop:
        bb['dropped'].append(dict(item=t['item'], seat=t['seat'], reason=why))
    bb['budget_out'] = True
    note_replan(agent, bb, 'R-budget', f'{why} → 우선순위 낮은 것부터 뺌: ' + ', '.join(tkey(t) for t in drop))


def decide(agent, bb, res):
    """작업 결과 하나 → 다음 할 일. res = {task, ok, attempt, allowed, fail}. 반환: done|retry|retarget|defer|giveup|giveup_item|giveup_seat|abort"""
    t = res['task']
    if res['ok']:
        return 'done'
    if bb.get('abort'):
        return 'abort'                                       # 중단은 리플랜이 바꾸지 않는다 (정지 보장)
    fail = res.get('fail') or {}
    stage = fail.get('stage', '')
    left = res['attempt'] < res['allowed']
    holding = bb.get('holding')
    if not replan_on():
        return 'retry' if left and not bb.get('no_retry') else 'giveup'
    sup = bb['supply'].get(t['item'])
    ss = bb['seat_state'].get(t['seat'])
    seat_fail = stage in ('nav_seat', 'align_seat')
    if seat_fail and ss is not None and rule_on('seat'):
        ss['nav_fail_count'] += 1
        if ss['final_try']:
            ss['gave_up'] = True
        elif ss['nav_fail_count'] >= int(RP()['seat_block_after']) and not ss['blocked']:
            ss['blocked'] = True
            note_replan(agent, bb, 'R-seat', f'{ko_seat(t["seat"])} 이동 {ss["nav_fail_count"]}번 실패 → 막힌 자리로 보고 그 자리 작업을 뒤로 미룸')
    if holding:
        # 쥔 채: 미루지 않는다. 같은 물건이 필요한 다른 자리가 있고 이 자리가 막혔으면 그쪽으로 넘긴다
        if seat_fail and ss is not None and (ss['blocked'] or ss['gave_up']):
            other = [q for q in bb['queue'] if q['item'] == t['item'] and not bb['seat_state'][q['seat']]['blocked']]
            if other:
                return 'retarget'
        return 'retry' if left else 'giveup'
    if holding is None:
        return 'abort'
    if seat_fail and ss is not None and ss['gave_up']:
        return 'giveup_seat'
    if seat_fail and ss is not None and ss['blocked'] and any(q['seat'] != t['seat'] for q in bb['queue']):
        return 'defer'
    if stage == 'find' and fail.get('absent') and sup is not None and rule_on('empty'):
        if t.get('probe'):
            return 'giveup_item'
        if sup['status'] == 'empty':
            return 'defer' if any(q['item'] != t['item'] for q in bb['queue']) else 'giveup_item'
    if bb.get('no_retry'):
        return 'giveup'
    return 'retry' if left else 'giveup'


# ---------------------------------------------------------------- 주문 · 반복 ----------------------------------------------------

class OrderReceived(Node):
    """/ts/order (std_msgs/String, 예: "1 2" = 1번 테이블 2자리)를 기다렸다가 작업 목록을 만든다. 기다리는 동안 RUNNING."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'
        self._msg = None
        self._handled = None
        self._human_ok = False
        agent.ros_bridge.node.create_subscription(String, CFG['names']['order'], self._on_msg, 10)
        agent.ros_bridge.node.create_subscription(String, CFG['names']['human_ok'], self._on_human_ok, 10)
        watch_person_near(agent)   # 사람 가까이 안내 (기본 꺼짐)

    def _on_msg(self, msg):
        self._msg = msg

    def _on_human_ok(self, _msg):
        self._human_ok = True

    async def run(self, agent, bb):
        if self._human_ok:
            self._human_ok = False
            if LATCH['reason']:
                say(agent, f'사람 확인 받음 → 잠금 풂 (이유였던 것: {LATCH["reason"]})')
            LATCH.update(reason=None, kind=None)
            MOTION.clear()
        msg = self._msg
        if msg is None or msg is self._handled:
            self.status = Status.RUNNING
            return self.status
        self._handled = msg
        if LATCH['reason']:
            say(agent, f'주문 거절: 사람 확인 전에는 움직이지 않습니다 ({LATCH["reason"]}). 확인 뒤 {CFG["names"]["human_ok"]} 를 보내 주세요', 'warn')
            self.status = Status.RUNNING
            return self.status
        nums = [int(n) for n in re.findall(r'\d+', msg.data)]
        table = nums[0] if nums else 0
        n_seats = nums[1] if len(nums) > 1 else 1
        seats_cfg = PLACES.get('tables', {}).get(table, {}).get('seats', {})
        if not seats_cfg or n_seats < 1 or n_seats > len(seats_cfg):
            say(agent, f'주문 거절: "{msg.data}" (테이블 {table}, 자리 {n_seats}개 — places.yaml 에 없음)', 'warn')
            self.status = Status.RUNNING
            return self.status
        seats = [f'table{table}_seat{s}' for s in sorted(seats_cfg)[:n_seats]]
        queue = make_queue(seats)
        bb.clear()
        bb.update({'order': msg.data, 'table': table, 'people': n_seats, 'seats': seats, 'queue': queue, 'done': [], 'failed': [], 'round': 0,
                   'abort': None, 'abort_kind': None, 'arm_state': 'ok', 'arm_folded': True,   # 시작 때 팔은 접혀 있다고 본다 (확인 필요)
                   't0': time.monotonic(), 'records': [], 'stage_fail': {}, 'helps': [], 'drops': 0})
        init_world(bb)
        say(agent, f'주문: 테이블 {table}, {n_seats}자리 → 작업 {len(queue)}개 ({", ".join(CFG["items"])}), '
                   f'리플랜 {"켬 (" + RP()["order"] + ")" if replan_on() else "끔"}')
        # 스피커 안내: 주문 확인 → 시작. 주문마다 한 번씩 (거절한 주문은 말하지 않는다)
        announce(agent, 'order_ok', table=table, people=n_seats)
        announce(agent, 'start', table=table, people=n_seats)
        self.status = Status.SUCCESS
        return self.status


class ForEachTask(Node):
    """blackboard['queue'] 의 작업을 하나씩 꺼내 첫 자식(작업 하나 서브트리)을 돌린다.
    작업 결과가 나올 때마다 둘째 자식 Replan 이 다음 할 일을 정한다 (다시 / 다른 자리로 넘김 / 미룸 / 포기 / 중단) — 리플랜 ②.
    시도 횟수는 작업마다 max_attempts (완료 확인으로 다시 넣은 작업은 replan.recheck_attempts, 빈 물건 확인은 1).
    blackboard['abort'] 가 생기면 (배터리 부족, 쥔 채 실패, 팔 정리 실패, 정지 확인 실패) 남은 작업을 멈추고 FAILURE."""

    def __init__(self, name, children, max_attempts=None):
        super().__init__(name)
        self.type = 'Control'
        self.children = list(children)
        self.child = self.children[0]
        self.replan = self.children[1] if len(self.children) > 1 else None
        self.max_attempts = int(max_attempts or CFG['max_attempts'])
        self._attempt = 0

    def _allowed(self, t):
        if t.get('probe'):
            return 1
        return int(t.get('max_attempts') or self.max_attempts)

    def _start(self, agent, bb):
        t = bb['queue'].pop(0)
        bb['task'] = t
        bb['no_retry'] = False
        bb['holding'] = False
        bb['picked'] = False
        bb['task_t0'] = time.monotonic()
        self._attempt = 1
        if replan_on():
            sup = bb['supply'].get(t['item'], {})
            if rule_on('empty') and sup.get('status') == 'empty' and not t.get('probe'):
                t['probe'] = True
                note_replan(agent, bb, 'R-empty', f'미뤄 둔 {josa(ko_item(t["item"]), "을를")} 한 번만 확인 (식기함에 채워졌나)')
            ss = bb['seat_state'].get(t['seat'], {})
            if ss.get('blocked') and not ss.get('final_try'):
                ss['final_try'] = True
                note_replan(agent, bb, 'R-seat', f'다른 자리를 다 끝냄 → 막혔던 {ko_seat(t["seat"])}에 마지막으로 한 번 더 가 봄')
        say(agent, f'작업 시작: {t["item"]} → {t["seat"]} (남은 작업 {len(bb["queue"])}개)')

    async def run(self, agent, bb):
        MOTION.poll(agent, bb)
        if bb.get('abort') and bb.get('task') is None:
            # 진행 중인 작업이 있으면 그 작업의 팔 정리(SafeArm)까지 마치게 두고, 아래에서 실패로 기록한 뒤 멈춘다
            self.child.halt()
            self.status = Status.FAILURE
            return self.status
        if bb.get('task') is None:
            if not bb.get('queue'):
                self.status = Status.SUCCESS
                return self.status
            self._start(agent, bb)
        st = await self.child.run(agent, bb)
        if st == Status.RUNNING:
            self.status = Status.RUNNING
            return self.status
        t = bb['task']
        plan = bb.get('plan') or {}
        fail = None if st == Status.SUCCESS else (bb.get('last_fail') or {'stage': '?', 'reason': bb.get('last_error', '')})
        hist = bb.setdefault('history', {}).setdefault(tkey(t), [])
        hist.append({'attempt': self._attempt, 'round': bb.get('round', 0), 'strategy': plan.get('strategy', 'normal'),
                     'candidate': plan.get('candidate_index', 0), 'spot': plan.get('spot'),
                     'stage': fail and fail.get('stage'), 'reason': fail and fail.get('reason'),
                     'holding': bb.get('holding'), 'result': 'success' if fail is None else 'fail'})
        bb['last_result'] = {'task': t, 'ok': st == Status.SUCCESS, 'attempt': self._attempt, 'allowed': self._allowed(t),
                             'fail': fail}
        if self.replan is not None:
            await self.replan.run(agent, bb)          # bb['decision'] 를 정하고 남은 순서를 다시 짠다
        else:
            Replan.apply(agent, bb)
        self._apply(agent, bb, bb.pop('decision', 'giveup'))
        self.child.reset()
        self.status = Status.RUNNING
        return self.status

    def _record(self, bb, t, result, attempts=None):
        tries = bb.get('history', {}).get(tkey(t), [])
        bb.setdefault('records', []).append({
            'item': t['item'], 'seat': t['seat'], 'result': result,
            'attempts': self._attempt if attempts is None else attempts, 'picked': bool(bb.get('picked')) if attempts is None else False,
            'time_s': round(time.monotonic() - bb.get('task_t0', time.monotonic()), 1) if attempts is None else 0.0,
            'round': bb.get('round', 0), 'strategies': [h['strategy'] for h in tries if h['round'] == bb.get('round', 0)]})

    def _apply(self, agent, bb, decision):
        t = bb['task']
        same = lambda f, x=t: f['item'] == x['item'] and f['seat'] == x['seat']  # noqa: E731
        if decision == 'done':
            bb['failed'] = [f for f in bb['failed'] if not same(f)]   # 앞서 포기했다가 다시 가져와 성공한 것
            bb['done'].append({'item': t['item'], 'seat': t['seat']})
            say(agent, f'작업 성공: {t["item"]} → {t["seat"]}')
            self._record(bb, t, 'success')
            bb['task'] = None
        elif decision == 'retry':
            self._attempt += 1
            say(agent, f'작업 실패: {t["item"]} → {t["seat"]}, 다시 시도 {self._attempt}/{self._allowed(t)}', 'warn')
        elif decision == 'retarget':
            # 쥔 물건을 막힌 자리 대신 같은 물건이 필요한 다른 자리로 (빈손이 되기 전에는 다른 물건 작업으로 넘어가지 않는다)
            new = next(q for q in bb['queue'] if q['item'] == t['item'] and not bb['seat_state'][q['seat']]['blocked'])
            bb['queue'].remove(new)
            self._record(bb, t, 'deferred')
            bb['queue'].append({'item': t['item'], 'seat': t['seat']})
            note_replan(agent, bb, 'R-seat', f'{josa(ko_item(t["item"]), "을를")} 든 채 {ko_seat(t["seat"])} 대신 '
                                             f'{ko_seat(new["seat"])}에 먼저 놓음 (원래 자리는 뒤로)')
            bb['task'] = new
            bb['task_t0'] = time.monotonic()
            self._attempt = 1
        elif decision == 'defer':
            self._record(bb, t, 'deferred')
            bb['queue'].append({k: v for k, v in t.items() if k != 'probe'})
            say(agent, f'작업 미룸: {t["item"]} → {t["seat"]}', 'warn')
            bb['task'] = None
        elif decision == 'abort':
            bb['failed'].append(dict(t, reason=bb['abort']))
            self._record(bb, t, 'abort')
            bb['task'] = None
        elif decision in ('giveup_item', 'giveup_seat'):
            if decision == 'giveup_item':
                bb['supply'][t['item']]['gave_up'] = True
                why = f'식기함에 {ko_item(t["item"])} 없음'
                rest = [q for q in bb['queue'] if q['item'] == t['item']]
            else:
                bb['seat_state'][t['seat']]['gave_up'] = True
                why = f'{ko_seat(t["seat"])} 로 갈 수 없음'
                rest = [q for q in bb['queue'] if q['seat'] == t['seat']]
            bb['queue'] = [q for q in bb['queue'] if not any(q is r for r in rest)]
            for x in [t] + rest:
                bb['failed'] = [f for f in bb['failed'] if not same(f, x)] + [dict(item=x['item'], seat=x['seat'], reason=why)]
            self._record(bb, t, 'giveup')
            for x in rest:
                self._record(bb, x, 'giveup', attempts=0)
            note_replan(agent, bb, 'R-empty' if decision == 'giveup_item' else 'R-seat',
                        f'{why} → ' + ', '.join(tkey(x) for x in [t] + rest) + ' 를 더 시도하지 않고 포기')
            bb['task'] = None
        else:   # giveup
            bb['failed'] = [f for f in bb['failed'] if not same(f)] + [dict(item=t['item'], seat=t['seat'],
                                                                           reason=bb.get('last_error', '알 수 없음'))]
            if bb.get('holding') is not False:
                # 물건을 든 채로(또는 쥐었는지 모르는 채로) 다음 작업(식기함에서 또 집기)으로 갈 수 없다 → 멈추고 사람이 확인
                bb['abort'], bb['abort_kind'] = f'{t["item"]} 을 든 채 작업 포기 — 사람이 확인', 'holding'
                say(agent, f'작업 포기: {t["item"]} 을 든 채라 남은 작업을 멈춥니다', 'error')
            else:
                say(agent, f'작업 포기: {t["item"]} → {t["seat"]} ({bb.get("last_error", "")}), 다음 작업으로', 'warn')
            self._record(bb, t, 'giveup')
            bb['task'] = None
        if bb['task'] is None and bb.get('holding') and not bb.get('abort'):
            # 안전장치: 쥔 채로 다른 작업을 시작하지 않는다
            bb['abort'], bb['abort_kind'] = f'{t["item"]} 을 든 채 작업이 끝남 — 사람 확인', 'holding'

    def halt(self):
        self.child.halt()


class Replan(Node):
    """리플랜 ② — 작업 결과가 나올 때마다(ForEachTask 안) 그리고 완료 확인 뒤(최상위 트리) 남은 일을 다시 짠다.
    결과가 있으면 decide() 로 다음 할 일(bb['decision'])을 정하고, 남은 작업을 세계 모델로 다시 정렬하고, 시간·배터리 규칙을 본다.
    replan.enabled=false 면 예전 방식 (같은 방법으로 max_attempts 번 → 포기, 순서 고정). 항상 SUCCESS (바로 끝난다)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    @staticmethod
    def apply(agent, bb):
        res = bb.pop('last_result', None)
        if res is not None:
            d = decide(agent, bb, res)
            bb['decision'] = d
            t = res['task']
            if d == 'defer':
                why = ('식기함에 없음' if (res.get('fail') or {}).get('stage') == 'find' else f'{ko_seat(t["seat"])} 막힘')
                note_replan(agent, bb, 'R-empty' if why == '식기함에 없음' else 'R-seat',
                            f'{tkey(t)} 를 뒤로 미룸 ({why}), 다른 작업 먼저')
        if replan_on() and bb.get('queue') is not None and not bb.get('abort'):
            before = [tkey(t) for t in bb['queue']]
            sort_queue(bb)
            after = [tkey(t) for t in bb['queue']]
            if before != after:
                note_replan(agent, bb, 'order', '남은 순서 → ' + ', '.join(after))
            if not bb.get('task') or bb.get('decision') in ('done', 'defer', 'giveup', 'giveup_item', 'giveup_seat', 'abort'):
                done_s = time.monotonic() - bb['task_t0'] if bb.get('decision') == 'done' and bb.get('task_t0') else None
                budget_check(agent, bb, done_s)

    async def run(self, agent, bb):
        if bb.get('order'):
            Replan.apply(agent, bb)
        self.status = Status.SUCCESS
        return self.status


class PlanAttempt(Node):
    """리플랜 ① — 작업 서브트리 맨 앞. 이번 시도를 어떻게 할지 정해 bb['plan'] 에 쓴다:
    {strategy, spot, approach, candidate_index, pre_actions}.
      normal         보통대로 (첫 시도)
      reapproach     팔이 접혔는지 확인(필요하면 접기) → 경유점(approach_alt 또는 backoff_m 뒤)으로 물러났다가 다시 들어와 맞추기
      alt_approach   식기함 앞 이동이 실패했을 때: 경유점을 거쳐 다른 길로 들어오기
      next_candidate 같은 후보에서 두 번 실패 → 그 후보를 bad_candidates 에 적고 다음 후보 (FindObject.candidate_index)
      replace_only   아직 쥐고 있음 → 집기를 건너뛰고 자리에서 맞추기·놓기만 다시 (Holding)
      probe          미뤄 둔 빈 물건: 한 번만 찾아보고 없으면 바로 포기
    쥐고 있거나 모르는 상태, 중단·잠금에 대한 안전 규칙은 여기서 바꾸지 않는다. 항상 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    async def run(self, agent, bb):
        t = bb['task']
        bb['last_fail'] = None
        hist = bb.get('history', {}).get(tkey(t), [])
        plan = {'strategy': 'normal', 'spot': spot_of(t['item']), 'approach': 'approach',
                'candidate_index': 0, 'pre_actions': []}
        if not replan_on():
            plan['strategy'] = 'replace_only' if bb.get('holding') else 'normal'
            bb['plan'] = plan
            self.status = Status.SUCCESS
            return self.status
        plan['candidate_index'] = first_candidate(bb, t['item'])
        last = hist[-1] if hist else None
        if bb.get('holding'):
            plan['strategy'] = 'replace_only'
        elif t.get('probe'):
            plan['strategy'] = 'probe'
        elif last is not None and last['result'] == 'fail':
            ladder = RP()['strategies'].get(last['stage'] or '', [])
            used = {h['strategy'] for h in hist}
            nxt = next((s for s in ladder if s not in used), 'normal')
            plan['strategy'] = nxt
            if nxt == 'next_candidate':
                sup = bb['supply'][t['item']]
                if last['candidate'] not in sup['bad_candidates']:
                    sup['bad_candidates'].append(last['candidate'])
                plan['candidate_index'] = first_candidate(bb, t['item'])
        if plan['strategy'] in ('reapproach', 'alt_approach'):
            plan['approach'] = spot_alt_pose(plan['spot'])[1] + ' 경유'
            if plan['strategy'] == 'reapproach':
                plan['pre_actions'] = ['fold']
        bb['plan'] = plan
        if plan['strategy'] not in ('normal', 'probe') and bb.get('last_planned') != (tkey(t), len(hist)):
            bb['last_planned'] = (tkey(t), len(hist))
            what = {'reapproach': f'팔 접기 확인 → {plan["approach"]}로 물러났다가 다시 들어와 맞추기',
                    'alt_approach': f'{plan["approach"]}로 다른 길로 들어오기',
                    'next_candidate': f'후보 {plan["candidate_index"]}번으로 바꿈 (안 되는 후보 {bb["supply"][t["item"]]["bad_candidates"]})',
                    'replace_only': '쥔 채라 집기를 건너뛰고 자리에서 놓기만 다시'}[plan['strategy']]
            note_replan(agent, bb, 'attempt', f'{tkey(t)} {len(hist) + 1}번째 시도 = {plan["strategy"]}: {what}'
                                              + (f' (직전 실패: {last["stage"]})' if last else ''))
        self.status = Status.SUCCESS
        return self.status


class ForceSuccess(Node):
    """자식이 끝나면 결과와 상관없이 SUCCESS (실패해도 다음 단계로 — 예: 남은 작업을 포기하고 홈 복귀)."""

    def __init__(self, name, child):
        super().__init__(name)
        self.type = 'Decorator'
        self.child = child
        self.children = [child]

    async def run(self, agent, bb):
        st = await self.child.run(agent, bb)
        self.status = Status.RUNNING if st == Status.RUNNING else Status.SUCCESS
        return self.status

    def halt(self):
        self.child.halt()


class BatteryOk(Node):
    """배터리 전압이 battery_min_v 이상인가. 토픽을 안 정했거나 값이 아직 없으면 통과 (확인 필요: LIMO 배터리 토픽)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'
        self._v = None
        if CFG['battery_topic']:
            agent.ros_bridge.node.create_subscription(Float32, CFG['battery_topic'], self._on_msg, 1)

    def _on_msg(self, msg):
        self._v = msg.data

    async def run(self, agent, bb):
        bb['battery_v'] = self._v                      # 리플랜 R-budget 이 본다 (replan.battery_drop_v)
        if self._v is not None and self._v < CFG['battery_min_v']:
            bb['abort'], bb['abort_kind'] = f'배터리 부족 {self._v:.1f} V', 'battery'
            say(agent, f'배터리 부족 ({self._v:.1f} V < {CFG["battery_min_v"]} V) → 남은 작업 멈추고 홈으로', 'error')
            self.status = Status.FAILURE
        else:
            self.status = Status.SUCCESS
        return self.status


class Holding(Node):
    """이 작업의 물건을 이미 집어 들고 있나 (다시 시도할 때 식기함으로 돌아가 또 집지 않도록)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'

    async def run(self, agent, bb):
        self.status = Status.SUCCESS if bb.get('holding') else Status.FAILURE
        return self.status


# ---------------------------------------------------------------- 액션 공통 ------------------------------------------------------

class TimedAction(ActionWithROSAction):
    """서버 대기 시간·실행 시간 제한, 거절된 goal 은 바로 FAILURE. 실패 이유는 blackboard['last_error'] 에 남긴다.

    프레임워크의 ActionWithROSAction.run/halt/_on_goal_response 는 쓰지 않고 여기서 다시 만든다 (리뷰 지적 1):
    - 상태: idle → active(보냄, 응답·결과 기다림) → stopping(취소 보냄, 멈춤 확인 기다림) → idle
    - 시간 초과면 취소를 보내고 stopping 에서 RUNNING 을 계속 돌려준다. 서버가 끝 상태를 알려 주면 그때 FAILURE.
      stop_confirm_timeout_s 안에 확인이 안 오면 MOTION.poll 이 중단·잠금을 걸고 FAILURE.
    - goal 응답·결과는 표(token)에만 기록되고, 이 노드의 상태는 BT tick 에서만 바뀐다. 그래서 늦은 응답이 'running' 으로 되돌리지 못한다.
    - halt() 는 기다릴 수 없어서 취소만 보내고 표를 '멈추는 중'으로 남긴다. 다음에 움직이려는 노드가 그 표가 끝날 때까지 기다린다."""

    def __init__(self, name, agent, spec, key):
        super().__init__(name, agent, (spec, CFG['names'][key]))
        self.key = key
        self.stage = key                  # 리플랜이 보는 실패 단계 이름 (GoTo·Align 은 nav_holder, align_seat 처럼 장소를 붙인다)
        self.timeout = float(CFG['timeouts_s'][key])
        self._t0 = None
        self._wait0 = None
        self._token = None
        self._stop_reason = None

    def fail(self, agent, bb, reason, **extra):
        bb['last_error'] = f'{self.name}: {reason}'
        bb['last_fail'] = dict({'stage': self.stage, 'reason': reason}, **extra)
        stage = bb.setdefault('stage_fail', {})          # 단계별 실패 횟수 (결과 기록용)
        stage[self.key] = stage.get(self.key, 0) + 1
        say(agent, f'{self.name} 실패: {reason}', 'warn')
        self.status = Status.FAILURE
        return self.status

    def skip_motion(self, agent, bb):
        """움직이지 않고 끝낼 경우 (하위 클래스가 고른다). None 이면 보통대로 명령을 보낸다."""
        return None

    async def run(self, agent, bb):
        MOTION.poll(agent, bb)
        now = time.monotonic()
        if self._phase == 'idle':
            skip = self.skip_motion(agent, bb)
            if skip is not None:
                self.status = skip
                return self.status
            why = blocked_reason(bb)
            if why:
                # 잠금이 걸렸거나 팔 상태를 모르면 명령을 보내지 않는다 (사람 확인 전)
                bb['last_error'] = f'{self.name}: 명령 안 보냄 ({why})'
                bb['last_fail'] = {'stage': 'blocked', 'reason': why}
                say(agent, f'{self.name}: 움직이지 않음 — {why}', 'warn')
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            if not self.client.server_is_ready():
                if self._wait0 is None:
                    self._wait0 = now
                if now - self._wait0 > CFG['server_wait_s']:
                    self._wait0 = None
                    return self.fail(agent, bb, f'서버 {CFG["names"][self.key]} 없음')
                self.status = Status.RUNNING
                return self.status
            self._wait0 = None
            goal = self._build_goal(agent, bb)
            if goal is None:
                return self.fail(agent, bb, '목표를 만들 수 없음')
            tk = MOTION.begin(self.name, self.key)
            self._token, self._t0, self._stop_reason = tk, now, None
            self.on_send(agent, bb)
            self.client.send_goal_async(goal).add_done_callback(lambda f, t=tk: MOTION.on_goal_response(t, f))
            self._phase = 'active'
            self.status = Status.RUNNING
            return self.status

        e = MOTION.get(self._token)
        if self._phase == 'active':
            if e is not None and e['done']:
                self._finish()
                if e['rejected']:
                    return self.fail(agent, bb, '서버가 요청을 거절함')
                return self._interpret_result(e['result'], agent, bb, e['status'])
            if now - self._t0 > self.timeout:
                self._stop_reason = f'시간 초과 {self.timeout:g} s'
                MOTION.request_stop(self._token, self._stop_reason)
                MOTION.poll(agent, bb)
                self.state_unknown(agent, bb)
                self._phase = 'stopping'
            self.status = Status.RUNNING
            return self.status

        if self._phase == 'stopping':
            if e is None or e['done']:
                self._finish()
                return self.fail(agent, bb, f'{self._stop_reason} (취소 뒤 멈춤 확인됨, 상태 {e["status"] if e else "?"})')
            if MOTION.is_stuck(self._token):
                self._finish(keep=True)
                return self.fail(agent, bb, f'{self._stop_reason}, 취소했지만 멈춤 확인 없음')
            self.status = Status.RUNNING
            return self.status

        self.status = Status.RUNNING
        return self.status

    def _finish(self, keep=False):
        if self._token is not None:
            MOTION.release(self._token)
        self._token, self._t0, self._phase = None, None, 'idle'

    def on_send(self, agent, bb):
        """goal 을 보낼 때 (하위 클래스: 팔이 움직이기 시작했다고 적는 등)."""

    def _interpret_result(self, result, agent, bb, status_code=None):
        if status_code != GoalStatus.STATUS_SUCCEEDED:
            self.state_unknown(agent, bb)
            return self.fail(agent, bb, f'액션 상태 {status_code}')
        return self.judge(result, agent, bb)

    def judge(self, result, agent, bb):
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        """결과를 못 받고 끝났을 때 (시간 초과·abort). 집기·놓기는 쥐고 있는지 모르게 되므로 하위 클래스에서 처리한다."""

    def halt(self):
        # 동기 함수라 기다릴 수 없다: 취소를 보내고 표를 '멈추는 중'으로 남긴다. 다음 동작 노드가 멈춤 확인까지 기다린다.
        if self._token is not None:
            if self._phase == 'active':
                MOTION.request_stop(self._token, '상위 단계가 멈춤')
            MOTION.release(self._token)
        self._token, self._t0, self._phase = None, None, 'idle'
        self._wait0 = None


# ---------------------------------------------------------------- 단계별 노드 ----------------------------------------------------

class GoTo(TimedAction):
    """Nav2 목표점 이동. target:
      holder      이 물건의 식기함 앞 서는 자리 (bb['plan']['spot'] = holder_a/holder_b, places.yaml holder_spots. 없으면 holder)
      holder_back 리플랜 reapproach/alt_approach 일 때만: 먼저 경유점(approach_alt 또는 backoff_m 뒤)으로. 그 밖에는 움직이지 않고 SUCCESS
      seat        현재 작업의 자리 앞 | home 홈"""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, NavigateToPose, 'nav')
        self.target = target
        self.name = f'GoTo[{target}]'
        self.stage = 'nav_' + {'holder_back': 'holder'}.get(target, target)

    def skip_motion(self, agent, bb):
        if self.target == 'holder_back':
            plan = bb.get('plan') or {}
            if plan.get('strategy') not in ('reapproach', 'alt_approach'):
                return Status.SUCCESS
        if self.target == 'home' and bb.get('order'):
            if bb.get('holding') is not False:
                say(agent, '물건을 쥐었거나 쥐었는지 몰라 홈으로 가지 않고 제자리에서 멈춥니다 — 사람 확인', 'error')
                return Status.SUCCESS
            why = blocked_reason(bb)
            if why:
                say(agent, f'홈으로 가지 않고 제자리에서 멈춥니다 ({why}) — 사람 확인', 'error')
                return Status.SUCCESS
        return None

    def _build_goal(self, agent, bb):
        label = self.target
        if self.target == 'seat':
            p = seat_entry(bb['task']['seat'])['approach']
        elif self.target in ('holder', 'holder_back'):
            spot = (bb.get('plan') or {}).get('spot') or spot_of(bb['task']['item'])
            if self.target == 'holder':
                p, label = spot_pose(spot), spot
            else:
                p, how = spot_alt_pose(spot)
                label = f'{spot} 경유점 ({how})'
        else:
            p = PLACES[self.target]
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(p)
        goal.pose.header.stamp = agent.ros_bridge.node.get_clock().now().to_msg()
        say(agent, f'이동: {label} ({float(p["x"]):.2f}, {float(p["y"]):.2f}, {float(p.get("yaw_deg", 0)):.0f}°)')
        return goal


class Align(TimedAction):
    """Nav2 도착 뒤 마지막 맞추기. use_align=false 면 건너뛴다 (아직 서버가 없을 때)."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, AlignToStation, 'align')
        self.target = target
        self.name = f'Align[{target}]'
        self.stage = f'align_{target}'

    def skip_motion(self, agent, bb):
        return None if CFG['use_align'] else Status.SUCCESS

    def _build_goal(self, agent, bb):
        goal = AlignToStation.Goal()
        if self.target == 'seat':
            goal.station = bb['task']['seat']
        else:   # 식기함: 서는 자리 이름 (holder_a / holder_b, 없으면 holder)
            goal.station = (bb.get('plan') or {}).get('spot') or spot_of(bb['task']['item'])
        return goal

    def judge(self, result, agent, bb):
        if not result.success:
            return self.fail(agent, bb, f'맞추기 실패 ({result.message})')
        say(agent, f'맞추기 완료: 거리 오차 {result.distance_error_m * 100:.1f} cm, 각도 오차 {result.angle_error_deg:.1f}°')
        return Status.SUCCESS


class FindObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, FindObject_, 'find')

    def on_send(self, agent, bb):
        bb['arm_folded'] = False                       # 팔 카메라를 움직인다

    def _build_goal(self, agent, bb):
        bb['object_pose'] = None
        goal = FindObject_.Goal()
        goal.object = bb['task']['item']
        goal.candidate_index = int((bb.get('plan') or {}).get('candidate_index', 0))
        return goal

    def judge(self, result, agent, bb):
        item = bb['task']['item']
        sup = bb.get('supply', {}).get(item)
        if sup is not None and result.candidates_total:
            sup['candidates_total'] = int(result.candidates_total)
        if not result.found:
            if result.item_absent and sup is not None:
                # 세계 모델: 식기함에 없다는 보고. empty_after 번이면 "비었음" → 사람에게 한 번 채워 달라고 하고 그 물건을 뒤로 미룬다
                sup['not_found_count'] += 1
                if rule_on('empty') and sup['not_found_count'] >= int(RP()['empty_after']) and sup['status'] != 'empty':
                    sup['status'] = 'empty'
                    if not sup['told']:
                        sup['told'] = True
                        name = ko_item(item)
                        ask_help(agent, bb, f'식기함에 {josa(name, "이가")} 없습니다. {josa(name, "을를")} 식기함에 채워 주세요.')
                        note_replan(agent, bb, 'R-empty', f'{name} 없음 {sup["not_found_count"]}번 → 비었음으로 보고 {name} 작업을 모두 맨 뒤로')
            return self.fail(agent, bb, f'{item} 못 찾음 ({result.message}{", 식기함에 없음" if result.item_absent else ""})',
                             absent=bool(result.item_absent))
        if sup is not None:
            if sup['status'] == 'empty':
                note_replan(agent, bb, 'R-empty', f'{ko_item(item)} 다시 보임 → 채워졌다고 보고 보통대로 진행')
                bb['task'].pop('probe', None)
            sup['status'], sup['not_found_count'] = 'available', 0
        bb['object_pose'] = result.pose
        say(agent, f'찾음: {item} (후보 {(bb.get("plan") or {}).get("candidate_index", 0)}번/{result.candidates_total or "?"}개, '
                   f'확신도 {result.confidence:.2f})')
        return Status.SUCCESS


_TASK_SEQ = itertools.count(1)


def new_task_id(bb, key):
    """집기·놓기 요청 이름 (docs/design/pick-place-contract.md). 보낼 때마다 새 이름: 다시 시도도 새 요청이다.
    같은 이름은 '같은 요청을 다시 보냄' (응답 유실 뒤 재전송) 에만 쓴다 → 서버는 다시 움직이지 않고 처음 결과를 준다."""
    t = bb.get('task') or {}
    return f'{os.getpid()}-{next(_TASK_SEQ)}-{t.get("item", "?")}@{t.get("seat", "?")}-{key}'


def _result_note(result):
    """결과의 오류 코드·판정 근거를 한 줄로 (기록용). 예전 서버(필드 없음)면 빈 글."""
    code = getattr(result, 'error_code', None)
    if code is None:
        return ''
    by = [n for n, f in (('그리퍼', 'judged_by_gripper'), ('손목 카메라', 'judged_by_wrist_camera'), ('본체 카메라', 'judged_by_body_camera'))
          if getattr(result, f, False)]
    held = getattr(result, 'held_object_id', '')
    return f' [error_code {code}{", 들고 있음 " + held if held else ""}{", 판정 " + "·".join(by) if by else ""}' \
           f'{", 재요청 결과" if getattr(result, "duplicate", False) else ""}]'


class PickObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, PickObject_, 'pick')

    def on_send(self, agent, bb):
        bb['arm_folded'] = False

    def _build_goal(self, agent, bb):
        goal = PickObject_.Goal()
        goal.object = bb['task']['item']
        if bb.get('object_pose') is not None:
            goal.pose = bb['object_pose']
        goal.task_id = bb['task_id'] = new_task_id(bb, 'pick')
        return goal

    def judge(self, result, agent, bb):
        bb['holding'] = bool(result.holding_object)
        bb['picked'] = bb.get('picked') or bool(result.holding_object)
        if not result.success:
            if result.holding_object:
                # 쥐었지만 이동 자세까지 못 감. 새로 집지도, 그대로 주행하지도 않는다 → 이동 자세로 만든 뒤 멈추고 사람 확인
                bb['abort'], bb['abort_kind'] = f'{bb["task"]["item"]} 을 쥔 채 집기 실패 — 사람 확인', 'holding'
            return self.fail(agent, bb, f'집기 실패 ({result.message}, 쥐고 있음={result.holding_object}){_result_note(result)}')
        if not result.holding_object:
            return self.fail(agent, bb, '집기 성공이라는데 쥐고 있지 않다고 보고함')
        say(agent, f'집음: {bb["task"]["item"]} (이동 자세){_result_note(result)}')
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        bb['holding'] = None
        if not bb.get('abort'):
            bb['abort'], bb['abort_kind'] = f'{bb["task"]["item"]} 집기 결과 모름 (쥐었는지 모름) — 사람 확인', 'holding'


class PlaceObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, PlaceObject_, 'place')

    def on_send(self, agent, bb):
        bb['arm_folded'] = False

    def _build_goal(self, agent, bb):
        t = bb['task']
        goal = PlaceObject_.Goal()
        goal.object = t['item']
        goal.seat = t['seat']
        goal.target = make_pose(seat_entry(t['seat'])['place'][t['item']])
        goal.task_id = bb['task_id'] = new_task_id(bb, 'place')
        return goal

    def judge(self, result, agent, bb):
        bb['holding'] = bool(result.holding_object)
        if not result.success:
            if result.holding_object:
                # 놓기 전에 실패해서 아직 쥐고 있다 (서버는 지지 위치가 확인되기 전에는 그리퍼를 열지 않는다).
                # 다시 할 때는 집기를 건너뛰고 (Holding) 이동 자세로 만든 뒤 자리에서 놓기만 다시 한다.
                return self.fail(agent, bb, f'놓기 실패, 아직 쥐고 있음 ({result.message}){_result_note(result)}')
            # 놓은 뒤 실패 (예: 놓았지만 위치·방향이 틀림): 빈손. 물건이 어디 있는지 모르므로 바로 다시 하지 않고,
            # 완료 확인(CheckSetting)이 빠졌다고 하면 다시 가져온다.
            bb['no_retry'] = True
            bb['drops'] = bb.get('drops', 0) + 1
            return self.fail(agent, bb, f'놓기 실패, 손은 비었음 ({result.message}){_result_note(result)}')
        if result.holding_object:
            return self.fail(agent, bb, '놓기 성공이라는데 아직 쥐고 있다고 보고함')
        bb['arm_folded'] = True                        # 놓기 서버는 팔을 이동 자세로 접고 끝낸다 (PlaceObject.action)
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        bb['holding'] = None
        if not bb.get('abort'):
            bb['abort'], bb['abort_kind'] = f'{bb["task"]["item"]} 놓기 결과 모름 (쥐었는지 모름) — 사람 확인', 'holding'



class SafeArm(Node):
    """실패 뒤 팔을 편 채 두지 않는다 (어깨 ID12 과부하). 빈손이면 /ts/fold_arm (접기), 쥐고 있거나 모르면 /ts/carry_arm
    (그리퍼를 연 채로 두지 않고 쥔 채 이동 자세). 둘 다 std_srvs/Trigger.
    - 앞 동작이 멈춘 것이 확인되기 전에는 부르지 않는다 (동작 잠금).
    - 서버 없음·실패 응답·시간 초과면 팔이 안전 자세인지 모른다 → bb['abort'] 와 잠금을 걸고 FAILURE (리뷰 지적 2).
      그 뒤로는 사람 확인 전까지 주행·다시 시도·다른 팔 동작을 하지 않는다.
    - 잠금이 이미 걸려 있으면 아무 명령도 보내지 않고 FAILURE."""

    def __init__(self, name, agent, when=None):
        super().__init__(name)
        self.type = 'Action'
        # when="pre_fold": 리플랜 reapproach 앞에서만, 팔이 접힌 것이 확인 안 됐을 때만 접는다 (그 밖에는 바로 SUCCESS)
        self.when = when
        node = agent.ros_bridge.node
        self.clients = {k: node.create_client(Trigger, CFG['names'][k]) for k in ('fold', 'carry')}
        self._future = None
        self._t0 = None
        self._token = None
        self._key = 'fold'

    def _reset(self):
        if self._token is not None:
            MOTION.release(self._token)
        self._future, self._t0, self._token = None, None, None

    def _ok(self, bb):
        self._reset()
        bb['arm_state'] = 'ok'
        bb['arm_folded'] = self._key == 'fold'
        self.status = Status.SUCCESS
        return self.status

    def _arm_fail(self, agent, bb, reason):
        """팔 정리 실패 = 중단. 팔 상태 모름, 사람 확인 전까지 모든 동작 잠금."""
        msg = f'팔 정리 실패({ko_stage(self._key)}: {reason}) — 사람 확인'
        bb['arm_state'] = 'unknown'
        if bb.get('abort_kind') != 'stuck':
            bb['abort'], bb['abort_kind'] = msg, 'arm'
        bb['last_error'] = f'{self.name}: {msg}'
        latch('arm', msg)
        say(agent, f'{msg} → 주행·다시 시도를 멈추고 제자리에서 사람을 기다립니다', 'error')
        if self._token is not None and self._future is not None and not self._future.done():
            # 서비스는 취소할 수 없다. 표는 '멈추는 중'으로 남겨 다른 동작을 계속 막는다
            MOTION.request_stop(self._token, reason)
        self._reset()
        self.status = Status.FAILURE
        return self.status

    async def run(self, agent, bb):
        MOTION.poll(agent, bb)
        now = time.monotonic()
        if self._future is None and self.when == 'pre_fold' and self._t0 is None:
            plan = bb.get('plan') or {}
            if 'fold' not in plan.get('pre_actions', []) or bb.get('arm_folded') or bb.get('holding') is not False:
                self.status = Status.SUCCESS
                return self.status
        if self._future is None:
            why = blocked_reason(bb)
            if why:
                if self._t0 is None:
                    say(agent, f'팔 정리 안 함 — {why} (사람 확인 전에는 팔을 움직이지 않음)', 'warn')
                self._t0 = None
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            if self._t0 is None:
                self._t0 = now
                self._key = 'fold' if bb.get('holding') is False else 'carry'
            client = self.clients[self._key]
            if not client.service_is_ready():
                if now - self._t0 > CFG['server_wait_s']:
                    return self._arm_fail(agent, bb, f'서버 {CFG["names"][self._key]} 없음')
                self.status = Status.RUNNING
                return self.status
            say(agent, '팔 천천히 접기' if self._key == 'fold' else '쥔 채 이동 자세로')
            self._token = MOTION.begin(self.name, self._key, kind='service')
            self._future = client.call_async(Trigger.Request())
            MOTION.attach_future(self._token, self._future)
            self._t0 = now
        if self._future.done():
            res = self._future.result()
            if res is None or not res.success:
                return self._arm_fail(agent, bb, f'실패 응답 "{getattr(res, "message", "")}"')
            return self._ok(bb)
        if now - self._t0 > CFG['timeouts_s'][self._key]:
            return self._arm_fail(agent, bb, f'시간 초과 {CFG["timeouts_s"][self._key]:g} s')
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        if self._token is not None and self._future is not None and not self._future.done():
            MOTION.request_stop(self._token, '상위 단계가 멈춤')
        self._reset()


class CheckAndRequeue(Node):
    """자리마다 CheckSetting 을 불러 빠진 물건을 queue 에 다시 넣는다 (recheck_rounds 번까지). 서버가 없으면 건너뛴다."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.client = agent.ros_bridge.node.create_client(CheckSetting, CFG['names']['check'])
        self._reset_state()

    def _reset_state(self):
        self._i, self._future, self._t0, self._missing = 0, None, None, []

    async def run(self, agent, bb):
        if bb.get('abort') or bb.get('round', 0) >= CFG['recheck_rounds'] or bb.get('budget_out'):
            # 중단, 이미 확인함, 또는 시간·배터리 때문에 작업을 뺐으면 (R-budget) 다시 가져오지 않는다
            self.status = Status.SUCCESS
            return self.status
        now = time.monotonic()
        seats = bb['seats']
        if self._t0 is None:
            self._t0 = now
        if not self.client.service_is_ready():
            if now - self._t0 > CFG['server_wait_s']:
                say(agent, '완료 확인 서버 없음 → 확인 건너뜀', 'warn')
                self._reset_state()
                self.status = Status.SUCCESS
                return self.status
            self.status = Status.RUNNING
            return self.status
        if self._future is None:
            req = CheckSetting.Request()
            req.seat = seats[self._i]
            req.expected = list(CFG['items'])
            self._future = self.client.call_async(req)
            self._t0 = now
        if not self._future.done():
            if now - self._t0 > CFG['timeouts_s']['check']:
                say(agent, f'완료 확인 시간 초과: {seats[self._i]}', 'warn')
                self._future = None
                self._i += 1
            self.status = Status.RUNNING
            if self._i < len(seats):
                return self.status
        else:
            res = self._future.result()
            self._future = None
            if res is not None and not res.complete:
                self._missing += [{'item': it, 'seat': seats[self._i]} for it in res.missing]
            self._i += 1
            self._t0 = now
            if self._i < len(seats):
                self.status = Status.RUNNING
                return self.status
        bb['round'] = bb.get('round', 0) + 1
        if self._missing:
            say(agent, '완료 확인: 빠진 것 ' + ', '.join(f'{m["item"]}@{m["seat"]}' for m in self._missing))
            self.requeue(agent, bb, self._missing)
        else:
            say(agent, '완료 확인: 모든 자리 세트 있음')
        self._reset_state()
        self.status = Status.SUCCESS
        return self.status

    @staticmethod
    def requeue(agent, bb, missing):
        """R-requeue: 빠진 작업을 같은 리플랜 규칙으로 다시 넣는다. 시도 기록(history)은 이어서 쓰고, 시도는 recheck_attempts 번.
        식기함에 없어서 포기한 물건, 갈 수 없어 포기한 자리, 시간 때문에 뺀 작업은 다시 넣지 않는다. 순서는 뒤따르는 Replan 이 정한다."""
        if not rule_on('requeue'):
            bb['queue'] += missing          # 예전 방식: 그대로 뒤에 붙이고 max_attempts 번
            say(agent, '완료 확인: 빠진 것을 다시 가져옴')
            return
        add, skip = [], []
        for m in missing:
            if bb['supply'].get(m['item'], {}).get('gave_up') or bb['seat_state'].get(m['seat'], {}).get('gave_up') \
                    or any(d['item'] == m['item'] and d['seat'] == m['seat'] for d in bb.get('dropped', [])):
                skip.append(m)
            else:
                add.append(dict(m, max_attempts=int(RP()['recheck_attempts']), requeued=True))
        bb['queue'] += add
        if add or skip:
            note_replan(agent, bb, 'R-requeue', '완료 확인 뒤 다시 넣음: ' + (', '.join(tkey(m) for m in add) or '없음')
                        + (f' / 다시 안 넣음(포기한 물건·자리): {", ".join(tkey(m) for m in skip)}' if skip else '')
                        + f' (작업마다 {RP()["recheck_attempts"]}번, 안 쓴 방법부터)')

    def halt(self):
        self._reset_state()


class ReportDone(Node):
    """결과 보고. 못 끝낸 것은 사람에게 구체적으로 부탁하고 (ask_help), 점수를 계산하고, 결과 한 줄을 파일에 남긴다.
    다음 주문을 기다리도록 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    @staticmethod
    def score(bb):
        """자체 채점표: 집기·놓기 점수, 전부 성공 보너스, 사람 도움·놓다가 실패 감점."""
        w = CFG['score']
        key = lambda r: (r['item'], r['seat'])  # noqa: E731
        picked = {key(r) for r in bb.get('records', []) if r['picked']}
        placed = {key(r) for r in bb.get('done', [])}
        expected = len(CFG['items']) * len(bb.get('seats', []))
        perfect = expected > 0 and len(placed) == expected and not bb.get('failed') and not bb.get('abort')
        total = (w['pick'] * len(picked) + w['place'] * len(placed) + (w['all_bonus'] if perfect else 0)
                 + w['help'] * len(bb.get('helps', [])) + w['drop'] * bb.get('drops', 0))
        return {'total': total, 'picked': len(picked), 'placed': len(placed), 'expected': expected, 'perfect': perfect}

    async def run(self, agent, bb):
        # 멈추는 중인 동작이 있으면 멈춤 확인(또는 확인 실패 판정)까지 기다린 뒤 보고한다 (보고가 실제 상태와 같도록)
        MOTION.poll(agent, bb)
        if not LATCH['reason'] and MOTION.busy():
            self.status = Status.RUNNING
            return self.status
        dt = time.monotonic() - bb.get('t0', time.monotonic())
        # 도움 요청: 무엇이 안 됐는지, 무엇을 해 주면 되는지 말한다 (막연한 "도와주세요" 대신)
        kind = bb.get('abort_kind')
        if kind == 'stuck':
            ask_help(agent, bb, f'{bb["abort"].split(" 정지")[0]} 동작이 멈췄는지 확인하지 못해 제자리에 멈춰 있습니다. '
                                f'로봇 팔과 바퀴 주변을 직접 확인하고, 안전하면 확인 신호를 보내 주세요.')
        elif kind == 'arm':
            ask_help(agent, bb, '팔을 안전한 자세로 접었는지 확인하지 못해 제자리에 멈춰 있습니다. '
                                '팔이 펴져 있으면 손으로 천천히 접어 주고, 확인 신호를 보내 주세요.')
        elif bb.get('abort'):
            ask_help(agent, bb, f'작업을 멈췄습니다. 이유: {bb["abort"]}. 로봇 팔과 물건을 확인해 주세요.')
        if LATCH['reason']:
            say(agent, f'잠금 중: 사람 확인 신호({CFG["names"]["human_ok"]}) 전에는 새 주문을 받지 않습니다', 'warn')
        groups = {}
        for f in bb.get('failed', []):
            if f.get('reason') == bb.get('abort'):
                continue
            r = f.get('reason', '')
            if r.startswith('식기함에') or r.endswith('갈 수 없음'):
                groups.setdefault(r, []).append(f)      # 같은 이유는 한 문장으로 묶는다
                continue
            name = ko_item(f['item'])
            ask_help(agent, bb, f'{ko_seat(f["seat"])}에 {josa(name, "을를")} 놓지 못했습니다. {josa(name, "을를")} 직접 놓아 주세요.')
        for r, fs in groups.items():
            if r.startswith('식기함에'):
                name = ko_item(fs[0]['item'])
                ask_help(agent, bb, f'식기함에 {josa(name, "이가")} 없어 {", ".join(ko_seat(f["seat"]) for f in fs)}에 '
                                    f'{josa(name, "을를")} 놓지 못했습니다. {josa(name, "을를")} 직접 놓아 주세요.')
            else:
                names = ', '.join(ko_item(f['item']) for f in fs)
                ask_help(agent, bb, f'{ko_seat(fs[0]["seat"])}로 가는 길이 막혀 {josa(names, "을를")} 놓지 못했습니다. '
                                    f'길을 막은 물건을 치우고 직접 놓아 주세요.')
        if bb.get('dropped'):
            what = ', '.join(f'{ko_seat(d["seat"])} {ko_item(d["item"])}' for d in bb['dropped'])
            ask_help(agent, bb, f'시간이 모자라 {josa(what, "은는")} 놓지 않았습니다. 직접 놓아 주세요.')
        sc = self.score(bb)
        # 완료 안내는 실제로 다 놓았을 때만 (모든 작업 성공, 실패·뺀 작업·중단·잠금 없음).
        # 일부만 놓았으면 "완료"라고 하지 않는다. 못 한 것은 위의 도움 요청이 자리·물건별로 말한다
        if sc['perfect'] and not bb.get('dropped') and not LATCH['reason']:
            announce(agent, 'done', table=bb.get('table'), people=bb.get('people'))
        failed = '; '.join(f'{f["item"]}@{f["seat"]}({f.get("reason", "")})' for f in bb.get('failed', []))
        say(agent, f'MISSION_DONE 주문 "{bb.get("order")}": 성공 {len(bb.get("done", []))}개, 실패 {len(bb.get("failed", []))}개, '
                   f'{dt:.0f} s, 점수 {sc["total"]}, 도움 요청 {len(bb.get("helps", []))}회, 리플랜 {len(bb.get("replans", []))}회'
                   + (f', 뺀 작업 {len(bb["dropped"])}개' if bb.get('dropped') else '')
                   + (f', 중단: {bb["abort"]}' if bb.get('abort') else '') + (f' | 실패: {failed}' if failed else ''))
        self.write_log(agent, bb, dt, sc)
        self.status = Status.SUCCESS
        return self.status

    def write_log(self, agent, bb, dt, sc):
        """주문 하나의 결과를 runs.jsonl 에 한 줄로 남긴다 (연습 때마다 성공률·자리당 시간·도움 횟수를 모으기 위해)."""
        if not CFG.get('log_dir'):
            return
        row = {
            'time': datetime.now().isoformat(timespec='seconds'), 'order': bb.get('order'), 'items': list(CFG['items']),
            'seats': bb.get('seats', []), 'complete': sc['perfect'], 'done': len(bb.get('done', [])),
            'failed': bb.get('failed', []), 'abort': bb.get('abort'), 'total_s': round(dt, 1),
            's_per_seat': round(dt / max(1, len(bb.get('seats', []))), 1), 'helps': bb.get('helps', []),
            'drops': bb.get('drops', 0), 'stage_fail': bb.get('stage_fail', {}), 'score': sc, 'tasks': bb.get('records', []),
            'abort_kind': bb.get('abort_kind'), 'arm_state': bb.get('arm_state'), 'latch': LATCH['reason'],
            # 리플랜 (11/16): 결정 목록(시각 포함), 시간·배터리로 뺀 작업(실패와 따로), 세계 모델 요약
            'replan_enabled': replan_on(), 'order_mode': RP().get('order') if replan_on() else 'item_first',
            'replans': bb.get('replans', []), 'dropped': bb.get('dropped', []),
            'supply': bb.get('supply', {}), 'seat_state': bb.get('seat_state', {}),
        }
        try:
            d = os.path.expanduser(CFG['log_dir'])
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, 'runs.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
        except OSError as e:
            say(agent, f'결과 기록 실패: {e}', 'warn')
