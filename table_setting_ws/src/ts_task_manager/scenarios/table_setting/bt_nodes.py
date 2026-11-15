"""자리 세팅 BT 노드 (py_bt_ros 시나리오).

흐름: 주문 받기 → (물건 × 자리) 작업마다 [식기함 앞 이동 → 맞추기 → 찾기 → 집기 → 자리 앞 이동 → 맞추기 → 놓기]
      → 완료 확인 → 빠진 것만 한 번 더 → 홈 복귀.
각 단계는 ROS 액션/서비스를 부르기만 한다. 실제 기능은 서버 쪽(김정후·권혁신)이 만들고, 지금은 scripts/mock_servers.py 가 대신한다.
인터페이스: ts_interfaces (액션 FindObject, PickObject, PlaceObject, AlignToStation / 서비스 CheckSetting), Nav2 NavigateToPose,
std_srvs/Trigger (/ts/fold_arm). 숫자·이름은 config.yaml 의 table_setting 아래에서 바꾼다 (상수로 박지 않는다).
"""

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
from std_msgs.msg import Float32, String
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
])
BTNodeList.CONDITION_NODES.extend(['OrderReceived', 'BatteryOk', 'Holding'])
BTNodeList.DECORATOR_NODES.extend(['ForEachTask', 'ForceSuccess'])

HERE = os.path.dirname(os.path.realpath(__file__))
DEFAULTS = {
    'places_file': os.path.join(HERE, '..', '..', 'config', 'places.yaml'),
    'items': ['cup'],                      # 우선순위 순서 (피드백 11: plate → cup → spoon → chopsticks)
    'max_attempts': 2,                     # 작업 하나를 몇 번까지 해 보나 (실패하면 건너뛰고 다음 작업)
    'recheck_rounds': 1,                   # 완료 확인 뒤 빠진 것을 다시 가져오는 횟수
    'use_align': True,                     # 마지막 맞추기 (AlignToStation) 사용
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
        'say': '/ts/say',                  # 스피커로 말할 문장 (std_msgs/String). 사람에게 도움을 청할 때 쓴다
        'human_ok': '/ts/human_ok',        # 사람이 로봇을 확인했다는 신호 (std_msgs/String, 내용 상관없음). 중단 잠금을 푼다
    },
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


def ko_item(item):
    return CFG['item_names'].get(item, item)


def ko_seat(seat):
    m = re.fullmatch(r'table(\d+)_seat(\d+)', seat or '')
    return f'{m.group(1)}번 테이블 {m.group(2)}번 자리' if m else str(seat)


def ask_help(agent, bb, text):
    """사람에게 도움 요청. 무엇이 안 됐고 무엇을 해 주면 되는지 한 문장으로 말한다 (스피커용 /ts/say + 로그).
    요청 횟수는 blackboard['helps'] 에 쌓여 결과 기록과 점수에 들어간다."""
    global _say_pub
    if _say_pub is None:
        _say_pub = agent.ros_bridge.node.create_publisher(String, CFG['names']['say'], 10)
    bb.setdefault('helps', []).append(text)
    _say_pub.publish(String(data=text))
    say(agent, f'도움 요청: {text}', 'error')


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
        # 물건 우선순위가 바깥 반복: 접시를 자리마다 다 놓고 → 컵 → 수저 (세팅 순서는 상관없어 우선순위 방식, 피드백 11)
        queue = [{'item': it, 'seat': s} for it in CFG['items'] for s in seats]
        bb.clear()
        bb.update({'order': msg.data, 'seats': seats, 'queue': queue, 'done': [], 'failed': [], 'round': 0,
                   'abort': None, 'abort_kind': None, 'arm_state': 'ok', 't0': time.monotonic(), 'records': [],
                   'stage_fail': {}, 'helps': [], 'drops': 0})
        say(agent, f'주문: 테이블 {table}, {n_seats}자리 → 작업 {len(queue)}개 ({", ".join(CFG["items"])})')
        self.status = Status.SUCCESS
        return self.status


class ForEachTask(Node):
    """blackboard['queue'] 의 작업을 하나씩 꺼내 자식(작업 하나 서브트리)을 돌린다.
    실패하면 max_attempts 번까지 다시 하고, 그래도 안 되면 failed 에 적고 다음 작업으로 넘어간다 (안 멈추고 끝까지).
    blackboard['abort'] 가 생기면 (배터리 부족 등) 남은 작업을 멈추고 FAILURE."""

    def __init__(self, name, child, max_attempts=None):
        super().__init__(name)
        self.type = 'Decorator'
        self.child = child
        self.children = [child]
        self.max_attempts = int(max_attempts or CFG['max_attempts'])
        self._attempt = 0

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
            bb['task'] = bb['queue'].pop(0)
            bb['no_retry'] = False
            bb['holding'] = False
            bb['picked'] = False
            bb['task_t0'] = time.monotonic()
            self._attempt = 1
            t = bb['task']
            say(agent, f'작업 시작: {t["item"]} → {t["seat"]} (남은 작업 {len(bb["queue"])}개)')
        st = await self.child.run(agent, bb)
        if st == Status.RUNNING:
            self.status = Status.RUNNING
            return self.status
        t = bb['task']
        same = lambda f: f['item'] == t['item'] and f['seat'] == t['seat']  # noqa: E731
        record = lambda result: bb.setdefault('records', []).append({  # noqa: E731
            'item': t['item'], 'seat': t['seat'], 'result': result, 'attempts': self._attempt, 'picked': bool(bb.get('picked')),
            'time_s': round(time.monotonic() - bb.get('task_t0', time.monotonic()), 1), 'round': bb.get('round', 0)})
        if st == Status.SUCCESS:
            bb['failed'] = [f for f in bb['failed'] if not same(f)]   # 앞서 포기했다가 다시 가져와 성공한 것
            bb['done'].append(t)
            say(agent, f'작업 성공: {t["item"]} → {t["seat"]}')
            record('success')
            bb['task'] = None
        elif bb.get('abort'):
            bb['failed'].append(dict(t, reason=bb['abort']))
            record('abort')
            bb['task'] = None
        elif self._attempt < self.max_attempts and not bb.get('no_retry'):
            self._attempt += 1
            say(agent, f'작업 실패: {t["item"]} → {t["seat"]}, 다시 시도 {self._attempt}/{self.max_attempts}', 'warn')
        else:
            bb['failed'] = [f for f in bb['failed'] if not same(f)] + [dict(t, reason=bb.get('last_error', '알 수 없음'))]
            if bb.get('holding') is not False:
                # 물건을 든 채로(또는 쥐었는지 모르는 채로) 다음 작업(식기함에서 또 집기)으로 갈 수 없다 → 멈추고 사람이 확인
                bb['abort'], bb['abort_kind'] = f'{t["item"]} 을 든 채 작업 포기 — 사람이 확인', 'holding'
                say(agent, f'작업 포기: {t["item"]} 을 든 채라 남은 작업을 멈춥니다', 'error')
            else:
                say(agent, f'작업 포기: {t["item"]} → {t["seat"]} ({bb.get("last_error", "")}), 다음 작업으로', 'warn')
            record('giveup')
            bb['task'] = None
        self.child.reset()
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        self.child.halt()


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
        self.timeout = float(CFG['timeouts_s'][key])
        self._t0 = None
        self._wait0 = None
        self._token = None
        self._stop_reason = None

    def fail(self, agent, bb, reason):
        bb['last_error'] = f'{self.name}: {reason}'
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
    """Nav2 목표점 이동. target: holder(식기함 앞) | seat(현재 작업의 자리 앞) | home."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, NavigateToPose, 'nav')
        self.target = target
        self.name = f'GoTo[{target}]'

    def skip_motion(self, agent, bb):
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
        if self.target == 'seat':
            p = seat_entry(bb['task']['seat'])['approach']
        else:
            p = PLACES[self.target]
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(p)
        goal.pose.header.stamp = agent.ros_bridge.node.get_clock().now().to_msg()
        say(agent, f'이동: {self.target} ({p["x"]:.2f}, {p["y"]:.2f}, {p.get("yaw_deg", 0):.0f}°)')
        return goal


class Align(TimedAction):
    """Nav2 도착 뒤 마지막 맞추기. use_align=false 면 건너뛴다 (아직 서버가 없을 때)."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, AlignToStation, 'align')
        self.target = target
        self.name = f'Align[{target}]'

    def skip_motion(self, agent, bb):
        return None if CFG['use_align'] else Status.SUCCESS

    def _build_goal(self, agent, bb):
        goal = AlignToStation.Goal()
        goal.station = bb['task']['seat'] if self.target == 'seat' else self.target
        return goal

    def judge(self, result, agent, bb):
        if not result.success:
            return self.fail(agent, bb, f'맞추기 실패 ({result.message})')
        say(agent, f'맞추기 완료: 거리 오차 {result.distance_error_m * 100:.1f} cm, 각도 오차 {result.angle_error_deg:.1f}°')
        return Status.SUCCESS


class FindObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, FindObject_, 'find')

    def _build_goal(self, agent, bb):
        bb['object_pose'] = None
        goal = FindObject_.Goal()
        goal.object = bb['task']['item']
        return goal

    def judge(self, result, agent, bb):
        if not result.found:
            return self.fail(agent, bb, f'{bb["task"]["item"]} 못 찾음 ({result.message})')
        bb['object_pose'] = result.pose
        say(agent, f'찾음: {bb["task"]["item"]} (확신도 {result.confidence:.2f})')
        return Status.SUCCESS


class PickObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, PickObject_, 'pick')

    def _build_goal(self, agent, bb):
        goal = PickObject_.Goal()
        goal.object = bb['task']['item']
        if bb.get('object_pose') is not None:
            goal.pose = bb['object_pose']
        return goal

    def judge(self, result, agent, bb):
        bb['holding'] = bool(result.holding_object)
        bb['picked'] = bb.get('picked') or bool(result.holding_object)
        if not result.success:
            if result.holding_object:
                # 쥐었지만 이동 자세까지 못 감. 새로 집지도, 그대로 주행하지도 않는다 → 이동 자세로 만든 뒤 멈추고 사람 확인
                bb['abort'], bb['abort_kind'] = f'{bb["task"]["item"]} 을 쥔 채 집기 실패 — 사람 확인', 'holding'
            return self.fail(agent, bb, f'집기 실패 ({result.message}, 쥐고 있음={result.holding_object})')
        if not result.holding_object:
            return self.fail(agent, bb, '집기 성공이라는데 쥐고 있지 않다고 보고함')
        say(agent, f'집음: {bb["task"]["item"]} (이동 자세)')
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        bb['holding'] = None
        if not bb.get('abort'):
            bb['abort'], bb['abort_kind'] = f'{bb["task"]["item"]} 집기 결과 모름 (쥐었는지 모름) — 사람 확인', 'holding'


class PlaceObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, PlaceObject_, 'place')

    def _build_goal(self, agent, bb):
        t = bb['task']
        goal = PlaceObject_.Goal()
        goal.object = t['item']
        goal.seat = t['seat']
        goal.target = make_pose(seat_entry(t['seat'])['place'][t['item']])
        return goal

    def judge(self, result, agent, bb):
        bb['holding'] = bool(result.holding_object)
        if not result.success:
            if result.holding_object:
                # 놓기 전에 실패해서 아직 쥐고 있다 (서버는 지지 위치가 확인되기 전에는 그리퍼를 열지 않는다).
                # 다시 할 때는 집기를 건너뛰고 (Holding) 이동 자세로 만든 뒤 자리에서 놓기만 다시 한다.
                return self.fail(agent, bb, f'놓기 실패, 아직 쥐고 있음 ({result.message})')
            # 놓은 뒤 실패 (예: 놓았지만 위치·방향이 틀림): 빈손. 물건이 어디 있는지 모르므로 바로 다시 하지 않고,
            # 완료 확인(CheckSetting)이 빠졌다고 하면 다시 가져온다.
            bb['no_retry'] = True
            bb['drops'] = bb.get('drops', 0) + 1
            return self.fail(agent, bb, f'놓기 실패, 손은 비었음 ({result.message})')
        if result.holding_object:
            return self.fail(agent, bb, '놓기 성공이라는데 아직 쥐고 있다고 보고함')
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

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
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
        if bb.get('abort') or bb.get('round', 0) >= CFG['recheck_rounds']:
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
            say(agent, '완료 확인: 빠진 것 ' + ', '.join(f'{m["item"]}@{m["seat"]}' for m in self._missing) + ' → 다시 가져옴')
            bb['queue'] += self._missing
        else:
            say(agent, '완료 확인: 모든 자리 세트 있음')
        self._reset_state()
        self.status = Status.SUCCESS
        return self.status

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
        for f in bb.get('failed', []):
            if f.get('reason') == bb.get('abort'):
                continue
            ask_help(agent, bb, f'{ko_seat(f["seat"])}에 {ko_item(f["item"])}을(를) 놓지 못했습니다. '
                                f'{ko_item(f["item"])}을(를) 직접 놓아 주세요.')
        sc = self.score(bb)
        failed = '; '.join(f'{f["item"]}@{f["seat"]}({f.get("reason", "")})' for f in bb.get('failed', []))
        say(agent, f'MISSION_DONE 주문 "{bb.get("order")}": 성공 {len(bb.get("done", []))}개, 실패 {len(bb.get("failed", []))}개, '
                   f'{dt:.0f} s, 점수 {sc["total"]}, 도움 요청 {len(bb.get("helps", []))}회'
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
        }
        try:
            d = os.path.expanduser(CFG['log_dir'])
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, 'runs.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
        except OSError as e:
            say(agent, f'결과 기록 실패: {e}', 'warn')
