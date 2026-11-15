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
    'names': {
        'order': '/ts/order', 'status': '/ts/status', 'nav': '/navigate_to_pose', 'align': '/ts/align_to_station',
        'find': '/ts/find_object', 'pick': '/ts/pick_object', 'place': '/ts/place_object',
        'fold': '/ts/fold_arm', 'carry': '/ts/carry_arm', 'check': '/ts/check_setting',
        'say': '/ts/say',                  # 스피커로 말할 문장 (std_msgs/String). 사람에게 도움을 청할 때 쓴다
    },
    'item_names': {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'},   # 말할 때 쓰는 이름
    'log_dir': '~/.ros/ts_runs',           # 주문마다 결과 한 줄을 runs.jsonl 에 남긴다 (성공률·시간·도움 횟수 집계용). None 이면 안 남김
    # 자체 채점표 (RoboCup@Home Set the Table 채점표를 참고해 정한 임시 점수. docs/design/evaluation.md)
    'score': {'pick': 50, 'place': 100, 'all_bonus': 250, 'help': -100, 'drop': -40},
}


def _cfg():
    c = deepcopy(DEFAULTS)
    user = config.get('table_setting') or {}
    for k, v in user.items():
        if isinstance(v, dict) and isinstance(c.get(k), dict):
            c[k].update(v)
        else:
            c[k] = v
    if os.environ.get('TS_ITEMS'):             # 시험용: TS_ITEMS=plate,cup
        c['items'] = [x for x in os.environ['TS_ITEMS'].split(',') if x]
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


# ---------------------------------------------------------------- 주문 · 반복 ----------------------------------------------------

class OrderReceived(Node):
    """/ts/order (std_msgs/String, 예: "1 2" = 1번 테이블 2자리)를 기다렸다가 작업 목록을 만든다. 기다리는 동안 RUNNING."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'
        self._msg = None
        self._handled = None
        agent.ros_bridge.node.create_subscription(String, CFG['names']['order'], self._on_msg, 10)

    def _on_msg(self, msg):
        self._msg = msg

    async def run(self, agent, bb):
        msg = self._msg
        if msg is None or msg is self._handled:
            self.status = Status.RUNNING
            return self.status
        self._handled = msg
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
                   'abort': None, 't0': time.monotonic(), 'records': [], 'stage_fail': {}, 'helps': [], 'drops': 0})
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
                bb['abort'] = f'{t["item"]} 을 든 채 작업 포기 — 사람이 확인'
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
            bb['abort'] = f'배터리 부족 {self._v:.1f} V'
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
    """서버 대기 시간·실행 시간 제한, 거절된 goal 은 바로 FAILURE. 실패 이유는 blackboard['last_error'] 에 남긴다."""

    def __init__(self, name, agent, spec, key):
        super().__init__(name, agent, (spec, CFG['names'][key]))
        self.key = key
        self.timeout = float(CFG['timeouts_s'][key])
        self._t0 = None
        self._wait0 = None
        self._rejected = False

    def fail(self, agent, bb, reason):
        bb['last_error'] = f'{self.name}: {reason}'
        stage = bb.setdefault('stage_fail', {})          # 단계별 실패 횟수 (결과 기록용)
        stage[self.key] = stage.get(self.key, 0) + 1
        say(agent, f'{self.name} 실패: {reason}', 'warn')
        self.status = Status.FAILURE
        return self.status

    async def run(self, agent, bb):
        now = time.monotonic()
        if self._rejected:
            self._rejected = False
            return self.fail(agent, bb, '서버가 요청을 거절함')
        if self._phase == 'idle':
            if not self.client.server_is_ready():
                if self._wait0 is None:
                    self._wait0 = now
                if now - self._wait0 > CFG['server_wait_s']:
                    self._wait0 = None
                    return self.fail(agent, bb, f'서버 {CFG["names"][self.key]} 없음')
                self.status = Status.RUNNING
                return self.status
            self._wait0 = None
            self._t0 = now
        elif self._t0 is not None and now - self._t0 > self.timeout:
            self.halt()
            self.state_unknown(agent, bb)
            return self.fail(agent, bb, f'시간 초과 {self.timeout:.0f} s')
        st = await super().run(agent, bb)
        if self._phase == 'idle':
            self._t0 = None
            self._goal_handle = None
        return st

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self._rejected = True
        super()._on_goal_response(future)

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
        if self._goal_handle is not None and self._phase != 'idle':
            self._goal_handle.cancel_goal_async()
        self._goal_handle = None
        self._phase = 'idle'
        self._t0 = None


# ---------------------------------------------------------------- 단계별 노드 ----------------------------------------------------

class GoTo(TimedAction):
    """Nav2 목표점 이동. target: holder(식기함 앞) | seat(현재 작업의 자리 앞) | home."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, NavigateToPose, 'nav')
        self.target = target
        self.name = f'GoTo[{target}]'

    async def run(self, agent, bb):
        if self.target == 'home' and bb.get('holding') is not False and bb.get('order'):
            if self._phase == 'idle':
                say(agent, '물건을 쥐었거나 쥐었는지 몰라 홈으로 가지 않고 제자리에서 멈춥니다 — 사람 확인', 'error')
                self.status = Status.SUCCESS
                return self.status
        return await super().run(agent, bb)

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

    async def run(self, agent, bb):
        if not CFG['use_align']:
            self.status = Status.SUCCESS
            return self.status
        return await super().run(agent, bb)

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
                bb['abort'] = f'{bb["task"]["item"]} 을 쥔 채 집기 실패 — 사람 확인'
            return self.fail(agent, bb, f'집기 실패 ({result.message}, 쥐고 있음={result.holding_object})')
        if not result.holding_object:
            return self.fail(agent, bb, '집기 성공이라는데 쥐고 있지 않다고 보고함')
        say(agent, f'집음: {bb["task"]["item"]} (이동 자세)')
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        bb['holding'] = None
        bb['abort'] = f'{bb["task"]["item"]} 집기 결과 모름 (쥐었는지 모름) — 사람 확인'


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
        bb['abort'] = f'{bb["task"]["item"]} 놓기 결과 모름 (쥐었는지 모름) — 사람 확인'



class SafeArm(Node):
    """실패 뒤 팔을 편 채 두지 않는다 (어깨 ID12 과부하). 빈손이면 /ts/fold_arm (접기), 쥐고 있거나 모르면 /ts/carry_arm
    (그리퍼를 연 채로 두지 않고 쥔 채 이동 자세). 둘 다 std_srvs/Trigger.
    서버가 없거나 실패해도 로그만 남기고 SUCCESS (뒤따르는 AlwaysFailure 가 작업 실패를 알린다)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        node = agent.ros_bridge.node
        self.clients = {k: node.create_client(Trigger, CFG['names'][k]) for k in ('fold', 'carry')}
        self._future = None
        self._t0 = None
        self._key = 'fold'

    def _done(self):
        self._future, self._t0 = None, None
        self.status = Status.SUCCESS
        return self.status

    async def run(self, agent, bb):
        now = time.monotonic()
        if self._future is None:
            if self._t0 is None:
                self._t0 = now
                self._key = 'fold' if bb.get('holding') is False else 'carry'
            client = self.clients[self._key]
            if not client.service_is_ready():
                if now - self._t0 > CFG['server_wait_s']:
                    say(agent, f'팔 정리 서버 {CFG["names"][self._key]} 없음 — 팔을 직접 확인하세요', 'error')
                    return self._done()
                self.status = Status.RUNNING
                return self.status
            say(agent, '팔 천천히 접기' if self._key == 'fold' else '쥔 채 이동 자세로')
            self._future = client.call_async(Trigger.Request())
        if self._future.done():
            res = self._future.result()
            if res is None or not res.success:
                say(agent, f'팔 정리 실패: {getattr(res, "message", "")} — 팔을 직접 확인하세요', 'error')
            return self._done()
        if now - self._t0 > CFG['timeouts_s'][self._key]:
            say(agent, '팔 정리 시간 초과 — 팔을 직접 확인하세요', 'error')
            return self._done()
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        self._future, self._t0 = None, None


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
        dt = time.monotonic() - bb.get('t0', time.monotonic())
        # 도움 요청: 무엇이 안 됐는지, 무엇을 해 주면 되는지 말한다 (막연한 "도와주세요" 대신)
        if bb.get('abort'):
            ask_help(agent, bb, f'작업을 멈췄습니다. 이유: {bb["abort"]}. 로봇 팔과 물건을 확인해 주세요.')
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
        }
        try:
            d = os.path.expanduser(CFG['log_dir'])
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, 'runs.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
        except OSError as e:
            say(agent, f'결과 기록 실패: {e}', 'warn')
