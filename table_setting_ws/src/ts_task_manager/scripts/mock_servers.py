#!/usr/bin/env python3
"""BT 시험용 가짜 서버. 진짜 서버(Nav2, 찾기·집기·놓기·맞추기·완료 확인)가 생기기 전에 BT 흐름만 확인한다.
진짜 서버가 생기면 그 부분만 끄면 된다 (MOCK_ONLY 로 고르기).

띄우는 것 (이름은 config.yaml table_setting.names 기본값과 같다):
  액션  /navigate_to_pose (nav2_msgs/NavigateToPose), /ts/align_to_station, /ts/find_object, /ts/pick_object, /ts/place_object
  서비스 /ts/fold_arm, /ts/carry_arm (std_srvs/Trigger), /ts/check_setting (ts_interfaces/CheckSetting)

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

시험용 기록: 움직이는 서버(nav, align, find, pick, place, fold, carry)는 아래 형식의 줄을 남긴다.
  MOTION 시작 pick#3 t=1731740000.123 ...
  MOTION 취소요청 pick#3 t=...
  MOTION 정지 pick#3 t=... (취소됨 | 성공 | 실패 | abort)
  시험(test_safety.sh)은 이 줄로 "한 동작이 멈추기 전에 다른 동작이 시작되지 않았나"를 확인한다.
"""
import itertools
import os
import random
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
from ts_interfaces.action import AlignToStation, FindObject, PickObject, PlaceObject
from ts_interfaces.srv import CheckSetting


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
rng = random.Random(int(os.environ.get('MOCK_SEED', '0')))
lock = threading.Lock()
DURATION = {'nav': 4.0, 'align': 1.5, 'find': 2.0, 'pick': 8.0, 'place': 6.0, 'fold': 2.0}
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
        specs = [('nav', NavigateToPose, '/navigate_to_pose'), ('align', AlignToStation, '/ts/align_to_station'),
                 ('find', FindObject, '/ts/find_object'), ('pick', PickObject, '/ts/pick_object'),
                 ('place', PlaceObject, '/ts/place_object')]
        self.servers = []
        for kind, typ, name in specs:
            if ONLY and kind not in ONLY:
                continue
            self.servers.append(ActionServer(
                self, typ, name, execute_callback=lambda h, k=kind, t=typ: self.execute(k, t, h),
                goal_callback=lambda _g, k=kind: self.accept(k),
                cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=self.cb))
        if (not ONLY or 'fold' in ONLY) and ARM != 'missing':
            self.create_service(Trigger, '/ts/fold_arm', lambda q, r: self.arm('fold', r), callback_group=self.cb)
            self.create_service(Trigger, '/ts/carry_arm', lambda q, r: self.arm('carry', r), callback_group=self.cb)
        if not ONLY or 'check' in ONLY:
            self.create_service(CheckSetting, '/ts/check_setting', self.check, callback_group=self.cb)
        knobs = {k: v for k, v in [('느린 응답', SLOW_ACCEPT), ('느린 취소', SLOW_CANCEL), ('취소 무시', IGNORE_CANCEL),
                                   ('안 끝남', HANG), ('팔', ARM)] if v}
        self.get_logger().info(f'가짜 서버 준비 (시간 x{SCALE}, 실패 {FAIL or "없음"}, 빠짐 {LOSE or "없음"}, {knobs or ""})')

    def motion(self, event, kind, gid, extra=''):
        self.get_logger().info(f'MOTION {event} {kind}#{gid} t={time.time():.3f} {extra}')

    def accept(self, kind):
        d = SLOW_ACCEPT.get(kind, 0.0) * SCALE
        if d > 0:
            self.get_logger().info(f'[{kind}] goal 응답을 {d:.2f} s 늦게 보냄')
            time.sleep(d)
        return GoalResponse.ACCEPT

    def execute(self, kind, typ, handle):
        g = handle.request
        gid = next(_ids)
        what = {'nav': lambda: f'({g.pose.pose.position.x:.2f}, {g.pose.pose.position.y:.2f})',
                'align': lambda: g.station, 'find': lambda: g.object, 'pick': lambda: g.object,
                'place': lambda: f'{g.object} → {g.seat}'}[kind]()
        hang = take_hang(kind)
        self.motion('시작', kind, gid, what + (' (스스로 안 끝남)' if hang else ''))
        end = time.monotonic() + DURATION[kind] * SCALE
        cancel_t = None
        while True:
            now = time.monotonic()
            if cancel_t is None and handle.is_cancel_requested:
                cancel_t = now
                self.motion('취소요청', kind, gid, '(무시함)' if kind in IGNORE_CANCEL else
                            (f'({SLOW_CANCEL[kind] * SCALE:.2f} s 더 움직인 뒤 멈춤)' if kind in SLOW_CANCEL else ''))
            if cancel_t is not None and kind not in IGNORE_CANCEL and now >= cancel_t + SLOW_CANCEL.get(kind, 0.0) * SCALE:
                handle.canceled()
                self.motion('정지', kind, gid, '(취소됨)')
                return typ.Result()
            if cancel_t is None and not hang and now >= end:
                break
            time.sleep(0.02)
        res = typ.Result()
        bad = fails(kind)
        if kind == 'nav':
            if bad:
                handle.abort()
                self.motion('정지', kind, gid, '(abort)')
                return res
        elif kind == 'align':
            res.success, res.distance_error_m, res.angle_error_deg = not bad, 0.012, 1.5
        elif kind == 'find':
            res.found = not bad
            res.confidence = 0.85 if not bad else 0.0
            res.pose.header.frame_id = 'base_link'
            res.pose.pose.position.x, res.pose.pose.position.z = 0.22, 0.05
            res.message = '' if not bad else '후보 없음'
        elif kind == 'pick':
            hold_fail = not bad and fails('pick_hold')
            res.success = not bad and not hold_fail
            res.holding_object = not bad
            res.message = '' if res.success else ('그리퍼 끝까지 닫힘 (빈손)' if bad else '쥐었지만 이동 자세로 못 감')
            bad = bad or hold_fail
        elif kind == 'place':
            drop_fail = not bad and fails('place_drop')
            res.success = not bad and not drop_fail
            res.holding_object = bad                     # 놓기 전 실패면 아직 쥐고 있음
            res.message = '' if res.success else ('놓을 곳 막힘, 그리퍼 안 엶' if bad else '놓았지만 방향 틀림')
            if res.success:
                self.placed.setdefault(g.seat, set()).add(g.object)
            bad = bad or drop_fail
        handle.succeed()
        self.motion('정지', kind, gid, '(실패)' if bad else '(성공)')
        return res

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


def main():
    rclpy.init()
    node = Mock()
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
