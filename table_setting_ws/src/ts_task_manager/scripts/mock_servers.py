#!/usr/bin/env python3
"""BT 시험용 가짜 서버. 진짜 서버(Nav2, 찾기·집기·놓기·맞추기·완료 확인)가 생기기 전에 BT 흐름만 확인한다.
진짜 서버가 생기면 그 부분만 끄면 된다 (MOCK_ONLY 로 고르기).

띄우는 것 (이름은 config.yaml table_setting.names 기본값과 같다):
  액션  /navigate_to_pose (nav2_msgs/NavigateToPose), /ts/align_to_station, /ts/find_object, /ts/pick_object, /ts/place_object
  서비스 /ts/fold_arm, /ts/carry_arm (std_srvs/Trigger), /ts/check_setting (ts_interfaces/CheckSetting)

환경 변수:
  MOCK_TIME=1.0           걸리는 시간 배율 (0.1 이면 10배 빠르게)
  MOCK_FAIL="find:0.3"    단계별 실패 확률: nav, align, find,
                          pick (빈손 실패), pick_hold (쥔 채 실패),
                          place (놓기 전 실패 = 계속 쥠), place_drop (놓은 뒤 실패 = 빈손)
  MOCK_SEED=1             난수 시드 (같은 결과 재현)
  MOCK_LOSE="cup@table1_seat1"   완료 확인 때 한 번 '빠졌다'고 답할 것 (다시 가져오기 시험)
  MOCK_ONLY="find,pick"   이것만 띄움 (기본: 전부)
"""
import os
import random
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
from ts_interfaces.action import AlignToStation, FindObject, PickObject, PlaceObject
from ts_interfaces.srv import CheckSetting

SCALE = float(os.environ.get('MOCK_TIME', '1.0'))
FAIL = {k: float(v) for k, v in (x.split(':') for x in os.environ.get('MOCK_FAIL', '').split(',') if ':' in x)}
ONLY = {x for x in os.environ.get('MOCK_ONLY', '').split(',') if x}
LOSE = {x for x in os.environ.get('MOCK_LOSE', '').split(',') if '@' in x}
rng = random.Random(int(os.environ.get('MOCK_SEED', '0')))
lock = threading.Lock()
DURATION = {'nav': 4.0, 'align': 1.5, 'find': 2.0, 'pick': 8.0, 'place': 6.0, 'fold': 2.0}


def fails(kind):
    with lock:
        return rng.random() < FAIL.get(kind, 0.0)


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
                cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=self.cb))
        if not ONLY or 'fold' in ONLY:
            self.create_service(Trigger, '/ts/fold_arm', self.fold, callback_group=self.cb)
            self.create_service(Trigger, '/ts/carry_arm', self.carry, callback_group=self.cb)
        if not ONLY or 'check' in ONLY:
            self.create_service(CheckSetting, '/ts/check_setting', self.check, callback_group=self.cb)
        self.get_logger().info(f'가짜 서버 준비 (시간 x{SCALE}, 실패 {FAIL or "없음"}, 빠짐 {LOSE or "없음"})')

    def execute(self, kind, typ, handle):
        g = handle.request
        what = {'nav': lambda: f'({g.pose.pose.position.x:.2f}, {g.pose.pose.position.y:.2f})',
                'align': lambda: g.station, 'find': lambda: g.object, 'pick': lambda: g.object,
                'place': lambda: f'{g.object} → {g.seat}'}[kind]()
        self.get_logger().info(f'[{kind}] 시작 {what}')
        end = time.monotonic() + DURATION[kind] * SCALE
        while time.monotonic() < end:
            if handle.is_cancel_requested:
                handle.canceled()
                self.get_logger().info(f'[{kind}] 취소됨')
                return typ.Result()
            time.sleep(0.05)
        res = typ.Result()
        bad = fails(kind)
        if kind == 'nav':
            if bad:
                handle.abort()
                self.get_logger().info('[nav] 실패 (abort)')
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
        self.get_logger().info(f'[{kind}] 끝 {"실패" if bad else "성공"}')
        return res

    def fold(self, _req, res):
        time.sleep(DURATION['fold'] * SCALE)
        res.success, res.message = True, '이동 자세'
        self.get_logger().info('[fold] 팔 접음')
        return res

    def carry(self, _req, res):
        time.sleep(DURATION['fold'] * SCALE)
        res.success, res.message = True, '쥔 채 이동 자세'
        self.get_logger().info('[carry] 쥔 채 이동 자세')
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
