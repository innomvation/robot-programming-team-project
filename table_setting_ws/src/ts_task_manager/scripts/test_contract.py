#!/usr/bin/env python3
"""집기·놓기 서버 규칙(docs/design/pick-place-contract.md) 시험. 가짜 서버(mock_servers.py)를 띄우고 액션을 직접 보낸다. 약 15초.

사용: test_contract.sh  (또는 ROS 를 source 한 셸에서 python3 test_contract.py)
시험: 1 결과 필드 (error_code·held_object_id·판정 근거) · 2 같은 task_id 재요청 = 움직이지 않고 처음 결과 ·
      3 동시 요청 거절 · 4 feedback 단계 순서 · 5 취소 → 멈춘 뒤 쥔 채 carry (빈손이면 접기) 하고 나서 canceled
진짜 서버(김정후)가 생기면 MOCK_ONLY 에서 pick,place 를 빼고 같은 시험을 진짜 서버에 돌릴 수 있다 (CONTRACT_NO_MOCK=1).
"""
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from ts_interfaces.action import PickObject, PlaceObject

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.environ.get('CONTRACT_LOG', '/tmp/ts_contract_mock.log')
checks = []


def check(name, ok, detail=''):
    checks.append(ok)
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


def main():
    mock = None
    if os.environ.get('CONTRACT_NO_MOCK') != '1':
        env = dict(os.environ, MOCK_TIME=os.environ.get('MOCK_TIME', '0.15'), MOCK_ONLY='pick,place')
        mock = subprocess.Popen([sys.executable, '-u', os.path.join(HERE, 'mock_servers.py')], env=env,
                                stdout=open(LOG, 'w'), stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node('ts_contract_test')
    pick = ActionClient(node, PickObject, '/ts/pick_object')
    place = ActionClient(node, PlaceObject, '/ts/place_object')
    try:
        if not (pick.wait_for_server(timeout_sec=15) and place.wait_for_server(timeout_sec=15)):
            check('서버 준비', False, '15 s 안에 /ts/pick_object·/ts/place_object 없음')
            return 1

        def send(client, goal, fb=None):
            f = client.send_goal_async(goal, feedback_callback=fb)
            rclpy.spin_until_future_complete(node, f, timeout_sec=10)
            return f.result()

        def result(h, timeout=20):
            f = h.get_result_async()
            rclpy.spin_until_future_complete(node, f, timeout_sec=timeout)
            return f.result()

        def motions():
            with open(LOG) as fh:
                return sum(1 for ln in fh if 'MOTION 시작' in ln)

        # 1·4 결과 필드 + feedback 단계
        stages = []
        g = PickObject.Goal(object='cup', task_id='c-1')
        h = send(pick, g, lambda m: stages.append(m.feedback.stage))
        r = result(h)
        res = r.result
        check('1 집기 결과 필드: success·holding·error_code 0·held_object_id cup·판정 그리퍼',
              h.accepted and r.status == GoalStatus.STATUS_SUCCEEDED and res.success and res.holding_object and res.error_code == 0
              and res.held_object_id == 'cup' and res.judged_by_gripper and not res.duplicate,
              'error_code %d, held %r, gripper %.2f' % (res.error_code, res.held_object_id, res.gripper_position))
        check('4 feedback 단계 1→2→3→4→5 (다가가기·쥐기·들기·carry·쥠 확인)', stages == [1, 2, 3, 4, 5], str(stages))

        # 2 같은 task_id 재요청
        n0 = motions()
        t0 = time.monotonic()
        h2 = send(pick, PickObject.Goal(object='cup', task_id='c-1'))
        r2 = result(h2)
        el = time.monotonic() - t0
        time.sleep(0.3)
        check('2 같은 task_id 재요청 → 움직이지 않고 처음 결과 (duplicate=true)',
              h2.accepted and r2.result.duplicate and r2.result.success == res.success and r2.result.held_object_id == 'cup'
              and motions() == n0 and el < 1.0, '%.2f s, 새 동작 %d' % (el, motions() - n0))

        # 3 동시 요청 거절 (집기 진행 중 놓기·다른 집기)
        h3 = send(place, PlaceObject.Goal(object='cup', seat='table1_seat1', task_id='p-1'))
        time.sleep(0.2)
        h4 = send(place, PlaceObject.Goal(object='plate', seat='table1_seat1', task_id='p-2'))
        h5 = send(place, PlaceObject.Goal(object='cup', seat='table1_seat1', task_id='p-1'))
        r3 = result(h3)
        check('3 놓기 진행 중 다른 놓기(p-2)·같은 task_id 진행 중(p-1) → 거절, 먼저 것은 끝까지',
              h3.accepted and not h4.accepted and not h5.accepted and r3.result.success,
              '먼저 %s, p-2 %s, p-1 다시 %s' % (h3.accepted, h4.accepted, h5.accepted))

        # 5 취소: 쥐기 단계 뒤 취소 → 쥔 채 carry 자세를 한 뒤 canceled
        stages = []
        h6 = send(pick, PickObject.Goal(object='plate', task_id='c-2'), lambda m: stages.append(m.feedback.stage))
        t_end = time.monotonic() + 10
        while 2 not in stages and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        t0 = time.monotonic()
        cf = h6.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cf, timeout_sec=5)
        r6 = result(h6)
        el = time.monotonic() - t0
        check('5 쥔 뒤 취소 → 멈춤 → 쥔 채 carry 자세 → canceled (error_code 6, holding true, 그리퍼 안 엶)',
              r6.status == GoalStatus.STATUS_CANCELED and r6.result.error_code == PickObject.Result.ERR_CANCELED
              and r6.result.holding_object and r6.result.held_object_id == 'plate' and 6 in stages and el >= 0.25,
              '%.2f s (접기/carry 시간 포함), %s, 단계 %s' % (el, r6.result.message, stages))
        # 다음 요청은 받는다 (취소 뒤 팔이 비었음)
        h7 = send(pick, PickObject.Goal(object='spoon', task_id='c-3'))
        r7 = result(h7)
        check('5b 취소 뒤 새 요청은 받음', h7.accepted and r7.result.success, '')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if mock:
            mock.terminate()
            mock.wait(5)
    print('SUMMARY: %d/%d PASS (가짜 서버 로그 %s)' % (sum(checks), len(checks), LOG))
    return 0 if all(checks) else 1


if __name__ == '__main__':
    sys.exit(main())
