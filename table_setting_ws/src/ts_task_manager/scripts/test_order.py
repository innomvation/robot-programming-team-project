#!/usr/bin/env python3
"""주문 글의 물건 이름 시험 (11/26 리드). test_order.sh 가 부른다.
A. parse_order_items 만: 한국어, 영어, 섞음, 이름 없음, 모르는 낱말, 묶음 이름 (수저·종이컵), 중복, 가운뎃점.
B. 흉내 서버 + BT: "1 1 컵 접시" 주문이 접시 → 컵 (우선순위 순) 두 개만 집는지.
C. 홈 복귀 주문 ("home"·"홈"·"출발 자리" …): 쉴 때는 팔 정리 → 홈 → 보고, 주문 하는 중에는 거절.
형식: "<테이블> <인원> [물건 ...]" 예: "1번 테이블 1명 컵 접시", "1 1 cup,plate". 나눔 = 빈칸·쉼표·가운뎃점.
"""
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
PY_BT_ROS = os.environ.get('PY_BT_ROS', os.path.expanduser('~/py_bt_ros'))
sys.path.insert(0, PY_BT_ROS)
sys.path.insert(0, os.path.join(HERE, '..', 'scenarios', 'table_setting'))
sys.path.insert(0, HERE)
for k in ('TS_ITEMS', 'TS_CFG'):
    os.environ.pop(k, None)

from modules import utils as _u  # noqa: E402
_u.set_config(os.path.join(HERE, '..', 'scenarios', 'table_setting', 'config.yaml'))
import bt_nodes as B  # noqa: E402
import bt_test_cases as T  # noqa: E402

res = []


def check(name, ok, detail=''):
    res.append(bool(ok))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


print('== A. 주문 글 읽기 ==')
for name, text, want, unk in (
        ('한국어', '1번 테이블 1명 컵 접시', ['plate', 'cup'], []),
        ('영어 (쉼표)', '1 1 cup,plate', ['plate', 'cup'], []),
        ('섞음 (가운뎃점)', '1 1 젓가락·cup·접시', ['plate', 'cup', 'chopsticks'], []),
        ('이름 없음 → 기본', '1번 테이블 2명 세팅', [], []),
        ('모르는 낱말은 무시', '1 1 컵 포크', ['cup'], ['포크']),
        ('묶음 이름 수저·종이컵', '1 1 수저 종이컵', ['cup', 'spoon', 'chopsticks'], []),
        ('중복 무시', '1 1 컵 cup 컵', ['cup'], [])):
    got, u = B.parse_order_items(text)
    check(f'A {name}: "{text}"', got == want and u == unk, f'물건 {got}, 모름 {u}')

print('== B. 흉내 서버 + BT: "1 1 컵 접시" ==')
r = T.run_case('order', 'named_items', {}, table=1, seats=1, timeout=150, order_extra=('컵', '접시'))
check('B1 끝까지', bool(r.done_line()), r.done_line()[:120])
check('B2 접시 → 컵 두 개만 집음 (우선순위 순)', r.items_of('pick') == ['plate', 'cup'], r.items_of('pick'))
check('B3 성공 2개 (기대 개수도 2개라 완료 안내)', '성공 2개' in r.done_line() and any('완료했습니다' in x for x in r.says), r.says[-1:])
print('== C. 홈 복귀 주문 ==')
for text in ('home', '홈', '출발 자리', ' 출발자리 복귀 ', 'HOME'):
    check(f'C0 "{text}" 는 홈 복귀', B.is_home_order(text))
check('C0 "1 1 홈" 은 홈 복귀가 아님 (물건 주문)', not B.is_home_order('1 1 홈'))
r = T.run_case('order', 'go_home', {}, table='출발', seats='자리', timeout=60)
check('C1 쉴 때 "출발 자리" → 팔 정리 → 홈 → 보고', r.has('MISSION_DONE 홈 복귀') and len(r.starts('nav')) == 1 and len(r.starts('fold')) == 1
      and not r.starts('find'), r.done_line()[:100])
import re as _re  # noqa: E402
ph = [x for x in _re.findall(r'단계 /ts/phase: (\w+)', r.bt_raw)]
check('C2 단계 drive → idle (팔 정리는 arm)', ph[-2:] == ['drive', 'idle'], ph)
r = T.run_case('order', 'home_while_busy', {'TS_ITEMS': 'cup'}, table=1, seats=1, timeout=120, later_orders=((2.0, 'home'),))
check('C3 주문 하는 중 "home" 은 거절하고 주문은 끝까지', r.has('홈 복귀 거절: "home"') and '성공 1개' in r.done_line()
      and not r.has('MISSION_DONE 홈 복귀'), r.lines('홈 복귀')[:2])
print(f'\n결과: {sum(res)}/{len(res)} 통과')
sys.exit(0 if all(res) else 1)
