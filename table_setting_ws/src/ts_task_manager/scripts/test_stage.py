#!/usr/bin/env python3
"""가까운 목표 시험 (11/26 실물 3차). test_stage.sh 가 부른다. 약 1분.
places.yaml ① holder_s1 주차 자리 (0.30, -0.34, 0°) → 대기 자리 (-0.70, -0.34), 도킹 방향 0°.
  near  LIMO 가 대기 자리 위 (-0.68, -0.33) 에 반대 방향 (180°) 으로 서 있음: 대기 자리로 가는 Nav2 를 보내지 않고, 제자리 회전 ±180° 로 도킹 방향
  far   LIMO 가 멀리 (-2.5, 1.0, 0°): 예전처럼 대기 자리로 Nav2, 목표 방향은 도킹 방향 0° (지금 자리 → 대기 자리 방향이 아님)
고정 자세는 fake_pose.py 가 낸다 (움직이지 않음). 식기함 도킹까지만 본다.
"""
import os
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import bt_test_cases as T  # noqa: E402

res = []


def check(name, ok, detail=''):
    res.append(bool(ok))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


def run(name, pose, order=None, env=None, fake_env=None):
    e = dict(os.environ, FAKE_POSE=pose or '0:0:0', ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '80'), **(fake_env or {}))
    os.environ['ROS_DOMAIN_ID'] = e['ROS_DOMAIN_ID']
    # pose=None: 지도 자리를 안 냄 (Nav2 feedback 남은 거리로만 판단하는 길)
    fp = subprocess.Popen([sys.executable, os.path.join(HERE, 'fake_pose.py')], env=e, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) \
        if pose else None
    try:
        if order:
            return T.run_case('stage', name, dict({'TS_ITEMS': 'cup'}, **(env or {})), table=order, seats='', timeout=40)
        return T.run_case('stage', name, dict({'TS_ITEMS': 'cup'}, **(env or {})), table=1, seats=1, timeout=20)
    finally:
        if fp is not None:
            fp.send_signal(signal.SIGINT)
            fp.wait(timeout=5)


r = run('near', '-0.68:-0.33:180')
navs = [x for x in r.lines(r'이동: holder_s1 대기 자리')]
spins = [e[4] for e in r.starts('spin')]
check('near: 대기 자리 Nav2 를 안 보냄', not navs and r.has(r'GoTo\[holder_stage\]: 이미 목표'), navs[:1] + r.lines('이미 목표')[:1])
check('near: 제자리 회전 ±180° 로 도킹 방향', any(abs(abs(float(re.search(r'([-+]\d+)°', s).group(1))) - 180) <= 2 for s in spins), spins)
check('near: 도킹까지 감', bool(r.starts('dock')), len(r.starts('dock')))
r = run('far', '-2.5:1.0:0')
navs = r.lines(r'이동: holder_s1 대기 자리')
check('far: 대기 자리로 Nav2, 목표 방향 = 도킹 방향 0°', bool(navs) and navs[0].endswith(', 0°)'), navs[:1])
check('far: 도킹까지 감', bool(r.starts('dock')), len(r.starts('dock')))
# 홈 (places home (-0.40, 0.34, 0°)): 홈 위에 반대 방향 → Nav2 없이 도착 뒤 회전 180°
r = run('home_near', '-0.39:0.34:180', order='home')
check('home_near: 홈 Nav2 안 보냄, 도착 뒤 홈 방향으로 회전', r.has(r'GoTo\[home\]: 이미 목표') and not r.starts('nav')
      and any('180' in e[4] for e in r.starts('spin')) and r.has('MISSION_DONE 홈 복귀'), [e[4] for e in r.starts('spin')])
# 멀리서 홈, Nav2 가 남은 거리 0.05 m 에서 안 끝남 → 5 s 뒤 도착으로 보고 취소, 그 뒤 회전
r = run('home_far_near_stall', None, order='home', env={'MOCK_NAV_NEAR': 'home:1'})   # 지도 자리 없음 → feedback 0.05 가 5 s → 도착
check('home_far: 남은 거리 0.05 m 멈춤 → 도착으로 봄 (취소 뒤 성공)', r.has('도착 근처 멈춤') and r.has('MISSION_DONE 홈 복귀')
      and not r.has('GoTo\\[home\\] 실패'), r.lines('도착 근처')[:1])
# Nav2 feedback 이 0.05 에서 안 끝남 + 지도 자리로 목표 0.10 m → 5 s 기다리지 않고 바로 도착 (11/26 실물 5차)
r = run('home_arrive_by_map', '-0.30:0.34:0', order='home',
        env={'MOCK_NAV_NEAR': 'home:1', 'TS_CFG': '{"dock": {"near_goal_m": 0.05}}'})
nav = r.starts('nav')
stop = [e[3] for e in r.events if e[1] == 'nav' and e[0] == '정지']
check('home_arrive_by_map: 지도 자리 0.10 m → 바로 도착 (3 s 안에 취소)', r.has('도착: 지도 자리로 목표까지 0.10 m') and nav and stop
      and stop[0] - nav[0][3] < 3.0 and r.has('MISSION_DONE 홈 복귀'), r.lines('도착: 지도')[:1])
# 대기 자리 0.25 m 앞에서 Nav2 가 못 들어감 (제자리걸음) → 도착으로 보고 회전 → 도킹 (11/26 실물 6차, 식탁 앞 0.18·0.21 m)
r = run('stage_stall_near', '-0.45:-0.34:0', env={'MOCK_NAV_STALL': 'holder_s1:1', 'TS_CFG': '{"nav_progress_s": 1.0}'})
check('stage_stall_near: 0.25 m 에서 멈춤 → 도착으로 보고 도킹', r.has('대기 자리 0.25 m 에서 멈춤 → 도착으로 보고 도킹') and bool(r.starts('dock'))
      and not r.has('위치 다시 맞추기 \\+'), r.lines('대기 자리 0.')[:1])
# 자리에서 빠진 직후 홈 Nav2 가 102 (11/26 실물) → 0.2 m 더 빠지고 바로 다시 → 홈 (지도 자리 없이: 빠지기는 흉내 시험 길)
r = T.run_case('stage', 'home_102_after_leave', {'TS_ITEMS': 'cup', 'MOCK_NAV_ERR': 'home:102:1'}, table=1, seats=1, timeout=60)
homes = [e for e in r.starts('nav') if e[4].startswith('(-0.40, 0.34)')]
check('home_102_after_leave: 102 → 더 빠지고 바로 다시 → 홈', r.has('Nav2 오류 102 → .* 더 빠지고 바로 다시') and len(homes) == 2
      and '성공 1개' in r.done_line(), r.lines('102')[:2])
# 식기함 옆 (① 주차 자리, 판 가장자리 0.14 m) 에서 빠질 줄 없이 홈 주문 (11/26 실물: 도킹 실패 뒤 홈 → 판 옆에서 바로 Nav2 제자리걸음)
# → Nav2 보다 먼저 옆면을 따라 빠지기 시작 (자세가 고정이라 빠지기는 막힘으로 끝남: 홈 Nav2 는 안 보내야 함)
r = run('home_from_board_side', '0.30:-0.34:0', order='home',
        fake_env={'FAKE_FURN': '[{"kind": "holder", "center": [0.30, 0.0], "yaw": 0.0, "dims": [0.6, 0.4]}]'})
check('home_from_board_side: 판 옆이면 Nav2 전에 먼저 빠짐', r.has('빠질 줄 없음, 하지만 holder') and r.has('앞으로 곧게 빠짐')
      and not r.starts('nav'), r.lines('LeaveStation|빠짐')[:2])
# 대기 자리에서 도킹이 실패 (가구 옆에 안 들어감) → 다음 가지의 빠지기는 빠지지 않아야 함 (11/26 실물 10차: 다시 할 때마다 같은 줄로
# 0.64 m 씩 또 빠짐. 대기 자리에서 '앞으로' 가면 가구 옆면을 따라 끝까지 들어간다)
r = run('dock_fail_at_stage', '-0.70:-0.34:0', env={'MOCK_PARK_FAIL': 'holder_s1:1'})
check('dock_fail_at_stage: 도킹 실패 뒤 빠지기 안 함 (아직 가구 옆이 아님)', r.has('holder_s1 에서 빠질 필요 없음 \\(아직 가구 옆이 아님')
      and not r.has('앞으로 곧게 빠짐') and len(r.starts('dock')) >= 2, r.lines('빠질 필요|곧게 빠짐')[:2])
# 빠지기가 계속 못 나감 (자세 고정 = 몸이 안 움직임) → 같은 빠지기 되풀이 없이 앞 → 뒤 → 비스듬히 → 도움 필요로 멈춤 (11/26 실물 10차)
r = run('leave_no_loop', '0.30:-0.34:0', order='home', env={'TS_CFG': '{"dock": {"exit_stall_s": 1.0}}'},
        fake_env={'FAKE_FURN': '[{"kind": "holder", "center": [0.30, 0.0], "yaw": 0.0, "dims": [0.6, 0.4]}]'})
n_fwd, n_back, n_lat = len(r.lines('앞으로 곧게 빠짐')), len(r.lines('옆면 따라 뒤로 빠짐')), len(r.lines('비스듬히 0.12 m 멀어짐'))
check('leave_no_loop: 앞·뒤·비스듬히 한 번씩, 그다음 도움 필요로 멈춤', (n_fwd, n_back, n_lat) == (1, 1, 1)
      and r.has('도움 필요: .* 옆에서 빠지지 못함') and not r.starts('nav'), f'앞 {n_fwd} 뒤 {n_back} 비스듬 {n_lat}, {r.lines("도움 필요")[:1]}')
# 지도 자리 없이 (Nav2 feedback 만) 대기 자리 0.24 m 에서 제자리걸음 → 도착으로 보고 도킹 (11/26 실물 21:13 b25b91d: 안 걸렸음)
r = run('stage_stall_024_feedback', None, env={'MOCK_NAV_STALL': 'holder_s1:1', 'MOCK_NAV_STALL_D': '0.24', 'TS_CFG': '{"nav_progress_s": 1.0}'})
check('stage_stall_024_feedback: 0.24 m 멈춤 → 도착으로 보고 도킹 (StationFailed 없음)', r.has('대기 자리 0.24 m 에서 멈춤 → 도착으로 보고 도킹')
      and bool(r.starts('dock')) and not r.has('StationFailed'), r.lines('대기 자리')[:2])
print(f'\n결과: {sum(res)}/{len(res)} 통과')
sys.exit(0 if all(res) else 1)
