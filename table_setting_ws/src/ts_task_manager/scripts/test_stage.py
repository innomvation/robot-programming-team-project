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


def run(name, pose):
    e = dict(os.environ, FAKE_POSE=pose, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '80'))
    os.environ['ROS_DOMAIN_ID'] = e['ROS_DOMAIN_ID']
    fp = subprocess.Popen([sys.executable, os.path.join(HERE, 'fake_pose.py')], env=e, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        return T.run_case('stage', name, {'TS_ITEMS': 'cup'}, table=1, seats=1, timeout=20)
    finally:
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
print(f'\n결과: {sum(res)}/{len(res)} 통과')
sys.exit(0 if all(res) else 1)
