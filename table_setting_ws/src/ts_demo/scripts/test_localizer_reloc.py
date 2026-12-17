#!/usr/bin/env python3
"""ts_localizer 위치 고치기 (LocCore: 추적 + 전역 재위치 + 잃음) 오프라인 시험. ROS 없음, 가짜 라이다 (test_demo_fake.ray_scan).

  python3 test_localizer_reloc.py

맵 = 11/26 실물 map.yaml 값 (식기함 (1.62, -1.71), 1번 식탁 (0.88, -3.20)). LIMO 는 두 가구 앞을 천천히 지나간다.
  A. 2 m · 90° 틀린 시작 -> 두 가구가 보이면 '전역 재위치' 로 10 cm · 3° 안
  B. 11/26 19:3x 실물 restore 값 (-2.27, 2.98, 13°) 시작 -> 같음
  C. 맞는 시작 -> 전역 재위치 없음, 내내 5 cm · 2° 안 (튐 없음)
  D. 식기함 하나만 보임 (식탁은 맵에만), 2 m · 90° 틀림, 잃음 상태 -> 틀린 자리로 안 튐 (대칭 두 해가 애매)
  E. 식탁 하나만 보임, 2 m · 10° 틀림, 잃음 -> 안 튐 (식탁은 90° 대칭이라 하나로는 못 정함)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'nav2'))
os.environ.setdefault('FAKE_SPEED', '1')
import test_demo_fake as tdf      # noqa: E402
import geom_detect as gd          # noqa: E402
import ts_localizer as tl         # noqa: E402

compose, inv, wrap = tl.compose, tl.inv, tl.wrap
HOLDER = ((1.62, -1.71), 0.0)
TABLE = ((0.88, -3.20), 0.35)
FURN = [{'kind': 'holder', 'center': list(HOLDER[0]), 'yaw': HOLDER[1], 'dims': [0.60, 0.40], 'verified': False, 'key': 'holder'},
        {'kind': 'table', 'center': list(TABLE[0]), 'yaw': TABLE[1], 'dims': [0.65, 0.61], 'verified': False, 'key': 'table1'}]
FAR = (np.array([30.0, 30.0]), 0.0)


def world(holder=True, table=True):
    return {'holder': (np.array(HOLDER[0]), HOLDER[1]) if holder else FAR,
            'table': (np.array(TABLE[0]), TABLE[1]) if table else (np.array([-30.0, 30.0]), 0.0),
            'table2': (np.array([30.0, -30.0]), 0.0), 'legs': [], 'people': []}


def path(n=60):
    """두 가구를 1.2~1.8 m 에서 보며 천천히 옆으로 가고 조금씩 돈다 (참 map 자세)."""
    out = []
    for k in range(n):
        s = k / (n - 1)
        out.append((0.0 + 0.8 * s, -1.2 - 0.5 * s, math.radians(-55 - 25 * s)))
    return out


def run(name, start_err, W, lost=False, n=60, seed=0):
    rng = np.random.default_rng(seed)
    M_true = (0.4, -0.3, math.radians(20))         # 참 map->odom (아무 값)
    target = compose(M_true, start_err) if start_err is not None else M_true
    core = tl.LocCore({})
    if lost:
        core.move_s = 99.0                         # 이미 오래 움직였는데 못 고침
    now, logs, srcs, errs = 1000.0, [], [], []
    for T in path(n):
        o = compose(inv(M_true), T)
        r = np.asarray(tdf.ray_scan(W, T, rng=rng), float)
        det = gd.detect(-math.radians(tdf.FOV), math.radians(tdf.INC), r, 0.103)
        res = core.update(now, target, o, det, FURN)
        if res is not None:
            target = res['map_odom']
            srcs.append(res['source'])
            if res['log']:
                logs.append(res['log'])
            core.note_accept(now)
            if lost:
                core.move_s = 99.0
        P = compose(target, o)
        errs.append((math.hypot(P[0] - T[0], P[1] - T[1]), abs(math.degrees(wrap(P[2] - T[2])))))
        now += 0.5
    print('== %s: 고침 %d (전역 %d), 끝 오차 %.3f m %.1f°, 최대 %.3f m %.1f°' % (
        name, len(srcs), srcs.count('global'), errs[-1][0], errs[-1][1], max(e[0] for e in errs), max(e[1] for e in errs)))
    for x in logs:
        if x.startswith('전역'):
            print('   ' + x)
    if core.reject:
        print('   마지막 거절: %s' % core.reject)
    return srcs, errs


def main():
    bad = []
    s, e = run('A 2 m·90° 틀린 시작', (1.5, -1.3, math.radians(90)), world())
    if 'global' not in s or e[-1][0] > 0.10 or e[-1][1] > 3:
        bad.append('A')
    st = compose(inv((0.4, -0.3, math.radians(20))), (-2.27, 2.98, math.radians(13)))    # 실물 restore 값을 map->odom 오차로
    s, e = run('B 실물 restore 값 시작', st, world())
    if 'global' not in s or e[-1][0] > 0.10 or e[-1][1] > 3:
        bad.append('B')
    s, e = run('C 맞는 시작', None, world())
    if 'global' in s or max(x[0] for x in e) > 0.05 or max(x[1] for x in e) > 2:
        bad.append('C')
    s, e = run('D 식기함 하나만, 90° 틀림, 잃음', (1.5, -1.3, math.radians(90)), world(table=False), lost=True)
    if 'global' in s:
        bad.append('D')
    s, e = run('E 식탁 하나만, 10° 틀림, 잃음', (1.5, -1.3, math.radians(10)), world(holder=False), lost=True)
    if 'global' in s:
        bad.append('E')
    s, e = run('F 식기함 하나만, 2 m·10° 틀림, 잃음 (맞는 쪽으로만 튀어야)', (1.5, -1.3, math.radians(10)), world(table=False), lost=True)
    if 'global' in s and (e[-1][0] > 0.10 or e[-1][1] > 3):
        bad.append('F')
    print('실패: %s' % ', '.join(bad) if bad else '모두 통과')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
