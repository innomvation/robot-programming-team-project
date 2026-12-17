#!/usr/bin/env python3
"""실물 시범(LeRobot 데이터)에서 "쥔 순간" 팔 관절값을 뽑아 시뮬 집기 자세로 쓴다 (11/18 팀장 지시).

쥔 순간 = action[:, 5](그리퍼 명령) < 0.2 가 처음 된 프레임 + 9. 그 관절값(observation.state 앞 5개)의 시범별 중앙값을
위치별로, 다가가는 자세 = 그 1.0 s 전 자세의 중앙값. joint2 는 실물 한계 -1.684 안쪽으로 자른다.
pandas 가 필요하다: ~/lerobot-venv/bin/python scripts/extract_demo_grasp.py  -> config/environment.yaml 의
scenario.demo 에 붙여 넣을 YAML 을 출력.
"""
import os
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import omx_ik  # noqa: E402

FPS = 30
PLATE = '~/lerobot_data/raw1116b/omx_f_plate_pick_black_1116'
CUP = '~/lerobot_data/raw1116b/omx_f_cup_pick_black_1116'
UT = '~/Downloads/hamin_1117/extracted/omx_f_11_17_2'
SETS = [   # (물건, 위치 번호, 데이터, 시범 번호, 뺄 시범)
    ('plate', 1, PLATE, '0,4~29', {1, 2, 3, 19, 23, 45}), ('plate', 2, PLATE, '30~57', {1, 2, 3, 19, 23, 45}),
    ('cup', 1, CUP, '2~24', {0, 1, 25}), ('cup', 2, CUP, '26~50', {0, 1, 25}),
    ('chopsticks', 1, UT, '0~24', set()), ('chopsticks', 2, UT, '25~49', set()),
    ('spoon', 1, UT, '50~72', set()), ('spoon', 2, UT, '73~98', set()),
]


def eps(spec):
    out = []
    for part in spec.split(','):
        a, _, b = part.partition('~')
        out += list(range(int(a), int(b or a) + 1))
    return out


def grab(root, ep):
    df = pd.read_parquet(os.path.join(root, 'data', 'chunk-000', 'episode_%06d.parquet' % ep))
    st = np.stack(df['observation.state'].values)
    ac = np.stack(df['action'].values)
    idx = np.where(ac[:, 5] < 0.2)[0]
    if len(idx) == 0:
        return None
    i = min(idx[0] + 9, len(st) - 1)
    return st[i][:5], st[max(0, i - FPS)][:5]


def fmt(q):
    return '[' + ', '.join('%.4f' % v for v in q) + ']'


print('  demo:   # scripts/extract_demo_grasp.py 출력 (시범 쥔 순간 관절값 중앙값, rad). fk = LIMO 기준 손끝 (m)')
cur = None
for item, pos, root, spec, skip in SETS:
    root = os.path.expanduser(root)
    G, P = [], []
    for e in eps(spec):
        if e in skip:
            continue
        r = grab(root, e)
        if r is not None:
            G.append(r[0])
            P.append(r[1])
    g, p = np.median(G, 0), np.median(P, 0)
    for q in (g, p):
        q[1] = max(q[1], -1.684)
    if item != cur:
        print('    %s:' % item)
        cur = item
    f = omx_ik.fk(list(g))
    print('      - {n: %d, grasp: %s, pre: %s, fk: [%.3f, %.3f, %.3f]}' % (len(G), fmt(g), fmt(p), *f))
