#!/usr/bin/env python3
"""팔 도달 끝 계산 (Webots 없이): 물건 자리를 joint1 쪽(또는 x / y 축)으로 s cm 당겼을 때, 그 둘레로 옮긴 물건을
인식+계산 집기 계획(plan_at: 쥐기·다가가기·들기·운반 자세 IK + 실물 관절 한계)이 몇 % 풀 수 있는가.
옮김 = 반지름 5 cm 원 안 1 cm 격자 (81 점) 와 시험 십자 (0, ±1, ±2, ±3, ±5 cm, 17 점). 확정 배치 파일은 바꾸지 않는다.
usage: SCEN_REAL=1 SCEN_PLATE_VERTICAL=1 python3 reach_table.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import percep_core as C  # noqa: E402
import scenario_layout as L  # noqa: E402

DISC = [(dx / 100, dy / 100) for dx in range(-5, 6) for dy in range(-5, 6) if dx * dx + dy * dy <= 25]
CROSS = [(0, 0)] + [(s * o / 100, 0) for o in (1, 2, 3, 5) for s in (1, -1)] + [(0, s * o / 100) for o in (1, 2, 3, 5) for s in (1, -1)]


def ok(item, k, pose, xy):
    try:
        C.plan_at(item, k, pose, xy)
        return True
    except ValueError:
        return False


def rate(item, k, pull, mode):
    pose = L.STATIONS[L.ITEM_STATION[item]]
    c = np.array(L.ITEMS[item][k]['xy'])
    if mode == 'joint1':
        j1 = np.array(L.joint1_world(pose))
        u = (j1 - c) / np.linalg.norm(j1 - c)
    elif mode == 'x':
        u = np.array([np.sign(pose[0] - c[0]) or 1.0, 0.0])
    else:
        u = np.array([0.0, np.sign(pose[1] - c[1])])
    c2 = c + u * pull
    return [100 * np.mean([ok(item, k, pose, c2 + d) for d in S]) for S in (DISC, CROSS)]


if __name__ == '__main__':
    pulls = (0, 0.01, 0.02, 0.03, 0.04, 0.05)
    for mode in ('joint1', 'x', 'y'):
        print('== 당기는 방향: %s' % {'joint1': '팔 축(joint1) 쪽', 'x': 'LIMO 앞뒤(x) 쪽', 'y': 'LIMO 옆(y) 쪽'}[mode])
        for item, k in (('cup', 0), ('cup', 1), ('plate', 0), ('plate', 1), ('spoon', 0), ('chopsticks', 0)):
            if True:
                row = [rate(item, k, p, mode) for p in pulls]
                print('%s%d  ' % (item, k + 1) + '  '.join('%dcm: 원 %3.0f%% 십자 %3.0f%%' % (p * 100, a, b) for p, (a, b) in zip(pulls, row)))
