#!/usr/bin/env python3
"""[시뮬 전용] Webots 실행기 시연 에피소드 반복: 배치를 바꿔 가며 진짜 실행기(demo_runner.py run --live)를 끝없이 돌린다.

  python3 webots_demo_episodes.py --state ~/.ts_webots_demo [--types a,b,c,d,e] [--items plate,cup,spoon,chopsticks] [--seed N]
  (run_webots_demo.sh 가 띄움. Webots·감독·팔 대역·Nav2·RViz 는 그 스크립트가 먼저 띄움)

배치 종류 (세상 = 출발 자세, x 앞·y 왼쪽, 실행기 설정 prior 기준):
  a 기본: 식기함 왼쪽 앞 (1.05, 0.75) 90°, 식탁 오른쪽 앞 (2.3, -1.05) 근처 (손으로 놓은 만큼 흔듦). 물건은 LIMO 쪽 긴 옆면 가까이
  b 먼 옆면: 배치는 a 와 같고 물건이 식기함 먼 긴 옆면·짧은 옆면 쪽 -> 네 옆면 집기로 돌아가야 함
  c 식기함이 구역 밖: 식기함을 고정 배치 구역(prior zone) 밖 다른 방향·더 먼 곳에
  d 식탁이 다른 곳: 식탁이 왼쪽·뒤·먼 곳, 방향도 무작위 (자리 변 = 식기함에 가까운 변이 바뀜)
  e 사람 지나감: 식기함·식탁을 2~4 m 떨어뜨리고, 식탁으로 갈 때마다 사람이 길을 가로지름. c·d 에도 가끔 사람
에피소드마다: 실행기 끄기 -> 감독에 배치 -> home 다시 기록 (demo.sh pose home 과 같음) -> 위치 추정 노드 다시 켬 -> Nav2 costmap 지움 ->
실행기 실행 -> 끝나면 한 줄 결과 (~/webots_demo.log): 종류, 성공/실패, 이유, 시간, 놓은 물건, 사람 막음과 반응.
"""
import argparse
import glob
import json
import math
import os
import random
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import demo_sim_common as C  # noqa: E402

PKG = os.path.abspath(os.path.join(HERE, '..'))
DEMO = os.path.abspath(os.environ.get('TS_DEMO_DIR') or os.path.join(PKG, '..', 'ts_demo'))   # TS_DEMO_DIR: 다른 실행기 (A/B 비교의 예전 코드 worktree)
RUNNER = os.path.join(DEMO, 'scripts', 'demo_runner.py')
NAV_SRC = os.path.expanduser(os.environ.get('TS_NAV_SRC', '~/rpt-aruco/table_setting_ws/src/ts_navigation'))
RUN_ID = time.strftime('%m%d_%H%M%S')   # 에피소드 로그 이름 앞 (관리자를 다시 켜도 안 덮어씀)
TYPE_KO = {'tb': '실제 방 + 식기함·식탁 사이 막힘 (벽·낮은 상자·검은 상자)', 'tl': '실제 방 + 식탁 비슷한 것 5 개 (크기 다름)', 'pn': '실제 방, 물건 가까운 옆면', 'pf': '실제 방, 물건 먼 옆면',
           'pl': '실제 방, 물건 왼쪽 끝', 'pr': '실제 방, 물건 오른쪽 끝', 'pc': '실제 방, 물건 가운데',
           'real': '실제 방 (11/23 사진·16:43 등록)', 'r': '실제 시연 배치 (식기함 왼쪽 벽, 식탁 오른쪽 벽)', 'a': '기본 배치', 'b': '물건이 먼 옆면', 'c': '식기함이 구역 밖', 'd': '식탁이 다른 곳', 'e': '사람이 지나감', 'f': '비슷한 물체 많음', 'g': '사이에 장애물'}
# RViz 글자는 한글 글꼴이 없어 영어로 (RViz TEXT_VIEW_FACING 은 기본 글꼴만)
TYPE_EN = {'tb': 'real room + blocked between holder and table', 'tl': 'real room + 5 table look-alikes', 'pn': 'items near side', 'pf': 'items far side', 'pl': 'items left end',
           'pr': 'items right end', 'pc': 'items center', 'real': 'real room (photo 11/23)', 'r': 'real demo layout (walls)', 'a': 'default layout', 'b': 'items on far side', 'c': 'holder outside prior zone', 'd': 'table elsewhere', 'e': 'people crossing', 'f': 'look-alikes', 'g': 'obstacle between'}
STEP_EN = {'holder': 'to holder', 'pick': 'pick', 'table': 'to table', 'place': 'place', 'home': 'to start'}
STEP_KO = {'holder': '식기함으로', 'pick': '집기', 'table': '식탁으로', 'place': '놓기', 'home': '출발 자리로'}


def log_line(path, s):
    line = '%s %s' % (time.strftime('%m-%d %H:%M:%S'), s)
    print(line, flush=True)
    with open(path, 'a') as f:
        f.write(line + '\n')


# ------------------------------------------------------------------ 배치
def furn_ok(h, t, start=(0.0, 0.0, 0.0)):
    H = C.rect_corners(h[:2], h[2], C.HOLDER['top'])
    T = C.rect_corners(t[:2], t[2], C.TABLE['top'])
    S = C.rect_corners(start[:2], start[2], (0.6, 0.6))
    dc = math.hypot(h[0] - t[0], h[1] - t[1])
    return C.poly_gap(H, T) >= 1.0 and 2.0 <= dc <= 4.0 and C.poly_gap(H, S) >= 0.45 and C.poly_gap(T, S) >= 0.45


def items_on(h, mode, rng, names):
    """식기함 위 물건 세상 자리. mode near = LIMO(출발) 쪽 긴 옆면에서 0.10 안, far = 먼 긴 옆면 / 짧은 옆면 섞음."""
    hx, hy, hyaw = h
    n_out = C.compose(C.inv(h), (0.0, 0.0, 0.0))[:2]          # 출발점의 식기함 틀 좌표
    near_sgn = 1.0 if n_out[1] >= 0 else -1.0                  # 출발 쪽 긴 옆면 (식기함 틀 y 부호)
    half_x, half_y = C.HOLDER['top'][0] / 2, C.HOLDER['top'][1] / 2
    out = {}
    slots = [-0.15, -0.05, 0.05, 0.15]
    rng.shuffle(slots)
    ends = [-1, 1] if near_sgn > 0 else [1, -1]       # 출발에서 식기함을 볼 때 왼쪽 끝 = 식기함 틀 x 부호 (아래에서 고름)
    for k, it in enumerate(names):
        if mode in ('left', 'right'):
            # 짧은 옆면 (끝) 쪽 판 위. 출발 자리에서 볼 때 왼쪽/오른쪽 끝 (출발 -> 식기함 방향 기준)
            ex = (math.cos(hyaw), math.sin(hyaw))                   # 식기함 긴 변 방향 (+x 끝)
            nh = max(1e-6, math.hypot(hx, hy))
            to_h = (hx / nh, hy / nh)
            left_of_view = (to_h[0] * ex[1] - to_h[1] * ex[0]) < 0      # +x 끝이 출발에서 볼 때 왼쪽인가 (확인 필요: 시뮬로 확인 안 함)
            sx_ = (1.0 if left_of_view else -1.0) * (1.0 if mode == 'left' else -1.0)
            lx, ly = sx_ * (half_x - 0.07 - 0.03 * (k // 2)), (0.06 if k % 2 else -0.06)
        elif mode == 'center':
            lx, ly = (k - 1.5) * 0.06, (0.05 if k % 2 else -0.05)
        elif mode == 'near':
            lx, ly = slots[k] + rng.uniform(-0.02, 0.02), near_sgn * (half_y - 0.10)
        elif mode == 'farall':
            lx, ly = slots[k] + rng.uniform(-0.02, 0.02), -near_sgn * (half_y - 0.10)
        else:
            r = rng.random()
            if r < 0.6:      # 먼 긴 옆면
                lx, ly = slots[k] + rng.uniform(-0.02, 0.02), -near_sgn * (half_y - 0.10)
            else:            # 짧은 옆면 (끝)
                lx, ly = rng.choice([-1, 1]) * (half_x - 0.08), rng.uniform(-0.06, 0.06)
                # 같은 끝에 겹치지 않게 조금씩
                ly += 0.07 * (k % 2) - 0.035
        x, y, _ = C.compose(h, (lx, ly, 0.0))
        out[it] = [round(x, 3), round(y, 3)]
    return out


def real_layout(names, rng):
    """실제 시연 방 (리드 11/23 사진 + 실물 실행기 16:43 등록, 맵 틀 -> 출발 자리 home (-0.97, 3.10, 24°) 틀로 옮김):
    식기함 맵 (0.00, 4.36, +112°) -> (1.40, 0.76, +88°), 식탁 맵 (1.61, 4.14, +113°) -> (2.78, -0.10, +89°) (두 판 나란히, 1.6 m 사이).
    뒤 벽 = 식기함 긴 축 방향 (+y) 뒤 (가정: 사진의 '식기함 뒤 벽'). 그 벽 앞에 검은 케이스·파란 가방 (식기함 뒤 약 1.5 m)·둥근 의자 2 개,
    식탁 앞오른쪽 약 1.5 m 에 의자 2 개와 초록 작업대. 바닥 멀티탭·전선은 낮고 가늘어 라이다·감독 판정에 안 넣음."""
    h, t = (1.399, 0.757, math.radians(88.0)), (2.78, -0.099, math.radians(89.0))
    L = {'start': [0.0, 0.0, 0.0], 'holder': [round(v, 4) for v in h], 'table': [round(v, 4) for v in t],
         'items': items_on(h, 'near', rng, names), 'people': False}
    L['clutter'] = {'wall_back': [1.5, 2.65, 0.0], 'case4535': [1.15, 2.35, 0.3], 'bag': [1.75, 2.40, 0.0],
                    'stool2': [0.35, 2.35, 0.0], 'stool3': [2.55, 2.35, 0.0],
                    'stool4': [3.95, -1.15, 0.0], 'stool': [4.30, -0.70, 0.0], 'bench': [4.60, -1.70, 0.0]}
    return L


def sample_layout(kind, rng, names):
    if kind == 'real':
        return real_layout(names, rng)
    if kind in ('pn', 'pf', 'pl', 'pr', 'pc'):
        # 리드 11/23 밤: 식기함 위 물건이 가까운 옆면·먼 옆면·왼쪽 끝·오른쪽 끝·가운데일 때 맞는 옆면으로 가는지
        L = real_layout(names, rng)
        mode = {'pn': 'near', 'pf': 'farall', 'pl': 'left', 'pr': 'right', 'pc': 'center'}[kind]
        L['items'] = items_on(tuple(L['holder']), mode, rng, names)
        return L
    if kind == 'tb':
        # 리드 11/23 밤: 식기함 (1.40, 0.76, 88°) 과 식탁 (2.78, -0.10, 89°) 사이 (x 1.6 ~ 2.47) 를 막음.
        # 벽 1 m (y -0.30 ~ 0.70) 는 바로 가는 길을 막고 양 끝 (y 0.7 위·-0.3 아래) 으로 돌아가야 함. 낮은 상자 8 cm 는 라이다 아래 (깊이 카메라만),
        # 검은 상자는 반사가 약함 (실물에서 문제, 시뮬 라이다는 반사를 흉내 내지 않음)
        L = real_layout(names, rng)
        L['clutter'] = dict(L['clutter'])
        L['clutter'].update({'tb_wall': [2.03, 0.20, 0.0], 'tb_low': [2.00, -0.75, 0.0], 'tb_black': [2.05, 1.15, 0.0]})
        return L
    if kind == 'tl':
        # 리드 11/23 밤: 식탁 비슷한 것을 잔뜩 (식기함 근처·식탁 근처·먼 곳). 식기함을 먼저 찾고, 식기함 근처 후보부터 하나씩 확인해
        # 아니면 장애물로 기억하고 다음 후보로 가는지. tl_same 은 식탁과 같은 크기라 맵 상대 배치로만 가려짐
        L = real_layout(names, rng)
        L['clutter'] = dict(L['clutter'])
        L['clutter'].update({'tl_6060': [0.20, 1.55, 0.2], 'tl_7061': [3.10, 1.30, 0.0], 'tl_6550': [2.05, -1.10, 0.4],
                             'tl_8060': [3.60, -0.60, 1.2], 'tl_5555': [-0.60, 0.90, 0.0]})
        # 11/24 리드: 식탁과 크기까지 같은 상자 (tl_same 65x61) 는 뺌. 라이다는 색을 못 보므로 그건 '식탁이 하나 더 있음' 이지 오인 시험이 아님
        return L
    for _ in range(4000):
        g = rng.gauss
        h = (1.05 + g(0, 0.08), 0.75 + g(0, 0.08), math.radians(90 + g(0, 8)))
        t = (2.3 + g(0, 0.12), -1.05 + g(0, 0.12), math.radians(g(0, 12)))
        mode = 'near'
        if kind == 'b':
            mode = 'far'
        elif kind == 'c':
            zone = rng.choice(['behind_left', 'left_far', 'right_near', 'front_far'])
            box = {'behind_left': ((-2.2, -0.8), (0.6, 2.0)), 'left_far': ((0.0, 2.0), (2.1, 3.0)),
                   'right_near': ((0.0, 1.2), (-2.4, -1.4)), 'front_far': ((3.2, 4.2), (-0.3, 1.2))}[zone]
            h = (rng.uniform(*box[0]), rng.uniform(*box[1]), rng.uniform(-math.pi, math.pi))
            if zone == 'right_near':          # 식탁과 겹치지 않게 식탁을 조금 멀리
                t = (2.6 + g(0, 0.1), -1.0 + g(0, 0.1), t[2])
        elif kind == 'd':
            zone = rng.choice(['left', 'behind', 'far', 'right_far'])
            box = {'left': ((0.8, 2.6), (1.9, 3.0)), 'behind': ((-2.4, -1.2), (-1.0, 0.6)),
                   'far': ((3.4, 4.3), (-1.4, 0.6)), 'right_far': ((1.0, 2.5), (-3.2, -2.3))}[zone]
            t = (rng.uniform(*box[0]), rng.uniform(*box[1]), rng.uniform(-math.pi, math.pi))
        elif kind == 'r':
            # 실제 시연 배치 (CLAUDE.md·ADR: 식탁은 오른쪽 벽에 붙여 한 줄, 식기함은 짧은 변을 왼쪽 벽에). 시뮬 식탁은 하나라 첫 식탁만.
            # 벽 = 얇은 긴 상자 (wall_l y +1.75, wall_r y -1.90). 식기함 긴 변이 벽과 수직 (yaw 90°) -> 짧은 변 (40 cm) 이 왼쪽 벽에 닿음
            h = (1.0 + g(0, 0.05), 1.75 - 0.30 - 0.005, math.radians(90 + g(0, 2)))
            t = (2.3 + g(0, 0.08), -1.90 + 0.305 + 0.005, math.radians(g(0, 2)))
        elif kind == 'e':
            h = (1.0 + g(0, 0.1), 1.0 + g(0, 0.1), math.radians(90 + g(0, 10)))
            t = (2.9 + g(0, 0.2), -1.5 + g(0, 0.2), math.radians(g(0, 20)))
        if not furn_ok(h, t):
            continue
        L = {'start': [0.0, 0.0, 0.0], 'holder': [round(v, 4) for v in h], 'table': [round(v, 4) for v in t],
             'items': items_on(h, mode, rng, names)}
        # 리드 11/22 저녁: 모든 배치에 방해하는 사람 (a 만 가끔 사람 없는 기준 에피소드). 첫 방해는 1~2 분 안에 (Pedestrians.t_next)
        L['people'] = True          # 리드 11/23: 모든 에피소드에 방해하는 사람 (예전: a 는 30 % 를 사람 없는 기준으로)
        if kind == 'r':
            L['clutter'] = {'wall_l': [1.0, 1.775, 0.0], 'wall_r': [2.3, -1.925, 0.0]}
            return L
        if kind == 'g':
            L['clutter'] = place_between(L, rng)
            if not L['clutter']:
                continue
        else:
            L['clutter'] = place_clutter(L, rng, 9 if kind == 'f' else rng.randint(2, 4), near_zone=(kind == 'f'))
        return L
    raise RuntimeError('배치를 못 만듦 (%s)' % kind)


def place_between(L, rng):
    """배치 g (리드 11/22): 식기함-식탁 곧은 선 위에 상자·의자·통 1~2 개 (가구 윤곽과 0.6 m 넘게) -> 들고 돌아가야 함."""
    h, t = L['holder'], L['table']
    out, polys = {}, []
    H = C.rect_corners(h[:2], h[2], C.HOLDER['top'])
    T = C.rect_corners(t[:2], t[2], C.TABLE['top'])
    names = rng.sample(['box5050', 'chair', 'bin', 'box5535', 'stool'], rng.choice([1, 1, 2]))
    for i, nm in enumerate(names):
        for _ in range(200):
            f = rng.uniform(0.35, 0.65) if len(names) == 1 else (rng.uniform(0.3, 0.45) if i == 0 else rng.uniform(0.55, 0.7))
            x, y = h[0] + f * (t[0] - h[0]), h[1] + f * (t[1] - h[1])
            yaw = rng.uniform(-math.pi, math.pi)
            P = C.rect_corners((x, y), yaw, C.clutter_footprint(nm))
            if C.poly_gap(P, H) < 0.6 or C.poly_gap(P, T) < 0.6 or any(C.poly_gap(P, Q) < 0.5 for Q in polys):
                continue
            out[nm] = [round(x, 3), round(y, 3), round(yaw, 3)]
            polys.append(P)
            break
    return out


def place_clutter(L, rng, n, near_zone=False):
    """헷갈리는 물체 n 개 (리드 11/22): 가구 윤곽과 0.65 m 넘게 (옆면 통로 0.6 m), 출발 자리와 0.9 m, 서로 0.4 m 떨어지게.
    near_zone (배치 f) 이면 절반은 고정 배치 구역 근처 (식기함 구역 x 0.25~1.6 y 0.1~1.7, 식탁 구역 x 1.3~3.2 y -1.9~-0.15) 에."""
    names = [n for n in C.CLUTTER_ORDER if n not in C.REAL_ONLY]   # 벽·실제 방 물건은 배치 r·real 에서만
    rng.shuffle(names)
    if near_zone:                     # 배치 f: 가장 헷갈리는 것 (다리 없는 60x40 상자, 긴 장, 60x60) 은 늘 넣음
        for nm in ('box6060', 'cabinet', 'solid6040'):
            names.remove(nm)
            names.insert(0, nm)
    out, polys = {}, []
    H = C.rect_corners(L['holder'][:2], L['holder'][2], C.HOLDER['top'])
    T = C.rect_corners(L['table'][:2], L['table'][2], C.TABLE['top'])
    S = C.rect_corners((0.0, 0.0), 0.0, (0.5, 0.4))
    for i, nm in enumerate(names[:n]):
        for _ in range(300):
            if near_zone and i % 2 == 0:
                x, y = rng.choice([(rng.uniform(0.2, 1.8), rng.uniform(0.0, 1.9)), (rng.uniform(1.2, 3.4), rng.uniform(-2.1, -0.1))])
            else:
                x, y = rng.uniform(-2.6, 4.6), rng.uniform(-3.2, 3.2)
            yaw = rng.uniform(-math.pi, math.pi)
            P = C.rect_corners((x, y), yaw, C.clutter_footprint(nm))
            if C.poly_gap(P, H) < 0.65 or C.poly_gap(P, T) < 0.65 or C.poly_gap(P, S) < 0.9 or any(C.poly_gap(P, Q) < 0.4 for Q in polys):
                continue
            out[nm] = [round(x, 3), round(y, 3), round(yaw, 3)]
            polys.append(P)
            break
    return out


def person_path(limo, goal, L, rng):
    """LIMO -> 목표 선분의 중간쯤을 수직으로 가로지르는 사람 경로 (가구에서 0.4 m 넘게 떨어진 것만)."""
    lx, ly = limo[:2]
    gx, gy = goal
    d = math.hypot(gx - lx, gy - ly)
    if d < 0.8:
        return None
    ux, uy = (gx - lx) / d, (gy - ly) / d
    nx, ny = -uy, ux
    for _ in range(40):
        f = rng.uniform(0.35, 0.7)
        cx, cy = lx + ux * d * f, ly + uy * d * f
        sgn = rng.choice([-1, 1])
        a = (cx + sgn * nx * 2.4, cy + sgn * ny * 2.4)
        b = (cx - sgn * nx * 2.4, cy - sgn * ny * 2.4)
        ok = all(C.seg_rect_gap(a, b, L[k][:2], L[k][2], (C.HOLDER if k == 'holder' else C.TABLE)['top']) > 0.45 for k in ('holder', 'table'))
        if ok:
            return [list(a), list(b)]
    return None



class Pedestrians:
    """[시뮬 전용] 일부러 방해하는 사람 (리드 11/22·11/23): 가끔 LIMO 가 가려는 길 0.6~1.0 m 앞으로 걸어와 3~15 s 막아서고, LIMO 가 돌아가려 하면
    가끔 옆으로 한 걸음 따라 막고, 그 뒤 비켜 간다 (block). 또는 움직이는 LIMO 바로 앞 (0.9~1.3 m) 을 가로지른다 (cut).
    식기함 <-> 식탁 사이를 오가는 중이면 그 사이 (두 가구 가운데에 가장 가까운 길 위 점) 에 들어와 서 있는다 (between).
    닿음 판정 = 감독의 다리 간격 (people_gap). 가장 가까웠던 순간에 LIMO 가 움직였는지 (robot) / 서 있었는지 (person) 를 남긴다.
    가구는 0.4 m 넘게 비켜 다닌다. 세상 좌표 = 출발 자리 틀 (실행기 길 /ts/demo/scene 도 같은 틀). 사건마다 실행기 로그로 반응을 기록."""
    def __init__(self, R, L, rng, kind, t0):
        self.R, self.L, self.rng = R, L, rng
        self.gap = (8.0, 25.0) if kind == 'e' else (15.0, 40.0)
        self.t_next = time.time() + rng.uniform(8.0, 25.0)       # 첫 방해: 보는 사람이 1~2 분 안에 보게 (LIMO 가 움직이기 시작하면 바로)
        self.goal = {1: None, 2: None}     # 사람마다 지금 걸어가는 목표 (RViz 표시)
        self.cur = None            # 지금 사건 {id, kind, k, t0, phase, T, hold_until, shifts, min_gap, react}
        self.events = []
        self.k = 1
        self.n = 0
        self.last_limo = None
        self.speed = 0.0
        self.t0 = t0

    def walk(self, k, path, **kw):
        self.goal[k] = tuple(path[-1])
        self.R.send(op='person', k=k, path=path, **kw)

    def markers(self):
        """RViz 에 사람 표시 (리드 11/22): 사람 크기 원기둥 + 'person' 글자 + 걸어가는 목표 (점과 선). 세상 틀 = 'start' 틀."""
        M = self.R.Marker
        out = []
        T = self.R.truth or {}
        for k in (1, 2):
            p = (T.get('people') or [None, None])[k - 1]
            g = self.goal.get(k)
            col = (1.0, 0.45, 0.0) if k == 1 else (1.0, 0.1, 0.6)
            for j, typ in enumerate((M.CYLINDER, M.TEXT_VIEW_FACING, M.LINE_STRIP, M.SPHERE)):
                m = M()
                m.header.frame_id = 'start'
                m.ns, m.id, m.type = 'people', k * 10 + j, typ
                m.pose.orientation.w = 1.0
                show = p is not None and (j < 2 or g is not None)
                m.action = M.ADD if show else M.DELETE
                if show:
                    m.color.r, m.color.g, m.color.b, m.color.a = col[0], col[1], col[2], 0.85
                    if typ == M.CYLINDER:
                        m.pose.position.x, m.pose.position.y, m.pose.position.z = p[0], p[1], 0.85
                        m.scale.x = m.scale.y = 0.45
                        m.scale.z = 1.7
                    elif typ == M.TEXT_VIEW_FACING:
                        m.pose.position.x, m.pose.position.y, m.pose.position.z = p[0], p[1], 1.95
                        m.scale.z = 0.22
                        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.1, 0.1, 1.0
                        m.text = 'person %d' % k
                    elif typ == M.LINE_STRIP:
                        from geometry_msgs.msg import Point
                        m.scale.x = 0.04
                        m.points = [Point(x=float(p[0]), y=float(p[1]), z=0.05), Point(x=float(g[0]), y=float(g[1]), z=0.05)]
                    else:
                        m.pose.position.x, m.pose.position.y, m.pose.position.z = g[0], g[1], 0.05
                        m.scale.x = m.scale.y = m.scale.z = 0.2
                out.append(m)
        return out

    def furn_ok(self, a, b, m=0.4):
        ok = all(C.seg_rect_gap(a, b, self.L[k][:2], self.L[k][2], (C.HOLDER if k == 'holder' else C.TABLE)['top']) > m for k in ('holder', 'table'))
        return ok and all(C.seg_rect_gap(a, b, q[:2], q[2], C.clutter_footprint(nm)) > 0.3 for nm, q in (self.L.get('clutter') or {}).items())

    def pt_ok(self, q, m=0.45):
        return self.furn_ok(q, q, m)

    def ahead(self, limo, d):
        """LIMO 가 갈 길 (실행기 길) 위로 d m 앞 점과 그 점의 길 방향. 길이 없거나 오래되면 LIMO 방향으로."""
        t, P = self.R.scene_path
        if time.time() - t < 3.0 and len(P) >= 2:
            P = [tuple(limo[:2])] + P[1:]
            acc = 0.0
            for i in range(len(P) - 1):
                a, b = P[i], P[i + 1]
                L = math.hypot(b[0] - a[0], b[1] - a[1])
                if L < 1e-6:
                    continue
                if acc + L >= d:
                    f = (d - acc) / L
                    return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])), math.atan2(b[1] - a[1], b[0] - a[0])
                acc += L
        return (limo[0] + d * math.cos(limo[2]), limo[1] + d * math.sin(limo[2])), limo[2]

    def gap_now(self, limo, q):
        body = C.rect_corners(limo[:2], limo[2], C.BODY)
        if C.in_rect(q, limo[:2], limo[2], C.BODY):
            return 0.0
        return min(C._seg_dist(q, body[i], body[(i + 1) % 4]) for i in range(4)) - 0.17      # 사람 = 다리 둘레 반지름 약 0.17

    def path_point_near(self, limo, target, d_min=0.9, d_max=3.2):
        """실행기 길 위에서 target 에 가장 가까운 점 (LIMO 에서 길 따라 d_min~d_max m 사이) 과 그 점의 길 방향. 없으면 None."""
        t, P = self.R.scene_path
        if time.time() - t > 3.0 or len(P) < 2:
            return None
        P = [tuple(limo[:2])] + P[1:]
        best, acc = None, 0.0
        for i in range(len(P) - 1):
            a, b = P[i], P[i + 1]
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            if L < 1e-6:
                continue
            for f in [j / 20.0 for j in range(21)]:
                s_ = acc + f * L
                if d_min <= s_ <= d_max:
                    q = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
                    dd = math.hypot(q[0] - target[0], q[1] - target[1])
                    if best is None or dd < best[0]:
                        best = (dd, q, math.atan2(b[1] - a[1], b[0] - a[0]))
            acc += L
        return None if best is None else (best[1], best[2])

    def walk_in(self, ev, limo, T, h):
        """옆 1.2 m 에서 T 로 걸어 들어와 서기 (block·between). 걸어오는 선이 LIMO 몸에서 0.5 m 넘게 떨어진 것만."""
        nx, ny = -math.sin(h), math.cos(h)
        for sgn in self.rng.sample([-1, 1], 2):
            S = (T[0] + sgn * nx * 1.2, T[1] + sgn * ny * 1.2)
            if self.pt_ok(T) and self.furn_ok(S, T, 0.35) and self.gap_now(limo, S) > 0.6 and self.gap_now(limo, T) > 0.5 \
                    and C.seg_rect_gap(S, T, limo[:2], limo[2], C.BODY) > 0.5:
                ev.update(T=T, n=(nx, ny))
                self.walk(k=self.k, path=[list(S), list(T)], speed=1.2, hold=True, id=ev['id'])
                return True
        return False

    def start(self, limo, moving, step=None):
        r = self.rng
        if not moving:
            return False
        carrying_leg = step in ('holder', 'table')
        u = r.random()
        kind = ('between' if u < 0.45 else ('block' if u < 0.8 else 'cut')) if carrying_leg else ('block' if u < 0.65 else 'cut')
        ev = {'id': self.n + 1, 'kind': kind, 'k': self.k, 't0': time.time(), 'phase': 'walk_in', 'shifts': 0, 'min_gap': 9.0, 'react': [],
              'hold_s': round(r.uniform(3.0, 15.0), 1)}
        if kind == 'between':
            # 식기함 <-> 식탁 사이 (리드 11/23): 두 가구 가운데에 가장 가까운 실행기 길 위 점 (LIMO 에서 0.9~3.2 m 앞) 에 들어와 섬
            if time.time() - self.R.scene_path[0] > 2.0:
                return False
            mid = ((self.L['holder'][0] + self.L['table'][0]) / 2, (self.L['holder'][1] + self.L['table'][1]) / 2)
            got = self.path_point_near(limo, mid)
            if got is None or not self.walk_in(ev, limo, got[0], got[1]):
                kind = ev['kind'] = 'block'             # 사이 자리가 안 되면 (길이 짧음·가구 가까움) 막아서기로
        if kind == 'block':
            # LIMO 가 지금 지도 길을 따라 움직일 때만 (길이 2 s 안에 새로 옴): 사람이 1 s 안에 길 위 1.0~1.4 m 앞에 들어섬
            # (LIMO 0.3 m/s 면 그동안 0.3 m 와서 0.7~1.1 m 앞에서 막힘). 서 있는 LIMO 앞은 막지 않음 (막는 의미가 없음)
            if not moving or time.time() - self.R.scene_path[0] > 2.0 or len(self.R.scene_path[1]) < 2:
                return False
            T, h = self.ahead(limo, r.uniform(1.0, 1.4))
            if not self.walk_in(ev, limo, T, h):
                return False
        elif kind == 'between':
            pass
        else:
            d = r.uniform(0.9, 1.3)
            Cq = (limo[0] + d * math.cos(limo[2]), limo[1] + d * math.sin(limo[2]))
            nx, ny = -math.sin(limo[2]), math.cos(limo[2])
            sgn = r.choice([-1, 1])
            A = (Cq[0] + sgn * nx * 2.0, Cq[1] + sgn * ny * 2.0)
            B = (Cq[0] - sgn * nx * 2.0, Cq[1] - sgn * ny * 2.0)
            if not self.furn_ok(A, B, 0.35):
                return False
            self.walk(k=self.k, path=[list(A), list(B)], speed=1.0, hold=False, id=ev['id'])
            ev['phase'] = 'crossing'
        self.cur = ev
        self.n += 1
        self.k = 3 - self.k
        return True

    def step(self, driving, runner_lines, step=None):
        """0.5 s 마다. driving = 실행기가 식기함·식탁·출발 자리로 가는 단계. runner_lines = 새로 나온 실행기 로그 줄."""
        T = self.R.truth or {}
        limo = T.get('limo')
        if limo is None:
            return
        now = time.time()
        if self.last_limo is not None:
            self.speed = math.hypot(limo[0] - self.last_limo[0], limo[1] - self.last_limo[1]) / 0.5
            self.wrate = abs(math.atan2(math.sin(limo[2] - self.last_limo[2]), math.cos(limo[2] - self.last_limo[2]))) / 0.5
        self.last_limo = limo
        ev = self.cur
        if ev is None:
            if driving and now >= self.t_next and not any(T.get('people') or []):
                if not self.start(limo, self.speed > 0.08, step):
                    self.t_next = now + 3.0
            return
        k = ev['k'] - 1
        pp = (T.get('people') or [None, None])[k]
        g = (T.get('people_gap') or [9.0, 9.0])[k]
        if pp is not None and g < ev['min_gap']:
            # 가장 가까운 순간: 감독 다리 간격 + 누가 움직였나 (LIMO 0.02 m/s 또는 0.05 rad/s 넘게 = robot, 아니면 사람이 다가옴 = person)
            pm = ev.get('_pp')
            ev['min_gap'] = g
            ev['at_min'] = {'t': round(now - ev['t0'], 1), 'limo_v': round(self.speed, 3), 'limo_w': round(getattr(self, 'wrate', 0.0), 3),
                            'person_moving': bool(pm is not None and math.hypot(pp[0] - pm[0], pp[1] - pm[1]) > 0.01), 'phase': ev['phase']}
        ev['_pp'] = pp
        for s_ in runner_lines:                     # 실행기 반응 (그 사건 동안)
            for key, tag in (('막힘', 'stop'), ('비었음', 'resume'), ('다른 길', 'replan'), ('안 풀림', 'gave_up_move'), ('지도 길', 'new_path'),
                             ('돌 곳', 'escape')):
                if key in s_ and (not ev['react'] or ev['react'][-1] != tag):
                    ev['react'].append(tag)
        if ev['phase'] == 'walk_in' and (T.get('people_arrived') or [False, False])[k]:
            ev['phase'], ev['hold_until'] = 'hold', now + ev['hold_s']
        elif ev['phase'] == 'hold':
            if now >= ev['hold_until']:
                P = pp or ev['T']
                # 비켜 가는 길: 옆 (길과 수직) 두 방향 중 LIMO 몸 둘레 (0.7 x 0.6) 를 지나지 않는 것. 둘 다 지나면 LIMO 에서 멀어지는 쪽.
                # (예전: 둘 다 안 되면 마지막 후보 = LIMO 를 가로지르는 길로 걸어감)
                cands = [(P[0] + sgn * ev['n'][0] * 2.5, P[1] + sgn * ev['n'][1] * 2.5) for sgn in self.rng.sample([-1, 1], 2)]
                dl = math.hypot(P[0] - limo[0], P[1] - limo[1]) or 1.0
                cands.append((P[0] + 2.5 * (P[0] - limo[0]) / dl, P[1] + 2.5 * (P[1] - limo[1]) / dl))
                E = None
                for Q in cands:
                    if self.furn_ok(P, Q, 0.35) and C.seg_rect_gap(P, Q, limo[:2], limo[2], (0.7, 0.6)) > 0.0:
                        E = Q
                        break
                if E is None:
                    ev['hold_until'] = now + 1.0            # 비킬 길이 없음: 1 s 더 서 있다가 다시 고름
                else:
                    self.walk(k=ev['k'], path=[list(E)], speed=0.8, hold=False, id=ev['id'])
                    ev['phase'] = 'leave'
            elif ev['shifts'] < 2 and self.speed > 0.03 and pp is not None:
                # LIMO 가 돌아가려 함: 사람이 LIMO 진행선에서 옆으로 벗어나 있으면 (0.15 m 넘게) 가끔 그쪽으로 한 걸음 따라 막음
                rel = C.compose(C.inv(tuple(limo)), (pp[0], pp[1], 0.0))
                if 0.3 < rel[0] < 1.4 and 0.15 < abs(rel[1]) < 0.7 and self.rng.random() < 0.15:
                    step_ = min(0.35, abs(rel[1]))
                    q = C.compose(tuple(limo), (rel[0], rel[1] - math.copysign(step_, rel[1]), 0.0))
                    if self.pt_ok(q) and self.gap_now(limo, q) > 0.35:
                        self.walk(k=ev['k'], path=[[q[0], q[1]]], speed=0.6, hold=True, id=ev['id'])
                        ev['shifts'] += 1
        for e in self.R.events:
            if e.get('ev') == 'person_done' and e.get('id') == ev['id']:
                ev['t1'] = now
                self.events.append(ev)
                self.cur = None
                self.t_next = now + self.rng.uniform(*self.gap)
                break

    def summary_lines(self, ep):
        out = []
        for e in self.events:
            am = e.get('at_min') or {}
            mover = '-' if not am else ('robot' if am['limo_v'] > 0.02 or am['limo_w'] > 0.05 else ('person' if am['person_moving'] else 'none'))
            out.append('PEOPLE ep=%d ev=%d kind=%s t=%.0fs dur=%.0fs hold=%s shifts=%d min_gap=%.2f collided=%s at_min=%s mover=%s reaction=%s' % (
                ep, e['id'], e['kind'], e['t0'] - self.t0, e.get('t1', time.time()) - e['t0'], ('%.0fs' % e['hold_s']) if e['kind'] in ('block', 'between') else '-',
                e['shifts'], e['min_gap'], e['min_gap'] <= 0.0, json.dumps(am, separators=(',', ':')) if am else '-', mover, '>'.join(e['react']) or 'none'))
        return out

class ScriptedPedestrians(Pedestrians):
    """[벤치마크] 씨앗마다 같은 사람 움직임 (리드 11/23): 실행기 시작 뒤 시뮬 시각 (감독 t) 으로 정한 때에 식기함-식탁 사이 선을 정한 자리에서
    가로질러 걷는다 (LIMO 를 따라오거나 막아서지 않음). 그 때 걸어갈 선이 LIMO 몸 0.6 m 안을 지나면 그 사건만 1 s 씩 미룸 (사람이 LIMO 를 뚫고
    지나가지 않게). 사건 시각·자리는 씨앗으로만 정해짐."""
    def __init__(self, R, L, seed, t0):
        super().__init__(R, L, random.Random(seed), 'e', t0)
        r = random.Random(seed * 7 + 1)
        self.plan = []
        t = 20.0
        while t < 900.0:
            self.plan.append({'t': t, 'f': r.uniform(0.3, 0.7), 'side': r.choice([-1, 1]), 'speed': r.uniform(0.6, 1.0)})
            t += r.uniform(35.0, 60.0)
        self.sim_t0 = None

    def step(self, driving, runner_lines, step=None):
        T = self.R.truth or {}
        limo, st = T.get('limo'), T.get('t')
        if limo is None or st is None:
            return
        if self.sim_t0 is None:
            self.sim_t0 = st
        now = time.time()
        ev = self.cur
        if ev is not None:
            k = ev['k'] - 1
            g = (T.get('people_gap') or [9.0, 9.0])[k]
            if g < ev['min_gap']:
                ev['min_gap'] = g
                ev['at_min'] = {'t': round(now - ev['t0'], 1), 'limo_v': round(self.speed, 3), 'limo_w': 0.0, 'person_moving': True, 'phase': 'crossing'}
            for s_ in runner_lines:
                for key, tag in (('막힘', 'stop'), ('비었음', 'resume'), ('다른 길', 'replan'), ('지도 길', 'new_path')):
                    if key in s_ and (not ev['react'] or ev['react'][-1] != tag):
                        ev['react'].append(tag)
            for e in self.R.events:
                if e.get('ev') == 'person_done' and e.get('id') == ev['id']:
                    ev['t1'] = now
                    self.events.append(ev)
                    self.cur = None
                    break
            if self.last_limo is not None:
                self.speed = math.hypot(limo[0] - self.last_limo[0], limo[1] - self.last_limo[1]) / 0.5
            self.last_limo = limo
            return
        self.last_limo = limo
        if not self.plan or st - self.sim_t0 < self.plan[0]['t']:
            return
        P = self.plan[0]
        h, t_ = self.L['holder'], self.L['table']
        M = (h[0] + P['f'] * (t_[0] - h[0]), h[1] + P['f'] * (t_[1] - h[1]))
        d = math.atan2(t_[1] - h[1], t_[0] - h[0])
        nx, ny = -math.sin(d) * P['side'], math.cos(d) * P['side']
        A, B = (M[0] - 1.6 * nx, M[1] - 1.6 * ny), (M[0] + 1.6 * nx, M[1] + 1.6 * ny)
        if C.seg_rect_gap(A, B, limo[:2], limo[2], (C.BODY[0] + 1.2, C.BODY[1] + 1.2)) <= 0.0:
            P['t'] += 1.0                               # LIMO 가 그 선 0.6 m 안: 이 사건만 1 s 미룸
            return
        self.plan.pop(0)
        ev = {'id': self.n + 1, 'kind': 'cut', 'k': self.k, 't0': now, 'phase': 'crossing', 'shifts': 0, 'min_gap': 9.0, 'react': [], 'hold_s': 0.0}
        self.walk(k=self.k, path=[list(A), list(B)], speed=P['speed'], hold=False, id=ev['id'])
        self.cur = ev
        self.n += 1
        self.k = 3 - self.k


def frame_view(L):
    """출발 자리·식기함·식탁·바닥 물체를 모두 담는 Webots 시점 (남쪽 위에서 비스듬히, 화면 세로 45° 기준)."""
    pts = [L['start'][:2], L['holder'][:2], L['table'][:2]] + ([q[:2] for q in (L.get('clutter') or {}).values()] if L.get('kind') == 'g' else [])
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    c = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    r = max(1.6, max(math.hypot(p[0] - c[0], p[1] - c[1]) for p in pts) + 0.6)
    # 첫 판 (y -1.1r, z 2.0r) 은 세로 약 3 m 만 보여 식기함이 위로 잘림 (16:9 화면은 세로 시야가 좁음) -> 약 1.7 배 멀리
    # 1.9r/3.4r 은 바닥 물체까지 넣으니 LIMO 가 너무 작음 -> 출발 자리·식기함·식탁 (g 는 사이 장애물까지) 만, 1.5r/2.7r
    return {'eye': [round(c[0], 2), round(c[1] - 1.5 * r, 2), round(2.7 * r, 2)], 'target': [round(c[0], 2), round(c[1] + 0.05 * r, 2), 0.0]}


# ------------------------------------------------------------------ ROS
class Ros:
    def __init__(self):
        import rclpy
        from std_msgs.msg import String
        from nav_msgs.msg import Odometry
        from visualization_msgs.msg import Marker, MarkerArray
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.rclpy, self.String, self.Marker, self.MarkerArray = rclpy, String, Marker, MarkerArray
        rclpy.init()
        self.n = rclpy.create_node('ts_sim_episodes', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.cmd = self.n.create_publisher(String, '/ts/sim/cmd', 10)
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        self.JT, self.JTP = JointTrajectory, JointTrajectoryPoint
        self.arm_pub = self.n.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        from sensor_msgs.msg import JointState
        self.arm_q = None              # Webots 팔 관절 joint1..5 (접기 확인용)
        self.n.create_subscription(JointState, '/joint_states', self._on_js, 10)
        lat = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mk = self.n.create_publisher(MarkerArray, '/ts/sim/episode_markers', lat)
        self.truth, self.odom, self.status, self.events = None, None, {}, []
        self.scene_path = (0.0, [])
        self.truth_t = time.time()     # 마지막 /ts/sim/truth 받은 때 (시뮬이 죽었나 판단)
        self.n.create_subscription(String, '/ts/sim/truth', self._on_truth, 10)
        self.n.create_subscription(String, '/ts/sim/event', lambda m: self.events.append(json.loads(m.data)), 20)
        self.n.create_subscription(String, '/ts/demo/status', self._on_status, 10)
        self.arm_t = 0.0
        self.n.create_subscription(String, '/ts/arm/status', lambda m: setattr(self, 'arm_t', time.time()), 10)
        self.n.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        # 실행기 길 (앱 지도 /ts/demo/scene 의 path, home 틀 = map 틀) -> RViz Path. Nav2 쪽 길은 /plan 이 따로 보임
        from nav_msgs.msg import Path
        from geometry_msgs.msg import PoseStamped
        self.Path, self.PoseStamped = Path, PoseStamped
        self.path_pub = self.n.create_publisher(Path, '/ts/sim/runner_path', 10)
        self.n.create_subscription(String, '/ts/demo/scene', self._on_scene, 10)
        # 'start' 틀 = 이번 에피소드 출발 자리 (odom 위 home 기록). RViz 고정 틀로 써서 에피소드마다 같은 그림 (Webots 세상 = 출발 자리 틀).
        # 실물은 부팅 때 odom 이 0 이라 map ≈ odom ≈ 출발 자리지만, 시뮬은 LIMO 를 출발 자리로 옮겨도 odom 이 이어져서 따로 냄
        from tf2_ros import StaticTransformBroadcaster
        from geometry_msgs.msg import TransformStamped
        self.stf, self.TS = StaticTransformBroadcaster(self.n), TransformStamped
        threading.Thread(target=self._spin, daemon=True).start()
        from std_srvs.srv import Empty  # noqa: F401
        from nav2_msgs.srv import ClearEntireCostmap
        self.clr = [self.n.create_client(ClearEntireCostmap, s) for s in
                    ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap')]
        self.ClearEntireCostmap = ClearEntireCostmap

    def _on_truth(self, m):
        self.truth = json.loads(m.data)
        self.truth_t = time.time()

    def _spin(self):
        while self.rclpy.ok():
            try:
                self.rclpy.spin_once(self.n, timeout_sec=0.1)
            except Exception:  # noqa: BLE001
                return

    def _on_status(self, m):
        try:
            self.status = json.loads(m.data)
        except ValueError:
            pass

    def _on_scene(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        P = self.Path()
        P.header.frame_id = 'start' if d.get('frame') == 'home' else 'odom'
        P.header.stamp = self.n.get_clock().now().to_msg()
        pts = list(d.get('path') or [])
        if d.get('goal') and pts:
            pts.append([d['goal']['x'], d['goal']['y']])
        self.scene_path = (time.time(), [tuple(map(float, q)) for q in pts])
        for x, y in pts:
            ps = self.PoseStamped()
            ps.header = P.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            P.poses.append(ps)
        self.path_pub.publish(P)

    def _on_odom(self, m):
        p = m.pose.pose
        q = p.orientation
        self.odom = (p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def send(self, **kw):
        self.cmd.publish(self.String(data=json.dumps(kw)))

    def _on_js(self, m):
        d = dict(zip(m.name, m.position))
        if all('joint%d' % i in d for i in range(1, 6)):
            self.arm_q = [float(d['joint%d' % i]) for i in range(1, 6)]

    def stow_arm(self):
        """[시뮬 전용] 드라이버를 다시 켜면 팔 컨트롤러가 그때 자세(중력으로 앞으로 누운 팔)를 잡아 라이다 앞을 가림 ->
        접은 자세로 (실물은 팔 데몬이 스스로 접음). 팔 동작을 만드는 것이 아니라 에피소드 처음 자세 맞추기."""
        from builtin_interfaces.msg import Duration
        m = self.JT()
        m.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        pt = self.JTP()
        pt.positions = [0.0, -0.798, 0.983, 0.939, 0.0]     # 실물 접기 자세 fold_q (실행기 arm.drive_safe_poses 의 fold: 주행 전 팔 확인을 통과)
        pt.time_from_start = Duration(sec=2)
        m.points = [pt]
        # 팔 컨트롤러가 막 켜져 구독이 아직 없으면 보낸 것이 사라짐 (11/23 18:12 EP1: q 가 전부 0 인 채 시작 -> '주행 자세가 아님' 으로 실패).
        # 구독을 기다리고, /joint_states 로 접기 자세에 왔는지 확인될 때까지 다시 보냄 (최대 4 번)
        t0 = time.time()
        while self.arm_pub.get_subscription_count() == 0 and time.time() - t0 < 10:
            time.sleep(0.2)
        for _try in range(4):
            for _ in range(3):
                self.arm_pub.publish(m)
                time.sleep(0.3)
            t1 = time.time()
            while time.time() - t1 < 5:
                q = self.arm_q
                if q is not None and max(abs(q[i] - pt.positions[i]) for i in range(5)) < 0.05:
                    return True
                time.sleep(0.2)
        return False

    def set_start(self, home):
        t = self.TS()
        t.header.stamp = self.n.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'odom', 'start'
        t.transform.translation.x, t.transform.translation.y = float(home[0]), float(home[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(home[2] / 2), math.cos(home[2] / 2)
        self.stf.sendTransform(t)

    def clear_costmaps(self):
        """LIMO 를 손으로 옮긴 것과 같음 (에피소드 사이 순간 이동): odom·map 틀에 남은 지난 장애물 칸을 지운다. 결과를 기다려 확인."""
        ok = 0
        for c in self.clr:
            if not c.wait_for_service(timeout_sec=5.0):
                continue
            f = c.call_async(self.ClearEntireCostmap.Request())
            t0 = time.time()
            while not f.done() and time.time() - t0 < 5.0:
                time.sleep(0.05)
            ok += int(f.done())
        return ok

    def people_clear(self):
        out = []
        for i in (10, 11, 12, 13, 20, 21, 22, 23):
            m = self.Marker()
            m.header.frame_id = 'start'
            m.ns, m.id, m.action = 'people', i, self.Marker.DELETE
            out.append(m)
        return out

    def text(self, lines, extra=()):
        M = self.Marker
        ma = self.MarkerArray()
        ma.markers.extend(extra)
        m = M()
        m.header.frame_id = 'start'
        m.ns, m.id, m.type, m.action = 'episode', 0, M.TEXT_VIEW_FACING, M.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.6, 3.3, 0.5
        m.pose.orientation.w = 1.0
        m.scale.z = 0.15
        m.color.r, m.color.g, m.color.b, m.color.a = 0.05, 0.05, 0.3, 1.0
        m.text = '\n'.join(lines)
        ma.markers.append(m)
        self.mk.publish(ma)


# ------------------------------------------------------------------ 본체
def make_state(state):
    """실행기 시뮬 설정 (실물 설정 demo_runner.yaml 에 저장 경로·Nav2 만 바꿈) + lidar_align 설정 사본 (자리 파일을 시뮬 폴더로)."""
    sys.path.insert(0, os.path.join(DEMO, 'scripts'))
    import yaml
    os.makedirs(state, exist_ok=True)
    nav = os.path.join(state, 'nav')
    os.makedirs(nav, exist_ok=True)
    for f in glob.glob(os.path.join(NAV_SRC, 'scripts', '*.py')):
        dst = os.path.join(nav, os.path.basename(f))
        if not os.path.exists(dst):
            os.symlink(f, dst)
    la = yaml.safe_load(open(os.path.join(NAV_SRC, 'config', 'lidar_align.yaml')))
    for prof in (la.get('profiles') or {}).values():
        if isinstance(prof, dict) and 'stations_path' in prof:
            prof['stations_path'] = os.path.join(state, 'stations.yaml')
    yaml.safe_dump(la, open(os.path.join(nav, 'lidar_align.yaml'), 'w'), allow_unicode=True)
    cfg = yaml.safe_load(open(os.path.join(DEMO, 'config', 'demo_runner.yaml')))
    cfg['poses_path'] = os.path.join(state, 'poses.yaml')
    cfg['log_root'] = os.path.join(state, 'logs')
    g = cfg.setdefault('geom', {})
    g['learned_path'] = os.path.join(state, 'furniture_geom.yaml')
    g['objects_path'] = os.path.join(state, 'objects.yaml')
    g['map_path'] = os.path.join(state, 'map.yaml')
    g['use_map'] = os.environ.get('SIM_MAP') in ('holder', 'both')   # 보통은 배치가 에피소드마다 바뀜 (정해진 맵 없음). SIM_MAP 이면 실물처럼 정해진 맵
    cfg.setdefault('nav', {})['backend'] = os.environ.get('SIM_NAV_BACKEND') or (cfg.get('nav') or {}).get('backend', 'legacy')   # 실물 설정 그대로 (지금 legacy)
    cfg.setdefault('localizer', {})['state_path'] = os.path.join(state, 'localizer_state.yaml')
    cfg['wrist_dir'] = os.path.join(state, 'wrist')
    if os.environ.get('SIM_ARM_OFF') == '1':
        # 11/23 리드: 팔을 빼고 주행·주차만 먼저 (집기 건너뜀 pick.skip + 주행 전 팔 확인 끔 arm.required false). 시뮬 설정만, 실물 설정은 그대로
        cfg.setdefault('pick', {})['skip'] = True
        cfg.setdefault('arm', {})['required'] = False
    if os.environ.get('SIM_NO_ARM') == '1':
        # 11/23 리드: 실물 --no-arm 과 같은 arm.off (팔 명령 토픽을 아예 안 냄, scan 도 안 함). SIM_ARM_OFF 처럼 집기 건너뜀 성공 판정
        cfg.setdefault('arm', {})['off'] = True
        cfg.setdefault('pick', {})['skip'] = True
    p = os.path.join(state, 'demo_runner_sim.yaml')
    yaml.safe_dump(cfg, open(p, 'w'), allow_unicode=True, sort_keys=False)
    return p, nav


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--state', default=os.path.expanduser('~/.ts_webots_demo'))
    ap.add_argument('--types', default='a,b,c,d,e,f,g')
    ap.add_argument('--items', default='plate,cup,spoon,chopsticks')
    ap.add_argument('--seed', type=int, default=int(time.time()) % 100000)
    ap.add_argument('--log', default=os.path.expanduser('~/webots_demo.log'))
    ap.add_argument('--episodes', type=int, default=0, help='0 = 끝없이')
    ap.add_argument('--timeout', type=float, default=1500.0)
    ap.add_argument('--prepare', action='store_true', help='시뮬 설정만 만들고 끝 (경로 출력)')
    ap.add_argument('--bench', default='', help='정해진 배치 묶음 "종류:씨앗,..." (예 r:101,b:102,e:103) - 한 번씩 돌고 끝. e 만 정해진 사람, 나머지는 사람 없음')
    a = ap.parse_args()
    state = os.path.expanduser(a.state)
    cfg_path, nav_dir = make_state(state)
    if a.prepare:
        print(cfg_path)
        return
    rng = random.Random(a.seed)
    types = [t.strip() for t in a.types.split(',') if t.strip()]
    bench = [(x.split(':')[0].strip(), int(x.split(':')[1])) for x in a.bench.split(',') if ':' in x]
    if bench:
        types = [k for k, _ in bench]
        a.episodes = len(bench)
    names = [s.strip() for s in a.items.split(',') if s.strip()]
    R = Ros()
    env = dict(os.environ, TS_NAV_DIR=nav_dir, TS_USE_SIM_TIME='1', PYTHONUNBUFFERED='1')
    tally = {}
    loc = [None]
    logdir_ep = os.path.join(state, 'episodes')
    os.makedirs(logdir_ep, exist_ok=True)
    log_line(a.log, '== 에피소드 반복 시작 (씨앗 %d, 종류 %s, 물건 %s, 설정 %s)' % (a.seed, types, names, cfg_path))

    def start_localizer(ep):
        kill_stale('ts_localizer.py', ep)
        if loc[0] is not None and loc[0].poll() is None:
            os.killpg(loc[0].pid, signal.SIGINT)
            try:
                loc[0].wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(loc[0].pid, signal.SIGKILL)
        sp = os.path.join(state, 'localizer_state.yaml')
        if os.path.exists(sp):
            os.remove(sp)
        loc[0] = subprocess.Popen([sys.executable, '-u', os.path.join(DEMO, 'nav2', 'ts_localizer.py'), '--config', cfg_path,
                                   '--ros-args', '-p', 'use_sim_time:=true'], env=env, start_new_session=True,
                                  stdout=open(os.path.join(logdir_ep, '%s_ep%03d_localizer.log' % (RUN_ID, ep)), 'w'), stderr=subprocess.STDOUT)
        with open(os.path.join(state, 'localizer.pid'), 'w') as f:
            f.write(str(loc[0].pid))

    drv = [None]

    def kill_stale(script, ep):
        """이 시뮬 설정 (~/.ts_webots_demo/...) 으로 돌던 예전 프로세스를 모두 끈다. 11/22 17:34: 관리자를 다시 켜는 사이 16:13·16:32 의
        위치 추정 노드 2 개가 살아 남아 옛 map->odom 을 계속 내서, 새 실행기가 map->odom (0.16, -0.67, -3°) 로 시작 -> 식기함·식탁을 0.7 m
        어긋나게 등록하고 식탁을 7 분 찾음. pid 파일은 마지막 것만 알아서 못 끔."""
        me = os.getpid()
        n = 0
        for d in os.listdir('/proc'):
            if not d.isdigit() or int(d) == me:
                continue
            try:
                cmd = open('/proc/%s/cmdline' % d, 'rb').read().split(b'\0')
            except OSError:
                continue
            argv = [c.decode(errors='replace') for c in cmd]
            if 'python' in os.path.basename(argv[0]) and any(x.endswith(script) for x in argv) and any((state.rstrip('/') + '/') in x for x in argv):   # '/' 까지: 다른 인스턴스 (~/.ts_webots_demo_i1) 것은 안 끔
                try:
                    os.kill(int(d), signal.SIGKILL)
                    n += 1
                except OSError:
                    pass
        if n:
            log_line(a.log, 'EP %d 남아 있던 %s %d 개를 끔' % (ep, script, n))

    def stop_driver():
        p = drv[0]
        pf = os.path.join(state, 'driver.pid')
        if p is None and os.path.exists(pf):        # run_webots_demo.sh 가 띄운 첫 드라이버
            try:
                pid = int(open(pf).read().strip())
                os.killpg(pid, signal.SIGINT)
                for _ in range(40):
                    os.kill(pid, 0)
                    time.sleep(0.2)
                os.killpg(pid, signal.SIGKILL)
            except (OSError, ValueError):
                pass
        if p is not None and p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        drv[0] = None

    def restart_driver(ep):
        """LIMO Webots 드라이버(limo_sensors + ros2_control) 를 다시 켠다: /odom 이 지금 자리에서 (0, 0, 0°) 로 시작 (실물 베이스 드라이버 다시 켜기)."""
        stop_driver()
        time.sleep(1.0)
        drv[0] = subprocess.Popen(['ros2', 'launch', os.path.join(PKG, 'launch', 'demo_driver_launch.py')], env=env, start_new_session=True,
                                  stdout=open(os.path.join(logdir_ep, '%s_ep%03d_driver.log' % (RUN_ID, ep)), 'w'), stderr=subprocess.STDOUT)
        with open(os.path.join(state, 'driver.pid'), 'w') as f:
            f.write(str(drv[0].pid))
        t0 = time.time()
        while time.time() - t0 < 90:
            try:
                o = subprocess.run(['ros2', 'control', 'list_controllers'], env=env, capture_output=True, text=True, timeout=8).stdout
            except subprocess.TimeoutExpired:
                o = ''
            if o.count('active') >= 4 and 'diffdrive_controller' in o:
                if not R.stow_arm():
                    log_line(a.log, 'EP %d 경고: 팔 접기 자세 확인 못 함 (q %s)' % (ep, R.arm_q))
                time.sleep(0.5)
                return True
            time.sleep(2.0)
        return False

    def restart_nav2(ep):
        """[시뮬 전용] LIMO 드라이버를 다시 켜는 동안 Webots 시뮬 시계가 멈춰 Nav2 lifecycle bond (10 s) 가 끊기면 Nav2 노드가 비활성으로
        남는다 ('Action server is inactive'). 실물에는 없는 일 (드라이버를 에피소드마다 다시 켜지 않음) -> 드라이버를 다시 켠 뒤 Nav2 도 다시 켬."""
        pf = os.path.expanduser('~/webots_demo.pids')
        lines = open(pf).read().splitlines() if os.path.exists(pf) else []
        for ln in lines:
            if ln.startswith('nav2 '):
                try:
                    os.killpg(int(ln.split()[1]), signal.SIGINT)
                except (OSError, ValueError):
                    pass
        time.sleep(5)
        lg = os.path.join(state, 'proc', 'nav2.log')
        p = subprocess.Popen(['ros2', 'launch', os.path.join(DEMO, 'nav2', 'nav2_demo.launch.py'), 'use_sim_time:=true'], env=env,
                             start_new_session=True, stdout=open(lg, 'w'), stderr=subprocess.STDOUT)
        open(pf, 'w').write('\n'.join([ln for ln in lines if not ln.startswith('nav2 ')] + ['nav2 %d' % p.pid]) + '\n')
        t0 = time.time()
        while time.time() - t0 < 90:
            if 'Managed nodes are active' in open(lg, errors='replace').read():
                return True
            time.sleep(1.0)
        log_line(a.log, 'EP %d 경고: Nav2 가 90 s 안에 활성화 안 됨' % ep)
        return False

    def driver_alive():
        try:
            pid = drv[0].pid if drv[0] is not None else int(open(os.path.join(state, 'driver.pid')).read().strip())
            os.kill(pid, 0)
            return drv[0] is None or drv[0].poll() is None
        except (OSError, ValueError):
            return False

    stop = [False]
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    ep = 0
    while not stop[0] and (a.episodes <= 0 or ep < a.episodes):
        ep += 1
        kind = types[(ep - 1) % len(types)]
        bseed = bench[ep - 1][1] if bench else None
        L = sample_layout(kind, random.Random(bseed) if bench else rng, names)
        if bench:
            L['people'] = (kind == 'e')            # 벤치마크: e 만 정해진 사람, 나머지는 사람 없음 (같은 씨앗 = 같은 배치·같은 사람)
        L['id'] = ep
        # 11/23 리드 (실물 20:46): LIMO 를 기록한 출발 자리가 아닌 곳에 놓고 주문 -> 실행기는 기록 자리에 있다고 믿고 구역 밖 식기함을 버리며 4 분 헤맴.
        # 시뮬은 에피소드마다 지금 자리를 출발 자리로 다시 적어 이 경우가 안 생김. SIM_START_ERR='dx,dy,도' = LIMO 를 원래 출발 자리 틀에서 이만큼
        # 옮긴 곳에 놓음 (출발 자리 기록·구역·맵은 원래 자리 기준 그대로 = 실물과 같은 어긋남)
        L['start_nominal'] = [float(v) for v in L.get('start', (0.0, 0.0, 0.0))]
        if os.environ.get('SIM_START_ERR'):
            e_ = [float(v) for v in os.environ['SIM_START_ERR'].split(',')]
            L['start'] = [round(float(v), 4) for v in C.compose(tuple(L['start_nominal']), (e_[0], e_[1], math.radians(e_[2])))]
        R.events.clear()
        R.text(['Episode %d  [%s] %s' % (ep, kind, TYPE_EN[kind]), 'preparing layout', tally_en(tally)])
        if not driver_alive():
            # Webots 는 LIMO 드라이버(extern) 가 없으면 시뮬을 멈춘다 -> 감독도 멈춰 배치를 못 함. 먼저 드라이버를 켬
            log_line(a.log, 'EP %d LIMO 드라이버가 없음 -> 먼저 켬' % ep)
            restart_driver(ep)
        t0 = time.time()
        while R.cmd.get_subscription_count() == 0 and time.time() - t0 < 30:     # 감독이 보일 때까지 (처음 보낸 것이 사라지지 않게)
            time.sleep(0.2)
        done = False
        for _try in range(5):
            R.send(op='layout', **{k: L[k] for k in ('id', 'start', 'holder', 'table', 'items', 'clutter')})
            t0 = time.time()
            while time.time() - t0 < 5:
                if any(e.get('ev') == 'layout_done' and e.get('id') == ep for e in R.events):
                    done = True
                    break
                time.sleep(0.1)
            if done:
                break
        if not done:
            log_line(a.log, 'EP %d 감독이 배치를 안 받음 -> 다시' % ep)
            continue
        time.sleep(1.5)                     # 물리 가라앉음
        # 실물 출발 순서와 같게 (리드 11/22: 에피소드마다 상태를 모두 처음으로): 기억 파일 지움 -> LIMO 드라이버 다시 켬 (odom 0) ->
        # home 기록 (demo.sh pose home) -> 위치 추정 노드 다시 켬 -> 실행기
        for f in ('objects.yaml', 'map.yaml', 'stations.yaml', 'localizer_state.yaml'):
            if os.path.exists(os.path.join(state, f)):
                os.remove(os.path.join(state, f))
        if not restart_driver(ep):
            log_line(a.log, 'EP %d LIMO 드라이버가 안 켜짐 -> 다시' % ep)
            continue
        import yaml
        R.odom = None
        t0 = time.time()
        # 11/25: 새 드라이버의 odom (자리 0, 방향 0) 이 올 때까지. 예전엔 첫 odom 만 기다려, 꺼지기 직전 옛 드라이버의 마지막 odom
        # (자리는 0 근처, 방향 20°) 을 출발 자리로 적는 때가 있었다 -> 위치 추정이 처음부터 20° 어긋나 (15° 넘게는 안 고침) 한 판 내내 못 고침
        while time.time() - t0 < 20:
            o = R.odom
            if o is not None and math.hypot(o[0], o[1]) < 0.05 and abs(o[2]) < math.radians(2.0):
                break
            time.sleep(0.2)
        time.sleep(0.5)
        o = R.odom
        if o is None or math.hypot(o[0], o[1]) > 0.05 or abs(o[2]) > math.radians(2.0):
            log_line(a.log, 'EP %d 경고: 드라이버를 다시 켰는데 odom 이 0 이 아님 %s' % (ep, o))
        yaml.safe_dump({'poses': {'home': [round(float(v), 4) for v in o]},
                        'meta': {'home': {'at': time.strftime('%Y-%m-%dT%H:%M:%S'), 'topic': '/odometry/filtered', 'by': 'webots_demo_episodes'}}},
                       open(os.path.join(state, 'poses.yaml'), 'w'))
        R.set_start(o)
        cfg_path, nav_dir = make_state(state)     # 에피소드마다 실물 설정을 다시 읽음 (실행기 설정을 고치면 다음 에피소드부터)
        if os.environ.get('SIM_MAP') in ('holder', 'both'):
            # 정해진 맵 (실물 ~/.config/ts_demo/map.yaml 과 같은 꼴): 원래 출발 자리 틀의 식기함 (+ 식탁) 참 위치. 실물 11/23 맵은 식기함 하나뿐
            S0 = tuple(L['start_nominal'])
            fur = []
            for kd in (('holder', 'table') if os.environ['SIM_MAP'] == 'both' else ('holder',)):
                q = C.compose(C.inv(S0), tuple(L[kd]))
                f_ = {'kind': kd, 'id': kd, 'x': round(q[0], 4), 'y': round(q[1], 4), 'yaw': round(q[2], 4),
                      'w': 0.6 if kd == 'holder' else 0.65, 'h': 0.4 if kd == 'holder' else 0.61}
                if kd == 'table':
                    f_['number'] = 1
                fur.append(f_)
            yaml.safe_dump({'furniture': fur}, open(os.path.join(state, 'map.yaml'), 'w'))
        if L['start'] != L['start_nominal'] or os.environ.get('SIM_MAP'):
            log_line(a.log, 'EP %d 출발 어긋남: LIMO 실제 출발 %s, 기록·구역·맵 기준 %s, 맵 %s' % (
                ep, L['start'], L['start_nominal'], os.environ.get('SIM_MAP') or '없음'))
        start_localizer(ep)
        time.sleep(3.0)                     # 위치 추정 노드가 새 map->odom 을 낸 뒤 지움 (전역 costmap 은 map 틀)
        if backend_of(cfg_path) == 'nav2':
            restart_nav2(ep)
            n_clr = R.clear_costmaps()
            time.sleep(1.0)
            n_clr = min(n_clr, R.clear_costmaps())
            if n_clr < 2:
                log_line(a.log, 'EP %d 경고: Nav2 costmap 지우기 %d/2' % (ep, n_clr))
        log_line(a.log, 'EP %d 시작 type=%s (%s) 식기함 (%.2f, %.2f, %.0f°) 식탁 (%.2f, %.2f, %.0f°) 물건 %s 사람 %s' % (
            ep, kind, TYPE_KO[kind], L['holder'][0], L['holder'][1], math.degrees(L['holder'][2]), L['table'][0], L['table'][1],
            math.degrees(L['table'][2]), json.dumps(L['items']), '있음' if L['people'] else '없음') + ' 비슷한 물체 %s' % ','.join(sorted(L['clutter'])))
        t0 = time.time()                    # 팔 대역이 보일 때까지 (실행기는 팔 상태가 없으면 주행 안 함)
        while time.time() - R.arm_t > 1.0 and time.time() - t0 < 60:
            time.sleep(0.2)
        before = set(glob.glob(os.path.join(state, 'logs', '*')))
        rlog = os.path.join(logdir_ep, '%s_ep%03d_runner.log' % (RUN_ID, ep))
        R.send(op='view', **frame_view(dict(L, kind=kind)))       # 화면 시점: 출발 자리·식기함·식탁·장애물이 모두 들어오게 (영상에서 식탁이 잘리지 않게)
        time.sleep(1.0)
        R.send(op='shot', file=os.path.join(state, 'view_last.png'))     # 녹화 켜기 전 시점 확인용 사진 (녹화 중에는 찍지 않음)
        time.sleep(2.0)
        rec = None
        if os.environ.get('SIM_RECORD') == '1':
            # 발표용 녹화 (리드 11/22): Webots 자체 녹화 (3D 화면, 1080p). 화면 :1 을 x11grab 으로 찍으면 원격 데스크탑에서 앞에 뜬 다른 창
            # (사용자 터미널) 이 찍혀서 쓰지 않음. 성공한 에피소드만 남김
            rec_tmp = os.path.join(state, 'rec_ep%03d.mp4' % ep)
            if os.path.exists(rec_tmp):
                os.remove(rec_tmp)
            R.send(op='movie_start', file=rec_tmp, w=1920, h=1080)
            rec = True
        kill_stale('demo_runner.py', ep)
        rn = subprocess.Popen([sys.executable, '-u', RUNNER, '--config', cfg_path, 'run', '--live', '--items', ','.join(names)],
                              env=env, start_new_session=True, stdout=open(rlog, 'w'), stderr=subprocess.STDOUT, cwd=os.path.dirname(RUNNER))
        with open(os.path.join(state, 'runner.pid'), 'w') as f:
            f.write(str(rn.pid))
        t_start = time.time()
        last_step = None
        if not L['people']:
            ped = None
        elif bench:
            ped = ScriptedPedestrians(R, L, bseed, t_start)
        else:
            ped = Pedestrians(R, L, rng, kind, t_start)
        rfh = open(rlog, errors='replace')
        sim_dead = None
        while rn.poll() is None and not stop[0]:
            time.sleep(0.5)
            if time.time() - R.truth_t > 10.0:
                # 시뮬 (Webots·감독) 이 멈춤/죽음: 실행기 실패가 아님 (11/22 19:42: 이 PC 터미널 세션이 닫히며 Webots 가 같이 꺼져 '스캔이 안 옴' 으로
                # f 실패로 셌다). 실행기를 멈추고 이 에피소드는 무효, 반복도 끝 (Webots 를 다시 켜야 함)
                sim_dead = '시뮬 멈춤: /ts/sim/truth 가 %.0f s 동안 안 옴 (Webots 꺼짐?)' % (time.time() - R.truth_t)
                log_line(a.log, 'EP %d %s -> 실행기 멈춤, 이 에피소드 무효, 반복 끝' % (ep, sim_dead))
                os.killpg(rn.pid, signal.SIGINT)
                try:
                    rn.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(rn.pid, signal.SIGKILL)
                stop[0] = True
                break
            st = R.status or {}
            step = st.get('step')
            last_step = step
            lines = rfh.read().splitlines()
            if ped is not None:
                ped.step(step in ('holder', 'table', 'home'), lines, step)
            n_people = ped.n if ped else 0
            T = R.truth or {}
            on_tab = sum(1 for it in names if (T.get('items') or {}).get(it, {}).get('state') == 'table')
            R.text(['Episode %d  [%s] %s' % (ep, kind, TYPE_EN[kind]),
                    'phase: %s %s' % (STEP_EN.get(step, step or '-'), st.get('item') or ''),
                    'on table %d/%d   %.0f s   people events %d%s' % (on_tab, len(names), time.time() - t_start, n_people,
                                                                  ('  (now: %s)' % ped.cur['kind']) if ped and ped.cur else ''),
                    tally_en(tally)], ped.markers() if ped else R.people_clear())
            if time.time() - t_start > a.timeout:
                log_line(a.log, 'EP %d 시간 초과 %.0f s -> 실행기 멈춤' % (ep, a.timeout))
                os.killpg(rn.pid, signal.SIGINT)
                try:
                    rn.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(rn.pid, signal.SIGKILL)
                break
        if stop[0] and rec is not None and not sim_dead:
            R.send(op='movie_stop', file=rec_tmp)          # 멈춤 요청: 녹화를 켠 채로 두지 않음 (다음 감독·다음 실행이 녹화를 못 켬)
            t0 = time.time()                               # 영상이 다 만들어질 때까지 기다린 뒤 끝냄 (그 사이 다른 명령이 오면 Webots 가 죽은 적 있음)
            while time.time() - t0 < 120 and not any(e.get('ev') == 'movie_ready' for e in R.events):
                time.sleep(0.5)
        if stop[0] and rn.poll() is None:
            os.killpg(rn.pid, signal.SIGINT)
            try:
                rn.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(rn.pid, signal.SIGKILL)
        dur = time.time() - t_start
        T = R.truth or {}
        on_tab = [it for it in names if (T.get('items') or {}).get(it, {}).get('state') == 'table']
        new = sorted(set(glob.glob(os.path.join(state, 'logs', '*'))) - before)
        res = summarize(new[-1] if new else None, rlog)
        freg = false_regs(new[-1] if new else None, L)
        for fr in freg:
            log_line(a.log, 'FALSEREG ep=%d type=%s %s' % (ep, kind, fr))
        skipped = skipped_items(new[-1] if new else None)
        skip_mode = os.environ.get('SIM_ARM_OFF') == '1' or os.environ.get('SIM_NO_ARM') == '1'
        # 집기 건너뜀 (SIM_ARM_OFF=1): 물건이 식탁에 안 감 -> 물건마다 식기함 주차 + scan + 식탁 주차를 끝낸 것 (pick_skipped 이벤트 + 실행기 성공) 으로 셈
        done_n = len(skipped) if skip_mode else len(on_tab)
        touched = T.get('clear_min', 9.0) <= 0.0 or T.get('clutter_min', 9.0) <= 0.0
        ok = rn.returncode == 0 and done_n == len(names) and not touched   # 가구 (식기함·식탁·헷갈리는 물체) 에 닿으면 성공 아님
        if sim_dead is None and res['reason'] and '스캔이 안 옴' in res['reason'] and time.time() - R.truth_t > 5.0:
            sim_dead = '시뮬 멈춤 (실행기 \'스캔이 안 옴\' 때 /ts/sim/truth 도 끊김)'
        if sim_dead:
            res['reason'] = sim_dead
        p_wait = sum(1 for e in R.events if e.get('ev') == 'person_wait')
        pev = (ped.events + ([ped.cur] if ped.cur else [])) if ped else []
        crossings = pev
        block = any('stop' in e['react'] for e in pev) or p_wait > 0
        for line in (ped.summary_lines(ep) if ped else []):
            log_line(a.log, line)
        react = []
        if res['waited']:
            react.append('기다림 %d' % res['waited'])
        if res['replan']:
            react.append('다른 길 %d' % res['replan'])
        if res['abort_block']:
            react.append('막힘 포기 %d' % res['abort_block'])
        if p_wait:
            react.append('사람이 비켜 줌 %d' % p_wait)
        if pev:
            react.append('사건별 ' + ' | '.join('%s:%s' % (e['kind'], '>'.join(e['react']) or 'none') for e in pev))
        if not sim_dead:                    # 무효 에피소드는 누계에 안 셈
            tally.setdefault(kind, [0, 0])
            tally[kind][0] += int(ok)
            tally[kind][1] += 1
        log_line(a.log, 'RESULT ep=%d type=%s ok=%s reason=%s time=%.0fs placed=%d/%d(%s) touched_furniture=%s clear_min=%.3f clutter_min=%.3f '
                        '%sskipped=%s people=%d person_blocked=%s reaction=%s person_min=%.2f false_reg=%d clutter=%d runner_exit=%s log=%s' % (
                            ep, kind, 'INVALID' if sim_dead else ('OK' if ok else 'FAIL'), json.dumps((res['reason'] or '-')[:160], ensure_ascii=False), dur, len(on_tab), len(names),
                            ','.join(on_tab) or '-', touched, T.get('clear_min', 9.0), T.get('clutter_min', 9.0), ('bench=%s:%d ' % (kind, bseed)) if bench else '', (','.join(skipped) or '-') if skip_mode else 'no', len(crossings),
                            'yes' if block else 'no', '+'.join(react) or '-', T.get('person_min', 9.0), len(freg), len(L['clutter']), rn.returncode, new[-1] if new else rlog))
        if T.get('clutter_min', 9.0) <= 0.0 and T.get('clutter_min_at'):
            log_line(a.log, 'TOUCH ep=%d type=%s 닿은 물체 %s, 시뮬 %.0f s, LIMO %s' % (ep, kind, T['clutter_min_at'].get('name'), T['clutter_min_at'].get('t', 0), T['clutter_min_at'].get('limo')))
        log_line(a.log, 'TALLY ' + tally_text(tally))
        if rec is not None and not sim_dead:
            R.send(op='movie_stop', file=rec_tmp)
            t0 = time.time()
            while time.time() - t0 < 120 and not any(e.get('ev') == 'movie_ready' and e.get('file') == rec_tmp for e in R.events):
                time.sleep(0.5)
            save_clip(a.log, kind, ep, ok, rec_tmp, tally, freg, pev, res['reason'])
        if ok and not sim_dead and not glob.glob(os.path.join(CLIP_DIR, 'table_top_*.png')):
            # 차린 식탁 위에서 내려다본 사진 (리드 11/23: 자리에서 보아 오른쪽부터 수저 -> 접시 -> 물컵). 녹화가 끝난 뒤에만
            tx, ty = L['table'][0], L['table'][1]
            R.send(op='view', eye=[tx, ty - 0.02, 1.25], target=[tx, ty, 0.0])
            time.sleep(1.5)
            shot = os.path.join(CLIP_DIR, 'table_top_ep%03d_%s.png' % (ep, kind))
            R.send(op='shot', file=shot)
            time.sleep(2.5)
            log_line(a.log, 'SHOT ep=%d 식탁 위 사진 %s (식탁 %s)' % (ep, shot, L['table']))
        time.sleep(2.0)
    if loc[0] is not None and loc[0].poll() is None:
        os.killpg(loc[0].pid, signal.SIGINT)
    stop_driver()


def false_regs(logdir, L):
    """실행기 등록 (events geo_register·moved, odom 틀 = 세상: 에피소드마다 odom 0 에서 출발 자리) 중 참 식기함·식탁에서 0.3 m 넘게 먼 것.
    가장 가까운 헷갈리는 물체 이름을 붙임. 반환 문자열 목록."""
    out = []
    if not logdir or not os.path.exists(os.path.join(logdir, 'events.jsonl')):
        return out
    seen = set()
    # 실행기 틀: 맵과 맞기 전에는 실제 출발 자리 (odom 0 = L['start']), 맵과 맞은 뒤 (start_localize ok·map_relocalize) 에는
    # 맵 틀 = 원래 출발 자리 (L['start_nominal']). SIM_START_ERR 가 없으면 둘이 같다
    S_act = tuple(L.get('start') or (0.0, 0.0, 0.0))
    S_nom = tuple(L.get('start_nominal') or S_act)
    S = S_act
    for s_ in open(os.path.join(logdir, 'events.jsonl'), errors='replace'):
        try:
            e = json.loads(s_)
        except ValueError:
            continue
        if (e.get('kind') == 'start_localize' and e.get('ok')) or e.get('kind') == 'map_relocalize':
            S = S_nom
            continue
        if e.get('kind') not in ('geo_register', 'moved'):
            continue
        key = str(e.get('obj'))
        c = e.get('center') or e.get('new')
        if not c:
            continue
        c = C.compose(S, (float(c[0]), float(c[1]), 0.0))[:2]      # 실행기 틀 -> 세상
        kind = 'holder' if key == 'holder' else 'table'
        tru = L['holder'] if kind == 'holder' else L['table']
        d = math.hypot(c[0] - tru[0], c[1] - tru[1])
        near0 = min((math.hypot(c[0] - q[0], c[1] - q[1]) for q in (L.get('clutter') or {}).values()), default=9.0)
        if d <= 0.3 or (d <= 0.6 and near0 > d):
            continue          # 참 가구를 본 것 (실행기 자세 오차 0.3~0.6 m 까지는 잘못 등록으로 안 셈: 오래 돌아간 뒤 odom 오차)
        near = min(((math.hypot(c[0] - q[0], c[1] - q[1]), nm) for nm, q in (L.get('clutter') or {}).items()), default=(9.0, '-'))
        other = L['table'] if kind == 'holder' else L['holder']
        d_other = math.hypot(c[0] - other[0], c[1] - other[1])
        tag = '%s 를 (%.2f, %.2f) 에 등록: 참 %s 에서 %.2f m, 가장 가까운 물체 %s %.2f m%s' % (
            key, c[0], c[1], kind, d, near[1], near[0], ' (다른 가구 %.2f m)' % d_other if d_other < 0.4 else '')
        if tag not in seen:
            seen.add(tag)
            out.append(tag)
    return out


CLIP_DIR = os.path.expanduser('~/Videos/ts_sim_clips')
CAPTION = {'a': 'Default layout: one full seat setting', 'b': 'Items on the far side: LIMO goes around the holder',
           'c': 'Holder outside its expected zone: wide search', 'd': 'Table in an unexpected place', 'e': 'People block the path: stop, wait, detour',
           'f': 'Look-alike objects are rejected', 'g': 'Obstacle between holder and table: detour while carrying',
           'p': 'Person blocks the path: robot stops  waits  replans  no contact'}


def save_clip(log, kind, ep, ok, tmp, tally, freg, pev, reason):
    """발표용 영상 (리드 11/23, 교수님 미팅 11/26): 종류마다 첫 성공 (식탁 위 4/4, 잘못 등록 0) 을 raw/ 에, 3 배 빠른 자막판을 edited/ 에.
    그 종류에 아직 영상이 하나도 없으면 실패도 FAIL 로 남긴다 (성공이 나오면 OK 가 따로 생김). 사람이 막아서 (block·between) 실행기가 멈춘
    성공 에피소드는 사람 막기 영상 (p) 으로도 남긴다. 파일 이름·자막에 몇 번째 시도·결과·사람 사건 수. 골라 찍기 없음 (시도는 모두 clips.log 에)."""
    os.makedirs(os.path.join(CLIP_DIR, 'raw'), exist_ok=True)
    os.makedirs(os.path.join(CLIP_DIR, 'edited'), exist_ok=True)
    if not os.path.exists(tmp):
        return
    tries = tally.get(kind, [0, 0])[1]
    res = 'OK' if (ok and not freg) else 'FAIL'
    stops = sum(1 for e in pev if 'stop' in e['react'])
    blk = [e for e in pev if e['kind'] in ('block', 'between') and 'stop' in e['react']]
    jobs = []
    if res == 'OK' and not glob.glob(os.path.join(CLIP_DIR, 'raw', '%s_try*_OK_*.mp4' % kind)):
        jobs.append(kind)
    elif res == 'FAIL' and not glob.glob(os.path.join(CLIP_DIR, 'raw', '%s_try*.mp4' % kind)):
        jobs.append(kind)
    if res == 'OK' and blk and not glob.glob(os.path.join(CLIP_DIR, 'raw', 'p_try*_OK_*.mp4')):
        jobs.append('p')
    if not jobs:
        os.remove(tmp)
        return
    font = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    for j, kk in enumerate(jobs):
        tries_k = tries if kk == kind else sum(v[1] for v in tally.values())
        base = '%s_try%d_%s_ep%03d' % (kk, tries_k, res, ep) if kk == kind else 'p_try%d_%s_ep%03d_%s' % (tries_k, res, ep, kind)
        raw = os.path.join(CLIP_DIR, 'raw', base + '.mp4')
        if j == len(jobs) - 1:
            os.replace(tmp, raw)
        else:
            import shutil
            shutil.copyfile(tmp, raw)
        cap1 = CAPTION.get(kk, kk) + ('' if kk == kind else '  [layout %s]' % kind)
        cap2 = 'try %d  result %s  people events %d (robot stopped %d)  x3 speed' % (tries_k, res, len(pev), stops)
        if res == 'FAIL':
            cap2 += '  fail - %s' % (reason or '-')[:60]
        clean = lambda t: t.replace("'", '').replace(':', ' -').replace(',', ' ').replace('%', ' pct').replace('\\', ' ')   # noqa: E731
        ed = os.path.join(CLIP_DIR, 'edited', base + '_x3.mp4')
        vf = ("setpts=PTS/3,drawtext=fontfile=%s:text='%s':x=20:y=h-100:fontsize=30:fontcolor=white:box=1:boxcolor=black@0.6,"
              "drawtext=fontfile=%s:text='%s':x=20:y=h-55:fontsize=26:fontcolor=white:box=1:boxcolor=black@0.6") % (font, clean(cap1), font, clean(cap2))
        subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-i', raw, '-vf', vf, '-r', '30', '-an', '-c:v', 'libx264', '-preset', 'veryfast',
                          '-crf', '23', '-pix_fmt', 'yuv420p', ed], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        with open(os.path.join(CLIP_DIR, 'clips.log'), 'a') as f:
            f.write('%s type=%s ep=%d try=%d result=%s people=%d stops=%d raw=%s edited=%s%s\n' % (
                time.strftime('%m-%d %H:%M:%S'), kk, ep, tries_k, res, len(pev), stops, raw, ed, (' reason=%s' % reason) if res == 'FAIL' else ''))
        log_line(log, 'CLIP type=%s ep=%d try=%d result=%s raw=%s' % (kk, ep, tries_k, res, raw))


def backend_of(cfg_path):
    import yaml
    return ((yaml.safe_load(open(cfg_path)) or {}).get('nav') or {}).get('backend', 'legacy')


def tally_en(tally):
    return 'tally (ok/run): ' + ('  '.join('%s %d/%d' % (k, v[0], v[1]) for k, v in sorted(tally.items())) if tally else '-')


def tally_text(tally):
    if not tally:
        return '누계: -'
    return '누계: ' + '  '.join('%s %d/%d' % (k, v[0], v[1]) for k, v in sorted(tally.items()))


def skipped_items(logdir):
    """집기 건너뜀 모드: 실행기가 식기함 주차 + scan 을 끝내고 건너뛴 물건 (events.jsonl pick_skipped). 식탁 주차까지 끝났는지는 실행기 종료 코드로 봄."""
    out = []
    p = os.path.join(logdir, 'events.jsonl') if logdir else None
    if p and os.path.exists(p):
        for s in open(p, errors='replace'):
            try:
                e = json.loads(s)
            except ValueError:
                continue
            if e.get('kind') == 'pick_skipped' and e.get('item') not in out:
                out.append(e.get('item'))
    return out


def summarize(logdir, rlog):
    """실행기 로그에서: 마지막 실패 이유, 막힘 횟수, 기다려 풀린 횟수, 다른 길, 막힘으로 포기."""
    out = {'reason': None, 'blocked': 0, 'waited': 0, 'replan': 0, 'abort_block': 0}
    lines = []
    for p in ([os.path.join(logdir, 'run.log')] if logdir else []) + [rlog]:
        if p and os.path.exists(p):
            lines = open(p, errors='replace').read().splitlines()
            break
    for s in lines:
        if '막힘:' in s and '정지' in s:
            out['blocked'] += 1
        if '비었음 -> 계속' in s:
            out['waited'] += 1
        if '막힘이' in s and '안 풀림' in s:
            out['abort_block'] += 1
    if logdir and os.path.exists(os.path.join(logdir, 'events.jsonl')):
        for s in open(os.path.join(logdir, 'events.jsonl'), errors='replace'):
            try:
                e = json.loads(s)
            except ValueError:
                continue
            k = e.get('kind') or e.get('ev') or e.get('type')
            if k in ('replan', 'view_replan', 'nav2_replan'):
                out['replan'] += 1
    tb = [i for i, s in enumerate(lines) if s.startswith('Traceback')]
    if tb:                                 # 실행기가 죽음: 마지막 예외 줄
        out['reason'] = '실행기 예외: ' + lines[-1].strip()
        return out
    fails = [s for s in lines if ('실패' in s or '중단' in s or '!!' in s) and 'DRY' not in s]
    for s in reversed(lines):
        if '중단' in s or 'Abort' in s:
            out['reason'] = s.split('] ', 1)[-1].strip()
            break
    if out['reason'] is None and fails:
        out['reason'] = fails[-1].split('] ', 1)[-1].strip()
    return out


if __name__ == '__main__':
    main()
