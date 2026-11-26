#!/usr/bin/env python3
"""demo_runner 의 가짜 세상 (ROS 없이 1명 4개 전체 흐름 시험): 바퀴 운동학 + 라이다 + 팔 응답을 흉내 낸다.

  python3 demo_runner.py run --fake [--items plate,cup,spoon,chopsticks] [--steps ...]
  FAKE_SPEED=4 (시계 배속)  FAKE_SEED=1 (배치·출발·잡음)  FAKE_FAIL=pick:cup,place:spoon (그 물건 첫 시도를 일부러 실패)
  FAKE_OUT=결과.json (끝나면 요약을 씀)
  FAKE_CUPS=0.10:0.24,-0.05:0.48  식기함 위 종이컵 (판 가운데 기준 면 따라 앞뒤 m : 간격 3 cm 로 섰을 때 LIMO 가운데에서 옆 m).
                                  없으면 물건마다 하나 (FAKE_OBJ_OFF 앞뒤, 옆 0.24). 팔 scan·reach·get object_id 를 흉내 (feature/arm-daemon 6338775)
  FAKE_TAUGHT_X=0.0 (가르친 쥐기 자리의 LIMO 앞 x)  FAKE_ARM_REACH=0.05 (그 앞뒤 허용)  FAKE_REACH_Y=0.30 (닿는 옆 거리)
  python3 test_demo_fake.py bench N    # 판별기만: 무작위 배치·자세 N 장 -> 판별 성공률·오판 표 (주행 없음)

세상 (시뮬 environment.yaml scenario 와 같은 배치, 원점 = 식기함 판의 벽 반대쪽 변 가운데, x = 벽 쪽):
- 검은 면 반사: 실측 (11/18 스캔) 처럼 거리가 멀수록 덜 비스듬해야 보임 (0.5 m 77°, 1 m 63°, 1.5 m 47°, 2 m 넘게 32°).
- 식기함: 스커트(가림판) 직사각형 윤곽 0.59 x 0.39 (등록 치수 0.60 x 0.40 보다 1 cm 안쪽, 스커트가 판보다 안쪽일 수 있어서). 가운데 (0.30, 0).
- 1번 식탁: 스커트 윤곽 0.651 x 0.609, 가운데 (-0.65, -1.30). 둘 다 검은 면: 빔이 면에 60° 넘게 비스듬하면 반사가 안 옴 (실측 scan10/11).
- 둘 다 위치 ±0.3 m, 방향 ±20° 무작위. 출발 자리·방향도 무작위. 의자 2개 (다리 4개, 0.40 x 0.40, 반지름 1.2 cm) = 방해물·헷갈림.
- 벽: 식기함 벽은 판 끝에서 0.9 m (실물 10 cm 이면 앞으로 빠지기가 안 됨 -> 리드 결정 필요, 문서 '남은 일').
- 라이다 ±110°, 0.88° 빔, 잡음 3 mm, 거리가 끊기는 곳 먼 쪽 빔은 0 (실물 드라이버처럼).
- odom 은 일부러 틀리게: 출발 (5 cm, -3 cm, 3°), 직진 +3 %, 회전 +5 %, 매 순간 잡음 (직진 2 %, 회전 3 %).
- 자리 기록: 출발 자리(home) 하나뿐. 식기함·식탁 자리는 실행기가 크기로 찾아 계산한다 (teach 없음).
- 팔: 놓을 때 (x, y) 를 LIMO 참 자세로 세상에 옮겨 놓인 자리를 기록 (팔 자체 오차 3 mm).
"""
import json
import math
import os
import sys
import tempfile
import threading
import time as _rt

import numpy as np

import __main__
if hasattr(__main__, 'Runner'):        # demo_runner.py run --fake 로 돌 때: 같은 모듈(__main__)을 써야 시계 배속이 실행기에도 걸린다
    dr = __main__
else:
    import demo_runner as dr
gd = dr.gd


class ScaledTime:
    """시계 배속: time()·sleep() 만 k 배 빠르게 (demo_runner·lidar_align·align_station 이 모두 이 모듈의 time 을 쓰게 바꾼다)."""

    def __init__(self, k):
        self.k, self.r0 = float(k), _rt.time()

    def time(self):
        return self.r0 + (_rt.time() - self.r0) * self.k

    def monotonic(self):
        return self.time()

    def sleep(self, s):
        _rt.sleep(max(0.0, s) / self.k)

    def __getattr__(self, n):
        return getattr(_rt, n)


time = ScaledTime(float(os.environ.get('FAKE_SPEED', '4')))
for _m in (dr, dr.la, dr.als):
    _m.time = time

SEED = int(os.environ.get('FAKE_SEED', '1'))
RNG = np.random.default_rng(SEED)
FOV, INC = 110.0, 0.8846
HOLDER_TRUE = (0.59, 0.39)
TABLE_D = float(os.environ.get('FAKE_TABLE_D', '0'))   # 식탁 실제 크기를 설정 추정값과 다르게 (다리 간격·상판 모두 +D m): 실행기가 스스로 재는지
TABLE_TRUE = (0.651 + TABLE_D, 0.609 + TABLE_D)
ARM_REACH = float(os.environ.get('FAKE_ARM_REACH', '0.05'))
TAUGHT_X = float(os.environ.get('FAKE_TAUGHT_X', '0.0'))       # 가짜 팔: 가르친 쥐기 자리 (LIMO 앞 x)
REACH_Y = float(os.environ.get('FAKE_REACH_Y', '0.30'))         # 가짜 팔: 옆으로 이보다 멀면 앞뒤로 가도 안 닿음 (along_x None)   # 팔(손목 화면 맞추기)이 앞뒤로 고칠 수 있는 양 (가정)
CHAIR_R, CHAIR_S = 0.012, 0.40
GRAZE_DROP_DEG = None          # (예전 고정 60°) -> 거리에 따른 실측 모델 (ray_scan)


def _clear(p, W, keys=('holder', 'table', 'table2'), m=0.3):
    for key in keys:
        c, y = W[key]
        dims = HOLDER_TRUE if key == 'holder' else TABLE_TRUE
        if dr.seg_hits_rect(np.asarray(p, float), np.asarray(p, float) + np.array([1e-6, 0.0]), c, y, dims, m):
            return False
    return True


AREA = (4.0, 5.0)              # 강의실 빈 바닥 (리드 11/19: 실제 시연도 식기함·식탁 2개를 아무 위치·방향으로)
MIN_GAP = 0.8                  # 가구끼리 최소 사이: LIMO 회전 지름 0.39 + 쥔 접시가 몸 밖으로 약 0.10 + 양쪽 여유 0.15 x 2 ≈ 0.8 m
FACE_CLEAR = 0.6               # 집기·놓기 면 앞 비어 있어야 할 깊이 (리드 기준)


def rect_gap(A, B):
    """두 직사각형(꼭짓점 4개) 사이 최소 거리 (겹치면 0)."""
    def segs(P):
        return [(P[k], P[(k + 1) % 4]) for k in range(4)]

    def pd(p, a, b):
        ab = b - a
        t = np.clip((p - a) @ ab / (ab @ ab), 0, 1)
        return float(np.linalg.norm(p - (a + ab * t)))
    for P, Q in ((A, B), (B, A)):           # 한 점이 다른 사각형 안이면 겹침
        c = Q.mean(axis=0)
        for p in P:
            u = Q[1] - Q[0]
            v = Q[3] - Q[0]
            q = p - Q[0]
            if 0 <= q @ u <= u @ u and 0 <= q @ v <= v @ v:
                return 0.0
    return min(min(pd(p, a, b) for a, b in segs(B)) for p in A)


def work_faces(W):
    """집기·놓기 면 [(가구 이름, 변 가운데, 바깥 방향, 변 길이)]: 식기함 긴 변 둘, 식탁마다 자리 1·2 변 (식기함 가까운 변과 맞은편)."""
    out = []
    hc, hy = W['holder']
    u = np.array([math.cos(hy), math.sin(hy)])
    v = np.array([-u[1], u[0]])
    for sgn in (1, -1):
        out.append(('holder', hc + sgn * v * HOLDER_TRUE[1] / 2, sgn * v, HOLDER_TRUE[0]))
    for key in ('table', 'table2'):
        t = {'center': W[key][0], 'yaw': W[key][1], 'dims': list(TABLE_TRUE)}
        for seat, (mid, n_out, L) in dr.seat_sides(t, np.asarray(hc)).items():
            out.append((key, mid, n_out, L))
    return out


def layout_ok(W):
    """리드 최소 조건: 가구끼리 MIN_GAP 이상, 각 집기·놓기 면 앞 FACE_CLEAR 직사각형이 다른 가구와 안 겹침, 모두 바닥 안. 반환 (ok, 이유)."""
    keys = ('holder', 'table', 'table2')
    P = {k: np.array(dr.rect_corners(W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE)) for k in keys}
    for k in keys:
        if P[k][:, 0].min() < 0 or P[k][:, 0].max() > AREA[0] or P[k][:, 1].min() < 0 or P[k][:, 1].max() > AREA[1]:
            return False, '%s 가 바닥 밖' % k
    for a in range(3):
        for b in range(a + 1, 3):
            g = rect_gap(P[keys[a]], P[keys[b]])
            if g < MIN_GAP:
                return False, '%s-%s 사이 %.2f m < %.1f' % (keys[a], keys[b], g, MIN_GAP)
    for key, mid, n_out, L in work_faces(W):
        strip_c = mid + n_out * FACE_CLEAR / 2
        yaw = math.atan2(n_out[1], n_out[0])
        S = np.array(dr.rect_corners(strip_c, yaw, (FACE_CLEAR, L)))
        for k in keys:
            if k != key and rect_gap(S, P[k]) <= 0.0:
                return False, '%s 면 앞 %.1f m 에 %s' % (key, FACE_CLEAR, k)
    return True, ''


def layout_type(W):
    """배치 유형: 일렬 (세 가운데가 거의 한 줄), ㄱ자 (두 변이 약 90°), 흩어짐 (나머지)."""
    C = np.array([W[k][0] for k in ('holder', 'table', 'table2')])
    c = C.mean(axis=0)
    w, V = np.linalg.eigh(np.cov((C - c).T))
    if math.sqrt(max(w[0], 0)) < 0.25:
        return '일렬'
    a, b = C[1] - C[0], C[2] - C[1]
    ang = math.degrees(math.acos(abs(float(a @ b)) / (np.linalg.norm(a) * np.linalg.norm(b))))
    return 'ㄱ자' if ang > 60 else '흩어짐'


LEGS = {'holder': (0.497, 0.312), 'table': (0.547 + TABLE_D, 0.522 + TABLE_D), 'table2': (0.547 + TABLE_D, 0.522 + TABLE_D)}   # 다리 중심 간격 (식기함 11/18 실측, 식탁 추정)


def la_wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def set_noskirt(W, keys=('holder',)):
    """가구를 스커트 없는 검은 상자 상판 + 흰 종이컵 다리 4개로 (11/19 오후 현장 사진: 식기함·식탁 모두).
    라이다 평면이 상판 아래 끝 근처라 스캔마다 '상판 면(끝점 흔들림)' 이나 '다리 4 개' 중 하나가 보인다 (ray_scan)."""
    W['style'] = 'noskirt'
    W['noskirt'] = set(W.get('noskirt') or ()) | set(keys)
    W['cups_by'] = dict(W.get('cups_by') or {})
    for k in keys:
        c, y = W[k]
        W['cups_by'][k] = [(np.asarray(q, float), 0.029) for q in dr.rect_corners(c, y, LEGS[k])]
    W['cups'] = [q for v in W['cups_by'].values() for q in v]


def kidnap_pose(W, mode, rng):
    """손으로 옮긴 출발 (리드 11/19 15:15): 실행기는 출발 자리(home) 에 있다고 믿지만 실제는 다른 곳.
    near = 가구 두 개 넘게 2.2 m 안에 보이는 곳 (위치 맞춤 시험), far = 모든 가구가 3.3 m 밖 (아무것도 안 보이는 출발)."""
    keys = ('holder', 'table', 'table2')
    home = np.array(W['start'][:2])
    for _ in range(20000):
        if mode == 'far':
            q = np.array([rng.uniform(-3.0, AREA[0] + 3.0), rng.uniform(-3.0, AREA[1] + 3.0)])
        else:
            q = np.array([rng.uniform(0.3, AREA[0] - 0.3), rng.uniform(0.3, AREA[1] - 0.3)])
        if np.linalg.norm(q - home) < 0.8:
            continue
        ds = []
        ok = True
        for k in keys:
            dims = HOLDER_TRUE if k == 'holder' else TABLE_TRUE
            if dr.seg_hits_rect(q, q + np.array([1e-6, 0.0]), W[k][0], W[k][1], dims, 0.45):
                ok = False
            P = np.array(dr.rect_corners(W[k][0], W[k][1], dims))
            ds.append(float(np.min(np.linalg.norm(P - q, axis=1))))
        if not ok or any(np.linalg.norm(q - np.asarray(c)) < 0.5 for c, _ in W.get('legs', [])):
            continue
        if mode == 'far' and min(ds) < 3.3:
            continue
        if mode != 'far' and sum(d < 2.2 for d in ds) < 2:
            continue
        return (float(q[0]), float(q[1]), float(rng.uniform(-math.pi, math.pi)))
    raise RuntimeError('옮긴 출발 자리를 못 찾음')


def live1119_world():
    """11/19 실물 배치 (출발 자리 home = 원점, +x 앞): 식기함 가운데 (0.87, 1.01) 긴 변 +99° (LIMO 왼쪽 앞 1.3 m),
    1번 식탁 (2.41, 0.16) +98° (앞 2.4 m). 15:09 실행이 등록한 값. 2번 식탁은 기록에 없어 시야 밖 (4.0, 1.6) 에 둠.
    FAKE_START=x,y,deg 로 출발 자세를 바꿈 (손으로 옮긴 출발 등)."""
    W = {'holder': (np.array([0.87, 1.01]), math.radians(99.0)), 'table': (np.array([2.41, 0.16]), math.radians(98.0)),
         'table2': (np.array([4.0, 1.6]), math.radians(0.0))}
    st = [float(v) for v in os.environ.get('FAKE_START', '0,0,0').split(',')]
    W.update(ok=True, why='', legs=[], people=[], start=(st[0], st[1], math.radians(st[2])), desks=[])
    if os.environ.get('FAKE_FURN', 'box') != 'skirt':   # 11/19 실물: 스커트 없이 검은 상자 상판 + 종이컵 다리 4개
        set_noskirt(W, ('holder', 'table', 'table2'))
    hc_ = os.environ.get('FAKE_HOLDER_CHAIR', '')       # 식기함 옆면 앞 의자 (u:v = 식기함 틀 m, u = 긴 변 방향): 그 옆면 막힘 시험
    for x in [x for x in hc_.split(',') if ':' in x]:
        u_, v_ = [float(t) for t in x.split(':')]
        c, y = W['holder']
        cc = np.asarray(c) + u_ * np.array([math.cos(y), math.sin(y)]) + v_ * np.array([-math.sin(y), math.cos(y)])
        W['legs'] += [(q, CHAIR_R) for q in dr.rect_corners(cc, y, (CHAIR_S - 0.04, CHAIR_S - 0.04))]
    W['type'] = layout_type(W)
    return W


def layout_world(rng):
    """고정 배치 (리드 11/22, 실행기 prior 설정과 같은 틀, 출발 자리 home = 원점 +x 앞): 식기함 = 앞 왼쪽 (1.05, 0.75) 긴 변 90°
    (긴 변 60 이 LIMO 를 봄), 식탁 = 앞 오른쪽 더 멀리 (2.3, -1.05). 손으로 놓은 것처럼 둘 다 ±0.3 m, ±20° 무작위 (식탁 방향은 0° ±20°).
    LIMO 도 손으로 놓아 참 출발이 home 에서 ±5 cm, ±8° 틀림 (실행기는 home 이라고 믿음). 2번 식탁은 라이다 밖 (자리 1 개 시연).
    의자 1 개는 구역 밖 왼쪽 뒤, 사람 1 명이 구역 밖 뒤쪽을 지나감. FAKE_LAYOUT_JIT=0.3,20 으로 흔들림 크기를 바꿈."""
    jm, jd = [float(v) for v in os.environ.get('FAKE_LAYOUT_JIT', '0.3,20').split(',')]
    W = {'holder': (np.array([1.05, 0.75]) + rng.uniform(-jm, jm, 2), math.radians(90.0 + rng.uniform(-jd, jd))),
         'table': (np.array([2.3, -1.05]) + rng.uniform(-jm, jm, 2), math.radians(rng.uniform(-jd, jd))),
         'table2': (np.array([30.0, 30.0]), 0.0)}
    W.update(ok=True, why='', start=(0.0, 0.0, 0.0), desks=[])
    W['true_start'] = (float(rng.uniform(-0.05, 0.05)), float(rng.uniform(-0.05, 0.05)), math.radians(float(rng.uniform(-8, 8))))
    cc = np.array([-0.6, 1.4]) + rng.uniform(-0.2, 0.2, 2)
    W['legs'] = [(q, CHAIR_R) for q in dr.rect_corners(cc, rng.uniform(0, math.pi), (CHAIR_S - 0.04, CHAIR_S - 0.04))]
    W['people'] = [(np.array([-1.2, -1.5]), np.array([-1.2, 2.0]), 0.4, float(rng.uniform(0, 100)))]
    if os.environ.get('FAKE_FURN', 'box') != 'skirt':
        set_noskirt(W, ('holder', 'table'))
    W['type'] = 'layout'
    return W


def make_world(rng, mode=None):
    """무작위 배치 하나 (벽 없음, 4 x 5 m 바닥). 식기함·식탁 2개 아무 위치·방향 (0~360°), 출발도 무작위.
    mode 'ok' = 리드 최소 조건을 맞춘 배치만, 'bad' = 못 맞춘 배치만 (불가능 배치 시험), 'scenario' = 예전 시뮬 배치 ±0.3 m.
    의자: 식탁마다 자리 아닌 두 변 앞. 책상 1개 (바닥 밖 가장자리 근처, 다리만). 사람 3명 (다리 2개) 이 왔다 갔다."""
    mode = mode or os.environ.get('FAKE_LAYOUT', 'ok')
    if os.environ.get('FAKE_SCENE') == 'live1119':
        return live1119_world()
    if os.environ.get('FAKE_SCENE') == 'layout':
        return layout_world(rng)
    for _ in range(20000):
        W = {}
        if mode == 'scenario':
            W['holder'] = (np.array([2.6, 3.8]) + rng.uniform(-0.3, 0.3, 2), math.radians(rng.uniform(-20, 20)))
            W['table'] = (np.array([1.65, 2.5]) + rng.uniform(-0.3, 0.3, 2), math.radians(rng.uniform(-20, 20)))
            W['table2'] = (np.array([1.65, 1.3]) + rng.uniform(-0.3, 0.3, 2), math.radians(rng.uniform(-20, 20)))
        else:
            for k in ('holder', 'table', 'table2'):
                W[k] = (np.array([rng.uniform(0.45, AREA[0] - 0.45), rng.uniform(0.45, AREA[1] - 0.45)]), rng.uniform(0, 2 * math.pi))
        ok, why = layout_ok(W)
        if mode == 'bad':
            keys = ('holder', 'table', 'table2')
            P = [np.array(dr.rect_corners(W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE)) for k in keys]
            if ok or any(rect_gap(P[a], P[b]) <= 0.05 for a in range(3) for b in range(a + 1, 3)) or '바닥 밖' in why:
                continue                   # 불가능 배치 = 조건은 못 맞추지만 겹치거나 바닥 밖은 아님 (사람이 놓을 수 있는 좁은 배치)
        elif mode != 'scenario' and not ok:
            continue
        W['ok'], W['why'] = ok, why
        W['type'] = layout_type(W)
        clutter = os.environ.get('FAKE_CLUTTER', 'stress')
        if clutter == 'real':
            R = real_clutter(rng, W)
            if R is None:
                continue
            W.update(R)
            if os.environ.get('FAKE_FURN', 'box') != 'skirt':
                set_noskirt(W, ('holder', 'table', 'table2'))
            return W
        legs = []
        for key in ('table', 'table2'):              # 의자: 자리 아닌 두 변 앞 0.28 m
            t = {'center': W[key][0], 'yaw': W[key][1], 'dims': list(TABLE_TRUE)}
            ss = dr.seat_sides(t, np.asarray(W['holder'][0]))
            for k4 in range(4):
                a = W[key][1] + k4 * math.pi / 2
                n_out = np.array([math.cos(a), math.sin(a)])
                if any(abs(float(n_out @ sd[1]) - 1) < 1e-6 for sd in ss.values()):
                    continue
                if rng.uniform() < 0.5:
                    continue
                depth = TABLE_TRUE[0] / 2 if k4 % 2 == 0 else TABLE_TRUE[1] / 2
                c = W[key][0] + n_out * (depth + 0.28)
                legs += [(p, CHAIR_R) for p in dr.rect_corners(c, a, (CHAIR_S - 0.04, CHAIR_S - 0.04))]
        # 책상 하나: 바닥 가장자리 바깥 쪽 0.3~1 m
        side = rng.integers(4)
        d = rng.uniform(0.3, 1.0)
        dc = {0: (rng.uniform(0, AREA[0]), -d), 1: (rng.uniform(0, AREA[0]), AREA[1] + d), 2: (-d, rng.uniform(0, AREA[1])),
              3: (AREA[0] + d, rng.uniform(0, AREA[1]))}[int(side)]
        legs += [(p, 0.02) for p in dr.rect_corners(np.array(dc), rng.uniform(0, math.pi), (1.15, 0.55))]
        start = None
        for _t in range(200):
            q = np.array([rng.uniform(0.3, AREA[0] - 0.3), rng.uniform(0.3, AREA[1] - 0.3)])
            if all(not dr.seg_hits_rect(q, q + np.array([1e-6, 0.0]), W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE, 0.45)
                   for k in ('holder', 'table', 'table2')) and all(np.linalg.norm(q - np.asarray(c)) > 0.6 for c, _ in legs):
                start = (float(q[0]), float(q[1]), float(rng.uniform(-math.pi, math.pi)))
                break
        if start is None:
            continue
        people = []                                 # 사람: 바닥 둘레를 지나가는 줄 (가구 사이를 가로지르지 않음)
        center = np.array(AREA) / 2
        for _ in range(3):
            for _t in range(200):
                a0, a1 = rng.uniform(-math.pi, math.pi, 2)
                p0 = center + rng.uniform(1.6, 2.6) * np.array([math.cos(a0), math.sin(a0)])
                p1 = center + rng.uniform(1.6, 2.6) * np.array([math.cos(a1), math.sin(a1)])
                if np.linalg.norm(p1 - p0) < 1.5:
                    continue
                if any(dr.seg_hits_rect(p0, p1, W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE, 0.35)
                       for k in ('holder', 'table', 'table2')):
                    continue
                people.append((p0, p1, rng.uniform(0.4, 0.6), rng.uniform(0, 100)))
                break
        W.update(legs=legs, people=people, start=start, desks=[np.array(dc)])
        if os.environ.get('FAKE_FURN', 'box') != 'skirt':   # 기본 = 검은 상자 상판 + 종이컵 다리 (11/19 현장). 예전 스커트 장면은 FAKE_FURN=skirt
            set_noskirt(W, ('holder', 'table', 'table2'))
        return W
    raise RuntimeError('배치를 못 만듦')


def real_clutter(rng, W):
    """현실 배치 (강의실 시연, 11/19 스스로 정함 - 근거는 limo_demo_runner.md '시험 배치'):
    - 식탁은 윗면 16 cm 낮은 식탁이라 식탁에 붙인 의자는 없다. 강의실 의자 2개·책상 1개는 시연 바닥(4 x 5 m) 가장자리 밖 0.3~1.0 m.
    - 관객 3명은 바닥 가장자리 밖 0.2~0.6 m 에 서서 보며 0.5 m 안에서 천천히 (0.05~0.15 m/s) 움직인다.
    - 발표자 1명이 바닥 가장자리 안쪽 0.3~0.6 m 띠를 따라 가끔 지나간다 (0.5 m/s, 가구에서 0.35 m 넘게).
    최소 조건 (가구 사이 0.8 m, 집기·놓기 면 앞 0.6 m) 은 make_world 의 layout_ok 그대로."""
    legs = []

    def outside(d0, d1):
        side = int(rng.integers(4))
        d = rng.uniform(d0, d1)
        return np.array({0: (rng.uniform(0, AREA[0]), -d), 1: (rng.uniform(0, AREA[0]), AREA[1] + d), 2: (-d, rng.uniform(0, AREA[1])),
                         3: (AREA[0] + d, rng.uniform(0, AREA[1]))}[side]), side
    dc, _ = outside(0.5, 1.0)
    legs += [(p, 0.02) for p in dr.rect_corners(dc, rng.uniform(0, math.pi), (1.15, 0.55))]
    for _ in range(2):
        cc, _ = outside(0.3, 1.0)
        legs += [(p, CHAIR_R) for p in dr.rect_corners(cc, rng.uniform(0, math.pi), (CHAIR_S - 0.04, CHAIR_S - 0.04))]
    keys = ('holder', 'table', 'table2')
    start = None
    for _t in range(300):
        q = np.array([rng.uniform(0.3, AREA[0] - 0.3), rng.uniform(0.3, AREA[1] - 0.3)])
        if all(not dr.seg_hits_rect(q, q + np.array([1e-6, 0.0]), W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE, 0.45) for k in keys):
            start = (float(q[0]), float(q[1]), float(rng.uniform(-math.pi, math.pi)))
            break
    if start is None:
        return None
    people = []
    for _ in range(3):                        # 관객: 가장자리 밖에 서서 조금씩
        p0, side = outside(0.2, 0.6)
        along = np.array([1.0, 0.0]) if side in (0, 1) else np.array([0.0, 1.0])
        people.append((p0, p0 + along * rng.uniform(0.2, 0.5), rng.uniform(0.05, 0.15), rng.uniform(0, 100)))
    for _t in range(300):                     # 발표자: 가장자리 안쪽 띠를 지나감
        side = int(rng.integers(4))
        e = rng.uniform(0.3, 0.6)
        if side in (0, 1):
            y = e if side == 0 else AREA[1] - e
            p0, p1 = np.array([rng.uniform(0, 1.5), y]), np.array([rng.uniform(2.5, AREA[0]), y])
        else:
            x = e if side == 2 else AREA[0] - e
            p0, p1 = np.array([x, rng.uniform(0, 2.0)]), np.array([x, rng.uniform(3.0, AREA[1])])
        if any(dr.seg_hits_rect(p0, p1, W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE, 0.35) for k in keys):
            continue
        people.append((p0, p1, 0.5, rng.uniform(0, 100)))
        break
    return {'legs': legs, 'people': people, 'start': start, 'desks': [dc], 'clutter': 'real'}


def merged_rect(W):
    """붙은 두 식탁 = 큰 직사각형 (가운데, 방향, (긴 변, 짧은 변)) 또는 None."""
    if not W.get('merged'):
        return None
    c1, y = W['table']
    c2 = W['table2'][0]
    c = (np.asarray(c1) + np.asarray(c2)) / 2
    d = np.asarray(c2) - np.asarray(c1)
    u = np.array([math.cos(y), math.sin(y)])
    if abs(float(d @ u)) > 0.3:                       # 0.651 축으로 붙음 -> 1.302 x 0.609
        return c, y, (2 * TABLE_TRUE[0], TABLE_TRUE[1])
    return c, y + math.pi / 2, (2 * TABLE_TRUE[1], TABLE_TRUE[0])     # 0.609 축으로 붙음 -> 1.218 x 0.651


def make_map_world(rng, mode, map_path):
    """정해진 맵 시험 (리드 11/19): 맵 파일 = 처음 배치 (출발 자리 기준), 실제 세상 = mode 에 따라
    exact (그대로) / moved (식탁 하나를 10~50 cm, ±15° 옮김) / moved_far (1번 식탁을 1.0~1.8 m) / merged_long (2번 식탁을 1번 긴 축으로 붙임 -> 130 x 61) / merged_wide (짧은 축 -> 65 x 122)."""
    for _ in range(500):
        W = make_world(rng, 'ok')
        home = W['start']
        H = dr.inv(home)
        fur = []
        for k, idd, num in (('holder', 'holder', None), ('table', 'tA', 1), ('table2', 'tB', 2)):
            c, y = W[k]
            q = dr.compose(H, (c[0], c[1], y))
            dims = HOLDER_TRUE if k == 'holder' else TABLE_TRUE
            f = {'id': idd, 'kind': 'holder' if k == 'holder' else 'table', 'x': round(q[0], 4), 'y': round(q[1], 4), 'yaw': round(q[2], 5),
                 'w': dims[0], 'h': dims[1]}
            if num:
                f['number'] = num
            fur.append(f)
        W2 = dict(W)
        if mode in ('moved', 'moved_far'):
            # moved_far: 1번 식탁을 1.0~1.8 m 옮김 (맵 자리에 식탁이 없는 장면, 리드 11/19 15:15)
            k = 'table' if (mode == 'moved_far' or rng.uniform() < 0.5) else 'table2'
            d = rng.uniform(0.1, 0.5) if mode == 'moved' else rng.uniform(1.0, 1.8)
            a = rng.uniform(-math.pi, math.pi)
            W2[k] = (np.asarray(W[k][0]) + d * np.array([math.cos(a), math.sin(a)]), W[k][1] + math.radians(rng.uniform(-15, 15)))
            ok, why = layout_ok(W2)
            if not ok:
                continue
            W2['moved'] = (k, round(d, 2))
        elif mode in ('merged_long', 'merged_wide'):
            c1, y = W['table']
            u = np.array([math.cos(y), math.sin(y)])
            v = np.array([-u[1], u[0]])
            W2['table2'] = (np.asarray(c1) + (u * TABLE_TRUE[0] if mode == 'merged_long' else v * TABLE_TRUE[1]), y)
            W2['merged'] = True
            mc, my, md = merged_rect(W2)
            P = np.array(dr.rect_corners(mc, my, md))
            H_ = np.array(dr.rect_corners(W['holder'][0], W['holder'][1], HOLDER_TRUE))
            if P[:, 0].min() < 0 or P[:, 0].max() > AREA[0] or P[:, 1].min() < 0 or P[:, 1].max() > AREA[1] or rect_gap(P, H_) < MIN_GAP:
                continue
            if any(np.linalg.norm(np.asarray(c) - mc) < 1.0 for c, _ in W['legs']):
                W2['legs'] = []                        # 의자는 빼고 (붙인 식탁 자리에 걸리지 않게)
            sp = np.array(W['start'][:2])
            if dr.seg_hits_rect(sp, sp + np.array([1e-6, 0.0]), mc, my, md, 0.45):
                continue
        dr.save_yaml(map_path, {'frame': 'home', 'furniture': fur})
        W2['map_mode'] = mode
        if W2.get('noskirt'):            # 옮긴 가구의 다리도 다시
            set_noskirt(W2, tuple(W2['noskirt']))
        return W2
    raise RuntimeError('맵 시험 배치를 못 만듦')


def people_legs(W, t, robot=None):
    """사람 다리 (중심, 반지름). 사람은 LIMO 를 피한다: LIMO 에서 1.0 m 안으로 오면 그만큼 옆으로 비켜 지나감."""
    out = []
    for p0, p1, v, ph in W['people']:
        L = float(np.linalg.norm(p1 - p0))
        u = (p1 - p0) / L
        s_ = ((t + ph) * v) % (2 * L)
        pos = p0 + u * (s_ if s_ < L else 2 * L - s_)
        if robot is not None:
            dv = pos - np.asarray(robot[:2])
            dd = float(np.linalg.norm(dv))
            if dd < 1.0:
                pos = pos + (dv / max(dd, 1e-6)) * (1.0 - dd)
        sw = 0.12 * math.sin(2 * math.pi * 0.9 * (t + ph))
        n = np.array([-u[1], u[0]])
        out += [(pos + n * 0.1 + u * sw, 0.05), (pos - n * 0.1 - u * sw, 0.05)]
    return out


def world_segments(W):
    segs = []
    for key, dims in (('holder', HOLDER_TRUE), ('table', TABLE_TRUE), ('table2', TABLE_TRUE)):
        c, y = W[key]
        p = dr.rect_corners(c, y, dims)
        segs += [(p[i], p[(i + 1) % 4], True, key) for i in range(4)]
    return segs


def ray_scan(W, pose, origin=(0.103, 0.0), fov=FOV, inc=INC, rmax=8.0, noise=0.003, rng=RNG, zero_pad=True, t=None):
    o = dr.compose(pose, (origin[0], origin[1], 0.0))
    n = int(2 * fov / inc) + 1
    a = pose[2] - math.radians(fov) + math.radians(inc) * np.arange(n)
    r = np.full(n, np.inf)
    dropped = np.zeros(n, bool)
    d = np.stack([np.cos(a), np.sin(a)], axis=1)
    O = np.array(o[:2])
    for L, rad in W['legs'] + people_legs(W, time.time() if t is None else t, pose):
        oc = O - np.array(L)
        b = d @ oc
        cc = oc @ oc - rad ** 2
        disc = b * b - cc
        hit = disc > 0
        t = -b - np.sqrt(np.where(hit, disc, 0))
        ok = hit & (t > 0)
        r[ok] = np.minimum(r[ok], t[ok])
    jit = W.get('style') == 'noskirt'
    jit_hit = np.zeros(n, bool)
    legs_mode = {k: bool(rng.uniform() < float(os.environ.get('FAKE_LIDAR_LEGS', '0.5'))) for k in (W.get('noskirt') or ())}
    for k, on in legs_mode.items():          # 이 스캔은 상판 아래로 다리 4 개가 보임 (상판 면은 안 보임)
        if not on:
            continue
        for L, rad in W['cups_by'][k]:
            oc = O - np.array(L)
            b = d @ oc
            cc = oc @ oc - rad ** 2
            disc = b * b - cc
            hit = disc > 0
            t = -b - np.sqrt(np.where(hit, disc, 0))
            ok = hit & (t > 0)
            r[ok] = np.minimum(r[ok], t[ok])
    nf = os.environ.get('FAKE_NEAR_FEATURE', '')     # '멀리서는 상판, 가까이서는 다른 특징' (11/19 19:13 실물: 늘 7.5~10 cm 차이)
    nf_off = None
    if nf and np.linalg.norm(O - np.asarray(W['holder'][0])) < 1.05:
        dx_, dy_ = [float(v) for v in nf.split(',')]
        hy_ = W['holder'][1]
        nf_off = dx_ * np.array([math.cos(hy_), math.sin(hy_)]) + dy_ * np.array([-math.sin(hy_), math.cos(hy_)])
    for A, B, black, key in world_segments(W):
        if legs_mode.get(key):
            continue
        if nf_off is not None and key == 'holder':
            A, B = A + nf_off, B + nf_off     # 가까이서는 라이다가 상판 면 대신 (dx, dy) 만큼 다른 곳을 직선으로 봄
        e = B - A
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        w = A - O
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[0] * e[1] - w[1] * e[0]) / den
            sgm = (w[0] * d[:, 1] - w[1] * d[:, 0]) / den
        ok = (np.abs(den) > 1e-9) & (t > 0) & (sgm >= 0) & (sgm <= 1)
        hit_r = np.where(ok, t, np.inf)
        if jit and key in (W.get('noskirt') or ()):
            # 스커트 없는 검은 상판 (11/19 실물 15:09): 라이다가 4 cm 두께 상판 모서리를 스쳐 끝점이 흔들림 ->
            # 스캔마다 면 양 끝을 무작위로 못 잼 + 거리 흔들림 6 mm
            # 흔들림은 비스듬히 볼수록 큼 (정면이면 거의 없음): 면 가운데를 보는 입사각으로 0 ~ 10 cm x (1 - cos)
            Ls = float(np.linalg.norm(e))
            mid = (A + B) / 2 - O
            k_ = 1.0 - abs(float(mid @ np.array([-e[1], e[0]]))) / (Ls * max(1e-9, float(np.linalg.norm(mid))))
            e0, e1 = rng.uniform(0, 0.10 * k_ + 0.01, 2)
            cut = ok & ((sgm * Ls < e0) | ((1 - sgm) * Ls < e1))
            hit_r = np.where(ok, hit_r + rng.normal(0, 0.006, n), hit_r)
        else:
            cut = np.zeros(n, bool)
        closer = hit_r < r
        r = np.where(closer, hit_r, r)
        jit_hit = np.where(closer, cut, jit_hit)
        if black:      # 검은 면: 비스듬하면 반사가 안 옴. 단 빔은 막힘 -> 그 빔은 '못 잼'(0)
            nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
            cosi = np.abs(d @ nrm)
            # 실측 (11/18 스캔, 식탁 검은 면): 반사가 오는 가장 비스듬한 각이 거리에 따라 줄어듦
            # 0.5 m 약 77°, 1 m 약 63°, 1.5 m 약 47°, 2 m 넘게 약 32° -> cos(입사각) > clip(0.45 r, 0.2, 0.85)
            cmin = np.clip(0.45 * hit_r, 0.2, 0.85)
            dropped = np.where(closer, cosi < cmin, dropped)
        else:
            dropped = np.where(closer, False, dropped)
    r = np.where(dropped | jit_hit, -1.0, r)
    r = r + rng.normal(0, noise, n)
    r[r > rmax] = np.inf
    blocked = r < 0
    r[blocked] = 0.0
    r[~np.isfinite(r)] = 0.0                     # 실물처럼 못 잰 빔 = 0
    if zero_pad:                                  # 거리가 끊기는 곳의 먼 쪽 빔 = 0 (실물 드라이버, 11/18 스캔)
        jump = np.where((r[1:] > 0) & (r[:-1] > 0) & (np.abs(np.diff(r)) > 0.15))[0]
        for j in jump:
            r[j if r[j] > r[j + 1] else j + 1] = 0.0
    return list(r)


FAKE_K = [489.76, 0, 324.6, 0, 489.76, 210.8, 0, 0, 1]   # 실물 본체 카메라 camera_info (11/17 snap depth_info.json)
CAM_H = 0.189                   # 카메라 높이 (바닥 위). 실물 깊이 바닥 맞춤 (11/17 snap 2장 + 11/19 출발 자리, 0.42~0.82 m):
CAM_PITCH_DEG = 3.0             #   기울기 없음으로 계산한 바닥 높이 = -0.129 + 0.053 Z -> 아래로 3.0°, 높이 0.189. 실행기는 기울기 없음 가정
                                #   (floor_z -0.105 는 0.4~0.6 m 에서 이 둘이 상쇄된 값이라 가까운 검사에서는 맞음)
TOP_H = 0.162                   # 식기함·식탁 윗면 높이


def furn_boxes(W):
    """깊이 그리기용 가구 상자 [(가운데, 방향, 치수, 아래 높이, 위 높이, 검은가)]. W['style'] 이 'noskirt' 인 식기함은
    검은 상판(12~16.2 cm)만 상자이고 다리는 W['legs'] 의 종이컵 (11/19 실물: 스커트 없음)."""
    out = []
    for key, dims in (('holder', HOLDER_TRUE), ('table', TABLE_TRUE), ('table2', TABLE_TRUE)):
        if key not in W:
            continue
        c, y = W[key]
        lo = 0.09 if key in (W.get('noskirt') or ()) else 0.0      # 상자 상판 아래 끝 = 종이컵 다리 높이 (설정 board_z)
        out.append((np.asarray(c, float), float(y), dims, lo, (W.get('top_h') or {}).get(key, TOP_H), key not in (W.get('white_top') or ())))
    return out


def render_depth(W, pose, t=0.0, floor='normal', step=2, rng=RNG, want_gray=False):
    """본체 깊이 한 장 (mm uint16 480x640, 실물 K). 바닥·가구 상자·다리(원기둥)를 광선으로 그린다.
    검은 면 = 0 (11/18 실측). 바닥: 0.42 m 안은 0 (실물 아래 줄 80 줄은 늘 0), floor='bright' 면 0.8~2.6 m 바닥의 85 % 가 0
    (11/19 실물 출발 자리: 밝은 콘크리트 바닥을 비스듬히 보면 반사가 안 옴). step 칸마다 그리고 늘림 (빠르게)."""
    fx, cx, fy, cy = FAKE_K[0], FAKE_K[2], FAKE_K[4], FAKE_K[5]
    vv, uu = np.mgrid[0:480:step, 0:640:step].astype(np.float64)
    vv += (step - 1) / 2.0
    uu += (step - 1) / 2.0
    fwd, left, up = np.ones_like(uu), -(uu - cx) / fx, -(vv - cy) / fy
    th = math.radians(CAM_PITCH_DEG)
    fwd, up = fwd * math.cos(th) + up * math.sin(th), up * math.cos(th) - math.sin(th)   # 아래로 기울임 (광학 z 성분 1 = 깊이)
    ca, sa = math.cos(pose[2]), math.sin(pose[2])
    o = dr.compose(pose, (0.23, 0.02, 0.0))
    dx, dy = fwd * ca - left * sa, fwd * sa + left * ca
    Z = np.full(uu.shape, np.inf)
    black = np.zeros(uu.shape, bool)
    with np.errstate(divide='ignore', invalid='ignore'):
        tf = np.where(up < -1e-9, -CAM_H / up, np.inf)
    Z = np.minimum(Z, tf)
    isfloor = np.isfinite(tf)
    gray = np.where(isfloor, 170.0, 120.0)          # 밝은 콘크리트 바닥 170, 먼 배경 120 (회색 0~255)
    for c, y, dims, lo, hi, blk in furn_boxes(W):
        cu, su = math.cos(y), math.sin(y)
        px, py = (o[0] - c[0]) * cu + (o[1] - c[1]) * su, -(o[0] - c[0]) * su + (o[1] - c[1]) * cu
        qx, qy = dx * cu + dy * su, -dx * su + dy * cu
        with np.errstate(divide='ignore', invalid='ignore'):
            t1x, t2x = (-dims[0] / 2 - px) / qx, (dims[0] / 2 - px) / qx
            t1y, t2y = (-dims[1] / 2 - py) / qy, (dims[1] / 2 - py) / qy
        tin = np.maximum(np.minimum(t1x, t2x), np.minimum(t1y, t2y))
        tout = np.minimum(np.maximum(t1x, t2x), np.maximum(t1y, t2y))
        ok = (tout > np.maximum(tin, 0.0))
        tin = np.maximum(tin, 0.0)
        h_in = CAM_H + up * tin
        with np.errstate(divide='ignore', invalid='ignore'):
            t_top = np.where(up < 0, (hi - CAM_H) / up, np.inf)     # 위에서 윗면으로 내려옴
        hit = np.where(ok & (h_in >= lo) & (h_in <= hi), tin,
                       np.where(ok & (h_in > hi) & (t_top >= tin) & (t_top <= tout), t_top, np.inf))
        closer = hit < Z
        Z = np.where(closer, hit, Z)
        black = np.where(closer, blk, black)
        gray = np.where(closer, 35.0 if blk else 150.0, gray)
        isfloor &= ~closer
    cyl = [(L, r, 0.45, 90.0) for L, r in W.get('legs', [])] + [(L, r, 0.9, 90.0) for L, r in people_legs(W, t, pose)]
    cyl += [(L, r, 0.09, 230.0) for L, r in W.get('cups', [])]      # 스커트 없는 가구의 흰 종이컵 다리 (깊이 잘 나옴)
    cyl = [(L, r, h, g, 0.0) for L, r, h, g in cyl]
    cyl += [(L, r, b + h, 230.0, b) for L, r, b, h in W.get('top_items', [])]   # 상판 위 식기 (밑 높이 b, 높이 h) - 깊이 단서 시험
    for L, rad, hgt, gv, base in cyl:
        oc = np.array([o[0] - L[0], o[1] - L[1]])
        a2 = dx * dx + dy * dy
        b = dx * oc[0] + dy * oc[1]
        cc = oc @ oc - rad ** 2
        disc = b * b - a2 * cc
        with np.errstate(invalid='ignore'):
            tc = (-b - np.sqrt(np.where(disc > 0, disc, 0))) / a2
        hc = CAM_H + up * tc
        hit = np.where((disc > 0) & (tc > 0) & (hc >= base) & (hc <= hgt), tc, np.inf)
        closer = hit < Z
        Z = np.where(closer, hit, Z)
        black &= ~closer
        gray = np.where(closer, gv, gray)
        isfloor &= ~closer
    zero = black | ~np.isfinite(Z) | (Z > 4.0)
    zero |= isfloor & (Z < 0.42)
    if floor == 'bright':
        zero |= isfloor & (Z > 0.8) & (Z < 2.6) & (rng.uniform(size=Z.shape) < 0.85)
    out = np.where(zero, 0, np.clip(Z * 1000.0 + rng.normal(0, 3, Z.shape), 1, 65535)).astype(np.uint16)
    out = np.repeat(np.repeat(out, step, axis=0), step, axis=1)
    if not want_gray:
        return out
    g = np.clip(gray + rng.normal(0, 4, gray.shape), 0, 255).astype(np.uint8)
    return out, np.repeat(np.repeat(g, step, axis=0), step, axis=1)


class Scan:
    def __init__(self, ranges):
        self.ranges = ranges
        self.angle_min = -math.radians(FOV)
        self.angle_increment = math.radians(INC)


class FakeFeed(dr.EdgeFeed):
    def __init__(self, cfg, io):
        from collections import deque
        self.cfg, self.io = cfg, io
        self.lock = threading.RLock()
        self.status = {'ok': False}
        self.history = deque(maxlen=300)
        self.seq, self.station, self.stations, self._mtime, self.prior = 0, None, {}, None, None
        self.running = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        self.wait_ready(3.0)

    def _loop(self):
        while self.running:
            self._on_scan(Scan(ray_scan(self.io.W, self.io.true)))
            time.sleep(0.1)

    @staticmethod
    def holder_goals(rn, what='rel'):
        """실행기가 고른 식기함 옆면 순서 (events 의 holder_side: rel 0 처음 = near, 1 = front, 2 = far, 3 = back) 와 묶은 순서.
        what='sw' 면 그때 판 쪽 (left / right, pick.allow_right)."""
        out = []
        try:
            with open(rn.fev.name) as f:
                for ln in f:
                    e = json.loads(ln)
                    if e.get('kind') == 'holder_side':
                        out.append(['near', 'front', 'far', 'back'][int(e['rel'])] if what == 'rel' else ('left' if float(e.get('sw', 1.0)) > 0 else 'right'))
        except (OSError, ValueError, AttributeError):
            pass
        return out

    def close(self):
        self.running = False


def side_frame(W):
    """참 식탁 자리 변 (식기함에 가장 가까운 변): (변 가운데, 면 방향 u (식탁이 LIMO 오른쪽일 때 LIMO 앞), 바깥 n_out)."""
    tc, ty = W['table']
    hc = W['holder'][0]
    best = None
    for k in range(4):
        a = ty + k * math.pi / 2
        n_out = np.array([math.cos(a), math.sin(a)])
        depth = TABLE_TRUE[0] / 2 if k % 2 == 0 else TABLE_TRUE[1] / 2
        mid = tc + n_out * depth
        if best is None or np.linalg.norm(mid - hc) < np.linalg.norm(best[0] - hc):
            best = (mid, n_out)
    mid, n_out = best
    return mid, np.array([n_out[1], -n_out[0]]), n_out


OBJS = {'holder': ('holder',), 'table': ('table', 'table2')}


def visible(W, pose, kind, min_pts=8, t=None):
    """참값: 이 스캔에서 그 물체 윤곽 점이 min_pts 넘게 찍혔나 (보이는데 못 찾으면 '놓침')."""
    r = np.asarray(ray_scan(W, pose, noise=0.0, rng=np.random.default_rng(0), zero_pad=False, t=t))
    a = pose[2] - math.radians(FOV) + math.radians(INC) * np.arange(len(r))
    o = dr.compose(pose, (0.103, 0.0, 0.0))
    ok = r > 0.05
    P = np.stack([o[0] + r[ok] * np.cos(a[ok]), o[1] + r[ok] * np.sin(a[ok])], axis=1)
    c, y = W[kind]
    dims = HOLDER_TRUE if kind == 'holder' else TABLE_TRUE
    u = np.array([math.cos(y), math.sin(y)])
    v = np.array([-u[1], u[0]])
    lx, ly = (P - c) @ u, (P - c) @ v
    near = (np.abs(lx) < dims[0] / 2 + 0.02) & (np.abs(ly) < dims[1] / 2 + 0.02)
    return int(near.sum()) >= min_pts


class Judge:
    """판별 세기: 스캔마다 (참 자세) 후보가 참 물체와 맞나."""

    def __init__(self):
        self.n = 0
        self.vis = {'holder': 0, 'table': 0}
        self.hit = {'holder': 0, 'table': 0}
        self.amb = {'holder': 0, 'table': 0}
        self.fp = 0
        self.fp_notes = []
        self.err = {'holder': [], 'table': []}

    def judge(self, W, pose, det, t=None):
        self.n += 1
        got = {'holder': None, 'table': None}
        for f in det['feats']:
            if not f['kind']:
                continue
            for cd in f['ok']:
                w = dr.compose(pose, (cd['center'][0], cd['center'][1], cd['yaw']))
                key = min(OBJS[cd['kind']], key=lambda k_: float(np.linalg.norm(np.array(w[:2]) - W[k_][0])))
                tc = W[key][0]
                mr = merged_rect(W)
                if mr is not None and cd['kind'] == 'table' and cd.get('merged'):
                    tc = mr[0]                 # 붙은 식탁을 하나로 본 것
                d = float(np.linalg.norm(np.array(w[:2]) - tc))
                if d < 0.15:
                    if f['kind'] == 'ambiguous':
                        got[cd['kind']] = got[cd['kind']] or 'amb'
                    else:
                        got[cd['kind']] = 'hit'
                        sym = dr.sym_of(cd['kind'])
                        self.err[cd['kind']].append((d, abs(math.degrees(dr.yaw_near(w[2], W[key][1], sym) - W[key][1]))))
                elif f['kind'] != 'ambiguous':
                    other = 'table' if cd['kind'] == 'holder' else 'holder'
                    if any(np.linalg.norm(np.array(w[:2]) - W[o_][0]) < 0.15 for o_ in OBJS[other]):
                        self.fp += 1
                        self.fp_notes.append('%s 를 %s 로' % (gd.NAME[other], gd.NAME[cd['kind']]))
                    else:
                        self.fp += 1
                        self.fp_notes.append('%s@(%.1f,%.1f) (%s %s)' % (gd.NAME[cd['kind']], w[0], w[1], f['how'], f['sides']))
        for k in ('holder', 'table'):
            if any(visible(W, pose, o_, t=t) for o_ in OBJS[k]):
                self.vis[k] += 1
                if got[k] == 'hit':
                    self.hit[k] += 1
                elif got[k] == 'amb':
                    self.amb[k] += 1

    def summary(self):
        return {'scans': self.n, 'visible': self.vis, 'hit': self.hit, 'amb': self.amb, 'fp': self.fp, 'fp_notes': self.fp_notes[:20],
                'err_cm': {k: round(100 * float(np.median([e[0] for e in v])), 1) if v else None for k, v in self.err.items()},
                'err_deg': {k: round(float(np.median([e[1] for e in v])), 2) if v else None for k, v in self.err.items()}}


class FakeIO:
    def __init__(self, cfg, lcfg):
        self.cfg, self.lcfg = cfg, lcfg
        tmp = tempfile.mkdtemp(prefix='ts_demo_fake_')
        cfg['via'] = {}
        cfg['depart_at'] = {}
        for kv in [x for x in os.environ.get('FAKE_PICK', '').split(',') if '=' in x]:     # 실행기 pick 설정 바꾸기 (가짜 팔과 맞출 때)
            k_, v_ = kv.split('=', 1)
            try:
                cfg.setdefault('pick', {})[k_] = float(v_)
            except ValueError:
                cfg.setdefault('pick', {})[k_] = v_
        cfg['poses_path'] = os.path.join(tmp, 'poses.yaml')
        cfg['log_root'] = os.path.join(tmp, 'logs')
        cfg.setdefault('geom', {})['objects_path'] = os.path.join(tmp, 'objects.yaml')
        # 실행기가 잰 가구 크기 기억: FAKE_LEARNED 를 주면 그 파일 (실행 사이에 이어짐), 아니면 이번 실행만
        cfg['geom']['learned_path'] = os.environ.get('FAKE_LEARNED') or os.path.join(tmp, 'furniture_geom.yaml')
        lcfg['stations_path'] = os.path.join(tmp, 'stations.yaml')
        self.map_mode = os.environ.get('FAKE_MAP', '')
        cfg.setdefault('geom', {})['map_path'] = os.path.join(tmp, 'map.yaml')
        if self.map_mode:
            self.W = make_map_world(RNG, self.map_mode, cfg['geom']['map_path'])
        else:
            cfg['geom']['use_map'] = False
            self.W = make_world(RNG)
        dr.save_yaml(cfg['poses_path'], {'poses': {'home': [round(float(x), 4) for x in self.W['start']]}})   # 출발 자리만 기록
        dr.save_yaml(lcfg['stations_path'], {'stations': {}})                                               # 가르친 자리 없음
        self.true = self.W.get('true_start') or self.W['start']
        # 출발 때 이미 틀린 odom. FAKE_ODOM0='x,y,deg' 로 odom 원점을 크게 바꿈 (odom 틀 목표 시험: 실물 odom 원점은 LIMO 를 켠 자리)
        o0 = [float(v) for v in os.environ.get('FAKE_ODOM0', '0.05,-0.03,3').split(',')]
        self.odom = dr.compose(self.W['start'], (o0[0], o0[1], math.radians(o0[2])))
        # 고정 배치 (prior): 실행기 설정의 틀을 따르는 장면 (layout, live1119 식기함) 에서만 켬. 무작위 배치는 그 틀이 아님. FAKE_PRIOR=0/1 로 바꿈
        fp = os.environ.get('FAKE_PRIOR', '')
        on = (fp == '1') if fp else os.environ.get('FAKE_SCENE') in ('layout', 'live1119')
        cfg.setdefault('prior', {})['enabled'] = bool(on and cfg.get('prior', {}).get('enabled', True))
        kd = os.environ.get('FAKE_KIDNAP', '')
        if kd:                                    # 손으로 옮긴 출발: 실행기는 home 이라고 믿음 (자리 기록은 그대로)
            self.true = kidnap_pose(self.W, kd, RNG)
            if kd == 'far':
                self.W['people'] = []             # 바닥 밖 먼 곳: 사람은 빼고 (가구가 안 보이는 것만 시험)
            print('[fake] 손으로 옮긴 출발 (%s): 참 (%.2f, %.2f, %+.0f°), 실행기는 home (%.2f, %.2f, %+.0f°) 이라고 믿음' % (
                kd, self.true[0], self.true[1], math.degrees(self.true[2]), self.W['start'][0], self.W['start'][1], math.degrees(self.W['start'][2])))
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        # 팔 상태 (실물 데몬 /ts/arm/status 와 같은 필드). 처음 = 접은 자세 (arm.drive_safe_poses fold). FAKE_ARM='{json}' 으로 덮어씀 (팔 확인 시험)
        self.vis, self.arm = None, dict({'busy': False, 'enabled': True, 'locked': False, 'lock_reasons': [], 'alarm': {'state': 'unknown'}, 'g': 0.0184, 'grip_goal': None,
                                         'q': [0.0, -0.798, 0.983, 0.939, 0.0]}, **json.loads(os.environ.get('FAKE_ARM') or '{}'))
        self.fail = {tuple(x.split(':')) for x in os.environ.get('FAKE_FAIL', '').split(',') if ':' in x}
        self.holding = None
        self.parks, self.placed_true = [], {}
        self.J = Judge()
        self.events = []
        self.gets, self.n_scan = [], 0           # 쥔 물체와 그때 LIMO 가 선 식기함 옆면 (참), scan 횟수
        self.hobjs = None                         # 가짜 팔 식기 목록 {id: {'kind', 'p' (세상), 'state', 'where'}} (첫 scan 때 만듦)
        self.objs_msg = None
        if os.environ.get('FAKE_OVERLAP') == '0':
            cfg.setdefault('overlap', {})['enabled'] = False
        self.t_start = time.time()
        self.assign_sent = False
        self.num_map = {1: 'table', 2: 'table2'}      # 실행기 식탁 번호 -> 참 식탁 (FAKE_ASSIGN=swap 이면 바뀜)
        self.orders_sent = set()
        self.statuses = []
        self.nav_statuses = []                 # /ts/nav/goal/status (nav_status)
        # 식기함 위 물건이 판 가운데에서 면을 따라 어긋난 양 (FAKE_OBJ_OFF=plate:0.08,cup:-0.1 또는 rand = 물건마다 ±6~12 cm, 기본 없음)
        oo = os.environ.get('FAKE_OBJ_OFF', '')
        self.obj_off = {}
        if oo == 'rand':
            for it in ('plate', 'cup', 'spoon', 'chopsticks'):
                self.obj_off[it] = float(RNG.choice([-1, 1]) * RNG.uniform(0.06, 0.12))
        else:
            for x in oo.split(','):
                if ':' in x:
                    self.obj_off[x.split(':')[0]] = float(x.split(':')[1])
        self.n_need = 0
        self.last_scan_pose = self.true
        self.min_clear = 9.0                      # 참: LIMO 몸(322 x 220)과 식기함·식탁 윤곽 사이 가장 가까운 거리 (닿았나)
        self.set_seat('table1_seat1')
        self.running = True
        threading.Thread(target=self._sim, daemon=True).start()
        hc, hy = self.W['holder']
        tc, ty = self.W['table']
        print('[fake] 씨앗 %d, 식기함 (%.2f, %.2f, %+.0f°), 식탁 (%.2f, %.2f, %+.0f°), 출발 (%.2f, %.2f, %+.0f°), 임시 %s, 시계 %.0f 배' % (
            SEED, hc[0], hc[1], math.degrees(hy), tc[0], tc[1], math.degrees(ty), self.W['start'][0], self.W['start'][1],
            math.degrees(self.W['start'][2]), tmp, time.k))

    @property
    def runner(self):
        return self.__dict__.get('_runner')

    @runner.setter
    def runner(self, rn):
        """FAKE_RELERR=1: 실행기 로그 중 이동·주차 줄 뒤에 '실행기가 믿는 가구 기준 자세 - 참 가구 기준 자세' 를 붙여 찍음 (진단용)."""
        self.__dict__['_runner'] = rn
        if not os.environ.get('FAKE_RELERR') or rn is None:
            return
        log0 = rn.log

        def log(msg):
            log0(msg)
            if any(k in msg for k in ('이동:', '== ', '따라가기 끝', '참 주차', '줄 맞추는 곳')):
                try:
                    print('[fake] 가구 기준 자세 오차: %s' % self.rel_err(rn), flush=True)
                except Exception as e_:  # noqa: BLE001
                    print('[fake] 가구 기준 자세 오차 못 셈: %s' % e_, flush=True)
        rn.log = log

    def rel_err(self, rn):
        """가장 가까운 가구마다 (실행기 추정 LIMO 자세 in 등록 가구 틀) - (참 LIMO in 참 가구 틀): 앞뒤·옆 cm, 각 °."""
        est = dr.compose(rn.anchor, self.odom)
        out = []
        for key in ('holder', 'table'):
            c, y = self.W[key]
            regs = [v_ for k_, v_ in rn.reg.items() if np.linalg.norm(np.asarray(v_['center']) - np.asarray(c)) < 0.8]
            if not regs:
                continue
            r = regs[0]
            yr = dr.yaw_near(r['yaw'], y, math.pi)
            t_ = dr.compose(dr.inv((c[0], c[1], y)), self.true)
            e_ = dr.compose(dr.inv((r['center'][0], r['center'][1], yr)), est)
            out.append('%s (%+.1f, %+.1f cm, %+.1f°)' % (key, 100 * (e_[0] - t_[0]), 100 * (e_[1] - t_[1]), math.degrees(la_wrap(e_[2] - t_[2]))))
        return ', '.join(out) or '-'

    def _body_clear(self):
        """LIMO 몸 사각형 (앞 0.161, 뒤 0.161, 옆 0.11) 과 식기함·식탁 윤곽 선분 사이 최소 거리 (점 표본)."""
        p = self.true
        pts = []
        for sx in np.linspace(-0.161, 0.161, 7):
            for sy in (-0.11, 0.11):
                pts.append(dr.compose(p, (sx, sy, 0.0))[:2])
        for sy in np.linspace(-0.11, 0.11, 5):
            for sx in (-0.161, 0.161):
                pts.append(dr.compose(p, (sx, sy, 0.0))[:2])
        P = np.array(pts)
        best = 9.0
        for key, dims in (('holder', HOLDER_TRUE), ('table', TABLE_TRUE), ('table2', TABLE_TRUE)):
            c, y = self.W[key]
            u = np.array([math.cos(y), math.sin(y)])
            v = np.array([-u[1], u[0]])
            lx, ly = np.abs((P - c) @ u) - dims[0] / 2, np.abs((P - c) @ v) - dims[1] / 2
            d = np.where((lx < 0) & (ly < 0), np.maximum(lx, ly), np.hypot(np.maximum(lx, 0), np.maximum(ly, 0)))
            best = min(best, float(d.min()))
        return best

    def _sim(self):
        last = time.time()
        k = 0
        self.act = (0.0, 0.0)
        shift = os.environ.get('FAKE_SHIFT_NEAR', '')   # '판 옆에 붙어 들어가기' 시험: 식기함에 1.05 m 안으로 처음 다가가면 판을 (긴 변, 짧은 변) 만큼 옮김
        while self.running:                              #   = 실행기 등록·줄 기준이 판과 그만큼 틀린 채 판 앞에 온 경우 (11/19 16:05 실물)
            if shift and np.linalg.norm(np.array(self.true[:2]) - np.asarray(self.W['holder'][0])) < 1.05:
                dx, dy = [float(v) for v in shift.split(',')]
                c, y = self.W['holder']
                self.W['holder'] = (np.asarray(c) + dx * np.array([math.cos(y), math.sin(y)]) + dy * np.array([-math.sin(y), math.cos(y)]), y)
                if self.W.get('noskirt'):
                    set_noskirt(self.W, tuple(self.W['noskirt']))
                print('[fake] 판 앞에 오자 식기함을 (%.2f, %.2f) 옮김 (기준이 틀린 채 들어가기 시험)' % (dx, dy), flush=True)
                shift = ''
            now = time.time()
            dt, last = min(0.1, now - last), now
            v, w = self.cmd if now - self.cmd_t < 0.3 else (0.0, 0.0)
            arr = os.environ.get('FAKE_ARRIVE_ERR', '')    # 줄 맞추는 곳에 Nav2 처럼 틀리게 도착 (11/19 18:59 실물: 좌우 -8.8 cm, +6.7°)
            if arr and not getattr(self, '_arr_done', False) and v == 0 and w == 0:
                dh = float(np.linalg.norm(np.array(self.true[:2]) - np.asarray(self.W['holder'][0])))
                if 1.05 < dh < 1.45:
                    dy_, dd_ = [float(x) for x in arr.split(',')]
                    off = (0.0, dy_, math.radians(dd_))
                    self.true, self.odom = dr.compose(self.true, off), dr.compose(self.odom, off)
                    self._arr_done = True
                    print('[fake] 줄 맞추는 곳에 틀리게 도착: 옆 %+.2f m, %+.1f°' % (dy_, dd_), flush=True)
            # 실물 바퀴 늦음 (11/19 저녁 줄 맞추기 진동 재현): FAKE_LAG = 명령을 따라가는 시간상수 s, FAKE_W_DEADBAND = 제자리 회전에서
            # 이보다 느린 각속도 명령은 안 돎 (rad/s, 실물 '느린 회전에 반응이 늦음'). 기본 0 = 예전과 같음
            lag, db = float(os.environ.get('FAKE_LAG', '0')), float(os.environ.get('FAKE_W_DEADBAND', '0'))
            if db and abs(v) < 1e-3 and abs(w) < db:
                w = 0.0
            if lag > 0:
                a_ = min(1.0, dt / lag)
                self.act = (self.act[0] + a_ * (v - self.act[0]), self.act[1] + a_ * (w - self.act[1]))
                v, w = self.act
            self.true = dr.compose(self.true, (v * dt, 0.0, w * dt))
            nv, nw = 1.03 + RNG.normal(0, 0.02), 1.05 + RNG.normal(0, 0.03)
            self.odom = dr.compose(self.odom, (nv * v * dt, 0.0, nw * w * dt))
            k += 1
            if (v or w) and k % 3 == 0:
                cl = self._body_clear()
                if os.environ.get('FAKE_TRACE'):
                    self._trace_step(now, v, w, cl)
                # 목표 최소 간격 1.2 cm (리드 11/19). 예전 조건 (cl < min_clear - 2 mm) 은 천천히 다가가면 (한 번에 2 mm 안) 한 번도
                # 안 찍혀 '가끔 닿음' 이 로그에 안 남았다 -> 1.2 cm 아래로 처음 들어갈 때와 그 뒤 2 mm 더 들어갈 때마다 찍음
                if cl < 0.012 and cl < getattr(self, '_printed_cl', 9.0) - 0.002:
                    self._printed_cl = cl
                    if os.environ.get('FAKE_TRACE'):
                        self._trace_dump(cl)
                    print('[fake] !! 몸이 가구에 %.1f cm (참 자세 %.2f, %.2f, %+.0f°, 명령 v %.2f w %.2f)' % (
                        100 * cl, self.true[0], self.true[1], math.degrees(self.true[2]), v, w), flush=True)
                self.min_clear = min(self.min_clear, cl)
            time.sleep(0.02)

    def _trace_step(self, now, v, w, cl):
        """FAKE_TRACE: 닿기 직전을 보려고 매 순간 기록 (참 자세, 실행기 추정 자세, 명령, 간격, 실행기 마지막 판단·로그)."""
        rn = getattr(self, 'runner', None)
        est = None
        if rn is not None:
            try:
                est = dr.compose(rn.anchor, self.odom)
            except Exception:  # noqa: BLE001
                est = None
        tr = getattr(self, '_trace', None)
        if tr is None:
            from collections import deque
            tr = self._trace = deque(maxlen=400)
        tr.append((now, tuple(round(float(x), 4) for x in self.true), None if est is None else tuple(round(float(x), 4) for x in est),
                   round(v, 3), round(w, 3), round(cl, 4), getattr(rn, '_last_block', None), (getattr(rn, '_last_log', '') or '')[:70],
                   getattr(rn, 'side_wall', None), getattr(rn, 'entry_guard', None)))

    def _trace_dump(self, cl):
        rn = getattr(self, 'runner', None)
        print('[trace] ===== 몸-가구 %.1f cm: 직전 기록 (시각, 참 자세, 추정 자세, 명령 v w, 간격, 마지막 막힘 판단, 마지막 로그, side_wall, entry_guard)' % (100 * cl), flush=True)
        tr = list(getattr(self, '_trace', []))
        t_end = tr[-1][0] if tr else 0
        last = None
        for row in tr:
            if t_end - row[0] > 4.0:
                continue
            if last is not None and row[0] - last < 0.25 and row is not tr[-1]:
                continue
            last = row[0]
            print('[trace] %+.2f %s est %s v %.2f w %+.2f gap %.3f block %s | %s | sw %s eg %s' % (
                row[0] - t_end, row[1], row[2], row[3], row[4], row[5],
                None if row[6] is None else (round(row[0] - row[6][0], 2), row[6][1], row[6][2], row[6][3]), row[7], row[8], row[9]), flush=True)
        # 가장 가까운 가구: 등록 위치 오차, 그 면을 라이다가 봤나
        if rn is not None:
            P = np.array(self.true[:2])
            for key, dims in (('holder', HOLDER_TRUE), ('table', TABLE_TRUE), ('table2', TABLE_TRUE)):
                c, y = self.W[key]
                if np.linalg.norm(np.asarray(c) - P) > 1.0:
                    continue
                regs = [(k, v_) for k, v_ in rn.reg.items() if np.linalg.norm(np.asarray(v_['center']) - np.asarray(c)) < 0.6]
                r = np.asarray(ray_scan(self.W, self.true, t=time.time()))
                a = -math.radians(FOV) + math.radians(INC) * np.arange(len(r))
                ok = r > 0.05
                o = dr.compose(self.true, (0.103, 0.0, 0.0))
                pts = np.stack([o[0] + r[ok] * np.cos(a[ok] + self.true[2]), o[1] + r[ok] * np.sin(a[ok] + self.true[2])], axis=1)
                near = int(np.sum(dr.rect_dist(pts, c, y, dims) < 0.03)) if len(pts) else 0
                est = dr.compose(rn.anchor, self.odom)
                print('[trace] 가구 %s 참 (%.3f, %.3f, %+.1f°), 등록 %s, 실행기 자세 오차 (%.3f, %.3f, %+.1f°), 지금 라이다 점 %d 개가 그 윤곽 3 cm 안' % (
                    key, c[0], c[1], math.degrees(y),
                    [(k, round(v_['center'][0], 3), round(v_['center'][1], 3), round(math.degrees(v_['yaw']), 1)) for k, v_ in regs],
                    est[0] - self.true[0], est[1] - self.true[1], math.degrees(la_wrap(est[2] - self.true[2])), near), flush=True)

    def make_feed(self, lcfg):
        return FakeFeed(lcfg, self)

    def odom_pose(self):
        return self.odom

    def scan_raw(self):
        self.last_scan_pose, self.last_scan_t = self.true, time.time()
        r = np.asarray(ray_scan(self.W, self.true, t=self.last_scan_t))
        return -math.radians(FOV) + math.radians(INC) * np.arange(len(r)), r

    def judge(self, det):
        self.J.judge(self.W, self.last_scan_pose, det, getattr(self, 'last_scan_t', None))

    @property
    def no_depth(self):
        return not os.environ.get('FAKE_DEPTH', '')     # 깊이를 안 그리는 가짜 세상: 실행기의 '깊이로 아래 확인' 조건을 건너뜀

    def depth_frame(self):
        # FAKE_DEPTH 없으면 장애물 없는 먼 벽 (예전 회귀 시험과 같음). normal / bright 면 바닥·가구·다리를 그린다
        # (bright = 0.8~2.6 m 밝은 바닥 깊이 0, 11/19 실물). 장면별 판단 시험은 test_demo_fake.py depth
        mode = os.environ.get('FAKE_DEPTH', '')
        if not mode:
            return np.full((480, 640), 3000, np.uint16), list(FAKE_K)
        return render_depth(self.W, self.true, time.time(), floor=mode), list(FAKE_K)

    def color(self):           # FAKE_DEPTH 일 때만 회색 그림 (깊이와 같은 광선), 아니면 흉내 안 냄 (밝기 검사는 건너뜀)
        mode = os.environ.get('FAKE_DEPTH', '')
        if not mode:
            return None
        g = render_depth(self.W, self.true, time.time(), floor=mode, want_gray=True)[1]
        return np.repeat(g[:, :, None], 3, axis=2)

    def arm_traj(self, req):
        print('[fake] /ts/arm/traj', flush=True)
        if os.environ.get('FAKE_ARM_NOMOVE'):          # 팔이 명령을 받고도 안 움직임 (접기 시간 초과 시험)
            print('[fake] arm_traj 받음, 안 움직임 (FAKE_ARM_NOMOVE) t=%s' % req['waypoints'][-1]['t'], flush=True)
            return
        print('[fake] arm_traj t=%s q=%s' % (req['waypoints'][-1]['t'], req['waypoints'][-1]['q']), flush=True)
        self.arm = dict(self.arm, busy=False, ros_run_id=req['id'], q=req['waypoints'][-1]['q'])

    def depth_legs(self, lcfg):
        return np.zeros((0, 2)), -0.10

    def send(self, v, w):
        self.cmd, self.cmd_t = (v, w), time.time()

    def arm_status(self):
        if time.time() < getattr(self, 'busy_until', 0.0):
            return dict(self.arm, busy=True)
        return self.arm

    def vision(self):
        return self.vis

    def make_hobjs(self, ids_only=False):
        """식기함 위 물체 (세상 자리, 한 번 정하면 그대로): 판 가운데 + 면 방향 앞뒤 a + LIMO 쪽 긴 변에서 안쪽으로 (옆 y - 0.14)."""
        c, yw = self.W['holder']
        u = np.array([math.cos(yw), math.sin(yw)])
        if u @ np.array([math.cos(self.true[2]), math.sin(self.true[2])]) < 0:
            u = -u
        n = np.array([-u[1], u[0]])
        if n @ (np.asarray(self.true[:2]) - np.asarray(c)) < 0:
            n = -n                                 # LIMO 쪽 바깥 방향
        spec = []
        self.hframe = (np.asarray(c, float), u, n)          # 식기함 틀 (u = 첫 scan 때 LIMO 앞 쪽 긴 변 방향, n = LIMO 쪽 바깥)
        if os.environ.get('FAKE_CUPS'):          # '앞뒤:옆' (종이컵) 또는 '물건:앞뒤:옆' (plate|cup|spoon|chopsticks)
            for x in [x.split(':') for x in os.environ['FAKE_CUPS'].split(',') if ':' in x]:
                spec.append(('cup', float(x[0]), float(x[1])) if len(x) == 2 else (x[0], float(x[1]), float(x[2])))
        else:
            spec = [(it, self.obj_off.get(it, 0.0), 0.24) for it in ('plate', 'cup', 'spoon', 'chopsticks')]
        self.hobjs, cnt = {}, {}
        if ids_only:                               # 자리는 첫 scan 때 (LIMO 가 식기함 옆에 선 쪽이 '가까운 긴 변')
            for it, a, y in spec:
                k = dr.ARM_KIND[it]
                cnt[k] = cnt.get(k, 0) + 1
                self.hobjs['%s#%d' % (k, cnt[k])] = {'kind': k, 'obj': it, 'p': None, 'state': 'seen', 'where': 'holder'}
            return
        for it, a, y in spec:
            k = dr.ARM_KIND[it]
            cnt[k] = cnt.get(k, 0) + 1
            p = np.asarray(c) + u * a + n * (HOLDER_TRUE[1] / 2 - (y - 0.14))
            self.hobjs['%s#%d' % (k, cnt[k])] = {'kind': k, 'obj': it, 'p': p, 'state': 'seen', 'where': 'holder'}
        print('[fake] 식기함 위 물체: %s' % {i: (round(float((o['p'] - c) @ u), 3), round(float(y), 3)) for (i, o), (_, _, y) in zip(self.hobjs.items(), spec)})

    def reach_of(self, p):
        """가짜 팔 reach (지금 LIMO 참 자세 기준): 앞뒤가 가르친 자리 ± ARM_REACH, 옆 REACH_Y 안, 면과 4° 안이면 ok."""
        rel = dr.compose(dr.inv(self.true), (p[0], p[1], 0.0))
        dx, y = rel[0] - TAUGHT_X, abs(rel[1])
        ok = abs(dx) <= ARM_REACH and y <= REACH_Y and abs(self.holder_err()['yaw']) <= 4.0
        out = {'ok': bool(ok), 'along_x_to_taught_m': round(dx, 3), 'side_m': round(y, 3)}
        out['along_x_m'] = 0.0 if ok else (None if y > REACH_Y else round(dx - math.copysign(ARM_REACH - 0.005, dx), 3))
        return out

    def arm_objects(self):
        if self.objs_msg is None:            # 팔 목록은 늘 나옴 (600 s 유지): 처음 물을 때 id 만 (자리는 첫 scan 때)
            self.make_hobjs(ids_only=True)
            self.objs_msg = (time.time(), {'objects': [{'id': i, 'kind': o['kind'], 'state': o['state'], 'where': o['where']} for i, o in self.hobjs.items()]})
        return (time.time(), self.objs_msg[1])

    def next_fetch(self):
        """FAKE_FETCH='초|JSON;초|JSON' : 시작 뒤 그 초(가짜)에 /ts/fetch 로 보냄 (serve --fake)."""
        now = time.time() - self.t_start
        for k, x in enumerate(x for x in os.environ.get('FAKE_FETCH', '').split(';') if '|' in x):
            at, js = x.split('|', 1)
            if ('f', k) not in self.orders_sent and now >= float(at):
                self.orders_sent.add(('f', k))
                print('[fake] /ts/fetch %s' % js, flush=True)
                return js
        return None

    def fetch_status(self, js):
        d = json.loads(js)
        key = (d.get('req'), d.get('state'), d.get('stage'))
        if key != getattr(self, '_last_fetch', {}).get(d.get('req')):
            self._last_fetch = dict(getattr(self, '_last_fetch', {}), **{d.get('req'): key})
            print('[fake] /ts/fetch/status %s' % js, flush=True)

    def arm_req(self, req):
        print('[fake] /ts/arm/vision_req %s' % req.get('cmd'), flush=True)
        if req['cmd'] == 'scan' or (req['cmd'] == 'get' and req.get('object_id')):
            return self.arm_req_v2(req)
        if req['cmd'] == 'get':                  # 공통 집기 입구 = 가짜 세상에서는 pick 과 같게
            req = dict(req, cmd='pick')
        key = (req['cmd'], req.get('object'))
        fail = key in self.fail
        self.fail.discard(key)
        need = None
        if req['cmd'] == 'pick' and not fail:
            # 집기 참값: 물체 = 판 가운데에서 면을 따라 OBJ_OFF[물체] 어긋난 자리. LIMO 기준 그 물체가 앞뒤 ARM_REACH, 간격 3±3 cm,
            # 각도 4° 안이면 잡힘. 아니면 손목 노드처럼 {'why': '팔이 닿지 않음', 'need_move': {dx 앞+, dy 왼쪽+}} (feature/arm-daemon 11/18)
            c, y = self.W['holder']
            u = np.array([math.cos(y), math.sin(y)])
            if u @ np.array([math.cos(self.true[2]), math.sin(self.true[2])]) < 0:
                u = -u
            q = np.asarray(c) + u * self.obj_off.get(req.get('object'), 0.0)
            rel = dr.compose(dr.inv(self.true), (q[0], q[1], 0.0))
            e = self.holder_err()
            if not (abs(rel[0]) <= ARM_REACH and abs(e['gap'] - 0.03) <= 0.03 and abs(e['yaw']) <= 4.0):
                fail = True
                side = 1.0 if rel[1] > 0 else -1.0              # 판이 LIMO 왼쪽(+)/오른쪽(-)
                need = {'dx': round(float(rel[0]), 4), 'dy': round(float(side * (e['gap'] - 0.03)), 4)}
                print('[fake] 집기: 팔이 닿지 않음 (물체 앞뒤 %+.1f cm, 간격 %.1f cm) -> need_move %s' % (100 * rel[0], 100 * e['gap'], need))
                self.n_need += 1
        if req['cmd'] == 'place' and not fail:
            p = dr.compose(self.true, (req['x'] + RNG.normal(0, 0.003), req['y'] + RNG.normal(0, 0.003), 0.0))[:2]
            self.placed_true['_last'] = np.array(p)

        T = float(os.environ.get('FAKE_PICK_S' if req['cmd'] == 'pick' else 'FAKE_PLACE_S', '17' if req['cmd'] == 'pick' else '18.6'))
        ev = self.events

        def emit(ph, at, **kw):
            def f():
                time.sleep(at)
                ev.append(dict({'id': req['id'], 'phase': ph, 't': time.time()}, **kw))
            threading.Thread(target=f, daemon=True).start()
        if not fail:            # 팔 9-19 순간 알림 흉내: 집기 held -> grasped -> clear (결과 전), 놓기 released -> clear
            if req['cmd'] == 'pick':
                emit('held', 0.6 * T, held=True)
                emit('grasped', 0.75 * T, held=True)
                emit('clear', 0.8 * T)
            elif req['cmd'] == 'place':
                emit('released', 0.55 * T)
                emit('clear', 0.75 * T)

        def done():
            time.sleep(T)
            # 팔 시간 = 설정 (기본 실물 11/18: 집기 17 s, 놓기 18.6 s. 팔 세션이 줄이는 중)
            if req['cmd'] == 'pick':
                self.holding = None if fail else req.get('object')
            self.vis = {'id': req['id'], 'cmd': req['cmd'], 'ok': not fail, 'held': not fail, 'n_looks': 1,
                        'why': ('팔이 닿지 않음 (가짜)' if need else '일부러 실패') if fail else None, 'boxes': [[100, 100, 300, 300, 0.9]]}
            if need:
                self.vis['need_move'] = need
        threading.Thread(target=done, daemon=True).start()

    def arm_req_v2(self, req):
        """가짜 팔 scan / get object_id (feature/arm-daemon 6338775): scan 은 목록(/ts/arm/objects) + reach, get 은 안 닿으면 need_move."""
        if self.hobjs is None or any(o['p'] is None for o in self.hobjs.values()):
            self.make_hobjs()
        if req['cmd'] == 'scan':
            T = float(os.environ.get('FAKE_SCAN_S', '14'))
            seen = {i: o for i, o in self.hobjs.items() if o['state'] == 'seen'}
            self.n_scan += 1
            reach = {i: self.reach_of(o['p']) for i, o in seen.items()}
            if os.environ.get('FAKE_REACH_OMIT') == '1':
                # 실물 11/23 15:08 흉내: 안 닿는 물체는 reach 에서 빠지고 ({"reach": {}}), /ts/arm/objects 목록에도 없음 (counts·seen 에만 있음)
                reach = {i: r for i, r in reach.items() if r.get('ok')}
                self.objs_omit = {i for i in seen if i not in reach}
            print('[fake] scan: %s' % {i: (r['ok'], r['along_x_m'], r['along_x_to_taught_m'], r['side_m']) for i, r in reach.items()})
            res = {'id': req['id'], 'cmd': 'scan', 'ok': True, 'seen': list(seen), 'reach': reach,
                   'counts': {k: sum(1 for o in seen.values() if o['kind'] == k) for k in set(o['kind'] for o in seen.values())}}
            fail, need = False, None
        else:
            T = float(os.environ.get('FAKE_PICK_S', '17'))
            o = self.hobjs.get(req['object_id'])
            fail, need = True, None
            key = ('pick', o['obj'] if o else None)
            if key in self.fail:
                self.fail.discard(key)
                why = '일부러 실패'
            elif o is None or o['state'] != 'seen':
                why = '모르는 물체 id %s' % req['object_id']
            else:
                r = self.reach_of(o['p'])
                if r['ok']:
                    fail, why = False, None
                    o.update(state='held', where='gripper')
                    self.gets.append({'id': req['object_id'], 'side': self.holder_side_name(), 'scans_before': self.n_scan})
                else:
                    why = '팔이 닿지 않음 (가짜)'
                    need = {'along_x_m': r['along_x_m'], 'along_x_to_taught_m': r['along_x_to_taught_m'],
                            'target_base_xy': list(dr.compose(dr.inv(self.true), (o['p'][0], o['p'][1], 0.0))[:2])}
                    self.n_need += 1
            print('[fake] get %s: %s' % (req['object_id'], why or '쥠'))
            res = {'id': req['id'], 'cmd': 'get', 'ok': not fail, 'held': not fail, 'why': why}
            if need:
                res['need_move'] = need
            if not fail:
                ev = self.events

                def emit(ph, at):
                    def f():
                        time.sleep(at)
                        ev.append({'id': req['id'], 'phase': ph, 't': time.time(), 'held': True})
                    threading.Thread(target=f, daemon=True).start()
                for ph, at in (('held', 0.6), ('grasped', 0.75), ('clear', 0.8)):
                    emit(ph, at * T)

        def done():
            time.sleep(T)
            if req['cmd'] == 'get':
                self.holding = None if fail else self.hobjs[req['object_id']]['obj']
            Tw = dr.compose(self.odom, dr.inv(self.true))      # 참 세상 -> odom (팔 목록은 odom)
            self.objs_msg = (time.time(), {'objects': [{'id': i, 'kind': o['kind'], 'state': o['state'], 'where': o['where'],
                                                        'xyz': list(dr.compose(Tw, (float(o['p'][0]), float(o['p'][1]), 0.0))[:2]) + [0.17]}
                                                       for i, o in self.hobjs.items() if i not in getattr(self, 'objs_omit', set())]})
            bz = float(os.environ.get('FAKE_ARM_BUSY_AFTER_SCAN', '0') or 0)
            if (req['cmd'] == 'scan' or os.environ.get('FAKE_ARM_BUSY_AFTER_ALL') == '1') and bz > 0:
                # 실물 11/23 15:08: scan 결과를 낸 뒤에도 팔이 접는 동안 busy (실행기가 바로 주행하면 '팔이 움직이는 중' 으로 중단했음)
                self.busy_until = time.time() + bz
                print('[fake] scan 결과 뒤 팔이 %.1f s 더 busy (접는 중)' % bz)
                if os.environ.get('FAKE_ARM_ALARM_AFTER_SCAN') == '1':
                    self.arm = dict(self.arm, alarm={'state': 'alarm', 'reasons': ['temp_stop dxl12 56C']})
            self.vis = res
        threading.Thread(target=done, daemon=True).start()

    def arm_events(self, rid):
        return [e for e in list(self.events) if e.get('id') == rid]

    def arm_stop(self):
        print('[fake] /ts/arm/stop')

    def say(self, text):
        print('[fake] say: %s' % text)

    def stop_requested(self):
        """FAKE_STOP='초,초' : 시작 뒤 그 초(가짜)에 /ts/demo/stop (clear_stop 까지 True)."""
        now = time.time() - self.t_start
        for k, x in enumerate(x for x in os.environ.get('FAKE_STOP', '').split(',') if x.strip()):
            if ('stop', k) not in self.orders_sent and now >= float(x):
                self.orders_sent.add(('stop', k))
                self._stop_flag = True
                print('[fake] /ts/demo/stop (%.1f s)' % now, flush=True)
        return bool(getattr(self, '_stop_flag', False))

    # 주문·상태 (serve --fake): FAKE_ORDER 는 2 s 뒤에, FAKE_ORDER2 는 실행 중 40 s 뒤에 (거절 확인)
    def fake_goals(self):
        """FAKE_GOALS='x,y,deg[,frame[,초]];...' -> [(초, frame, x, y, yaw)]. frame 기본 map (출발 자리 틀), 초 기본 20 s(가짜) 마다 하나.
        frame odom 의 x, y, deg 는 가짜 odom 틀 그대로 (/ts/nav/goal frame_id 'odom' 처럼)."""
        out = []
        for k, g in enumerate(g for g in os.environ.get('FAKE_GOALS', '').split(';') if g.strip()):
            f = [v.strip() for v in g.split(',')]
            at = float(f[4]) if len(f) > 4 and f[4] else 20.0 * k
            out.append((at, f[3] if len(f) > 3 and f[3] else 'map', float(f[0]), float(f[1]), math.radians(float(f[2]))))
        return out

    def next_goal(self):
        """FAKE_GOALS 목표를 그 시각에 하나씩 (/ts/nav/goal). goto 는 다 보내고 (마지막 + 80 s) 뒤 끝냄."""
        gs = self.fake_goals()
        now = time.time() - self.t_start
        sent = getattr(self, '_goals_sent', 0)
        if sent < len(gs) and now >= gs[sent][0]:
            self._goals_sent = sent + 1
            at, frame, x, y, yaw = gs[sent]
            print('[fake] /ts/nav/goal %s (%.2f, %.2f, %+.0f°) (%.1f s)' % (frame, x, y, math.degrees(yaw), now), flush=True)
            return (time.time(), frame, x, y, yaw)
        if sent >= len(gs) and gs and now > gs[-1][0] + 80.0:
            r = getattr(self, 'runner', None)
            if r is not None:
                r._goto_quit = True
        return None

    def nav_status(self, js):
        """/ts/nav/goal/status (실물 RosIO 와 같은 JSON). 시험이 nav_statuses 로 확인."""
        d = json.loads(js)
        key = (d['state'], d['t'])
        if self.nav_statuses and (self.nav_statuses[-1]['state'], self.nav_statuses[-1]['t']) == key:
            self.nav_statuses[-1]['n'] += 1            # 1 Hz 다시 보내기 (같은 JSON): 몇 번인지만 셈
            self.nav_statuses[-1]['t_last'] = round(time.time(), 2)
            if out_ := os.environ.get('FAKE_NAV_OUT'):
                with open(out_, 'w') as f_:
                    json.dump(self.nav_statuses, f_, ensure_ascii=False)
            return
        d['n'], d['t_last'] = 1, d['t']
        d['true'] = [round(float(v), 3) for v in self.true[:2]] + [round(math.degrees(self.true[2]), 1)]
        d['odom'] = [round(float(v), 3) for v in self.odom[:2]] + [round(math.degrees(self.odom[2]), 1)]
        r = getattr(self, 'runner', None)
        if r is not None:                          # 실행기 틀 자세 (map 목표 도착 확인용, 실물 JSON 에는 없음)
            q = dr.compose(r.anchor, self.odom)
            d['pose'] = [round(float(q[0]), 3), round(float(q[1]), 3), round(math.degrees(q[2]), 1)]
            d['nav2'] = r.nav2 is not None
        self.nav_statuses.append(d)
        print('[fake] /ts/nav/goal/status %s  (odom %s, 참 %s)' % (js, d['odom'], d['true']), flush=True)
        out = os.environ.get('FAKE_NAV_OUT')
        if out:
            with open(out, 'w') as f_:
                json.dump(self.nav_statuses, f_, ensure_ascii=False)

    def next_order(self):
        now = time.time() - self.t_start
        for k, at in (('FAKE_ORDER0', 1.0), ('FAKE_ORDER', 2.5), ('FAKE_ORDER2', 40.0)):
            v = os.environ.get(k)
            if v and k not in self.orders_sent and now >= at:
                self.orders_sent.add(k)
                print('[fake] /ts/order "%s"' % v, flush=True)
                return v
        return None

    def next_assign(self, rn=None):
        """FAKE_ASSIGN=swap: 실행기가 식탁 둘을 등록한 뒤 (40 s 넘어서) '리드' 가 앱에서 번호를 바꿔 지정
        (참 2번 식탁(=식기함에서 먼 쪽을 만든 것)을 1번으로). 실행기가 붙인 id 를 참 위치로 찾아 보낸다."""
        if rn is not None:
            self.rn_ref = rn
        if os.environ.get('FAKE_ASSIGN') != 'swap' or self.assign_sent or rn is None or time.time() - self.t_start < 40:
            return None
        tabs = {v.get('uid'): np.asarray(v['center'], float) for v in rn.reg.values() if v.get('kind') == 'table' and v.get('uid')}
        if len(tabs) < 2:
            return None
        near = lambda key: min(tabs, key=lambda u: float(np.linalg.norm(tabs[u] - np.asarray(self.W[key][0]))))
        a = {'table1': near('table2'), 'table2': near('table')}
        if a['table1'] == a['table2']:
            return None
        self.assign_sent = True
        self.num_map = {1: 'table2', 2: 'table'}
        print('[fake] /ts/demo/assign %s' % json.dumps(a), flush=True)
        return json.dumps(a)

    def serve_done(self, n_runs):
        gs = self.fake_goals()
        if gs:                                     # 목표 시험: 다 보내고 끝 상태가 목표 수만큼 + (주문·배달이 있으면 그것도 끝)
            fin = [d for d in self.nav_statuses if d['state'] != 'going']
            if getattr(self, '_goals_sent', 0) < len(gs) or len(fin) < len(gs):
                return False
            if not (os.environ.get('FAKE_FETCH') or os.environ.get('FAKE_ORDER')):
                return True
        if os.environ.get('FAKE_FETCH'):
            n = len([x for x in os.environ['FAKE_FETCH'].split(';') if '|' in x])
            return len([k for k in self.orders_sent if isinstance(k, tuple)]) >= n and n_runs >= int(os.environ.get('FAKE_SERVE_RUNS', '1'))
        return n_runs >= 1

    def status(self, js):
        self.statuses.append(js)
        if len(self.statuses) == 1 or '"seq": ' in js and json.loads(js).get('step') != getattr(self, '_last_step', None):
            print('[fake] /ts/demo/status %s' % js, flush=True)
            self._last_step = json.loads(js).get('step')

    def clear_stop(self):
        self._stop_flag = False

    def scene(self, js):
        self.last_scene = js
        if not getattr(self, '_scene_shown', False) and '"furniture": [{' in js:
            print('[fake] /ts/demo/scene %s' % js[:400], flush=True)
            self._scene_shown = True

    def snap(self, path):
        return False

    def wrist_files(self, rid, dst):
        return []

    def holder_err(self):
        """참: 식기함 판 기준 LIMO (가장 가까운 옆면: 간격 = 바퀴 바깥 ~ 그 옆면, 앞뒤 = 옆면 가운데 기준, 각도 = 그 옆면과).
        네 옆면 (리드 11/22) 어디든: 긴 옆면이면 판 긴 변, 짧은 옆면이면 끝면 기준."""
        c, y = self.W['holder']
        rel = dr.compose(dr.inv((c[0], c[1], y)), self.true)
        if abs(rel[1]) - HOLDER_TRUE[1] / 2 >= abs(rel[0]) - HOLDER_TRUE[0] / 2:      # 긴 옆면 쪽
            yaw = math.degrees(dr.yaw_near(rel[2], 0.0, math.pi))
            return {'gap': round(abs(rel[1]) - HOLDER_TRUE[1] / 2 - 0.11, 4), 'along': round(rel[0], 4), 'yaw': round(yaw, 2)}
        yaw = math.degrees(dr.yaw_near(rel[2], math.pi / 2, math.pi) - math.pi / 2)
        return {'gap': round(abs(rel[0]) - HOLDER_TRUE[0] / 2 - 0.11, 4), 'along': round(rel[1], 4), 'yaw': round(yaw, 2)}

    def holder_side_name(self):
        """참: LIMO 가 식기함 어느 옆면에 있나 (첫 scan 틀): near = 처음 선 긴 옆면, far = 반대 긴 옆면, front/back = 짧은 옆면 (u +/-)."""
        c, u, n = self.hframe
        d = np.asarray(self.true[:2]) - c
        du, dn = float(d @ u), float(d @ n)
        if abs(dn) - HOLDER_TRUE[1] / 2 >= abs(du) - HOLDER_TRUE[0] / 2:
            return 'near' if dn > 0 else 'far'
        return 'front' if du > 0 else 'back'

    def set_seat(self, base):
        """참 자리 변 (tableN_seatM): 변 가운데 T_MID, 바깥 T_N, 안쪽 T_IN, 손님 오른쪽 T_R."""
        m_ = dr.SEAT_RE.match(base)
        n, seat = (int(m_.group(1)), int(m_.group(2))) if m_ else (1, 1)
        key = self.num_map.get(n, 'table')
        rn = getattr(self, 'rn_ref', None)
        if rn is not None and rn.reg.get(dr.table_key(n)):          # 실행기가 n번이라 부르는 식탁 = 그 등록 위치에 가장 가까운 참 식탁
            c = np.asarray(rn.reg[dr.table_key(n)]['center'], float)
            key = min(('table', 'table2'), key=lambda k: float(np.linalg.norm(np.asarray(self.W[k][0]) - c)))
        t = {'center': self.W[key][0], 'yaw': self.W[key][1], 'dims': list(TABLE_TRUE)}
        mr = merged_rect(self.W)
        if mr is not None:                     # 붙은 식탁: 큰 직사각형의 긴 변 자리 (이음새 비킴)
            t = {'center': mr[0], 'yaw': mr[1], 'dims': list(mr[2]), 'merged': True, 'low_half': list(self.W['table'][0])}
        mid, n_out, L = dr.seat_sides(t, np.asarray(self.W['holder'][0]))[seat]
        if mr is not None:
            mid = mid + dr.seam_shift(self.cfg, t, mid, n_out)
        self.cur_seat = base
        self.T_MID, self.T_N = mid, n_out
        self.T_IN = -n_out
        self.T_R = np.array([self.T_IN[1], -self.T_IN[0]])

    def true_gap(self):
        """지금 LIMO 와 자리 변: (간격 m = 바퀴 바깥 ~ 면, LIMO 위치의 면 따라 값 (LIMO 앞 방향), 면과 각도 °)."""
        p = np.array(self.true[:2])
        lat = float((p - self.T_MID) @ self.T_N)
        h = np.array([math.cos(self.true[2]), math.sin(self.true[2])])
        side_dir = np.array([self.T_N[1], -self.T_N[0]])
        yaw = math.degrees(dr.yaw_near(self.true[2], math.atan2(side_dir[1], side_dir[0]), math.pi) - math.atan2(side_dir[1], side_dir[0]))
        return lat - 0.11, float((p - self.T_MID) @ h), yaw

    def parked(self, name):
        arm_x = float(self.cfg['layout']['arm_x'])
        if name.startswith('table'):
            self.set_seat(dr.base_name(name))
            g, a, yaw = self.true_gap()
            it = dr.item_of(name)
            uv = self.cfg['items'][it]['uv'] if it else [0.0, 0.0]
            obj = self.T_MID + uv[0] * self.T_R + uv[1] * self.T_IN           # 그 물건 놓을 참 자리
            h = np.array([math.cos(self.true[2]), math.sin(self.true[2])])
            along_err = float((obj - np.array(self.true[:2])) @ h) - arm_x      # 물건이 팔 앞(arm_x)에서 앞뒤로 얼마나
            self.parks.append({'name': name, 'gap': g, 'along_err': along_err, 'yaw': yaw})
            print('[fake] %s 참 주차: 간격 %.1f cm (목표 3), 물건 앞뒤 %+.1f cm, 각도 %+.2f°' % (name, g * 100, along_err * 100, yaw))
        else:
            e = self.holder_err()
            self.parks.append({'name': name, 'gap': e['gap'], 'along_err': e['along'], 'yaw': e['yaw'],
                               'side': self.holder_side_name() if getattr(self, 'hframe', None) is not None else 'near'})
            print('[fake] %s 참 주차: 간격 %.1f cm (목표 3), 판 가운데 기준 앞뒤 %+.1f cm, 각도 %+.2f°' % (name, e['gap'] * 100, e['along'] * 100, e['yaw']))

    def placed(self, it, pl):
        p = self.placed_true.pop('_last', None)
        if p is None:
            return
        uv = self.cfg['items'][it]['uv']
        ideal = self.T_MID + uv[0] * self.T_R + uv[1] * self.T_IN
        e = p - ideal
        inset = float((p - self.T_MID) @ self.T_IN)
        g, a, yaw = self.true_gap()
        self.placed_true['%s@%s' % (it, self.cur_seat)] = {'err_u': float(e @ self.T_R), 'err_v': float(e @ self.T_IN), 'inset': inset, 'gap': g, 'yaw': yaw}
        print('[fake] %s 놓인 자리 (%s): 배치 오차 손님 좌우 %+.1f cm, 안쪽 %+.1f cm, 가장자리에서 %.1f cm (간격 %.1f cm)' % (
            it, self.cur_seat, 100 * e @ self.T_R, 100 * e @ self.T_IN, 100 * inset, 100 * g))

    def report(self, rn):
        print('\n[fake] ===== 1명 자리 결과 (씨앗 %d, 시계 %.0f 배, 시간은 가짜 세상 초) =====' % (SEED, time.k))
        print('| 물건 | 결과 | 식기함 주차 s | 집기 s | 식탁 주차 s | 놓기 s | 물건 전체 s | 참 간격 cm | 배치 오차 좌우/안쪽 cm | 가장자리에서 cm |')
        print('|---|---|---|---|---|---|---|---|---|---|')
        items = getattr(rn, 'items_done', [])
        tno = int(rn.st.get('table', 1))
        for r in items:
            p = self.placed_true.get('%s@table%d_seat%d' % (r['item'], tno, int(r.get('seat', 1))))
            p = p if isinstance(p, dict) else {}
            print('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
                r['item'], '성공' if r.get('ok') else '실패: %s' % r.get('why'), r.get('holder_s', '-'), r.get('pick_s', '-'),
                r.get('table_s', '-'), r.get('place_s', '-'), r.get('s', '-'),
                '%.1f' % (100 * p['gap']) if p else '-', '%+.1f / %+.1f' % (100 * p['err_u'], 100 * p['err_v']) if p else '-',
                '%.1f' % (100 * p['inset']) if p else '-'))
        js = self.J.summary()
        print('[fake] 전체 %.0f s, 판별 %s' % (time.time() - rn.t0, js))
        print('[fake] 식기함·식탁과 가장 가까웠던 몸 거리 %.1f cm (0 이하 = 닿음)' % (100 * self.min_clear))
        for k in self.parks:
            print('[fake] 주차 %s' % {kk: (round(v * 100, 1) if kk in ('gap', 'along_err') else (round(v, 2) if isinstance(v, float) else v))
                                     for kk, v in k.items()})
        out = os.environ.get('FAKE_OUT')
        if out:
            reg = {k: {kk: v[kk] for kk in ('center', 'yaw')} for k, v in rn.reg.items()}
            with open(out, 'w') as f:
                n_need = len(rn.c['objects']) * int(rn.st.get('people', 1))
                json.dump({'seed': SEED, 'ok': all(r.get('ok') for r in items) and len(items) == n_need and
                           not any(r.get('stage') == 'abort' for r in rn.results),
                           'table_no': tno, 'people': int(rn.st.get('people', 1)), 'assign': self.assign_sent, 'numbering': rn.numbering, 'layout_ok': bool(self.W.get('ok', True)),
                           'layout_why': self.W.get('why', ''), 'layout_type': self.W.get('type', ''), 'state': rn.st.get('state'),
                           'bad_seats': getattr(rn, 'bad_seats', []), 'last_status': rn.st.get('message'),
                           'items': [{k: v for k, v in r.items() if k != 'plan'} for r in items],
                           'placed': {k: v for k, v in self.placed_true.items() if isinstance(v, dict)},
                           'parks': self.parks, 'judge': js, 'min_clear': self.min_clear, 'total_s': time.time() - rn.t0,
                           'abort': [r.get('why') for r in rn.results if r.get('stage') == 'abort'],
                           'world': {'holder': [list(map(float, self.W['holder'][0])), self.W['holder'][1]],
                                     'table': [list(map(float, self.W['table'][0])), self.W['table'][1]],
                                     'table2': [list(map(float, self.W['table2'][0])), self.W['table2'][1]], 'start': list(self.W['start'])},
                           'reg': reg, 'obj_off': self.obj_off, 'gets': self.gets, 'n_scan': self.n_scan,
                           'holder_parks': [k for k in self.parks if k['name'] == 'holder'],
                           'holder_goals': self.holder_goals(rn), 'holder_sw': self.holder_goals(rn, 'sw'), 'need_move': self.n_need, 'map_mode': self.map_mode,
                           'moved': self.W.get('moved'), 'clutter': self.W.get('clutter', 'stress'), 'merged_reg': any(v.get('merged') for v in rn.reg.values())}, f, ensure_ascii=False, default=float)

    @staticmethod
    def holder_goals(rn, what='rel'):
        """실행기가 고른 식기함 옆면 순서 (events 의 holder_side: rel 0 처음 = near, 1 = front, 2 = far, 3 = back) 와 묶은 순서.
        what='sw' 면 그때 판 쪽 (left / right, pick.allow_right)."""
        out = []
        try:
            with open(rn.fev.name) as f:
                for ln in f:
                    e = json.loads(ln)
                    if e.get('kind') == 'holder_side':
                        out.append(['near', 'front', 'far', 'back'][int(e['rel'])] if what == 'rel' else ('left' if float(e.get('sw', 1.0)) > 0 else 'right'))
        except (OSError, ValueError, AttributeError):
            pass
        return out

    def close(self):
        self.running = False
        e = self.holder_err()
        print('[fake] 끝난 참 자세: 출발점에서 %.1f cm' % (100 * math.hypot(self.true[0] - self.W['start'][0], self.true[1] - self.W['start'][1])))


def bench(n, seed=100):
    """판별기만 시험: 무작위 배치 + 무작위 LIMO 자세 (물체·의자와 안 겹치게, 물체에서 0.3~3 m) n 장."""
    cfg = dr.load_yaml(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'demo_runner.yaml'))
    spec = dr.geo_spec(cfg)
    rng = np.random.default_rng(seed)
    J = Judge()
    k = 0
    while k < n:
        W = make_world(rng)
        for _ in range(10):
            pose = (rng.uniform(0, AREA[0]), rng.uniform(0, AREA[1]), rng.uniform(-math.pi, math.pi))
            P = np.array(pose[:2])
            ok = True
            for key, dims in (('holder', HOLDER_TRUE), ('table', TABLE_TRUE), ('table2', TABLE_TRUE)):
                c, y = W[key]
                if dr.seg_hits_rect(P, P + np.array([1e-6, 0.0]), c, y, dims, 0.25):
                    ok = False
            if any(np.linalg.norm(P - np.array(c)) < 0.3 for c, _ in W['legs']) or not ok:
                continue
            tt = float(rng.uniform(0, 1000))
            r = np.asarray(ray_scan(W, pose, rng=rng, t=tt))
            a = -math.radians(FOV) + math.radians(INC) * np.arange(len(r))
            det = gd.detect(float(a[0]), float(a[1] - a[0]), r, 0.103, spec)
            J.judge(W, pose, det, tt)
            k += 1
    s = J.summary()
    print(json.dumps(s, ensure_ascii=False, indent=1))
    return s


DEPTH_SCENES = [
    # (이름, 기대 (True = 멈춰야), 바닥, {가구: (가운데, 방향°)}, 설명). LIMO 는 (0, 0) 에서 +x 를 봄, 앞면 x = 0.161
    ('live_1119_bright_floor', False, 'bright', {'table': ((2.42, 0.11), 98), 'holder': ((0.87, 1.01), 99)},
     '11/19 실물 출발 자리 재현: 앞 2.4 m 식탁, 왼쪽 식기함, 밝은 바닥 0.8~2.6 m 깊이 0'),
    ('bright_floor_empty', False, 'bright', {}, '빈 바닥 (밝은 바닥 깊이 0)'),
    ('bright_floor_table_1m', False, 'bright', {'table': ((1.30, 0.0), 0)}, '앞 면까지 0.81 m 식탁 (검사 거리 0.6 m 밖)'),
    ('skirt_front_0.40', True, 'normal', {'holder': ((0.161 + 0.40 + 0.195, 0.0), 90)}, '검은 스커트 정면 0.40 m'),
    ('skirt_front_0.40_bright', True, 'bright', {'holder': ((0.161 + 0.40 + 0.195, 0.0), 90)}, '검은 스커트 정면 0.40 m + 밝은 바닥'),
    ('skirt_front_0.25_bright', True, 'bright', {'table': ((0.161 + 0.25 + 0.3255, 0.0), 0)}, '검은 식탁 스커트 정면 0.25 m + 밝은 바닥'),
    ('skirt_graze_15deg_bright', True, 'bright', {'holder': ((0.161 + 0.45 + 0.30, 0.10), 15)},
     '검은 스커트 긴 변이 진행 방향과 15° (라이다 반사 거의 없음) 0.45 m + 밝은 바닥'),
    ('skirt_too_close_0.10', True, 'bright', {'holder': ((0.161 + 0.10 + 0.195, 0.0), 90)}, '검은 스커트 0.10 m (깊이 최소 거리 안)'),
    # 라이다가 검은 스커트를 하나도 못 본 경우 (이 검사를 둔 까닭): 깊이만으로 멈춰야 함
    ('skirt_front_0.40_bright_nolidar', True, 'bright', {'holder': ((0.161 + 0.40 + 0.195, 0.0), 90)}, '스커트 0.40 m, 라이다 못 봄'),
    ('skirt_front_0.55_bright_nolidar', True, 'bright', {'holder': ((0.161 + 0.55 + 0.195, 0.0), 90)}, '스커트 0.55 m, 라이다 못 봄'),
    ('skirt_graze_15deg_bright_nolidar', True, 'bright', {'holder': ((0.161 + 0.45 + 0.30, 0.10), 15)}, '비스듬한 스커트 0.45 m, 라이다 못 봄'),
    ('skirt_too_close_0.10_nolidar', True, 'normal', {'holder': ((0.161 + 0.10 + 0.195, 0.0), 90)}, '스커트 0.10 m, 라이다 못 봄'),
    # 스커트 없는 검은 상판 + 종이컵 다리 (11/19 실물 15:09). _sidewall = 주차 계획대로 판 옆을 나란히 가는 중 (side_wall 왼쪽 0.14)
    ('noskirt_alongside_gap3_sidewall', False, 'normal', {'holder': ((0.161 + 0.20, 0.14 + 0.195), 0), 'noskirt': 1},
     '판 옆 간격 3 cm 로 나란히 (계획대로): 지나가야 함'),
    ('noskirt_intrude_5cm_sidewall', True, 'normal', {'holder': ((0.161 + 0.20, 0.09 + 0.195), 0), 'noskirt': 1},
     '판이 몸 안쪽으로 2 cm 들어옴 (닿음): 멈춰야 함'),
    ('noskirt_ahead_0.30', True, 'normal', {'holder': ((0.161 + 0.30 + 0.295, 0.0), 0), 'noskirt': 1}, '판 끝면이 앞 0.30 m'),
    # 판 옆에 붙어 들어가기 (11/19 16:05): 판 끝이 앞 0.09 m, 간격 3 cm. _entry = 등록 직사각형 안 점은 앞 장애물에서 뺌 (blocked 와 같음)
    ('entry_beside_end_sidewall_entry', False, 'normal', {'holder': ((0.161 + 0.09 + 0.295, 0.14 + 0.195), 0), 'noskirt': 1, 'mixed': 1},
     '판 끝 옆으로 들어가기 (모서리 끝점 섞인 빔이 직사각형 안 1.5 cm): 지나가야 함'),
    ('entry_new_object_sidewall_entry', True, 'normal', {'holder': ((0.161 + 0.09 + 0.295, 0.14 + 0.195), 0), 'noskirt': 1, 'leg': (0.161 + 0.25, -0.02)},
     '판 옆으로 들어가는데 앞 0.25 m 에 새 물체 (의자 다리): 멈춰야 함'),
    ('entry_board_inside_body_sidewall_entry', True, 'normal', {'holder': ((0.161 + 0.09 + 0.295, 0.07 + 0.195), 0), 'noskirt': 1, 'reg_dy': 0.07},
     '등록보다 판이 7 cm 몸 쪽 (16:05 본체 사진): 등록 직사각형 밖이라 멈춰야 함'),
]


def depth_scenes(verbose=True):
    """깊이 '검은 물체' 검사 장면 시험 (주행 없음): 장면마다 깊이를 그리고 라이다를 쏴서 dr.depth_obstacle 이 기대대로 멈추나.
    예전 규칙(빈칸 비율만)도 같이 적는다."""
    cfg = dr.load_yaml(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'demo_runner.yaml'))
    cfg['lidar_x'] = 0.103
    rng = np.random.default_rng(7)
    fx, cx, fy, cy = FAKE_K[0], FAKE_K[2], FAKE_K[4], FAKE_K[5]
    res = []
    for name, expect, floor, furn, note in DEPTH_SCENES:
        W = {'legs': [], 'people': []}
        far = {'holder': ((30.0, 30.0), 0), 'table': ((30.0, 35.0), 0), 'table2': ((30.0, 40.0), 0)}
        for k in ('holder', 'table', 'table2'):
            c, yd = furn.get(k, far[k])  # noqa
            W[k] = (np.array(c, float), math.radians(yd))
        if furn.get('noskirt'):
            set_noskirt(W)
        if furn.get('leg'):
            W['legs'] = [(np.array(furn['leg'], float), 0.012)]
        pose = (0.0, 0.0, 0.0)
        z = render_depth(W, pose, 0.0, floor=floor, rng=rng)
        r = np.asarray(ray_scan(W, pose, rng=rng, t=0.0))
        a = -math.radians(FOV) + math.radians(INC) * np.arange(len(r))
        ok = (r > 0.05) & (r < 3.0)
        P = np.stack([0.103 + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        if name.endswith('_nolidar'):
            P = np.zeros((0, 2))
        sw = (1.0, 0.14) if ('_sidewall' in name) else None
        rect = None
        if furn.get('mixed'):   # 판 끝 모서리 끝점이 섞인 빔 (직사각형 안 1.5 cm)
            hc = np.asarray(W['holder'][0])
            P = np.vstack([P, [[hc[0] - 0.295 + 0.01, 0.14 + 0.195 - 0.195 - 0.015 + 0.0], [hc[0] - 0.295 + 0.02, 0.125]]])
        if name.endswith('_entry'):
            hc, hy = W['holder']
            rect = ((float(hc[0]), float(hc[1]) + float(furn.get('reg_dy', 0.0))), float(hy), list(HOLDER_TRUE))   # 등록 직사각형
        if sw is not None:      # 실행기 blocked() 와 같이 라이다 점도 판 면 바깥은 뺌
            P = P[~(P[:, 1] * sw[0] > max(0.115, sw[1] - 0.025))]
            if rect is not None:
                P = P[~dr.in_rect(P, *rect, pad=0.02)]
        why = dr.depth_obstacle(z, FAKE_K, cfg, near_pts=P, side_wall=sw, ignore_rect=rect)
        win = z[int(cy - cfg['depth_hole_rows'][0]):int(cy + cfg['depth_hole_rows'][1]), int(cx - cfg['depth_hole_cols']):int(cx + cfg['depth_hole_cols'])]
        old = float((win == 0).mean()) > float(cfg['depth_hole_frac'])
        new = why is not None
        res.append({'scene': name, 'expect_stop': expect, 'stop': new, 'pass': new == expect, 'old_rule_stop': old,
                    'hole_frac': round(float((win == 0).mean()), 2), 'why': why, 'note': note})
        if verbose:
            print('%-28s %s  기대 %-4s 결과 %-4s (예전 규칙 %-4s, 빈칸 %2.0f%%)  %s' % (
                name, '통과' if new == expect else '실패', '멈춤' if expect else '지남', '멈춤' if new else '지남',
                '멈춤' if old else '지남', 100 * float((win == 0).mean()), why or ''))
    return res


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'depth':
    R = depth_scenes()
    sys.exit(0 if all(x['pass'] for x in R) else 1)
if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'bench':
    bench(int(sys.argv[2]) if len(sys.argv) > 2 else 500)


# ---- 식기함 네 옆면 (리드 11/22) 시험
def sides_unit(verbose=True):
    """옆면 고르기 순수 계산 시험 (주행 없음): 구역 나누기, 짧은 옆면 앞뒤 자르기, 막힌 옆면 -> 다음 옆면, 같은 옆면끼리 묶기.
    식기함 60 x 40 (등록 치수), 가운데 (0, 0), 긴 변 +x. 옆면 번호: 0 = +x 짧은, 1 = +y 긴, 2 = -x 짧은, 3 = -y 긴."""
    cfg = dr.load_yaml(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'demo_runner.yaml'))
    P = cfg['pick']
    h = {'center': [0.0, 0.0], 'yaw': 0.0, 'dims': [0.60, 0.40]}
    S = dr.holder_sides(h, 1.0)
    c = np.zeros(2)
    res = []

    def chk(name, got, want):
        res.append((name, got == want))
        if verbose:
            print('%-46s %s  기대 %s, 결과 %s' % (name, '통과' if got == want else '실패', want, got))
    chk('옆면 길이 (짧은 0.40, 긴 0.60)', [round(sd['L'], 2) for sd in S], [0.4, 0.6, 0.4, 0.6])
    chk('판이 LIMO 왼쪽 (f 를 왼쪽으로 돌리면 판 쪽)', all(abs(float(np.array([-sd['f'][1], sd['f'][0]]) @ sd['u']) + 1) < 1e-9 for sd in S), True)
    for nm, p, k in (('구역: 긴 옆면 -y', (0.05, -0.15), 3), ('구역: 긴 옆면 +y', (-0.05, 0.15), 1), ('구역: 짧은 옆면 +x', (0.25, 0.0), 0),
                     ('구역: 짧은 옆면 -x', (-0.25, 0.02), 2), ('구역: 사다리꼴 안 (0.15, 0.12)', (0.15, 0.12), 1),
                     ('구역: 삼각형 안 (0.24, 0.10)', (0.24, 0.10), 0), ('구역: 사다리꼴 안 (0.18, -0.14)', (0.18, -0.14), 3)):
        chk(nm, dr.zone_side(S, c, p), k)
    chk('s 한계: 긴 0.20 / 짧은 0.10', [round(dr.side_s_lim(sd, P), 2) for sd in S], [0.1, 0.2, 0.1, 0.2])
    r = dr.side_reach(S[0], c, (0.25, 0.17), P)
    chk('짧은 옆면: 앞뒤 0.17 -> s 0.10 으로 자르고 안 닿음', (r[1], round(r[2], 2)), (False, 0.1))
    P2 = dict(P, reach_along_m=0.02)
    chk('짧은 옆면 앞뒤가 안 되면 다음 옆면 (긴 옆면)', [k for k, _ in dr.side_candidates(S, c, (0.25, 0.08), P2, taught_x=-0.06)], [1])
    chk('구역 옆면이 먼저', [k for k, _ in dr.side_candidates(S, c, (0.24, 0.07), P)][:1], [0])
    chk('구역 옆면이 막히면 다음 옆면', [k for k, _ in dr.side_candidates(S, c, (0.24, 0.07), P, blocked={0})], [1])
    chk('모두 막히면 후보 없음', dr.side_candidates(S, c, (0.24, 0.07), P, blocked={0, 1}), [])
    jobs = [('plate', [(0.0, -0.15)]), ('cup', [(0.0, 0.15)]), ('spoon', [(0.1, -0.15)]), ('chopsticks', [(-0.1, 0.15)])]
    chk('묶기: 지금 옆면 3 에서 되는 것 먼저', [k for k, _ in dr.plan_side_order(jobs, S, c, P, 3)], ['plate', 'spoon', 'cup', 'chopsticks'])
    chk('묶기: 지금 옆면 1 이면 1 쪽 먼저', [k for k, _ in dr.plan_side_order(jobs, S, c, P, 1)], ['cup', 'chopsticks', 'plate', 'spoon'])
    chk('묶기: 옆면 바꾸기 1 번', [s_ for _, s_ in dr.plan_side_order(jobs, S, c, P, 3)], [3, 3, 1, 1])
    chk('묶기: 위치 모르는 물건은 맨 뒤', [k for k, _ in dr.plan_side_order(jobs[:2] + [('spoon', [])], S, c, P, 1)], ['cup', 'plate', 'spoon'])
    return res


HOLDER4 = [
    # (이름, FAKE_CUPS, 더할 환경, 물건, 기대 고른 옆면 순서 (식기함에 설 때마다), 기대 쥔 것 (물체 id 앞부분, 그때 옆면))
    # 옆면 이름 = 첫 scan 틀: near = 처음 선 긴 옆면, far = 반대 긴 옆면, front/back = 짧은 옆면 (처음 자리에서 LIMO 앞 / 뒤 쪽 끝)
    ('zone_near', '0.10:0.24', {}, 'cup', ['near'], [('paper_cup', 'near')]),
    ('zone_far', '0.0:0.48', {}, 'cup', ['near', 'far'], [('paper_cup', 'far')]),
    ('zone_front', '0.25:0.335', {}, 'cup', ['near', 'front'], [('paper_cup', 'front')]),
    ('zone_back', '-0.25:0.335', {}, 'cup', ['near', 'back'], [('paper_cup', 'back')]),
    # 짧은 옆면(front) 구역이지만 처음 긴 옆면에서 옆면 따라 옮겨 서면 닿음 -> 다른 옆면으로 안 가고 그 자리에서 집음.
    #   닿는 경계라 옮긴 양이 작으면 (11/24 가짜 4 판 중 1 판, s +0.15) 안 닿음 -> 간격 다시 줄이기는 뺐으므로 (11/24 리드) 짧은 옆면으로 감
    ('current_side_reach', '0.18:0.27', {}, 'cup', ['near'], [('paper_cup', 'near')]),
    # front 구역 (반대 긴 옆면 가까이, 모서리): 짧은 옆면 양쪽에 의자 -> 다음으로 가까운 far 긴 옆면. 의자 없으면 front.
    #   모서리 물체는 긴 옆면에서 앞뒤 s 한계를 2~3 cm 넘으므로 앞뒤 허용 10 cm 인 팔로 (가짜 팔 FAKE_ARM_REACH 와 실행기 reach_along_m 을 같이)
    ('blocked_next_side', '0.23:0.45', {'FAKE_HOLDER_CHAIR': '0.80:0,-0.80:0', 'FAKE_ARM_REACH': '0.10', 'FAKE_PICK': 'reach_along_m=0.10'},
     'cup', ['near', 'far'], [('paper_cup', 'far')]),
    ('blocked_none', '0.23:0.45', {'FAKE_ARM_REACH': '0.10', 'FAKE_PICK': 'reach_along_m=0.10'}, 'cup', ['near', 'front'], [('paper_cup', 'front')]),
    # 여러 물건: 접시·숟가락 near, 컵·젓가락 far -> 같은 옆면끼리 (plate, spoon, cup, chopsticks), 옆면 바꾸기 1 번
    ('group_two_sides', 'plate:0.0:0.24,cup:0.0:0.48,spoon:0.10:0.24,chopsticks:-0.05:0.48', {}, 'plate,cup,spoon,chopsticks',
     ['near', 'far'], [('plate', 'near'), ('spoon', 'near'), ('paper_cup', 'far'), ('chopsticks', 'far')]),
]


# 식기함 오른쪽 주차 (리드 11/22 pick.allow_right): 같은 물체 배치에서 판을 LIMO 오른쪽에 두고도 설 수 있게. 옆면 고르기는 그대로,
#   쥔 것도 같아야 함 (가짜 팔은 양쪽 다 닿음). 어느 쪽에 섰는지 (holder_sw) 는 기록만 (짧은 길 쪽)
HOLDER4R = [(n + '_right', c, dict(e, FAKE_PICK=','.join(x for x in (e.get('FAKE_PICK', ''), 'allow_right=1') if x)), i, g, w)
            for n, c, e, i, g, w in HOLDER4 if n in ('zone_near', 'zone_far', 'zone_front', 'group_two_sides')]
# 늘 오른쪽 (pick.side_choice right): 판을 LIMO 오른쪽에 둔 옆면 따라가기·옮겨 서기가 실제로 되는지
HOLDER4R += [(n + '_rightonly_right', c, dict(e, FAKE_PICK=','.join(x for x in (e.get('FAKE_PICK', ''), 'allow_right=1', 'side_choice=right') if x)), i, g, w)
             for n, c, e, i, g, w in HOLDER4 if n in ('zone_near', 'zone_far')]


def holder4(names=None, seeds=(1,), verbose=True, cases=None):
    """식기함 네 옆면 가짜 세상 시험 (live1119 배치, --steps holder,pick): 경우마다 demo_runner run --fake 를 따로 돌려
    쥔 물체·옆면 순서와 식기함 주차 수를 기대와 비교."""
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = tempfile.mkdtemp(prefix='ts_holder4_')
    procs = []
    for name, cups, env, items, wgoal, want in (cases or HOLDER4):
        if names and name not in names:
            continue
        for sd in seeds:
            js = os.path.join(out_dir, '%s_%d.json' % (name, sd))
            e = dict(os.environ, FAKE_SCENE='live1119', FAKE_SPEED=os.environ.get('FAKE_SPEED', '8'), FAKE_CUPS=cups, FAKE_SEED=str(sd), FAKE_OUT=js, **env)
            lg = open(os.path.join(out_dir, '%s_%d.log' % (name, sd)), 'w')
            procs.append((name, sd, wgoal, want, js, lg.name, subprocess.Popen(
                [sys.executable, os.path.join(here, 'demo_runner.py'), 'run', '--fake', '--items', items, '--steps', 'holder,pick'],
                cwd=here, env=e, stdout=lg, stderr=subprocess.STDOUT)))
            while sum(p[-1].poll() is None for p in procs) >= int(os.environ.get('FAKE_JOBS', '6')):
                _rt.sleep(0.5)
    res = []
    for name, sd, wgoal, want, js, lg, pr in procs:
        pr.wait()
        try:
            d = json.load(open(js))
        except (OSError, ValueError):
            d = {'abort': ['결과 없음']}
        got = [(g['id'].split('#')[0], g['side']) for g in (d.get('gets') or [])]
        goals = d.get('holder_goals') or []
        # 옆면 고르기: 맞음 = 기대 순서 그대로, 미확인 = 기대의 앞부분에서 (주차·집기 실패로) 끝남, 틀림 = 그 밖
        dec = '맞음' if goals == wgoal else ('미확인' if len(goals) < len(wgoal) and goals == wgoal[:len(goals)] else '틀림')
        ok = goals == wgoal and got == want
        res.append({'case': name, 'seed': sd, 'pass': ok, 'decision': dec, 'got': got, 'want': want, 'goals': goals, 'log': lg})
        if verbose:
            print('%-20s 씨앗 %d %s  옆면 고르기 %s %s%s (기대 %s) | 쥠 %s (기대 %s)%s' % (
                name, sd, '통과' if ok else '실패', dec, goals, (' 판 쪽 %s' % d.get('holder_sw')) if name.endswith('_right') else '', wgoal, got, want,
                '' if ok else '  ' + lg + ' ' + str(d.get('abort') or '')))
    return res


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'sides':
    R = sides_unit()
    print('통과 %d / %d' % (sum(x[1] for x in R), len(R)))
    sys.exit(0 if all(x[1] for x in R) else 1)
if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] in ('holder4', 'holder4right'):
    # python3 test_demo_fake.py holder4 [이름,이름] [씨앗 개수]  (TS_NAV_DIR 필요할 수 있음). holder4right = pick.allow_right 켠 경우
    R = holder4(sys.argv[2].split(',') if len(sys.argv) > 2 and sys.argv[2] != 'all' else None,
                tuple(range(1, 1 + int(sys.argv[3]))) if len(sys.argv) > 3 else (1,), cases=HOLDER4R if sys.argv[1] == 'holder4right' else None)
    print('통과 %d / %d (옆면 고르기 맞음 %d, 미확인 %d, 틀림 %d)' % (sum(x['pass'] for x in R), len(R),
          *[sum(x['decision'] == k for x in R) for k in ('맞음', '미확인', '틀림')]))
    sys.exit(0 if all(x['pass'] for x in R) else 1)


# ---- 깊이 둘째 단서 (리드 11/22) 시험: 애매한 후보 직사각형 안 깊이 점으로 식기함/식탁을 가르나 (주행 없음)
def depthcue_scenes(verbose=True):
    cfg = dr.load_yaml(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'demo_runner.yaml'))
    D = cfg['prior']['depth_cue']

    class Stub:
        pass

    def vote(W, pose, kind_rect, floor='normal', cue=None):
        st = Stub()
        st.c = dict(cfg)
        if cue:
            st.c = dict(cfg, prior=dict(cfg['prior'], depth_cue=dict(D, **cue)))
        z = render_depth(W, pose, 0.0, floor=floor, rng=np.random.default_rng(0))
        st.io = type('IO', (), {'depth_frame': lambda self_: (z, list(FAKE_K))})()
        st.pose = lambda: pose
        c, y, dims = kind_rect
        return dr.Runner.depth_vote(st, {'center': np.asarray(c, float), 'yaw': y, 'dims': dims})
    hc, tc = np.array([1.0, 0.0]), np.array([1.1, 0.0])
    cups = [(hc + np.array([dx, dy]), 0.035, TOP_H, 0.10) for dx in (-0.1, 0.1) for dy in (-0.15, 0.0, 0.15)]
    res = []

    def chk(name, got, want):
        res.append((name, got == want))
        if verbose:
            print('%-58s %s  기대 %s, 결과 %s' % (name, '통과' if got == want else '실패', want, got))
    Wh = {'holder': (hc, math.pi / 2), 'legs': [], 'people': [], 'top_items': cups}
    chk('식기함 위 식기 (종이컵 6 개) 1 m 앞 -> 식기함', vote(Wh, (0.0, 0.0, 0.0), (hc, math.pi / 2, [0.6, 0.4])), 'holder')
    Wt = {'table': (tc, 0.0), 'legs': [], 'people': []}
    chk('빈 식탁, 윗면 높이 같음 (16.2 vs 16.7) -> 못 가름', vote(Wt, (0.0, 0.0, 0.0), (tc, 0.0, [0.65, 0.61])), None)
    Wt2 = dict(Wt, top_h={'table': 0.25}, white_top={'table'})
    chk('빈 식탁 윗면 25 cm (밝은 판, 설정 table_top_z 0.25) -> 식탁', vote(Wt2, (-0.4, 0.0, 0.0), (tc, 0.0, [0.65, 0.61]), cue={'table_top_z': 0.25}), 'table')
    Wh2 = dict(Wh, top_items=[], top_h={'holder': 0.167}, white_top={'holder'})
    chk('빈 식기함 윗면 16.7 (밝은 판, 식탁 25 로 설정) -> 식기함', vote(Wh2, (-0.4, 0.0, 0.0), (hc, math.pi / 2, [0.6, 0.4]), cue={'table_top_z': 0.25}), 'holder')
    W0 = {'legs': [], 'people': []}
    chk('밝은 바닥 (깊이 0 많음), 가구 없음 -> 못 가름 (11/19 오인 방지)', vote(W0, (0.0, 0.0, 0.0), (hc, math.pi / 2, [0.6, 0.4]), floor='bright'), None)
    chk('바닥만 (보통), 가구 없음 -> 못 가름', vote(W0, (0.0, 0.0, 0.0), (hc, math.pi / 2, [0.6, 0.4])), None)
    return res


def zone_unit(verbose=True):
    """고정 배치 구역 가르기 계산 시험 (주행 없음): 출발 자세 틀 구역, 방향, 한 끝 후보, 구역 밖 무시."""
    cfg = dr.load_yaml(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'demo_runner.yaml'))
    st = type('St', (), {})()
    st.c, st.prior_T, st.pose_known, st.prior_relax = cfg, (0.0, 0.0, 0.0), True, set()
    st.spec = dr.geo_spec(cfg)
    R = dr.Runner
    for m in ('prior_kind', 'in_zone', 'prior_yaw_ok', 'outside_ok', 'zone_pick', 'prior_center'):
        setattr(st, m, getattr(R, m).__get__(st))
    res = []

    def chk(name, got, want):
        res.append((name, got == want))
        if verbose:
            print('%-58s %s  기대 %s, 결과 %s' % (name, '통과' if got == want else '실패', want, got))
    side = {'how': 'side', 'sides': {'a': (0.60, True)}}
    end = {'how': 'end', 'sides': {'a': (0.53, False)}}
    short_end = {'how': 'end', 'sides': {'a': (0.38, False)}}
    W = lambda k, x, y, yaw, strict=True: {'kind': k, 'center': np.array([x, y]), 'yaw': math.radians(yaw), 'strict': strict}   # noqa: E731
    hz = [W('holder', 1.0, 0.8, 92), W('table', 1.1, 0.8, 0)]
    chk('60 cm 변, 식기함 후보만 식기함 구역 -> 식기함', [w['kind'] for w in st.zone_pick(hz, side) or []], ['holder'])
    tz = [W('holder', 2.2, -1.0, 0), W('table', 2.3, -1.1, 0)]
    chk('60 cm 변, 식탁 구역 -> 식탁 (식기함 후보도 구역 밖)', [w['kind'] for w in st.zone_pick([tz[1], W('holder', 2.2, -0.2 + 0.4, 0)], side) or []], ['table'])
    chk('식기함 후보 방향이 대략 방향과 80° 다름 -> 못 가름', st.zone_pick([W('holder', 1.0, 0.8, 10)], side), None)
    chk('한 끝 후보 53 cm (긴 변) -> 식기함', [w['kind'] for w in st.zone_pick([W('holder', 1.0, 0.8, 95)], end) or []], ['holder'])
    chk('한 끝 후보 38 cm (짧은 변일 수 있음) -> 못 가름', st.zone_pick([W('holder', 1.0, 0.8, 95)], short_end), None)
    chk('두 구역 밖 -> 못 가름', st.zone_pick([W('holder', -1.0, 0.0, 90), W('table', -1.1, 0.0, 0)], side), None)
    chk('구역 밖 식기함 같은 윤곽 무시', st.outside_ok('holder', (3.0, 2.0)), False)
    chk('구역 밖 식탁은 받음 (outside low, 2번 식탁 등)', st.outside_ok('table', (3.0, 2.0)), True)
    st.prior_T = (0.5, 0.2, math.radians(30))
    c = st.prior_center('holder')
    chk('출발 자세가 돌아도 구역이 따라감 (대략 자리 구역 안)', bool(st.in_zone('holder', c, 0.0)), True)
    st.prior_relax.add('holder')
    chk('마지막 수단 뒤에는 구역 밖도 받음', st.outside_ok('holder', (5.0, 5.0)), True)
    return res


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] in ('depthcue', 'zone'):
    R = depthcue_scenes() if sys.argv[1] == 'depthcue' else zone_unit()
    print('통과 %d / %d' % (sum(x[1] for x in R), len(R)))
    sys.exit(0 if all(x[1] for x in R) else 1)


def navgoal(verbose=True, parts='ABC'):
    """/ts/nav/goal 입구 시험 (리드 11/23: 이동은 모두 실행기 길 찾기). 단위 (틀 바꾸기·상태 JSON) + 가짜 세상 실행 셋:
    A goto (legacy): map 목표, odom 목표, 가는 중 새 목표 (앞 목표 canceled), 멈춤 (canceled)
    B serve 쉬는 중: map 목표 + odom 목표 (odom 원점을 크게 틀어 anchor 가 단위가 아님) -> odom 으로 도착 확인
    C serve 일하는 중: odom 목표 (쉬는 중) -> 배달 (/ts/fetch) 중 목표 -> busy -> 배달 끝난 뒤 목표 (앞 일 위치 이어받기)."""
    import subprocess
    from types import SimpleNamespace
    res = []

    def chk(name, ok, info=''):
        res.append((name, bool(ok)))
        ok = bool(ok)
        if verbose:
            print('%-62s %s  %s' % (name, '통과' if ok else '실패', info), flush=True)
    near = lambda a, b, m=0.05, deg=4.0: (math.hypot(a[0] - b[0], a[1] - b[1]) <= m and   # noqa: E731
                                          abs((a[2] - b[2] + 180.0) % 360.0 - 180.0) <= deg)
    # 단위
    rn = SimpleNamespace(anchor=(1.0, 2.0, math.radians(90)))
    gi = lambda f, x, y, d: dr.Runner.goal_in_runner(rn, f, x, y, math.radians(d))   # noqa: E731
    g = gi('odom', 1.0, 0.0, 0.0)
    chk('odom 틀 -> 실행기 틀 = anchor ∘ goal', near((g[0], g[1], math.degrees(g[2])), (1.0, 3.0, 90.0), 1e-6, 1e-6), g)
    chk("'/odom' 도 odom 틀", near(gi('/odom', 1.0, 0.0, 0.0), g, 1e-6, 1e-6))
    chk("map·빈 frame 은 실행기 틀 그대로", gi('map', 0.3, -0.2, 10)[:2] == (0.3, -0.2) and gi('', 0.3, -0.2, 10)[:2] == (0.3, -0.2))
    out = []
    js = dr.nav_goal_status(SimpleNamespace(nav_status=out.append), 'busy', 'odom', 1.0, -0.5, math.radians(45), '주문 실행 중')
    d = json.loads(js)
    chk('상태 JSON 필드 (state goal frame why t)', set(d) == {'state', 'goal', 'frame', 'why', 't'} and d['goal'] == [1.0, -0.5, 45.0] and out == [js], js)
    chk('going 에는 why 없음', 'why' not in json.loads(dr.nav_goal_status(SimpleNamespace(), 'going', 'map', 0, 0, 0)))
    here = os.path.dirname(os.path.abspath(__file__))
    cfgp = os.path.join(here, '..', 'config', 'demo_runner.yaml')
    tmp = tempfile.mkdtemp(prefix='ts_navgoal_')

    def run(tag, cmd, env, tmo=900, cfgx=None):
        out_js = os.path.join(tmp, tag + '.json')
        e = dict(os.environ, FAKE_SPEED=os.environ.get('FAKE_SPEED', '8'), FAKE_NAV_OUT=out_js, **env)
        e.pop('TS_NAV_BACKEND', None)
        lg = os.path.join(tmp, tag + '.log')
        t0 = _rt.time()
        with open(lg, 'w') as f_:
            rc = subprocess.call([sys.executable, '-u', os.path.join(here, 'demo_runner.py'), '--config', cfgx or cfgp] + cmd, env=e,
                                 stdout=f_, stderr=subprocess.STDOUT, timeout=tmo)
        st = json.load(open(out_js)) if os.path.exists(out_js) else []
        txt = open(lg).read()
        if verbose:
            print('  [%s] rc %d, %.0f s, 상태 %d 개, 로그 %s' % (tag, rc, _rt.time() - t0, len(st), lg), flush=True)
        return rc, st, txt
    seq = lambda st: [(x['state'], x['frame']) for x in st]   # noqa: E731

    # A goto
    if 'A' in parts:
        rc, st, txt = run('A_goto', ['goto', '--fake'], dict(
            FAKE_STOP='83', FAKE_GOALS='0.5,0.3,90,map,0;1.0,-0.2,0,odom,30;0.0,0.6,180,map,50;0.3,-0.3,-90,map,54;1.0,0.5,0,map,80'))
        chk('A goto 끝 rc 0, Traceback 없음', rc == 0 and 'Traceback' not in txt)
        chk('A goto 는 실행기 길 찾기 (Nav2 아님)', '이동: 실행기 길 찾기' in txt and st and not any(x.get('nav2') for x in st))
        want = [('going', 'map'), ('done', 'map'), ('going', 'odom'), ('done', 'odom'), ('going', 'map'), ('canceled', 'map'),
                ('going', 'map'), ('done', 'map'), ('going', 'map'), ('canceled', 'map')]
        chk('A 상태 순서 (도착, odom 도착, 새 목표 취소, 멈춤 취소)', seq(st) == want, seq(st))
        if seq(st) == want:
            chk('A map 목표 도착 자세 (5 cm, 4°)', near(st[1]['pose'], st[1]['goal']) and near(st[7]['pose'], st[7]['goal']), (st[1]['pose'], st[7]['pose']))
            chk('A odom 목표: odom 으로 도착 (5 cm, 4°)', near(st[3]['odom'], st[3]['goal']), st[3]['odom'])
            chk('A canceled why (새 목표 / 멈춤)', '새 목표' in st[5]['why'] and '멈춤' in st[9]['why'])
            g0, d0 = st[0], st[1]
            dur = d0['t'] - g0['t']
            chk('A going 동안 1 Hz 다시 보냄 (%.1f s 동안 %d 번)' % (dur, g0['n']), abs(g0['n'] - (1 + int(dur))) <= 1)
            chk('A 끝 상태 done 은 10 s 더 1 Hz (처음 + 10 번 = %d 번, %.1f s 까지)' % (d0['n'], d0['t_last'] - d0['t']),
                d0['n'] == 11 and 9.5 <= d0['t_last'] - d0['t'] <= 10.6)

    # B serve 쉬는 중 (odom 원점 0.8, -0.5, 40°)
    if 'B' in parts:
        rc, st, txt = run('B_serve_idle', ['serve', '--live', '--fake'], dict(
            FAKE_ODOM0='0.8,-0.5,40', FAKE_GOALS='0.5,0.3,90,map,3;1.0,-0.2,0,odom,25'))
        chk('B serve 끝 rc 0, Traceback 없음', rc == 0 and 'Traceback' not in txt)
        want = [('going', 'map'), ('done', 'map'), ('going', 'odom'), ('done', 'odom')]
        chk('B 쉬는 중 목표 둘 다 받아 도착', seq(st) == want, seq(st))
        if seq(st) == want:
            chk('B map 목표 도착 (실행기 틀)', near(st[1]['pose'], st[1]['goal']), st[1]['pose'])
            chk('B odom 목표 도착 (odom 틀, anchor 40° 돌아감)', near(st[3]['odom'], st[3]['goal']), st[3]['odom'])
            chk('B odom 목표는 실행기 틀로는 다른 숫자 (틀 바꾸기가 실제로 일함)', not near(st[3]['pose'], st[3]['goal'], 0.3, 20.0), st[3]['pose'])

    # C serve 일하는 중 busy
    if 'C' in parts:
        rc, st, txt = run('C_serve_busy', ['serve', '--live', '--fake'], dict(
            FAKE_SCENE='live1119', FAKE_CUPS='0.0:0.48', FAKE_GOALS='0.2,0.0,0,odom,3;0.5,0.5,0,map,60;1.3,0.6,0,map,300',
            FAKE_FETCH='25|{"req":"d","object":"paper_cup#1","table":1}'))
        chk('C serve 끝 rc 0, Traceback 없음', rc == 0 and 'Traceback' not in txt)
        want = [('going', 'odom'), ('done', 'odom'), ('busy', 'map'), ('going', 'map'), ('done', 'map')]
        chk('C 쉬는 중 odom 도착 -> 배달 중 busy -> 배달 뒤 목표 도착', seq(st) == want, seq(st))
        if seq(st) == want:
            chk('C busy why (배달 요청 중)', '배달 요청' in st[2]['why'], st[2]['why'])
            chk('C busy 목표로는 안 감 (배달 일 계속, 배달 끝난 뒤 다음 목표 going)', st[3]['goal'] == [1.3, 0.6, 0.0])
            chk('C 배달 뒤 목표 도착 (앞 일 위치 이어받음)', near(st[4]['pose'], st[4]['goal']) and '앞 일의 위치를 이어받음' in txt, st[4]['pose'])
            chk('C 식탁 옆에서 끝난 배달 -> 목표 전에 같은 줄로 먼저 빠짐', '판 옆에서 끝남 -> 먼저 같은 줄로 빠짐' in txt)
            fs = [json.loads(ln.split('/ts/fetch/status ', 1)[1]) for ln in txt.splitlines() if ln.startswith('[fake] /ts/fetch/status ')]
            stages = [x.get('stage') for x in fs]
            chk('C 배달은 busy 뒤에도 이어서 pick 까지, 끝 상태 냄 (끊지 않음)',
                'pick' in stages and fs and fs[-1]['state'] in ('done', 'failed'), '%s, 끝 %s %s' % (
                    sorted(set(stages) - {''}), fs[-1]['state'] if fs else None, fs[-1].get('reason') if fs else ''))

    # D 팔 확인 (11/23 리드): 목표 시작 전에 경보·잠김·주행 자세
    if 'D' in parts:
        import yaml
        C_ = yaml.safe_load(open(cfgp))
        logs = []

        def adc(st, carrying=False):
            rn_ = SimpleNamespace(c=C_, carrying=carrying, log=logs.append, io=SimpleNamespace(arm_status=lambda: st, vision=lambda: None))
            rn_.arm_idle = lambda: dr.Runner.arm_idle(rn_)
            return dr.Runner.arm_drive_check(rn_)
        base = {'busy': False, 'enabled': True, 'locked': False, 'alarm': {'state': 'ok'}}
        for nm, q in (('접기', [0.0, -0.798, 0.983, 0.939, 0.0]), ('내려놓기', [0.0, -1.64, 1.66, 1.15, 0.0]),
                      ('받침 (11/23 실측)', [-0.1166, -1.9972, 1.672, 1.4281, 0.1304]), ('접기 + 허용 안 흔들림', [0.1, -0.70, 1.08, 0.70, -0.2])):
            ok_, why_ = adc(dict(base, q=q))
            chk('D 자세 %s -> 통과' % nm, ok_, why_)
        ok_, why_ = adc(dict(base, q=[0.0, -1.20, 0.6, 1.0, 0.0]))
        chk('D 주행 자세 아님 -> 실패 (j2 값, 허용 자세 이름)', not ok_ and '주행 자세가 아님' in why_ and 'j2 -1.20' in why_ and '접기/내려놓기/받침' in why_, why_)
        ok_, why_ = adc(dict(base, q=[0.0, -1.20, 0.6, 1.0, 0.0]), carrying=True)
        chk('D 쥔 채 (실행기가 시킨 나르기) 는 자세로 안 막음', ok_, why_)
        ok_, why_ = adc(dict(base, alarm={'state': 'alarm', 'reasons': ['temp_stop dxl12 56C']}))
        chk('D 경보 alarm -> 실패', not ok_ and '팔 경보 alarm' in why_ and 'temp_stop' in why_, why_)
        ok_, why_ = adc(dict(base, alarm={'state': 'unknown'}, q=[0.0, -0.798, 0.983, 0.939, 0.0]))
        chk('D 경보 unknown -> 통과 + 로그', ok_ and any('unknown' in x for x in logs), why_)
        ok_, why_ = adc(dict(base, locked=True, lock_reasons=['estop']))
        chk('D 잠김 -> 실패 (lock_reasons)', not ok_ and '잠김' in why_ and 'estop' in why_, why_)
        ok_, why_ = adc(dict(base, enabled=False))
        chk('D enabled false -> 실패', not ok_ and 'enabled' in why_, why_)
        ok_, why_ = adc(dict(base, q=None))
        chk('D q 없음 -> 실패', not ok_ and '관절값' in why_, why_)
        ok_, why_ = adc(None)
        chk('D 팔 상태 없음 -> 실패', not ok_ and '안 옴' in why_, why_)
        # 가짜 세상 goto: 나쁜 자세 -> failed (바퀴 안 움직임), 경보 -> failed, 좋은 자세 -> done
        for tag, arm, want_state, key in (('D_goto_badpose', {'q': [0.0, -1.20, 0.6, 1.0, 0.0]}, 'failed', '주행 자세가 아님'),
                                          ('D_goto_alarm', {'alarm': {'state': 'alarm', 'reasons': ['hw_error dxl13 0x20']}}, 'failed', '팔 경보'),
                                          ('D_goto_ok', {}, 'done', '')):
            off_ = os.path.join(tmp, 'd_off.yaml')                  # 접기 끔: 예전 규칙 (나쁜 자세는 그대로 실패) 확인. 접기는 G
            C2_ = json.loads(json.dumps(C_))
            C2_['arm']['fold_on_start'] = False
            yaml.safe_dump(C2_, open(off_, 'w'), allow_unicode=True)
            rc, st, txt = run(tag, ['goto', '--fake'], dict(FAKE_ARM=json.dumps(arm), FAKE_GOALS='0.5,0.3,90,map,0'), cfgx=off_)
            ends = [x for x in st if x['state'] != 'going']
            chk('%s: rc 0, 상태 %s%s' % (tag, want_state, (' (why: %s)' % key) if key else ''),
                rc == 0 and 'Traceback' not in txt and ends and ends[0]['state'] == want_state and key in ends[0].get('why', ''),
                (seq(st), ends[0].get('why') if ends else None))
            if want_state == 'failed' and ends:
                chk('%s: 바퀴를 안 움직임 (going -> failed 사이 odom 그대로)' % tag, near(ends[0]['odom'], st[0]['odom'], 0.01, 1.0), (st[0]['odom'], ends[0]['odom']))

    # E 팔이 일 끝난 뒤에도 잠깐 busy (11/23 실물 15:08): scan 결과 뒤 3 s busy -> 실행이 기다렸다가 이어 감 (중단 안 함)
    if 'E' in parts:
        rc, st, txt = run('E_busy_after_scan', ['run', '--live', '--fake', '--items', 'plate'], dict(FAKE_SCENE='layout', FAKE_ARM_BUSY_AFTER_SCAN='3'))
        chk('E scan 뒤 busy 3 s: rc 0, 중단 없음', rc == 0 and 'Traceback' not in txt and '주행 안 함' not in txt and '중단' not in txt,
            [ln for ln in txt.splitlines() if '중단' in ln or '주행 안 함' in ln][:2])
        chk('E 팔 busy 를 기다림 (로그)', '끝날 때까지 기다림' in txt and '팔 일 끝남' in txt,
            [ln.strip() for ln in txt.splitlines() if '팔 일 끝남' in ln][:2])
        chk('E 실행 성공', '): 성공' in txt, [ln for ln in txt.splitlines() if '끝 (' in ln][-1:])
        rc, st, txt = run('E_busy_after_all', ['run', '--live', '--fake', '--items', 'plate,cup'], dict(
            FAKE_SCENE='layout', FAKE_ARM_BUSY_AFTER_SCAN='3', FAKE_ARM_BUSY_AFTER_ALL='1'))
        chk('E scan·집기·놓기 뒤 모두 busy 3 s: 성공, 중단 없음', rc == 0 and '): 성공' in txt and '중단' not in txt,
            [ln.strip() for ln in txt.splitlines() if '팔 일 끝남' in ln or '중단' in ln][:6])
        rc, st, txt = run('E_busy_drive', ['run', '--live', '--fake', '--items', 'plate'], dict(
            FAKE_SCENE='layout', FAKE_OVERLAP='0', FAKE_ARM_BUSY_AFTER_SCAN='3', FAKE_ARM_BUSY_AFTER_ALL='1'))
        chk('E 겹치기 끔: 집기 뒤 busy -> 주행 전 기다렸다가 이어 감, 성공', rc == 0 and '): 성공' in txt and '주행 전: 팔이 움직이는 중' in txt
            and '중단' not in txt, [ln.strip() for ln in txt.splitlines() if '주행 전' in ln or '중단' in ln][:3])
        rc, st, txt = run('E_alarm_while_busy', ['run', '--live', '--fake', '--items', 'plate'], dict(
            FAKE_SCENE='layout', FAKE_ARM_BUSY_AFTER_SCAN='3', FAKE_ARM_ALARM_AFTER_SCAN='1'))
        chk('E busy 중 경보 -> 기다리지 않고 중단 (팔 경보)', '팔 경보 alarm' in txt and '주행 안 함' in txt,
            [ln for ln in txt.splitlines() if '중단' in ln][:1])

    # F 보였지만 reach 없음 (11/23 실물 15:08): 안 닿는 물체가 reach·목록에서 빠짐 -> '없음' 으로 포기하지 않고 옆면 따라 옮겨 찾아 집음
    if 'F' in parts:
        for tag, env_ in (('F_seen_noreach_end', {'FAKE_OBJ_OFF': 'plate:0.14'}), ('F_seen_noreach_other_end', {'FAKE_OBJ_OFF': 'plate:-0.17'}),
                          ('F_seen_noreach_far_corner', {'FAKE_CUPS': 'plate:0.12:0.50'}),
                          ('F_seen_noreach_far_side', {'FAKE_CUPS': 'plate:0.05:0.50'})):
            rc, st, txt = run(tag, ['run', '--live', '--fake', '--items', 'plate'], dict(FAKE_SCENE='layout', FAKE_REACH_OMIT='1', **env_))
            chk('%s: 보였지만 reach 없음을 알아봄' % tag, '보였지만 reach 가 없음' in txt,
                [ln.strip() for ln in txt.splitlines() if 'reach 가 없음' in ln][:1])
            chk('%s: 없음으로 포기 안 함, 성공' % tag, rc == 0 and '): 성공' in txt and 'no_object' not in txt,
                [ln.strip() for ln in txt.splitlines() if '옆면 따라 s' in ln or '실패' in ln or '끝 (' in ln][:5])
    # G 주행 시작 때 팔 접기 (11/23 리드): 주행 자세가 아니면 (다른 이상 없을 때만) 내려놓기로 접고 출발
    if 'G' in parts:
        import yaml
        bad = {'q': [0.5, -1.20, 0.6, 1.0, 0.0]}
        goal = 'FAKE_GOALS'
        rc, st, txt = run('G_goto_fold', ['goto', '--fake'], {'FAKE_ARM': json.dumps(bad), goal: '0.5,0.3,90,map,0'})
        ends = [x for x in st if x['state'] != 'going']
        chk('G 나쁜 자세 -> 접고 목표 도착 (done)', rc == 0 and ends and ends[0]['state'] == 'done' and 'Traceback' not in txt, (seq(st), ends[0].get('why') if ends else None))
        chk('G 접기: 말함 + 천천히 (j1 0.5 -> 6 s 이상) + 도착 뒤 이어감', '팔을 주행 자세로 접고 출발합니다' in txt and '[fake] arm_traj t=6.0 q=[0.0, -1.64' in txt,
            [ln for ln in txt.splitlines() if 'arm_traj' in ln][:1])
        rc, st, txt = run('G_goto_bigj1', ['goto', '--fake'], {'FAKE_ARM': json.dumps({'q': [1.2, -1.20, 0.6, 1.0, 0.0]}), goal: '0.5,0.3,90,map,0'})
        chk('G j1 1.2 rad -> 시간 = 1.2/0.4 = 3 s 아니라 최소 6 s (더 큰 값)', '[fake] arm_traj t=6.0' in txt, [ln for ln in txt.splitlines() if 'arm_traj' in ln][:1])
        rc, st, txt = run('G_goto_bigj1b', ['goto', '--fake'], {'FAKE_ARM': json.dumps({'q': [3.0, -1.20, 0.6, 1.0, 0.0]}), goal: '0.5,0.3,90,map,0'})
        chk('G j1 3.0 rad -> 시간 7.5 s', '[fake] arm_traj t=7.5' in txt, [ln for ln in txt.splitlines() if 'arm_traj' in ln][:1])
        for tag, arm, env_x, key in (('G_holding', dict(bad, holding=True), {}, '쥐고 있음'),
                                     ('G_grip_goal', dict(bad, grip_goal=0.002), {}, '쥐고 있음'),
                                     ('G_g_closed', dict(bad, g=0.04), {}, '쥐고 있음'),
                                     ('G_g_missing', dict(bad, g=None), {}, '쥐고 있음'),
                                     ('G_last_held', dict(bad, last_result={'held': True}), {}, '쥐고 있음'),
                                     ('G_alarm', dict(bad, alarm={'state': 'alarm', 'reasons': ['temp_stop dxl12 56C']}), {}, '팔 경보'),
                                     ('G_locked', dict(bad, locked=True), {}, '팔이 잠김'),
                                     ('G_noq_ok_noop', dict(bad, q=None), {}, '관절값'),
                                     ('G_timeout', bad, {'FAKE_ARM_NOMOVE': '1'}, '접지 못함')):
            rc, st, txt = run(tag, ['goto', '--fake'], dict({'FAKE_ARM': json.dumps(arm), goal: '0.5,0.3,90,map,0'}, **env_x))
            ends = [x for x in st if x['state'] != 'going']
            chk('%s -> 목표 failed (%s), 바퀴 안 움직임' % (tag, key), rc == 0 and ends and ends[0]['state'] == 'failed' and key in ends[0].get('why', '')
                and near(ends[0]['odom'], st[0]['odom'], 0.01, 1.0), ends[0].get('why') if ends else seq(st))
            if tag != 'G_timeout' and tag != 'G_noq_ok_noop':
                chk('%s -> 접기 명령 안 보냄' % tag, 'arm_traj' not in txt)
        # 안 쥐었다는 명시 근거가 있으면 g 하나로 쥠을 판정하지 않음 (11/23 Webots: 팔 대역 g 가 없어 '쥐고 있음' 으로 실패)
        for tag, arm in (('G_goal_open_g_closed', dict(bad, grip_goal=0.0184, g=0.04)),
                         ('G_last_not_held_g_missing', dict(bad, g=None, last_result={'held': False}))):
            rc, st, txt = run(tag, ['goto', '--fake'], {'FAKE_ARM': json.dumps(arm), goal: '0.5,0.3,90,map,0'})
            ends = [x for x in st if x['state'] != 'going']
            chk('%s -> 쥔 것으로 안 봄, 접고 목표 도착 (done)' % tag, rc == 0 and ends and ends[0]['state'] == 'done' and '[fake] arm_traj' in txt,
                ends[0].get('why') if ends else seq(st))
        C_ = yaml.safe_load(open(cfgp))
        C_['arm']['fold_on_start'] = False
        off = os.path.join(tmp, 'off.yaml')
        yaml.safe_dump(C_, open(off, 'w'), allow_unicode=True)
        rc, st, txt = run('G_off', ['goto', '--fake'], {'FAKE_ARM': json.dumps(bad), goal: '0.5,0.3,90,map,0'}, cfgx=off)
        ends = [x for x in st if x['state'] != 'going']
        chk('G fold_on_start false -> 예전처럼 failed (주행 자세가 아님), 접기 안 함', ends and ends[0]['state'] == 'failed' and '주행 자세가 아님' in ends[0]['why']
            and 'arm_traj' not in txt, ends[0].get('why') if ends else seq(st))
        rc, st, txt = run('G_run_fold', ['run', '--live', '--fake', '--items', 'plate'], dict(FAKE_SCENE='layout', FAKE_ARM=json.dumps(bad)))
        chk('G 실행 (주문) 시작: 접고 이어서 성공', rc == 0 and '팔을 주행 자세로 접음' in txt and '주행 안 함' not in txt and '): 성공' in txt,
            [ln for ln in txt.splitlines() if '주행 안 함' in ln or '끝 (' in ln][-1:])
        rc, st, txt = run('G_run_holding', ['run', '--live', '--fake', '--items', 'plate'], dict(FAKE_SCENE='layout', FAKE_ARM=json.dumps(dict(bad, holding=True))))
        chk('G 실행 시작: 쥐고 있음 -> 중단 (주행 안 함)', '주행 안 함' in txt and '쥐고 있음' in txt and 'arm_traj' not in txt,
            [ln for ln in txt.splitlines() if '주행 안 함' in ln][:1])
    # H 11/23 실물 16:06 죽음 (식기함 다시 등록 도중 TypeError): 주차 중 등록이 사라져도 죽지 않고, 먼 비슷한 물체로 식기함을 바꾸지 않고, 일 하나가 죽어도 serve 는 계속
    if 'H' in parts:
        import yaml
        C_ = yaml.safe_load(open(cfgp))
        # (a) 주차 도중 등록이 없어짐 -> side_start 가 ParkGone (Abort), park_side 는 실패로 끝냄 (TypeError 아님)
        fails = []
        rn_ = SimpleNamespace(c=C_, reg={}, eg=lambda b: {'side': 'right'}, reg_key_of=lambda n: 'holder', station_pose=lambda n: (0, 0, 0), side_gap=lambda b: 0.03)
        try:
            dr.Runner.side_start(rn_, 'holder')
            raised = None
        except Exception as e_:
            raised = e_
        chk('H 등록이 없어진 뒤 side_start -> Abort 계열 (이유 있음), TypeError 아님', isinstance(raised, dr.Abort) and '등록이 없어짐' in str(raised), repr(raised))
        rn_.t0 = 0
        rn_._park_side = lambda n: dr.Runner.side_start(rn_, n)
        rn_._fail_park = lambda n, why, t: fails.append(why) or False
        out = dr.Runner.park_side(rn_, 'holder')
        chk('H park_side: 등록이 사라지면 그 주차만 실패 (False + 이유)', out is False and fails and '등록이 없어짐' in fails[0], fails)

        # (b) 등록 근처 vs 먼 비슷한 물체: geo_look 를 가짜 관측으로
        def mk(obs_c, sees):
            reg = {'holder': {'kind': 'holder', 'center': [0.05, 4.25], 'yaw': math.radians(122), 'dims': [0.6, 0.2], 'verified': True, 'face': 0.0, 'uid': 'h1'}}
            logs = []
            r = dr.Runner.__new__(dr.Runner)
            o = dict(kind='holder', center=np.array(obs_c, float), yaw=math.radians(122), how='legs', dims=[0.6, 0.2], amb=False, merged=False,
                     robot=(0.0, 0.0, 0.0), sides={}, check=False)
            r.__dict__.update(c=C_, reg=reg, pend=[], solid_rej=[], _dets=[], poses={}, prior_mem={}, spec=C_.get('spec', {}) if isinstance(C_.get('spec'), dict) else {},
                              log=logs.append, event=lambda *a, **k: None, geo_scan=lambda: [dict(o) for _ in range(1)],
                              check_merge=lambda d: None, check_merge_grid=lambda q=False: None, geo_save=lambda: None, geo_apply=lambda: None,
                              pub_scene=lambda: None, pose_known=False, grid=None, io=SimpleNamespace(odom_pose=lambda: (0.0, 0.0, 0.0)), try_map_relocalize=lambda: None, learn_geom=lambda: None, leg_obs=[], _unc_o=None, _anchor=(0.0, 0.0, 0.0), should_be_seen=lambda ent, rmax=2.5: (sees, 'fake'), unc=(0.05, 0.05), live=False,
                              pose=lambda: (0.0, 0.0, 0.0), solid_under=lambda *a: None, unc_explains=lambda *a, **k: False)
            return r, reg, logs
        for nm, cc, sees, want_far in (('먼 비슷한 물체 1.7 m (등록 식기함은 안 볼 이유 없음 확인 못 함)', (0.05, 5.96), False, 'keep'),
                                       ('0.6 m 옆 후보 (고침 범위 0.5 m 밖, 등록 식기함이 안 보임 확인 못 함)', (0.05, 4.85), False, 'keep'),
                                       ('먼 후보 + 등록 식기함이 여기서 보여야 하는데 없음 -> 없어진 것: 다시 등록', (0.05, 5.96), True, 'move')):
            r, reg, logs = mk(cc, sees)
            C_['geom']['confirm_scans'] = 1
            try:
                r.geo_look(n=1, quiet=False)
                err = None
            except Exception as e_:                          # 가짜 틀에 없는 속성: 시험이 못 가는 길
                err = repr(e_)
            kept = 'holder' in reg and abs(reg['holder']['center'][1] - 4.25) < 1e-6
            moved = 'holder' in reg and abs(reg['holder']['center'][1] - cc[1]) < 1e-3
            chk('H %s -> %s' % (nm, '등록 그대로' if want_far == 'keep' else '다시 등록'),
                err is None and ((kept and want_far == 'keep') or (moved and want_far == 'move')), err or (reg.get('holder', {}).get('center'), [x for x in logs][-2:]))
        # 등록이 지워진 채 후보가 버려지면 되돌림 (한 끝 후보만)
        r, reg, logs = mk((0.05, 5.96), True)
        r.geo_scan = lambda: [dict(kind='holder', center=np.array([0.05, 5.96]), yaw=math.radians(122), how='end', dims=[0.6, 0.2], amb=False, merged=False,
                                   robot=(0.0, 0.0, 0.0), sides={}, check=False)]
        r.geo_look(n=1)
        chk('H 다시 등록하려고 지웠다가 후보가 버려지면 예전 등록 되돌림 (등록이 비지 않음)', 'holder' in reg and abs(reg['holder']['center'][1] - 4.25) < 1e-6, [x for x in logs][-2:])

        # (d) 위치 모름 (맵과 가구 짝 2 개 미만) 이어도 고정 배치 구역을 씀 (11/23 실물 16:06): 구역 안 후보는 받고, 구역 밖 비슷한 물체는 위치와 함께 버림
        r = dr.Runner.__new__(dr.Runner)
        logs = []
        evs = []
        r.__dict__.update(c=C_, prior_T=(1.0, 2.0, math.radians(90)), pose_known=False, reg={}, log=logs.append, event=lambda *a, **k: evs.append((a, k)),
                          _zone_rej=set(), prior_relax=set(), prior_tried=set())
        P = lambda x, y: dr.compose(r.prior_T, (x, y, 0.0))[:2]                         # noqa: E731  출발 자세 틀 -> 세상
        chk('H 위치 모름 + 출발 자세 있음 -> 구역 판정을 함 (예전: 구역 무시)', r.prior_kind('holder') is not None and r.in_zone('holder', P(1.0, 0.7)) is True)
        chk('H 위치 모름: 구역 밖 (구역 y 1.7 보다 1.7 m 더 앞 5.9 m 쪽) 은 밖', r.in_zone('holder', P(1.0, 3.4)) is False)
        zin = {'kind': 'holder', 'center': np.array(P(1.0, 0.7)), 'yaw': 0.0}
        zout = {'kind': 'holder', 'center': np.array(P(1.0, 3.4)), 'yaw': 0.0}
        kept = dr.Runner.zone_filter(r, [zin, zout], 0.5)
        chk('H 구역 안 식기함 후보는 받고 구역 밖 비슷한 물체는 버림', len(kept) == 1 and kept[0] is zin, len(kept))
        chk('H 버린 후보는 위치와 함께 로그·이벤트', any('구역 밖 -> 버림' in x and '(%.2f, %.2f)' % tuple(zout['center']) in x for x in logs) and any(a[0] == 'zone_reject' for a, k in evs), logs[-1:])
        r.reg = {'holder': {'kind': 'holder', 'center': list(P(1.0, 0.7)), 'yaw': 0.0, 'dims': [0.6, 0.4], 'verified': True}}
        chk('H 위치 모름 + 확인한 식기함이 구역 안 -> 지도 저장 허용 (고정 배치 틀)', dr.Runner.zone_trusted(r) is True)
        r.reg['holder']['center'] = list(P(1.0, 3.4))
        chk('H 확인한 식기함이 구역 밖이면 저장 안 함', not dr.Runner.zone_trusted(r))
        r.prior_relax = set()
        chk('H 구역 밖 허용은 기본 꺼짐 (allow_outside_last_resort 없음/false)', not (C_.get('prior') or {}).get('allow_outside_last_resort', False) and r.outside_ok('holder', P(1.0, 3.4)) is False)

        # (c) 일 하나가 죽어도 serve 는 계속: 첫 주문의 Runner.run 이 TypeError, 둘째 주문은 정상
        import tempfile as _tf
        C2_ = json.loads(json.dumps(C_))
        C2_['log_root'] = _tf.mkdtemp(prefix='ts_serve_exc_')
        orders, stats, sent = ['1번 테이블 1명', '1번 테이블 1명'], [], []
        runs = []

        class FR:
            def __init__(self, *a):
                self.st, self.at_holder = {}, False

            def log(self, m):
                pass

            def run(self, *a, **k):
                runs.append(1)
                if len(runs) == 1:
                    return None + 1                      # TypeError 흉내
                self.st['state'] = 'done'
                return True
        io_ = SimpleNamespace(next_order=lambda: orders.pop(0) if orders else None, status=stats.append, send=lambda v, w: sent.append((v, w)),
                              arm_stop=lambda: None, serve_done=lambda n: n >= 2, stop_requested=lambda: False)
        keep_R = dr.Runner
        dr.Runner = FR
        try:
            rc_ = dr.cmd_serve(C2_, {}, io_, True)
        except BaseException as e_:
            rc_ = repr(e_)
        finally:
            dr.Runner = keep_R
        msgs = [json.loads(x).get('message', '') for x in stats]
        chk('H 첫 주문이 TypeError 로 죽어도 serve 는 안 죽고 둘째 주문을 함', rc_ == 0 and len(runs) == 2, (rc_, len(runs)))
        chk('H 죽은 일은 failed 상태 + 이유 + 바퀴 0 으로 알림', any('오류' in m and 'TypeError' in m for m in msgs) and (0.0, 0.0) in sent, [m for m in msgs if '오류' in m][:1])
    # I 11/23 실물 17:32 (주차 수용): 닿기 전 작은 양의 간격은 물러나지 않음, 닿음만 다시
    if 'I' in parts:
        import yaml
        C_ = yaml.safe_load(open(cfgp))
        contact = float(C_['park']['contact_gap_m'])
        gmin = float(C_['geom']['side_min_gap_m'])
        gr = C_['park_ok']['gap_range_m']
        chk('I 설정 park.contact_gap_m 기본 0.003', abs(contact - 0.003) < 1e-9, contact)
        chk('I 모서리 1.0 cm (최소 1.2 cm 아래, 닿기 전) -> tight (물러나지 않음)', dr.park_gap_verdict(0.010, gmin, contact) == 'tight')
        chk('I 모서리 1.0 cm 끝 확인 범위 안 -> 주차 수용', gr[0] <= 0.010 <= gr[1], gr)
        chk('I 모서리 0.2 cm -> contact (멈추고 다시)', dr.park_gap_verdict(0.002, gmin, contact) == 'contact')
        chk('I 0.3 cm (경계, 잡음 포함) -> contact', dr.park_gap_verdict(0.003, gmin, contact) == 'contact')
        chk('I 0.2 cm 은 끝 확인 범위 밖 -> 실패 -> 다시', not (gr[0] <= 0.002 <= gr[1]))
        chk('I 1.2 cm 이상 -> ok', dr.park_gap_verdict(0.012, gmin, contact) == 'ok' and dr.park_gap_verdict(0.03, gmin, contact) == 'ok')
        # 판 옆 진입 (side_guard): 1.0 cm 는 안 멈추고 진행 방향만 고침, 0.2 cm 는 SideTooClose
        e_ok = {'d': -(0.11 + 0.010), 'phi': 0.0, 'n': 20, 'front': None}

        def guard(gap):
            rn_ = dr.Runner.__new__(dr.Runner)
            e_ = {'d': -(0.11 + gap), 'phi': 0.0, 'n': 20, 'front': None}
            rn_.__dict__.update(c=C_, side_wall=(-1.0, 0.14), _sg_t=1e12, _sg=e_, halt=lambda: None,
                                model_side=lambda *a, **k: None, log=lambda m: None)
            try:
                dr.Runner.side_guard(rn_, (0.0, 0.0, 0.0), 0.0, 0.1)
                return None
            except dr.SideTooClose as x_:
                return x_
        chk('I side_guard 간격 1.0 cm -> 멈추지 않음', guard(0.010) is None, guard(0.010))
        chk('I side_guard 간격 0.2 cm -> SideTooClose (다시)', isinstance(guard(0.002), dr.SideTooClose))
    # J 11/23 실물 17:32 (scan 에 판 쪽): 왼쪽·오른쪽 주차 모두 scan 요청이 side + 판 방향을 싣는다
    if 'J' in parts:
        import yaml
        C_ = yaml.safe_load(open(cfgp))
        for want, sw, py, bearing in (('left', 1.0, 0.30, 90.0), ('right', -1.0, -0.30, -90.0)):
            sent = []
            rn_ = dr.Runner.__new__(dr.Runner)
            rn_.__dict__.update(c=json.loads(json.dumps(C_)), live=True, holder_sw=sw, seat_side={}, seen=[], log=lambda m: None, stage=lambda x: None,
                                reg={'holder': {'center': [1.0, py], 'yaw': 0.0}}, pose=lambda: (1.0, 0.0, 0.0),
                                arm=lambda req, st: sent.append(req) or False, io=SimpleNamespace())
            out = dr.Runner.holder_scan(rn_, 'cup')
            r = sent[0] if sent else {}
            chk('J %s 주차 scan 요청: cmd scan + side %s' % (want, want), r.get('cmd') == 'scan' and r.get('side') == want, r)
            chk('J %s 주차 scan 요청: board_bearing_deg %+.0f' % (want, bearing), abs(r.get('board_bearing_deg', 999) - bearing) < 0.5, r)
            chk('J scan 요청 기존 필드 (objects) 그대로 = 호환', r.get('objects') == [C_['items']['cup']['object']] and out == ([], 'scan_fail'), r)
        rn_.reg = {}
        f_ = dr.Runner.furniture_side_fields(rn_, C_['holder'])
        chk('J 등록 위치를 모르면 side 만 (bearing 없음)', f_ == {'side': 'right'}, f_)
    # L 11/23 리드 '팔 끔' (--no-arm / arm.off): 주문 끝까지·중단 때도 /ts/arm/* 명령 0 개, 주차는 그대로
    if 'L' in parts:
        rc, st, txt = run('L_noarm', ['run', '--live', '--fake', '--no-arm', '--items', 'plate,cup'], dict(FAKE_SCENE='layout'), tmo=1500)
        n_arm = txt.count('[fake] /ts/arm/') + txt.count('== 팔 ')
        parks = [ln.split("'name': '")[1].split("'")[0] for ln in txt.splitlines() if ln.startswith('[fake] 주차 {')]
        stat = [json.loads(ln.split('/ts/demo/status ', 1)[1]) for ln in txt.splitlines() if ln.startswith('[fake] /ts/demo/status ')]
        chk('L 팔 끔: 주문 끝 성공, /ts/arm/* 명령 0 개', rc == 0 and '): 성공' in txt and n_arm == 0, (rc, n_arm))
        chk('L 팔 끔: 주차는 식기함·식탁 물건마다', parks == ['holder', 'table1_seat1@plate', 'holder', 'table1_seat1@cup'], parks)
        chk('L 팔 끔: scan 건너뜀 로그 2 번, 결과 done (arm off)', txt.count('[팔 끔] scan 건너뜀') == 2 and bool(stat)
            and stat[-1].get('result') == 'done (arm off)', stat[-1:] and stat[-1].get('result'))
        rc, st, txt = run('L_noarm_abort', ['run', '--live', '--fake', '--no-arm', '--items', 'plate'], dict(FAKE_SCENE='layout', FAKE_STOP='20'), tmo=600)
        n_arm = txt.count('[fake] /ts/arm/') + txt.count('== 팔 ')
        chk('L 팔 끔 + 중단 (/ts/demo/stop): 바퀴 0, /ts/arm/stop 포함 팔 명령 0 개', '중단' in txt and n_arm == 0, n_arm)
    # K 11/23 리드 '집기 건너뜀' (--skip-pick / pick.skip): 주문 한 번 = 식기함 주차 + scan, 식탁 주차, 집기·놓기 명령 없음, 물건마다 skipped
    if 'K' in parts:
        rc, st, txt = run('K_skip', ['run', '--live', '--fake', '--skip-pick', '--items', 'plate,cup'], dict(FAKE_SCENE='layout'), tmo=1500)
        import re as _re
        armlines = [ln for ln in txt.splitlines() if '== 팔 ' in ln]
        cmds = [json.loads(ln.split(': ', 1)[1]).get('cmd') for ln in armlines if ': {' in ln]
        recs_ = [json.loads(ln.split('  물건 ', 1)[1]) for ln in txt.splitlines() if '  물건 {' in ln]
        parks = [ln.split("'name': '")[1].split("'")[0] for ln in txt.splitlines() if ln.startswith('[fake] 주차 {')]
        stat = [json.loads(ln.split('/ts/demo/status ', 1)[1]) for ln in txt.splitlines() if ln.startswith('[fake] /ts/demo/status ')]
        chk('K 주문 끝: 성공 (rc 0)', rc == 0 and '): 성공' in txt, rc)
        reused = txt.count('닿음 예측 -> scan 생략')
        # 11/23 리드 (시간): 두 번째 물건이 첫 scan 자리로 같은 옆면·s 에서 닿음 예측이면 scan 생략 (pick.skip_reuse_scan)
        chk('K 팔 명령은 scan 뿐 (get/pick/place 없음), 생략한 만큼 적음', cmds == ['scan'] * (2 - reused) and reused <= 1, (cmds, reused))
        chk('K scan 요청에 side', len(armlines) == 2 - reused and all('"side": "left"' in ln for ln in armlines), armlines[:1])
        chk('K 주차: 식기함·식탁 물건마다 차례로', parks == ['holder', 'table1_seat1@plate', 'holder', 'table1_seat1@cup'], parks)
        chk('K 물건마다 skipped (실패 아님)', len(recs_) == 2 and all(r.get('skipped') and r.get('ok') and r.get('pick_skipped') and r.get('place_skipped') for r in recs_), recs_)
        chk('K 음성 집기 건너뜀 x2·놓기 건너뜀 x2', txt.count('음성: 집기 건너뜀') == 2 and txt.count('음성: 놓기 건너뜀') == 2)
        chk('K 쥔 물체 없음: 팔 일 없음, 물건 결과에 pick_s 가 scan 시간', all(r.get('pick_code') in ('ok', 'reused') for r in recs_) and recs_[0].get('pick_code') == 'ok')
        chk('K 끝에 처음 자리로 (home 결과)', '"stage": "home"' in txt, '')
        chk('K 전체 결과 done (pick skipped)', bool(stat) and stat[-1].get('state') == 'done' and stat[-1].get('result') == 'done (pick skipped)', stat[-1:] and stat[-1].get('result'))
        chk('K 실패 목록 비어 있음 (건너뜀은 실패 아님), 한 일 = 두 물건', bool(stat) and stat[-1].get('failed') == [] and stat[-1].get('done') == ['plate', 'cup'], stat[-1:] and (stat[-1].get('failed'), stat[-1].get('done')))
    return res


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'navgoal':
    R = navgoal(parts=os.environ.get('NAVGOAL_PARTS', 'ABCDEFGHIJKL'))
    print('통과 %d / %d' % (sum(x[1] for x in R), len(R)))
    sys.exit(0 if all(x[1] for x in R) else 1)
