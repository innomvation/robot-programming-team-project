#!/usr/bin/env python3
"""demo_runner 의 가짜 세상 (ROS 없이 1명 4개 전체 흐름 시험): 바퀴 운동학 + 라이다 + 팔 응답을 흉내 낸다.

  python3 demo_runner.py run --fake [--items plate,cup,spoon,chopsticks] [--steps ...]
  FAKE_SPEED=4 (시계 배속)  FAKE_SEED=1 (배치·출발·잡음)  FAKE_FAIL=pick:cup,place:spoon (그 물건 첫 시도를 일부러 실패)
  FAKE_OUT=결과.json (끝나면 요약을 씀)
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
TABLE_TRUE = (0.651, 0.609)
ARM_REACH = float(os.environ.get('FAKE_ARM_REACH', '0.05'))   # 팔(손목 화면 맞추기)이 앞뒤로 고칠 수 있는 양 (가정)
CHAIR_R, CHAIR_S = 0.012, 0.40
GRAZE_DROP_DEG = None          # (예전 고정 60°) -> 거리에 따른 실측 모델 (ray_scan)


def _clear(p, W, keys=('holder', 'table', 'table2'), m=0.3):
    for key in keys:
        c, y = W[key]
        dims = HOLDER_TRUE if key == 'holder' else TABLE_TRUE
        if dr.seg_hits_rect(np.asarray(p, float), np.asarray(p, float) + np.array([1e-6, 0.0]), c, y, dims, m):
            return False
    return True


def make_world(rng):
    """무작위 배치 하나 (벽 없음, 강의실 바닥). 반환 dict (세상 좌표).
    식기함 + 식탁 2개 (시뮬 scenario: 1번 (-0.65, -1.30), 2번 (-0.65, -2.50)) 각각 ±0.3 m, ±20°.
    의자: 식탁마다 건너편 1개. 책상 2개 (1.2 x 0.6, 다리 4개) 를 작업 구역 가운데에서 1.5~4 m. 사람 3명 (다리 2개) 이 왔다 갔다."""
    while True:
        W = {}
        W['holder'] = (np.array([0.30, 0.0]) + rng.uniform(-0.3, 0.3, 2), math.radians(rng.uniform(-20, 20)))
        W['table'] = (np.array([-0.65, -1.30]) + rng.uniform(-0.3, 0.3, 2), math.radians(rng.uniform(-20, 20)))
        W['table2'] = (np.array([-0.65, -2.50]) + rng.uniform(-0.3, 0.3, 2), math.radians(rng.uniform(-20, 20)))
        polys = {k: np.array(dr.rect_corners(W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE)) for k in ('holder', 'table', 'table2')}
        if min(np.linalg.norm(a - b) for a in polys['holder'] for b in polys['table']) < 0.55:
            continue           # 식탁이 식기함 컵 자리(판 왼쪽 LIMO)를 막지 않게
        if min(np.linalg.norm(a - b) for a in polys['table'] for b in polys['table2']) < 0.45:
            continue
        legs = []              # (중심, 반지름)
        for key in ('table', 'table2'):         # 의자: 식탁 건너편 (식기함 반대쪽)
            tc, ty = W[key]
            n_t = np.array([math.sin(ty), -math.cos(ty)])
            c = tc + n_t * (TABLE_TRUE[1] / 2 + 0.28) + rng.uniform(-0.1, 0.1, 2)
            legs += [(p, CHAIR_R) for p in dr.rect_corners(c, ty + rng.uniform(-0.3, 0.3), (CHAIR_S - 0.04, CHAIR_S - 0.04))]
        center = np.array([-0.5, -1.2])
        desks = []
        for _ in range(2):     # 책상 (다리 반지름 2 cm) 1.5~4 m
            for _t in range(50):
                a, d = rng.uniform(-math.pi, math.pi), rng.uniform(1.5, 4.0)
                c = center + d * np.array([math.cos(a), math.sin(a)])
                if _clear(c, W, m=0.9) and all(np.linalg.norm(c - q) > 1.4 for q in desks):
                    desks.append(c)
                    legs += [(p, 0.02) for p in dr.rect_corners(c, rng.uniform(-math.pi, math.pi), (1.15, 0.55))]
                    ch = c + rng.uniform(0.55, 0.7) * np.array([math.cos(a + 1.0), math.sin(a + 1.0)])      # 책상 옆 의자
                    legs += [(p, CHAIR_R) for p in dr.rect_corners(ch, rng.uniform(-math.pi, math.pi), (CHAIR_S - 0.04, CHAIR_S - 0.04))]
                    break
        start = (rng.uniform(-2.6, -1.7), rng.uniform(-0.5, 0.6), rng.uniform(-math.pi, math.pi))
        if any(np.linalg.norm(np.array(start[:2]) - np.asarray(q)) < 0.6 for q, _ in legs):
            continue
        people = []            # 사람: 두 점 사이를 0.4~0.6 m/s 로 왕복, 다리 2개 (반지름 5 cm, 걸음마다 앞뒤로 흔들림)
        for _ in range(3):
            for _t in range(100):
                a0, a1 = rng.uniform(-math.pi, math.pi, 2)
                p0 = center + rng.uniform(1.2, 3.0) * np.array([math.cos(a0), math.sin(a0)])
                p1 = center + rng.uniform(1.2, 3.0) * np.array([math.cos(a1), math.sin(a1)])
                if np.linalg.norm(p1 - p0) < 1.5:
                    continue
                if any(dr.seg_hits_rect(p0, p1, W[k][0], W[k][1], HOLDER_TRUE if k == 'holder' else TABLE_TRUE, 0.35)
                       for k in ('holder', 'table', 'table2')):
                    continue
                people.append((p0, p1, rng.uniform(0.4, 0.6), rng.uniform(0, 100)))
                break
        W.update(legs=legs, people=people, start=start, desks=desks)
        return W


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
        segs += [(p[i], p[(i + 1) % 4], True) for i in range(4)]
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
    for A, B, black in world_segments(W):
        e = B - A
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        w = A - O
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[0] * e[1] - w[1] * e[0]) / den
            sgm = (w[0] * d[:, 1] - w[1] * d[:, 0]) / den
        ok = (np.abs(den) > 1e-9) & (t > 0) & (sgm >= 0) & (sgm <= 1)
        hit_r = np.where(ok, t, np.inf)
        closer = hit_r < r
        r = np.where(closer, hit_r, r)
        if black:      # 검은 면: 비스듬하면 반사가 안 옴. 단 빔은 막힘 -> 그 빔은 '못 잼'(0)
            nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
            cosi = np.abs(d @ nrm)
            # 실측 (11/18 스캔, 식탁 검은 면): 반사가 오는 가장 비스듬한 각이 거리에 따라 줄어듦
            # 0.5 m 약 77°, 1 m 약 63°, 1.5 m 약 47°, 2 m 넘게 약 32° -> cos(입사각) > clip(0.45 r, 0.2, 0.85)
            cmin = np.clip(0.45 * hit_r, 0.2, 0.85)
            dropped = np.where(closer, cosi < cmin, dropped)
        else:
            dropped = np.where(closer, False, dropped)
    r = np.where(dropped, -1.0, r)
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
        cfg['poses_path'] = os.path.join(tmp, 'poses.yaml')
        cfg['log_root'] = os.path.join(tmp, 'logs')
        cfg.setdefault('geom', {})['objects_path'] = os.path.join(tmp, 'objects.yaml')
        lcfg['stations_path'] = os.path.join(tmp, 'stations.yaml')
        self.W = make_world(RNG)
        dr.save_yaml(cfg['poses_path'], {'poses': {'home': [round(float(x), 4) for x in self.W['start']]}})   # 출발 자리만 기록
        dr.save_yaml(lcfg['stations_path'], {'stations': {}})                                               # 가르친 자리 없음
        self.true = self.W['start']
        self.odom = dr.compose(self.W['start'], (0.05, -0.03, math.radians(3.0)))   # 출발 때 이미 틀린 odom
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.vis, self.arm = None, {'busy': False}
        self.fail = {tuple(x.split(':')) for x in os.environ.get('FAKE_FAIL', '').split(',') if ':' in x}
        self.holding = None
        self.parks, self.placed_true = [], {}
        self.J = Judge()
        self.t_start = time.time()
        self.orders_sent = set()
        self.statuses = []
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
        self.T_MID, self.T_U, self.T_N = side_frame(self.W)
        self.T_IN = -self.T_N                                       # 식탁 안쪽 (LIMO 오른쪽)
        self.T_R = np.array([self.T_IN[1], -self.T_IN[0]])          # 손님 오른쪽 (demo_runner.seat_axes 와 같은 틀)
        self.running = True
        threading.Thread(target=self._sim, daemon=True).start()
        hc, hy = self.W['holder']
        tc, ty = self.W['table']
        print('[fake] 씨앗 %d, 식기함 (%.2f, %.2f, %+.0f°), 식탁 (%.2f, %.2f, %+.0f°), 출발 (%.2f, %.2f, %+.0f°), 임시 %s, 시계 %.0f 배' % (
            SEED, hc[0], hc[1], math.degrees(hy), tc[0], tc[1], math.degrees(ty), self.W['start'][0], self.W['start'][1],
            math.degrees(self.W['start'][2]), tmp, time.k))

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
        while self.running:
            now = time.time()
            dt, last = min(0.1, now - last), now
            v, w = self.cmd if now - self.cmd_t < 0.3 else (0.0, 0.0)
            self.true = dr.compose(self.true, (v * dt, 0.0, w * dt))
            nv, nw = 1.03 + RNG.normal(0, 0.02), 1.05 + RNG.normal(0, 0.03)
            self.odom = dr.compose(self.odom, (nv * v * dt, 0.0, nw * w * dt))
            k += 1
            if (v or w) and k % 3 == 0:
                cl = self._body_clear()
                if cl < 0.01 and cl < self.min_clear - 0.002:
                    print('[fake] !! 몸이 가구에 %.1f cm (참 자세 %.2f, %.2f, %+.0f°, 명령 v %.2f w %.2f)' % (
                        100 * cl, self.true[0], self.true[1], math.degrees(self.true[2]), v, w), flush=True)
                self.min_clear = min(self.min_clear, cl)
            time.sleep(0.02)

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

    def depth_frame(self):     # 장애물 없는 먼 벽 (깊이 장애물 판단 자체는 실물 사진으로 따로 시험)
        return np.full((480, 640), 3000, np.uint16), [489.76, 0, 324.6, 0, 489.76, 210.8, 0, 0, 1]

    def color(self):           # 컬러는 흉내 안 냄 (밝기 검사는 건너뜀)
        return None

    def arm_traj(self, req):
        self.arm = {'busy': False, 'ros_run_id': req['id'], 'q': req['waypoints'][-1]['q']}

    def depth_legs(self, lcfg):
        return np.zeros((0, 2)), -0.10

    def send(self, v, w):
        self.cmd, self.cmd_t = (v, w), time.time()

    def arm_status(self):
        return self.arm

    def vision(self):
        return self.vis

    def arm_req(self, req):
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
            self.placed_true[req['object']] = np.array(p)

        def done():
            time.sleep(15.0)       # 실물 pick carry 17 s, place 18.6 s (11/18)
            if req['cmd'] == 'pick':
                self.holding = None if fail else req.get('object')
            self.vis = {'id': req['id'], 'cmd': req['cmd'], 'ok': not fail, 'held': not fail, 'n_looks': 1,
                        'why': ('팔이 닿지 않음 (가짜)' if need else '일부러 실패') if fail else None, 'boxes': [[100, 100, 300, 300, 0.9]]}
            if need:
                self.vis['need_move'] = need
        threading.Thread(target=done, daemon=True).start()

    def arm_stop(self):
        print('[fake] /ts/arm/stop')

    def say(self, text):
        print('[fake] say: %s' % text)

    def stop_requested(self):
        return False

    # 주문·상태 (serve --fake): FAKE_ORDER 는 2 s 뒤에, FAKE_ORDER2 는 실행 중 40 s 뒤에 (거절 확인)
    def next_order(self):
        now = time.time() - self.t_start
        for k, at in (('FAKE_ORDER0', 1.0), ('FAKE_ORDER', 2.5), ('FAKE_ORDER2', 40.0)):
            v = os.environ.get(k)
            if v and k not in self.orders_sent and now >= at:
                self.orders_sent.add(k)
                print('[fake] /ts/order "%s"' % v, flush=True)
                return v
        return None

    def serve_done(self, n_runs):
        return n_runs >= 1

    def status(self, js):
        self.statuses.append(js)
        if len(self.statuses) == 1 or '"seq": ' in js and json.loads(js).get('step') != getattr(self, '_last_step', None):
            print('[fake] /ts/demo/status %s' % js, flush=True)
            self._last_step = json.loads(js).get('step')

    def clear_stop(self):
        pass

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
        """참: 식기함 판 기준 LIMO (간격 = 바퀴 바깥 ~ 판 긴 변, 앞뒤 = 판 가운데 기준, 각도 = 긴 변과)."""
        c, y = self.W['holder']
        rel = dr.compose(dr.inv((c[0], c[1], y)), self.true)
        yaw = math.degrees(dr.yaw_near(rel[2], 0.0, math.pi))
        return {'gap': round(abs(rel[1]) - HOLDER_TRUE[1] / 2 - 0.11, 4), 'along': round(rel[0], 4), 'yaw': round(yaw, 2)}

    def true_gap(self):
        """지금 LIMO 와 식탁 자리 변: (간격 m = 바퀴 바깥 ~ 면, 면 따라 LIMO 위치 (면 가운데 기준, 앞 +), 면과 각도 °)."""
        p = np.array(self.true[:2])
        lat = float((p - self.T_MID) @ self.T_N)
        return lat - 0.11, float((p - self.T_MID) @ self.T_U), math.degrees(dr.la.wrap(self.true[2] - math.atan2(self.T_U[1], self.T_U[0])))

    def parked(self, name):
        arm_x = float(self.cfg['layout']['arm_x'])
        if name.startswith('table'):
            g, a, yaw = self.true_gap()
            it = dr.item_of(name)
            want = -arm_x - (float(self.cfg['items'][it]['uv'][0]) if it else 0.0)
            self.parks.append({'name': name, 'gap': g, 'along_err': a - want, 'yaw': yaw})
            print('[fake] %s 참 주차: 간격 %.1f cm (목표 3), 면 따라 %+.1f cm, 각도 %+.2f°' % (name, g * 100, (a - want) * 100, yaw))
        else:
            e = self.holder_err()
            self.parks.append({'name': name, 'gap': e['gap'], 'along_err': e['along'], 'yaw': e['yaw']})
            print('[fake] %s 참 주차: 간격 %.1f cm (목표 3), 판 가운데 기준 앞뒤 %+.1f cm, 각도 %+.2f°' % (name, e['gap'] * 100, e['along'] * 100, e['yaw']))

    def placed(self, it, pl):
        p = self.placed_true.get(it)
        if p is None or isinstance(p, dict):
            return
        uv = self.cfg['items'][it]['uv']
        ideal = self.T_MID + uv[0] * self.T_R + uv[1] * self.T_IN
        e = p - ideal
        inset = float((p - self.T_MID) @ self.T_IN)
        g, a, yaw = self.true_gap()
        self.placed_true[it] = {'err_u': float(e @ self.T_R), 'err_v': float(e @ self.T_IN), 'inset': inset, 'gap': g, 'yaw': yaw}
        print('[fake] %s 놓인 자리: 배치 오차 손님 좌우 %+.1f cm, 안쪽 %+.1f cm, 가장자리에서 %.1f cm (간격 %.1f cm)' % (
            it, 100 * e @ self.T_R, 100 * e @ self.T_IN, 100 * inset, 100 * g))

    def report(self, rn):
        print('\n[fake] ===== 1명 자리 결과 (씨앗 %d, 시계 %.0f 배, 시간은 가짜 세상 초) =====' % (SEED, time.k))
        print('| 물건 | 결과 | 식기함 주차 s | 집기 s | 식탁 주차 s | 놓기 s | 물건 전체 s | 참 간격 cm | 배치 오차 좌우/안쪽 cm | 가장자리에서 cm |')
        print('|---|---|---|---|---|---|---|---|---|---|')
        items = getattr(rn, 'items_done', [])
        for r in items:
            p = self.placed_true.get(r['item'])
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
                json.dump({'seed': SEED, 'ok': all(r.get('ok') for r in items) and len(items) == len(rn.c['objects']) and
                           not any(r.get('stage') == 'abort' for r in rn.results),
                           'items': [{k: v for k, v in r.items() if k != 'plan'} for r in items],
                           'placed': {k: v for k, v in self.placed_true.items() if isinstance(v, dict)},
                           'parks': self.parks, 'judge': js, 'min_clear': self.min_clear, 'total_s': time.time() - rn.t0,
                           'abort': [r.get('why') for r in rn.results if r.get('stage') == 'abort'],
                           'world': {'holder': [list(map(float, self.W['holder'][0])), self.W['holder'][1]],
                                     'table': [list(map(float, self.W['table'][0])), self.W['table'][1]],
                                     'table2': [list(map(float, self.W['table2'][0])), self.W['table2'][1]], 'start': list(self.W['start'])},
                           'reg': reg, 'obj_off': self.obj_off, 'need_move': self.n_need}, f, ensure_ascii=False, default=float)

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
            pose = (rng.uniform(-3.0, 1.2), rng.uniform(-2.6, 1.2), rng.uniform(-math.pi, math.pi))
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


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'bench':
    bench(int(sys.argv[2]) if len(sys.argv) > 2 else 500)
