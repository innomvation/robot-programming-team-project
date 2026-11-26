#!/usr/bin/env python3
"""LIMO 혼자 시연 실행기 (얇은 실행기): 있는 조각을 순서대로 잇는다.

  1명 자리 세팅: 물건마다 (접시 -> 컵 -> 숟가락 -> 젓가락)
    식기함 자리로 이동(odom 닫힌 고리) -> 라이다 주차(다리) -> 팔 pick carry(손목 카메라) -> 식기함에서 앞으로 빠져 회전
    -> 식탁 자리 뒤 같은 줄 (본체 카메라로 식탁 확인) -> 옆면 직선으로 줄 맞추기 -> 곧게 들어가 간격 3 cm 평행 주차
    -> 자리 배치(면 가운데 + 물건별 u, v)로 놓을 점 계산, 팔이 안 닿으면 면을 따라 앞뒤로 / 빠졌다가 다시 -> 팔 place -> 앞으로 빠짐
  -> 복귀. 실패하면 한 번 더, 그래도 안 되면 음성으로 알리고 다음 물건. 음성은 say_node(/ts/say).

  python3 demo_runner.py run   [--live] [--steps holder,pick,table,place,home] [--items plate,cup,spoon,chopsticks] [--start-at home]
  python3 demo_runner.py check                 # 토픽·자리 기록·지금 보이는 다리 확인 (읽기만)
  python3 demo_runner.py detect [--n 10]       # 지금 라이다로 식기함·식탁을 크기로 판별·주차 자리 계산 (읽기만)
  python3 demo_runner.py pose NAME             # 지금 odom 자세를 자리 NAME 으로 기록 (읽기만)
  python3 demo_runner.py run --fake            # 가짜 세상(라이다·바퀴·팔)으로 전체 흐름 시험 (ROS 없이)
  python3 demo_runner.py goto                  # 목표 대기: /ts/nav/goal -> 실행기 길 찾기 (지역 지도 + A*), 상태 /ts/nav/goal/status
  python3 demo_runner.py serve --live          # 앱 주문·배달 대기 (쉬는 중에는 /ts/nav/goal 도 받음)

이동은 모두 실행기 길 찾기 (geo_drive: 지역 지도 5 cm 칸 + A*, nav.backend legacy, 리드 11/22·11/23). Nav2 (nav2_client) 는 비교한 대안으로 남겨 둠.

기본은 DRY: 바퀴·팔·음성 명령을 보내지 않고 계획만 로그로 낸다. --live 일 때만 보낸다.
ROS 연결: 센서·바퀴(limo_jazzy 컨테이너)·팔(open_manipulator·physical_ai_server)·음성·이 실행기(ts_apps 컨테이너)가 모두 Jazzy, 같은 도메인
(limo_jazzy.sh 가 ROS_DOMAIN_ID·ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST·FASTDDS_BUILTIN_TRANSPORTS=UDPv4 를 넣는다)이라 컨텍스트 하나로 다 보인다.
예전 호스트 Humble 때의 ROS_LOCALHOST_ONLY 1/0 컨텍스트 둘은 없앴다 (docs/setup/limo_jazzy_port.md 9절).
"""
import argparse
import re
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

import numpy as np


def free_dist_cells(free):
    """빈 칸(True)에서 가장 가까운 막힌 칸까지 거리(칸 단위).
    scipy.ndimage.distance_transform_edt 와 같은 값. ts_apps(Jazzy) 이미지에는 scipy 가 없어 OpenCV 로 계산한다."""
    import cv2
    return cv2.distanceTransform(np.ascontiguousarray(free, dtype=np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_DIR = os.path.expanduser(os.environ.get('TS_NAV_DIR', os.path.join(HERE, '..', 'nav')))
sys.path.insert(0, NAV_DIR)          # lidar_align.py, align_station.py, aruco_align.py (feature/aruco-align, deploy_demo.sh 가 복사)
import lidar_align as la            # noqa: E402
import align_station as als         # noqa: E402
sys.path.insert(0, HERE)
import geom_detect as gd            # noqa: E402  라이다 윤곽 크기로 식기함·식탁 판별 (가르치기 없이)
import nav2_client                  # noqa: E402  (비교한 대안, 기본 안 씀) nav.backend: nav2 일 때만 geo_drive 를 Nav2 로. 11/22 리드: 모든 이동은 실행기 길 찾기 (legacy)

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


class Abort(Exception):
    pass


class ParkGone(Abort):
    """주차 도중 그 가구 등록이 사라짐 (다시 등록 등). park_side 가 받아 그 주차만 실패로 끝냄. 못 받은 곳에서는 Abort 로 이유와 함께 중단."""


class BgSeen(Abort):
    """찾는 중 이동하며 찾던 종류 후보를 봄 (멈추고 확인). 메시지에 '후보' 가 들어감 (예전 Nav2 경로와 같은 처리)."""


class GoalPreempted(Abort):
    """/ts/nav/goal 목표로 가는 중에 새 목표가 옴 (앞 목표 취소 -> 새 목표로). 목표 이동(goto·serve 쉬는 중)에서만 생긴다."""


class NoPath(Abort):
    """등록한 가구를 피하는 길이 없음 (검은 스커트는 비스듬히 보면 라이다에 안 보여 장애물 정지로 못 막는다 -> 곧게 가지 않음)."""
    pass


class SideTooClose(Abort):
    """판 옆을 나란히 가다가 옆 간격이 최소 간격 아래로 줄어 멈춤 (주차면 빠졌다가 다시, 아니면 중단)."""


class SideLost(Exception):
    """옆면 따라가기 중 옆면을 못 잼 (그 주차만 실패)."""


class Blocked(Exception):
    def __init__(self, why, v=0.0, w=0.0):
        super().__init__(why)
        self.v, self.w = v, w


# ---------------------------------------------------------------- 2D 자세 (x, y, yaw)
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], la.wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def load_yaml(p):
    p = os.path.expanduser(p)
    if not os.path.exists(p):
        return {}
    with open(p) as f:
        return yaml.safe_load(f) or {}


def save_yaml(p, d):
    d = json.loads(json.dumps(d, default=lambda x: x.tolist() if hasattr(x, 'tolist') else float(x)))   # numpy 수 -> 보통 수
    p = os.path.expanduser(p)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p + '.tmp', 'w') as f:
        yaml.safe_dump(d, f, allow_unicode=True, sort_keys=False)
    os.replace(p + '.tmp', p)


def depth_to_legs(z, K, cfg, lcfg, step=2):
    """깊이(mm, uint16 HxW) + 내부 파라미터 K -> (다리 중심 (N,2) base_link, 바닥 높이 m). 카메라 = color optical frame (LIMO 11/18 TF)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    zz = z[::step, ::step].astype(np.float64) / 1000.0
    v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
    ok = (zz > 0.2) & (zz < float(cfg['depth_max_m']))
    zz, u, v = zz[ok], u[ok], v[ok]
    if len(zz) < 100:
        return np.zeros((0, 2)), None
    cx_, cy_, cz_ = cfg['cam_xyz']
    xb = cx_ + zz                                   # optical z -> base x
    yb = cy_ - (u - cx) / fx * zz                   # optical x -> base -y
    hb = cz_ - (v - cy) / fy * zz                   # optical y -> base -z
    near = xb < 1.5                                 # 바닥 높이 = 가까운 점 높이 분포의 아래쪽 무리
    hist, edges = np.histogram(hb[near] if near.sum() > 50 else hb, bins=np.arange(-0.4, 0.3, 0.01))
    floor = float(edges[np.argmax(hist)] + 0.005)
    lo, hi = cfg['depth_band_m']
    m = (hb > floor + lo) & (hb < floor + hi)
    if m.sum() < 10:
        return np.zeros((0, 2)), floor
    dx, dy = xb[m] - cx_, yb[m] - cy_
    ang, rng = np.arctan2(dy, dx), np.hypot(dx, dy)
    inc = math.radians(float(cfg['depth_bin_deg']))
    a0 = -math.radians(40.0)
    idx = np.clip(((ang - a0) / inc).astype(int), 0, int(math.radians(80.0) / inc))
    ranges = np.full(int(math.radians(80.0) / inc) + 1, np.inf)
    np.minimum.at(ranges, idx, rng)                 # 각 방향에서 가장 가까운 점 = 가상 스캔
    c = dict(lcfg, lidar_offset_x_m=cx_, lidar_offset_y_m=cy_, lidar_yaw_deg=0.0,
             max_range_m=float(cfg['depth_max_m']), leg_min_points=3)
    legs, _ = la.detect_legs(ranges, a0, inc, c)
    return legs, floor


def park_gap_verdict(gap, gmin, contact):
    """주차 옆 간격 판정 (리드 11/23 실물 17:32: 몸 모서리 1.0~1.2 cm 라고 세 번 물러나 판 주차 실패).
    'contact' = 닿았거나 곧 닿음 (gap <= contact: 라이다 잡음 포함) -> 멈추고 물러나 다시.
    'tight'   = 최소 간격 아래지만 아직 닿지 않음 -> 물러나지 않음, 판 쪽 수정만 멈추고 (th_ref <= 0) 옆면 따라 계속.
    'ok'      = 최소 간격 이상."""
    if gap <= contact:
        return 'contact'
    return 'tight' if gap < gmin else 'ok'


def fit_edge(pts, side=-1.0, max_side=1.0, tol=0.015, gap=0.25, rng=None, d_range=None, max_deg=40.0):
    """라이다 점 (N,2) base_link 에서 LIMO 옆(side -1 = 오른쪽)의 곧은 면(식탁 옆면·치마) 하나를 찾는다 (RANSAC 직선 + 끊긴 곳 나누기).
    d_range = (최소, 최대) |선까지 거리|: 이 밖의 직선(벽 등)은 후보에서 뺀다 (기대한 간격 근처의 면만).
    반환 {'phi': 선 방향(rad, LIMO x 기준, ±90° 안), 'd': 원점에서 선까지 부호 있는 거리(왼쪽 +), 'front': 앞 끝점, 'back': 뒤 끝점, 'n', 'rms'} 또는 None."""
    P = np.asarray(pts, float).reshape(-1, 2)
    P = P[(np.abs(P[:, 1]) < max_side) & (P[:, 0] > -0.3) & (np.hypot(P[:, 0], P[:, 1]) < 1.6)]
    PS = P                                 # 쪽(side)은 점의 y 가 아니라 직선까지 거리의 부호로 고른다 (비스듬히 서면 면이 앞에서 가운데를 넘어감)
    if len(PS) < 8:
        return None
    rng = rng or np.random.default_rng(0)
    best = None
    for _ in range(250):
        i, j = rng.choice(len(PS), 2, replace=False)
        v = PS[j] - PS[i]
        L = np.linalg.norm(v)
        if L < 0.05:
            continue
        u = v / L
        if abs(u[1]) > math.sin(math.radians(max_deg)):     # LIMO 와 대략 나란한 면만
            continue
        if u[0] < 0:
            u = -u
        nrm = np.array([-u[1], u[0]])
        dd = float(PS[i] @ nrm)
        if dd * side <= 0 or (d_range is not None and not (d_range[0] <= abs(dd) <= d_range[1])):
            continue
        inl = np.abs((P - PS[i]) @ nrm) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 6:
        return None
    for tol2 in (0.010, 0.006):            # 다듬기: 맞춘 선으로 다시 가까운 점만 (모서리 옆 수직면 점이 끼면 선이 판 쪽으로 1 cm 밀림)
        Q = P[best]
        c0 = Q.mean(axis=0)
        u0 = np.linalg.eigh(np.cov((Q - c0).T))[1][:, 1]
        n0 = np.array([-u0[1], u0[0]])
        nb = np.abs((P - c0) @ n0) < tol2
        if nb.sum() < 6:
            break
        best = nb
    Q = P[best]
    c = Q.mean(axis=0)
    w, V = np.linalg.eigh(np.cov((Q - c).T))
    u = V[:, 1]
    if u[0] < 0:
        u = -u
    t = (Q - c) @ u
    order = np.argsort(t)
    t, Q = t[order], Q[order]
    cuts = np.where(np.diff(t) > gap)[0]
    segs = np.split(np.arange(len(t)), cuts + 1)
    nrm = np.array([-u[1], u[0]])
    seg = min(segs, key=lambda s_: (-len(s_) if len(s_) >= 6 else 0, abs(float(Q[s_].mean(axis=0) @ nrm))))  # 가장 긴 조각
    if len(seg) < 6:
        return None
    Qs = Q[seg]
    c = Qs.mean(axis=0)
    res = (Qs - c) @ nrm
    proj = np.sort((Qs - c) @ u)
    # 끝점 = 마지막 점 + 마지막 점 간격의 절반 (비스듬히 보는 먼 끝은 점 간격이 넓어 실제 모서리보다 안쪽에 마지막 점이 찍힌다)
    hf = 0.5 * float(proj[-1] - proj[-2]) if len(proj) > 1 else 0.0
    hb = 0.5 * float(proj[1] - proj[0]) if len(proj) > 1 else 0.0
    return {'phi': math.atan2(u[1], u[0]), 'd': float(c @ nrm), 'front': (c + u * (proj[-1] + hf)).tolist(),
            'back': (c + u * (proj[0] - hb)).tolist(), 'n': int(len(Qs)), 'rms': float(np.sqrt(np.mean(res ** 2))),
            'front_sp': 2 * hf, 'back_sp': 2 * hb}


def edge_extent(e):
    """fit_edge 결과 직선의 보인 길이 (뒤 끝 ~ 앞 끝, m)."""
    return float(np.hypot(e['front'][0] - e['back'][0], e['front'][1] - e['back'][1]))


def edge_gap_max(P, e, tol=0.02):
    """직선 tol 안 점들을 직선 따라 늘어놓았을 때 가장 큰 빈 곳 (m). 다리 줄 (상판 아래 다리 둘) 이면 0.15 m 넘음."""
    u = np.array([math.cos(e['phi']), math.sin(e['phi'])])
    n = np.array([-u[1], u[0]])
    on = np.asarray(P, float).reshape(-1, 2)
    on = on[np.abs(on @ n - e['d']) < tol]
    al = np.sort(on @ u)
    return float(np.max(np.diff(al))) if len(al) >= 2 else 0.0


def edge_mid(cur, length=None):
    """면 가운데 (지금 LIMO 기준). 두 끝이 다 보이면 (back_cut False) 두 끝의 가운데, 뒤 끝이 라이다 시야 밖이면 앞 끝에서 length/2 뒤."""
    f, b = np.array(cur['front']), np.array(cur['back'])
    u = np.array([math.cos(cur['phi']), math.sin(cur['phi'])])
    if cur.get('back_cut'):
        return f - u * float(length) / 2.0
    fs, bs = float(cur.get('front_sp', 0.0)), float(cur.get('back_sp', 0.0))
    # 멀고 비스듬히 보이는 끝은 빔 간격이 넓어(10 cm 넘게) 끝점이 흔들린다 -> 촘촘한 끝 + 길이/2 를 쓴다
    if fs > 2 * bs and fs > 0.03:
        return b + u * float(length) / 2.0
    if bs > 2 * fs and bs > 0.03:
        return f - u * float(length) / 2.0
    return (f + b) / 2.0


def base_name(name):
    """'table1_seat1@cup#pre' -> 'table1_seat1' (자리 기록·설정 이름)."""
    return name.split('@')[0].split('#')[0]


def item_of(name):
    return name.split('@')[1].split('#')[0] if '@' in name else None


def seat_axes(phi, s):
    """면 방향 phi, 면 쪽 s (-1 = LIMO 오른쪽) -> (손님 오른쪽 r, 식탁 안쪽 n) 단위벡터 (LIMO 기준).
    손님은 LIMO 쪽 가장자리에 앉아 식탁 안쪽을 본다 (시뮬 scenario_layout.seat_frame 과 같은 틀: u = 손님 오른쪽, v = 안쪽)."""
    n = s * np.array([-math.sin(phi), math.cos(phi)])
    return np.array([n[1], -n[0]]), n


def layout_points(mid, phi, s, items):
    """자리 배치 (시뮬 scenario_layout.seat_point 와 같은 계산): 물건 놓을 점 = 면 가운데 + u*손님오른쪽 + v*안쪽. {물건: (x, y)} LIMO 기준."""
    r, n = seat_axes(phi, s)
    mid = np.asarray(mid, float)
    return {k: mid + float(it['uv'][0]) * r + float(it['uv'][1]) * n for k, it in items.items()}


def along_of(uv, s):
    """LIMO 가 면과 나란할 때 물건이 면 가운데보다 LIMO 앞쪽(+x)으로 얼마나 있나."""
    return float(uv[0]) * s


def edge_pose(taught, cur, length=None):
    """가르친(또는 계산한) 직선(자리 기준)과 지금 직선(지금 LIMO 기준) -> 자리 기준 지금 LIMO (x, y, th).
    방향 = 선 각도, 옆 = 선까지 거리, 앞뒤 = 면 가운데 (taught 에 'mid' 가 있을 때) 또는 앞 끝점."""
    th = la.wrap(taught['phi'] - cur['phi'])
    c, s_ = math.cos(th), math.sin(th)
    if taught.get('mid') is not None:
        E, E0 = edge_mid(cur, length), taught['mid']
    else:
        E, E0 = cur['front'], taught['front']
    Er = (c * E[0] - s_ * E[1], s_ * E[0] + c * E[1])
    t = (E0[0] - Er[0], E0[1] - Er[1])
    u = (math.cos(taught['phi']), math.sin(taught['phi']))           # 옆 위치는 끝점보다 튼튼한 '선까지 거리'로 고친다
    nrm = (-u[1], u[0])
    lat_now = t[0] * nrm[0] + t[1] * nrm[1]
    lat_want = taught['d'] - cur['d']
    t = (t[0] + (lat_want - lat_now) * nrm[0], t[1] + (lat_want - lat_now) * nrm[1])
    return t[0], t[1], th


class CleanScan:
    """LaserScan 의 0(못 잼) 을 inf 로 바꾼 사본 (11/18 실측 스캔: 종이컵 다리 덩어리마다 양옆 빔이 0 -> lidar_align.detect_legs 가 다리 0 개)."""
    def __init__(self, msg):
        self.ranges = gd.clean_ranges(msg.ranges).tolist()
        self.angle_min, self.angle_increment = msg.angle_min, msg.angle_increment
        self.header = getattr(msg, 'header', None)


class EdgeFeed(la.LidarFeed):
    """lidar_align.LidarFeed + 직선 자리: 자리에 다리가 있고 보이면 다리, 아니면 가르친 곧은 면(edge)으로 같은 모양의 측정값을 낸다.
    그래서 lidar_align 의 주차 제어기(run_align)를 그대로 쓴다."""
    edge_len = {}      # 자리별로 잰 면 길이 (두 끝이 다 보이고 앞 끝이 가까울 때 잰 값들의 가운데값)
    edge_len_samples = {}

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.lock = threading.RLock()

    def _on_scan(self, msg):
        msg = CleanScan(msg)             # 실물 /scan 은 못 잰 빔을 0 으로 준다 -> lidar_align 이 다리 양옆 0 을 '더 가까운 점'으로 봐 다리를 버림
        if not isinstance(self.lock, type(threading.RLock())):
            return super()._on_scan(msg)
        with self.lock:                  # 다리 결과('안 가르침')가 직선 결과로 바뀌기 전에 읽히지 않게 한 번에
            self._on_scan_edge(msg)

    def _on_scan_edge(self, msg):
        super()._on_scan(msg)
        name = self.station
        ent = self.stations.get(name) if name else None
        if not ent or not ent.get('edge'):
            return
        with self.lock:
            st = dict(self.status.get('station') or {})
        if st.get('visible'):
            st['source'] = 'legs'
            with self.lock:
                self.status['station'] = st
            return
        r = np.asarray(msg.ranges, float)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.05) & (r < 1.6)
        pts = np.stack([self.cfg['lidar_offset_x_m'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        T = ent['edge']
        win = float(self.cfg.get('edge_d_window_m', 0.25))
        cur = fit_edge(pts, side=1.0 if T['d'] > 0 else -1.0, d_range=(max(0.05, abs(T['d']) - win), abs(T['d']) + win))
        st = {'name': name, 'taught': True, 'visible': False, 'n_taught': 1, 'taught_legs': None, 'source': 'edge'}
        if cur is not None and cur['n'] >= 6:
            b = cur['back']                               # 뒤 끝이 라이다 시야 끝(-110°) 근처면 잘린 것
            amin = msg.angle_min + math.radians(4.0)
            cur['back_cut'] = bool(math.atan2(b[1], b[0] - self.cfg['lidar_offset_x_m']) * (1 if b[1] < 0 else -1) < amin)
            bn = base_name(name)
            fr = math.hypot(cur['front'][0] - self.cfg['lidar_offset_x_m'], cur['front'][1])
            if not cur['back_cut'] and fr < float(self.cfg.get('edge_len_range_m', 0.75)):
                # 면 길이: 두 끝이 다 보이고 앞 끝이 가까울 때만 (멀면 빔 간격이 10 cm 넘어 끝점이 부정확). 움직이며 여러 장 -> 가운데값
                g = T.get('geom') or {}
                Lm = math.hypot(cur['front'][0] - cur['back'][0], cur['front'][1] - cur['back'][1])
                lo, hi = g.get('length_range_m', [0.0, 9.0])
                if lo <= Lm <= hi:
                    q = self.edge_len_samples.setdefault(bn, [])
                    q.append(Lm)
                    del q[:-60]
                    if len(q) >= 5:
                        self.edge_len[bn] = float(np.median(q))
            L = self.edge_len.get(bn) or float((T.get('geom') or {}).get('length_m', 0.63))
            x, y, th = edge_pose(T, cur, L)
            if math.hypot(x, y) < self.cfg['max_offset_m'] and abs(math.degrees(th)) < self.cfg['max_offset_deg']:
                st.update({'visible': True, 'fwd_m': x, 'left_m': y, 'turn_deg': math.degrees(th), 'matched': 1, 'rms_m': cur['rms'],
                           'edge_now': cur})
        with self.lock:
            self.status['station'] = st


def edge_geom_entry(g, mid_x):
    """식탁 옆면을 '계산으로' 정한 직선 자리 (가르치지 않음): LIMO 가 옆면과 나란히(phi 0), 간격 gap_m, 면 가운데(두 모서리의 가운데)가
    LIMO 기준 x = mid_x 에 오게. 물건마다 mid_x = 팔 놓는 x(arm_x) - 그 물건의 면 가운데 기준 앞뒤 위치 -> 그 물건 바로 옆에 선다.
    11/18 실물: 모서리 바깥에 비스듬히 서서 접시가 모서리에 걸침 -> 모서리 두 개로 가운데를 정한다."""
    side = -1.0 if g.get('side', 'right') == 'right' else 1.0
    d = side * (0.11 + float(g['gap_m']))
    return {'phi': 0.0, 'd': d, 'mid': [mid_x, d], 'front': [mid_x + float(g['length_m']) / 2, d], 'n': 0, 'geom': dict(g)}


def shift_entry(ent, dx):
    """자리 기록을 LIMO 기준 앞쪽으로 dx 옮긴 것 = LIMO 가 dx 뒤에 섰을 때 보일 모양 (자리 뒤 '들어갈 줄' 자리)."""
    out = {k: v for k, v in ent.items() if k not in ('legs', 'edge')}
    if ent.get('legs'):
        out['legs'] = [[float(p[0]) + dx, float(p[1])] for p in ent['legs']]
    if ent.get('edge'):
        e = dict(ent['edge'])
        for k in ('mid', 'front', 'back'):
            if e.get(k) is not None:
                e[k] = [float(e[k][0]) + dx, float(e[k][1])]
        out['edge'] = e
    return out


def depth_holes(z, K, cfg, near_pts=None, side_wall=None, reach=None, ignore_rect=None):
    """지평선 근처 가운데 칸의 빈칸(깊이 0) 가운데 '가까운 검은 물체' 로 설명해야 하는 비율과 설명.
    빈칸이 생기는 까닭은 둘: (1) 검은 면 (11/18: 판 앞면·윗면 유효 0 %), (2) 밝은 바닥을 비스듬히 볼 때 반사가 안 옴
    (11/19 실물 출발 자리: 0.8~2 m 콘크리트 바닥 줄 82 % 가 0, 라이다 앞은 비어 있었음).
    바닥 기하로 (2) 를 가린다: 같은 열에서 빈칸 아래(가까운 쪽)로 처음 나오는 유효 점의 거리가 X 이면, 바닥에 선 물체가 그 빈칸에
    있으려면 X 보다 멀어야 한다 (더 가까우면 그 아래 줄의 빛을 가렸을 것). 그래서 X 가 검사 거리(앞면 + depth_obstacle_m)보다
    멀면 그 빈칸은 지금 막을 물체가 아니다 (바닥 반사이거나 먼 물체). 아래에 유효 점이 없으면(너무 가까움) 설명 안 됨.
    바닥에 닿지 않는 검은 판(종이컵 다리 위 상판, 카메라 높이 근처)은 이 논리로 못 가리므로, 라이다·가구 모델 점이 통로 안
    검사 거리 안에 있으면 예전처럼 모든 빈칸을 센다 (빈칸 + 가까운 점 = 검은 물체). 반환 (비율, 설명 문자열)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    c = cfg
    H = z.shape[0]
    r0, r1 = max(0, int(cy - c['depth_hole_rows'][0])), int(cy + c['depth_hole_rows'][1])
    c0, c1 = max(0, int(cx - c['depth_hole_cols'])), int(cx + c['depth_hole_cols'])
    win = z[r0:r1, c0:c1]
    if not win.size:
        return 0.0, ''
    hole = win == 0
    near_x = float(c['body_front_m']) + (float(c['depth_obstacle_m']) if reach is None else min(float(c['depth_obstacle_m']), reach))
    use = np.ones(win.shape[1], bool)
    ylim = None
    if side_wall is not None:
        # 계획대로 판 옆을 간격 3 cm 로 나란히 갈 때 (11/19 실물 15:09 주차 마지막에 깊이 정지로 중단): 그 판(검은 상판)은 통로 경계에
        # 걸려 화면 한쪽을 채운다. 몸이 지나갈 곳(그 쪽 몸 반폭 0.115 안)이 검사 거리에서 비치는 열까지만 보고, 그 바깥 열·점은 뺀다.
        # 몸에 실제로 닿을 것(0.115 안)은 그대로 막는다.
        sw, dist = side_wall
        ylim = max(0.115, dist - 0.025)
        Zn = max(0.2, near_x - float(c['cam_xyz'][0]))
        yy = float(c['cam_xyz'][1]) - (np.arange(c0, c0 + win.shape[1]) - cx) / fx * Zn
        use = ~(yy * sw > ylim)
    if ignore_rect is not None:
        # 옆 등록 가구 직사각형(+2 cm)에 검사 거리 안에서 닿는 열 = 그 가구 (검은 상판) 가 채움 -> 뺌 (그 너머는 그 가구에 가려 어차피 안 보임)
        x0c, y0c = float(c['cam_xyz'][0]), float(c['cam_xyz'][1])
        cols = np.arange(c0, c0 + win.shape[1])
        tdir = -(cols - cx) / fx
        for i_, t_ in enumerate(tdir):
            if not use[i_]:
                continue
            xs = np.linspace(float(c['body_front_m']), near_x, 12)
            if in_rects(np.stack([xs, y0c + t_ * (xs - x0c)], axis=1), ignore_rect, pad=0.02).any():
                use[i_] = False
    if not use.any():
        return 0.0, ''
    hole = hole[:, use]
    if near_pts is not None and len(near_pts):
        P = np.asarray(near_pts, float).reshape(-1, 2)
        half = float(c['corridor_half_m']) + 0.03      # 통로 안, 검사 거리 안의 점만 (그보다 먼 의자·사람은 아직 막을 물체가 아님)
        m = (P[:, 0] > c['body_front_m'] - 0.02) & (P[:, 0] < near_x) & (np.abs(P[:, 1]) < half)
        if ylim is not None:
            m &= ~(P[:, 1] * side_wall[0] > ylim)
        if ignore_rect is not None:
            m &= ~in_rects(P, ignore_rect, pad=0.02)
        if m.sum() >= 2:
            return float(hole.mean()), '라이다·가구 점이 앞 %.2f m 에 있음' % (float(P[m][:, 0].min()) - c['body_front_m'])
    sub = z[r0:, c0:c1]
    val = sub > 0
    val2 = val.copy()
    val2[:-1] &= val[1:]                            # 두 줄 이어서 유효한 점만 (튀는 점 하나는 안 믿음)
    rows = np.arange(sub.shape[0])[:, None]
    idx = np.where(val2, rows, H)
    nxt = np.minimum.accumulate(idx[::-1], axis=0)[::-1]   # 각 칸에서 아래쪽(같은 열)으로 처음 나오는 유효 줄
    has = nxt < sub.shape[0]
    zb = np.take_along_axis(sub, np.where(has, nxt, 0), axis=0).astype(np.float64) / 1000.0
    far = has & (float(c['cam_xyz'][0]) + zb > near_x)
    far = far[:win.shape[0]][:, use]
    unexpl = hole & ~far
    return float(unexpl.mean()), '아래 바닥으로 설명 안 되는 빈칸 (바닥 반사 %.0f%% 는 뺌)' % (100 * float((hole & far).mean()))


def depth_obstacle(z, K, cfg, step=4, near_pts=None, side_wall=None, reach=None, ignore_rect=None):
    """본체 깊이로 진행 방향 장애물. 반환 이유 문자열 또는 None.
    (a) 통로(|y| < corridor) 안, 앞면에서 depth_obstacle_m 안, 바닥 위 2~40 cm 점이 많으면 막힘.
    (b) 검은 판은 깊이가 아예 안 나온다. 지평선 근처 가운데 칸의 빈칸 중 바닥 기하로 설명 안 되는 것이 depth_hole_frac 넘게
        많으면 '검은 물체 또는 너무 가까움' 으로 보고 멈춘다 (depth_holes). near_pts = 라이다·가구 모델 점 (base_link xy)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    c = cfg
    # reach = 남은 직진 거리 + 정지 여유 (알면): 계획한 이동이 닿지 않는 곳은 안 본다 (라이다 검사와 같은 규칙, 11/19 재현 씨앗 88).
    # 판 앞 점으로 비스듬히 다가갈 때 그 너머 판 모서리를 '앞 물체' 로 보던 것 (가짜 세상 스커트 없는 식기함 6 번 중 2 번 중단)
    frac, why = depth_holes(z, K, cfg, near_pts, side_wall, reach, ignore_rect)
    if frac > c['depth_hole_frac']:
        return '깊이 카메라 앞 가운데가 %.0f%% 비어 있음 (검은 물체 또는 너무 가까움: %s)' % (100 * frac, why)
    zz = z[::step, ::step].astype(np.float64) / 1000.0
    v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
    ok = zz > 0.1
    zz, u, v = zz[ok], u[ok], v[ok]
    x0, y0, h0 = c['cam_xyz']
    xb, yb, hb = x0 + zz, y0 - (u - cx) / fx * zz, h0 - (v - cy) / fy * zz
    fl = float(c['floor_z'])
    look = float(c['depth_obstacle_m']) if reach is None else min(float(c['depth_obstacle_m']), reach)
    m = ((xb > c['body_front_m']) & (xb < c['body_front_m'] + look) & (np.abs(yb) < c['corridor_half_m'])
         & (hb > fl + 0.02) & (hb < fl + 0.40))
    if side_wall is not None:
        # 판 옆을 간격 3 cm 로 나란히 갈 때 (주차 계획대로): 그 판 면은 통로(±0.13) 경계에 걸린다 -> 라이다 검사와 같은 규칙으로
        # 그 면 바깥(몸 반폭 0.11 + 0.5 cm 밖) 점은 뺀다. 몸에 실제로 닿을 점(0.115 안)은 그대로 막는다 (11/19 실물 15:09: 계획대로
        # 판 앞으로 가는데 상판 점 2097 개로 정지 -> 중단)
        sw, dist = side_wall
        m &= ~(yb * sw > max(0.115, dist - 0.025))
    if ignore_rect is not None and m.any():
        mi = np.where(m)[0]
        m[mi[in_rects(np.stack([xb[mi], yb[mi]], axis=1), ignore_rect, pad=0.02)]] = False
    if m.sum() >= int(c['depth_obstacle_px']):
        return '깊이: 앞 %.2f m 에 물체 (점 %d)' % (float(np.min(xb[m])) - c['body_front_m'], int(m.sum()))
    return None


def project(K, cfg, x, y, h):
    """base_link 점 -> 본체 카메라 화면 (u, v). 카메라 뒤면 None."""
    x0, y0, h0 = cfg['cam_xyz']
    Z = x - x0
    if Z < 0.1:
        return None
    return K[0] * (-(y - y0)) / Z + K[2], K[4] * (-(h - h0)) / Z + K[5]


def depth_cloud(z, K, cfg, step=2, zmax=1.6, want_fit=False):
    """깊이 -> base_link 점 (x, y, 바닥 위 높이). 바닥 높이는 사진마다 맞춘다: 실물 카메라는 TF(기울기 없음)와 달리 아래로 약 3°
    기울어 있어 (11/17·11/19 바닥 맞춤: 기울기 없음으로 계산한 높이 = -0.129 + 0.053 Z), 아래쪽 바닥 점으로 h = a + b Z 를 맞춰 뺀다.
    반환 (x, y, h, 바닥 맞춤 성공 여부)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    zz = z[::step, ::step].astype(np.float64) / 1000.0
    v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
    ok = (zz > 0.15) & (zz < zmax)
    zz, u, v = zz[ok], u[ok], v[ok]
    x0, y0, h0 = cfg['cam_xyz']
    xb, yb, hr = x0 + zz, y0 - (u - cx) / fx * zz, h0 - (v - cy) / fy * zz
    a, b, fit = float(cfg['floor_z']), 0.0, False
    m = (v > cy + 40) & (zz < 1.2)
    if m.sum() > 200:
        Z, H = zz[m], hr[m]
        keep = np.abs(H - a) < 0.05
        for _ in range(3):
            if keep.sum() < 150:
                break
            A = np.stack([np.ones(int(keep.sum())), Z[keep]], axis=1)
            a, b = np.linalg.lstsq(A, H[keep], rcond=None)[0]
            keep = np.abs(H - (a + b * Z)) < 0.015
        fit = keep.sum() >= 150
        if not fit:
            a, b = float(cfg['floor_z']), 0.0
    if want_fit:
        return xb, yb, hr - (a + b * zz), fit, (a, b)
    return xb, yb, hr - (a + b * zz), fit


# ---------------------------------------------------------------- ROS 입출력
# ---------------------------------------------------------------- 크기로 찾기 (가르치기 없이): 등록·자리 계산·길 고르기
def geo_spec(cfg):
    g = cfg.get('geom') or {}
    sp = {k: dict(v) for k, v in gd.DEFAULT_SPEC.items()}
    for k in ('holder', 'table'):
        sp[k].update(g.get(k) or {})
    return sp


def sym_of(kind):
    """방향이 몇 도마다 같은가: 식기함 60x40 = 180°, 식탁 65x61 = 거의 정사각이라 90° (어느 변이 65 인지 안 가림, 리드 11/18)."""
    return math.pi / 2 if kind == 'table' else math.pi


def yaw_near(yaw, ref, sym):
    """yaw 를 sym 배수만큼 돌려 ref 에 가장 가깝게."""
    return ref + ((yaw - ref + sym / 2) % sym - sym / 2)


def rect_corners(c, yaw, dims, inflate=0.0):
    u = np.array([math.cos(yaw), math.sin(yaw)])
    v = np.array([-u[1], u[0]])
    hx, hy = dims[0] / 2 + inflate, dims[1] / 2 + inflate
    c = np.asarray(c, float)
    return [c + sx * hx * u + sy * hy * v for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def in_rects(P, rects, pad=0.0):
    """점들이 직사각형 목록 (각 (가운데, 방향, 치수)) 중 하나 + pad 안인가. rects 가 직사각형 하나 (가운데, 방향, 치수) 여도 됨."""
    P = np.asarray(P, float).reshape(-1, 2)
    if not rects:
        return np.zeros(len(P), bool)
    if len(rects) == 3 and np.ndim(rects[1]) == 0:
        rects = [rects]
    out = np.zeros(len(P), bool)
    for r_ in rects:
        out |= in_rect(P, *r_, pad=pad)
    return out


def in_rect(P, c, yaw, dims, pad=0.0):
    """점들(N,2) 이 직사각형(가운데 c, 방향 yaw, 치수) + pad 안인가 (bool 배열)."""
    P = np.asarray(P, float).reshape(-1, 2)
    ca, sa = math.cos(yaw), math.sin(yaw)
    d = P - np.asarray(c, float)
    lx, ly = d[:, 0] * ca + d[:, 1] * sa, -d[:, 0] * sa + d[:, 1] * ca
    return (np.abs(lx) <= dims[0] / 2 + pad) & (np.abs(ly) <= dims[1] / 2 + pad)


def rect_dist(P, c, yaw, dims):
    """점들에서 직사각형 윤곽(안이면 0) 까지 거리."""
    P = np.asarray(P, float).reshape(-1, 2)
    ca, sa = math.cos(yaw), math.sin(yaw)
    d = P - np.asarray(c, float)
    lx, ly = np.abs(d[:, 0] * ca + d[:, 1] * sa) - dims[0] / 2, np.abs(-d[:, 0] * sa + d[:, 1] * ca) - dims[1] / 2
    return np.hypot(np.maximum(lx, 0), np.maximum(ly, 0))


def seg_hits_rect(p, q, c, yaw, dims, inflate):
    """선분 p-q 가 (inflate 만큼 키운) 직사각형을 지나나 (Liang-Barsky)."""
    cs, sn = math.cos(yaw), math.sin(yaw)
    R = np.array([[cs, sn], [-sn, cs]])
    a = R @ (np.asarray(p, float) - c)
    d = R @ (np.asarray(q, float) - np.asarray(p, float))
    t0, t1 = 0.0, 1.0
    for k, h in ((0, dims[0] / 2 + inflate), (1, dims[1] / 2 + inflate)):
        if abs(d[k]) < 1e-12:
            if abs(a[k]) >= h:
                return False
            continue
        ta, tb = (-h - a[k]) / d[k], (h - a[k]) / d[k]
        t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
        if t0 >= t1:
            return False
    return True


def plan_path(start, goal, rects, inflate=0.25, node_out=0.08):
    """등록한 물체(식기함·식탁) 둘레를 피해 가는 경유점 (보이는 그래프 + 최단 거리). rects = [(가운데, 방향, 크기)].
    출발·도착이 키운 직사각형 안이면 (자리 바로 옆에서 떠날 때) 그 직사각형은 몸 반폭만큼만 키워 검사한다."""
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    nodes = [start, goal]
    for c, y, dm in rects:
        nodes += rect_corners(c, y, dm, inflate + node_out)

    def inside(p, r):
        return seg_hits_rect(p, p + np.array([1e-6, 0.0]), np.asarray(r[0], float), r[1], r[2], inflate)

    def free(i, j):
        p, q = nodes[i], nodes[j]
        for r in rects:
            inf = inflate
            if (i == 0 and inside(p, r)) or (j == 1 and inside(q, r)):
                inf = 0.13           # 출발·도착이 판 바로 옆(키운 직사각형 안): 몸 반폭만큼만 키워 검사 (판을 가로지르지는 않게)
            if seg_hits_rect(p, q, np.asarray(r[0], float), r[1], r[2], inf):
                return False
        return True
    n = len(nodes)
    dist, prev, done = [math.inf] * n, [None] * n, [False] * n
    dist[0] = 0.0
    for _ in range(n):
        k = min((i for i in range(n) if not done[i]), key=lambda i: dist[i], default=None)
        if k is None or dist[k] == math.inf:
            break
        done[k] = True
        if k == 1:
            break
        for j in range(n):
            if not done[j] and j != k and free(k, j):
                dd = dist[k] + float(np.linalg.norm(nodes[k] - nodes[j]))
                if dd < dist[j]:
                    dist[j], prev[j] = dd, k
    if dist[1] == math.inf:
        return None
    path, k = [], prev[1]
    while k not in (None, 0):
        path.append(nodes[k].tolist())
        k = prev[k]
    return path[::-1]


SEAT_RE = re.compile(r'^table(\d+)_seat(\d+)$')


def eg_of(cfg, b):
    """자리별 옆면 설정. 'tableN_seatM' 이 설정에 없으면 식탁 틀(kind: table 첫 항목)을 쓴다 (식탁 1·2, 자리 1·2 모두 같은 규칙)."""
    eg = cfg.get('edge_geom') or {}
    if b in eg:
        return eg[b]
    if SEAT_RE.match(b or ''):
        for k, g in eg.items():
            if g.get('kind') == 'table':
                return dict(g)
    return None


def table_key(n):
    """식탁 번호 -> 등록 이름 (1번 = 'table', 2번 = 'table2')."""
    return 'table' if int(n) == 1 else 'table%d' % int(n)


def seat_sides(t, holder_c):
    """식탁 네 변 [(변 가운데, 바깥 방향, 변 길이)] 중 자리 1 = 식기함에 가장 가까운 변, 자리 2 = 그 맞은편 (손님 두 명이 마주 봄,
    시뮬 scenario: 자리 1 = 식기함 쪽 긴 변, 자리 2 = 반대쪽)."""
    c = np.asarray(t['center'], float)
    dims = [float(v) for v in t['dims']]
    sides = []
    if t.get('merged'):           # 합쳐진 식탁: 긴 변 두 개만 (자리 1 = 식기함 쪽 긴 변, 자리 2 = 맞은편 긴 변: 마주 봄)
        long_i = 0 if dims[0] >= dims[1] else 1
        for sg in (1, -1):
            a = t['yaw'] + (math.pi / 2 if long_i == 0 else 0.0) + (0 if sg > 0 else math.pi)
            n_out = np.array([math.cos(a), math.sin(a)])
            sides.append((c + n_out * dims[1 - long_i] / 2, n_out, dims[long_i]))
        i1 = seat1_index(t, sides, holder_c)
        return {1: sides[i1], 2: sides[1 - i1]}
    for k in range(4):
        a = t['yaw'] + k * math.pi / 2
        n_out = np.array([math.cos(a), math.sin(a)])
        depth = dims[0] / 2 if k % 2 == 0 else dims[1] / 2
        length = dims[1] if k % 2 == 0 else dims[0]
        sides.append((c + n_out * depth, n_out, length))
    i1 = seat1_index(t, sides, holder_c)
    return {1: sides[i1], 2: sides[(i1 + 2) % 4]}


def seat1_index(t, sides, holder_c):
    """자리 1 변: 처음 그 식탁에 주차한 뒤에는 그때 변 (바깥 방향 seat1_n 에 가장 가까운 변, lock_seats) 그대로, 그 전에는 식기함에 가장 가까운 변.
    고정하지 않으면 식기함 등록이 '옮겨짐' 으로 30 cm 쯤 바뀌는 순간 가장 가까운 변이 옆 변으로 넘어가 다음 물건을 다른 변에 놓았다
    (가짜 세상 11/22 밤 고정 배치: 젓가락을 90° 옆 변에 놓고도 성공으로 셈, 식탁이 65x61 로 거의 정사각형이고 식기함이 비스듬히 앞)."""
    lock = t.get('seat1_n')
    if lock is not None:
        return min(range(len(sides)), key=lambda i: abs(la.wrap(math.atan2(sides[i][1][1], sides[i][1][0]) - float(lock))))
    return min(range(len(sides)), key=lambda i: float(np.linalg.norm(sides[i][0] - holder_c)))


def lane_free(sp, look_m, others, extra=None, target=None, why=None):
    """자리 sp 로 곧게 들어가는 줄 (자리 뒤 look_m + 0.35 ~ 자리 앞 0.9 = 빠지는 길까지, 몸 폭) 이 다른 가구(others: [(가운데, 방향, 크기)])와 안 겹치나.
    extra(x, y) -> bool 이 있으면 지도에서 막힌 칸도 본다. why (list) 를 주면 막은 것 (가구 가운데 또는 지도 칸 xy) 을 넣는다."""
    for y in (-0.1, 0.0, 0.1):                      # 몸 폭 (반폭 0.11). 판 쪽 선이 판 안으로 들어가지 않게
        a = compose(sp, (-(look_m + 0.35), y, 0.0))[:2]
        b = compose(sp, (0.9, y, 0.0))[:2]          # 앞으로 빠지는 길 (판 앞 끝 + 회전 여유 약 0.6 m) 도
        for c, yw, dm in others:
            if seg_hits_rect(np.asarray(a), np.asarray(b), np.asarray(c, float), yw, dm, 0.05):
                if why is not None:
                    why.append('가구 (%.2f, %.2f)' % (c[0], c[1]))
                return False
        if extra is not None:
            for t in np.linspace(0, 1, 30):
                q = np.asarray(a) + (np.asarray(b) - np.asarray(a)) * t
                if target is not None and seg_hits_rect(q, q + np.array([1e-6, 0.0]), np.asarray(target[0], float), target[1], target[2], 0.12):
                    continue          # 대려는 가구 자체 (판 옆 줄은 판에 붙어 감)
                if extra(q):
                    if why is not None:
                        why.append('지도 칸 (%.2f, %.2f)' % (q[0], q[1]))
                    return False
    return True


def seam_shift(cfg, t, mid, n_out):
    """합쳐진 식탁 자리: 긴 변 가운데의 이음새에서 모든 물건(접시·컵·수저, 반지름 geom.item_radius + 2 cm)이 비켜나게 자리를 면 따라 옮길 양 (세상 벡터).
    작은 번호 식탁 쪽 반(low_half) 으로 먼저. 손님 오른쪽(u) 방향에 따라 물건 위치 부호가 바뀌므로 그 부호로 계산."""
    side_dir = np.array([-n_out[1], n_out[0]])
    T_IN = -np.asarray(n_out)
    T_R = np.array([T_IN[1], -T_IN[0]])
    sg = float(np.sign(T_R @ side_dir)) or 1.0
    rad = (cfg.get('geom') or {}).get('item_radius') or {'plate': 0.07, 'cup': 0.035, 'spoon': 0.02, 'chopsticks': 0.02}
    items = cfg.get('items') or {}
    pref = 1.0
    if t.get('low_half') is not None:
        pref = 1.0 if float((np.asarray(t['low_half'], float) - np.asarray(t['center'], float)) @ side_dir) >= 0 else -1.0
    half = 0.5 * max(float(x) for x in t['dims'])
    for k in range(0, 60):
        for d in (pref, -pref):
            sh = d * 0.005 * k
            ok = True
            for nm, it in items.items():
                u = sh + sg * float(it['uv'][0])
                r = float(rad.get(nm, 0.03)) + 0.02
                if abs(u) < r or abs(u) + r > half:
                    ok = False
                    break
            if ok:
                return side_dir * sh
    return np.zeros(2)


def geo_station_poses(cfg, reg, extra=None):
    """등록한 식기함·식탁 (세상 좌표 가운데·방향·크기) -> (자리 자세 {이름: (x, y, yaw)}, 메모, 자리별 판 쪽 {이름: 'right'|'left'}, 못 가는 자리 [이름]).
    가구는 아무 위치·방향일 수 있으므로 (리드 11/19: 실제 시연도 무작위), 들어가는 줄이 다른 가구에 막히지 않는 방향을 고른다.
    식기함 자리: 긴 변과 나란히, 접시 = 판이 LIMO 오른쪽 / 컵·수저 = 왼쪽, 간격 gap_m, LIMO 가운데 = 판 가운데. 보는 쪽(face)은
      두 자리 줄이 다 비는 쪽 (둘 다 되면 처음 등록할 때 LIMO 에서 멀어지는 쪽).
    식탁 자리: 자리 1 = 식기함에 가까운 변, 자리 2 = 맞은편. 식탁이 LIMO 오른쪽인 방향을 먼저, 줄이 막히면 왼쪽 (팔은 양쪽 다 놓음).
      변 가운데가 LIMO 앞 arm_x 에 오게."""
    out, notes, sides, bad, look_of = {}, [], {}, [], {}
    eg = cfg.get('edge_geom') or {}
    G = cfg.get('geom') or {}

    def look_list(L0):
        # 줄 맞추는 거리: 설정값부터 0.7 m 까지 (판 끝면을 비스듬히 보더라도 실측 반사 모델로 0.6 m 안팎은 보임). 줄이 막히면 짧게
        return [float(L0)] + [x for x in (0.9, 0.7) if x < float(L0)]
    looks = G.get('look_m') or {}
    h = reg.get('holder')
    rects = {k: (np.asarray(v['center'], float), float(v['yaw']), [float(x) for x in v['dims']]) for k, v in reg.items()}
    if h:
        c = np.asarray(h['center'], float)
        W = float(h['dims'][1])
        others = [r for k, r in rects.items() if k != 'holder']
        faces = [float(h['face']), la.wrap(float(h['face']) + math.pi)]
        choice = None
        for fy in faces:
            f = np.array([math.cos(fy), math.sin(fy)])
            left = np.array([-f[1], f[0]])
            cand = {}
            for name, g in eg.items():
                if g.get('kind') != 'holder':
                    continue
                s_ = -1.0 if g.get('side', 'right') == 'right' else 1.0     # 판이 LIMO 오른쪽이면 LIMO 는 판의 왼쪽(left)에
                p = c + f * float(g.get('s0_m', 0.0)) - s_ * left * (W / 2 + 0.11 + float(g['gap_m']))
                cand[name] = (float(p[0]), float(p[1]), float(fy))
            lk = next((L for L in look_list(looks.get('holder', 1.15)) if all(lane_free(sp, L, others, extra, rects['holder']) for sp in cand.values())), None)
            if lk is not None:
                choice = cand
                for nm in cand:
                    look_of[nm] = lk
                if fy != faces[0]:
                    notes.append('식기함: 처음 방향 줄이 막혀 반대 방향에서 들어감')
                break
        if choice is None:
            bad += [n for n, g in eg.items() if g.get('kind') == 'holder']
            f = np.array([math.cos(faces[0]), math.sin(faces[0])])
            left = np.array([-f[1], f[0]])
            choice = {}
            for name, g in eg.items():
                if g.get('kind') == 'holder':
                    s_ = -1.0 if g.get('side', 'right') == 'right' else 1.0
                    p = c + f * float(g.get('s0_m', 0.0)) - s_ * left * (W / 2 + 0.11 + float(g['gap_m']))
                    choice[name] = (float(p[0]), float(p[1]), float(faces[0]))
            notes.append('식기함: 어느 방향도 들어가는 줄이 다른 가구에 막힘 (불가능 배치)')
        out.update(choice)
    for key, t in reg.items():
        m_ = re.match(r'^table(\d*)$', key)
        if not m_ or not h:
            continue
        n = int(m_.group(1) or 1)
        others = [r for k, r in rects.items() if k != key]
        for seat, (mid, n_out, length) in seat_sides(t, np.asarray(h['center'], float)).items():
            tb = 'table%d_seat%d' % (n, seat)
            if t.get('merged'):            # 이음새(두 판이 맞닿은 선 = 긴 변 가운데) 위에 물건이 안 오게 자리를 옆으로
                mid = mid + seam_shift(cfg, t, mid, n_out)
            g = eg_of(cfg, tb) or {}
            arm_x = float(cfg['layout']['arm_x'])
            got = None
            blk = (cfg.get('_park_block') or {}).get(tb, ())         # 11/24 리드: 실제로 주차에 실패한 방향은 빼고 다음 후보로
            order = [sd for sd in ('right', 'left') if sd not in blk] or ['right', 'left']
            for side in order:
                u = np.array([n_out[1], -n_out[0]]) * (1.0 if side == 'right' else -1.0)   # 식탁이 LIMO 오른쪽이면 LIMO 왼쪽 = 바깥
                p = mid - u * arm_x + n_out * (0.11 + float(g.get('gap_m', 0.03)))
                sp = (float(p[0]), float(p[1]), math.atan2(u[1], u[0]))
                lk = next((L for L in look_list(looks.get('table', 1.35)) if lane_free(sp, L, others, extra, rects[key])), None)
                if lk is not None:
                    got = (sp, side)
                    look_of[tb] = lk
                    break
            if got is None:
                bad.append(tb)
                u = np.array([n_out[1], -n_out[0]])
                p = mid - u * arm_x + n_out * (0.11 + float(g.get('gap_m', 0.03)))
                got = ((float(p[0]), float(p[1]), math.atan2(u[1], u[0])), 'right')
                notes.append('%s: 양쪽 다 들어가는 줄이 막힘 (불가능 배치)' % tb)
            out[tb], sides[tb] = got
            notes.append('%s 변 길이 %.2f (가운데 (%.2f, %.2f)), 식탁이 LIMO %s' % (tb, length, mid[0], mid[1], '오른쪽' if got[1] == 'right' else '왼쪽'))
    return out, notes, sides, bad, look_of


# ---- 식기함 네 옆면 (리드 11/22): 벽 없는 곳이라 네 옆면 어디로든 들어갈 수 있다. 물체마다 어느 옆면에 서서 집을지 고른다.
#      LIMO 는 늘 옆면과 나란히, 판이 LIMO 쪽 sw (edge_geom.holder.side, left = +1) 에 오게 선다 -> 팔 가르친 자세·보정 그대로.
def holder_sides(h, sw=1.0):
    """등록 식기함 h {center, yaw, dims} -> 네 옆면 [{k, n (바깥 방향 각), u (바깥 단위), f (그 옆면에 설 때 LIMO 앞 방향 단위),
    L (옆면 길이), D (가운데 ~ 옆면 거리)}]. k 짝수 = dims[0] 방향 끝면 (60x40 이면 짧은 옆면), 홀수 = 긴 옆면 (seat_sides 와 같은 틀)."""
    dims = [float(v) for v in h['dims']]
    out = []
    for k in range(4):
        a = float(h['yaw']) + k * math.pi / 2
        u = np.array([math.cos(a), math.sin(a)])
        f = np.array([-sw * u[1], sw * u[0]])         # u 를 sw*90° 돌림: 판(-u) 이 LIMO sw 쪽
        out.append({'k': k, 'n': la.wrap(a), 'u': u, 'f': f, 'L': dims[1] if k % 2 == 0 else dims[0],
                    'D': dims[0] / 2 if k % 2 == 0 else dims[1] / 2})
    return out


def side_index(sides, n):
    """바깥 방향 각 n 에 가장 가까운 옆면 번호 (등록 위치가 고쳐져 yaw 가 조금 바뀌거나 π 뒤집혀도 같은 실제 옆면)."""
    return min(range(len(sides)), key=lambda i: abs(la.wrap(sides[i]['n'] - n)))


def side_xy(side, c, p):
    """물체 p (세상) 의 그 옆면 기준 (깊이 = 옆면에서 판 안쪽으로 수직 거리, 옆면 위 앞뒤 = 옆면 가운데에서 LIMO 앞 방향 +)."""
    d = np.asarray(p, float) - np.asarray(c, float)
    return float(side['D'] - d @ side['u']), float(d @ side['f'])


def zone_side(sides, c, p):
    """가장 가까운 옆면 (구역 나누기): 네 모서리에서 45° 선으로 나눈 사다리꼴(긴 옆면)·삼각형(짧은 옆면) = 수직 거리가 가장 작은 옆면."""
    return min(range(len(sides)), key=lambda i: side_xy(sides[i], c, p)[0])


def side_s_lim(side, P):
    """그 옆면에서 LIMO 가운데가 옆면 가운데에서 갈 수 있는 앞뒤 한계 |s| (옆면 길이 / 2 - pick.side_end_m). 짧은 옆면(40 cm) 은 0.10."""
    return max(0.0, side['L'] / 2 - float(P.get('side_end_m', 0.10)))


def side_reach(side, c, p, P, taught_x=0.0):
    """팔 닿기 예측 (그 옆면에 섰을 때): -> (깊이 됨, 앞뒤 됨, s). 깊이 = pick.reach_depth_m 안,
    앞뒤 = 가르친 쥐기 자리(LIMO 앞 taught_x) 로 옮길 s 가 한계 안이거나 넘친 양이 pick.reach_along_m 안. s 는 한계로 자름."""
    depth, along = side_xy(side, c, p)
    lim = side_s_lim(side, P)
    s_want = along - float(taught_x)
    s = max(-lim, min(lim, s_want))
    return (depth <= float(P.get('reach_depth_m', 0.16)), abs(s_want - s) <= float(P.get('reach_along_m', 0.05)), s)


def side_candidates(sides, c, p, P, taught_x=0.0, exclude=(), blocked=()):
    """물체 p 를 집을 옆면 후보 (가까운 옆면부터): 구역 옆면은 앞뒤만 되면 (깊이는 팔이 판단), 다른 옆면은 깊이·앞뒤 둘 다 되어야.
    짧은 옆면은 앞뒤 범위가 좁아 (s 한계 0.10) 모서리 쪽 물체는 빠지고 다음 옆면으로. exclude·blocked 옆면은 뺌. -> [(k, s)]"""
    z = zone_side(sides, c, p)
    out = []
    for i in sorted(range(len(sides)), key=lambda i: side_xy(sides[i], c, p)[0]):
        if i in exclude or i in blocked:
            continue
        ok_d, ok_a, s = side_reach(sides[i], c, p, P, taught_x)
        if ok_a and (ok_d or i == z):
            out.append((i, s))
    return out


def plan_side_order(jobs, sides, c, P, cur, taught_x=0.0, blocked=()):
    """같은 옆면에서 집을 수 있는 물건끼리 묶어 옆면 바꾸기를 줄이는 순서 (리드 11/22). jobs = [(열쇠, [물체 위치, ...])] (원래 순서).
    지금 옆면 cur 에서 되는 것 먼저 (원래 순서대로) -> 남은 것 중 가장 많은 물건이 되는 옆면 (같으면 남은 첫 물건의 첫 후보) 으로 ...
    위치를 모르는 물건은 맨 뒤 (원래 순서). -> [(열쇠, 옆면 번호 또는 None)]"""
    can = {}
    for key, ps in jobs:
        ks = []
        for p in ps:
            for k, _ in side_candidates(sides, c, p, P, taught_x, blocked=blocked):
                if k not in ks:
                    ks.append(k)
        can[key] = ks
    left = [key for key, _ in jobs if can[key]]
    out = []
    side = cur
    while left:
        here = [key for key in left if side is not None and side in can[key]]
        if not here:
            cnt = {}
            for key in left:
                for k in can[key]:
                    cnt[k] = cnt.get(k, 0) + 1
            first = can[left[0]][0]
            side = max(cnt, key=lambda k: (cnt[k], k == first))
            continue
        out += [(key, side) for key in here]
        left = [key for key in left if key not in here]
    return out + [(key, None) for key, _ in jobs if not can[key]]


def cluster_obs(obs, pos_m=0.08, yaw_deg=10.0, min_n=2):
    """geo_scan 후보들을 같은 가구끼리 묶는다 (종류·크기·위치·방향). 반환 [{'kind','center','yaw','dims','n'}] (min_n 장 넘게 본 것만)."""
    out = []
    for o in obs:
        sym = sym_of(o['kind'])
        for c in out:
            if (c['kind'] == o['kind'] and abs(sorted(c['dims'])[1] - sorted(o['dims'])[1]) < 0.05
                    and np.linalg.norm(c['center'] - o['center']) < pos_m
                    and abs(yaw_near(o['yaw'], c['yaw'], sym) - c['yaw']) < math.radians(yaw_deg)):
                c['m'].append(o)
                break
        else:
            out.append({'kind': o['kind'], 'center': np.asarray(o['center'], float), 'yaw': float(o['yaw']), 'dims': list(o['dims']), 'm': [o]})
    res = []
    for c in out:
        if len(c['m']) < min_n:
            continue
        sym = sym_of(c['kind'])
        cen = np.median([q['center'] for q in c['m']], axis=0)
        y = float(np.median([yaw_near(q['yaw'], c['yaw'], sym) for q in c['m']]))
        res.append({'kind': c['kind'], 'center': cen, 'yaw': y, 'dims': c['dims'], 'n': len(c['m'])})
    return res


def match_map(cl, maps, robot, pos_tol=0.12, yaw_tol_deg=12.0):
    """본 가구 무리(cl, 지금 틀) 를 맵 가구(maps, 맵 틀) 와 맞춘다 (리드 11/19: 맵 가구 두 개 이상이 보이고 맵과 맞을 때만 맵 좌표).
    두 무리 ↔ 두 맵 가구 짝마다 강체 변환 -> 종류·크기·방향(대칭 고려)이 맞는 짝 수가 가장 많은 것. 짝이 2 개 미만이거나 서로 다른
    변환이 같은 수로 맞으면 (예: 식탁 둘이 바뀐 것) 모름. 반환 (T (x, y, th) = 지금 틀 -> 맵 틀, [(무리 번호, 맵 키)], 이유)."""
    M = [(k, v) for k, v in maps.items()]

    def compat(o, m):
        return o['kind'] == m.get('kind') and abs(sorted(o['dims'])[1] - sorted(m['dims'])[1]) < 0.06 and abs(sorted(o['dims'])[0] - sorted(m['dims'])[0]) < 0.06

    def yaw_ok(o, m, th):
        sym = sym_of(o['kind'])
        return abs(yaw_near(o['yaw'] + th, m['yaw'], sym) - m['yaw']) < math.radians(yaw_tol_deg)
    hyps = []
    for i in range(len(cl)):
        for j in range(len(cl)):
            if i == j or np.linalg.norm(cl[i]['center'] - cl[j]['center']) < 0.3:
                continue
            for ka, ma in M:
                for kb, mb in M:
                    if ka == kb or not compat(cl[i], ma) or not compat(cl[j], mb):
                        continue
                    ca, cb = np.asarray(ma['center'], float), np.asarray(mb['center'], float)
                    vo, vm = cl[j]['center'] - cl[i]['center'], cb - ca
                    if abs(np.linalg.norm(vo) - np.linalg.norm(vm)) > 0.10:
                        continue
                    th = math.atan2(vm[1], vm[0]) - math.atan2(vo[1], vo[0])
                    if not (yaw_ok(cl[i], ma, th) and yaw_ok(cl[j], mb, th)):
                        continue
                    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
                    t = ca - R @ cl[i]['center']
                    pairs, used = [], set()
                    for n_, o in enumerate(cl):
                        q = R @ o['center'] + t
                        best = None
                        for k, m in M:
                            if k in used or not compat(o, m) or not yaw_ok(o, m, th):
                                continue
                            d = float(np.linalg.norm(q - np.asarray(m['center'], float)))
                            if d < pos_tol and (best is None or d < best[0]):
                                best = (d, k)
                        if best:
                            pairs.append((n_, best[1]))
                            used.add(best[1])
                    if len(pairs) >= 2:
                        q = np.array([cl[n_]['center'] for n_, _ in pairs])
                        pp = np.array([maps[k]['center'] for _, k in pairs], float)
                        t2, th2, R2 = la.fit_rigid(q, pp)
                        res = float(np.mean(np.linalg.norm(q @ R2.T + t2 - pp, axis=1)))
                        hyps.append((len(pairs), -res, (float(t2[0]), float(t2[1]), float(th2)), pairs))
    if not hyps:
        return None, [], '맵과 맞는 가구 짝이 2 개 미만 (본 가구 %d 개)' % len(cl)
    hyps.sort(key=lambda h: (h[0], h[1]), reverse=True)
    best = hyps[0]
    P = np.asarray(robot[:2], float)
    for h in hyps[1:]:
        if h[0] < best[0]:
            break
        a_ = np.array(compose(best[2], (P[0], P[1], 0.0))[:2])
        b_ = np.array(compose(h[2], (P[0], P[1], 0.0))[:2])
        if np.linalg.norm(a_ - b_) > 0.15 or abs(la.wrap(best[2][2] - h[2][2])) > math.radians(10):
            return None, [], '맵과 두 가지 이상으로 맞음 (짝 %d 개)' % best[0]
    return best[2], best[3], '짝 %d 개, 잔차 %.1f cm' % (best[0], -100 * best[1])


def map_icp(P, pose, rects, gates=(0.15, 0.10, 0.06, 0.04, 0.04, 0.04), min_pts=10, info_min=6.0):
    """맵(등록 가구 직사각형 윤곽) 맞대기: 라이다 점 P (LIMO 틀) 를 가구 윤곽 선분에 점-선 ICP 로 맞춰 LIMO 자세를 고친다.
    모서리·변 길이가 다 안 보여도 (의자에 끝이 가려짐, 검은 옆면이 비스듬해 안 보임) 보이는 면 조각마다 그 면에 수직인 방향을 잡아 준다.
    면 하나만 보이면 그 면을 따라가는 방향은 못 잡으므로 (정보 행렬 고윳값이 작음) 그 방향은 고치지 않는다.
    반환 dict(pose=고친 자세, d=(dx, dy, dth) 세상 틀, n=맞은 점 수, per={가구 번호: 맞은 점 수}, rms, fixed=고친 방향 수) 또는 None."""
    if len(P) == 0 or not rects:
        return None
    segs = []
    for k, (c, y, dm) in enumerate(rects):
        cs = rect_corners(c, y, dm)
        for i in range(4):
            segs.append((np.asarray(cs[i], float), np.asarray(cs[(i + 1) % 4], float), k))
    A_ = np.array([s_[0] for s_ in segs])
    B_ = np.array([s_[1] for s_ in segs])
    K_ = np.array([s_[2] for s_ in segs])
    E = B_ - A_
    L2 = np.maximum((E ** 2).sum(1), 1e-12)
    T = np.array(pose, float)
    res = None
    for gate in gates:
        ca, sa = math.cos(T[2]), math.sin(T[2])
        Q = np.stack([T[0] + ca * P[:, 0] - sa * P[:, 1], T[1] + sa * P[:, 0] + ca * P[:, 1]], 1)
        # 점마다 가장 가까운 선분 (점 수 x 선분 수, 가구 3 개면 12 개라 그대로)
        t = np.clip(((Q[:, None, :] - A_[None]) * E[None]).sum(2) / L2[None], 0.0, 1.0)
        C = A_[None] + t[..., None] * E[None]
        D = np.linalg.norm(Q[:, None, :] - C, axis=2)
        j = np.argmin(D, axis=1)
        d = D[np.arange(len(Q)), j]
        m = d < gate
        if m.sum() < min_pts:
            return None
        q, cpt, jj = Q[m], C[m, j[m]], j[m]
        e = E[jj] / np.sqrt(L2[jj])[:, None]
        n = np.stack([-e[:, 1], e[:, 0]], 1)
        r = ((q - cpt) * n).sum(1)
        lever = q - T[:2]
        J = np.stack([n[:, 0], n[:, 1], n[:, 1] * lever[:, 0] - n[:, 0] * lever[:, 1]], 1)
        w = 1.0 / np.maximum(1.0, np.abs(r) / 0.01)          # Huber (1 cm)
        H = (J * w[:, None]).T @ J
        g = -(J * w[:, None]).T @ r
        # 방향마다 정보가 충분한 쪽만 고침 (회전은 0.5 m 팔 길이로 거리처럼 봄)
        S = np.diag([1.0, 1.0, 0.5])
        Hs = S @ H @ S
        ev, V = np.linalg.eigh(Hs)
        keep = ev > info_min
        if not keep.any():
            return None
        dz = V[:, keep] @ ((V[:, keep].T @ (S @ g)) / ev[keep])
        dx = S @ dz
        T = T + dx
        res = {'n': int(m.sum()), 'fixed': int(keep.sum()), 'rms': float(np.sqrt(np.mean(r ** 2))),
               'per': {int(k): int((K_[jj] == k).sum()) for k in np.unique(K_[jj])}, 'ev': ev.tolist()}
    res['pose'] = (float(T[0]), float(T[1]), float(la.wrap(T[2])))
    res['d'] = (float(T[0] - pose[0]), float(T[1] - pose[1]), float(la.wrap(T[2] - pose[2])))
    return res


# ---------------------------------------------------------------- 작은 지역 지도 (점유 격자): 라이다로 본 것 전부 (등록 안 된 의자·책상·사람 포함)
class OccGrid:
    """세상 좌표 점유 격자. 빔 끝 칸은 +2 (최대 8), 빔이 지나간 칸은 -1 (최소 0) -> 3 이상이면 막힘.
    사람처럼 지나가면 빔이 다시 지나가며 지워지고, 가구는 계속 보여 남는다. 검은 면을 비스듬히 봐서 반사가 없는 빔(0)은
    아무 칸도 지우지 않는다 (예전에 정면으로 본 검은 면이 지도에 남음)."""

    def __init__(self, res=0.05, size=20.0, center=(0.0, 0.0)):
        self.res = float(res)
        self.n = int(round(size / res))
        self.o = np.asarray(center, float) - size / 2.0
        self.v = np.zeros((self.n, self.n), np.int8)
        self.seen = np.zeros((self.n, self.n), bool)      # 빔이 지나가 비어 있음을 본 적 있는 칸 (후진은 이런 칸으로만: 뒤는 라이다 시야 밖)
        self.hits = np.zeros((self.n, self.n), np.int32)  # 빔 끝이 찍힌 누적 횟수: 많이 찍힌 칸 = 붙박이 (지나간 사람 다리는 1~3 번)
        self.t_hit = np.zeros((self.n, self.n), float)    # 마지막으로 빔 끝이 찍힌 시각 (식기함 옆면 통로: 오래전 사람 자국은 안 막음)

    def cells(self, P):
        ij = np.floor((np.asarray(P, float) - self.o) / self.res).astype(int)
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < self.n) & (ij[:, 1] >= 0) & (ij[:, 1] < self.n)
        return ij[ok]

    def transform(self, T):
        """세상 틀이 바뀜 (새 = T ∘ 옛, 실행기가 가구로 LIMO 위치를 고침): 지도 내용을 같이 옮긴다 (가장 가까운 칸, 범위 밖은 버림).
        11/23 리드: 예전에는 위치를 고칠 때마다 지도를 빈 것으로 바꿔서 본 장애물을 잊고 같은 곳에 다시 막힘."""
        if abs(T[0]) < 1e-4 and abs(T[1]) < 1e-4 and abs(T[2]) < 1e-5:
            return
        ii, jj = np.mgrid[0:self.n, 0:self.n]
        P = self.o + (np.stack([ii.ravel(), jj.ravel()], 1) + 0.5) * self.res      # 새 틀의 칸 가운데
        Ti = inv(T)
        c, s_ = math.cos(Ti[2]), math.sin(Ti[2])
        Q = np.stack([Ti[0] + c * P[:, 0] - s_ * P[:, 1], Ti[1] + s_ * P[:, 0] + c * P[:, 1]], 1)   # 옛 틀에서 그 자리
        src = np.floor((Q - self.o) / self.res).astype(int)
        ok = (src[:, 0] >= 0) & (src[:, 0] < self.n) & (src[:, 1] >= 0) & (src[:, 1] < self.n)
        for nm in ('v', 'seen', 'hits', 't_hit'):
            a = getattr(self, nm)
            b = np.zeros_like(a)
            b.reshape(-1)[ok] = a[src[ok, 0], src[ok, 1]]
            setattr(self, nm, b)

    def update(self, pose, ang, r, lidar_x, rmax=4.0, rmin=0.05, noreturn_free=1.0, protect=None, keep_hits=15):
        """noreturn_free: 반사가 없는 빔(0)도 이 거리까지는 비었다고 본다. 벽 없는 방에서는 사람이 지나간 칸 뒤에 아무것도 없어
        빔이 안 돌아오므로, 이것이 없으면 사람 자국이 지도에 계속 남는다 (가짜 세상: 줄 맞추는 곳이 막혀 '길 없음').
        1 m 안의 검은 면은 63° 보다 비스듬해야 안 보이므로 (실측) 그런 면을 지울 위험은 그 면과 거의 나란히 갈 때뿐이다."""
        r = gd.clean_ranges(r)
        ok = np.isfinite(r) & (r > rmin) & (r < rmax)
        s = np.array(compose(pose, (lidar_x, 0.0, 0.0))[:2])
        nr = ~np.isfinite(r)
        if noreturn_free > 0 and nr.any():
            thn = pose[2] + ang[nr]
            dn = np.stack([np.cos(thn), np.sin(thn)], axis=1)
            ts = np.arange(0.0, noreturn_free, self.res)
            Fn = (s[None, None, :] + dn[:, None, :] * ts[None, :, None]).reshape(-1, 2)
            cn = self.cells(Fn)
            # 여러 번 찍힌 칸 (아직 등록 안 된 검은 판·검은 상자일 수 있음) 은 '반사 없음' 으로 안 지움. 11/23 리드: 15 번은 너무 많아
            # 검은 장애물 (비스듬히 보면 반사가 안 옴) 이 몇 번 보였다가 지워짐 -> geom.noreturn_keep_hits (기본 4). 빔이 실제로 지나가면 (뒤가 보이면) 지움
            static = self.hits[cn[:, 0], cn[:, 1]] >= keep_hits
            cn = cn[~static]
            if protect is not None:
                # 등록 가구 모델 둘레(protect)만 안 지움: '반사 없음' 이 지우면 안 되는 것은 비스듬히 본 검은 스커트뿐이고, 스커트를 두른 것은
                # 식기함·식탁(맵·등록 가구 = 모델로 지도에 따로 넣음)뿐이다. 그 밖(의자·책상 다리, 사람)은 반사가 없으면 정말 빈 것.
                # (11/19 재현 씨앗 77: 예전 '4번 넘게 본 칸은 안 지움' 규칙 때문에 지나간 사람 자국이 벽 없는 방에서 계속 남아
                #  줄 맞추는 곳이 막힘 -> '지도에서 길이 없음')
                keep = ~protect[cn[:, 0], cn[:, 1]]
            else:
                keep = self.v[cn[:, 0], cn[:, 1]] < 4      # 가구 모델이 없을 때: 여러 번 본 칸은 안 지움
            cn = cn[keep]
            np.subtract.at(self.v, (cn[:, 0], cn[:, 1]), 1)
            np.clip(self.v, 0, 8, out=self.v)
        if not ok.any():
            return
        th = pose[2] + ang[ok]
        rr = r[ok]
        d = np.stack([np.cos(th), np.sin(th)], axis=1)
        # 지나간 칸: 빔마다 0 ~ r - 2칸 을 칸 간격으로
        k = np.maximum(0, ((rr - 2 * self.res) / self.res).astype(int))
        idx = np.repeat(np.arange(len(rr)), k)
        if len(idx):
            t = (np.arange(len(idx)) - np.repeat(np.cumsum(k) - k, k)) * self.res
            F = s + d[idx] * t[:, None]
            c = self.cells(F)
            np.subtract.at(self.v, (c[:, 0], c[:, 1]), 1)
            np.clip(self.v, 0, 8, out=self.v)
            self.seen[c[:, 0], c[:, 1]] = True
        H = self.cells(s + d * rr[:, None])
        np.add.at(self.v, (H[:, 0], H[:, 1]), 2)
        np.add.at(self.hits, (H[:, 0], H[:, 1]), 1)
        self.t_hit[H[:, 0], H[:, 1]] = time.time()
        np.clip(self.v, 0, 8, out=self.v)

    def occupied(self):
        return self.v >= 3

    def clear_disc(self, c, rad):
        lo = np.floor((np.asarray(c) - rad - self.o) / self.res).astype(int)
        hi = np.ceil((np.asarray(c) + rad - self.o) / self.res).astype(int)
        lo, hi = np.clip(lo, 0, self.n - 1), np.clip(hi, 0, self.n - 1)
        ii, jj = np.mgrid[lo[0]:hi[0] + 1, lo[1]:hi[1] + 1]
        P = self.o + (np.stack([ii.ravel(), jj.ravel()], 1) + 0.5) * self.res
        m = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= rad
        self.v[ii.ravel()[m], jj.ravel()[m]] = 0

    def points(self):
        ij = np.argwhere(self.occupied())
        return self.o + (ij + 0.5) * self.res


def rect_mask(shape, o, res, rects, pad=0.0):
    """등록한 가구 직사각형들이 덮는 칸 (가구 모델: 검은 면이 안 보여도 거기 있음)."""
    m = np.zeros(shape, bool)
    for c, y, dm in rects:
        cs = rect_corners(c, y, dm, pad)
        lo = np.floor((np.min(cs, axis=0) - o) / res).astype(int)
        hi = np.ceil((np.max(cs, axis=0) - o) / res).astype(int)
        lo, hi = np.clip(lo, 0, shape[0] - 1), np.clip(hi, 0, shape[0] - 1)
        ii, jj = np.mgrid[lo[0]:hi[0] + 1, lo[1]:hi[1] + 1]
        P = o + (np.stack([ii.ravel(), jj.ravel()], 1) + 0.5) * res
        u = np.array([math.cos(y), math.sin(y)])
        v = np.array([-u[1], u[0]])
        q = P - np.asarray(c, float)
        inside = (np.abs(q @ u) <= dm[0] / 2 + pad) & (np.abs(q @ v) <= dm[1] / 2 + pad)
        m[ii.ravel()[inside], jj.ravel()[inside]] = True
    return m


def plan_grid(occ, o, res, start, goal, r_body=0.15, r_rot=0.25, r_pref=0.40, start_free_r=0.45):
    """점유 격자 위 A* 길 + 경유점 (돌 자리는 회전 반지름 r_rot 넘게 비어 있는 칸만, 곧게 갈 선분은 r_body 넘게).
    반환 [경유점 (x, y) ...] (도착점 포함) 또는 None. 출발 칸 둘레 start_free_r 안은 몸 반폭만 비어 있으면 됨 (판에서 막 빠진 자리)."""
    import heapq
    dist = free_dist_cells(~occ) * res
    n = occ.shape[0]

    def cell(p):
        return tuple(np.clip(np.floor((np.asarray(p, float) - o) / res).astype(int), 0, n - 1))
    s, g = cell(start), cell(goal)
    sw = np.asarray(start, float)
    if dist[g] < r_body:
        return None
    # 비용: 장애물에서 r_pref 안이면 비쌈 (가운데로 감)
    pen = 1.0 + 6.0 * np.clip((r_pref - dist) / r_pref, 0.0, 1.0)

    def passable(c):
        if dist[c] >= r_body:
            return True
        return dist[c] >= 0.115 and np.hypot(*(o + (np.array(c) + 0.5) * res - sw)) < start_free_r
    if not passable(s):
        return None
    nb = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    best = {s: 0.0}
    prev = {}
    h0 = lambda c: math.hypot(c[0] - g[0], c[1] - g[1])
    pq = [(h0(s), 0.0, s)]
    found = False
    it = 0
    while pq:
        f, gc, c = heapq.heappop(pq)
        if c == g:
            found = True
            break
        if gc > best.get(c, 1e18):
            continue
        it += 1
        if it > 400000:
            break
        for di, dj in nb:
            q = (c[0] + di, c[1] + dj)
            if not (0 <= q[0] < n and 0 <= q[1] < n) or not passable(q):
                continue
            ng = gc + math.hypot(di, dj) * pen[q]
            if ng < best.get(q, 1e18):
                best[q], prev[q] = ng, c
                heapq.heappush(pq, (ng + h0(q), ng, q))
    if not found:
        return None
    path = [g]
    while path[-1] != s:
        path.append(prev[path[-1]])
    path = path[::-1]
    W = [o + (np.array(c) + 0.5) * res for c in path]
    W[0], W[-1] = sw, np.asarray(goal, float)[:2]

    def seg_ok(a, b, rmin):
        L = float(np.linalg.norm(b - a))
        for t in np.linspace(0, 1, max(2, int(L / (res / 2)) + 1)):
            p = a + (b - a) * t
            c = cell(p)
            near_start = np.linalg.norm(p - sw) < start_free_r
            if dist[c] < (0.115 if near_start else rmin):
                return False
        return True
    # 줄이기: 지금 점에서 곧게 갈 수 있는 가장 먼 점, 단 꺾는 점은 제자리 회전 가능 (r_rot) 이어야
    out, i = [], 0
    while i < len(W) - 1:
        j = len(W) - 1
        while j > i + 1:
            if seg_ok(W[i], W[j], r_body) and (j == len(W) - 1 or dist[cell(W[j])] >= r_rot):
                break
            j -= 1
        out.append(W[j])
        i = j
    return [tuple(map(float, p)) for p in out]


class RosIO:
    def __init__(self, cfg, live):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
        from std_msgs.msg import String, Empty
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, CompressedImage
        from geometry_msgs.msg import Twist
        self.rclpy, self.String, self.Empty, self.Twist = rclpy, String, Empty, Twist
        self.CompressedImage, self.qsens = CompressedImage, qos_profile_sensor_data
        self.cfg, self.live = cfg, live
        rclpy.init()                                   # 컨텍스트 하나 (lidar_align.LidarFeed 도 여기 붙는다)
        # TS_USE_SIM_TIME=1: Webots 시뮬 (/clock) 에서 돌 때 노드 시계를 시뮬 시간으로 (RViz 마커 시각이 센서·TF 와 맞게). 실물은 끔
        ov = [rclpy.parameter.Parameter('use_sim_time', value=True)] if os.environ.get('TS_USE_SIM_TIME') == '1' else []
        self.lo = rclpy.create_node('ts_demo_runner', parameter_overrides=ov)
        self.net = self.lo                             # 예전 이름 (팔·음성 쪽). 같은 노드
        self.d = {'odom': None, 'scan': None, 'arm': None, 'vision': None, 'stop': False}
        self.lo.create_subscription(Odometry, cfg['pose_topic'], lambda m: self.d.__setitem__('odom', (time.time(), m)), 10)
        self.lo.create_subscription(LaserScan, '/scan', lambda m: self.d.__setitem__('scan', (time.time(), m)), qos_profile_sensor_data)
        from sensor_msgs.msg import Image, CameraInfo
        self.d['depth'] = self.d['K'] = None              # 본체 깊이: 주행 중 장애물·목표 찾기에 계속 받는다 (최근 1장만 둠)
        self.lo.create_subscription(Image, cfg['depth_topic'], lambda m: self.d.__setitem__('depth', (time.time(), m)), qos_profile_sensor_data)
        self.lo.create_subscription(CameraInfo, cfg['depth_info_topic'], lambda m: self.d.__setitem__('K', list(m.k)), qos_profile_sensor_data)
        self.d['orders'] = []
        self.d['goals'] = []                              # 목표 이동 (goto, serve 쉬는 중): /ts/nav/goal PoseStamped (앱·RViz). 길 찾기는 실행기 (지역 지도 + A*)
        from geometry_msgs.msg import PoseStamped
        self.lo.create_subscription(PoseStamped, '/ts/nav/goal', self._on_goal, 10)
        self.nav_status_pub = self.lo.create_publisher(String, '/ts/nav/goal/status', 10)   # 목표 상태 JSON (nav_goal_status)
        self.d['assigns'] = []
        self.d['fetch'] = []
        self.status_pubs = []
        for n in (self.lo,):                  # 멈춤·주문은 어느 쪽에서 보내도 받는다 (앱 rosbridge 가 호스트/컨테이너 어디든)
            n.create_subscription(Empty, '/ts/demo/stop', lambda m: self.d.__setitem__('stop', True), 10)
            n.create_subscription(String, '/ts/order', lambda m: self.d['orders'].append(m.data), 10)
            n.create_subscription(String, '/ts/fetch', lambda m: self.d['fetch'].append(m.data), 10)   # 앱 '물체 골라 배달' (serve)
            self.fetch_pub = n.create_publisher(String, '/ts/fetch/status', 10)
            n.create_subscription(String, '/ts/demo/assign', lambda m: self.d['assigns'].append(m.data), 10)   # 식탁 번호 지정 (앱)
            self.status_pubs.append(n.create_publisher(String, '/ts/demo/status', 10))   # 상태는 DRY 에서도 보냄 (명령 아님)
            self.scene_pub = n.create_publisher(String, '/ts/demo/scene', 10)             # 앱 지도: 가구·목표·길 (home 기준)
        try:
            from visualization_msgs.msg import Marker, MarkerArray
            self.Marker, self.MarkerArray = Marker, MarkerArray
            self.marker_pub = self.lo.create_publisher(MarkerArray, '/ts/demo/markers', 10)   # RViz 마커 (리드 11/19 저녁)
        except ImportError:  # pragma: no cover
            self.marker_pub = None
        try:
            from nav_msgs.msg import OccupancyGrid
            self.OccupancyGrid = OccupancyGrid
            self.grid_pub = self.lo.create_publisher(OccupancyGrid, '/ts/demo/grid', 1)   # 실행기 지역 지도 (11/23 리드: 무엇을 기억하는지 RViz 로)
        except ImportError:  # pragma: no cover
            self.grid_pub = None
        self.net.create_subscription(String, '/ts/arm/status', lambda m: self._js('arm', m), 10)
        self.net.create_subscription(String, '/ts/arm/vision', lambda m: self._js('vision', m), 10)
        self.net.create_subscription(String, '/ts/arm/objects', lambda m: self._js('objects', m), 10)   # 식기 목록 (팔 scan, 2 Hz)
        self.events = []                                         # 팔 순간 알림 (/ts/arm/vision_events: queued·held·grasped·released·clear)
        self.net.create_subscription(String, '/ts/arm/vision_events', self._on_event, 50)
        self.photos, self.photo_lock = [], threading.Lock()      # 손목 사진 (/ts/arm/wrist_photo), 최근 30 장
        self.net.create_subscription(CompressedImage, '/ts/arm/wrist_photo', self._on_photo, 10)
        self.cmd_pub = self.lo.create_publisher(Twist, cfg['cmd_vel_topic'], 10) if live else None
        arm_off = bool((cfg.get('arm') or {}).get('off'))   # 11/23 리드 --no-arm: 팔 명령 토픽은 만들지도 않음 (팀원이 팔 작업 중)
        self.req_pub = self.net.create_publisher(String, '/ts/arm/vision_req', 10) if live and not arm_off else None
        self.stop_pub = self.net.create_publisher(Empty, '/ts/arm/stop', 10) if live and not arm_off else None
        self.say_pub = self.net.create_publisher(String, '/ts/say', 10) if live else None
        self.traj_pub = self.net.create_publisher(String, '/ts/arm/traj', 10) if live and not arm_off else None
        ex = SingleThreadedExecutor()
        ex.add_node(self.lo)
        self.exs = [ex]
        self.th = threading.Thread(target=self._spin, args=(ex,), daemon=True)
        self.th.start()

    def _on_event(self, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        self.events.append(e)
        del self.events[:-200]

    def arm_events(self, rid):
        return [e for e in list(self.events) if e.get('id') == rid]

    def _on_photo(self, m):
        with self.photo_lock:
            self.photos.append((m.header.frame_id, bytes(m.data)))
            del self.photos[:-30]

    def _spin(self, ex):
        while self.rclpy.ok():
            try:
                ex.spin_once(timeout_sec=0.05)
            except Exception:  # noqa: BLE001  (끝낼 때)
                return

    def _js(self, k, m):
        try:
            self.d[k] = (time.time(), json.loads(m.data))
        except ValueError:
            pass

    def make_feed(self, lcfg):
        return EdgeFeed(lcfg, quiet=True)

    def odom_pose(self):
        o = self.d['odom']
        if o is None or time.time() - o[0] > 0.5:
            return None
        p, q = o[1].pose.pose.position, o[1].pose.pose.orientation
        return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def scan_raw(self):
        """최근 스캔 (각도 rad 배열, 거리 배열). 없거나 오래되면 None."""
        s = self.d['scan']
        if s is None or time.time() - s[0] > 0.5:
            return None
        m = s[1]
        r = np.asarray(m.ranges, float)
        return m.angle_min + m.angle_increment * np.arange(len(r)), r

    def depth_frame(self):
        """최근 깊이 (mm uint16 HxW, K). 없거나 0.5 s 넘게 오래되면 None."""
        d, K = self.d['depth'], self.d['K']
        if d is None or K is None or time.time() - d[0] > 0.5:
            return None
        m = d[1]
        return np.frombuffer(bytes(m.data), dtype=np.uint16).reshape(m.height, m.width), K

    def color(self):
        """본체 컬러 한 장 (BGR) - 목표 확인용 (주행). 없으면 None."""
        got = {}
        sub = self.lo.create_subscription(self.CompressedImage, self.cfg['body_image_topic'],
                                          lambda m: got.setdefault('m', m), self.qsens)
        t0 = time.time()
        while 'm' not in got and time.time() - t0 < 3.0:
            time.sleep(0.05)
        self.lo.destroy_subscription(sub)
        if 'm' not in got:
            return None
        import cv2
        return cv2.imdecode(np.frombuffer(bytes(got['m'].data), np.uint8), cv2.IMREAD_COLOR)

    def depth_legs(self, lcfg):
        """본체 깊이 카메라 한 장 -> 바닥 위 높이 띠(종이컵 다리 높이)의 점을 '가상 스캔'으로 만들어 lidar_align.detect_legs 로 다리 중심 (N,2) base_link.
        라이다는 2 m 넘으면 컵 하나에 빔 2개뿐이라 놓치는데, 깊이 카메라는 0.1°/픽셀이라 3 m 에서도 컵이 5칸 이상 잡힌다."""
        t0 = time.time()
        while self.depth_frame() is None and time.time() - t0 < 3.0:
            time.sleep(0.05)
        f = self.depth_frame()
        return None if f is None else depth_to_legs(f[0], f[1], self.cfg, lcfg)

    def send(self, v, w):
        if self.cmd_pub is not None:
            t = self.Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.cmd_pub.publish(t)

    def arm_status(self):
        a = self.d['arm']
        return None if a is None or time.time() - a[0] > 2.0 else a[1]

    def vision(self):
        v = self.d['vision']
        return None if v is None else v[1]

    def arm_objects(self):
        """/ts/arm/objects 마지막 값 (받은 시각, {'objects': [...]}) 또는 None."""
        return self.d.get('objects')

    def arm_req(self, req):
        if self.req_pub is not None:
            self.req_pub.publish(self.String(data=json.dumps(req, ensure_ascii=False)))

    def arm_traj(self, req):
        if self.traj_pub is not None:
            self.traj_pub.publish(self.String(data=json.dumps(req)))

    def arm_stop(self):
        if self.stop_pub is not None:
            for _ in range(3):
                self.stop_pub.publish(self.Empty())
                time.sleep(0.05)

    def say(self, text):
        if self.say_pub is not None:
            self.say_pub.publish(self.String(data=text))

    def stop_requested(self):
        return self.d['stop']

    def clear_stop(self):
        self.d['stop'] = False

    def _on_goal(self, m):
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.d['goals'].append((time.time(), m.header.frame_id or 'map', float(m.pose.position.x), float(m.pose.position.y), yaw))

    def nav_status(self, js):
        self.nav_status_pub.publish(self.String(data=js))

    def next_goal(self):
        """가장 최근 목표 하나 (앞 것은 버림) 또는 None. (받은 시각, frame, x, y, yaw)"""
        if not self.d['goals']:
            return None
        g = self.d['goals'][-1]
        self.d['goals'].clear()
        return g

    def next_order(self):
        return self.d['orders'].pop(0) if self.d['orders'] else None

    def next_assign(self, rn=None):
        return self.d['assigns'].pop(0) if self.d['assigns'] else None

    def next_fetch(self):
        return self.d['fetch'].pop(0) if self.d.get('fetch') else None

    def fetch_status(self, js):
        self.fetch_pub.publish(self.String(data=js))

    def status(self, js):
        for pb in self.status_pubs:
            pb.publish(self.String(data=js))

    def scene(self, js):
        self.scene_pub.publish(self.String(data=js))

    def markers(self, items, frame='odom'):
        """items = [dict(ns, id, type 'cube'|'cylinder'|'text'|'arrow'|'sphere', x, y, z, yaw, sx, sy, sz, rgba, text)] -> MarkerArray.
        맨 앞에 DELETEALL (지운 가구가 남지 않게), 같은 ns·id 는 덮어씀."""
        if getattr(self, 'marker_pub', None) is None:
            return
        M, MA = self.Marker, self.MarkerArray
        ma = MA()
        d = M()
        d.action = M.DELETEALL
        ma.markers.append(d)
        now = self.lo.get_clock().now().to_msg()
        tmap = {'cube': M.CUBE, 'cylinder': M.CYLINDER, 'text': M.TEXT_VIEW_FACING, 'arrow': M.ARROW, 'sphere': M.SPHERE}
        for it in items:
            m = M()
            m.header.frame_id = frame
            m.header.stamp = now
            m.ns, m.id, m.type, m.action = it['ns'], int(it['id']), tmap[it['type']], M.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(it['x']), float(it['y']), float(it.get('z', 0.0))
            m.pose.orientation.z, m.pose.orientation.w = math.sin(it.get('yaw', 0.0) / 2), math.cos(it.get('yaw', 0.0) / 2)
            m.scale.x, m.scale.y, m.scale.z = float(it.get('sx', 0.05)), float(it.get('sy', 0.05)), float(it.get('sz', 0.05))
            m.color.r, m.color.g, m.color.b, m.color.a = [float(v) for v in it.get('rgba', (1, 1, 1, 1))]
            if it['type'] == 'text':
                m.text = it.get('text', '')
            ma.markers.append(m)
        self.marker_pub.publish(ma)

    def grid(self, g, anchor, frame='odom'):
        """실행기 지역 지도 (세상 틀 OccGrid) -> /ts/demo/grid (nav_msgs/OccupancyGrid, odom 틀). 막힘 100, 본 빈 칸 0, 모름 -1.
        세상 = anchor ∘ odom 이므로 지도 원점을 inv(anchor) 로 odom 틀에 놓는다."""
        if getattr(self, 'grid_pub', None) is None or g is None:
            return
        import array
        D = np.full(g.v.shape, -1, np.int8)
        D[g.seen] = 0
        D[g.occupied()] = 100
        m = self.OccupancyGrid()
        m.header.frame_id = frame
        m.header.stamp = self.lo.get_clock().now().to_msg()
        m.info.resolution = float(g.res)
        m.info.width = m.info.height = int(g.n)
        o = compose(inv(anchor), (float(g.o[0]), float(g.o[1]), 0.0))
        m.info.origin.position.x, m.info.origin.position.y = float(o[0]), float(o[1])
        m.info.origin.orientation.z, m.info.origin.orientation.w = math.sin(o[2] / 2), math.cos(o[2] / 2)
        m.data = array.array('b', D.T.tobytes())        # OccupancyGrid 는 줄 = y: D[x, y] -> 전치
        self.grid_pub.publish(m)

    def snap(self, path):
        """본체 카메라 한 장 (압축 토픽 그대로 jpg). 손목 카메라는 vision node 가 쥐고 있어 열지 않는다."""
        got = {}
        sub = self.lo.create_subscription(self.CompressedImage, self.cfg['body_image_topic'],
                                          lambda m: got.setdefault('m', m), self.qsens)
        t0 = time.time()
        while 'm' not in got and time.time() - t0 < 3.0:
            time.sleep(0.05)
        self.lo.destroy_subscription(sub)
        if 'm' in got:
            with open(path, 'wb') as f:
                f.write(bytes(got['m'].data))
            return True
        return False

    def wrist_files(self, rid, dst):
        """손목 사진: 손목 노드가 사진을 저장할 때마다 내는 /ts/arm/wrist_photo (CompressedImage jpeg, header.frame_id = 파일 이름
        '<rid>_0_grasp.jpg', feature/arm-daemon ad6ca56) 를 받아 둔 것 중 frame_id 가 rid 로 시작하는 것만 로그 폴더에 쓴다.
        (예전 docker exec/cp 는 ts_apps 컨테이너 안에 docker 가 없어 늘 빠졌다)"""
        out = []
        with self.photo_lock:
            keep = []
            for name, data in self.photos:
                if name.startswith(str(rid)):
                    fn = os.path.join(dst, os.path.basename(name) or 'wrist.jpg')
                    try:
                        with open(fn, 'wb') as f:
                            f.write(data)
                        out.append(fn)
                    except OSError as e:
                        out.append('저장 실패 %r' % e)
                else:
                    keep.append((name, data))
            self.photos = keep[-30:]
        return out

    def track_line(self):
        """(자리만, 아직 없음) 바닥 트랙 선 (본체 카메라, wego lane_detection 예제처럼 흰·검은 선) -> {'heading_err': rad, 'lateral': m}
        LIMO 기준 트랙 선 방향·옆 거리. 가구 직사각형이 주 기준이고 이것은 방향·옆 위치 보조 (리드 11/18). 구현 전에는 None."""
        return None

    def close(self):
        # Jazzy: 다른 스레드가 spin_once 중일 때 executor.shutdown() 하고 끝내면 종료 때 'terminate called without an active exception'
        # (SIGABRT, 코어) 이 난다 (데스크탑 12번 중 11번). 컨텍스트를 먼저 끄면 spin_once 가 ExternalShutdownException 으로 빠지므로 그 스레드를 기다린 뒤 끝낸다.
        self.send(0.0, 0.0)
        self.rclpy.try_shutdown()
        self.th.join(timeout=1.0)


# ---------------------------------------------------------------- 실행기
KO = {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'}
ARM_KIND = {'cup': 'paper_cup', 'plate': 'plate', 'spoon': 'spoon', 'chopsticks': 'chopsticks'}   # 팔 /ts/arm/objects 의 kind (id 앞부분)
# 이유 코드 -> 다음에 할 일 제안 (리드 11/19 밤: 도움 요청 없음. 다른 물체 -> 미룸 -> 포기). 다시 하기는 BT(feature/bt-ppa-redesign) 가 정함
NEXT_OF = {'no_object': 'other', 'unreachable': 'other', 'side_blocked': 'other', 'lost_target': 'other', 'still_unreachable': 'other', 'restop_too_far': 'other', 'unreachable_here': 'other',
           'need_move': 'defer', 'pick_fail': 'defer', 'scan_fail': 'defer', 'park_fail': 'defer', 'restop_fail': 'defer', 'closer_fail': 'defer',
           'holder_not_found': 'give_up'}


class Runner:
    @property
    def anchor(self):
        return self._anchor

    @anchor.setter
    def anchor(self, a):
        """추정 자세 = anchor ∘ odom. anchor 가 바뀌면 (가구로 위치 고침·위치 추정 노드·맵 틀) 세상 틀이 T = 새 ∘ 옛⁻¹ 만큼 바뀌므로
        지역 지도 (세상 틀) 도 같이 옮긴다 (11/23 리드: 위치를 고칠 때 지도를 버려서 본 장애물을 잊음)."""
        a = tuple(float(v) for v in a)
        old = getattr(self, '_anchor', None)
        self._anchor = a
        g = getattr(self, 'grid', None)
        if old is not None and g is not None:
            g.transform(compose(a, inv(old)))

    def __init__(self, cfg, lcfg, io, live, logdir):
        self.c, self.lcfg, self.io, self.live, self.logdir = cfg, lcfg, io, live, logdir
        self._last_log, self._last_block = '', (0.0, None)
        self.arm_off = bool((cfg.get('arm') or {}).get('off'))
        if self.arm_off:
            # 11/23 리드 (--no-arm, arm.off): 팔에 아무것도 안 보냄 (vision_req·traj·stop). 집기 건너뜀처럼 돌고 scan 도 안 함.
            # 멈춤·중단은 바퀴만 0. 팔 상태 구독 (읽기) 은 남지만 아무것도 그 값에 기대지 않음
            cfg.setdefault('pick', {})['skip'] = True
            for nm_ in ('arm_req', 'arm_traj', 'arm_stop'):
                try:
                    setattr(io, nm_, lambda *a_, **k_: None)
                except Exception:  # noqa: BLE001
                    pass
        try:
            io.runner = self                   # 가짜 세상 기록 (닿기 직전 명령·판단을 남김)
        except Exception:  # noqa: BLE001
            pass
        self.poses = (load_yaml(cfg['poses_path']).get('poses') or {})
        self.grid = None
        self.anchor = (0.0, 0.0, 0.0)          # 추정 자세 = anchor ∘ odom  (자리 기록과 같은 틀)
        self.t0 = time.time()
        self.stop = False
        self.preempt = None                    # 목표 이동 (goal_prepare) 때만: 새 /ts/nav/goal 이 기다리면 True
        self.results = []
        self.flog = open(os.path.join(logdir, 'run.log'), 'a')
        self.fev = open(os.path.join(logdir, 'events.jsonl'), 'a')
        self.feed = None
        self._last_dry = 0.0
        self.lidar_mask = []                   # [(시작°, 끝°)] 쥔 물체가 가리는 라이다 각도 (pick 뒤 잼)
        self.side_wall = None                  # (쪽 s, 거리 m): 판 옆을 따라 곧게 갈 때 그 판 면(이 거리 바깥 점)은 장애물에서 뺀다
        self.board_line = None                 # 옆 판 면 {'L': odom 틀 직선, 'end': 판 앞 끝 odom xy, 'band': 앞 검사에서 뺄 폭 또는 None} (_blocked)
        self.at_board = False                  # 판 옆까지 들어갔나 (다시 주차할 때 앞으로 빠져야 하나)
        self.board_at = None                   # 그때 선 자리 이름 (at_board 일 때만 뜻: 다음 목표 이동이 그 자리로 depart)
        self.carrying = False                  # 쥔 물체가 있으면 라이다 carry_self_r 안 점은 무시 (safe_move.py 규칙)
        self.learned = {}                      # 가구 종류별로 잰 다리 간격·상판 크기 (geom learned_path, 크기로 찾기)
        self.learned_pose = {}                 # 직선 자리: 처음 맞춘 뒤의 실제 자세 (기록한 자세가 틀렸어도 다음 번엔 여기로).
                                               #   self.learned 와 따로 (식기함 자리 이름이 'holder' 가 된 뒤 가구 종류 'holder' 기록과 겹쳐 자세 대신 dict 를 읽었음)
        self.exit_need = {}                    # 자리별: 판 옆에서 빠져 회전해도 되는 앞으로 갈 거리 (주차 때 잼)
        self.layout = []                       # 놓은 물건별 계산 기록
        self.st_off = {}                       # 자리별 모서리 보정 (앞뒤 m, 좌우 m, 방향 rad)
        self._cf_jump = None
        self.bg_obs, self.bg_hint, self.search_kind = [], {}, None   # 이동 중 판별 (후보 모음, 종류별 대략 위치, 지금 찾는 종류)
        self.bg_stop = False                   # 찾는 중 이동: 찾던 종류 후보를 보면 멈춤 (BgSeen)
        self.bg_tried = []                     # [(시각, 세상 xy)] 이미 멈춰 확인한 이동 중 후보 (같은 후보로 또 멈추지 않게)
        self.prior_T = None                    # 고정 배치 틀 = 출발 자세 (run 시작 때, prior 설정)
        self.prior_mem = {}                    # 등록 이름별 마지막으로 정확히 본 가운데 (다음 번에는 곧게 그리로)
        self._zone_rej = set()
        self.prior_tried = set()               # 구역 안 찾기를 이미 한 종류 (실패 뒤 넓게 찾기에서 되풀이 안 함)
        self.prior_relax = set()               # 구역 안을 다 찾고도 못 찾은 종류: 구역 밖도 받음 (마지막 수단)
        self.find_t = {}                       # 종류별 찾기 시작 -> 등록까지 걸린 시간 (로그·시험용)
        self.block_mem = []                    # 막았던 점 (시각, 세상 틀 점들) - 한 장 빈다고 바로 다시 가지 않게
        self._move_back = None                 # 지금 후진에서 남은 거리 (m)
        self.entry_guard = False               # 주차 들어가기 중: 옆면 간격 지키기 (side_guard)
        self.cf_state = {}                     # 자리별 이번 주차의 모서리 보정 (받은 수, 뛴 값) - 앞 회차보다 3 cm 넘게 뛰면 버림
        self.pose_known = True                 # 11/19 15:15: 손으로 옮긴 출발 -> 맵과 두 가구 넘게 맞기 전에는 '위치 모름' (맵 좌표로 안 감)
        self.map_hold = None                   # 위치 모름일 때 맵 가구 (등록에서 빼 둠, 맞으면 번호·id 이어받음)
        self.looked = None                     # 출발 자리에서 둘러본 (자리, 방향들) - '보여야 할 가구' 판단
        self.cam_ref = {}                      # 자리별 카메라로 맞춘 모서리 (그때 자세, 분산 m²): 카메라가 못 보는 가까운 점에서 라이다 거르기
        self.holder_s = float((eg_of(cfg, cfg.get('holder', 'holder')) or {}).get('s0_m', 0.0))   # 식기함 옆면 위 앞뒤 위치 s (LIMO 앞 +)
        self.holder_gap = None                 # 식기함 옆면 간격 목표를 줄였을 때 그 값 (None = edge_geom.gap_m)
        self.holder_sw = None                  # 식기함에 설 때 판 쪽 (+1 왼쪽, -1 오른쪽). None = edge_geom.holder.side (pick.allow_right 일 때만 바뀜)
        self.holder_n = None                   # 식기함 어느 옆면에 서나 = 그 옆면 바깥 방향 각 (기록 틀). None = 처음 옆면 (geo_station_poses 자리)
        self.scan_pose = None                  # 마지막 scan 때 LIMO 자세 (기록 틀)
        self.holder_known = {}                 # 마지막 scan 에서 본 식기함 위 물체 전부 {id: {kind, w (기록 틀)}}: 옆면 고르기·묶기에 씀
        self.taught_x = float((cfg.get('pick') or {}).get('taught_x_m', 0.0))   # 팔 가르친 쥐기 자리의 LIMO 앞 x (scan reach 로 다시 잼)
        self.at_holder = False                 # 식기함 옆에 서 있음 (holder_park 성공 ~ depart). 앱 /ts/fetch scan 은 이때만
        self.fetch_id = None                   # 앱 '물체 골라 배달' (/ts/fetch): 이 id 만 집음
        self.on_stage = None                   # 단계가 바뀔 때 부름 (fetch 상태: to_holder|scan|pick|to_table|place)
        self.st_learn = {}                     # 자리별 (앞뒤, 좌우) 보정: 판 옆에서 잰 간격 - 목표, 집기 보정 한계 밖 (다시 주차할 때)
        self.last_arm = {}
        self.pending_arm = None                # 동작 겹치기: clear 뒤 먼저 떠난 팔 요청 (rid, stage, 시각)
        self._dets = []
        self.merge_votes = {}                  # 붙은 식탁 가정별 연속 일치 수
        self.st = {'state': 'idle', 'step': '', 'item': '', 'result': '', 'message': ''}
        self.tb = cfg['table']                 # 지금 차리는 자리 (tableN_seatM)
        self.seat_side = {}                    # 자리별 판 쪽 (right/left)
        self.st_look = {}                      # 자리별 줄 맞추는 거리 (줄이 막히면 짧게)
        self.bad_seats = []                    # 들어가는 줄이 막힌 자리 (불가능 배치)
        self.cur_goal, self.cur_path, self.scene_seq = None, [], 0
        self._st_end = True
        self.grid = None                       # 작은 지역 지도 (run 시작 때 만듦)
        self._move_left = None                 # 지금 직진에서 남은 거리 (m): 직진 장애물 검사를 그 거리 + 정지 여유로만
        self._rot_left = None                  # 지금 회전에서 남은 각 (rad): 회전 장애물 검사를 쓸고 지나갈 곳으로만
        # 자세 불확실성 (위치 m, 방향 rad): odom 으로 움직인 만큼 커지고, 가구로 고치면 작아진다. 가구 하나가 이보다 훨씬 크게 다르게
        # 보이면 LIMO 가 아니라 가구가 옮겨진 것 (11/19 재현 씨앗 88: 옮겨진 2번 식탁이 움직이는 중 자세 고치기에 쓰여 LIMO 자세가 25 cm 끌려감)
        U = (cfg.get('geom') or {}).get('pose_unc') or {}
        self.unc = [float(U.get('start_m', 0.06)), math.radians(float(U.get('start_deg', 4.0)))]
        self._unc_o = None
        self._prot_key, self._prot = None, None   # 지도에서 '반사 없음' 으로 지우지 않을 가구 모델 둘레 칸 (등록이 바뀌면 다시)
        self.wait_s = None                     # 막혔을 때 기다릴 시간 (geo_drive 는 짧게 기다리고 지도로 다른 길)
        self.wait_total = 0.0                  # 막혀서 기다린 시간 합 (단계별 시간 기록)
        self._grid_t = 0.0
        self._track_t = 0.0
        self.pend = []                         # 아직 못 가린 윤곽 (애매·최소 길이) [(세상 xy, 시각)] -> 찾을 때 다가가 다른 변을 봄
        self.visited = []
        self.visited_vp = []
        self.solid_rej = []                    # 깊이로 '아래가 꽉 찬 상자' 로 판정해 안 받은 윤곽 가운데 (세상 xy)
        self.spun_at = []                      # 넓게 찾기: 한 바퀴 둘러본 자리 (세상 xy)
        self.wide_failed = []                   # 가 본 '보는 자리' (같은 각도로 또 보지 않게)
        self.assign = {}                       # 식탁 번호 지정 {"table1": "tA"} (앱 /ts/demo/assign)
        self.numbering = 'none'                # 식탁 번호 붙은 방식: none | auto (LIMO 기준 가까운 순) | app (앱 지정) | app+auto
        self.auto_ref = None                   # 자동 번호 기준 자세 (시작 자리, 또는 {"auto": true} 받은 순간)
        self.reg = {}                          # 크기로 찾아 등록한 물체 {'holder'|'table': 가운데·방향·크기 (자리 기록과 같은 틀)}
        self.spec = geo_spec(cfg)
        self.leg_obs, self.boardz_obs, self.geom_votes = [], {}, {}
        self.learned = load_yaml(self.learned_path()) if self.geo_on() else {}
        for k_, v_ in (self.learned or {}).items():          # 지난 실행에서 잰 다리 간격·상판 크기·상판 높이를 기준으로 (설정은 처음 찾을 때 대략값)
            if k_ in self.spec and isinstance(v_, dict):
                self.spec[k_].update({kk: v_[kk] for kk in ('legs', 'size', 'board_z') if v_.get(kk)})
        self.nav2 = nav2_client.make(self)     # nav.backend: nav2 일 때만 (아니면 None = 예전 지역 지도 길 고르기)
        self.loc = nav2_client.make_loc(self)  # 위치 추정 노드(ts_localizer) 연결: map->odom 은 그 노드가 냄 (실행기는 anchor 를 넘기고 따라감)
        if hasattr(self.io, 'markers'):
            threading.Thread(target=self.marker_loop, daemon=True).start()

    # ---- 기록
    def log(self, msg):
        self._last_log = msg
        line = '%s [%6.1f s] %s' % (datetime.now().strftime('%H:%M:%S'), time.time() - self.t0, msg)
        print(line, flush=True)
        self.flog.write(line + '\n')
        self.flog.flush()

    def event(self, kind, **kw):
        kw.update(kind=kind, t=round(time.time() - self.t0, 2))
        self.fev.write(json.dumps(kw, ensure_ascii=False, default=float) + '\n')
        self.fev.flush()

    def say(self, key):
        text = self.c['say'].get(key, key)
        self.log('음성: %s%s' % (text, '' if self.live else ' (DRY: 안 보냄)'))
        self.io.say(text)

    def snap(self, tag):
        p = os.path.join(self.logdir, 'body_%s.jpg' % tag)
        ok = self.io.snap(p)
        self.log('본체 사진 %s: %s' % (tag, p if ok else '못 받음'))

    # ---- 안전
    def check_stop(self):
        if self.stop or self.io.stop_requested():
            self.stop = True
            raise Abort('멈춤 요청 (/ts/demo/stop 또는 Ctrl-C)')
        lim = getattr(self, 't_lim', None)                 # 목표 이동은 목표마다 따로 (nav.goal_time_s), 실행은 시작부터 total_time_s
        t0_, lim_s = lim if lim is not None else (self.t0, float(self.c['total_time_s']))
        if time.time() - t0_ > lim_s:
            raise Abort('%s 시간 제한 %.0f s 넘음' % ('목표 이동' if lim is not None else '전체', lim_s))
        if self.preempt is not None and self.preempt():
            raise GoalPreempted('새 목표가 와서 앞 목표 취소')   # 목표 이동 중 새 /ts/nav/goal (앞 목표는 canceled)

    def arm_idle(self):
        if getattr(self, 'arm_off', False):
            return True, ''                   # 팔 끔: 팔 상태와 상관없이 주행
        a = self.io.arm_status()
        if a is None:
            return False, '팔 상태(/ts/arm/status)가 안 옴'
        if a.get('busy'):
            return False, '팔이 움직이는 중 (busy)'
        v = self.io.vision() or {}
        if v.get('ok') is None and v.get('note') == 'working':
            return False, '손목 노드가 일하는 중'
        return True, ''

    def arm_wait_idle(self, why, what='주행'):
        """팔이 일하는 중 (busy·손목 노드 working) 이면 arm.idle_wait_s 까지 기다린다 (11/23 실물: scan 결과 직후 팔이 아직 접는 중 (busy) 이라
        '주행 안 함: 팔이 움직이는 중' 으로 실행 전체가 중단). 바퀴는 0. 경보 (alarm.state 멈춤 상태)·잠김·꺼짐·상태 안 옴이면 바로 (False, why).
        돌려줌 (ok, why): 일이 끝나 준비됨이면 (True, '')."""
        lim = float((self.c.get('arm') or {}).get('idle_wait_s', 20.0))
        t0, said = time.time(), False
        while True:
            a = self.io.arm_status()
            if a is None:
                return False, why if why else '팔 상태(/ts/arm/status)가 안 옴'
            al = a.get('alarm') or {}
            st = al.get('state') if isinstance(al, dict) else None
            if st is not None and st not in ('ok', 'warn', 'unknown'):
                return False, '팔 경보 %s (%s)' % (st, ', '.join(map(str, al.get('reasons') or [])) or '이유 없음')
            if a.get('locked'):
                return False, '팔이 잠김 (%s)' % (', '.join(map(str, a.get('lock_reasons') or [])) or 'locked')
            if a.get('enabled') is False:
                return False, '팔이 꺼져 있음 (enabled false)'
            ok, why = self.arm_idle()
            if ok:
                if said:
                    self.log('  팔 일 끝남 (%.1f s 기다림) -> %s' % (time.time() - t0, what))
                return True, ''
            if time.time() - t0 > lim:
                return False, '%s (%.0f s 기다려도)' % (why, lim)
            if not said:
                self.log('  %s 전: %s -> 끝날 때까지 기다림 (최대 %.0f s)' % (what, why, lim))
                said = True
            if self.live:
                self.io.send(0.0, 0.0)
            self.check_stop()
            time.sleep(0.1)

    def arm_drive_check(self):
        """주행을 시작해도 되는 팔인가 (11/23 리드): 목표 (/ts/nav/goal) 시작·실행 (run) 시작 때만 부른다.
        arm_idle (상태 옴·busy 아님) + enabled + locked 아님 + alarm.state 멈춤 상태 아님 + 관절값이 arm.drive_safe_poses 중 하나의 허용 안.
        일 하는 중 주행 (실행기가 시킨 팔 자세, 쥔 채 나르기) 은 매 주기 arm_idle 만 본다 (그대로). 돌려줌 (ok, why)."""
        A = self.c.get('arm') or {}
        if not A.get('drive_check', True):
            return True, ''
        if not A.get('required', True) or getattr(self, 'arm_off', False):
            # 팔을 빼고 주행·주차만 시험할 때 (11/23 리드, Webots 시뮬 설정만 false): 팔 상태·자세·접기를 안 봄. 실물 설정은 기본 true
            return True, ''
        ok, why = self.arm_idle()
        if not ok and self.io.arm_status() is not None:
            ok, why = self.arm_wait_idle(why, '주행')    # 막 끝난 팔 일 (접기 등) 은 기다림
        if not ok:
            return False, why
        a = self.io.arm_status() or {}
        if a.get('enabled') is False:
            return False, '팔이 꺼져 있음 (enabled false)'
        if a.get('locked'):
            return False, '팔이 잠김 (%s)' % (', '.join(map(str, a.get('lock_reasons') or [])) or 'locked')
        al = a.get('alarm') or {}
        st = al.get('state') if isinstance(al, dict) else None
        if st is not None and st not in ('ok', 'warn', 'unknown'):
            rs = al.get('reasons') or []
            return False, '팔 경보 %s (%s)' % (st, ', '.join(map(str, rs)) or '이유 없음')
        if st == 'unknown':
            self.log('  팔 경보 상태 unknown (온도·하드웨어 오류 값이 안 옴) -> 통과')
        elif st == 'warn':
            self.log('  팔 경보 warn (%s) -> 통과' % ', '.join(map(str, al.get('warnings') or [])))
        if self.carrying:
            return True, ''                    # 쥔 채 (실행기가 시킨 나르기 자세): 예전 규칙 그대로
        poses = A.get('drive_safe_poses') or {}
        if not poses:
            return True, ''
        labels = '/'.join(str(p.get('label', k)) for k, p in poses.items())
        q = a.get('q')
        if not q or len(q) < 5 or any(v is None for v in q[:5]):
            return False, '팔 관절값 (q) 이 안 옴 (허용 자세: %s)' % labels
        best = None
        for k, p in poses.items():
            pq, tol = p.get('q') or [], p.get('tol') or []
            if len(pq) < 5 or len(tol) < 5:
                continue
            r = [abs(float(q[i]) - float(pq[i])) / max(1e-6, float(tol[i])) for i in range(5)]
            if max(r) <= 1.0:
                return True, ''
            if best is None or max(r) < max(best[1]):
                best = (k, r)
        if best is None:
            return True, ''
        bad = [i for i in range(5) if best[1][i] > 1.0]
        why = '팔 자세가 주행 자세가 아님 (%s, 허용 자세: %s)' % (', '.join('j%d %+.2f' % (i + 1, float(q[i])) for i in bad), labels)
        if A.get('fold_on_start', False) and getattr(self, 'live', False) and not getattr(self, '_folding', False):
            ok_f, why_f = self.arm_fold_to_rest(a)
            if ok_f:
                self._folding = True
                try:
                    return self.arm_drive_check()          # 도착한 뒤 다시 확인
                finally:
                    self._folding = False
            return False, '%s -> 주행 자세로 접지 못함: %s' % (why, why_f)
        return False, why

    def arm_holding(self, a):
        """쥐고 있다고 볼 근거 (문자열) 또는 ''. 실물 /ts/arm/status 에는 holding 필드가 없다 (11/23 15:00: ok code alive mode dry busy locked lock_reasons enabled q g
        grip_goal alarm chain_* last_result ros_*). 그래서: 실행기가 쥔 채 (self.carrying) / grip_goal 이 열림이 아님 / last_result 가 held 이면 쥔 것.
        grip_goal 이 열림이거나 last_result 가 held false 이면 안 쥔 것 (g 안 봄). 둘 다 말이 없을 때만 g 로: 열림 근처가 아니거나 없으면 쥔 것 (접지 않음)."""
        A = self.c.get('arm') or {}
        op, tol = float(A.get('grip_open', 0.0184)), float(A.get('grip_open_tol', 0.01))
        if getattr(self, 'carrying', False):
            return '실행기가 쥔 채 나르는 중'
        gg = a.get('grip_goal')
        if isinstance(gg, (int, float)) and abs(float(gg) - op) > tol:
            return 'grip_goal %.4f 가 열림 아님' % float(gg)
        lr = a.get('last_result') if isinstance(a.get('last_result'), dict) else {}
        if lr.get('held') is True or lr.get('holding_object'):
            return 'last_result 가 held'
        if any(a.get(k) for k in ('holding', 'held', 'holding_object', 'grasped')):
            return 'status 가 holding'
        # 안 쥐었다는 명시 근거 (리드 11/23 Webots: g 하나로만 판단하지 않음): 마지막 그리퍼 명령이 열림 (grip_goal) 이거나
        # 마지막 결과가 held false 이면 g 가 열림 근처가 아니어도 (그리퍼 위치 잡음·g 안 옴) 쥔 것으로 보지 않는다
        if isinstance(gg, (int, float)) or lr.get('held') is False:
            return ''
        g = a.get('g')
        if not isinstance(g, (int, float)):
            return '그리퍼 위치 g 가 안 옴 (열림을 확인 못 함)'
        if abs(float(g) - op) > tol:
            return 'g %.4f 가 열림 (%.4f) 근처가 아님' % (float(g), op)
        return ''

    def arm_fold_to_rest(self, a):
        """주행 시작 때 팔이 주행 자세가 아니면 (11/23 리드) 내려놓기 자세 (arm.auto_rest_q) 로 천천히 접는다. 쥐고 있음·busy·꺼짐·잠김·경보·q 없음이면 안 함.
        시간 = max(arm.auto_rest_min_t, |Δj1| / 0.4 rad/s). 기존 /ts/arm/traj (waypoints) 그대로. 도착 + busy 아님까지 기다림. 돌려줌 (ok, why)."""
        A = self.c.get('arm') or {}
        hold = self.arm_holding(a)
        if hold:
            return False, '물체를 쥐고 있음 (%s)' % hold
        q = a.get('q')
        if a.get('busy') or not q or len(q) < 5:
            return False, '팔이 움직이는 중이거나 q 없음'
        rq = [float(x) for x in (A.get('auto_rest_q') or [0.0, -1.64, 1.66, 1.15, 0.0])]
        dur = max(float(A.get('auto_rest_min_t', 6.0)), abs(rq[0] - float(q[0])) / 0.4)
        self.say('fold_start')
        self.log('팔을 주행 자세로 접음: j1 %+.2f -> %+.2f, %.1f s' % (float(q[0]), rq[0], dur))
        rid = 'fold_start_%s' % datetime.now().strftime('%H%M%S')
        self.io.arm_traj({'id': rid, 'waypoints': [{'q': rq, 't': round(dur, 2)}], 'end': 'hold', 'hold_s': 1.0, 'speed_scale': 1.0})
        t0, why = time.time(), '시간 초과 (%.0f s 안에 자세에 못 감)' % (dur + 8.0)
        ok = False
        while time.time() - t0 < dur + 8.0:
            self.check_stop()
            b = self.io.arm_status() or {}
            qq = b.get('q')
            if qq and len(qq) >= 5 and max(abs(float(qq[i]) - rq[i]) for i in range(5)) < 0.08 and not b.get('busy'):
                ok, why = True, ''
                break
            if b.get('locked') or (b.get('alarm') or {}).get('state') not in (None, 'ok', 'warn', 'unknown'):
                why = '접는 중 팔 잠김·경보'
                break
            time.sleep(0.1)
        if not ok:
            self.io.arm_stop()
        self.event('fold_on_start', ok=ok, q_before=[round(float(x), 3) for x in q[:5]], why=why, dur_s=round(dur, 1))
        return ok, why

    def blocked(self, v, w):
        why = self._blocked(v, w)
        self._last_block = (time.time(), why, round(float(v), 3), round(float(w), 3))
        return why

    def _blocked(self, v, w):
        sr = self.io.scan_raw()
        if sr is None:
            return '스캔이 안 옴'
        ang, r = sr
        ok = np.isfinite(r) & (r > 0.05) & (r < 3.0)
        if self.carrying:                              # safe_move.py: 쥔 물체 (라이다에서 carry_self_r 안) 는 무시
            ok &= r > float(self.c.get('carry_self_r', 0.24))
        for a0, a1 in self.lidar_mask:                 # 쥔 물체가 가리는 빔은 빼고 (그 방향은 깊이 카메라가 대신 봄)
            ok &= ~((ang >= math.radians(a0)) & (ang <= math.radians(a1)))
        pts = np.stack([self.c['lidar_x'] + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], axis=1)
        lid_pts = pts                                  # 라이다 점만 (가구 모델·기억 점 넣기 전): 깊이 빈칸을 등록 가구로 설명할 때 그 가구가 정말 거기 있나
        self.map_update(sr)
        mp = self.model_points()
        if len(mp):                                    # 가구 모델 점: 검은 스커트를 비스듬히 보면 라이다에 안 보여도 거기 있음
            pts = np.vstack([pts, mp])
        # 막았던 점 기억 (block_mem_s 동안): 상자 상판 + 다리 가구는 장마다 상판 면/다리 사이로 빔이 바뀌어 한 장이 비면 '비었음 -> 계속'
        # 으로 조금씩 다가가 몸이 판에 닿았다 (11/19 회귀, -1.1 cm). 막은 점은 잠깐 기억해 한 장으로는 안 풀리게
        p_now = self.pose()
        now_t = time.time()
        self.block_mem = [(t_, P_) for t_, P_ in self.block_mem if now_t - t_ < float(self.c.get('block_mem_s', 2.0))]
        if self.block_mem:
            Pw = np.vstack([P_ for _, P_ in self.block_mem])
            ip = inv(p_now)
            ca, sa = math.cos(ip[2]), math.sin(ip[2])
            pts = np.vstack([pts, np.stack([ip[0] + ca * Pw[:, 0] - sa * Pw[:, 1], ip[1] + sa * Pw[:, 0] + ca * Pw[:, 1]], axis=1)])
        gmin = float((self.c.get('geom') or {}).get('side_min_gap_m', 0.012))
        half_min = 0.11 + gmin                          # 몸 반폭 + 최소 간격 (리드 11/19: 몸-가구 최소 1.2 cm)
        pts_all = pts                                  # 몸 옆 검사는 거르기 전 점 전부로 (옆에 둔 가구 자체가 몸 옆 1.2 cm 안이면 멈춰야 함)
        side_excl = np.zeros(len(pts_all), bool)
        srect = None
        if self.side_wall is not None:                 # 간격 3 cm 로 나란히 선 판 옆면은 통로(±0.13) 경계에 걸린다 -> 그 면 바깥 점은 뺌
            sw, dist = self.side_wall
            bl = self.board_line
            if bl is not None:
                # 옆 판 면을 직선 하나로 잰 값 (옆면 따라가기 추적값, 빠질 때 잰 옆면, odom 틀): 판 점은 LIMO 틀 고정 거리가 아니라 이 면 기준으로 가른다.
                o_ = self.io.odom_pose()
                d_, ph_ = self._line_from_odom(bl['L'], o_)
                xe_ = compose(inv(o_), (bl['end'][0], bl['end'][1], 0.0))[0] if bl.get('end') is not None else 9.0

                def sd_of(P):                                  # 판 면에서 LIMO 쪽 거리 (판 너머 -)
                    return sw * (d_ + P[:, 0] * math.tan(ph_) - P[:, 1]) * math.cos(ph_)
                # 몸 옆 검사: 판 면에서 board_noise_m 안 점은 판 면 잡음 (상판 모서리 끝점 흔들림, 한 점이 1~2 cm 튐) -> 판과의 간격은 직선 값으로
                # 보는 검사 (_side_follow 몸 모서리 간격, side_guard) 가 맡는다. 예전: 간격 3 cm 로 선 뒤 판 점 2 개가 1.5 cm 튀면 '몸 옆 1.0 cm 에 점'
                # 으로 멈춤 (따라가기가 3 cm 까지 수렴한 뒤 가짜 세상에서 자주, 참 거리는 판에서 1.3~1.6 cm 바깥 = 잡음)
                noise = float((self.c.get('side_follow') or {}).get('board_noise_m', 0.025))
                side_excl = (sd_of(pts_all) < noise) & (pts_all[:, 0] < xe_ + 0.05)
                if bl.get('band') is not None:
                    # 옆면 따라가기 (11/22 밤): 판 면은 LIMO 와 나란하지 않을 수 있다 (간격을 줄이며 판 쪽으로 몇 ° 비스듬). 예전처럼 LIMO 틀의
                    # 고정 거리로 빼면 판 쪽으로 기운 만큼 앞쪽 판 점이 통로(±0.13) 안 0.12 근처로 들어와 '앞 0.2 m 에 점 (y ±0.12)' 으로 멈췄다.
                    # 따라가기는 간격을 위에서 목표로 넘침 없이 줄이므로 몸이 쓸고 지나갈 곳은 판 면에서 목표 간격 바깥뿐이다 -> 판 면에서
                    # band (목표 간격, 잡음보다 작지 않게) 안 (또는 판 너머) 이고 판 앞 끝 + 5 cm 안인 점 = 판 자체·판과 몸 길 사이 -> 앞에서 뺀다.
                    pts = pts[~((sd_of(pts) < bl['band']) & (pts[:, 0] < xe_ + 0.05))]
                else:
                    pts = pts[~(pts[:, 1] * sw > max(0.11, dist - 0.025))]
            else:
                # 곧게 나란히 갈 때: 판 면 (dist) 에서 2.5 cm 안쪽까지는 판. 예전 하한 (몸 반폭 + 최소 간격 0.122) 은 그 사이 판 점
                # (0.115~0.122, 통로 0.13 안) 을 앞 장애물로 남겼다. 하한은 몸 반폭 0.11 (곧게 가도 안 닿는 곳)
                pts = pts[~(pts[:, 1] * sw > max(0.11, dist - 0.025))]
            # 들어가기 (판 옆을 나란히 가는 구간): 옆에 둔 등록 가구 직사각형 안(+2 cm) 의 점은 그 가구 자체 (상판 모서리·다리·
            # 끝점 섞인 빔) -> 앞 장애물에서 뺀다. 그 밖의 새 물체에는 그대로 멈춘다 (11/19 16:05 실물: 판 끝 옆에서
            # '라이다·가구 점 앞 0.08 m' 로 정지 -> 중단, 앞은 비어 있었음)
            srect = self.side_rect()
            if srect is not None:
                # pad: 등록 자세 오차 (한 옆면으로 등록하면 몇 cm, Webots 11/22) 만큼. 2 cm 면 판 뒤 끝 짧은 면 점이 판 쪽으로 기운 LIMO 의
                # 앞 통로에 들어와 '앞 0.12~0.23 m 점 2~4 개' 로 옆면 따라가기가 매번 멈춤 (Webots 배치 b·c 에서 되풀이)
                pts = pts[~in_rect(pts, *srect, pad=float((self.c.get('side_follow') or {}).get('rect_pad_m', 0.05)))]
        c = self.c
        if (v > float(c['depth_check_min_v']) and self.side_wall is None) or (v > 0 and self.lidar_mask):
            # 판 옆을 나란히 갈 때 (주차 들어가기, 11/22 부터 0.2 m/s) 는 예전처럼 라이다만 (판 옆 3 cm 를 깊이 장애물로 볼 수 있음)
            f = self.io.depth_frame()
            if f is None:
                return '깊이 카메라가 안 옴 (빠른 주행에는 라이다 + 깊이 둘 다 필요)'
            rch = None if self._move_left is None else max(0.0, self._move_left) + float(c.get('stop_margin_m', 0.06))
            # 판 옆이 아닐 때도 등록 가구가 몸 0.3 m 안이면 (주차 실패 뒤 판 옆에서 빠져나가는 중 등) 그 가구가 채운 깊이 빈칸은 뺀다
            # (11/22 Webots: 판 바로 옆에서 '돌 곳까지 곧게' 가 '깊이 앞 가운데 83 % 비어 있음' 으로 매번 막혀 실행 전체 중단). 라이다 점 검사는 그대로
            irect = [srect] if srect is not None else ([self.near_rect(0.3)] if self.near_rect(0.3) is not None else [])
            # 11/23 리드: 검은 판 앞 깊이 빈칸 (80 % 넘게 0) 이 확인 (verified) 한 등록 가구로 설명되면 막힘으로 안 봄. 설명 = 깊이 검사 거리 안에
            # 그 가구 윤곽이 있고 라이다가 그 윤곽 (+3 cm) 에서 치마 점 3 개 넘게 봄. 판 자체는 라이다 앞·몸 옆 검사와 가구 모델 점이 그대로 막음.
            # 설명 안 되는 빈칸 (등록 가구 없음) 은 예전처럼 멈춤
            irect = irect + self.depth_explained_rects(lid_pts, rch)
            why = depth_obstacle(f[0], f[1], c, near_pts=pts, side_wall=self.side_wall, reach=rch, ignore_rect=irect)
            if why:
                return why
        if abs(v) > 1e-4:
            if v > 0:
                # 남은 직진 거리를 알면 그만큼 + 정지 여유만 본다 (11/19 재현 씨앗 88: 줄 맞추는 곳 3 cm 고치기가 0.24 m 앞 의자 다리에 막혀 중단)
                reach = self.stop_reach(v)        # 속도에 맞춘 정지 거리 (0.25 m 아래로는 안 줄임)
                if self._move_left is not None:
                    reach = min(reach, max(0.0, self._move_left) + float(c.get('stop_margin_m', 0.06)))
                m = (pts[:, 0] > c['body_front_m'] - 0.02) & (pts[:, 0] < c['body_front_m'] + reach)
                m &= np.abs(pts[:, 1]) < c['corridor_half_m']
                ml = self._move_left
                if getattr(self, '_turn_spot', False) and ml is not None and ml > 0.05 and self.side_wall is None and m.sum() < 2:
                    # 지도 길 경유점으로 가는 중 (11/23 Webots g: 사람이 경유점 바로 너머에 서자, 앞 검사는 남은 거리 + 6 cm 만 봐서 사람 다리
                    # 9 cm 앞까지 다가간 뒤 그 자리에서 돌아 몸이 다리에 닿음). 경유점은 돌 자리라 길 고르기가 회전 반지름 넘게 비운 곳만 고른다
                    # (geo_drive r_rot). 가는 동안 그 돌 자리 둘레 (회전 반지름 + 여유) 에 새 점이 들어오면 (대개 사람) 지금 멈추고 다른 길을 고른다.
                    # 등록 가구 윤곽 근처 점은 빼고 (그 가구는 길 고르기가 이미 넣음)
                    rr = self.rot_clear() + float((self.c.get('geom') or {}).get('turn_spot_margin_m', 0.04))
                    e_ = np.hypot(pts[:, 0] - ml, pts[:, 1]) < rr
                    if e_.sum() >= 2:
                        regs = self.geo_rects()
                        if regs:
                            ip_ = p_now
                            Pw_ = np.array([compose(ip_, (q[0], q[1], 0.0))[:2] for q in pts[e_]]).reshape(-1, 2)
                            dfur = np.min(np.stack([rect_dist(Pw_, cc, yy, dm) for cc, yy, dm in regs]), axis=0)
                            keep_ = np.where(e_)[0][dfur >= 0.12]
                            e_ = np.zeros(len(pts), bool)
                            e_[keep_] = True
                    if e_.sum() >= 2:
                        self.remember_block(pts[e_], p_now, now_t)
                        q_ = pts[e_][np.argmin(np.hypot(pts[e_][:, 0] - ml, pts[e_][:, 1]))]
                        return '돌 자리 (앞 %.2f m) 둘레 %.2f m 안에 점 %d 개 (%.2f, %+.2f)' % (ml, rr, int(e_.sum()), q_[0], q_[1])
                # 몸 옆 (뒤 끝 ~ 앞 끝) 몸 반폭 + 최소 간격 안: 판 옆을 나란히 갈 때(side_wall)·옆에 둔 가구 안쪽 점 빼기와 상관없이 본다
                # (11/19 저녁 가짜 세상: 그 규칙들로 옆 판 점이 모두 빠져 판 옆에서 앞으로 빠지다 몸이 판에 닿음)
                side = (pts_all[:, 0] > -float(c['body_front_m'])) & (pts_all[:, 0] <= c['body_front_m'] - 0.02) & (np.abs(pts_all[:, 1]) < half_min)
                side &= ~side_excl
                if side.sum() >= 2:
                    self.remember_block(pts_all[side], p_now, now_t)
                    p = pts_all[side][np.argmin(np.abs(pts_all[side][:, 1]))]
                    return '몸 옆 %.1f cm 에 점 %d 개 (최소 %.1f cm)' % (100 * (abs(p[1]) - 0.11), int(side.sum()), 100 * gmin)
            else:
                # 후진: 뒤는 라이다 시야(±110°) 밖 -> 라이다·가구 모델·기억 점 + 지역 지도(예전에 본 칸)로 몸 뒤 사각형을 본다
                back = float(c['body_front_m'])
                reach = (self._move_back if self._move_back is not None else float(c['max_reverse_m'])) + 0.03
                P2 = pts
                if self.grid is not None:
                    G_ = self.grid.points()
                    if len(G_):
                        ip = inv(p_now)
                        ca, sa = math.cos(ip[2]), math.sin(ip[2])
                        Gb = np.stack([ip[0] + ca * G_[:, 0] - sa * G_[:, 1], ip[1] + sa * G_[:, 0] + ca * G_[:, 1]], axis=1)
                        Gb = Gb[(Gb[:, 0] < -back + 0.05) & (Gb[:, 0] > -back - reach - 0.05) & (np.abs(Gb[:, 1]) < 0.2)]
                        P2 = np.vstack([P2, Gb]) if len(Gb) else P2
                # 옆에 둔 등록 가구 (판) 점: 곧게 후진하면 옆 거리가 그대로라 몸 반폭 + 5 mm 만 넘으면 안 닿는다 -> 그 점에는 최소 간격 대신
                # 몸 반폭 + 5 mm (11/22 Webots: 판 옆에서 모서리 1.2 cm 로 멈춘 뒤 판 점 y -0.12 (최소 간격 0.122 안) 때문에 물러나지 못해 '중단')
                hm = np.full(len(P2), half_min)
                nr_ = self.near_rect(0.3)
                if nr_ is not None and len(P2):
                    hm[in_rect(P2, *nr_, pad=0.03)] = 0.115
                m = (P2[:, 0] < -back + 0.02) & (P2[:, 0] > -back - reach) & (np.abs(P2[:, 1]) < hm)
                # 몸 옆 점은 뒤쪽 반만: 곧게 후진하면 몸 앞쪽 옆 점은 상대적으로 앞으로 멀어질 뿐 닿지 않는다 (11/22 Webots: 판 쪽으로 기운 채
                # 몸 앞 모서리가 판 1.2 cm 에서 멈춘 뒤, 그 판 점 (x +0.16) 때문에 물러나지도 못해 다시 주차가 막힘)
                side = (P2[:, 0] > -back) & (P2[:, 0] < 0.0) & (np.abs(P2[:, 1]) < hm)
                if m.sum() + side.sum() >= 2:
                    q = P2[m | side]
                    self.remember_block(q, p_now, now_t)
                    k_ = int(np.argmax(q[:, 0]))
                    return '후진: 몸 뒤·옆에 점 %d 개 (x %+.2f, y %+.2f)' % (len(q), float(q[k_, 0]), float(q[k_, 1]))
                return None
            if m.sum() >= 2:
                self.remember_block(pts[m], p_now, now_t)
                p = pts[m][np.argmin(pts[m][:, 0])]
                return '앞 %.2f m 에 점 %d 개 (y %+.2f)' % (p[0] - c['body_front_m'], int(m.sum()), p[1])
        elif abs(w) > 1e-4:
            left = self._rot_left
            if left is not None and abs(left) < math.radians(float(c.get('sweep_max_deg', 60.0))):
                # 남은 회전각을 알면 몸(+쥔 물체) 사각형이 실제로 쓸고 지나갈 곳만 본다 (11/19 재현 씨앗 77: 줄 맞추는 곳 1~3° 고치기가
                # 0.30 m 원 안 의자 다리 때문에 막혀 중단. 작은 회전은 모서리 몇 cm 만 움직임)
                ex = float(c['rotate_clear_m']) - float(c['rotate_body_r']) + (float(c.get('carry_extra_m', 0.08)) if self.carrying else 0.0)
                hx, hy = float(c['body_front_m']) + ex, 0.11 + ex
                n = max(2, int(abs(left) / math.radians(2.0)) + 2)
                hit = np.zeros(len(pts), bool)
                for al in np.linspace(0.0, left + math.copysign(math.radians(2.0), left), n):
                    ca, sa = math.cos(al), math.sin(al)
                    qx, qy = ca * pts[:, 0] + sa * pts[:, 1], -sa * pts[:, 0] + ca * pts[:, 1]   # 몸 틀로 (몸이 al 만큼 돈 때)
                    hit |= (np.abs(qx) < hx) & (np.abs(qy) < hy)
                if hit.sum() >= 2:
                    self.remember_block(pts[hit], p_now, now_t)
                    return '회전 %+.0f° 가 쓸고 지나갈 곳에 점' % math.degrees(left)
                return None
            d = np.hypot(pts[:, 0], pts[:, 1])
            rc = self.rot_clear()
            if (d < rc).sum() >= 2:
                self.remember_block(pts[d < rc], p_now, now_t)
                try:     # 11/24 진단 (동작은 그대로): 회전을 막은 점이 지역 지도에서도 막힘인지 (길 찾기와 막힘 검사가 같은 세상을 보는지)
                    if self.grid is not None and time.time() - getattr(self, '_rot_diag_t', 0.0) > 3.0:
                        self._rot_diag_t = time.time()
                        Q = pts[d < rc]
                        k_ = int(np.argmin(np.hypot(Q[:, 0], Q[:, 1])))
                        pw = self.pose()
                        wq = compose(pw, (float(Q[k_, 0]), float(Q[k_, 1]), 0.0))[:2]
                        ij = np.floor((np.asarray(wq) - self.grid.o) / self.grid.res).astype(int)
                        occ_ = self.grid.occupied()[max(ij[0] - 1, 0):ij[0] + 2, max(ij[1] - 1, 0):ij[1] + 2].any()
                        inreg = any(seg_hits_rect(np.asarray(wq), np.asarray(wq) + 1e-6, np.asarray(v_['center'], float), v_['yaw'], v_['dims'], 0.06)
                                    for v_ in self.reg.values() if v_.get('kind') in ('holder', 'table'))
                        self.log('  [진단] 회전 막은 점 %d 개, 가장 가까운 점 세상 (%.2f, %.2f) 몸에서 %.2f m: 지도 막힘 %s, 등록 가구 둘레 %s' % (
                            len(Q), wq[0], wq[1], float(np.hypot(Q[k_, 0], Q[k_, 1])), '예' if occ_ else '아니오', '예' if inreg else '아니오'))
                except Exception:  # noqa: BLE001
                    pass
                return '회전 반지름 %.2f m 안에 점' % rc
        return None

    def solid_under(self, c, yaw, dims):
        """[11/22 리드 '비슷한 물체'] 식기함·식탁은 상판·스커트 (바닥 위 약 0.09 m 부터) 아래가 종이컵 다리 4 개뿐이라 그 사이로 뒤가 보인다.
        라이다 (0.12 m) 에는 같은 직사각형으로 보이는 '꽉 찬 상자' 는 아래까지 막혀 있다 -> 본체 깊이로 후보 면이 보이는 방향마다
        스커트 높이 (바닥 위 0.10~0.15) 점의 거리와 아래 띠 (0.025~0.07) 점의 거리를 비교한다. 방향 칸 (2°) 중 아래 띠도 같은 거리 (±6 cm) 인
        칸이 solid_frac (0.6) 넘으면 True (꽉 찬 상자), 아니면 False, 깊이로 못 보면 None. 카메라 앞뒤 위치 차이는 같은 방향끼리 비교라 상관없음."""
        f = self.io.depth_frame()
        if f is None:
            return None
        z, K = f
        try:
            x, y, h, _fit = depth_cloud(z, K, self.c, step=2, zmax=2.5)
        except Exception:  # noqa: BLE001
            return None
        if not len(x):
            return None
        x0 = float(self.c['cam_xyz'][0])
        p = self.pose()
        Q = [compose(inv(p), (q[0], q[1], 0.0))[:2] for q in rect_corners(c, yaw, dims)]
        bq = [math.atan2(q[1], q[0] - x0) for q in Q]
        if min(q[0] for q in Q) - x0 < 0.3 or max(abs(b_) for b_ in bq) > 0.55:
            return None                                   # 너무 가깝거나 카메라 시야 (약 ±33°) 밖
        b = np.arctan2(y, x - x0)
        r = np.hypot(x - x0, y)
        lo_b, hi_b = min(bq), max(bq)
        ins = (b > lo_b) & (b < hi_b)
        mid = ins & (h > 0.10) & (h < 0.15)
        low = ins & (h > 0.025) & (h < 0.07)
        if mid.sum() < 30:
            return None
        bins = np.floor((b - lo_b) / math.radians(2.0)).astype(int)
        n_b, n_solid = 0, 0
        for k in np.unique(bins[mid]):
            fr = float(np.median(r[mid & (bins == k)]))
            lw = low & (bins == k)
            n_b += 1
            if lw.sum() >= 3 and float(np.mean(np.abs(r[lw] - fr) < 0.06)) >= 0.5:
                n_solid += 1
        if n_b < 4:
            return None
        frac = n_solid / n_b
        self._solid_last = round(frac, 2)
        return frac > float((self.c.get('geom') or {}).get('solid_frac', 0.6))

    def depth_explained_rects(self, lid_pts, reach=None):
        """깊이 빈칸을 설명할 수 있는 등록 가구 직사각형 (LIMO 틀) 목록: 확인 (verified) 했고, 몸 앞 깊이 검사 거리 (+0.1 m) 안에 윤곽이 있고,
        라이다 점 3 개 넘게가 그 윤곽 + 3 cm 안 (치마를 지금 봄). side_follow.depth_explain (기본 true) 이 꺼지면 빈 목록."""
        if not (self.c.get('geom') or {}).get('depth_explain', True) or not self.reg or lid_pts is None or not len(lid_pts):
            return []
        c = self.c
        near_x = float(c['body_front_m']) + (float(c['depth_obstacle_m']) if reach is None else min(float(c['depth_obstacle_m']), reach)) + 0.1
        p = self.pose()
        Q = np.array([[x_, y_] for x_ in np.linspace(float(c['body_front_m']), near_x, 6) for y_ in (-0.3, -0.15, 0.0, 0.15, 0.3)])
        out = []
        for v in self.reg.values():
            if not v.get('verified'):
                continue
            cb = compose(inv(p), (v['center'][0], v['center'][1], v['yaw']))
            R_ = ((cb[0], cb[1]), cb[2], list(v['dims']))
            if not in_rect(Q, *R_, pad=0.05).any():
                continue
            if int(in_rect(lid_pts, *R_, pad=0.03).sum()) >= 3:
                out.append(R_)
        return out

    def near_rect(self, within):
        """몸 (322 x 220) 에서 within m 안의 가장 가까운 등록 가구 직사각형 (LIMO 틀: 가운데 xy, 방향, 치수) 또는 None."""
        if not self.reg:
            return None
        p = self.pose()
        Q = np.array([[x_, y_] for x_ in (-0.161, 0.0, 0.161) for y_ in (-0.11, 0.0, 0.11)])
        best = None
        for v in self.reg.values():
            cb = compose(inv(p), (v['center'][0], v['center'][1], v['yaw']))
            dd = float(rect_dist(Q, (cb[0], cb[1]), cb[2], v['dims']).min())
            if dd < within and (best is None or dd < best[0]):
                best = (dd, ((cb[0], cb[1]), cb[2], list(v['dims'])))
        return best[1] if best else None

    def side_rect(self):
        """판 옆을 나란히 갈 때 옆에 있는 등록 가구 직사각형 (LIMO 틀: 가운데 xy, 방향, 치수) 또는 None.
        side_wall 쪽 (0, s * 거리) 에서 가장 가까운 등록 가구 (윤곽에서 15 cm 안)."""
        if self.side_wall is None or not self.reg:
            return None
        sw, dist = self.side_wall
        p = self.pose()
        q = np.array([[0.0, sw * dist], [0.3, sw * dist], [-0.3, sw * dist]])
        best = None
        for v in self.reg.values():
            cb = compose(inv(p), (v['center'][0], v['center'][1], v['yaw']))
            dd = rect_dist(q, (cb[0], cb[1]), cb[2], v['dims']).min()
            if dd < 0.15 and (best is None or dd < best[0]):
                best = (dd, ((cb[0], cb[1]), cb[2], list(v['dims'])))
        return best[1] if best else None

    def remember_block(self, P, p, t):
        """막은 점 (LIMO 틀) 을 세상 틀로 잠깐 기억 (blocked 참고). 이미 기억한 점 (기억에서 다시 나온 점) 은 다시 넣지 않는다:
        예전에는 기억 점이 막힘 검사에 다시 들어가 새 시각으로 또 기억되어 영원히 안 풀렸다 (가짜 세상: 판 면 잡음 점 2 개로 한 번 멈추면
        '막힘이 10 s 동안 안 풀림' 으로 중단, 기억 점만 수십 개로 불어남). 같은 곳을 라이다가 계속 보면 잡음으로 조금씩 다른 점이라 새로 들어간다."""
        P = np.asarray(P, float).reshape(-1, 2)[:200]
        ca, sa = math.cos(p[2]), math.sin(p[2])
        W = np.stack([p[0] + ca * P[:, 0] - sa * P[:, 1], p[1] + sa * P[:, 0] + ca * P[:, 1]], axis=1)
        if self.block_mem:
            M = np.vstack([P_ for _, P_ in self.block_mem])
            dmin = np.min(np.linalg.norm(W[:, None, :] - M[None, :, :], axis=2), axis=1)
            W = W[dmin > 0.003]
        if len(W):
            self.block_mem.append((t, W))

    def block_points(self, v, w):
        """지금 장애물 검사 구역(직진 통로 / 회전 원) 안 라이다 점 (세상 좌표)."""
        sr = self.io.scan_raw()
        if sr is None:
            return np.zeros((0, 2))
        ang, r = sr
        r = gd.clean_ranges(r)
        ok = np.isfinite(r) & (r < 3.0)
        P = np.stack([self.c['lidar_x'] + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], axis=1)
        c = self.c
        if abs(v) > 1e-4:
            m = (P[:, 0] > c['body_front_m'] - 0.02) & (P[:, 0] < c['body_front_m'] + c['obstacle_m'] + 0.1) & (np.abs(P[:, 1]) < c['corridor_half_m'] + 0.05)
        else:
            m = np.hypot(P[:, 0], P[:, 1]) < self.rot_clear() + 0.05
        p = self.pose()
        return np.array([compose(p, (q[0], q[1], 0.0))[:2] for q in P[m]]).reshape(-1, 2)

    def block_is_furniture(self, v, w, tol=0.12):
        """막은 점이 모두 등록 가구 윤곽 tol 안 (판 자체에 막힘, 사람 아님) 인가. 점이 없으면 False.
        tol 0.12: 한 옆면으로 등록한 자세는 4~8 cm 틀릴 수 있음 (Webots 11/22). 사람 다리는 가구에서 0.35 m 넘게 떨어져 다님 (시뮬)"""
        P = self.block_points(v, w)
        regs = self.geo_rects()
        if not len(P) or not regs:
            return False
        d = np.min(np.stack([rect_dist(P, c, y, dm) for c, y, dm in regs]), axis=0)
        return bool(np.all(d < tol))

    def block_moving(self, v, w, dt=0.6):
        """막은 점이 움직이나 (사람): dt 사이 두 장을 비교해 점들이 평균 4 cm 넘게 옮겨졌거나 사라졌으면 움직임."""
        A = self.block_points(v, w)
        time.sleep(dt)
        B = self.block_points(v, w)
        if len(A) == 0 or len(B) == 0:
            return True
        d = np.array([np.min(np.linalg.norm(B - a, axis=1)) for a in A])
        return bool(np.mean(d) > 0.04)

    def rot_clear(self):
        """제자리 회전 검사 반지름: 몸 + (쥐고 있으면) 쥔 물체가 몸 밖으로 나온 만큼."""
        return float(self.c['rotate_clear_m']) + (float(self.c.get('carry_extra_m', 0.08)) if self.carrying else 0.0)

    def map_update(self, sr=None, force=False):
        """라이다 한 장을 지역 지도에 (0.2 s 에 한 번). 쥔 물체(carry_self_r 안)·가린 각도는 뺀다."""
        if self.grid is None or (not force and time.time() - self._grid_t < 0.2):
            return
        sr = sr or self.io.scan_raw()
        o = self.io.odom_pose()
        if sr is None or o is None:
            return
        self._grid_t = time.time()
        ang, r = sr
        r = gd.clean_ranges(r)
        for a0, a1 in self.lidar_mask:
            r[(ang >= math.radians(a0)) & (ang <= math.radians(a1))] = np.inf
        P = compose(self.anchor, o)
        G = self.c.get('geom') or {}
        prot = None
        if self.geo_on() and self.reg:
            if self._prot_key != self._reg_sig():
                self._prot_key = self._reg_sig()
                self._prot = rect_mask(self.grid.v.shape, self.grid.o, self.grid.res, self.geo_rects(), pad=float(G.get('protect_pad_m', 0.10)))
            prot = self._prot
        self.grid.update(P, ang, r, self.c['lidar_x'], rmin=float(self.c.get('carry_self_r', 0.24)) if self.carrying else 0.05,
                         noreturn_free=float(G.get('noreturn_free_m', 3.0)) if prot is not None else 1.0, protect=prot,
                         keep_hits=int(G.get('noreturn_keep_hits', 4)))
        self.grid.clear_disc(P[:2], 0.17)          # LIMO 몸이 있는 칸은 비어 있다 (자세를 고칠 때 예전 점이 몸 밑으로 밀려 '출발 칸 막힘' 이 됨)

    def model_points(self, rmax=1.0):
        """등록한 가구 윤곽을 2 cm 마다 찍은 점 (LIMO 기준, rmax 안). 장애물 검사에 라이다 점과 같이 쓴다."""
        if not (self.geo_on() and self.reg):
            return np.zeros((0, 2))
        p = self.pose()
        out = []
        for c, y, dm in self.geo_rects():
            cs = rect_corners(c, y, dm)
            for k in range(4):
                a, b = np.asarray(cs[k]), np.asarray(cs[(k + 1) % 4])
                L = float(np.linalg.norm(b - a))
                for t in np.linspace(0, 1, max(2, int(L / 0.02) + 1)):
                    q = a + (b - a) * t
                    if math.hypot(q[0] - p[0], q[1] - p[1]) < rmax + 0.2:
                        out.append(compose(inv(p), (q[0], q[1], 0.0))[:2])
        P = np.asarray(out, float).reshape(-1, 2)
        return P[np.hypot(P[:, 0], P[:, 1]) < rmax] if len(P) else P

    def bg_detect(self):
        """움직이는 동안에도 찾기 (리드 11/19 저녁): 라이다 장마다(10 Hz 까지) 판별해 후보를 그 순간 자세로 세상 틀에 올려 모은다.
        이동 중 장은 왜곡(0.3 m/s 면 한 바퀴 3 cm, 빠른 회전은 끝점 각도) 이 있어 '후보 찾기·대략 위치' 에만 쓰고, 등록·주차 기준은
        멈췄을 때 geo_look 으로 확정한다. 같은 종류 후보가 서로 다른 자세 2 곳 넘게에서 크기·위치가 맞으면 bg_hint[종류] = 대략 위치."""
        if not self.geo_on():
            return
        now = time.time()
        if now - getattr(self, '_bg_t', 0.0) < 0.1:
            return
        self._bg_t = now
        sr = self.io.scan_raw()
        if sr is None:
            return
        p = self.pose()
        a, r = sr
        det = gd.detect(float(a[0]), float(a[1] - a[0]), r, self.c['lidar_x'], self.spec)
        for f in det['feats']:
            if f['kind'] == 'ambiguous' and self.prior_T is not None:
                # 애매 (60 ≈ 61) 도 구역으로 가르면 그 종류 후보 (리드 11/22: 가는 중에 보면 멈춰 확인)
                ws = []
                for cd in f['ok']:
                    w = compose(p, (cd['center'][0], cd['center'][1], cd['yaw']))
                    ws.append({'kind': cd['kind'], 'center': np.array(w[:2]), 'yaw': w[2], 'strict': bool(cd.get('strict', True))})
                zp = self.zone_pick(ws, f)
                if zp:
                    self.bg_obs.append((now, zp[0]['kind'], zp[0]['center'], (round(p[0], 2), round(p[1], 2), round(p[2], 1))))
                continue
            if f['kind'] not in ('holder', 'table'):
                continue
            for cd in f['ok'][:1]:
                w = compose(p, (cd['center'][0], cd['center'][1], cd['yaw']))
                if not self.outside_ok(f['kind'], w[:2]):
                    continue                   # 구역 밖 식기함 같은 윤곽 (리드 11/22)
                self.bg_obs.append((now, f['kind'], np.array(w[:2]), (round(p[0], 2), round(p[1], 2), round(p[2], 1))))
        self.bg_obs = [o for o in self.bg_obs if now - o[0] < 20.0][-300:]
        for kind in ('holder', 'table'):
            O = [o for o in self.bg_obs if o[1] == kind]
            if len(O) < 3:
                continue
            C = np.array([o[2] for o in O])
            med = np.median(C, axis=0)
            near = [o for o in O if np.linalg.norm(o[2] - med) < 0.10]
            if len(near) >= 3 and len({o[3] for o in near}) >= 2:
                old = self.bg_hint.get(kind)
                self.bg_hint[kind] = (now, med)
                if old is None or np.linalg.norm(old[1] - med) > 0.2:
                    self.log('  (이동 중 판별) %s 후보 (%.2f, %.2f), %d 장·자세 %d 곳 -> 멈췄을 때 확정' % (
                        gd.NAME[kind], med[0], med[1], len(near), len({o[3] for o in near})))
                    self.event('bg_candidate', obj=kind, center=[float(med[0]), float(med[1])], n=len(near))

    def bg_found(self, kind):
        """이동 중 판별로 kind 후보가 생겼고 아직 등록 안 됨 (찾는 중 Nav2 목표를 그쪽으로 바꿀 때)."""
        h = self.bg_hint.get(kind)
        if h is None or time.time() - h[0] > 10.0:
            return None
        if any(v.get('kind') == kind and v.get('verified') and np.linalg.norm(np.asarray(v['center']) - h[1]) < 0.3 for v in self.reg.values()):
            return None
        if any(time.time() - t_ < 30.0 and np.linalg.norm(q_ - h[1]) < 0.25 for t_, q_ in self.bg_tried):
            return None                        # 이미 멈춰 확인한 후보 (확정 못 함) -> 같은 것으로 또 멈추지 않음
        if sum(np.linalg.norm(q_ - h[1]) < 0.25 for _t, q_ in self.bg_tried) >= 2:
            return None                        # 두 번 멈춰 봐도 확정 못 한 후보는 이번 실행에서 다시 멈추지 않음 (11/22 Webots: 30 s 마다 같은 후보로 멈춰 넓게 찾기가 제자리)
        return h[1]

    def motion_track(self):
        """움직이는 동안(0.5 s 마다) 보이는 등록 가구로 자세를 고친다 (큰 회전 뒤 odom 방향 오차가 쌓이지 않게).
        한 장이라 고칠 양의 절반만. 길이를 그대로 잰 변·모서리·다리만 쓰고(한 끝 후보는 안 씀), 등록 위치 0.3 m·15° 안만."""
        if self.side_wall is None and not self.at_board:
            try:
                self.bg_detect()
            except Exception as e_:  # noqa: BLE001  (찾기 보조라 주행을 멈추지 않음)
                self.log('  이동 중 판별 오류: %s' % e_)
            if self.bg_stop and self.search_kind:
                bh = self.bg_found(self.search_kind)
                if bh is not None:
                    self.bg_stop = False
                    self.io.send(0.0, 0.0)
                    raise BgSeen('찾던 %s 후보 (%.2f, %.2f) 를 이동 중에 봄 -> 멈추고 확인' % (gd.NAME[self.search_kind], bh[0], bh[1]))
        if not (self.geo_on() and self.reg) or self.side_wall is not None or self.at_board:
            return
        if time.time() - self._track_t < 0.5:
            return
        self._track_t = time.time()
        sr = self.io.scan_raw()
        if sr is None:
            return
        self.map_update(sr, force=True)
        p = self.pose()
        a, r = sr
        det = gd.detect(float(a[0]), float(a[1] - a[0]), r, self.c['lidar_x'], self.spec)
        pairs = []
        for f in det['feats']:
            if f['how'] not in ('corner', 'side', 'legs') or not f['kind']:
                continue
            for cd in f['ok']:
                w = compose(p, (cd['center'][0], cd['center'][1], cd['yaw']))
                nr = self.reg_near(cd['kind'], w[:2])
                if nr is None or nr[1] > 0.3:
                    continue
                rg = self.reg[nr[0]]
                if not rg.get('verified'):
                    continue        # 이번 실행에서 아직 확인 안 한 맵 위치는 자세 고치기에 안 씀 (옮겨졌을 수 있음: 11/19 재현 씨앗 88)
                sym = sym_of(cd['kind'])
                yo = yaw_near(w[2], rg['yaw'], sym)
                if abs(yo - rg['yaw']) > math.radians(15) or any(q[0] == nr[0] for q in pairs):
                    continue
                pairs.append((nr[0], np.array(w[:2]), yo, rg))
        if not pairs:
            return
        if len(pairs) >= 2:
            t, th, _ = la.fit_rigid(np.array([q[1] for q in pairs]), np.array([q[3]['center'] for q in pairs], float))
            C = (float(t[0]), float(t[1]), float(th))
        else:
            k_, c_, yo, rg = pairs[0]
            C = compose((rg['center'][0], rg['center'][1], rg['yaw']), inv((c_[0], c_[1], yo)))
        o = self.io.odom_pose()
        if o is None:
            return
        P = compose(self.anchor, o)
        P2 = compose(C, P)
        if math.hypot(P2[0] - P[0], P2[1] - P[1]) > 0.3 or abs(la.wrap(P2[2] - P[2])) > math.radians(15):
            return
        if not self.unc_gate(P, P2)[0]:
            return          # 불확실성보다 훨씬 큼 = 그 가구가 옮겨졌을 수 있음 (한 장으로는 판단 안 함, geo_look 이 여러 장으로 봄)
        # LIMO 자세 공간에서 절반만 (한 장 잡음)
        Ph = (P[0] + 0.5 * (P2[0] - P[0]), P[1] + 0.5 * (P2[1] - P[1]), la.wrap(P[2] + 0.5 * la.wrap(P2[2] - P[2])))
        self.anchor = compose(Ph, inv(o))
        self.unc = [max(0.02, 0.7 * self.unc[0]), max(math.radians(1.0), 0.7 * self.unc[1])]

    def send(self, v, w):
        """모든 바퀴 명령은 여기로: 멈춤·시간·팔 busy·장애물 검사 뒤 보낸다. DRY 면 로그만.
        속도 올리기는 speed.accel_mps2 (쥐었을 때 carry_accel_mps2) 한계 (리드 11/22: 빨라진 만큼 출발을 부드럽게). 줄이기·정지는 바로."""
        now = time.time()
        v_last, t_last = getattr(self, '_v_out', (0.0, now))
        if v == 0.0 and w == 0.0:
            self._v_out = (0.0, now)
            self.io.send(0.0, 0.0)
            return
        sp = self.c.get('speed') or {}
        a = float(sp.get('carry_accel_mps2', 0.2) if self.carrying else sp.get('accel_mps2', 0.5))
        if a > 0 and abs(v) > abs(v_last) + 1e-6:
            base = v_last if v_last * v > 0 else 0.0
            lim = abs(base) + a * max(0.0, min(0.25, now - t_last))
            if abs(v) > lim:
                v = math.copysign(max(lim, 0.02), v)
        self._v_out = (v, now)
        try:
            self.check_stop()
        except Abort:
            self.io.send(0.0, 0.0)
            raise
        ok, why = self.arm_idle()
        if not ok and self.pending_arm:
            ok = True                          # 팔이 clear 를 알림 (가구에서 빠짐): 결과 정리 중이라 busy 여도 주행 가능 (팔 9-19)
        if not ok and self.live and self.io.arm_status() is not None:
            # 팔이 아직 일하는 중 (11/23 실물: scan 결과 뒤 접는 중 busy): 바퀴 0 으로 arm.idle_wait_s 까지 기다린 뒤 이어 감.
            # 경보·잠김·꺼짐이나 시간을 넘기면 예전처럼 중단
            ok, why = self.arm_wait_idle(why, '주행')
            if ok:                             # 기다리는 동안 섰음: 이번 주기는 0 (다음 주기부터 출발 가속 제한을 0 에서 다시)
                self._v_out = (0.0, time.time())
                self.io.send(0.0, 0.0)
                return
        if not ok and self.live:
            self.io.send(0.0, 0.0)
            raise Abort('주행 안 함: ' + why)
        b = self.blocked(v, w)
        if b:
            self.io.send(0.0, 0.0)
            e = Blocked(b, v, w)
            e.left = self._rot_left
            e.move_left = self._move_left
            raise e
        if not self.live:
            if time.time() - self._last_dry > 1.0:
                self.log('  [DRY] cmd_vel v=%+.3f w=%+.3f (안 보냄)' % (v, w))
                self._last_dry = time.time()
            return
        self.io.send(v, w)

    def halt(self):
        self._v_out = (0.0, time.time())
        for _ in range(10):
            self.io.send(0.0, 0.0)
            time.sleep(0.03)

    # ---- 자세
    def pose(self):
        t0 = time.time()
        while True:
            o = self.io.odom_pose()
            if o is not None:
                return compose(self.anchor, o)
            if time.time() - t0 > 2.0:
                raise Abort('자세(%s)가 안 옴' % self.c['pose_topic'])
            time.sleep(0.05)

    def set_anchor(self, name):
        if name == self.c['start'] and self.loc is not None and self.loc.adopt():
            # 위치 추정 노드가 부팅 때부터 이어 온 위치 (출발 자리 가정 또는 2D Pose Estimate·가구로 고친 값). 실행기는 그 값에서 시작
            a = self.anchor
            self.log('위치 추정 노드(ts_localizer) 값으로 시작: map->odom (%.2f, %.2f, %.0f°)' % (a[0], a[1], math.degrees(a[2])))
            return True
        o = self.io.odom_pose()
        if o is None or name not in self.poses:
            return False
        self.anchor = compose(tuple(self.poses[name]), inv(o))
        return True

    def station_pose(self, name):
        """자리 자세 (기록 틀). 'table1_seat1@cup' = 그 물건 바로 옆 (기록한 자리 = 접시 자리에서 면을 따라 앞뒤로 옮김),
        '#pre' = 그 자리 뒤 approach m 의 같은 줄 (들어가기 전 줄 맞추는 곳)."""
        b = base_name(name)
        if b not in self.poses:
            raise Abort('자리 %s 의 자세가 기록 안 됨 (demo.sh pose %s)' % (b, b))
        p = tuple(self.learned_pose.get(b) or self.poses[b])
        hp = self.holder_side_pose(b)
        if hp is not None:
            # 처음 옆면이 아닌 식기함 옆면 (리드 11/22 네 옆면): 등록 위치로 계산. 처음 옆면에서 잰 보정(st_learn·st_off)은 그 옆면 것이라 안 씀
            p = hp
        else:
            if b in self.st_learn:        # 지난 주차에서 옆면으로 잰 간격 차이 (다시 주차할 때 반영)
                p = compose(p, (self.st_learn[b][0], self.st_learn[b][1], 0.0))
            if b in self.st_off:          # 줄 맞추는 곳에서 잰 판 모서리로 고친 양 (자리 틀 앞뒤, 좌우)
                p = compose(p, self.st_off[b])
        it = item_of(name)
        g = self.eg(b)
        if g and g.get('kind') == 'holder':
            # 식기함 자리 = 옆면 위 앞뒤 위치 s (등록 자세는 s0_m 에서 계산) + 줄인 옆면 간격 (판 쪽으로)
            sw_ = -1.0 if g.get('side', 'right') == 'right' else 1.0
            p = compose(p, (self.holder_s - float(g.get('s0_m', 0.0)), sw_ * (float(g.get('gap_m', 0.03)) - self.side_gap(b)), 0.0))
        if it and g:
            s = -1.0 if g.get('side', 'right') == 'right' else 1.0
            p = compose(p, (along_of(self.c['items'][it]['uv'], s) - along_of(self.c['items']['plate']['uv'], s), 0.0, 0.0))
        if name.endswith('#pre'):
            p = compose(p, (-self.approach(b), 0.0, 0.0))
        return p

    # ---- 식기함 네 옆면 (리드 11/22)
    def hsides(self):
        """지금 등록한 식기함의 네 옆면 (holder_sides). 식기함이 등록 안 됐으면 []."""
        hr = self.reg.get('holder')
        if not hr:
            return []
        g = self.eg(self.c['holder']) or {}
        return holder_sides(hr, -1.0 if g.get('side', 'right') == 'right' else 1.0)

    def side0_n(self):
        """처음 옆면 (geo_station_poses 가 고른 자리 poses[holder]) 의 바깥 방향 각. 자리가 없으면 None."""
        b = self.c['holder']
        if b not in self.poses:
            return None
        g = self.eg(b) or {}
        sw = self.cfg_hsw()                                            # poses[holder] 는 설정 쪽으로 계산한 자리
        return la.wrap(float(self.poses[b][2]) - sw * math.pi / 2)    # 판이 LIMO sw 쪽 -> 바깥 = 반대쪽

    def cur_side(self):
        """지금(또는 갈) 식기함 옆면 번호 (hsides 안). 식기함이 등록 안 됐으면 None."""
        S = self.hsides()
        n = self.holder_n if self.holder_n is not None else self.side0_n()
        return side_index(S, n) if S and n is not None else None

    def holder_side_pose(self, b):
        """식기함 자리 b 가 처음 옆면이 아닌 옆면이면 그 옆면 자리 (옆면 가운데 + s0_m, 간격 gap_m) 를 등록 위치로 계산. 아니면 None."""
        g = self.eg(b) or {}
        S = self.hsides()
        n0 = self.side0_n()
        if g.get('kind') != 'holder' or not S or n0 is None:
            return None
        n = self.holder_n if self.holder_n is not None else n0
        flipped = self.holder_sw is not None and self.holder_sw != self.cfg_hsw()     # 같은 옆면이라도 판을 오른쪽에 두면 다시 계산
        if side_index(S, n) == side_index(S, n0) and not flipped:
            return None
        sd = S[side_index(S, n)]
        c = np.asarray(self.reg['holder']['center'], float)
        q = c + sd['u'] * (sd['D'] + 0.11 + float(g.get('gap_m', 0.03))) + sd['f'] * float(g.get('s0_m', 0.0))
        return (float(q[0]), float(q[1]), math.atan2(sd['f'][1], sd['f'][0]))

    def side_rel(self, k=None):
        """옆면 k 가 처음 옆면에서 몇 번째인가 (0 처음, 1 처음 자리 LIMO 앞쪽 끝면, 2 반대쪽, 3 처음 자리 뒤쪽 끝면). 모르면 0."""
        S = self.hsides()
        k = self.cur_side() if k is None else k
        n0 = self.side0_n()
        return int(round(la.wrap(S[k]['n'] - n0) / (math.pi / 2))) % 4 if S and k is not None and n0 is not None else 0

    def side_label(self, k=None):
        S = self.hsides()
        k = self.cur_side() if k is None else k
        if k is None:
            return '처음 옆면'
        return '%s 옆면 %d (%s)' % ('짧은' if S[k]['L'] < max(x['L'] for x in S) - 1e-6 else '긴', k,
                                   ['처음', '처음 자리 앞쪽 끝', '반대쪽', '처음 자리 뒤쪽 끝'][self.side_rel(k)])

    def side_gap(self, b):
        """자리 b 의 옆면 간격 목표 (바퀴 바깥 ~ 판). 식기함은 물체가 옆으로 멀 때 줄인 값 (holder_closer)."""
        g = self.eg(b) or {}
        if g.get('kind') == 'holder' and self.holder_gap is not None:
            return float(self.holder_gap)
        return float(g.get('gap_m', 0.03))

    def approach(self, b):
        return float((self.c.get('approach') or {}).get(b, 0.75))

    def unc_step(self):
        """odom 으로 움직인 만큼 자세 불확실성을 키운다 (직진 1 m 에 3 cm + 방향 오차 x 거리, 회전 1 rad 에 0.05 rad)."""
        o = self.io.odom_pose()
        if o is None:
            return
        if self._unc_o is not None:
            d = math.hypot(o[0] - self._unc_o[0], o[1] - self._unc_o[1])
            th = abs(la.wrap(o[2] - self._unc_o[2]))
            U = (self.c.get('geom') or {}).get('pose_unc') or {}
            self.unc[1] = min(math.radians(30), self.unc[1] + float(U.get('per_rad', 0.05)) * th + 0.002 * d)
            self.unc[0] = min(1.0, self.unc[0] + float(U.get('per_m', 0.03)) * d + self.unc[1] * d)
        self._unc_o = o

    def unc_gate(self, P, P2):
        """고칠 양 (P -> P2) 이 지금 불확실성으로 설명되나 (3 시그마 + 여유)."""
        self.unc_step()
        dp = math.hypot(P2[0] - P[0], P2[1] - P[1])
        dy = abs(la.wrap(P2[2] - P[2]))
        return dp <= 3.0 * self.unc[0] + 0.03 and dy <= 3.0 * self.unc[1] + math.radians(1.5), dp, dy

    def unc_set(self, pos_m, yaw_deg):
        self._fix_t = time.time()                     # 마지막으로 가구에 맞춘 때 (loc_trusted)
        self.unc_step()
        self.unc = [min(self.unc[0], pos_m), min(self.unc[1], math.radians(yaw_deg))]

    def set_anchor_pose(self, pose):
        o = self.io.odom_pose()
        if o is not None:
            self.anchor = compose(tuple(pose), inv(o))

    # ---- 주행 동작 (직진·제자리 회전)
    def _guarded(self, fn, *a):
        """막히면 멈추고 알린 뒤 blocked_wait_s 동안 비기를 기다렸다가 다시. 계속 막히면 실패."""
        said = False
        while True:
            try:
                return fn(*a)
            except Blocked as e:
                self.halt()
                self._block_t = time.time()                # 막힘이 있었음 (loc_trusted: 그 뒤에는 다시 보기)
                self.log('막힘: %s -> 정지' % e)
                if not said:
                    self.say('blocked')
                    said = True
                t0 = time.time()
                wait = float(self.wait_s if self.wait_s is not None else self.c['blocked_wait_s'])
                if self.wait_s is not None and not self.block_moving(e.v, e.w):
                    # 지도 길 따라가는 중 막은 것이 움직이지 않음 (의자·가구·멈춰 선 사람): 잠깐 (geom.blocked_static_s) 기다려 보고
                    # 그래도 막혀 있으면 다른 길 (지도에 이미 들어감). 리드 11/22: '멈춤 -> 조금 기다림 -> 그래도 막히면 돌아감'.
                    # 예전에는 0 s 로 바로 다른 길 -> 막 멈춰 선 사람 앞에서 기다리지 않고 바로 크게 돌아감
                    # (앞으로 갈 때만: 제자리 회전·후진을 막는 것은 몸 둘레 가구·의자라 기다려도 같음 -> 예전처럼 바로)
                    wait = min(wait, float((self.c.get('geom') or {}).get('blocked_static_s', 2.0))) if e.v > 0.005 else 0.0
                    if wait <= 0.0:
                        raise Abort('막힘이 0 s 동안 안 풀림 (정지물): %s' % e)
                while time.time() - t0 < wait:
                    self.check_stop()
                    time.sleep(0.2)
                    keep = (self._rot_left, self._move_left)
                    self._rot_left, self._move_left = getattr(e, 'left', None), getattr(e, 'move_left', None)
                    try:
                        free = not self.blocked(e.v, e.w)     # 같은 동작(직진/회전, 같은 남은 각·거리)으로 다시 검사
                    finally:
                        self._rot_left, self._move_left = keep
                    if free:
                        break
                    if time.time() - t0 >= wait and self.wait_s is None and wait < float(self.c.get('blocked_max_s', wait)) \
                            and e.v > 0.005 and len(self.block_points(e.v, e.w)) and not self.block_is_furniture(e.v, e.w):
                        # 다른 길이 없는 앞으로 가기 (판 옆에서 빠지기 등) 를 앞 통로의 가구 아닌 것 (대개 사람) 이 막음: 사람은 결국 비킨다 -> blocked_max_s 까지 더 기다림
                        # (후진·회전·몸 옆 간격 막힘은 몸 둘레 가구라 예전처럼 blocked_wait_s 에서 그만)
                        # (11/22 Webots: 사람이 빠지는 길에 12 s 서 있자 10 s 에 실행 전체가 '중단'). 그동안 다시 알림
                        wait = float(self.c.get('blocked_max_s', wait))
                        self.log('  아직 막힘 (%.0f s) -> %.0f s 까지 더 기다림 (다른 길이 없는 동작)' % (time.time() - t0, wait))
                        self.say('blocked')
                else:
                    if wait >= float(self.c.get('blocked_max_s', 40.0)) - 1e-6 and e.v > 0.005:
                        # 가구 아닌 것이 앞을 blocked_max_s 동안 막음 = 사람이 아니라 옮겨지지 않는 물체 (11/22 Webots f: 판 옆에서 빠지는 길 0.18 m 앞
                        # 상자에 40 s 기다린 뒤 실행 전체 '중단', 컵을 든 채). 이 동작으로는 길이 없음 -> NoPath (부르는 쪽이 다른 길·다른 자리·다음 물건)
                        raise NoPath('막힘이 %.0f s 동안 안 풀림 (가구 아닌 정지물): %s' % (wait, e))
                    raise Abort('막힘이 %.0f s 동안 안 풀림: %s' % (wait, e))
                self.wait_total += time.time() - t0
                self.log('비었음 -> 계속')

    def _lims(self, near_to):
        """속도 계획 (리드 11/19: 넓은 곳 빠르게, 가구 가까이 천천히): 목표 near_m 안 = near, 등록 가구 윤곽에서 speed.near_furniture_m 안
        또는 쥔 물체가 라이다를 가리면 = 보통 (max_linear), 그 밖 = 빠르게 (speed.fast_*). 장애물 정지 거리는 그대로라 빠를 때는 깊이 카메라도 본다."""
        p = self.pose()
        self._lim_near = False
        if near_to is not None and math.hypot(p[0] - near_to[0], p[1] - near_to[1]) < self.c['near_m']:
            self._lim_near = True              # 주차 들어가기: 속도는 남은 거리로 (park_v)
            return float((self.c.get('park_speed') or {}).get('entry_linear', self.c['near_linear'])), self.c['near_angular']
        sp = self.c.get('speed') or {}
        if sp.get('fast_linear') and self.geo_on() and not self.lidar_mask and self.side_wall is None and not self.at_board:
            near = float(sp.get('near_furniture_m', 1.0))
            far = all(not seg_hits_rect(np.array(p[:2]), np.array(p[:2]) + np.array([1e-6, 0.0]), c, y, d, near) for c, y, d in self.geo_rects())
            if far:
                return float(sp['fast_linear']), float(sp.get('fast_angular', self.c['max_angular']))
        return self.c['max_linear'], self.c['max_angular']

    def park_v(self, left):
        """주차 들어가기 속도 (리드 11/22): entry_linear (0.2) 로 들어가다 남은 거리로 줄여 마지막 final_m (0.12 m) 만 final_linear (0.1) 아래.
        예전 '목표 0.5 m 안은 0.08 평평하게' 대신."""
        P = self.c.get('park_speed') or {}
        ve, vf = float(P.get('entry_linear', 0.2)), float(P.get('final_linear', 0.1))
        fm, k = float(P.get('final_m', 0.12)), float(P.get('k', 1.0))
        left = abs(float(left))
        if left > fm:
            return min(ve, vf + k * (left - fm))
        return max(0.02, min(vf, 0.8 * left + 0.02))

    def stop_reach(self, v):
        """속도 v 의 장애물 정지 거리 (리드 11/22: 빠를수록 멀리 봄): max(obstacle_m, latency_s v + v^2 / 2a + stop_margin_m)."""
        S = self.c.get('stop') or {}
        v = abs(float(v))
        return max(float(self.c['obstacle_m']), float(S.get('latency_s', 0.2)) * v + v * v / (2.0 * float(S.get('brake_mps2', 0.6)))
                   + float(self.c.get('stop_margin_m', 0.06)))

    def rotate_to(self, yaw, near_to=None):
        try:
            return self._rotate_to(yaw, near_to)
        finally:
            self._rot_left = None

    def _rotate_to(self, yaw, near_to=None):
        c = self.c
        t0, ok = time.time(), 0
        while True:
            e = la.wrap(yaw - self.pose()[2])
            self._rot_left = e
            if abs(e) < math.radians(c['yaw_tol_deg']):
                ok += 1
                self.send(0.0, 0.0)
                if ok >= 3 or not self.live:
                    return
            else:
                ok = 0
                _, wmax = self._lims(near_to)
                w = max(c['min_angular'], min(wmax, c['k_ang'] * abs(e))) * (1 if e > 0 else -1)
                self.send(0.0, w)
                if not self.live:
                    self.log('  [DRY] 회전 %+.1f° 예정' % math.degrees(e))
                    return
                self.motion_track()
            if time.time() - t0 > c['step_time_s']:
                raise Abort('회전 시간 초과')
            time.sleep(0.05)

    def straight_to(self, xy, yaw_hold, near_to=None, reverse=False, tol=None):
        try:
            return self._straight_to(xy, yaw_hold, near_to, reverse, tol)
        finally:
            self._move_left = None
            self._move_back = None

    def _straight_to(self, xy, yaw_hold, near_to=None, reverse=False, tol=None):
        c = self.c
        tol = float(c['pos_tol_m'] if tol is None else tol)
        t0, ok = time.time(), 0
        while True:
            p = self.pose()
            dx, dy = xy[0] - p[0], xy[1] - p[1]
            along = math.cos(yaw_hold) * dx + math.sin(yaw_hold) * dy
            self._move_left = along if not reverse else None
            self._move_back = -along if reverse else None
            if abs(along) < tol:
                ok += 1
                self.send(0.0, 0.0)
                if ok >= 3 or not self.live:
                    return
            else:
                ok = 0
                vmax, wmax = self._lims(near_to)
                if getattr(self, '_lim_near', False):
                    vmax = min(vmax, self.park_v(along))
                if self.carrying:                 # 쥐었을 때: 남은 거리로 부드럽게 줄임 (최고 속도는 그대로)
                    vmax = min(vmax, max(0.03, math.sqrt(2.0 * float((c.get('speed') or {}).get('carry_decel_mps2', 0.3)) * abs(along))))
                if reverse:
                    vmax = min(vmax, c['near_linear'])
                v = max(-vmax, min(vmax, c['k_lin'] * along))
                if abs(v) < 0.01:
                    v = 0.01 if v > 0 else -0.01
                yh = yaw_hold
                if self.side_wall is not None and v > 0 and self.entry_guard:
                    yh = self.side_guard(p, yaw_hold, along)
                w = max(-wmax, min(wmax, c['k_head'] * la.wrap(yh - p[2])))
                self.send(v, w)
                if not self.live:
                    self.log('  [DRY] 직진 %+.2f m 예정 (최대 %.2f m/s)' % (along, vmax))
                    return
                self.motion_track()
            if time.time() - t0 > c['step_time_s']:
                raise Abort('직진 시간 초과')
            time.sleep(0.05)

    def model_side(self, sw, x0, x1, reg=None):
        """옆에 둔 등록 가구 직사각형(줄 맞추는 곳에서 상판 끝면으로 잰 기준) 의 LIMO 쪽 면: LIMO 틀 x0~x1 구간에서 그 쪽(sw) 으로
        가장 가까운 거리 |y| 와 면 방향 (rad). reg 를 주면 그 등록 가구로 (옆면 따라가기 출발점처럼 판이 아직 앞에 있을 때). 없으면 None."""
        if reg is not None:
            p_ = self.pose()
            cb = compose(inv(p_), (reg['center'][0], reg['center'][1], reg['yaw']))
            rr = ((cb[0], cb[1]), cb[2], list(reg['dims']))
        else:
            rr = self.side_rect()
        if rr is None:
            return None
        (cx_, cy_), yw, dm = rr
        cs = [np.asarray(q, float) for q in rect_corners((cx_, cy_), yw, dm)]
        best = None
        for k in range(4):
            a, b = cs[k], cs[(k + 1) % 4]
            P = np.array([a + (b - a) * t_ for t_ in np.linspace(0.0, 1.0, 31)])
            P = P[(P[:, 0] >= x0) & (P[:, 0] <= x1) & (P[:, 1] * sw > 0)]
            if not len(P):
                continue
            ph = math.atan2(b[1] - a[1], b[0] - a[0])
            ph = la.wrap(ph) if abs(la.wrap(ph)) <= math.pi / 2 else la.wrap(ph + math.pi)   # 그 면 방향 (LIMO 앞 기준 ±90°)
            if abs(ph) > math.radians(45):
                continue                       # 옆면만 (LIMO 와 나란한 면). 끝면은 안 씀
            # 그 면 직선이 LIMO 원점(x=0) 에서 지나는 좌우 거리 (끝 점이 아니라 직선 연장)
            dmin = abs(float(a[1] - math.tan(ph) * a[0]))
            if best is None or dmin < best[0]:
                best = (dmin, ph)
        return best

    def side_guard(self, p, yaw_hold, left):
        """판 옆을 나란히 곧게 갈 때 (side_wall): 라이다로 옆면을 재서 (1) 옆 간격이 목표보다 줄거나 면과 비스듬하면 진행 방향을
        면 쪽 반대로 고치고 (원래 방향에서 최대 6°), (2) 지금 옆 간격이 최소 간격(geom.side_min_gap_m) 아래이거나 몸 앞 모서리가
        곧 닿으면 멈춘다 (11/19 회귀: 등록 방향이 틀린 채 들어가 몸이 판에 0.2~0.5 cm). 옆면이 안 보이면 원래 방향 그대로."""
        sw, dist = self.side_wall
        G = self.c.get('geom') or {}
        now = time.time()
        if now - getattr(self, '_sg_t', 0.0) > 0.1:
            self._sg_t = now
            self._sg = None
            sr = self.io.scan_raw()
            if sr is not None:
                a, r = sr
                ok = np.isfinite(r) & (r > 0.05) & (r < 1.0)
                P = np.stack([self.c['lidar_x'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
                P = P[(P[:, 0] > -0.25) & (P[:, 0] < float(self.c['body_front_m']) + 0.35)]
                e = fit_edge(P, side=sw, d_range=(0.05, dist + 0.12))
                if e is not None and e['n'] >= 6 and abs(math.degrees(e['phi'])) < 15.0:
                    self._sg = e
        e = getattr(self, '_sg', None)
        if e is None:
            return yaw_hold
        # 몸 앞 모서리가 이번 직진에서 갈 곳까지만 (남은 거리, 최대 0.15 m), 잰 옆면 앞 끝을 넘지 않게
        L = float(self.c['body_front_m']) + max(0.0, min(0.15, left))
        L = min(L, float(e['front'][0]) if e.get('front') is not None else L)
        gap_now = sw * e['d'] - 0.11
        gap_ahead = sw * (e['d'] + L * math.tan(e['phi'])) - 0.11
        gmin = float(G.get('side_min_gap_m', 0.012))
        # 라이다 옆면이 등록 가구(멀리서 상판 끝면으로 잰 기준) 와 3 cm 넘게 다르면 가까이서 다른 특징(다리 등, 상판보다 안쪽) 을 본 것
        # (11/19 19:13 실물) -> 간격은 둘 중 가까운 쪽 (상판이 몸 쪽으로 더 나와 있을 수 있음), 방향은 등록 가구로
        ms = self.model_side(sw, -float(self.c['body_front_m']), L)
        if ms is not None and abs((ms[0] - 0.11) - gap_now) > 0.03:
            gm = ms[0] - 0.11
            gap_now = min(gap_now, gm)
            gap_ahead = min(gap_ahead, gm - L * abs(math.tan(ms[1])))
            e = dict(e, phi=ms[1], d=sw * (gap_now + 0.11))
        # 지금 간격이 최소보다 작거나, 진행 방향을 고쳐도 몸 앞 모서리가 곧 닿을 때(앞 0.5 cm 안)만 멈춘다. 비스듬히 줄어드는 것은
        # 아래에서 진행 방향을 고친다 (앞만 보고 멈추면 판 옆에 비스듬히 선 채 빠지다가 오히려 판에 닿음: 가짜 세상 회귀)
        # 11/23: 최소 간격 아래라도 닿기 전 (> contact_gap_m) 이면 멈추지 않고 아래에서 진행 방향만 판 반대로 고침. 닿음·앞 0.5 cm 안만 멈춤
        contact = float((self.c.get('park') or {}).get('contact_gap_m', 0.003))
        if park_gap_verdict(gap_now, gmin, contact) == 'contact' or gap_ahead < 0.005:
            self.halt()
            raise SideTooClose('판 옆 간격이 %.1f cm (앞 끝 %.1f cm) 로 닿음 (접촉 %.1f cm 이하, 최소 %.1f cm) -> 멈춤' % (100 * gap_now, 100 * gap_ahead, 100 * contact, 100 * gmin))
        want = dist - 0.11
        # 면과 나란히 (phi 만큼 돌리기) + 간격 오차를 0.3 m 앞에서 없애는 각도. 원래 방향에서 ±4° 안
        d_yaw = e['phi'] + sw * math.atan2(gap_now - want, 0.3)
        d_yaw = max(-math.radians(6.0), min(math.radians(6.0), la.wrap(p[2] + d_yaw - yaw_hold)))
        return la.wrap(yaw_hold + d_yaw)

    def drive_to(self, goal, near_to=None, final_yaw=True):
        """회전 -> 직진 -> 회전. goal = (x, y, yaw) (자리 기록 틀)."""
        p = self.pose()
        d = math.hypot(goal[0] - p[0], goal[1] - p[1])
        self.log('이동: (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°), 거리 %.2f m' % (
            p[0], p[1], math.degrees(p[2]), goal[0], goal[1], math.degrees(goal[2]), d))
        h = math.atan2(goal[1] - p[1], goal[0] - p[0])
        if self.c['pos_tol_m'] < d <= float(self.c['max_reverse_m']) and abs(la.wrap(h - p[2] - math.pi)) < math.radians(30):
            # 바로 뒤로 짧게: 반 바퀴 두 번 돌지 않고 후진 (뒤는 라이다가 안 보여 max_reverse_m 까지만, 방금 지나온 길)
            self._guarded(self.straight_to, goal[:2], p[2], near_to, True)
        elif d > self.c['pos_tol_m']:
            self._guarded(self.rotate_to, h, near_to)
            self._guarded(self.straight_to, goal[:2], h, near_to)
        if final_yaw:
            self._guarded(self.rotate_to, goal[2], near_to)

    # ---- 라이다 주차
    def align(self, station, stage, overrides):
        cfg = dict(self.lcfg)
        cfg.update({k: v for k, v in overrides.items() if k != 'attempts'})
        self.feed.cfg.update({k: cfg[k] for k in ('max_offset_m', 'max_offset_deg')})
        if not self.live:
            st = self.feed.get().get('station') or {}
            self.feed.select(station)
            time.sleep(0.5)
            st = self.feed.get().get('station') or {}
            self.log('  [DRY] %s %s: %s' % (stage, station, la.fmt_err(st) if st.get('visible') else '다리 못 맞춤 %s' % st))
            return {'success': False, 'dry': True, 'message': 'DRY'}

        def send(v, w):
            self.send(v, w)
        try:
            r = als.run_align(cfg, self.feed, station, send, lambda: self.stop or self.io.stop_requested(),
                              log=self.log, **als.plugins(la))
        except Blocked as e:            # 주차 중 장애물: 멈추고 이번 주차는 실패 (다시 주차는 go_station 이 판단)
            self.halt()
            self.log('  %s %s: 막힘 %s -> 멈추고 이번 주차 실패' % (stage, station, e))
            self.say('blocked')
            return {'success': False, 'message': '막힘: %s' % e, 'errors': {}}
        self.halt()
        self.log('  %s %s: %s' % (stage, station, als.fmt_result(r)))
        return r

    def find_legs(self, station):
        """가르친 다리가 보이나. 안 보이면 제자리에서 search_deg 만큼씩 돌며 찾는다."""
        self.feed.cfg.update({k: self.c['coarse'][k] for k in ('max_offset_m', 'max_offset_deg')})
        self.feed.select(station)

        def seen():
            time.sleep(0.6)
            st = self.feed.get().get('station') or {}
            if not st.get('taught'):
                raise Abort('라이다 자리 %s 를 안 가르침 (demo.sh teach %s)' % (station, station))
            return st if st.get('visible') else None
        st = seen()
        if st:
            return st
        for dd in self.c['search_deg']:
            self.log('  다리 못 찾음 -> 제자리 %+d° 돌며 찾기' % dd)
            self._guarded(self.rotate_to, la.wrap(self.pose()[2] + math.radians(dd)), None)
            st = seen()
            if st:
                return st
            if not self.live:
                break
        return None

    def scan_stack(self, n=6):
        """스캔 n 장 (0.1 s 간격): (각도, 거리 배열 n x 빔, 못 잰 빔은 inf). 없으면 None."""
        A, R = None, []
        for _ in range(n):
            sr = self.io.scan_raw()
            if sr is not None:
                if A is None:
                    A = sr[0]
                if len(sr[1]) == len(A):
                    R.append(gd.clean_ranges(sr[1]))
            time.sleep(0.1)
        return None if A is None or not R else (A, np.array(R))

    def check_carry_occlusion(self, base):
        """운반 자세에서 쥔 물체가 라이다 평면을 가리는지: 집기 전·후 같은 자리 스캔을 비교해 가까워진 빔 = 가림.
        깊이 카메라 시야(±depth_fov_deg) 안이면 그 각도를 빼고 깊이로 대신 보고, 진행 방향 쪽(±carry_block_deg)인데 깊이 밖이면 주행 안 함."""
        now = self.scan_stack()
        if base is None or now is None or base[1].shape[1] != now[1].shape[1]:
            self.log('!! 운반 자세 가림 검사: 스캔 비교 못 함 -> 주행 안 함')
            return False
        ang = base[0]
        # 여러 장: 집기 전은 빔마다 가장 가까운 값, 집기 후는 가운데값 (상자 상판 + 다리 가구는 라이다 평면이 상판 아래 끝 근처라 장마다
        # 상판 면/다리 사이로 지나간 빔이 바뀐다 -> 한 장씩 비교하면 '가까워진 빔' 으로 잘못 봄: 11/19 회귀, 상자+다리 3/3 중단)
        # 집기 후는 가운데값이 아니라 80 % 값 (빔마다 먼 쪽): 쥔 물체는 장마다 늘 같은 곳을 가리지만 상판/다리 가구는 장마다 바뀐다.
        # 가운데값이면 집기 전 6 장이 우연히 모두 '다리만' 이고 (그 빔이 멀거나 못 잼) 집기 후 절반 넘게 '상판' 이면 판 옆면을 쥔 물체로 봐
        # 주행을 거부했다 (가짜 세상 고정 배치 12 번 중 1 번, 가짜 팔은 라이다를 가리지 않음)
        with np.errstate(all='ignore'):
            r0 = np.min(base[1], axis=0)
            r1 = np.percentile(now[1], 80, axis=0)
        occ = np.isfinite(r1) & (r1 < float(self.c['carry_occ_m'])) & (~np.isfinite(r0) | (r0 - r1 > 0.1))
        # 쥔 물체는 여러 빔을 이어서 가린다: 4 빔 넘게 이어진 것만 (못 잰 빔이 깜빡이는 것은 버림)
        keep = np.zeros_like(occ)
        k0 = None
        for k in range(len(occ) + 1):
            if k < len(occ) and occ[k]:
                k0 = k if k0 is None else k0
            elif k0 is not None:
                if k - k0 >= 4:
                    keep[k0:k] = True
                k0 = None
        occ = keep
        if not occ.any():
            self.log('운반 자세: 라이다 평면 가림 없음')
            return True
        deg = np.degrees(ang[occ])
        self.lidar_mask = [(float(deg.min()) - 2.0, float(deg.max()) + 2.0)]
        fov, crit = float(self.c['depth_fov_deg']), float(self.c['carry_block_deg'])
        bad = deg[(np.abs(deg) > fov) & (np.abs(deg) < crit)]
        self.log('운반 자세: 쥔 물체가 라이다 %.0f~%.0f° 를 가림 (빔 %d) -> 그 각도는 라이다에서 빼고 깊이 카메라로 봄' % (
            deg.min(), deg.max(), int(occ.sum())))
        self.event('carry_occlusion', deg=[float(deg.min()), float(deg.max())], beams=int(occ.sum()), uncovered=len(bad))
        if len(bad):
            self.log('!! 가린 각도 일부(%.0f~%.0f°)가 깊이 카메라 시야 밖 진행 방향 -> 주행 안 함 (운반 자세 바꿔야 함)' % (bad.min(), bad.max()))
            self.say('check')
            return False
        return True

    def confirm_target(self, name, st):
        """라이다 모양만 믿지 않는다 (11/18 사고: L자 모양을 식탁으로 봄): 라이다로 맞춘 다리 자리에 본체 카메라로도
        (1) 깊이 다리가 있고 (2) 컬러가 흰색(종이컵)인지 본다. confirm_min_legs 개 이상이면 확인."""
        if st.get('source') == 'edge':
            return self.confirm_edge(name, st)
        legs = np.asarray(st.get('taught_legs') or [])
        if not len(legs):
            return False
        pose = (st['fwd_m'], st['left_m'], math.radians(st['turn_deg']))     # 자리 기준 지금 LIMO
        rel = [compose(inv(pose), (p[0], p[1], 0.0))[:2] for p in legs]     # 지금 LIMO 기준 다리
        dl = self.io.depth_legs(self.lcfg)
        dlegs = dl[0] if dl else np.zeros((0, 2))
        img = self.io.color()
        f = self.io.depth_frame()
        K = f[1] if f else None
        n_in, n_ok, notes = 0, 0, []
        for (x, y) in rel:
            uv = project(K, self.c, x, y, float(self.c['floor_z']) + 0.06) if K else None
            if uv is None or not (0 <= uv[0] < 640 and 0 <= uv[1] < 480):
                continue
            n_in += 1
            dok = len(dlegs) and float(np.min(np.linalg.norm(dlegs - np.array([x, y]), axis=1))) < 0.06
            if img is not None:
                u, v = int(uv[0]), int(uv[1])
                g = float(img[max(0, v - 3):v + 4, max(0, u - 3):u + 4].mean())
                cok = g > float(self.c['white_min'])
            else:
                g, cok = float('nan'), True
            notes.append('(%.2f,%.2f) 깊이 %s 밝기 %.0f' % (x, y, 'O' if dok else 'X', g))
            n_ok += int(bool(dok) and cok)
        need = int(self.c['confirm_min_legs'])
        good = n_ok >= need
        self.log('  본체 카메라 확인 %s: 화면 안 다리 %d, 확인 %d/%d 필요 -> %s  %s' % (name, n_in, n_ok, need, '맞음' if good else '아님', '; '.join(notes)))
        self.event('confirm', name=name, n_in=n_in, n_ok=n_ok, ok=good)
        return good

    def edge_len_note(self, name, g):
        """면 길이 기록 (EdgeFeed 가 두 끝이 다 보이고 앞 끝이 0.75 m 안일 때 모은 값의 가운데값). 아직 없으면 설정 length_m."""
        b = base_name(name)
        q = self.feed.edge_len_samples.get(b) or []
        L = self.feed.edge_len.get(b)
        self.log('  옆면 길이: %s' % ('%.3f m (%d 장)' % (L, len(q)) if L else '아직 못 잼 -> 설정 %.2f m (들어가며 잼)' % g['length_m']))
        self.event('edge_len', name=b, n=len(q), length=L)

    def edge_now(self, name, n=20):
        """지금 직선 여러 장의 가운데값: (phi, d, 면 가운데 (x, y), 앞 끝, 장 수) 또는 None."""
        es = []
        self.feed.select(name)
        for _ in range(n):
            time.sleep(0.1)
            st = self.feed.get().get('station') or {}
            if st.get('source') == 'edge' and st.get('edge_now'):
                es.append(st['edge_now'])
        if len(es) < max(3, n // 4):
            return None
        b = base_name(name)
        g = (self.eg(b) or {})
        L = self.feed.edge_len.get(b) or float(g.get('length_m', 0.63))
        return {'phi': float(np.median([e['phi'] for e in es])), 'd': float(np.median([e['d'] for e in es])),
                'mid': np.median([edge_mid(e, L) for e in es], axis=0), 'front': np.median([e['front'] for e in es], axis=0),
                'n': len(es), 'L': L, 'back_cut': bool(np.mean([bool(e.get('back_cut')) for e in es]) > 0.5)}

    def place_plan(self, name, obj):
        """주차한 뒤 라이다 직선(여러 장 가운데값)으로 물건 놓을 점을 계산하고 팔이 닿는지 본다.
        반환 {'ok', 'x', 'y', 'dx'(앞뒤로 옮겨야 할 양), 'why', ...}. 놓을 점 = 면 가운데 + 자리 배치 (u, v)."""
        b = base_name(name)
        g = self.eg(b)
        lay = self.c['layout']
        E = self.edge_geo(name) if self.geo_on() and 'table' in self.reg else self.edge_now(name)
        if not g or E is None:
            return {'ok': False, 'why': '직선(식탁 옆면)이 안 보임', 'dx': 0.0}
        s = -1.0 if E['d'] < 0 else 1.0
        p = layout_points(E['mid'], E['phi'], s, {obj: self.c['items'][obj]})[obj]
        gap = abs(E['d']) - 0.11
        dx = float(p[0]) - float(lay['arm_x'])
        reach = abs(float(p[1]))
        # 놓는 방향 (리드 11/22): 자리 변 기준. inward = 물건 머리(숟가락 머리·젓가락 끝)가 자리 변에서 식탁 안쪽으로 곧게 (변과 수직, 서로 나란히),
        # edge = 변과 나란히 (접시·컵, 둥글어서 상관없음). LIMO 틀 각도 (rad): 변 방향 phi, 식탁 쪽 = phi + s·90° (s: 식탁이 왼쪽 +1, 오른쪽 -1)
        mode = str(self.c['items'][obj].get('yaw', 'edge'))
        yaw_b = la.wrap(E['phi'] + s * math.pi / 2) if mode == 'inward' else la.wrap(E['phi'])
        out = {'obj': obj, 'x': round(float(p[0]), 4), 'y': round(float(p[1]), 4), 'yaw': round(float(yaw_b), 4), 'yaw_mode': mode,
               'gap': round(gap, 4), 'phi_deg': round(math.degrees(E['phi']), 2),
               'mid': [round(float(v), 4) for v in E['mid']], 'L': round(E['L'], 3), 'dx': round(dx, 4), 'reach': round(reach, 4)}
        why = []
        if abs(dx) > float(lay['arm_x_tol']):
            why.append('앞뒤 %.1f cm 어긋남' % (dx * 100))
        if reach > float(lay['reach_m']) + float(lay['reach_tol_m']):
            why.append('옆으로 %.3f m (팔 %.2f m) - 간격 %.1f cm 가 큼' % (reach, lay['reach_m'], gap * 100))
        if abs(math.degrees(E['phi'])) > float(lay['max_phi_deg']):
            why.append('면과 %.1f° 비스듬' % math.degrees(E['phi']))
        out['ok'] = not why
        out['why'] = ', '.join(why)
        self.log('  놓을 점 %s: 간격 %.1f cm, 면 각도 %+.1f°, 면 가운데 (%.3f, %.3f), 면 길이 %.3f -> (%.3f, %.3f), 팔까지 앞뒤 %+.1f cm, 옆 %.3f m -> %s' % (
            obj, gap * 100, out['phi_deg'], E['mid'][0], E['mid'][1], E['L'], p[0], p[1], dx * 100, reach, '닿음' if out['ok'] else out['why']))
        self.event('place_plan', **out)
        return out

    def check_placed(self):
        """놓은 뒤 손목 카메라로 위에서 본다 (메인 세션 자세 11/18: 접시 전체가 보임). 팔은 hold 로 잠깐 멈췄다가 데몬이 스스로 접는다.
        가장자리 거리 판정 기준(화면 -> 식탁 좌표)은 아직 없어서 상자·사진만 남긴다."""
        pc = self.c.get('place_check') or {}
        if not pc.get('q'):
            return None
        rid = 'demo_view_%s' % datetime.now().strftime('%H%M%S')
        self.log('== 손목 카메라로 놓은 접시 보기 (자세 %s)' % pc['q'])
        if not self.live:
            self.log('  [DRY] /ts/arm/traj, vision_req detect 안 보냄')
            return None
        self.io.arm_traj({'id': rid, 'waypoints': [{'q': pc['q'], 't': float(pc.get('t', 3.0))}], 'end': 'hold',
                          'hold_s': float(pc.get('hold_s', 4.0)), 'speed_scale': 0.6})
        t0 = time.time()
        while time.time() - t0 < 20:
            self.check_stop()
            a = self.io.arm_status() or {}
            q = a.get('q') or (a.get('last_result') or {}).get('q')
            if a.get('ros_run_id') == rid and q and max(abs(x - y) for x, y in zip(q, pc['q'])) < 0.08:
                break
            time.sleep(0.2)
        else:
            self.log('  보기 자세에 못 감 (상태 %s)' % (self.io.arm_status() or {}).get('last_result'))
            return None
        time.sleep(0.8)
        did = rid + '_det'
        self.io.arm_req({'id': did, 'cmd': 'detect', 'object': 'plate', 'wait_motion': False})
        out, t1 = {}, time.time()
        while time.time() - t1 < 10:
            v = self.io.vision() or {}
            if v.get('id') == did and v.get('ok') is not None:
                out = v
                break
            time.sleep(0.2)
        files = self.io.wrist_files(did, self.logdir)
        self.log('  놓은 접시: %s, 상자 %s, 사진 %s' % ('보임' if out.get('ok') else '안 보임', out.get('boxes'), files))
        self.event('place_check', ok=out.get('ok'), boxes=out.get('boxes'), feature=out.get('feature'))
        t2 = time.time()
        while time.time() - t2 < 20 and (self.io.arm_status() or {}).get('busy'):
            time.sleep(0.2)
        return out.get('ok')

    def confirm_edge(self, name, st):
        """직선 자리(식탁 옆면) 본체 카메라 확인: 라이다 직선을 화면에 비춰, 그 위(식탁 윗면 높이 아래) 칸이 어두운(검은 판) 지 본다.
        검은 판은 깊이가 안 나오므로 깊이가 아니라 밝기로 본다. 화면에 안 들어오면 확인 못 함 = 주차 안 함."""
        cur = st.get('edge_now')
        img = self.io.color()
        f = self.io.depth_frame()
        if cur is None or f is None:
            self.log('  본체 카메라 확인 %s: 직선/카메라 없음 -> 아님' % name)
            return False
        K = f[1]
        a, b = np.array(cur['back']), np.array(cur['front'])
        n_in, n_dark, vals = 0, 0, []
        h = float(self.c['floor_z']) + float(self.c['edge_check_h'])
        for k in np.linspace(0.0, 1.0, 9):
            p = a + (b - a) * k
            uv = project(K, self.c, p[0], p[1], h)
            if uv is None or not (0 <= uv[0] < 640 and 0 <= uv[1] < 480):
                continue
            n_in += 1
            if img is None:
                continue
            u, v = int(uv[0]), int(uv[1])
            g = float(img[max(0, v - 3):v + 4, max(0, u - 3):u + 4].mean())
            vals.append(round(g))
            n_dark += int(g < float(self.c['dark_max']))
        need = int(self.c['confirm_min_edge_pts'])
        good = img is None and n_in >= need or n_dark >= need
        self.log('  본체 카메라 확인 %s (직선): 화면 안 %d 점, 어두움 %d/%d 필요 %s -> %s' % (name, n_in, n_dark, need, vals, '맞음' if good else '아님'))
        self.event('confirm', name=name, shape='edge', n_in=n_in, n_dark=n_dark, ok=good)
        return good

    def far_locate(self, name):
        """멀리서(0.5~3 m) 자리 찾기: 본체 깊이 카메라 다리 + 라이다 다리를 가르친 다리 모양과 맞춘다 (lidar_align.estimate_pose).
        odom 으로 예상한 자세를 prior 로 줘서 직사각형의 180° 뒤집힌 해를 고르지 않고, 예상과 너무 다르면 버린다.
        찾으면 그 자리 기록으로 자세를 고친다 (anchor). 반환: 고친 양 (m, °) 또는 None."""
        if self.geo_on() and self.kind_of(name) in self.reg:     # 크기로 등록한 물체: 다시 보고 LIMO 자세를 고침
            return (0.0, 0.0) if self.kind_of(name) in self.geo_look(quiet=True) else None
        taught = (la.load_stations(self.lcfg).get(name) or {}).get('legs')
        if not taught:
            return None
        sp = self.station_pose(name)
        pred = compose(inv(sp), self.pose())               # 자리 기준 지금 LIMO (예상)
        dl = self.io.depth_legs(self.lcfg)
        dleg = dl[0] if dl else np.zeros((0, 2))
        lleg = np.asarray(self.feed.get().get('legs') or np.zeros((0, 2))).reshape(-1, 2)
        cand = list(dleg)
        for p in lleg:
            if not cand or min(np.linalg.norm(np.asarray(cand) - p, axis=1)) > 0.05:
                cand.append(p)
        cand = np.asarray(cand).reshape(-1, 2)
        lim = self.c['far']
        cfg = dict(self.lcfg, max_offset_m=float(lim['max_offset_m']), max_offset_deg=180.0, match_tol_m=float(lim['match_tol_m']))
        est = la.estimate_pose(taught, cand, cfg, prior=np.array(pred)) if len(cand) >= 2 else None
        info = '깊이 다리 %d, 라이다 다리 %d, 바닥 %s' % (len(dleg), len(lleg), None if not dl or dl[1] is None else round(dl[1], 3))
        if est is None or len(est['pairs']) < int(lim['min_legs']):
            self.log('  멀리 찾기 %s: 못 맞춤 (%s)' % (name, info))
            return None
        x, y, th = est['pose']
        dpos = math.hypot(x - pred[0], y - pred[1])
        dyaw = math.degrees(la.wrap(th - pred[2]))
        if dpos > lim['max_fix_m'] or abs(dyaw) > lim['max_fix_deg']:
            self.log('  멀리 찾기 %s: 예상과 너무 다름 (%.2f m, %.0f°) -> 안 씀 (%s)' % (name, dpos, dyaw, info))
            return None
        o = self.io.odom_pose()
        self.anchor = compose(compose(sp, (x, y, th)), inv(o))
        self.log('  멀리 찾기 %s: 다리 %d 개 맞음 (잔차 %.1f cm) -> 자세 %.2f m, %+.1f° 고침 (%s)' % (
            name, len(est['pairs']), est['rms'] * 100, dpos, dyaw, info))
        self.event('far_locate', name=name, fix_m=dpos, fix_deg=dyaw, legs=len(est['pairs']), rms=est['rms'])
        return dpos, dyaw

    def relocalize(self):
        """보이는 자리(식기함·식탁) 다리로 자세를 고친다 (출발 자리에는 다리가 없어 돌아갈 때 odom 오차가 쌓이므로)."""
        if self.geo_on() and self.reg:
            return bool(self.geo_look(quiet=True))
        for n in (self.c['holder'], self.c['table']):
            if n in self.poses and self.far_locate(n):
                return True
        return False

    # ---- 크기로 찾기 (가르치기 없이, 리드 11/18): 라이다 윤곽 -> 등록 치수와 맞으면 등록 -> 자리 계산
    def geo_on(self):
        return bool((self.c.get('geom') or {}).get('enabled'))

    def eg(self, b):
        g = eg_of(self.c, b)
        if g is not None and b in self.seat_side:
            g = dict(g, side=self.seat_side[b])       # 식탁 자리는 들어가는 줄이 비는 방향으로 (geo_station_poses)
        if g is not None and g.get('kind') == 'holder' and self.holder_sw is not None:
            g = dict(g, side='left' if self.holder_sw > 0 else 'right')   # 식기함 오른쪽 주차 (pick.allow_right, 리드 11/22)
        return g

    def cfg_hsw(self):
        """설정의 식기함 판 쪽 (edge_geom.holder.side: left +1, right -1)."""
        g = eg_of(self.c, self.c['holder']) or {}
        return -1.0 if g.get('side', 'right') == 'right' else 1.0

    def pick_sw(self, k, s_, p=None):
        """식기함 옆면 k 에 설 때 판을 LIMO 왼쪽/오른쪽 어느 쪽에 둘까 (리드 11/22 pick.allow_right): 꺼져 있으면 설정 쪽 그대로 (None, s_).
        켜져 있으면 두 방향 다 후보 (물체 p 를 알면 그 방향에서 앞뒤로 닿는 것만, s 는 그 방향 기준으로 다시 계산) 중 출발점
        (park_side 시작점) 이 지금 자리에서 가까운 쪽 (짧은 길). -> (holder_sw, s)"""
        P = self.c.get('pick') or {}
        if not P.get('allow_right') or self.reg.get('holder') is None or k is None:
            return None, s_
        b = self.c['holder']
        hr = self.reg['holder']
        c = np.asarray(hr['center'], float)
        s0 = float((eg_of(self.c, b) or {}).get('s0_m', 0.0))
        here = np.array(self.pose()[:2])
        old = (self.holder_sw, self.holder_n, self.holder_s, self.holder_gap)
        opts = []
        try:
            for sw in (self.cfg_hsw(), -self.cfg_hsw()):
                sd = holder_sides(hr, sw)[k]
                if p is not None:
                    ok_d, ok_a, s2 = side_reach(sd, c, p, P, self.taught_x)
                    if not ok_a:
                        continue
                else:
                    s2 = s0
                self.holder_sw, self.holder_n, self.holder_s, self.holder_gap = sw, float(sd['n']), s2, None
                st = self.side_start(b)[0]
                opts.append((float(np.linalg.norm(np.array(st[:2]) - here)), sw, s2))
        finally:
            self.holder_sw, self.holder_n, self.holder_s, self.holder_gap = old
        if not opts:
            return None, s_
        if str(P.get('side_choice', 'shorter')) == 'right' and any(o[1] < 0 for o in opts):
            opts = [o for o in opts if o[1] < 0]          # 오른쪽만 (팔 오른쪽 시험용)
        d, sw, s2 = min(opts, key=lambda o: o[0])
        self.log('  식기함 %s 에 판을 LIMO %s 에 두고 섬 (출발점까지 %.2f m%s)' % (
            self.side_label(k), '왼쪽' if sw > 0 else '오른쪽', d, ', 다른 쪽 %.2f m' % max(o[0] for o in opts) if len(opts) > 1 else ''))
        return (None if sw == self.cfg_hsw() else sw), s2

    def reg_key_of(self, name):
        """자리 이름 -> 등록 가구 이름 ('table2_seat1@cup' -> 'table2', 'holder' -> 'holder')."""
        m_ = SEAT_RE.match(base_name(name))
        return table_key(m_.group(1)) if m_ else self.kind_of(name)

    def kind_of(self, name):
        b = base_name(name)
        if SEAT_RE.match(b) or b == base_name(self.c['table']):
            return 'table'
        g = (self.eg(b) or {})
        return 'holder' if g.get('kind') == 'holder' else None

    def geo_load(self):
        """지난 실행에서 등록한 위치 (같은 출발 자리 기준 틀일 때만 뜻이 있음 -> '먼저 확인할 곳' 으로만 쓰고 보이면 확정)."""
        full = load_yaml(self.c['geom'].get('objects_path', '~/.config/ts_demo/objects.yaml'))
        d = full.get('objects') or {}
        self.assign = dict(full.get('assign') or {})        # 앱이 정해 준 식탁 번호 (가구가 다시 판별돼도 uid 로 이어짐)
        for k, v in d.items():
            self.reg[k] = dict(v, verified=False, kind=v.get('kind', 'table' if k.startswith('table') else k))
        if self.reg:
            self.log('지난번 등록 위치 (먼저 확인): %s' % {k: (round(v['center'][0], 2), round(v['center'][1], 2)) for k, v in self.reg.items()})

    def map_path(self):
        return os.path.expanduser((self.c.get('geom') or {}).get('map_path', '~/.config/ts_demo/map.yaml'))

    def map_load(self):
        """정해진 맵 (리드 11/19 기본): 식기함·식탁 위치·방향·번호를 출발 자리(home) 기준으로 적은 파일. 있으면 그대로 등록해 두고
        (확인 전) 출발하면 그 위치에서 가구를 보고 LIMO 위치를 맞춘다. 없거나 옮겨졌으면 찾기·갱신 경로 (번호는 맵의 같은 식탁에서 이어받음)."""
        path = self.map_path()
        if not (self.c.get('geom') or {}).get('use_map', True) or not os.path.exists(path):
            return False
        m = load_yaml(path)
        home = self.poses.get(self.c['start'])
        H = tuple(home) if home is not None else (0.0, 0.0, 0.0)
        n = 0
        for f in m.get('furniture') or []:
            w = compose(H, (float(f['x']), float(f['y']), float(f['yaw'])))
            ent = {'kind': f['kind'], 'center': [w[0], w[1]], 'yaw': la.wrap(w[2]), 'dims': [float(f['w']), float(f['h'])],
                   'uid': f.get('id'), 'verified': False, 'from_map': True}
            if f['kind'] == 'holder':
                ent['face'] = la.wrap(float(f.get('face', f['yaw'])) + H[2]) if 'face' in f else ent['yaw']
                self.reg['holder'] = ent
            else:
                ent.update(number=f.get('number'), fixed_number=bool(f.get('number')), num_how='map', merged=bool(f.get('merged')),
                           absorbed=list(f.get('absorbed') or []))
                if f.get('low_half') is not None:
                    lh = compose(H, (float(f['low_half'][0]), float(f['low_half'][1]), 0.0))
                    ent['low_half'] = [lh[0], lh[1]]
                self.reg[table_key(f['number']) if f.get('number') else 'tableX%d' % (n + 1)] = ent
            n += 1
        self.numbering = 'map'
        self.log('맵 %s: 가구 %d 개 (%s) -> 출발하면 그 위치에서 확인' % (path, n, ', '.join('%s=%s' % (k, v.get('uid')) for k, v in self.reg.items())))
        self.geo_apply(quiet=True)             # 맵 위치로 자리를 먼저 계산 (보이면 고침)
        return True

    def map_save(self):
        """지금 등록 가구를 맵 파일로 (출발 자리 home 기준). 확인한 것만."""
        home = self.poses.get(self.c['start'])
        H = inv(tuple(home)) if home is not None else (0.0, 0.0, 0.0)
        fur = []
        for k, v in sorted(self.reg.items()):
            if not v.get('verified'):
                continue
            q = compose(H, (v['center'][0], v['center'][1], v['yaw']))
            f = {'id': v.get('uid') or k, 'kind': v.get('kind', k), 'x': round(q[0], 4), 'y': round(q[1], 4), 'yaw': round(la.wrap(q[2]), 5),
                 'w': float(v['dims'][0]), 'h': float(v['dims'][1])}
            if v.get('kind') == 'holder' and 'face' in v:
                f['face'] = round(la.wrap(float(v['face']) + H[2]), 5)
            if v.get('kind') == 'table':
                f.update(number=v.get('number'), merged=bool(v.get('merged')), absorbed=list(v.get('absorbed') or []))
                if v.get('low_half') is not None:
                    lh = compose(H, (v['low_half'][0], v['low_half'][1], 0.0))
                    f['low_half'] = [round(lh[0], 4), round(lh[1], 4)]
            fur.append(f)
        save_yaml(self.map_path(), {'frame': 'home' if home is not None else 'odom', 'furniture': fur,
                                    'saved': datetime.now().isoformat(timespec='seconds')})
        return fur

    def geo_save(self, force=False):
        if not self.live and not force:
            return
        if not self.pose_known and not self.zone_trusted():
            return                             # 위치 모름: 지금 틀이 맵(출발 자리) 틀과 달라 저장하면 맵이 망가짐 (단, 확인한 가구가 다 자기 구역 안이면 고정 배치 틀이라 저장)
        if (self.c.get('geom') or {}).get('use_map', True) and any(v.get('verified') for v in self.reg.values()):
            self.map_save()                    # 맵 갱신 (옮겨짐·합쳐짐·새로 찾음)
        save_yaml(self.c['geom'].get('objects_path', '~/.config/ts_demo/objects.yaml'),
                  {'objects': json.loads(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'verified'} for k, v in self.reg.items()},
                                                    default=float)), 'assign': self.assign,
                   'frame': 'start=%s (자리 기록과 같은 틀)' % self.c['start'], 'at': datetime.now().isoformat(timespec='seconds')})

    def learned_path(self):
        return os.path.expanduser((self.c.get('geom') or {}).get('learned_path', '~/.config/ts_demo/furniture_geom.yaml'))

    def learn_geom(self, n_min=6, spread_deg=20.0, change_m=0.03, votes_need=3):
        """다리 간격 학습 (리드 11/19): 종류마다 시료(다리 4 개 다 보인 것이 n_min 넘으면 그것만)가 n_min 넘고 보는 방향이 spread_deg 넘게 퍼지면
        중앙값·표준편차로 정한다. 처음이면 저장 (furniture_geom.yaml), 이미 있으면 change_m 안이면 다듬고, 넘으면 가구 교체 후보로
        세어 votes_need 번 연속일 때만 바꾼다. 상판 크기 = 다리 간격 + 상판이 다리 중심보다 나온 양 (설정 대략값의 (size-legs)/2)."""
        changed = False
        for kind in ('holder', 'table'):
            obs = [o for o in self.leg_obs if o['kind'] == kind]
            if sum(o['n'] >= 4 for o in obs) >= n_min:
                obs = [o for o in obs if o['n'] >= 4]
            if len(obs) < n_min:
                continue
            b = np.array([o['bear'] for o in obs])
            spread = max(abs(la.wrap(x - y)) for x in b for y in b)
            if math.degrees(spread) < spread_deg:
                continue
            M = np.array([o['meas'] for o in obs])
            med, sd = np.median(M, axis=0), np.std(M, axis=0)
            self.leg_obs = [o for o in self.leg_obs if o['kind'] != kind]
            old = (self.learned.get(kind) or {}).get('legs')
            cfg_k = ((self.c.get('geom') or {}).get(kind) or {})
            base_legs = cfg_k.get('legs') or self.spec[kind].get('legs')
            base_size = cfg_k.get('size') or self.spec[kind].get('size')
            over = [(float(base_size[i]) - float(base_legs[i])) / 2 for i in (0, 1)]
            if old is not None and max(abs(med[0] - old[0]), abs(med[1] - old[1])) > change_m:
                # 바뀐 값 확인 수는 파일에 남겨 실행을 넘어 센다 (한 실행에서 3 번 못 모을 수 있음)
                ent0 = self.learned.setdefault(kind, {})
                v = [list(x) for x in (ent0.get('change_votes') or [])]
                v.append([round(float(med[0]), 4), round(float(med[1]), 4)])
                ent0['change_votes'] = v[-votes_need:]
                if self.live:
                    save_yaml(self.learned_path(), self.learned)
                if len(v) < votes_need or np.max(np.ptp(np.array(v[-votes_need:]), axis=0)) > change_m:
                    self.log('  %s 다리 간격 %s 이 기억한 %s 과 다름 (%d/%d 번째 확인)' % (
                        gd.NAME[kind], np.round(med, 3).tolist(), old, len(v), votes_need))
                    self.event('legs_change_vote', furn=kind, meas=med.tolist(), known=old, n=len(v))
                    continue
                self.log('== %s 가 바뀐 것 같음 (다리 간격 %d 번 연속 %s, 기억 %s) -> 새 값으로' % (gd.NAME[kind], votes_need, np.round(med, 3).tolist(), old))
                self.event('furniture_changed', furn=kind, meas=med.tolist(), old=old)
                ent0['change_votes'] = []
            elif old is not None:
                (self.learned.get(kind) or {})['change_votes'] = []
                med = 0.7 * np.asarray(old, float) + 0.3 * med          # 기억한 값 근처: 조금씩 다듬음
            ent = dict(self.learned.get(kind) or {})
            ent.update(legs=[round(float(med[0]), 4), round(float(med[1]), 4)], legs_std=[round(float(sd[0]), 4), round(float(sd[1]), 4)],
                       legs_n=len(obs), legs_spread_deg=round(math.degrees(spread), 1),
                       size=[round(float(med[0] + 2 * over[0]), 4), round(float(med[1] + 2 * over[1]), 4)],
                       at=datetime.now().isoformat(timespec='seconds'))
            if old is None:
                self.log('== %s 다리 간격을 재서 기억: %s (표준편차 %s, %d 장, 보는 방향 %.0f° 퍼짐) -> 상판 %s' % (
                    gd.NAME[kind], ent['legs'], ent['legs_std'], len(obs), math.degrees(spread), ent['size']))
                self.event('legs_learned', furn=kind, **{k: ent[k] for k in ('legs', 'legs_std', 'legs_n', 'size')})
            self.learned[kind] = ent
            self.spec[kind].update(legs=ent['legs'], size=ent['size'])
            changed = True
        for kind, S_ in list(self.boardz_obs.items()):                  # 상판 아래·윗면 높이 (깊이)
            if len(S_) < 10:
                continue
            A = np.array(S_)
            bz = [round(float(np.median(A[:, 0])), 4), round(float(np.median(A[:, 1])), 4) if np.isfinite(A[:, 1]).any() else None]
            if bz[1] is None:
                bz[1] = float((self.spec[kind].get('board_z') or [0.09, 0.162])[1])
            self.boardz_obs[kind] = []
            ent = dict(self.learned.get(kind) or {})
            ent.update(board_z=bz, board_z_std=round(float(np.std(A[:, 0])), 4))
            if (self.learned.get(kind) or {}).get('board_z') is None:
                self.log('== %s 상판 높이를 깊이로 재서 기억: 아래 %.3f, 위 %.3f m' % (gd.NAME[kind], bz[0], bz[1]))
                self.event('board_z_learned', furn=kind, board_z=bz)
            self.learned[kind] = ent
            self.spec[kind]['board_z'] = bz
            changed = True
        if changed and self.live:
            save_yaml(self.learned_path(), self.learned)

    def geo_scan(self):
        """스캔 한 장 -> 세상 좌표 후보 [(종류, 가운데, 방향, 크기, 방법, 애매 여부)]."""
        sr = self.io.scan_raw()
        if sr is None:
            return []
        p = self.pose()
        a, r = sr
        det = gd.detect(float(a[0]), float(a[1] - a[0]), r, self.c['lidar_x'], self.spec)
        getattr(self.io, 'judge', lambda *x: None)(det)         # 가짜 세상: 참값과 비교해 판별 성공·오판 세기
        self._dets.append((p, det))
        self.map_update(sr, force=True)
        F = det['features']
        R_view = float((self.c['geom'].get('look_m') or {}).get('holder', 1.15))

        def face_views(f):
            # 본 면마다 그 면을 정면으로 보는 자리 (면 가운데에서 바깥 법선으로 R_view): 검은 면은 정면 가까이 봐야 두 끝이 다 보여
            # 길이를 잰다 (11/19 실물: 비스듬히 본 모서리 두 변이 다 '최소 길이' -> 애매). 짧은 변 40 을 정면으로 보면 식기함으로 갈린다
            out = []
            for li in f['lines']:
                ln = F['lines'][li]
                n_in = ln['n'] if float(ln['n'] @ (ln['c'] - F['sensor'])) > 0 else -ln['n']
                v = (ln['p0'] + ln['p1']) / 2 - n_in * R_view
                out.append((np.array(compose(p, (v[0], v[1], 0.0))[:2]), float(ln['len'])))
            return out
        for f in det['feats']:          # 아직 못 가린 윤곽: 애매한 것 가운데, 길이를 다 못 잰 변의 안쪽 -> 찾을 때 다가가 다른 변을 본다
            if f['how'] == 'partial' and f['sides']['a'][0] >= 0.3:
                ln = F['lines'][f['lines'][0]]
                n_in = ln['n'] if float(ln['n'] @ (ln['c'] - F['sensor'])) > 0 else -ln['n']
                q = (ln['p0'] + ln['p1']) / 2 + n_in * 0.25
                self.pend.append((np.array(compose(p, (q[0], q[1], 0.0))[:2]), time.time(), face_views(f)))
            elif f['kind'] == 'ambiguous' and f['how'] != 'end':
                for cd in f['ok'][:1]:
                    self.pend.append((np.array(compose(p, (cd['center'][0], cd['center'][1], 0.0))[:2]), time.time(), face_views(f)))
        del self.pend[:-60]
        # 11/24 리드: '잰 변 길이' 하나로 식기함·식탁을 가른다. 두 끝까지 잰 변을 세상 좌표 선분으로 기억 (다른 때·자리에서 잰 40·60 을 합침)
        for f in det['feats']:
            if f['how'] not in ('side', 'corner'):
                continue
            for li, k_ in zip(f['lines'], ('a', 'b')):
                v = f['sides'].get(k_)
                if not (isinstance(v, (list, tuple)) and len(v) == 2 and v[1]):
                    continue
                ln = F['lines'][li]
                a_ = np.array(compose(p, (float(ln['p0'][0]), float(ln['p0'][1]), 0.0))[:2])
                b_ = np.array(compose(p, (float(ln['p1'][0]), float(ln['p1'][1]), 0.0))[:2])
                if not hasattr(self, 'side_mem'):
                    self.side_mem = []
                self.side_mem.append((time.time(), a_, b_, float(v[0])))
        if hasattr(self, 'side_mem'):
            del self.side_mem[:-800]
        out = []
        G = self.c['geom']
        for f in det['feats']:
            if not f['kind']:
                continue
            amb = f['kind'] == 'ambiguous'
            ws = []
            for cd in f['ok']:
                w = compose(p, (cd['center'][0], cd['center'][1], cd['yaw']))
                ws.append({'kind': cd['kind'], 'merged': bool(cd.get('merged')), 'center': np.array(w[:2]), 'yaw': w[2], 'dims': cd['dims'], 'how': f['how'],
                           'amb': amb, 'sides': f['sides'], 'robot': p, 'meas': cd.get('meas'), 'check': bool(cd.get('check')),
                           'strict': bool(cd.get('strict', True))})
                if f['how'] == 'legs' and cd.get('meas'):
                    # 다리 간격 학습 시료 (리드 11/19: 사람이 줄자로 재지 않고 실행기가 직접 재서 기억). 보는 방향 = LIMO -> 가구
                    self.leg_obs.append({'kind': cd['kind'], 'center': np.array(w[:2]), 'meas': list(cd['meas']), 'n': int(cd.get('n_legs', 3)),
                                         'bear': math.atan2(w[1] - p[1], w[0] - p[0]), 't': time.time()})
                    del self.leg_obs[:-400]
            zone_on = not getattr(self, '_zone_off', False)   # 출발 자리 확인 중에는 끔 (구역은 출발 자리 기록 기준인데 그 기록을 확인하는 중)
            if amb and not f.get('merged'):
                # 고정 배치 구역으로 가르기 (리드 11/22: 구역 안 60 cm 긴 변 하나 = 그 종류), 못 가르면 깊이 둘째 단서 (라이다와 같을 때만)
                # 11/24 리드: 잰 변 길이 하나로 가름 (예전 모양 맞추기·구역·깊이 가르기 대신). 결정 변이 있고 안 맞는 변이 없는 종류가 하나면 그 종류
                sd_now = [float(v[0]) for k_, v in (f.get('sides') or {}).items() if k_ in ('a', 'b') and isinstance(v, (list, tuple)) and len(v) == 2 and v[1]]
                good = sorted({w['kind'] for w in ws if (lambda e: e[0] and not e[1])(self.side_evidence(w['kind'], w['center'], w['yaw'], w['dims'], sd_now))})
                if len(good) == 1 and f['how'] != 'end':
                    ws, amb = [dict(w, amb=False, why='sides') for w in ws if w['kind'] == good[0]], False
            if not amb and self.prior_T is not None and zone_on:
                # 구역 밖 같은 크기 윤곽은 새 등록에 안 씀 (식기함 outside: ignore). 이미 등록한 것 근처면 (자세 고치기) 그대로
                ws = self.zone_filter(ws, float(G.get('max_fix_m', 0.5)))
            if amb:
                # 애매한 특징: 종류마다 등록 위치에 가장 가까운 가정 하나만 (방향 차 10° 안). 한 끝 후보('end')는 등록된 종류만
                keep = []
                for kind in ('holder', 'table'):
                    cs = [w for w in ws if w['kind'] == kind]
                    if not cs:
                        continue
                    nr = self.reg_near(kind, np.mean([w['center'] for w in cs], axis=0))
                    r = self.reg[nr[0]] if nr else None
                    if r is None:
                        if f['how'] != 'end':
                            keep += cs
                        continue
                    sym = sym_of(kind)
                    cs = [w for w in cs if abs(yaw_near(w['yaw'], r['yaw'], sym) - r['yaw']) < math.radians(float(G.get('amb_deg', 15)))]
                    if cs:
                        keep.append(min(cs, key=lambda w: np.linalg.norm(w['center'] - np.asarray(r['center']))))
                ws = keep
            out += ws
        return out

    def geo_look(self, n=None, quiet=False):
        """여러 장을 보고 등록·확인한다. 같은 자리(±match_m, ±match_deg)가 confirm_scans 장 넘게 나오면 등록.
        이미 등록한 물체가 보이면 물체는 그대로 두고 LIMO 자세를 고친다 (물체는 안 움직이고 odom 이 틀린다).
        애매한 것(식기함 긴 변 60 ≈ 식탁 61)은 등록한 위치 근처일 때만 그 종류로 본다. 반환: 이번에 보인 종류 집합."""
        G = self.c['geom']
        n = int(n or G.get('look_scans', 6))
        obs = []
        self._dets = []
        for _ in range(n):
            obs += self.geo_scan()
            time.sleep(0.15)
        self.check_merge(self._dets)
        if any(v.get('kind') == 'table' and v.get('verified') and not v.get('merged') for v in self.reg.values()):
            self.check_merge_grid(quiet)
        res = {}
        am, ex = float(G.get('amb_m', 0.25)), float(G.get('amb_excl_m', 1.0))
        for o in obs:
            if o['amb']:
                # 애매(식기함 긴 변 60 ≈ 식탁 61): 그 종류 등록 위치 근처면 그 종류. 식탁은 식기함이 등록돼 있고 그 위치에서
                # amb_excl_m 넘게 떨어져 있으면 식탁 (식기함 자리가 아닌 곳의 60 cm 윤곽). 식기함은 애매한 것으로 새로 등록 안 함.
                # 한 끝 후보('end')는 등록 위치 확인에만.
                # 11/22 리드: 기억·맵 이름이 기하보다 앞서지 않게 - 이번 실행에서 다시 본 (verified) 등록만 애매를 가른다
                # (Webots 20261122_132345: 지난 실행의 'table2' 기억 자리에서 식기함 모서리 a 0.264+, b 0.575+ (둘 다 잘린 변) 를 식탁으로 등록)
                near = self.reg_near(o['kind'], o['center'])
                if near is not None and near[1] <= am and self.reg[near[0]].get('verified'):
                    pass
                elif o['how'] == 'end':
                    continue
                elif o['kind'] == 'table':
                    h = self.reg.get('holder')
                    if h is None or not h.get('verified') or np.linalg.norm(o['center'] - np.asarray(h['center'])) < ex:
                        continue
                    # 식기함에서 멀다는 것만으로 식탁이라 하지 않음 (11/22 리드 '비슷한 물체': 두 변이 다 잘린 모서리 0.19+·0.57+ 인 60x60 상자를
                    # 식탁으로 등록하고 1번 번호까지 가져감) -> 두 치수가 다 잡혀야 받음 (리드): 모서리의 두 변이 다 두 끝까지 보이고 61·65 쌍과 맞음.
                    # 한 변만으로는 안 됨 (60x60 상자의 한 변 0.60 은 식탁 짧은 변 61 과 tol 안)
                    tsz = [float(v) for v in self.spec['table']['size']]
                    ttol = float(self.spec['table'].get('tol_m', 0.03))
                    sd_ = o.get('sides') or {}
                    ea, eb = sd_.get('a'), sd_.get('b')
                    both = all(isinstance(v, (list, tuple)) and len(v) == 2 and v[1] for v in (ea, eb))
                    if not both or not ((abs(float(ea[0]) - tsz[0]) <= ttol and abs(float(eb[0]) - tsz[1]) <= ttol)
                                        or (abs(float(ea[0]) - tsz[1]) <= ttol and abs(float(eb[0]) - tsz[0]) <= ttol)):
                        continue
                else:
                    continue           # 식기함은 애매한 윤곽으로는 새로 등록하지 않음 (짧은 변 40, 모서리, 다리 무늬로만)
            res.setdefault(o['kind'], []).append(o)
        seen, fixes = set(), []
        need_depth = []
        mm, md = float(G.get('match_m', 0.06)), math.radians(float(G.get('match_deg', 6)))
        for kind in sorted(res, key=lambda k_: k_ != 'holder'):      # 식기함 먼저 (몇 번 식탁인지는 식기함 기준)
            L = res[kind]
            sym = sym_of(kind)
            left = list(L)
            popped = None          # 다시 등록하려고 지운 등록 (key, 값, 그때 등록 id 들). 새로 등록이 안 됐으면 되돌린다 (아래 restore)
            while left:            # 겹치는 무리를 큰 것부터 (식탁은 여러 개일 수 있음)
                if popped is not None:
                    self._restore_popped(popped, kind)
                    popped = None
                best = None
                for o in left:
                    grp = [q for q in left if np.linalg.norm(q['center'] - o['center']) < mm and q.get('merged') == o.get('merged')
                           and abs(yaw_near(q['yaw'], o['yaw'], sym if not o.get('merged') else math.pi) - o['yaw']) < md]
                    if best is None or len(grp) > len(best):
                        best = grp
                left = [q for q in left if not any(q is b_ for b_ in best)]
                if len(best) < int(G.get('confirm_scans', 3)):
                    if not quiet and len(best) >= 2:
                        self.log('  %s 후보 %d 장 (등록에는 %d 장 연속 필요)' % (gd.NAME[kind], len(best), int(G.get('confirm_scans', 3))))
                    break
                c = np.median([q['center'] for q in best], axis=0)
                y0 = best[0]['yaw']
                y = float(np.median([yaw_near(q['yaw'], y0, sym) for q in best]))
                lg = [q for q in best if q['how'] == 'legs']
                dims = (lg[0] if lg else best[0])['dims']      # 다리로 잰 크기가 있으면 그것 (직선 윤곽 후보는 알던 크기 그대로)
                hows = sorted({q['how'] for q in best})
                near = self.reg_near(kind, c)
                if near is not None and kind == 'table' and bool(best[0].get('merged')) != bool(self.reg[near[0]].get('merged')):
                    near = None        # 붙은 식탁(큰 직사각형)을 봤는데 등록은 식탁 하나 (또는 반대): 고치기가 아니라 새로 등록 (합치기·나누기)
                if near is not None:
                    key, d = near
                    r = self.reg[key]
                    dy = yaw_near(y, r['yaw'], sym) - r['yaw']
                    if d <= float(G.get('max_fix_m', 0.5)) and abs(math.degrees(dy)) <= float(G.get('max_fix_deg', 15)):
                        # 물체 = 등록 위치 (물체는 안 움직이고 odom 이 틀린다) -> 아래에서 보인 물체 전부로 LIMO 자세(anchor)를 한 번에 고친다
                        seen.add(kind)
                        fixes.append((key, c, r['yaw'] + dy, r, d, dy, hows, len(best)))
                        continue
                    if self.unc_explains(kind, key, c, r['yaw'] + dy, hows):
                        # 0.5 m·15° 를 넘어도 지금 자세 불확실성 (회전할수록 커짐) 으로 설명되고 그 종류 등록이 그것 하나뿐이면 같은 가구 -> 자세를 고친다.
                        # 가짜 세상 11/22 밤: 식기함·식탁을 오가며 경유점으로 390° 쯤 돌면 odom 회전 +5 % 로 방향이 19° 틀려, 식탁이 등록 위치에서
                        # 0.70 m·19° 로 보여 '다시 등록' -> 자리가 0.55 m 옮겨져 출발점에서 옆면을 못 보고 중단 (불확실성 3 시그마는 58°)
                        self.log('  %s 등록 위치와 %.2f m, %+.0f° 다름 - 자세 불확실성 (%.0f cm, %.0f°) 안이고 그 종류는 하나뿐 -> 같은 가구로 보고 LIMO 자세 고침' % (
                            gd.NAME[kind], d, math.degrees(dy), 100 * self.unc[0], math.degrees(self.unc[1])))
                        seen.add(kind)
                        fixes.append((key, c, r['yaw'] + dy, r, d, dy, hows, len(best)))
                        continue
                    if d <= float(G.get('max_fix_m', 0.5)):
                        continue       # 가까운데 방향만 크게 다름 = 멀리서 본 방향 잡음 -> 이번 것은 버림 (등록 위치 그대로)
                    if kind == 'holder' and r.get('confirmed'):
                        # 시연 중 가구는 안 움직인다: 이번 실행에서 확인한 식기함과 다른 곳의 '식기함' 은 잘못 본 것 (11/19 가짜 세상:
                        # 2번 식탁 옆면 일부 0.38 m 를 식기함 짧은 변으로 보고 식기함을 2.7 m 옮겨 2번 식탁에 놓음) -> 버림
                        if not quiet:
                            self.log('  식기함 같은 윤곽이 등록 위치에서 %.2f m 떨어진 곳에 보임 -> 잘못 본 것으로 버림' % d)
                        continue
                    if kind == 'holder' and d >= float(G.get('reregister_max_m', 0.3)):
                        # 11/23 실물 16:06: 옆면 주차 중 1.71 m 떨어진 비슷한 물체 (3 장) 로 확인한 식기함을 다시 등록해 등록이 비어 죽음.
                        # 가까이 (< reregister_max_m) 가 아니면 등록한 식기함이 지금 자리에서 보여야 하는데 안 보일 때만 (없어진 것) 바꾼다
                        sb_, why_sb = self.should_be_seen(r)
                        if not sb_:
                            if not quiet:
                                self.log('  식기함 후보가 등록 위치에서 %.2f m 떨어짐 (%.2f, %.2f) - 등록한 식기함이 여기서 안 보여야 할 이유가 없다고 확인 못 함 (없어진 게 아님) '
                                         '-> 비슷한 물체로 보고 등록 그대로 (버림)' % (d, c[0], c[1]))
                            self.event('reg_reject_far', furn=kind, center=[float(c[0]), float(c[1])], old=[float(r['center'][0]), float(r['center'][1])], d=round(float(d), 3))
                            continue
                    if kind == 'holder' or d < 1.0:
                        self.log('  %s 등록 위치와 %.2f m, %+.0f° 다름 -> 다시 등록' % (gd.NAME[kind], d, math.degrees(dy)))
                        self._carry_uid = self.reg[key].get('uid')     # 같은 식탁을 다시 등록: id·번호 유지
                        popped = (key, self.reg.pop(key, None), {id(v) for v in self.reg.values()})
                strict_new = not all(q.get('amb') for q in best)     # 짧은 변 40 / 61·65 쌍 / 다리처럼 종류를 가르는 기하로 본 것
                if kind == 'holder':
                    near_t = [k_ for k_, v in self.reg.items() if v.get('kind') == 'table' and np.linalg.norm(c - np.asarray(v['center'])) < 0.8]
                    wrong = [k_ for k_ in near_t if self.reg[k_].get('amb_reg') and strict_new]
                    if wrong:
                        # 애매(긴 변만)로 식탁이라 붙인 것을 식기함을 가르는 기하가 뒤집음 -> 식탁 등록을 지우고 식기함으로 (리드 11/22: 다시 이름 붙이기)
                        for k_ in wrong:
                            self.log('  %s 는 애매한 윤곽으로 붙인 식탁이었는데 식기함 기하 (%s) 가 보임 -> 식탁 등록 지우고 식기함으로' % (k_, '/'.join(hows)))
                            self.event('relabel', obj=k_, to='holder', hows=hows)
                            self.reg.pop(k_, None)
                        near_t = [k_ for k_ in near_t if k_ not in wrong]
                    if near_t:
                        continue       # 등록한 식탁 자리의 '식기함' 윤곽 = 식탁 일부를 잘못 본 것
                if hows == ['end'] and not any(q.get('why') == 'zone' for q in best):
                    continue           # 한 끝 후보만으로는 새로 등록하지 않음 (고정 배치 구역으로 가른 것은 받음, zone_pick)
                if kind == 'table' and 'holder' not in self.reg:
                    self.pend.append((np.asarray(c, float), time.time(), []))
                    if not quiet:
                        self.log('  식탁 윤곽 보임 (%.2f, %.2f) - 식기함을 먼저 등록해야 몇 번 식탁인지 정함' % (c[0], c[1]))
                    continue
                if kind in ('holder', 'table') and not any(q['how'] == 'legs' for q in best):
                    sol = self.solid_under(c, y, dims)
                    if sol is None and (self.c.get('geom') or {}).get('depth_required', True) and not getattr(self.io, 'no_depth', False):
                        # 11/24 리드: 깊이 카메라도 써야 함. 깊이로 '아래가 비었다 (다리)' 를 확인한 것만 등록 (못 봤으면 그쪽으로 돌아 다시 봄)
                        if self.live and not getattr(self, '_depth_turning', False):
                            need_depth.append((kind, np.asarray(c, float)))
                        if not quiet:
                            self.log('  %s 후보 (%.2f, %.2f): 깊이 카메라로 아래를 아직 못 봄 -> 그쪽을 보고 다시' % (gd.NAME[kind], c[0], c[1]))
                        continue
                    if sol:
                        # 라이다 윤곽은 맞지만 아래가 꽉 찬 상자 (다리 사이로 뒤가 안 보임) -> 가구 아님 (리드 11/22 '비슷한 물체')
                        if not quiet:
                            self.log('  %s 크기 윤곽 (%.2f, %.2f) 이지만 깊이로 보니 아래가 꽉 막힘 (막힌 방향 %.0f %%) -> 가구 아님' % (
                                gd.NAME[kind], c[0], c[1], 100 * getattr(self, '_solid_last', 0)))
                        self.event('solid_reject', furn=kind, center=[float(c[0]), float(c[1])], frac=getattr(self, '_solid_last', None))
                        self.solid_rej.append(np.asarray(c, float))
                        continue
                if not any(q['how'] == 'legs' for q in best):
                    sd_now = [float(v[0]) for q in best for k_, v in (q.get('sides') or {}).items()
                              if k_ in ('a', 'b') and isinstance(v, (list, tuple)) and len(v) == 2 and v[1]]
                    dec, veto, L_ = self.side_evidence(kind, c, y, dims, sd_now)
                    if veto or not dec:
                        if not quiet:
                            self.log('  %s 후보 (%.2f, %.2f) 등록 안 함: 잰 변 %s (%s)' % (gd.NAME[kind], c[0], c[1], sorted(set(round(x, 2) for x in L_)) or '없음',
                                                                     '크기가 안 맞음' if veto else '%s 변을 아직 못 잼' % ('40 cm' if kind == 'holder' else '65·61 cm 두')))
                        continue
                robot = best[0]['robot']
                ent = {'kind': kind, 'center': [round(float(c[0]), 4), round(float(c[1]), 4)], 'yaw': round(y, 5), 'dims': dims,
                       'n': len(best), 'how': hows, 'seen_from': [round(robot[0], 3), round(robot[1], 3)], 'verified': True,
                       'at': datetime.now().isoformat(timespec='seconds'), 'amb_reg': not strict_new}
                if best[0].get('merged'):
                    ent['merged'] = True
                elif kind == 'table' and any(v.get('merged') and seg_hits_rect(c, c + np.array([1e-6, 0.0]), np.asarray(v['center'], float), v['yaw'], v['dims'], 0.05)
                                             for v in self.reg.values()):
                    continue           # 합쳐진 식탁의 반쪽을 식탁 하나로 본 것
                if kind == 'holder':        # LIMO 가 볼 방향 = 등록할 때 LIMO 에서 멀어지는 긴 변 방향 (한 번 정하면 안 바꿈)
                    old = self.reg.get('holder')
                    f = old['face'] if old else (y if math.cos(y) * (c[0] - robot[0]) + math.sin(y) * (c[1] - robot[1]) > 0 else y + math.pi)
                    ent['face'] = round(float(yaw_near(f, f, 2 * math.pi)), 5)
                    self.reg['holder'] = ent
                    key = 'holder'
                else:
                    key = self.add_table(ent)
                    h = self.reg.get('holder')
                    if h and not h.get('confirmed') and np.linalg.norm(np.asarray(h['center']) - c) < 0.8:
                        # 식기함으로 등록한 것이 사실 식탁 일부였다 (가까이서 식탁으로 확정됨) -> 식기함 등록을 지우고 다시 찾는다
                        self.log('  식기함 등록 위치가 식탁 (%s) 자리 -> 식기함 등록 지움' % key)
                        self.reg.pop('holder')
                        for k_ in [k_ for k_ in self.poses if (self.c.get('edge_geom') or {}).get(k_, {}).get('kind') == 'holder']:
                            self.poses.pop(k_, None)
                seen.add(kind)
                self.prior_mem[key] = [float(c[0]), float(c[1])]       # 정확히 본 자리 (다음 번에는 곧게 그리로)
                self.log('== %s 등록 (%s): 가운데 (%.2f, %.2f), 긴 변 %+.0f°, 크기 %s, %d 장 일치 (%s), 변 %s' % (
                    gd.NAME[kind], key, c[0], c[1], math.degrees(y), dims, len(best), '/'.join(hows), best[0]['sides']))
                if any(q.get('check') for q in best):
                    ms = [q['meas'] for q in best if q.get('meas')]
                    self.log('  !! %s 다리 간격 %s 이 알던 값 %s 과 3 cm 넘게 다름 -> 가장 가까운 종류로 등록, 확인 필요' % (
                        gd.NAME[kind], np.round(np.median(ms, axis=0), 3).tolist() if ms else '?', self.spec[kind].get('legs')))
                    (self.reg.get(key) or {})['check'] = True
                    self.event('legs_check', obj=key, furn=kind, meas=np.median(ms, axis=0).tolist() if ms else None,
                               known=self.spec[kind].get('legs'))
                self.event('geo_register', obj=key, **{k: v for k, v in ent.items() if k not in ('verified', 'kind')})
                self.geo_save()
                self.geo_apply()
                self.pub_scene()
            if popped is not None:        # while 을 break 로 나왔을 때
                self._restore_popped(popped, kind)
        if len(fixes) >= 2:
            fixes = self.drop_moved(fixes)          # 옮겨진 가구는 LIMO 자세 고치기에서 빼고 등록 위치를 고친다 (맵 갱신)
        if len(fixes) == 1:
            # 가구 하나만 보임: 고칠 양이 지금 자세 불확실성으로 설명 안 되면 LIMO 가 아니라 그 가구가 옮겨진 것 -> 등록(맵)을 고침.
            # 이미 다른 가구로 자세를 확인했는데 혼자 보인 것이 아직 확인 안 한 맵 위치면: 그것으로 LIMO 를 고치지 않고 (옮겨졌을 수 있음)
            # 가까우면 확인만, 멀면 옮겨진 것으로 본다.
            key, c, yo, r, d, dy, hows, nb = fixes[0]
            C1 = compose((r['center'][0], r['center'][1], r['yaw']), inv((c[0], c[1], yo)))
            P = self.pose()
            ok_, dp, dyw = self.unc_gate(P, compose(C1, P))
            other_ok = any(v.get('verified') for k_, v in self.reg.items() if k_ != key)
            if not r.get('verified') and other_ok:
                if dp <= max(0.06, 2.0 * self.unc[0]) and dyw <= max(math.radians(4.0), 2.0 * self.unc[1]):
                    r['verified'] = True
                    self.log('  %s 맵 위치에서 확인 (%.1f cm, %+.1f°, LIMO 자세는 안 고침)' % (self.label(key), 100 * dp, math.degrees(dyw)))
                    fixes = []
                elif set(hows) - {'end'}:
                    ok_ = False
            if fixes and not ok_ and set(hows) - {'end'}:
                old = list(r['center'])
                r['center'] = [round(float(c[0]), 4), round(float(c[1]), 4)]
                r['yaw'] = round(float(yo), 5)
                r['verified'] = True
                self.log('  %s 가 옮겨짐 (혼자 보임, LIMO 자세로 설명하려면 %.0f cm·%.0f° 인데 불확실성 %.0f cm·%.0f°): 등록 (%.2f, %.2f) -> (%.2f, %.2f), 번호·id 그대로' % (
                    self.label(key), 100 * dp, math.degrees(dyw), 100 * self.unc[0], math.degrees(self.unc[1]), old[0], old[1], r['center'][0], r['center'][1]))
                self.event('moved', obj=key, old=old, new=r['center'], by='unc')
                self.geo_save(force=True)
                self.geo_apply(quiet=True)
                fixes = []
        if fixes:
            if len(fixes) >= 2:      # 두 물체: 가운데 두 점으로 강체 맞추기 (방향은 두 점을 잇는 선 -> 한 물체 변 방향보다 튼튼)
                q = np.array([f[1] for f in fixes])
                pp = np.array([f[3]['center'] for f in fixes], float)
                t, th, _ = la.fit_rigid(q, pp)
                C = (float(t[0]), float(t[1]), float(th))
            else:
                kind, c, yo, r, d, dy, hows, nb = fixes[0]
                C = compose((r['center'][0], r['center'][1], r['yaw']), inv((c[0], c[1], yo)))
            self.anchor = compose(C, self.anchor)
            self.unc_set(0.02, 1.0)                 # 여러 장으로 가구에 맞춤
            newly = False
            for kind, c, yo, r, d, dy, hows, nb in fixes:
                if not r.get('verified'):
                    self.log('  %s 지난 위치에서 확인 (%.1f cm, %+.1f°)' % (self.label(kind), 100 * d, math.degrees(dy)))
                    newly = True
                r['verified'] = True
            if newly:
                self.geo_apply(quiet=True)
                if not quiet or d > 0.05:
                    self.log('  %s 보임 (%s, %d 장): 등록 위치와 %.1f cm, %+.1f° -> LIMO 자세 고침' % (self.label(kind), '/'.join(hows), nb, 100 * d, math.degrees(dy)))
                self.event('geo_fix', obj=kind, fix_cm=round(100 * d, 1), fix_deg=round(math.degrees(dy), 2), n=nb, how=hows)
        if need_depth and self.live and not getattr(self, '_depth_turning', False):
            # 깊이 카메라 시야 (앞 ±33°) 로 그 후보를 보게 돌아서 다시 본다 (한 번만, 다시 부르지 않게 표시)
            kd, cd = need_depth[0]
            pq = self.pose()
            self._depth_turning = True
            try:
                if self.blocked(0.0, 0.3) is None:
                    self._guarded(self.rotate_to, math.atan2(cd[1] - pq[1], cd[0] - pq[0]), None)
                time.sleep(0.4)
                seen |= self.geo_look(n=max(4, n // 2), quiet=quiet)
            except Abort as e:
                if '막힘' not in str(e):
                    raise
            finally:
                self._depth_turning = False
        # 11/24 리드: 등록한 식기함·식탁도 옆에서 잰 변 길이가 그 종류와 안 맞으면 (예: 식기함인데 60x60) 등록을 지우고 다시 찾는다
        for k_ in [k_ for k_, v in self.reg.items() if v.get('verified') and v.get('kind') in ('holder', 'table') and not v.get('merged')]:
            v = self.reg[k_]
            dec, veto, L_ = self.side_evidence(v['kind'], v['center'], v['yaw'], v['dims'])
            if veto:
                self.log('!! %s 등록 (%.2f, %.2f) 에서 잰 변 %s 이 %s 크기와 안 맞음 -> 등록 지우고 다시 찾음' % (
                    self.label(k_), v['center'][0], v['center'][1], sorted(set(round(x, 2) for x in L_)), gd.NAME[v['kind']]))
                self.event('unregister', obj=k_, center=[float(v['center'][0]), float(v['center'][1])], sides=[round(x, 3) for x in L_])
                self.reg.pop(k_)
                seen.discard(v['kind'])
        if not self.pose_known:
            self.try_map_relocalize()
        self.learn_geom()
        return seen

    def lock_seats(self, key):
        """그 식탁에 처음 주차했을 때의 자리 1 변 (바깥 방향, 세상 각) 을 등록에 적어 고정 (seat1_index). 다시 등록하면 (옮겨진 식탁) 새로 정함."""
        t = self.reg.get(key)
        h = self.reg.get('holder')
        if not t or t.get('seat1_n') is not None or not h:
            return
        n1 = seat_sides(t, np.asarray(h['center'], float))[1][1]
        t['seat1_n'] = round(float(math.atan2(n1[1], n1[0])), 5)
        self.log('  %s 자리 1 변 고정 (바깥 방향 %+.0f°)' % (self.label(key), math.degrees(t['seat1_n'])))

    def unc_explains(self, kind, key, c, yo, hows):
        """등록 key 를 c, yo 에서 본 것이 LIMO 자세 불확실성으로 설명되나 (3 시그마) + 같은 종류 다른 등록이 헷갈릴 만큼 가깝지 않나.
        한 끝 후보만이면 안 씀 (길이 방향 위치가 불확실)."""
        if not (set(hows) - {'end'}):
            return False
        r = self.reg[key]
        C = compose((r['center'][0], r['center'][1], r['yaw']), inv((c[0], c[1], yo)))
        P = self.pose()
        ok, dp, dyw = self.unc_gate(P, compose(C, P))
        if not ok:
            return False
        d = float(np.linalg.norm(np.asarray(c) - np.asarray(r['center'])))
        for k2, v in self.reg.items():
            if k2 != key and v.get('kind') == kind and float(np.linalg.norm(np.asarray(c) - np.asarray(v['center']))) < d + 0.5:
                return False                 # 같은 종류 둘 (식탁 두 개) 중 어느 것인지 헷갈림 -> 예전 규칙 (다시 등록)
        return True

    def drop_moved(self, fixes, tol=0.08):
        """여러 가구가 보일 때 서로의 거리가 등록(맵)과 다른 것 = 옮겨진 가구. 하나씩 빼 보며 나머지가 tol 안으로 맞으면 뺀 것이 옮겨진 것.
        둘뿐이면 식기함을 기준으로 본다 (리드가 주로 식탁을 옮김). 옮겨진 가구는 지금 본 위치로 등록을 고친다 (번호·id 그대로)."""
        def resid(F):
            q = np.array([f[1] for f in F])
            pp = np.array([f[3]['center'] for f in F], float)
            t, th, R = la.fit_rigid(q, pp)
            return np.linalg.norm((q @ R.T + t) - pp, axis=1), (t, th, R)
        res, _ = resid(fixes)
        if float(res.max()) <= tol:
            return fixes
        moved = None
        if len(fixes) >= 3:
            for i in range(len(fixes)):
                rest = fixes[:i] + fixes[i + 1:]
                r2, _ = resid(rest)
                if float(r2.max()) <= tol / 2:
                    moved = i
                    break
        else:
            hi = [i for i, f in enumerate(fixes) if f[0] == 'holder']
            moved = (1 - hi[0]) if hi else None
        if moved is None:
            self.log('  보인 가구끼리의 거리가 등록과 달라 (%.0f cm) 어느 것이 옮겨졌는지 모름 -> 이번에는 자세 안 고침' % (100 * float(res.max())))
            return []
        key, c, yo, r, d, dy, hows, nb = fixes[moved]
        rest = fixes[:moved] + fixes[moved + 1:]
        if len(rest) >= 2:
            _, (t, th, R) = resid(rest)
            C = (float(t[0]), float(t[1]), float(th))
        else:
            k2, c2, yo2, r2_, d2, dy2, h2, n2 = rest[0]
            C = compose((r2_['center'][0], r2_['center'][1], r2_['yaw']), inv((c2[0], c2[1], yo2)))
        w = compose(C, (c[0], c[1], yo))                  # 고친 틀에서 본 옮겨진 가구 위치
        old = list(r['center'])
        r['center'] = [round(float(w[0]), 4), round(float(w[1]), 4)]
        r['yaw'] = round(float(w[2]), 5)
        r.pop('used', None) if False else None
        self.log('  %s 가 옮겨짐: 등록 (%.2f, %.2f) -> (%.2f, %.2f), 번호·id 그대로 (맵 갱신)' % (self.label(key), old[0], old[1], r['center'][0], r['center'][1]))
        self.event('moved', obj=key, old=old, new=r['center'])
        self.geo_save(force=True)
        self.geo_apply(quiet=True)
        return rest

    def check_merge(self, dets):
        """붙은 식탁 알아보기 (맵과 맞대 보기): 확인한 식탁 하나마다 '네 변 중 한쪽에 65x61 하나가 더 붙은' 가정 4 개를 만들어,
        이번 스캔들에서 늘어난 부분의 바깥 윤곽 위 점이 충분하고 (긴 변 일부만 보여도 됨) 그 안에는 점도 지나가는 빔도 없으면 표를 준다.
        여러 look 에 걸쳐 스캔 8 장 넘게 같은 가정이면 합쳐진 식탁으로 등록 (번호는 add_table 이 맵 번호로)."""
        if not dets:
            return
        tabs = [(k, v) for k, v in self.reg.items() if v.get('kind') == 'table' and not v.get('merged') and v.get('verified')]
        if not tabs:
            return
        dims1 = [float(x) for x in self.spec['table']['size']]
        for key, t in tabs:
            c = np.asarray(t['center'], float)
            u = np.array([math.cos(t['yaw']), math.sin(t['yaw'])])
            v = np.array([-u[1], u[0]])
            for k4, (d, L) in enumerate(((u, dims1[0]), (-u, dims1[0]), (v, dims1[1]), (-v, dims1[1]))):
                add_c = c + d * L
                along_u = abs(float(d @ u)) > 0.5
                big = (2 * dims1[0], dims1[1]) if along_u else (dims1[0], 2 * dims1[1])
                big_c = c + d * L / 2
                hx, hy = dims1[0] / 2, dims1[1] / 2
                on, inside, thru, nsc = 0, 0, 0, 0
                for p, det in dets:
                    F = det['features']
                    P = F['P'][np.isfinite(F['r'])]
                    if not len(P):
                        continue
                    W = np.array([compose(p, (q[0], q[1], 0.0))[:2] for q in P]).reshape(-1, 2)
                    nsc += 1
                    lx, ly = (W - add_c) @ u, (W - add_c) @ v
                    near_out = (np.abs(lx) <= hx + 0.03) & (np.abs(ly) <= hy + 0.03) & ((np.abs(np.abs(lx) - hx) < 0.03) | (np.abs(np.abs(ly) - hy) < 0.03))
                    shared = np.abs((W - (c + d * L / 2)) @ d) < 0.04          # 두 판이 맞닿은 선
                    on += int(np.sum(near_out & ~shared))
                    inside += int(np.sum((np.abs(lx) < hx - 0.05) & (np.abs(ly) < hy - 0.05)))
                    rel = compose(inv(p), (add_c[0], add_c[1], t['yaw']))
                    thru += gd.rays_through(F, rel[:2], rel[2], (hx, hy))
                hk = '%s:%d' % (t.get('uid') or key, k4)
                if nsc and on >= 6 * nsc and inside <= 1 and thru <= 2:
                    self.merge_votes[hk] = self.merge_votes.get(hk, 0) + nsc
                else:
                    self.merge_votes[hk] = 0
                if self.merge_votes[hk] >= 8:
                    self.merge_votes = {}
                    yaw = t['yaw'] if along_u else la.wrap(t['yaw'] + math.pi / 2)
                    ent = {'kind': 'table', 'center': [round(float(big_c[0]), 4), round(float(big_c[1]), 4)], 'yaw': round(float(yaw), 5),
                           'dims': [round(max(big), 3), round(min(big), 3)], 'merged': True, 'verified': True, 'n': nsc,
                           'how': ['map-merge'], 'at': datetime.now().isoformat(timespec='seconds')}
                    self.log('== %s 옆에 식탁이 하나 더 붙어 있음 (늘어난 윤곽 점 %d, 안쪽 점 %d, 지나간 빔 %d) -> 합쳐진 식탁 %.2f x %.2f' % (
                        self.label(key), on, inside, thru, ent['dims'][0], ent['dims'][1]))
                    self.add_table(ent)
                    self.geo_save(force=True)
                    self.geo_apply()
                    self.pub_scene()
                    return

    def merge_evidence(self, t, d, L, dims1):
        """지역 지도로 '식탁 t 의 d 쪽 변에 65x61 하나가 더 붙음' 가정의 증거: 늘어난 판 바깥 세 변 위 칸 중 찍힌(막힌) 칸 비율 (변마다),
        늘어난 판 안쪽 칸 중 빔이 지나가 비어 있음을 본 칸 비율. 지도는 실행 내내 쌓이므로 한 장씩 보는 것보다 검은 면을 여러 각도에서 모은다."""
        g = self.grid
        c = np.asarray(t['center'], float)
        u = np.array([math.cos(t['yaw']), math.sin(t['yaw'])])
        v = np.array([-u[1], u[0]])
        add_c = c + d * L
        e1 = d                                   # 바깥 방향
        e2 = np.array([-d[1], d[0]])             # 그 변을 따라
        along_u = abs(float(d @ u)) > 0.5
        hx = (dims1[0] if along_u else dims1[1]) / 2       # 바깥 방향 반 길이
        hy = (dims1[1] if along_u else dims1[0]) / 2
        occ = g.v >= 3
        n = g.n

        def hit(q):
            ij = np.floor((q - g.o) / g.res).astype(int)
            i0, j0 = ij
            if not (1 <= i0 < n - 1 and 1 <= j0 < n - 1):
                return False
            return bool(occ[i0 - 1:i0 + 2, j0 - 1:j0 + 2].any())
        cov = []
        for a, b in ((add_c + e1 * hx - e2 * hy, add_c + e1 * hx + e2 * hy),          # 바깥 끝 변
                     (add_c - e1 * hx + e2 * hy, add_c + e1 * hx + e2 * hy),          # 옆 변 둘 (맞닿은 선 쪽 8 cm 는 뺌)
                     (add_c - e1 * hx - e2 * hy, add_c + e1 * hx - e2 * hy)):
            ts = np.linspace(0.0, 1.0, 25)
            pts = [a + (b - a) * t_ for t_ in ts]
            pts = [q for q in pts if float((q - (c + d * L / 2)) @ d) > 0.08]
            cov.append(sum(hit(q) for q in pts) / max(1, len(pts)))
        ins, free = 0, 0
        for x in np.linspace(-hx + 0.08, hx - 0.08, 7):
            for y in np.linspace(-hy + 0.08, hy - 0.08, 7):
                q = add_c + e1 * x + e2 * y
                ij = np.floor((q - g.o) / g.res).astype(int)
                if 0 <= ij[0] < n and 0 <= ij[1] < n:
                    ins += 1
                    free += int(g.seen[ij[0], ij[1]] and not occ[ij[0], ij[1]])
        return cov, free / max(1, ins)

    def check_merge_grid(self, quiet=False):
        """지도로 붙은 식탁 알아보기: 확인한 식탁(또는 맵 식탁) 둘레 네 가정 중 바깥 세 변 가운데 두 변 넘게 30 % 넘게 찍혔고
        안쪽을 빔이 지나간 적이 거의 없으면 (판이 가려 안쪽은 안 보임) 합쳐진 식탁으로 등록. 의자 다리 4 개로는 변을 30 % 못 채운다."""
        if self.grid is None:
            return False
        dims1 = [float(x) for x in self.spec['table']['size']]
        for key, t in [(k, v) for k, v in self.reg.items() if v.get('kind') == 'table' and not v.get('merged')]:
            u = np.array([math.cos(t['yaw']), math.sin(t['yaw'])])
            v = np.array([-u[1], u[0]])
            for d, L in ((u, dims1[0]), (-u, dims1[0]), (v, dims1[1]), (-v, dims1[1])):
                add_c = np.asarray(t['center'], float) + d * L
                along_u0 = abs(float(d @ u)) > 0.5
                add_dims = (dims1[0], dims1[1])
                clash = False
                for k_, o in self.reg.items():            # 늘어난 판 자리에 다른 등록 가구(확인한 것)가 걸치면 그 가정은 안 봄
                    if k_ == key or not (o.get('verified') or o.get('kind') == 'holder'):
                        continue
                    cs = rect_corners(o['center'], o['yaw'], o['dims'])
                    pts = [np.asarray(cs[i]) + (np.asarray(cs[(i + 1) % 4]) - np.asarray(cs[i])) * f_ for i in range(4) for f_ in np.linspace(0, 1, 6)]
                    if any(seg_hits_rect(q, q + np.array([1e-6, 0.0]), add_c, t['yaw'], add_dims, 0.05) for q in pts):
                        clash = True
                        break
                if clash:
                    continue
                cov, free = self.merge_evidence(t, d, L, dims1)
                if sum(c_ >= 0.3 for c_ in cov) >= 2 and float(np.mean(cov)) >= 0.3 and free <= 0.15:
                    along_u = abs(float(d @ u)) > 0.5
                    big = (2 * dims1[0], dims1[1]) if along_u else (dims1[0], 2 * dims1[1])
                    big_c = np.asarray(t['center'], float) + d * L / 2
                    yaw = t['yaw'] if along_u else la.wrap(t['yaw'] + math.pi / 2)
                    ent = {'kind': 'table', 'center': [round(float(big_c[0]), 4), round(float(big_c[1]), 4)], 'yaw': round(float(yaw), 5),
                           'dims': [round(max(big), 3), round(min(big), 3)], 'merged': True, 'verified': True, 'n': 0,
                           'how': ['grid-merge'], 'at': datetime.now().isoformat(timespec='seconds')}
                    self.log('== %s 옆에 식탁이 하나 더 붙어 있음 (지도: 바깥 변 찍힘 %s, 안쪽 빈 칸 %.0f %%) -> 합쳐진 식탁 %.2f x %.2f' % (
                        self.label(key), ['%.0f%%' % (100 * c_) for c_ in cov], 100 * free, ent['dims'][0], ent['dims'][1]))
                    self.add_table(ent)
                    self.geo_save(force=True)
                    self.geo_apply()
                    self.pub_scene()
                    return True
        return False

    def start_localize(self):
        """출발: 움직이기 전에 그 자리에서 보이는 가구로 위치부터 맞춘다 (리드 11/19 15:15: 손으로 옮긴 LIMO 가 지난 odom·맵을 믿고
        엉뚱한 곳으로 감). 그 자리에서 보고, 안 맞으면 제자리에서 45° 씩 돌며 본다 (돌 자리가 좁으면 그 자리에서만).
        맵 가구 두 개 이상이 맵과 맞으면 맵 틀로 LIMO 위치를 고친다. 아니면 '위치 모름': 맵 가구를 등록에서 빼 두고 (맵 좌표로 안 감)
        찾기로 등록한 가구가 두 개 넘게 맵과 맞을 때 맵 틀로 바꾼다. 반환 True = 위치 맞춤."""
        maps = {k: v for k, v in self.reg.items() if v.get('from_map')}
        if not maps:
            return True
        self.log('== 출발 자리 확인: 움직이기 전에 보이는 가구로 위치를 맞춤 (맵 가구 %d 개, 출발 자리 기록은 믿지 않음)' % len(maps))
        if len(maps) < 2:
            # 11/23 리드 실물 20:46: 맵에 식기함 하나뿐 -> 위치를 맞추려면 가구 두 개가 필요해서 늘 '위치 모름' -> 출발 자리 기록을 믿음.
            # LIMO 를 다른 곳에 놓으면 진짜 식기함이 '구역 밖' 으로 버려지고 4 분 헤맴. 맵에 식탁도 넣어야 함 (demo.sh 맵 저장)
            self.log('!! 맵 가구가 %d 개뿐 -> 출발 위치를 가구로 확인할 수 없음. LIMO 가 출발 자리 기록 (%s) 에 정확히 있어야 함. '
                     '맵에 식기함과 식탁을 둘 다 넣으면 어디서 출발해도 위치를 맞춤' % (len(maps), self.c['start']))
            self.event('map_too_small', n=len(maps))
            self.say('맵에 가구가 하나뿐이라 출발 위치를 확인할 수 없어요. 출발 자리에 놓았는지 확인해 주세요')
        for k in maps:
            self.reg.pop(k)                        # 애매한 윤곽 거르기가 맵 위치(틀릴 수 있음)를 기준으로 하지 않게
        obs, yaws = [], []
        p0 = self.pose()
        T, pairs, why = None, [], '본 가구 없음'
        one_look = len(maps) < 2      # 맵 가구가 하나뿐이면 두 개 맞출 수가 없다 -> 제자리 360° 둘러보기 안 함 (찾기에서 한 번만 돔, 11/19 19:27 69 s)
        cl = []
        # 11/23 리드 실물 20:46 (Webots SIM_START_ERR 로 재현): LIMO 를 기록과 다른 곳에 놓으면 구역 (출발 자리 기록 기준) 이 틀림 ->
        # 이 확인 중에 진짜 식기함을 '구역 밖' 으로 버리고 식탁 61 cm 변을 '구역 안 식기함' 으로 오판. 확인하는 동안은 구역을 안 씀 (맵과 맞추기로 가름)
        self._zone_off = True
        t_w = time.time()                          # 11/24: 막 켰을 때 스캔이 아직 안 와 '좁음' 으로 보고 둘러보기를 건너뜀 -> 스캔부터 기다림
        while self.live and self.io.scan_raw() is None and time.time() - t_w < 3.0:
            time.sleep(0.1)
        try:
            yaws.append(self.pose()[2])
            for _ in range(4):
                obs += self.geo_scan()
                time.sleep(0.15)
            cl = self.side_ok_clusters(cluster_obs(obs))
            T, pairs, why = match_map(cl, maps, self.pose())
            if T is None and self.live and not one_look:
                # 11/23 리드: 45° 씩 8 번 멈춰 보던 것 (20 s) 대신 한 바퀴 연속으로 돌며 매 장 보고, 맵과 맞는 순간 멈춤. 회전량은 odom 으로 잼
                w_ = float((self.c.get('search') or {}).get('spin_w', 0.6))
                if self.blocked(0.0, w_) is not None:
                    self.log('  주변이 좁아 제자리 둘러보기는 안 함 (그 자리에서 본 것만)')
                else:
                    o_ = self.io.odom_pose() or self.pose()
                    turned, last, t_s, t_m = 0.0, o_[2], time.time(), time.time()
                    try:
                        while turned < 2 * math.pi + math.radians(10) and time.time() - t_s < 25.0:
                            self.check_stop()
                            self.send(0.0, w_)
                            time.sleep(0.05)
                            obs += self.geo_scan()
                            o_ = self.io.odom_pose() or self.pose()
                            turned += abs(la.wrap(o_[2] - last))
                            last = o_[2]
                            if time.time() - t_m > 0.5:
                                t_m = time.time()
                                yaws.append(self.pose()[2])
                                cl = self.side_ok_clusters(cluster_obs(obs))
                                T, pairs, why = match_map(cl, maps, self.pose())
                                if T is not None:
                                    break
                    except Blocked as e:
                        self.log('  둘러보다 막힘: %s (본 것까지로 맞춤)' % e)
                    finally:
                        self.halt()
                    if T is None:
                        cl = self.side_ok_clusters(cluster_obs(obs))
                        T, pairs, why = match_map(cl, maps, self.pose())
                    self.log('  제자리 한 바퀴 연속 둘러보기: %.0f° %.1f s -> %s' % (math.degrees(turned), time.time() - t_s, '맵과 맞음' if T is not None else '못 맞춤'))
        except Abort as e:
            if '막힘' not in str(e) and '안 옴' not in str(e):
                raise
            self.log('  출발 확인 중단 (%s) -> 본 것까지로' % e)
        finally:
            self._zone_off = False
        pos = np.array(self.pose()[:2])
        if T is not None:
            self.anchor = compose(T, self.anchor)
            for k, v in maps.items():
                self.reg[k] = v
            for _, k in pairs:
                maps[k]['verified'] = True
                maps[k]['confirmed'] = True
            self.unc_set(0.03, 1.5)
            self.looked = (np.array(compose(T, (pos[0], pos[1], 0.0))[:2]), [la.wrap(y + T[2]) for y in yaws])
            self.pend = []                             # 지역 지도는 anchor 와 같이 옮겨짐 (예전: 여기서 빈 지도로 바꿈)
            pa = self.pose()
            self.log('  맵과 맞음 (%s: %s) -> LIMO 위치 (%.2f, %.2f, %+.0f°) (출발 자리 기록으로 믿던 자세와 %.2f m, %+.0f° 다름)' % (
                why, ', '.join(self.label(k) for _, k in pairs), pa[0], pa[1], math.degrees(pa[2]),
                float(np.linalg.norm(np.array(pa[:2]) - pos)), math.degrees(la.wrap(T[2]))))
            self.event('start_localize', ok=True, pairs=[k for _, k in pairs], T=list(T))
            self.geo_apply(quiet=True)
            self.pub_scene()
            return True
        self.pose_known = False
        self.map_hold = maps
        self.numbering = 'none'
        self.looked = (pos, yaws)
        self.log('  위치 모름 (%s, 본 가구 %d 개: %s) -> 맵 좌표로 가지 않음. 찾아서 등록한 가구가 두 개 넘게 맵과 맞으면 그때 맵 틀로' % (
            why, len(cl), ', '.join('%s %.2fx%.2f (%.2f, %.2f) %d 장' % (gd.NAME[c_['kind']], c_['dims'][0], c_['dims'][1], c_['center'][0], c_['center'][1], c_['n'])
                                     for c_ in cl[:6])))
        self.event('start_localize', ok=False, why=why, seen=len(cl))
        self.set_status(message='위치 모름: 보이는 가구가 맵과 안 맞음 (찾는 중)')
        return False

    def try_map_relocalize(self):
        """위치 모름일 때: 이번에 등록한(확인한) 가구가 두 개 넘게 맵과 맞으면 맵 틀로 바꾸고 맵의 번호·id 를 이어받는다."""
        if self.pose_known or not self.map_hold:
            return False
        cl = [{'kind': v['kind'], 'center': np.asarray(v['center'], float), 'yaw': float(v['yaw']), 'dims': list(v['dims']), 'n': 2, 'key': k}
              for k, v in self.reg.items() if v.get('verified') and v.get('kind') in ('holder', 'table')]
        if len(cl) < 2:
            return False
        T, pairs, why = match_map(cl, self.map_hold, self.pose())
        if T is None:
            return False
        ct, st_ = math.cos(T[2]), math.sin(T[2])

        def tf(c):
            return [T[0] + ct * c[0] - st_ * c[1], T[1] + st_ * c[0] + ct * c[1]]
        self.anchor = compose(T, self.anchor)
        if self.prior_T is not None:               # 고정 배치 틀 (출발 자세) 도 같이 맵 틀로
            self.prior_T = tuple(compose(T, self.prior_T))
        new = {}
        matched = {cl[n_]['key']: k for n_, k in pairs}
        for k, v in self.reg.items():
            v = dict(v)
            v['center'] = [round(x, 4) for x in tf(v['center'])]
            v['yaw'] = round(float(la.wrap(v['yaw'] + T[2])), 5)
            if 'face' in v:
                v['face'] = round(float(la.wrap(v['face'] + T[2])), 5)
            if v.get('low_half') is not None:
                v['low_half'] = tf(v['low_half'])
            if k in matched:
                mk = matched[k]
                m = self.map_hold[mk]
                v.update({kk: m[kk] for kk in ('uid', 'number', 'fixed_number', 'num_how', 'absorbed') if kk in m})
                v['from_map'] = True
                new[mk] = v
            else:
                kk = k
                while kk in new or kk in self.map_hold:
                    kk = kk + 'x'
                new[kk] = v
        for mk, m in self.map_hold.items():
            if mk not in new:
                new[mk] = m
        self.reg = new
        self.numbering = 'map'
        self.pose_known = True
        self.map_hold = None
        self.pend, self.visited, self.visited_vp = [], [], []     # 지역 지도는 anchor 와 같이 옮겨짐 (예전: 빈 지도로 바꿈)
        self.log('== 맵과 맞음 (%s): 찾은 가구로 맵 틀을 찾음 -> 맵 좌표·번호 사용 (%s)' % (
            why, ', '.join('%s=%s' % (self.label(k), self.reg[k].get('uid')) for k in matched.values())))
        self.event('map_relocalize', pairs=list(matched.values()), T=list(T))
        self.geo_apply(quiet=True)
        self.pub_scene()
        return True

    def should_be_seen(self, ent, rmax=2.5):
        """지금 자리에서 이 가구(맵 위치)가 라이다에 보여야 하나: 바라보는 면 중 하나가 rmax 안, 검은 면 반사 모델(+여유)로 보일
        입사각, 둘러본 방향(라이다 ±100°) 안, 지도에서 가리는 것 없음. 반환 (True/False, 설명)."""
        if not self.pose_known or self.grid is None:
            return False, ''
        p = self.pose()
        P = np.array(p[:2])
        yaws = [p[2]]
        if self.looked is not None and np.linalg.norm(P - self.looked[0]) < 0.15:
            yaws = list(self.looked[1]) + yaws
        cs = [np.asarray(q, float) for q in rect_corners(ent['center'], ent['yaw'], ent['dims'])]
        occ = self.grid.occupied()
        n = occ.shape[0]
        for k in range(4):
            a, b = cs[k], cs[(k + 1) % 4]
            mid, e = (a + b) / 2, b - a
            v = mid - P
            r = float(np.linalg.norm(v))
            if r > rmax or r < 0.2:
                continue
            nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
            out = mid - np.asarray(ent['center'], float)
            if float(nrm @ out) < 0:
                nrm = -nrm
            if float(nrm @ v) >= 0:
                continue                                # 이 면은 LIMO 반대쪽
            cosi = abs(float(nrm @ v)) / r
            if cosi < min(0.95, max(0.2, min(0.85, 0.45 * r)) + 0.1):
                continue
            bear = math.atan2(v[1], v[0])
            if not any(abs(la.wrap(bear - y)) < math.radians(100) for y in yaws):
                continue
            blocked = False
            for t in np.arange(0.25, max(0.25, r - 0.12), self.grid.res / 2):
                q = P + v / r * t
                c = np.floor((q - self.grid.o) / self.grid.res).astype(int)
                if 0 <= c[0] < n and 0 <= c[1] < n and occ[c[0], c[1]]:
                    blocked = True
                    break
            if not blocked:
                return True, '면 가운데까지 %.2f m, 입사각 %.0f°' % (r, math.degrees(math.acos(min(1.0, cosi))))
        return False, ''

    def verify_order_table(self, table_no):
        """정해진 맵에서 주문한 식탁이 맵 자리에 있는지 물건을 집기 전에 확인 (리드 11/19: 위치 변경·식탁 붙임 대처).
        안 보였으면 그 자리 줄 맞추는 곳까지 가서 보고, 거기에도 없으면 다른 식탁 옆에 붙었는지 지도로 본 뒤 찾는다.
        (예전: 쥔 채로 맵 자리에 가서야 없는 것을 알아 '쥔 채 주차 실패' 로 중단 - 11/19 붙임 + 2번 주문 시험 2/2)."""
        key = table_key(table_no)
        r = self.reg.get(key)
        if r is None or not r.get('from_map'):
            return
        self.geo_look(quiet=True)
        self.check_merge_grid()
        r = self.reg.get(key)
        if r is None or r.get('verified') or self.absorbed_by(table_no) is not None:
            return
        b = 'table%d_seat1' % table_no
        sp = self.poses.get(b)
        if sp is None:
            return
        look = float(self.st_look.get(b) or (self.c['geom'].get('look_m') or {}).get('table', 1.35))
        sb, why = self.should_be_seen(r)
        if sb:
            # 리드 11/19 15:15: 보여야 할 거리·각도에서 안 보이면 그 자리에서 바로 '없음' (맵 자리까지 가며 깊이 정지가 6 번 쌓였음)
            self.log('== %d번 식탁 맵 자리가 여기서 보여야 하는데 (%s) 안 보임 -> 맵 자리에 없음, 가지 않고 바로 찾기' % (table_no, why))
        else:
            self.log('== %d번 식탁이 맵 자리에 있는지 먼저 확인 (집기 전, 여기서는 멀거나 가려져 안 보임)' % table_no)
            G = self.c['geom']
            old_rp = G.get('replan_max', 6)
            G['replan_max'] = 2                      # 확인하러 가는 길: 막히면 두 번만 다른 길, 그다음은 찾기로 (막힘이 쌓이지 않게)
            try:
                self.geo_drive(compose(sp, (-look, 0.0, 0.0)), final_yaw=False)
                self._guarded(self.rotate_to, math.atan2(r['center'][1] - self.pose()[1], r['center'][0] - self.pose()[0]), None)
            except Abort as e:
                if not isinstance(e, NoPath) and '막힘' not in str(e):
                    raise
                self.log('  확인하는 곳으로 못 감: %s' % e)
            finally:
                G['replan_max'] = old_rp
            self.geo_look()
            self.check_merge_grid()
            r = self.reg.get(key)
            if r is None or r.get('verified') or self.absorbed_by(table_no) is not None:
                return
        self.log('  %d번 식탁이 맵 자리에 없음 -> 다른 식탁 옆을 지도로 보고, 없으면 찾기' % table_no)
        r['gone_checked'] = True
        for k_, o in list(self.reg.items()):         # 다른 식탁 옆에 붙었을 수 있음: 그 식탁 쪽을 봄
            if k_ != key and o.get('kind') == 'table' and not o.get('merged'):
                try:
                    self._guarded(self.rotate_to, math.atan2(o['center'][1] - self.pose()[1], o['center'][0] - self.pose()[0]), None)
                except Abort:
                    pass
                self.geo_look()
                if self.check_merge_grid() and self.absorbed_by(table_no) is not None:
                    return
        if self.absorbed_by(table_no) is None:
            self.geo_ensure('table', key)

    def absorbed_by(self, n):
        """n 번 식탁이 합쳐진 식탁에 흡수됐으면 그 합쳐진 식탁 번호, 아니면 None."""
        for v in self.reg.values():
            if v.get('merged') and int(n) in [int(x) for x in (v.get('absorbed') or [])]:
                return int(v.get('number') or 1)
        return None

    def label(self, key):
        return {'table': '1번 식탁', 'table2': '2번 식탁', 'table3': '3번 식탁'}.get(key, gd.NAME.get(key, key))

    def _restore_popped(self, popped, kind):
        """다시 등록하려고 지운 등록을 새 등록이 안 됐으면 (후보가 중간에 버려짐) 되돌린다. 11/23 실물: 지우고 새로 안 만들어 등록이 비어 주차가 죽음."""
        key, val, ids = popped
        if val is None or key in self.reg:
            return
        if any(id(v) not in ids and v.get('kind', 'table' if k.startswith('table') else k) == kind for k, v in self.reg.items()):
            return                       # 새로 등록됨
        self.reg[key] = val
        self.log('  다시 등록하려던 %s 가 새로 등록되지 않음 -> 예전 등록 되돌림 (%s)' % (gd.NAME[kind], key))
        self.event('reg_restore', obj=key)

    def reg_near(self, kind, c):
        """등록한 같은 종류 중 c 에 가장 가까운 것 (이름, 거리) 또는 None."""
        best = None
        for k, v in self.reg.items():
            if v.get('kind', 'table' if k.startswith('table') else k) != kind:
                continue
            d = float(np.linalg.norm(np.asarray(c, float) - np.asarray(v['center'], float)))
            if best is None or d < best[1]:
                best = (k, d)
        return best

    def add_table(self, ent):
        """새로 등록한 식탁에 고유 id (tA, tB, ...) 를 주고 번호를 다시 붙인다. 반환: 새 식탁 등록 이름 ('table' = 1번, 'table2' = 2번, 'tableX' = 번호 없음).
        합쳐진 식탁 (두 판이 붙음): 그 안에 가운데가 있던 식탁들을 지우고, 번호는 그중 작은 번호, 지운 번호는 absorbed 로 남긴다 (그 번호 주문은 거절)."""
        if ent.get('merged'):
            c = np.asarray(ent['center'], float)
            inner = [(k, v) for k, v in self.reg.items() if v.get('kind') == 'table' and not v.get('merged') and
                     seg_hits_rect(np.asarray(v['center'], float), np.asarray(v['center'], float) + np.array([1e-6, 0.0]), c, ent['yaw'], ent['dims'], 0.15)]
            if len(inner) <= 1:
                # 붙은 큰 판 = 식탁 두 개. 안에 있는 맵 식탁이 하나뿐이면, 이번에 아직 확인 못 한 다른 식탁 (맵 위치가 비었을 것) 이 붙으러 온 것
                others = [(k, v) for k, v in self.reg.items() if v.get('kind') == 'table' and not v.get('merged') and not v.get('verified')
                          and (k, v) not in inner]
                if len(others) == 1:
                    inner = inner + others
            nums = sorted(v.get('number') for k, v in inner if v.get('number'))
            if not nums:          # 맵 식탁이 이미 '안 보임' 으로 빠졌으면 이어받을 번호, 그것도 없으면 지금 없는 가장 작은 번호
                if getattr(self, '_carry_num', None):
                    nums = [self._carry_num]
                else:
                    have = {v.get('number') for v in self.reg.values() if v.get('kind') == 'table'}
                    nums = [next(n_ for n_ in range(1, 10) if n_ not in have)]
            for k, v in inner:
                self.reg.pop(k)
            if nums:
                ent['number'], ent['fixed_number'] = nums[0], True
                ent['absorbed'] = nums[1:]
                if inner:                    # 안에 등록 식탁이 없으면 (이동 중 처음 본 붙은 판 등) 작은 번호 쪽을 모름 -> low_half 없이 (11/19 20:27 goto 크래시)
                    low = min(inner, key=lambda kv: kv[1].get('number') or 99)[1]
                    ent['low_half'] = [round(float(x), 4) for x in low['center']]    # 작은 번호 식탁 쪽 (자리를 이쪽 반에)
            self.log('  식탁 두 개가 붙어 하나로 보임 -> 합쳐진 식탁 %.2f x %.2f (번호 %s, 없어진 번호 %s)' % (
                ent['dims'][0], ent['dims'][1], ent.get('number'), ent.get('absorbed')))
            self.event('merged_table', center=ent['center'], dims=ent['dims'], number=ent.get('number'), absorbed=ent.get('absorbed'))
        tabs = [v for k, v in self.reg.items() if v.get('kind', 'table' if k.startswith('table') else k) == 'table']
        used = {v.get('uid') for v in tabs}
        if not ent.get('uid') and getattr(self, '_carry_uid', None) and self._carry_uid not in used:
            ent['uid'] = self._carry_uid
            if getattr(self, '_carry_num', None):
                ent.update(number=self._carry_num, fixed_number=True, num_how='map')
        self._carry_uid, self._carry_num = None, None
        if not ent.get('uid'):
            ent['uid'] = next('t%s' % ch for ch in 'ABCDEFGH' if 't%s' % ch not in used)
        tabs.append(ent)
        self.renumber_tables(tabs)
        return next(k for k, v in self.reg.items() if v is ent)

    def renumber_tables(self, tabs=None):
        """식탁 번호 (리드 11/19): ① 앱 지정 {"table1": "tA", "table2": "tB"} ② 하나만 지정해도 받고 남은 번호는 자동
        ③ 자동 = LIMO 기준: 기준 자세(시작 자리 또는 {"auto": true} 받은 순간)에서 식탁 가운데까지 가까운 순서로 1번, 2번 (5 cm 안이면 LIMO 정면
        각도가 작은 쪽 먼저). 이미 자리에 놓기 시작한 식탁의 번호는 바꾸지 않는다 (다른 식탁에 놓게 되므로). 붙은 방식: app / auto / app+auto."""
        if tabs is None:
            tabs = [v for k, v in self.reg.items() if v.get('kind', 'table' if k.startswith('table') else k) == 'table']
        for k in [k for k in self.reg if k.startswith('table')]:
            self.reg.pop(k)
        num = {}
        how = set()
        for v in tabs:                                     # 이미 쓴 식탁·맵에서 온 번호·합쳐진 식탁 번호는 그대로
            if (v.get('used') or v.get('fixed_number')) and v.get('number') and v['number'] not in num.values():
                num[v['uid']] = v['number']
                how.add(v.get('num_how', 'auto'))
        for num_key, uid in sorted(self.assign.items()):   # 앱 지정
            m_ = re.match(r'table(\d+)$', num_key)
            if m_ and any(v.get('uid') == uid for v in tabs) and uid not in num and int(m_.group(1)) not in num.values():
                num[uid] = int(m_.group(1))
                how.add('app')
        ref = self.auto_ref or self.pose()
        rest = [v for v in tabs if v.get('uid') not in num]

        def key_(v):
            d = float(np.hypot(v['center'][0] - ref[0], v['center'][1] - ref[1]))
            b = abs(la.wrap(math.atan2(v['center'][1] - ref[1], v['center'][0] - ref[0]) - ref[2]))
            return (round(d / 0.05), b)                    # 5 cm 단위로 같으면 정면 각도가 작은 쪽
        free = (n for n in range(1, 10) if n not in num.values())
        for v in sorted(rest, key=key_):
            num[v['uid']] = next(free)
            how.add('auto')
        for v in tabs:
            n = num.get(v.get('uid'))
            nm = table_key(n)
            v['kind'], v['number'] = 'table', n
            if not (v.get('fixed_number') and v.get('num_how') in ('map', 'app')):
                v['num_how'] = 'app' if self.assign.get('table%d' % n) == v.get('uid') else 'auto'
            self.reg[nm] = v
        self.numbering = '+'.join(sorted(how)) if how else 'none'
        if tabs:
            self.log('  식탁 번호 (%s): %s' % (self.numbering, ', '.join('%s=%s번' % (v.get('uid'), v.get('number')) for v in tabs)))

    def apply_assign(self, a):
        """/ts/demo/assign: {"table1": "tA", "table2": "tB"} (한꺼번에) / {"table1": "tA"} (하나씩, 나머지는 자동) / {"auto": true} (지금 LIMO 기준 자동)."""
        try:
            d = json.loads(a) if isinstance(a, str) else dict(a)
        except (ValueError, TypeError):
            self.set_status(message='식탁 번호 지정을 알아듣지 못했습니다: %s' % a)
            return
        if d.get('auto'):
            self.assign = {}
            self.auto_ref = self.pose()
            for v in self.reg.values():
                if v.get('kind') == 'table' and not v.get('used'):
                    v['number'] = None
        else:
            for k, uid in d.items():
                if not re.match(r'table\d+$', str(k)):
                    continue
                self.assign = {kk: vv for kk, vv in self.assign.items() if vv != str(uid)}   # 같은 식탁을 다른 번호로 지정했던 것 지움
                self.assign[str(k)] = str(uid)
                for v in self.reg.values():                  # 지정이 바뀐 식탁은 예전 번호를 비움 (쓴 식탁은 그대로)
                    if v.get('kind') == 'table' and not v.get('used') and (v.get('uid') == str(uid) or v.get('number') == int(str(k)[5:])):
                        v['number'] = None
        self.renumber_tables()
        self.geo_save(force=True)
        self.geo_apply(quiet=True)
        self.set_status(message='식탁 번호 (%s): %s' % (self.numbering, {v.get('uid'): v.get('number') for v in self.reg.values() if v.get('kind') == 'table'}),
                        table_numbering=self.numbering)
        self.pub_scene()

    def geo_apply(self, quiet=False):
        """등록 위치로 자리 자세를 계산해 넣는다 (기록한 자세보다 우선). 등록 안 된 물체의 자리는 그대로."""
        # 줄 고르기는 등록 가구로만 (지도 칸까지 넣으면 사람·의자 자국 때문에 식기함 줄이 '막힘'으로 나와 11/19 가짜 세상 14번 실패 -> 뺌.
        # 줄 위 의자 등은 가는 길에 장애물 정지·지도 길 고르기가 맡음)
        P, notes, sides, bad, looks = geo_station_poses(self.c, self.reg, None)
        self.seat_side.update(sides)
        self.st_look.update(looks)
        if bad and bad != self.bad_seats:
            self.log('!! 들어갈 줄이 막힌 자리: %s (가구 배치가 너무 좁음)' % bad)
        self.bad_seats = bad
        self.st_off.clear()
        for k, v in P.items():
            old = self.poses.get(k)
            self.poses[k] = v
            self.learned_pose.pop(k, None)
            if quiet:
                continue
            self.log('  자리 %s 계산: (%.2f, %.2f, %+.0f°)%s' % (k, v[0], v[1], math.degrees(v[2]),
                     '' if old is None else ' (전: (%.2f, %.2f, %+.0f°))' % (old[0], old[1], math.degrees(old[2]))))
        for nt in notes if not quiet else []:
            self.log('  ' + nt)

    def grid_blocked(self, q):
        """지도에서 q 가 막힌 칸인가 (줄 고르기용, 지도 없으면 False)."""
        g = self.grid
        if g is None:
            return False
        c = np.floor((np.asarray(q, float) - g.o) / g.res).astype(int)
        if not (0 <= c[0] < g.n and 0 <= c[1] < g.n):
            return False
        return bool(g.v[c[0], c[1]] >= 5)            # 여러 번 본 것만 (사람 자국 아님)

    def grid_recent(self, q, age):
        """지도에서 q 가 막힌 칸이고 age 초 안에 다시 찍혔나 (식기함 옆면 통로 검사용)."""
        g = self.grid
        if g is None or not self.grid_blocked(q):
            return False
        c = np.floor((np.asarray(q, float) - g.o) / g.res).astype(int)
        return bool(time.time() - g.t_hit[c[0], c[1]] < age)

    def track_hint(self):
        """보조 기준 자리: 바닥 트랙 선 (geom.track.enabled 이고 io.track_line() 이 값을 줄 때만). 지금은 로그만 남기고 자세는 안 고침.
        나중에: 기록해 둔 트랙 선(세상 좌표 방향·위치)과 비교해 anchor 의 방향·옆 위치를 고친다 (앞뒤는 못 고침)."""
        tc = (self.c.get('geom') or {}).get('track') or {}
        if not tc.get('enabled'):
            return None
        t = getattr(self.io, 'track_line', lambda: None)()
        if t:
            self.log('  트랙 선 (보조, 자세 안 고침): 방향 %+.1f°, 옆 %+.1f cm' % (math.degrees(t['heading_err']), 100 * t['lateral']))
            self.event('track_hint', **t)
        return t

    def _reg_sig(self):
        return tuple(sorted((k, round(float(v['center'][0]), 3), round(float(v['center'][1]), 3), round(float(v['yaw']), 3), tuple(v['dims']))
                            for k, v in self.reg.items()))

    def geo_rects(self):
        return [(np.asarray(v['center'], float), float(v['yaw']), [float(x) for x in v['dims']]) for v in self.reg.values()]

    def free_heading(self):
        """지금 스캔에서 가장 멀리 비어 있는 방향 (LIMO 기준 rad, 몸 폭 통로) 과 빈 거리."""
        sr = self.io.scan_raw()
        if sr is None:
            return None, 0.0
        a, r = sr
        ok = np.isfinite(r) & (r > 0.05)
        P = np.stack([self.c['lidar_x'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        best, bd = None, 0.0
        for h in np.radians(np.arange(-100, 101, 10)):
            u = np.array([math.cos(h), math.sin(h)])
            fwd, lat = P @ u, np.abs(P @ np.array([-u[1], u[0]]))
            m = (fwd > 0) & (lat < float(self.c['corridor_half_m']) + 0.03)
            d = min(3.0, float(fwd[m].min()) if m.any() else 3.0) - abs(h) * 0.05      # 같으면 앞쪽
            if d > bd:
                best, bd = float(h), d
        return best, bd

    # ---- 고정 배치 (리드 11/22): 출발 자세 기준 식기함 = 앞 왼쪽 구역 (긴 변이 LIMO 쪽), 식탁 = 앞 오른쪽 더 먼 구역
    def prior_kind(self, kind):
        """그 종류의 고정 배치 설정 (prior.enabled 이고 출발 자세를 알 때만) 또는 None."""
        pr = self.c.get('prior') or {}
        if not pr.get('enabled') or self.prior_T is None:
            return None            # 11/23: 위치 모름 (맵과 가구 짝 2 개 미만) 이어도 구역은 씀: 출발 자세 = 고정 배치 틀 (LIMO 를 놓은 자리)
        return pr.get(kind) or None

    def in_zone(self, kind, q, pad=None):
        """세상 xy q 가 그 종류 구역 (출발 자세 틀 직사각형 + pad) 안인가. 구역이 없으면 None."""
        z = self.prior_kind(kind)
        if z is None or not z.get('zone_x') or not z.get('zone_y'):
            return None
        pad = float((self.c.get('prior') or {}).get('zone_pad_m', 0.15)) if pad is None else float(pad)
        x, y = compose(inv(self.prior_T), (float(q[0]), float(q[1]), 0.0))[:2]
        zx, zy = [float(v) for v in z['zone_x']], [float(v) for v in z['zone_y']]
        return bool(zx[0] - pad <= x <= zx[1] + pad and zy[0] - pad <= y <= zy[1] + pad)

    def prior_center(self, kind):
        """그 종류 대략 자리 (세상 xy). 설정에 center 가 없으면 구역 가운데."""
        z = self.prior_kind(kind)
        if z is None:
            return None
        c = z.get('center') or [(float(z['zone_x'][0]) + float(z['zone_x'][1])) / 2, (float(z['zone_y'][0]) + float(z['zone_y'][1])) / 2]
        return np.array(compose(self.prior_T, (float(c[0]), float(c[1]), 0.0))[:2])

    def prior_yaw_ok(self, kind, yaw):
        """후보 방향이 대략 방향 (yaw_deg, 대칭 180°) 에서 yaw_tol_deg 안인가. 방향을 안 정했으면 True."""
        z = self.prior_kind(kind)
        if z is None or z.get('yaw_deg') is None:
            return True
        ref = la.wrap(self.prior_T[2] + math.radians(float(z['yaw_deg'])))
        return abs(yaw_near(yaw, ref, math.pi) - ref) <= math.radians(float(z.get('yaw_tol_deg', 45.0)))

    def outside_ok(self, kind, q):
        """구역 밖의 그 종류 윤곽을 새로 받나: 구역이 없거나 안이면 True. 밖이면 outside: ignore 일 때 안 받음 (마지막 수단 prior_relax 뒤에는 받음).
        식탁은 기본 low (2번 식탁 등은 구역 밖일 수 있음: 애매하지 않은 윤곽만, 예전 규칙)."""
        r = self.in_zone(kind, q)
        if r is None or r:
            return True
        return kind in self.prior_relax or (self.prior_kind(kind) or {}).get('outside', 'ignore') != 'ignore'

    def zone_filter(self, ws, mf):
        """후보 (세상 좌표) 중 그 종류 구역 밖인 것은 버린다 (이미 등록한 것 mf 안이면 자세 고치기라 그대로). 버린 것은 위치와 함께 로그·이벤트 (11/23 실물:
        구역 1.7 m 밖 선반을 식기함으로 등록). 구역 밖 허용은 prior_relax (prior.allow_outside_last_resort 가 true 일 때만 생김)."""
        out = []
        for w in ws:
            if self.outside_ok(w['kind'], w['center']) or (self.reg_near(w['kind'], w['center']) or (None, 9.0))[1] <= mf:
                out.append(w)
                continue
            key_ = (w['kind'], round(float(w['center'][0]), 1), round(float(w['center'][1]), 1))
            if key_ not in self._zone_rej:
                self._zone_rej.add(key_)
                self.log('  %s 후보 (%.2f, %.2f) 가 구역 밖 -> 버림 (구역: 출발 자세 기준 x %s y %s)' % (
                    gd.NAME[w['kind']], w['center'][0], w['center'][1], (self.prior_kind(w['kind']) or {}).get('zone_x'), (self.prior_kind(w['kind']) or {}).get('zone_y')))
                self.event('zone_reject', furn=w['kind'], center=[float(w['center'][0]), float(w['center'][1])])
        return out

    def zone_trusted(self):
        """위치 모름이어도 지도를 저장해도 되나: 고정 배치를 켰고 출발 자세를 알고, 확인한 (verified) 식기함·식탁이 모두 자기 구역 안."""
        if self.prior_T is None or not (self.c.get('prior') or {}).get('enabled'):
            return False
        v = [(k, e) for k, e in self.reg.items() if e.get('verified') and e.get('kind') in ('holder', 'table')]
        return bool(v) and all(self.in_zone(e['kind'], e['center']) for _, e in v)

    def model_evidence(self, w):
        """후보 w (세상 좌표 kind·center·yaw·dims) 모양을 지역 지도 (여러 장·여러 자리에서 본 것) 에 겹쳐 본다.
        반환 (hit, contra, n): 둘레 표본 중 근처 칸이 막힌 수 (그 모양이 거기 있다는 근거), 모양 둘레·안쪽 표본 중 빔이 지나가 비어 있던 칸 수
        (그 모양이면 빔이 못 지나감 = 모순), 둘레 표본 수. 반사가 안 온 빔 (검은 면) 은 '본 빈 칸' 을 만들지 않으므로 모순으로 안 셈."""
        g = self.grid
        if g is None:
            return 0, 0, 0
        occ = g.occupied()
        free = g.seen & (g.v <= 0)
        n_ = g.n
        c = np.asarray(w['center'], float)
        y = float(w['yaw'])
        u = np.array([math.cos(y), math.sin(y)])
        v = np.array([-u[1], u[0]])
        hx, hy = float(w['dims'][0]) / 2, float(w['dims'][1]) / 2

        def cell(q):
            ij = np.floor((q - g.o) / g.res).astype(int)
            return ij if (0 < ij[0] < n_ - 1 and 0 < ij[1] < n_ - 1) else None
        hit = contra = n = 0
        step = 0.025
        for sx, sy, L, d in ((-hx, -hy, 2 * hx, u), (-hx, hy, 2 * hx, u), (-hx, -hy, 2 * hy, v), (hx, -hy, 2 * hy, v)):
            for t in np.arange(0.0, L + 1e-9, step):
                q = c + u * sx + v * sy + d * t
                ij = cell(q)
                if ij is None:
                    continue
                n += 1
                blk = (slice(ij[0] - 1, ij[0] + 2), slice(ij[1] - 1, ij[1] + 2))
                if occ[blk].any():
                    hit += 1
                elif free[blk].all():
                    contra += 1
        sh = 0.07                                   # 안쪽: 가장자리 7 cm 안 (가장자리 칸 오차·다리 자리 피함)
        for a in np.arange(-hx + sh, hx - sh + 1e-9, 0.05):
            for b in np.arange(-hy + sh, hy - sh + 1e-9, 0.05):
                ij = cell(c + u * a + v * b)
                if ij is None:
                    continue
                blk = (slice(ij[0] - 1, ij[0] + 2), slice(ij[1] - 1, ij[1] + 2))
                if free[blk].all():
                    contra += 1
        return hit, contra, n

    def model_pick(self, ws, f):
        """애매한 윤곽 (식기함 긴 변 60 ≈ 식탁 61 등) 을 모양 모델로 가른다 (11/23 리드 A: 변 길이 대신 모양을 통째로 맞춤).
        종류마다 가장 그럴듯한 가정 하나를 지역 지도에 겹쳐 (model_evidence), 한쪽만 모순이 뚜렷하고 다른 쪽은 거의 없거나,
        둘 다 모순이 없고 한쪽 둘레 근거가 훨씬 많으면 그 종류. 못 가르면 None (구역·깊이·다른 자리에서 보기로).
        한 끝 후보 ('end') 는 새 등록에 안 쓰는 규칙 그대로 (가르지 않음)."""
        M = (self.c.get('geom') or {}).get('model_fit') or {}
        if not M.get('enabled', True) or self.grid is None or f.get('how') == 'end':
            return None
        best = {}
        for w in ws:
            if w['kind'] not in ('holder', 'table') or w.get('merged'):
                continue
            h, k, n = self.model_evidence(w)
            sc = h - 3 * k
            if w['kind'] not in best or sc > best[w['kind']][0]:
                best[w['kind']] = (sc, h, k, n, w)
        if len(best) < 2:
            return None
        cmin, cok, hm = int(M.get('contra_min', 4)), int(M.get('contra_ok', 1)), int(M.get('hit_margin', 8))
        (_, hh, kh, nh, wh), (_, ht, kt, nt, wt) = best['holder'], best['table']
        pick = None
        if kt >= cmin and kh <= cok:
            pick, why = 'holder', '식탁 모양이면 빔이 지나간 칸 %d' % kt
        elif kh >= cmin and kt <= cok:
            pick, why = 'table', '식기함 모양이면 빔이 지나간 칸 %d' % kh
        elif kh <= cok and kt <= cok and abs(hh - ht) >= hm:
            pick = 'holder' if hh > ht else 'table'
            why = '둘레 근거 식기함 %d / 식탁 %d' % (hh, ht)
        key_ = (round(float(wh['center'][0]), 1), round(float(wh['center'][1]), 1))
        if pick is None:
            return None
        if key_ not in getattr(self, '_model_log', set()):
            self._model_log = getattr(self, '_model_log', set()) | {key_}
            self.log('  모양 맞추기: (%.2f, %.2f) 는 %s (%s; 식기함 둘레 %d/%d 모순 %d, 식탁 둘레 %d/%d 모순 %d)' % (
                wh['center'][0], wh['center'][1], gd.NAME[pick], why, hh, nh, kh, ht, nt, kt))
            self.event('model_pick', furn=pick, center=[float(wh['center'][0]), float(wh['center'][1])],
                       holder=[hh, nh, kh], table=[ht, nt, kt])
        return [dict(w, amb=False, why='model') for w in ws if w['kind'] == pick]

    def rect_sides_seen(self, c, y, dims, tol_d=0.05, tol_deg=10.0):
        """기억한 잰 변 (side_mem) 중 직사각형 (가운데 c, 방향 y, 크기 dims) 의 어느 변 위에 놓인 것 (가운데가 그 변 직선에서 tol_d 안, 평행 tol_deg 안,
        변 범위 안) 의 길이 목록. 다른 때·다른 자리에서 잰 40·60 변을 합쳐 본다."""
        out = []
        c = np.asarray(c, float)
        u = np.array([math.cos(y), math.sin(y)])
        v = np.array([-u[1], u[0]])
        hx, hy = float(dims[0]) / 2, float(dims[1]) / 2
        for _t, a_, b_, L in getattr(self, 'side_mem', []):
            m = (a_ + b_) / 2 - c
            d = b_ - a_
            nd = float(np.linalg.norm(d))
            if nd < 1e-3:
                continue
            d = d / nd
            mx, my = float(m @ u), float(m @ v)
            if abs(abs(float(d @ u)) - 1.0) < 1 - math.cos(math.radians(tol_deg)):      # 긴 축 (u) 과 나란한 변: y = ±hy
                if abs(abs(my) - hy) <= tol_d and abs(mx) <= hx + tol_d:
                    out.append(L)
            elif abs(abs(float(d @ v)) - 1.0) < 1 - math.cos(math.radians(tol_deg)):    # 짧은 축 (v) 과 나란한 변: x = ±hx
                if abs(abs(mx) - hx) <= tol_d and abs(my) <= hy + tol_d:
                    out.append(L)
        return out

    def side_evidence(self, kind, c, y, dims=None, now=()):
        """'잰 변 길이' 기준 (11/24 리드): 식기함 = 40 cm 변, 식탁 = 65 cm 변이 결정. 그 직사각형 위에서 두 끝까지 잰 변 (지금 + 기억) 중
        그 종류 두 치수 어느 것과도 안 맞는 길이가 있으면 그 종류 아님. 반환 (결정 변 있음, 아님, 잰 길이 목록)."""
        sp = (getattr(self, 'spec', None) or {}).get(kind) or {}
        if not sp.get('size'):
            return True, False, []
        sz = sorted(float(v) for v in sp['size'])
        tol = float(sp.get('tol_m', 0.03))
        key_ = sz[0] if kind == 'holder' else sz[1]
        dims = list(dims) if dims else [float(v) for v in sp['size']]
        L = [float(v) for v in now] + self.rect_sides_seen(c, y, dims)
        veto = [x for x in L if min(abs(x - sz[0]), abs(x - sz[1])) > tol + 0.01]
        oth = sz[1] if kind == 'holder' else sz[0]
        # 결정 변은 결정 길이 쪽에 확실히 가까울 때만 (11/24 Webots tl: 60x60 상자의 0.62 를 '65 cm 변' 으로 봐 식탁 등록. 식탁 65 ↔ 61 은 4 cm 차이)
        dec = any(abs(x - key_) <= tol and abs(x - key_) + 0.015 <= abs(x - oth) for x in L)
        if kind == 'table':
            # 11/24 리드 기준: 식탁 = 65 와 61 두 변을 다 잼 (65 하나만으로는 65x50 상자도 통과: Webots tl 오등록 4 번)
            dec = dec and any(abs(x - oth) <= tol and abs(x - oth) + 0.015 <= abs(x - key_) for x in L)
        return dec, bool(veto), L          # 11/24: 안 맞는 변이 하나라도 두 끝까지 재졌으면 그 종류 아님 (예: 식탁인데 0.41·0.50 m 변)

    def side_ok_clusters(self, cl):
        """출발 맵 맞추기 후보: 결정 변 (식기함 40·식탁 65) 을 잰 무리만, 안 맞는 변이 잰 무리는 뺌 (11/24: 60x60·65x50 상자 짝에 속아 1.46 m 틀림)."""
        out = []
        for c_ in cl:
            dec, veto, _L = self.side_evidence(c_['kind'], c_['center'], c_['yaw'], c_.get('dims'))
            if dec and not veto:
                out.append(c_)
        return out

    def zone_pick(self, ws, f):
        """애매한 특징 (식기함 긴 변 60 ≈ 식탁 61) 의 후보 ws (세상 좌표) 를 구역으로 가른다 (리드 11/22): 한 종류 후보만 그 종류 구역 안이고
        방향도 맞으면 그 종류 후보만 (애매 아님). 잘린 변·두 변이 다 잘린 모서리는 안 가름 (gd.resolvable). 한 끝 후보('end': 다른 끝이
        비스듬해 안 보임, 11/19 실물에서 식기함 긴 변이 늘 이렇게 보임) 는 보인 길이가 prior.end_min_m 넘고 그 종류 후보가 하나일 때만
        (식기함 짧은 변 40 보다 길어 긴 변으로 정해짐). 못 가르면 None."""
        if self.prior_T is None:
            return None
        end = f.get('how') == 'end'
        if end:
            if float(f['sides']['a'][0]) < float((self.c.get('prior') or {}).get('end_min_m', 0.45)):
                return None
        elif not gd.resolvable(f, self.spec):
            return None
        inz = {}
        for w in ws:
            if self.in_zone(w['kind'], w['center']) and self.prior_yaw_ok(w['kind'], w['yaw']):
                inz.setdefault(w['kind'], []).append(w)
        if len(inz) != 1:
            return None
        L = next(iter(inz.values()))
        L = [w for w in L if w.get('strict', True)] or L
        if end and len(L) != 1:
            return None
        return [dict(w, amb=False, why='zone') for w in L]

    def depth_pick(self, ws, f):
        """남은 애매 (구역으로 못 가름) 의 둘째 단서 = 본체 깊이 (리드 11/22): 후보 직사각형 안 깊이 점으로 (1) 윗면 높이가 어느 종류
        (prior.depth_cue.holder_top_z / table_top_z) 에 가까운가 (두 높이가 min_diff_m 넘게 다를 때만) (2) 윗면 위 3~15 cm 점 (식기) 이
        items_min_pts 넘으면 식기함 쪽. 라이다 후보 종류와 깊이가 같은 한 종류를 가리킬 때만 받음 (깊이 혼자서는 등록 안 함:
        11/19 밝은 바닥 깊이 0 오인 같은 것을 막음). 못 가르면 None."""
        D = (self.c.get('prior') or {}).get('depth_cue') or {}
        if not D.get('enabled') or not gd.resolvable(f, self.spec):
            return None
        sup = {}
        for w in ws:
            v = self.depth_vote(w)
            if v is None:
                continue
            sup.setdefault(w['kind'], []).append((w, v))
        kinds = {v for L in sup.values() for _, v in L}
        if len(kinds) != 1:
            return None
        k = next(iter(kinds))
        L = [w for w, v in sup.get(k, []) if v == k]
        if not L:
            return None
        self.event('depth_cue', obj_kind=k, center=[float(L[0]['center'][0]), float(L[0]['center'][1])])
        return [dict(w, amb=False, why='depth') for w in L]

    def depth_vote(self, w):
        """후보 직사각형 w 안 깊이 점이 가리키는 종류 ('holder' | 'table') 또는 None (점이 모자람·높이로 못 가름)."""
        D = (self.c.get('prior') or {}).get('depth_cue') or {}
        now = time.time()
        dc = getattr(self, '_depth_cache', None)
        if dc is None or now - dc[0] > 0.3:
            f = self.io.depth_frame()
            pts = None
            if f is not None:
                x, y, h, _fit = depth_cloud(f[0], f[1], self.c, step=4, zmax=2.2)
                if len(x):
                    p = self.pose()
                    ca, sa = math.cos(p[2]), math.sin(p[2])
                    pts = (np.stack([p[0] + ca * x - sa * y, p[1] + sa * x + ca * y], axis=1), h)
            dc = self._depth_cache = (now, pts)
        if dc[1] is None:
            return None
        P, h = dc[1]
        hs = h[in_rect(P, w['center'], w['yaw'], w['dims'], pad=-0.03)]          # 상판 안쪽 (위의 식기)
        he = h[in_rect(P, w['center'], w['yaw'], w['dims'], pad=0.02)]           # 상판 + 끝면 (윗면 높이)
        th, tt = float(D.get('holder_top_z', 0.167)), float(D.get('table_top_z', 0.162))
        top = max(th, tt)
        items = int(((hs > top + 0.03) & (hs < top + 0.15)).sum())
        if items >= int(D.get('items_min_pts', 25)):
            return 'holder'
        tp = he[(he > 0.10) & (he < top + 0.03)]
        if abs(th - tt) >= float(D.get('min_diff_m', 0.025)) and len(tp) >= 15:
            est = float(np.percentile(tp, 90))
            return 'holder' if abs(est - th) < abs(est - tt) else 'table'
        return None

    def zone_cands(self, kind):
        """구역 안 볼 후보 (가장 그럴듯한 것부터) [(xy, 정면 보는 자리들)]: 못 가린 윤곽 (애매·잘린 변, 면을 정면으로 볼 자리를 앎) >
        라이다 덩어리 (지역 지도에서 여러 번 찍힌 칸 무리, 크기 0.1~1.0 m). 등록 가구로 설명되는 것·두 번 본 것은 뺌."""
        regs = self.geo_rects()

        def explained(q):
            if any(np.linalg.norm(np.asarray(q, float) - r_) < 0.4 for r_ in self.solid_rej):
                return True                              # 깊이로 '꽉 찬 상자' 로 판정한 윤곽
            return any(float(rect_dist(np.asarray(q, float)[None], c, y, d)[0]) < 0.25 for c, y, d in regs)

        def tired(q):
            return sum(np.linalg.norm(q - w) < 0.6 for w in self.visited) >= 2
        out = []
        for q, _t, views in reversed(self.pend):
            q = np.asarray(q, float)
            if not self.in_zone(kind, q, 0.2) or explained(q) or tired(q):
                continue
            for o in out:
                if np.linalg.norm(o[0] - q) < 0.3:
                    o[1].extend(views)
                    break
            else:
                out.append([q, list(views)])
        g = self.grid
        if g is not None:
            import cv2
            z = self.prior_kind(kind) or {}
            ij = np.argwhere((g.v >= 3) & (g.hits >= 4))
            if len(ij):
                C = g.o + (ij + 0.5) * g.res
                keep = np.array([bool(self.in_zone(kind, q, 0.2)) and not explained(q) for q in C])
                ij = ij[keep]
            if len(ij):
                M = np.zeros(g.v.shape, np.uint8)
                M[ij[:, 0], ij[:, 1]] = 1
                M = cv2.dilate(M, np.ones((3, 3), np.uint8))          # 다리 4 개·끊긴 면을 한 덩어리로
                n, lab, st, cen = cv2.connectedComponentsWithStats(M, connectivity=8)
                cl = []
                for i in range(1, n):
                    ext = max(st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT]) * g.res
                    if not (0.1 <= ext <= 1.0):
                        continue
                    cells = np.argwhere(lab == i)
                    q = g.o + (cells.mean(axis=0) + 0.5) * g.res
                    if tired(q) or any(np.linalg.norm(o[0] - q) < 0.4 for o in out):
                        continue
                    cl.append((len(cells), q))
                p = np.array(self.pose()[:2])
                for _n, q in sorted(cl, key=lambda x: (-x[0], float(np.linalg.norm(x[1] - p)))):
                    out.append([q, []])
        return [(o[0], o[1]) for o in out]

    def prior_go(self, kind, key):
        """고정 배치 (리드 11/22): 그 종류 자리 (이번·지난번 정확히 본 자리, 없으면 설정 대략 자리) 쪽으로 제자리 훑기 없이 곧게 가며
        (가는 중에도 매 장 판별, 찾던 후보를 보면 멈춰 확인) 그 자리에서 view_m 앞까지 간 뒤 그 자리를 본다. 등록되면 True."""
        z = self.prior_kind(kind)
        found = lambda: kind in self.geo_look(n=9) and (self.reg.get(key) or {}).get('verified')   # noqa: E731  (9 장: 끝점 흔들림)
        m = self.prior_mem.get(key)
        if m is not None and self.in_zone(kind, m, 0.3):
            tgt, src = np.asarray(m, float), '지난번 본 자리'
        else:
            tgt, src = self.prior_center(kind), '설정 대략 자리'
        p = self.pose()
        R = float(z.get('view_m', 1.0))
        d = float(np.hypot(tgt[0] - p[0], tgt[1] - p[1]))
        self.log('== %s: 고정 배치 %s (%.2f, %.2f) 로 곧게 가며 찾기 (%.2f m, 그 자리 %.1f m 앞까지)' % (gd.NAME[kind], src, tgt[0], tgt[1], d, R))
        self.event('prior_go', obj=key, target=[float(tgt[0]), float(tgt[1])], src=src, d=round(d, 2))
        if found():
            return True
        if d > R + 0.25 and self.live:
            u = (np.array(p[:2]) - tgt) / d
            vp = tgt + u * R
            self.bg_stop = True
            try:
                self.geo_drive((float(vp[0]), float(vp[1]), math.atan2(tgt[1] - vp[1], tgt[0] - vp[0])), final_yaw=False)
            except BgSeen as e:
                self.log('  가는 중 %s' % e)
            except Abort as e:
                if not isinstance(e, NoPath) and '막힘' not in str(e) and '진행 없음' not in str(e) and '시간 초과' not in str(e):
                    raise
                self.log('  그 자리로 못 감 (%s) -> 여기서 보고 구역 안 찾기' % e)
            finally:
                self.bg_stop = False
        bh = self.bg_found(kind)
        look = np.asarray(bh, float) if bh is not None else tgt
        if bh is not None:
            self.bg_tried.append((time.time(), np.asarray(bh, float)))
        if self.live and self.blocked(0.0, 0.3) is None:
            p = self.pose()
            try:
                self._guarded(self.rotate_to, math.atan2(look[1] - p[1], look[0] - p[0]), None)
            except Abort as e:
                if '막힘' not in str(e):
                    raise
        return bool(found())

    def zone_search(self, kind, key):
        """그 종류 구역 안에서만 찾기 (리드 11/22, '가장 빈 쪽으로 가기' 대신): 구역 안 후보 (못 가린 윤곽 > 라이다 덩어리) 를 하나씩
        그 면을 보는 자리 (회전 여유 clear_rot_m) 에서 본다. 후보가 없으면 한 번 제자리 연속 회전으로 둘러보고 다시. 찾으면 True."""
        pr = self.c.get('prior') or {}
        sc = (self.c.get('geom') or {}).get('search') or {}
        found = lambda: kind in self.geo_look(n=9) and (self.reg.get(key) or {}).get('verified')   # noqa: E731  (9 장: 끝점 흔들림)
        spun = False
        for k in range(int(pr.get('max_visits', 4))):
            cands = self.zone_cands(kind)
            if not cands and not spun and self.live and float(sc.get('spin_w', 0.6)) > 0:
                spun = True
                self.log('  %s 구역 안 후보 없음 -> 제자리 연속 회전으로 둘러봄' % gd.NAME[kind])
                self.search_kind = kind
                r_ = self.spin_search(kind, key, self.prior_center(kind), float(sc.get('spin_w', 0.6)))
                if r_ is True:
                    return True
                cands = self.zone_cands(kind)
            if not cands:
                self.log('  %s 구역 안에 볼 후보가 없음' % gd.NAME[kind])
                return False
            self.log('  %s 구역 안 후보 %d 개: %s' % (gd.NAME[kind], len(cands), ', '.join('(%.2f, %.2f)%s' % (q[0], q[1], ' 윤곽' if v else ' 덩어리')
                                                                                         for q, v in cands[:4])))
            went = self.visit_pending(kind, cands=cands[:1])
            if not went:
                self.visited += [cands[0][0], cands[0][0]]          # 볼 자리가 없는 후보는 다시 안 고름
                continue
            if found():
                return True
        return False

    def geo_ensure(self, kind, key=None):
        """kind 를 등록해 둔다 (key = 등록 이름, 2번 식탁이면 'table2'). 등록돼 있으면 (이번 실행에서 본 것) 그대로, 지난 실행 위치면 그쪽을 먼저 보고,
        없으면 훑기 -> 빈 쪽으로 조금 이동 -> 다시 훑기. 반환 True/False."""
        G = self.c['geom']
        key = key or kind
        if kind == 'table' and 'holder' not in self.reg and not self.geo_ensure('holder'):
            return False                 # 몇 번 식탁인지는 식기함과의 상대 배치로 정한다
        r = self.reg.get(key)
        if r and r.get('verified'):
            return True
        if r:
            p = self.pose()
            self.log('== %s: 지난번 위치 (%.2f, %.2f) 를 먼저 확인' % (gd.NAME[kind], r['center'][0], r['center'][1]))
            if self.blocked(0.0, 0.3) is None:
                self._guarded(self.rotate_to, math.atan2(r['center'][1] - p[1], r['center'][0] - p[0]), None)
            if kind in self.geo_look() and (self.reg.get(key) or {}).get('verified'):
                return True
            r = self.reg.get(key) or r
            sb, why = self.should_be_seen(r) if r.get('from_map') and not r.get('verified') else (False, '')
            if sb:
                self.log('  맵 위치가 여기서 보여야 하는데 (%s) 안 보임 -> 맵 위치에 없음' % why)
                r['gone_checked'] = True
            if r.get('from_map') and not r.get('gone_checked') and not r.get('verified'):
                # 정해진 맵 위치: 여기서 안 보인다고 버리지 않는다 (멀거나 비스듬해 검은 면이 안 보이거나 가려짐). 그 자리 줄 맞추는 곳까지 가서
                # 가까이서 본다 (park_geo). 거기서도 없으면 그때 버리고 찾는다. (11/19 맵 그대로 시험: 여기서 버린 뒤 찾기 실패로 '등록 안 됨' 6 번)
                self.log('  여기서는 안 보임 -> 맵 위치의 줄 맞추는 곳까지 가서 가까이서 확인')
                return True
            self.log('  안 보임 -> 맵/지난 위치는 버리고 찾기 (찾으면 같은 id·번호를 이어받음)')
            self._carry_uid, self._carry_num = r.get('uid'), r.get('number')
            self.prior_mem.setdefault(key, [float(r['center'][0]), float(r['center'][1])])   # 고정 배치: 그 자리로 먼저 곧게 감
            self.reg.pop(key, None)
        return self.geo_search(kind, key)

    def geo_search(self, kind, key=None):
        key = key or kind
        t_find = time.time()
        if self.prior_kind(kind) is not None and key in ('holder', 'table') and kind not in self.prior_relax and kind not in self.prior_tried:
            # 고정 배치 (리드 11/22): 1) 그 자리로 곧게 가며 찾기 2) 없으면 그 종류 구역 안에서만 3) 그래도 없으면 마지막 수단으로 예전 찾기 (구역 밖도)
            self.search_kind = kind
            try:
                ok_ = self.prior_go(kind, key) or self.zone_search(kind, key)
            finally:
                self.search_kind = None
                self.bg_stop = False
            if ok_:
                self.find_t[key] = round(time.time() - t_find, 1)
                self.log('  %s 찾음 (고정 배치, %.1f s)' % (gd.NAME[kind], time.time() - t_find))
                self.event('geo_search', obj=key, ok=True, s=self.find_t[key], how='prior')
                return True
            self.prior_tried.add(kind)
            if (self.c.get('prior') or {}).get('allow_outside_last_resort', False):
                self.log('!! %s 를 구역 안에서 못 찾음 -> 마지막 수단: 예전 찾기 (구역 밖 윤곽도 받음, 빈 쪽으로 이동)' % gd.NAME[kind])
                self.event('prior_relax', obj=key)
                self.prior_relax.add(kind)
            else:
                self.log('!! %s 를 구역 안에서 못 찾음 -> 마지막 수단: 넓게 찾기 (구역 밖 윤곽은 계속 버림, prior.allow_outside_last_resort 꺼짐)' % gd.NAME[kind])
                self.event('prior_wide_in_zone_only', obj=key)
        found = lambda: kind in self.geo_look() and (self.reg.get(key) or {}).get('verified')
        G = self.c['geom']
        sc = G.get('search') or {}
        step = math.radians(float(sc.get('step_deg', 45)))
        self.log('== %s 찾기 (제자리 훑기 %d°씩, 없으면 빈 쪽으로 %.1f m 이동, 최대 %d 번)' % (
            gd.NAME[kind], int(sc.get('step_deg', 45)), float(sc.get('move_m', 0.5)), int(sc.get('max_moves', 3))))
        t0 = time.time()
        # 힌트 (11/19 20:04 실물: 위치 모름·본 가구 0 에서 45° 씩 훑기 + 엉뚱한 보는 자리로 4 분): 맵·지난 등록 위치가 있으면
        # (지금 자세 틀이 틀렸을 수 있지만) 그쪽을 먼저 본다
        hint = None
        self.search_kind = kind
        bh = self.bg_found(kind)
        if bh is not None:
            hint = [float(bh[0]), float(bh[1])]          # 이동 중 판별로 이미 본 후보가 가장 좋은 힌트
        for src_ in (() if hint is not None else (self.reg.get(key), (self.map_hold or {}).get(key), (self.map_hold or {}).get(kind))):
            if src_ is not None and src_.get('center') is not None:
                hint = src_['center']
                break
        if hint is not None and self.live and self.blocked(0.0, 0.3) is None:
            p_ = self.pose()
            hb = math.atan2(hint[1] - p_[1], hint[0] - p_[0])
            self.log('  기억한 %s 위치 (%.2f, %.2f) 쪽부터 봄' % (gd.NAME[kind], hint[0], hint[1]))
            try:
                self._guarded(self.rotate_to, hb, None)
            except Abort as e_:
                if '막힘' not in str(e_):
                    raise
        W = sc.get('wide') or {}
        wide = bool(W.get('enabled', True)) and self.live
        n_mv = int(sc.get('max_moves', 3)) + (int(W.get('max_wp', 16)) if wide else 0)
        self.wide_failed = []
        self.wide_tries = {}
        if wide:
            self.log('  넓게 찾기 준비: 출발 자리 둘레 고리 %s m 경유점 (빈 쪽 이동 대신, 이미 둘러본 자리 %.1f m 안은 건너뜀)' % (
                list(W.get('rings_m', [1.5, 3.0, 4.5])), float(W.get('cover_m', 1.5))))
        for mv in range(n_mv + 1):
            bh = self.bg_found(kind)
            if bh is not None and mv > 0 and self.live and self.blocked(0.0, 0.3) is None:
                p_ = self.pose()                          # 이동 중 본 후보 쪽으로 돌아 멈춘 장으로 확정
                try:
                    self._guarded(self.rotate_to, math.atan2(bh[1] - p_[1], bh[0] - p_[0]), None)
                except Abort as e_:
                    if '막힘' not in str(e_):
                        raise
            if found():
                self.search_kind = None
                self.event('geo_search', obj=key, ok=True, moves=mv, s=round(time.time() - t0, 1))
                return True
            turned = 0.0
            if mv == 0 and self.looked is not None and len(self.looked[1]) >= 6 and np.linalg.norm(np.array(self.pose()[:2]) - self.looked[0]) < 0.15:
                turned = 2 * math.pi          # 출발 자리 확인에서 이미 이 자리 360° 를 봄 -> 다시 돌지 않음
            if turned < 1.0 and self.live and float(sc.get('spin_w', 0.6)) > 0:
                r_ = self.spin_search(kind, key, hint if mv == 0 else None, float(sc.get('spin_w', 0.6)))
                if r_ is True:
                    self.search_kind = None
                    self.event('geo_search', obj=key, ok=True, moves=mv, s=round(time.time() - t0, 1), how='spin')
                    self.log('  %s 찾음 (%.1f s, 연속 회전)' % (gd.NAME[kind], time.time() - t0))
                    return True
                if r_ is not None:
                    turned = 2 * math.pi      # 한 바퀴를 다 봄
                    self.spun_at.append(np.array(self.pose()[:2]))
            while turned < 2 * math.pi - step * 0.5 and self.live:
                if self.blocked(0.0, 0.3):
                    self.log('  주변 %.2f m 안에 점 -> 제자리 회전 훑기 안 함' % self.c['rotate_clear_m'])
                    break
                self._guarded(self.rotate_to, la.wrap(self.pose()[2] + step), None)
                turned += step
                if found():
                    self.event('geo_search', obj=key, ok=True, moves=mv, s=round(time.time() - t0, 1))
                    return True
            if turned >= 2 * math.pi - step * 0.5:
                self.spun_at.append(np.array(self.pose()[:2]))
            if not self.live or mv == n_mv:
                break
            if self.visit_pending(kind):
                continue
            if wide:
                wp = self.wide_next()
                if wp is not None:
                    q, R_, left = wp
                    p = self.pose()
                    self.log('  넓게 찾기: 출발 자리 둘레 %.1f m 고리 경유점 (%.2f, %.2f) 로 가서 다시 둘러봄 (남은 경유점 %d)' % (R_, q[0], q[1], left))
                    self.event('wide_search', obj=key, wp=[float(q[0]), float(q[1])], ring=R_)
                    old_bg = self.bg_stop
                    self.bg_stop = True
                    try:
                        self.geo_drive((float(q[0]), float(q[1]), math.atan2(q[1] - p[1], q[0] - p[0])), final_yaw=False)
                    except Abort as e:
                        if isinstance(e, BgSeen) or '후보' in str(e):
                            self.log('  가는 중 %s' % e)
                            bh = self.bg_found(kind)
                            if bh is not None:
                                self.bg_tried.append((time.time(), np.asarray(bh, float)))
                            kq = (round(float(q[0]), 1), round(float(q[1]), 1))
                            self.wide_tries[kq] = self.wide_tries.get(kq, 0) + 1
                            if self.wide_tries[kq] >= 2:            # 같은 경유점에 두 번 못 닿으면 그 경유점은 버림 (진행 보장)
                                self.wide_failed.append(np.asarray(q, float))
                            continue
                        if not isinstance(e, NoPath) and '막힘' not in str(e) and '진행 없음' not in str(e) and '시간 초과' not in str(e):
                            raise
                        self.log('  경유점으로 못 감 (%s) -> 다음 경유점' % e)
                        self.wide_failed.append(np.asarray(q, float))
                    finally:
                        self.bg_stop = old_bg
                    continue
                self.log('  넓게 찾기 경유점을 다 둘러봄')
                break
            h, d = self.free_heading()
            if h is None or d < float(sc.get('move_m', 0.5)) + float(self.c['body_front_m']) + float(self.c['obstacle_m']):
                self.log('  빈 쪽이 없음 (가장 빈 쪽 %.2f m) -> 찾기 그만' % d)
                break
            p = self.pose()
            m = float(sc.get('move_m', 0.5))
            tgt = compose(p, (m * math.cos(h), m * math.sin(h), h))
            self.log('  빈 쪽(%+.0f°, %.1f m 빔)으로 %.2f m 이동 후 다시 찾기' % (math.degrees(h), d, m))
            try:
                self.geo_drive(tgt, final_yaw=False)
            except Abort as e:
                if '후보' in str(e):
                    self.log('  가는 중 %s' % e)
                    continue
                if '막힘' not in str(e) and not isinstance(e, NoPath):
                    raise
                self.log('  이동 못 함 (%s) -> 다른 쪽으로 다시' % e)
        self.log('!! %s 를 못 찾음' % gd.NAME[kind])
        self.event('geo_search', obj=kind, ok=False, s=round(time.time() - t0, 1))
        self.search_kind = None
        return False

    def wide_next(self):
        """넓게 찾기 다음 경유점 (리드 11/22 Webots: 기억 자리·고정 배치 구역에 없으면 넓게): 출발 자리(home) 둘레 고리 search.wide.rings_m 위
        step_m 간격 점 중 이미 한 바퀴 둘러본 자리(spun_at) cover_m 안·못 간 점·등록 가구 0.45 m 안·지도 막힌 칸을 빼고,
        안쪽 고리를 다 본 뒤 바깥 고리로 (같은 고리 안에서는 지금 자리에서 가까운 것부터) -> 출발 자리에서 차례로 넓힘. 없으면 None.
        (가까운 것만 고르면 바깥 고리로 먼저 흘러가 반대쪽을 늦게 봄: Webots 배치 d 에서 식탁 반대쪽 4.5 m 까지 감)
        반환 (xy, 고리 반지름, 남은 경유점 수)."""
        W = ((self.c.get('geom') or {}).get('search') or {}).get('wide') or {}
        base = self.prior_T
        if base is None:
            base = tuple(self.station_pose(self.c['start'])) if self.c['start'] in self.poses else tuple(self.pose())
        cover = float(W.get('cover_m', 1.5))
        p = np.array(self.pose()[:2])
        b = np.array(base[:2], float)
        regs = self.geo_rects()
        cands = []
        for R in [float(x) for x in W.get('rings_m', [1.5, 3.0, 4.5])]:
            n = max(6, int(round(2 * math.pi * R / float(W.get('step_m', 1.5)))))
            for k in range(n):
                a = base[2] + 2 * math.pi * (k + 0.5 * (R > 2.0)) / n
                q = b + R * np.array([math.cos(a), math.sin(a)])
                if any(np.linalg.norm(q - s_) < cover for s_ in self.spun_at):
                    continue
                if any(np.linalg.norm(q - f) < 0.6 for f in self.wide_failed):
                    continue
                if any(float(rect_dist(q[None], c, y, d)[0]) < 0.45 for c, y, d in regs) or self.grid_blocked(q):
                    continue
                cands.append(((R, float(np.linalg.norm(q - p))), q, R))
        if not cands:
            return None
        cands.sort(key=lambda c: c[0])
        return cands[0][1], cands[0][2], len(cands) - 1

    def spin_search(self, kind, key, hint, w_abs):
        """연속 회전 찾기 (리드 11/19 저녁: 15 s 안): 제자리에서 w_abs (0.6 rad/s) 로 돌며 매 장 판별, 그 종류 후보(애매 아님)가
        크기 검사를 통과하면 바로 멈춰 2~3 장으로 확인 (오인식 방지 규칙은 geo_look 그대로). 기억 위치가 있으면 그쪽으로 도는 방향.
        반환 True = 찾음, False = 한 바퀴 다 봤는데 없음, None = 못 돎 (막힘·좁음)."""
        if self.blocked(0.0, w_abs) is not None:
            return None
        p0 = self.pose()
        sgn = 1.0
        if hint is not None:
            sgn = 1.0 if la.wrap(math.atan2(hint[1] - p0[1], hint[0] - p0[0]) - p0[2]) >= 0 else -1.0
        turned, last = 0.0, p0[2]
        t0 = time.time()
        try:
            while turned < 2 * math.pi + math.radians(20):
                self.check_stop()
                self.send(0.0, sgn * w_abs)
                time.sleep(0.05)
                obs = self.geo_scan()
                hit = [o for o in obs if o['kind'] == kind and not o['amb']]
                if hit:
                    self.halt()
                    time.sleep(0.2)
                    if kind in self.geo_look(n=3, quiet=True) and (self.reg.get(key) or {}).get('verified'):
                        self.event('search_spin', obj=key, ok=True, s=round(time.time() - t0, 1), turned_deg=round(math.degrees(turned)))
                        return True
                p = self.pose()
                turned += abs(la.wrap(p[2] - last))
                last = p[2]
                if time.time() - t0 > 30.0:
                    break
        except Blocked as e:
            self.halt()
            self.log('  연속 회전 찾기 막힘: %s' % e)
            return None
        finally:
            self.halt()
        if turned >= 2 * math.pi:
            self.spun_at.append(np.array(self.pose()[:2]))
        self.event('search_spin', obj=key, ok=False, s=round(time.time() - t0, 1), turned_deg=round(math.degrees(turned)))
        # 마지막으로 그 자리에서 확인 한 번 (돌면서 본 애매·후보로 등록될 수 있음)
        if kind in self.geo_look(n=4, quiet=True) and (self.reg.get(key) or {}).get('verified'):
            return True
        return False

    def visit_pending(self, kind, cands=None):
        """못 가린 윤곽(애매·최소 길이) 중 등록한 가구에서 먼 것으로 다가가, 그 둘레 45° 옆에서 다른 변·모서리를 본다 (리드: 애매하면
        다가가거나 옆으로 돌아 다시 보기). 지도에서 비어 있는 보는 자리를 고른다. 갔으면 True.
        cands = [(xy, 정면 보는 자리들)] 를 주면 (고정 배치 구역 안 후보, zone_cands) 그 첫 후보만 본다.
        보는 자리로 가다 길이 없거나 막히거나 진행이 없으면 (리드 11/22: ~30 s) 다음 보는 자리로 (최대 3 곳)."""
        G = self.c['geom']
        p = self.pose()
        if cands is None:
            cand = []
            for q, t, views in self.pend:
                if any(np.linalg.norm(q - np.asarray(v['center'])) < 0.9 for v in self.reg.values()):
                    continue
                if any(np.linalg.norm(q - r_) < 0.4 for r_ in self.solid_rej):
                    continue
                if sum(np.linalg.norm(q - w) < 0.6 for w in self.visited) >= 2:     # 한 윤곽은 두 번까지 (두 면을 하나씩 정면으로)
                    continue
                cand.append((q, views))
            if not cand or self.grid is None:
                return False
            q, views = min(cand, key=lambda c: float(np.linalg.norm(c[0] - np.array(p[:2]))))
        else:
            if not cands or self.grid is None:
                return False
            q, views = np.asarray(cands[0][0], float), list(cands[0][1])
        # 같은 윤곽의 다른 기록들이 낸 정면 자리도 모음 (스캔마다 본 면이 다를 수 있음)
        views = views + [v for qq, _t, vs in self.pend if np.linalg.norm(qq - q) < 0.3 for v in vs]
        self.visited.append(q)
        occ = self.grid.occupied() | rect_mask(self.grid.v.shape, self.grid.o, self.grid.res, self.geo_rects())
        dist = free_dist_cells(~occ) * self.grid.res
        n = occ.shape[0]
        v0 = np.array(p[:2]) - q
        b0 = math.atan2(v0[1], v0[0])
        d0 = float(np.linalg.norm(v0))
        clear = float(G.get('clear_rot_m', 0.25)) + 0.05

        def usable(vp):
            # 이미 가 본 보는 자리·지금 자리(0.3 m 안)는 같은 각도로 또 보는 것이라 안 씀
            if np.linalg.norm(vp - np.array(p[:2])) < 0.3 or any(np.linalg.norm(vp - w) < 0.35 for w in self.visited_vp):
                return False
            c = np.clip(np.floor((vp - self.grid.o) / self.grid.res).astype(int), 0, n - 1)
            return dist[c[0], c[1]] >= clear
        opts = []
        # 1) 본 면을 정면으로 보는 자리. 보인 길이가 식기함 짧은 변(40 + tol) 보다 길면 긴 변(60 ~ 식탁 61, 정면으로 봐도 애매)이라
        #    짧은 변일 수 있는 면을 먼저, 그 안에서는 가까운 것부터 (고정 배치 구역 안이면 긴 변도 구역으로 가르므로 가까운 것부터)
        hs = self.spec['holder']
        short = min(float(x) for x in hs['size']) + float(hs.get('tol_m', 0.03))
        zoned = cands is not None
        for vp, seen in views:
            if usable(vp):
                # 같은 면(보는 자리 0.4 m 안)을 다른 스캔에서 더 길게 봤으면 그 길이로 (한 장에서는 짧은 변처럼 보여도 긴 변일 수 있음)
                face_max = max(sn for v2, sn in views if np.linalg.norm(v2 - vp) < 0.4)
                opts.append(((0, (face_max > short) and not zoned, float(np.linalg.norm(vp - np.array(p[:2])))), vp))
        # 2) 면을 모르면 둘레에서. 11/19 실물: 예전에는 '지금 방향(db 0)·같은 거리' 후보가 이동 0.02 m 로 가장 싸게 뽑혀
        #    같은 각도로 다시 봤다 -> 보는 방향이 바뀌는 ±45°·±90° 만, 같은 방향은 지금보다 확실히 가까울 때(0.7 배)만
        for db in (math.radians(45), -math.radians(45), math.radians(90), -math.radians(90), 0.0):
            for R in (float(G.get('view_m', 1.3)), 1.0, 1.6):
                if db == 0.0 and R > 0.7 * d0:
                    continue
                vp = q + R * np.array([math.cos(b0 + db), math.sin(b0 + db)])
                if usable(vp):
                    opts.append(((1, False, float(np.linalg.norm(vp - np.array(p[:2])))), vp))
                    break
        if not opts:
            return False
        opts.sort(key=lambda o: o[0])
        for k_try, (_cost, vp) in enumerate(opts[:3]):
            self.visited_vp.append(vp)
            yaw = math.atan2(q[1] - vp[1], q[0] - vp[0])
            self.log('  못 가린 윤곽 (%.2f, %.2f) -> 옆 (%.2f, %.2f) 에서 다른 변을 봄%s' % (q[0], q[1], vp[0], vp[1], '' if not k_try else ' (다른 보는 자리)'))
            self.event('visit_pending', target=q.tolist(), view=vp.tolist())
            old_bg = self.bg_stop
            self.bg_stop = bool(self.search_kind)
            try:
                self.geo_drive((vp[0], vp[1], yaw), final_yaw=False)
                if not self.blocked(0.0, 0.3):            # 그 윤곽 쪽으로 돌아봄 (돌 자리가 없으면 그대로 봄: 라이다는 ±110°)
                    self._guarded(self.rotate_to, yaw, None)
            except Abort as e:
                if '후보' in str(e):
                    self.log('  가는 중 %s' % e)
                    bh = self.bg_found(kind)
                    if bh is not None:
                        self.bg_tried.append((time.time(), np.asarray(bh, float)))
                        if not self.blocked(0.0, 0.3):
                            p_ = self.pose()
                            try:
                                self._guarded(self.rotate_to, math.atan2(bh[1] - p_[1], bh[0] - p_[0]), None)
                            except Abort:
                                pass
                    return True
                if not isinstance(e, NoPath) and '막힘' not in str(e) and '진행 없음' not in str(e) and '시간 초과' not in str(e):
                    raise
                self.log('  보는 자리로 못 감: %s' % e)
                self.event('view_replan', view=vp.tolist(), why=str(e))
                continue
            finally:
                self.bg_stop = old_bg
            return True
        return False

    def geo_drive(self, goal, near_to=None, final_yaw=True):
        """지역 지도(라이다로 본 의자·책상·사람 + 등록한 가구 모델) 위에서 길을 골라 경유점으로 이동.
        꺾는 점은 제자리 회전 반지름 넘게 비어 있는 곳만 고른다. 가다가 막히면 몇 초 기다렸다가(사람은 지나감) 지도로 다른 길.
        지금 자리가 돌 수 없는 곳이면 먼저 지금 방향으로 곧게 돌 수 있는 곳까지 간다."""
        if self.nav2 is not None and self.live:
            return self.nav2.drive(goal, near_to=near_to, final_yaw=final_yaw)   # nav.backend: nav2 (길·장애물 피하기는 Nav2)
        if not self.geo_on() or self.grid is None or not self.live:
            self.drive_to(goal, near_to=near_to, final_yaw=final_yaw)
            return
        G = self.c['geom']
        # 길 여유 = 장애물 검사 반지름 + 지도 칸 크기 (칸 안 어디에 점이 있는지 모르므로). 이보다 작으면 길을 따라가다 장애물 정지에 걸린다
        res = self.grid.res
        r_body = max(float(G.get('clear_body_m', 0.15)), float(self.c['corridor_half_m']) + res + 0.01)
        r_rot = max(float(G.get('clear_rot_m', 0.25)), self.rot_clear() + res + 0.03)
        last = None
        waited = False
        self._last_rot_block = None
        for attempt in range(2 * int(G.get('replan_max', 6))):
            if attempt == int(G.get('replan_max', 6)):
                if waited or last is None or not self._wait_people():
                    break
                waited = True
            self.map_update(force=True)
            occ = self.grid.occupied() | rect_mask(self.grid.v.shape, self.grid.o, self.grid.res, self.geo_rects())
            p = self.pose()
            old = self.wait_s
            self.wait_s = float(G.get('blocked_short_s', 4.0))
            try:
                self.escape_to_turn(occ, r_rot)
            except Abort as e:
                if '막힘' not in str(e) or isinstance(e, NoPath):
                    raise
                self.log('  돌 곳으로 가다 막힘 -> 그대로 길 고르기')
            finally:
                self.wait_s = old
            p = self.pose()
            path = plan_grid(occ, self.grid.o, self.grid.res, p[:2], goal[:2], r_body, r_rot)
            if path is None and len(goal) > 2:
                # 도착 칸이 막혔으면 (의자·사람 자국) 같은 줄로 조금 뒤 (최대 0.4 m) 를 도착점으로: 줄 맞추는 곳은 뒤로 물러나도 같은 줄
                for back in (0.1, 0.2, 0.3, 0.4):
                    g2 = compose(goal, (-back, 0.0, 0.0))
                    path = plan_grid(occ, self.grid.o, self.grid.res, p[:2], g2[:2], r_body, r_rot)
                    if path is not None:
                        self.log('  도착 칸이 막힘 -> 같은 줄 %.1f m 뒤로' % back)
                        goal = g2
                        break
            if path is None:
                # 오래 다시 안 본 지도 칸 (geom.plan_age_s 넘게 빔 끝이 다시 안 찍힘: 지나간 사람 자국이 가구 뒤 등 빔이 안 지나가는 곳에
                # 남은 것) 을 빼고 다시 고름 (11/23 Webots: 식탁 출발점 둘레 자국으로 '지도에서 길이 없음' -> 수저를 든 채 실행 중단).
                # 등록 가구는 그대로, 가는 동안 장애물 정지·막힘 다른 길은 그대로 (지금 라이다로 봄)
                age = float(G.get('plan_age_s', 30.0))
                stale = self.grid.occupied() & (time.time() - self.grid.t_hit > age)
                if stale.any():
                    occ2 = occ & ~stale
                    gl = goal
                    path = plan_grid(occ2, self.grid.o, self.grid.res, p[:2], gl[:2], r_body, r_rot)
                    if path is None and len(goal) > 2:
                        for back in (0.1, 0.2, 0.3, 0.4):
                            g2 = compose(goal, (-back, 0.0, 0.0))
                            path = plan_grid(occ2, self.grid.o, self.grid.res, p[:2], g2[:2], r_body, r_rot)
                            if path is not None:
                                gl = g2
                                break
                    if path is not None:
                        self.log('  %.0f s 넘게 다시 안 본 지도 칸 %d 개 (지나간 사람 자국 등) 를 빼니 길이 있음 -> 그 길로 (가며 라이다로 다시 봄)' % (
                            age, int(stale.sum())))
                        goal = gl
                        self.grid.v[stale] = 0
            if path is None:
                dist = free_dist_cells(~occ) * self.grid.res
                n = occ.shape[0]
                cl = lambda q: float(dist[tuple(np.clip(np.floor((np.asarray(q[:2]) - self.grid.o) / self.grid.res).astype(int), 0, n - 1))])
                raise NoPath('지도에서 길이 없음 (%.2f, %.2f) -> (%.2f, %.2f), 장애물까지 출발 %.2f m 도착 %.2f m' % (
                    p[0], p[1], goal[0], goal[1], cl(p), cl(goal)))
            if len(path) > 1:
                self.log('  지도 길: 경유점 %s' % ', '.join('(%.2f, %.2f)' % w for w in path[:-1]))
            self.cur_path = [tuple(p[:2])] + [tuple(w) for w in path]
            g3 = tuple(goal[:3]) if len(goal) > 2 else (goal[0], goal[1], 0.0)
            keep = self.cur_goal is not None and math.hypot(self.cur_goal[1][0] - g3[0], self.cur_goal[1][1] - g3[1]) < 2.0
            self.cur_goal = (self.cur_goal[0] if keep else '', self.cur_goal[1] if keep else g3)
            self.pub_scene()
            old = self.wait_s
            self.wait_s = float(G.get('blocked_short_s', 4.0))
            try:
                for w in path[:-1]:
                    self._turn_spot = True             # 경유점 = 돌 자리: 가는 동안 그 둘레에 새 점 (사람) 이 들어오면 멈춤 (_blocked)
                    try:
                        self.drive_to((w[0], w[1], 0.0), final_yaw=False)
                    finally:
                        self._turn_spot = False
                    self.geo_look(quiet=True)          # 경유점마다 가구로 자세를 고친다
                self.drive_to(goal, near_to=near_to, final_yaw=final_yaw)
                return
            except Abort as e:
                if '막힘이' not in str(e) or isinstance(e, NoPath):
                    raise
                last = e
                if '깊이' in str(e):
                    self.mark_depth_block(str(e))
                if '회전' in str(e):
                    # 같은 자리에서 회전이 또 막히면 (11/22 Webots f: 같은 +37° 회전이 12 번 막힘, escape_rotation 의 양쪽 90° 검사는 비었다고 해서
                    # 한 번도 안 옮김) 검사 없이 먼저 곧게 옮긴다
                    pq = self.pose()
                    again = self._last_rot_block is not None and math.hypot(pq[0] - self._last_rot_block[0], pq[1] - self._last_rot_block[1]) < 0.06
                    self._last_rot_block = pq[:2]
                    self.escape_rotation(force=again)
                else:
                    self._last_rot_block = None
                self.log('  막힘 -> 지도에 넣고 다른 길 (%d)' % (attempt + 1))
                self.event('replan', why=str(e))
            finally:
                self.wait_s = old
        # 다시 고르기를 다 써도 막힘 = 이 목표로는 지금 길이 없음 -> NoPath (부르는 쪽이 자리 실패·다른 옆면·다음 물건으로 처리).
        # 예전에는 막힘 Abort 그대로 올라가 실행 전체가 '중단' (11/22 Webots 배치 f: 비슷한 물체 사이 출발점에서 돌 곳이 없어 1 물건 때문에 전체 중단)
        if last is not None:
            raise NoPath('지도 길을 %d 번 다시 골라도 막힘: %s' % (attempt + 1, last))
        raise Abort('길 다시 고르기 횟수 넘음')

    def _wait_people(self):
        """지도 길 다시 고르기를 다 써도 막힘 (11/22 Webots: 사람이 LIMO 바로 옆에 서서 회전 반지름 안 -> 6 번 다시 골라도 몇 초 만에 실행 전체 중단):
        몸 둘레 (회전 원·앞 통로) 막은 점이 등록 가구가 아니면 (사람·옮겨질 것) blocked_max_s 까지 비기를 기다린다. 비었으면 True (다시 고르기 한 번 더)."""
        if self.block_is_furniture(0.0, 0.3) and self.block_is_furniture(0.05, 0.0):
            return False
        lim = float(self.c.get('blocked_max_s', 40.0))
        self.log('  다른 길을 다 골라도 막힘 -> 가구가 아니므로 비킬 때까지 기다림 (최대 %.0f s)' % lim)
        self.say('blocked')
        t0 = time.time()
        while time.time() - t0 < lim:
            self.check_stop()
            time.sleep(0.3)
            if not len(self.block_points(0.0, 0.3)) or not len(self.block_points(0.05, 0.0)):
                self.wait_total += time.time() - t0
                self.log('  비었음 (%.0f s) -> 길 다시 고르기' % (time.time() - t0))
                if self.grid is not None:
                    self.map_update(force=True)
                return True
        return False

    def escape_rotation(self, force=False):
        """제자리 회전이 라이다 점에 막힘 (지도로는 돌 곳이 있다고 나왔는데 몸 둘레에 점: 의자 다리·옆 물체·쥔 물체만큼 커진 회전 원).
        다시 골라도 같은 자리에서 돌려 해서 12 번을 다 썼다 (11/22 Webots) -> 지금 방향으로 앞 (0.1~0.3 m) 또는 뒤 (max_reverse_m) 로
        회전 원이 빌 때까지 곧게 옮긴 뒤 다시 고른다. 회전 검사는 몸 둘레 라이다 그대로."""
        p0 = self.pose()

        def rot_free():
            keep = self._rot_left
            try:
                ok_ = True
                for a_ in (math.radians(90), -math.radians(90)):      # 막힌 회전은 대개 수십 도: 양쪽 90° 쓸기가 비어야 '돌 곳'
                    self._rot_left = a_
                    ok_ = ok_ and not self.blocked(0.0, math.copysign(0.3, a_))
                return ok_
            finally:
                self._rot_left = keep
        for dx in (0.1, 0.2, 0.3, -float(self.c['max_reverse_m'])):
            if not force and rot_free():
                return True
            if force:
                self.log('  같은 자리에서 회전이 또 막힘 -> 검사 없이 곧게 옮겨 봄')
            force = False
            tgt = compose(p0, (dx, 0.0, 0.0))[:2]
            try:
                self._guarded(self.straight_to, tgt, p0[2], None, dx < 0)
            except Abort as e_:
                self.log('  돌 곳 찾아 %+.1f m 못 감: %s' % (dx, e_))
                continue
            self.log('  회전이 막혀 곧게 %+.2f m 옮김 -> 돌 곳 다시 봄' % dx)
        return rot_free()

    def mark_depth_block(self, why):
        """깊이 카메라로만 본 막힘 (라이다 높이 밖: 의자 앉는 판·낮은 다리·너무 가까운 상자) 을 지역 지도에 넣는다. 지역 지도는 라이다만 넣어서
        (11/22 Webots '비슷한 물체': 앞 가운데 깊이 빈칸으로 12 번 막혔는데 다시 고른 길이 매번 같아 실행 전체 중단) 다른 길이 안 나왔다.
        막힌 거리 (메시지의 '앞 X m', 없으면 몸 앞 0.15 m) 에 폭 0.3 m 띠를 막힌 칸으로."""
        g = self.grid
        if g is None:
            return
        m_ = re.search(r'앞 ([0-9.]+) m', why)
        d = float(m_.group(1)) if m_ and '빈칸' not in why and '비어' not in why else float(self.c['body_front_m']) + 0.15
        p = self.pose()
        pts = np.array([compose(p, (d + dx, dy, 0.0))[:2] for dx in (0.0, 0.05, 0.10) for dy in np.linspace(-0.15, 0.15, 7)])
        c = g.cells(pts)
        g.v[c[:, 0], c[:, 1]] = 8
        g.hits[c[:, 0], c[:, 1]] += 5
        g.t_hit[c[:, 0], c[:, 1]] = time.time()
        self.log('  깊이로만 본 막힘을 지역 지도에 넣음 (몸 가운데 앞 %.2f m, 폭 0.3 m)' % d)

    def escape_to_turn(self, occ, r_rot):
        """지금 자리가 제자리 회전 반지름 안에 막힌 칸이 있으면: 지금 방향 앞(최대 0.8 m)으로 회전할 수 있는 첫 곳까지 곧게 간다."""
        g = self.grid
        dist = free_dist_cells(~occ) * g.res
        n = occ.shape[0]

        def dd(q):
            c = np.clip(np.floor((np.asarray(q) - g.o) / g.res).astype(int), 0, n - 1)
            return float(dist[c[0], c[1]])
        p = self.pose()
        if dd(p[:2]) >= r_rot and not self.blocked(0.0, 0.3):
            return
        for s_ in np.arange(0.1, 1.21, 0.05):
            q = compose(p, (s_, 0.0, 0.0))[:2]
            if dd(q) < 0.12:
                break
            if dd(q) >= r_rot + 0.03:
                self.log('  지금 자리는 돌 곳이 좁음 (지도) -> 앞으로 %.2f m 간 뒤 회전' % s_)
                self._guarded(self.straight_to, q, p[2], None)
                return
        # 앞이 안 되면 뒤로 (최대 max_reverse_m): 뒤는 라이다가 안 보이므로 지도에서 '비어 있음을 본' 칸으로만
        def seen_free(q):
            c = np.clip(np.floor((np.asarray(q) - g.o) / g.res).astype(int), 0, n - 1)
            return bool(g.seen[c[0], c[1]]) and not occ[c[0], c[1]]
        for s_ in np.arange(0.05, float(self.c['max_reverse_m']) + 1e-6, 0.05):
            q = compose(p, (-s_ - 0.16, 0.0, 0.0))[:2]          # 몸 뒤 끝이 지나갈 칸
            if not seen_free(q) or dd(compose(p, (-s_, 0.0, 0.0))[:2]) < 0.12:
                break
            if dd(compose(p, (-s_, 0.0, 0.0))[:2]) >= r_rot + 0.03:
                self.log('  지금 자리는 돌 곳이 좁음 (지도) -> 뒤로 %.2f m (지도에서 본 빈 칸) 간 뒤 회전' % s_)
                self._guarded(self.straight_to, compose(p, (-s_, 0.0, 0.0))[:2], p[2], None, True)
                return

    # ---- 크기로 등록한 물체 옆 평행 주차 (가르치지 않음)
    def side_line(self, name, n=7):
        """지금 옆 곧은 면 (판 긴 변) 여러 장 가운데값 {'phi', 'd', 'n'} 또는 None. 판 옆에 바짝 서면 면 앞뒤 끝은 시야 밖·비스듬해
        길이는 못 재지만 방향과 간격은 정확하다 (11/18 실측 scan14~16)."""
        b = base_name(name)
        g = (self.eg(b) or {})
        s = -1.0 if g.get('side', 'right') == 'right' else 1.0
        want = 0.11 + self.side_gap(b)
        fs = []
        for k_scan in range(2 * n):
            # 다리만 보이는 장 (상판 아래) 은 판 옆에 바짝 서면 앞 다리 하나만 시야 안이라 옆면을 못 잰다 -> 상판이 보인 장이 3 장 모이도록
            # n 장 넘게 (최대 2n) 본다. 예전 7 장 고정: 가짜 세상 (장마다 50 % 다리만) 에서 잘 선 뒤에도 1 장만 남아 '옆면이 안 보임' 으로 놓기 거절
            if k_scan >= n and len([e for e in fs if abs(math.degrees(e['phi'])) < 15.0 and not e.get('legs')]) >= 3:
                break
            sr = self.io.scan_raw()
            if sr is not None:
                a, r = sr
                ok = np.isfinite(r) & (r > 0.05) & (r < 1.6)
                pts = np.stack([self.c['lidar_x'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
                # 나란히 선 판 옆면만 찾는다 (15° 안: 넓게 찾으면 판 앞 끝면·다리끼리 이은 비스듬한 선이 점이 더 많아 뽑혀 버려졌다,
                # 가짜 세상 7 장 중 1 장만 남아 '옆면이 안 보임'). 끊긴 곳 0.6 m: 다리만 보이는 장의 다리 둘 (0.5~0.55 m 떨어짐) 을 한 직선으로
                e = fit_edge(pts, side=s, d_range=(max(0.05, want - 0.15), want + 0.2), max_deg=15.0, gap=0.6)
                if e is not None and e['n'] >= 6 and edge_extent(e) >= 0.15:
                    # 스커트 없는 상자 상판 + 종이컵 다리 (11/19 오후): 라이다 평면이 상판 아래 끝 근처라 어떤 장은 상판 면 대신 그 아래
                    # 다리 줄이 보인다. 다리 줄 = 점이 다리 덩어리 둘로 끊김 (사이 0.15 m 넘게 빔) -> 다리 바깥면은 상판 면보다
                    # (상판 - 다리 간격)/2 - 컵 반지름 만큼 안쪽이므로 그만큼 빼서 상판 면 거리로 (예전: 두 줄이 섞여 간격 5.4 cm 로 잼)
                    u_ = np.array([math.cos(e['phi']), math.sin(e['phi'])])
                    n_ = np.array([-u_[1], u_[0]])
                    on = pts[np.abs(pts @ n_ - e['d']) < 0.02]
                    al = np.sort(on @ u_)
                    kind = self.kind_of(name)
                    ks = self.spec.get(kind) or {}
                    if len(al) >= 4 and float(np.max(np.diff(al))) > 0.15 and ks.get('legs'):
                        inset = (min(ks['size']) - min(ks['legs'])) / 2 - float(self.spec['holder'].get('leg_r', 0.029))
                        e = dict(e, d=e['d'] - s * inset, legs=True)
                    fs.append(e)
                else:
                    # 다리만 보이는 장 (상판 아래, 가짜 세상 장마다 50 %): 다리 둘은 0.5 m 떨어진 짧은 호 둘이라 직선 맞추기가 끊긴 곳에서 나뉘어
                    # 거의 늘 실패한다 -> 다리 직사각형 + 등록 크기로 옆면 (side_measure 와 같은 방법). 예전에는 이런 장을 버려 7 장 중 상판이
                    # 보인 장이 1 장 이하면 잘 선 뒤에도 '직선(식탁 옆면)이 안 보임' 으로 놓기를 거절했다 (가짜 세상 고정 배치 6 번 중 2 번)
                    reg = self.reg.get(self.reg_key_of(name))
                    lr = self.legs_side_edge(name, a, r, s, reg) if reg is not None else None
                    if lr is not None and abs(abs(lr['d']) - want) < 0.2:
                        fs.append({'phi': lr['phi'], 'd': lr['d'], 'n': lr['n'], 'rect': True})
            time.sleep(0.1)
        fs = [e for e in fs if abs(math.degrees(e['phi'])) < 15.0]     # 나란히 선 판 옆면: 크게 비스듬한 선은 다리끼리 이은 대각선 등
        box = [e for e in fs if not e.get('legs') and not e.get('rect')]
        rect = [e for e in fs if e.get('rect')]
        if len(box) >= 2:
            fs = box                          # 상판 면이 보인 장이 있으면 그것만 (다리 줄은 상판 면이 안 보일 때만)
        elif len(box) + len(rect) >= 2:
            fs = box + rect                   # 상판 면 + 다리 직사각형 (다리 줄 직선은 상판 면과 1~1.5 cm 다를 수 있어 뺌)
        if len(fs) < 2:
            return None
        return {'phi': float(np.median([e['phi'] for e in fs])), 'd': float(np.median([e['d'] for e in fs])), 'n': len(fs), 's': s,
                'want': want}

    def park_geo(self, name):
        """등록한 식기함·식탁 옆 평행 주차 (두 단계, 판 옆에서는 곧게만):
        1) 자리 뒤 approach m 의 같은 줄(#pre)로 (등록한 물체를 피하는 경유점) -> 그 자리에서 물체 윤곽(앞 끝면·모서리)으로
           LIMO 자세를 고치며 줄 맞추기 (좌우 1 cm, 1.5°). 여기는 판 앞이라 회전·비스듬히 옮기기 허용.
        2) 그 줄로 곧게 들어가기 (odom 닫힌 고리, 좌우 안 고침).
        3) 옆 곧은 면으로 간격·각도 확인: 간격 gap ± park_ok, 각도 ± park_ok -> 아니면 실패 (빠졌다가 다시).
        앞뒤는 줄 맞춘 곳부터 odom (1 m 에 약 3 cm) -> 물건 자리 ±6 cm 는 손목 화면 맞추기가 고친다."""
        b = base_name(name)
        kind = self.kind_of(name)
        g = (self.eg(b) or {})
        t = time.time()
        look_m = float(self.st_look.get(b) or ((self.c['geom'].get('look_m') or {}).get(kind)) or self.approach(b))

        def lane():
            sp_ = self.station_pose(name)
            return sp_, compose(sp_, (-look_m, 0.0, 0.0))
        sp, pre = lane()
        self.at_board = False
        _pend = (self.cf_state.get(b) or {}).get('pend')
        self.cf_state[b] = {'n': 0, 'pend': _pend}   # 주차마다 처음부터 (첫 보정은 크게 고쳐도 됨). 지난 시도의 '다른 값' 은 남겨 다음과 비교
        if b in self.bad_seats:
            self.say('check')
            return self._fail_park(name, '들어갈 줄이 다른 가구에 막힘 (가구 사이가 좁은 배치) -> 가구를 0.8 m 넘게 띄워 주세요', t)
        self.log('== %s 로 이동 (%s 등록 위치로 계산한 자리, 뒤 %.2f m 의 같은 줄에서 앞 끝면을 정면으로 보고 들어감)' % (name, gd.NAME[kind], look_m))
        self.cur_goal = (name, tuple(sp))
        self.pub_scene()
        try:
            self.geo_drive(pre, near_to=sp)
        except NoPath as e:
            return self._fail_park(name, str(e), t)
        self.tm_move = time.time() - t                 # 단계별 시간: 줄 맞추는 곳까지 이동
        # 1) 줄 맞추는 곳: 판 앞 끝면 모서리로 '줄(lane)' 기준만 잰다. 예전처럼 4~9 cm 를 회전 -> 짧은 직진 -> 회전으로 옆으로
        #    옮기려 하지 않는다: 차동 구동(옆으로 못 감)은 짧은 거리 옆 이동에 큰 회전 두 번이 들고, 회전 오차·늦음이 그대로 좌우·각도
        #    오차가 되어 부호를 바꿔 가며 진동했다 (11/19 18:59 Nav2 실물: 좌우 -8.8 -> +3.2 -> -4.5 -> +5.5 cm, 각도 ±6°, 모서리 값은 0.3 cm 안).
        #    좌우는 아래 2) 3) 에서 앞으로 가며 방향으로 고친다 (follow_line).
        ok = False
        for k in range(3):
            if kind not in self.geo_look(n=4, quiet=True):
                if not self.live:
                    self.log('  [DRY] 줄 맞추는 곳에서 %s 윤곽 확인 예정' % gd.NAME[kind])
                    ok = True
                    break
                rr = self.reg.get(self.reg_key_of(name)) or {}
                if not rr.get('verified'):
                    rr['gone_checked'] = True        # 다음 시도 전에 맵 위치를 버리고 찾는다 (go_station)
                    return self._fail_park(name, '줄 맞추는 곳에서 %s 윤곽이 안 보임' % gd.NAME[kind], t)
                self.log('  줄 맞추는 곳에서 끝면이 안 보임 (가려짐?) -> 확인한 등록 위치로 계속, 판 앞에서 모서리로 다시 잼')
            self.track_hint()
            self.corner_fix(name)
            sp, pre = lane()
            e = compose(inv(pre), self.pose())
            self.log('  줄 맞추는 곳 %d: 줄에서 앞뒤 %+.1f cm, 좌우 %+.1f cm, %+.1f°' % (k + 1, 100 * e[0], 100 * e[1], math.degrees(e[2])))
            if math.hypot(e[0], e[1]) > 0.3 or abs(math.degrees(e[2])) > 60:
                self.geo_drive(pre, near_to=sp)          # 크게 어긋남 (등록 위치가 고쳐짐): 지도 길로 다시 가서 다시 잼
                continue
            ok = True
            break
        if not ok:
            return self._fail_park(name, '줄 맞추는 곳에 3 번 안에 못 섬', t)
        if not self.live:
            self.results.append({'stage': 'park_' + name, 'ok': None, 'dry': True})
            return True
        # 2) 좌우·각도가 크면 지금 방향 그대로 뒤로 물러나 (lane.back_m) 앞으로 갈 거리를 늘린 뒤 S 자로 줄에 붙는다
        L_ = self.c.get('lane_follow') or {}
        if abs(e[1]) > float(L_.get('back_side_m', 0.05)) or abs(math.degrees(e[2])) > float(L_.get('back_yaw_deg', 20.0)):
            bm = float(L_.get('back_m', 0.35))
            p0 = self.pose()
            self.log('  줄에서 좌우 %+.1f cm, %+.1f° 로 큼 -> 지금 방향으로 %.2f m 물러나 S 자로 다시 붙음' % (100 * e[1], math.degrees(e[2]), bm))
            try:
                self._guarded(self.straight_to, compose(p0, (-bm, 0.0, 0.0))[:2], p0[2], sp, True)
            except Abort as e_:
                if '막힘' not in str(e_):
                    raise
                self.log('  뒤가 막혀 물러나기 못 함 (%s) -> 그 자리에서 붙음' % e_)
            if abs(math.degrees(e[2])) > 45:      # 줄과 크게 비스듬: 제자리에서 줄 방향 쪽으로 반만 돌고 (판 앞 넓은 곳) 앞으로 붙음
                self._guarded(self.rotate_to, la.wrap(sp[2] + 0.5 * la.wrap(self.pose()[2] - sp[2])), sp)
        if not self.live:
            self.results.append({'stage': 'park_' + name, 'ok': None, 'dry': True})
            return True
        # 2) 판 앞 두 점 (near_m + 0.35, near_m 뒤, 아직 판 옆 아님) 으로: 점을 향해 조금 비스듬히 가며 좌우를 고치고 (1~3°),
        #    점마다 판 모서리로 다시 잰다 (가까울수록 정확, odom 은 1 m 에 약 3 cm 틀림). 그 뒤 곧게 들어감
        near_m = float(((self.c['geom'].get('near_m') or {}).get(kind)) or 0.0)
        if near_m > 0.0:
            for nm in [x for x in (near_m + 0.35, near_m) if x < look_m - 0.05]:      # 줄 맞추는 곳보다 앞 점만
                # 판 끝 모서리가 통로(±0.13) 경계에 걸린다 (간격 3 cm 줄) -> 그 면 바깥 점은 장애물에서 뺌 (곧게 들어갈 때와 같은 규칙)
                self.side_wall = (-1.0 if g.get('side', 'right') == 'right' else 1.0, 0.11 + float(g.get('gap_m', 0.03)))
                try:
                    self._guarded(self.follow_line, sp, -nm, sp)
                finally:
                    self.side_wall = None
                self._cf_jump = None
                if self.corner_fix(name) is not None:
                    sp = self.station_pose(name)
                e = compose(inv(compose(sp, (-nm, 0.0, 0.0))), self.pose())
                self.log('  판 앞 %.2f m: 줄에서 앞뒤 %+.1f cm, 좌우 %+.1f cm, %+.1f°' % (nm, 100 * e[0], 100 * e[1], math.degrees(e[2])))
                if nm == near_m and self._cf_jump is not None:
                    # 판 끝 바로 앞 마지막 점에서도 모서리 값이 뜀 = 지금 기준(등록 위치·자세)과 판이 맞지 않음. 버린 값이 맞을 수도 있다
                    # (11/19 16:05 실물: 버린 뒤 그대로 들어가다 판 모서리가 몸 안쪽 약 5 cm 라 정지 -> 중단, 본체 사진). 그 기준으로
                    # 판 옆에 들어가지 않고 이번 주차를 실패로 -> 빠졌다가 줄 맞추는 곳부터 다시 (다시 잴 때 첫 값은 받음)
                    return self._fail_park(name, '판 앞 %.2f m 에서 모서리 값이 %.1f cm 뜀 (기준과 판이 안 맞음) -> 들어가지 않고 줄 맞추는 곳부터 다시' % (
                        nm, 100 * self._cf_jump[1]), t)
            # 마지막 점(판 끝 바로 앞)에서 잰 좌우·각도가 크면 고치고 들어간다: 들어가기는 좌우를 안 고치므로 여기서 틀린 만큼 판 옆에서
            # 판 끝·모델 점에 걸린다 (11/19 재현 씨앗 77: 좌우 -5.7 cm 로 들어가다 막힘 -> 중단). 판 옆 아님 = 회전 허용.
            sp = self.line_fix(name, sp, near_m)
        self.side_wall = (-1.0 if g.get('side', 'right') == 'right' else 1.0, 0.11 + float(g.get('gap_m', 0.03)))
        self.at_board, self.board_at = True, name
        try:
            # 자리 0.15 m 앞에서 멈춰 판 옆면의 먼 쪽 끝(앞 모서리)을 재고 그 기준으로 마지막을 간다 (odom 은 0.15 m 만)
            self.entry_guard = True
            try:
                self._guarded(self.straight_to, compose(sp, (-0.15, 0.0, 0.0))[:2], sp[2], sp, False, 0.005)
            except SideTooClose as e_:
                return self._fail_park(name, '%s (빠졌다가 다시)' % e_, t)
            finally:
                self.entry_guard = False
            if self.front_fix(name):
                sp = self.station_pose(name)
            # 마지막 0.15 m: 정지 허용 5 -> 3 mm (늘 목표 앞에서 멈춰 앞뒤가 짧던 몫을 줄임, 목표 ± 1 cm)
            self.entry_guard = True
            try:
                self._guarded(self.straight_to, sp[:2], sp[2], sp, False, 0.003)
            except SideTooClose as e_:
                return self._fail_park(name, '%s (빠졌다가 다시)' % e_, t)
            finally:
                self.entry_guard = False
        finally:
            self.side_wall = None
        # 3) 옆 곧은 면으로 확인 (간격·각도). 맞으면 그 값으로 LIMO 자세의 좌우·방향을 고친다
        L = self.side_line(name)
        e = compose(inv(sp), self.pose())
        if L is None:
            return self._fail_park(name, '판 옆 곧은 면이 안 보임', t)
        gap = abs(L['d']) - 0.11
        use_lidar = True
        sw_ = (-1.0 if g.get('side', 'right') == 'right' else 1.0, 0.11 + float(g.get('gap_m', 0.03)))
        keep_sw, self.side_wall = self.side_wall, sw_
        try:
            ms = self.model_side(sw_[0], -0.161, 0.161)
        finally:
            self.side_wall = keep_sw
        if ms is not None and abs((ms[0] - 0.11) - gap) > 0.03:
            # 옆에서 본 라이다 직선이 등록 상판과 3 cm 넘게 다름 = 다른 특징 (상판 아래 다리 줄 등). 간격 판정은 상판 기준(등록)과
            # 라이다 중 가까운 쪽, LIMO 자세는 이 직선으로 안 고침 (19:13 실물·가짜 세상 '가까이서는 다리': 직선 기준으로 8 cm 더 붙어 닿음)
            self.log('  옆면: 라이다 직선 간격 %.1f cm 가 등록 상판 기준 %.1f cm 와 다름 -> 다른 특징으로 보고 상판 기준 사용' % (100 * gap, 100 * (ms[0] - 0.11)))
            gap = min(gap, ms[0] - 0.11)
            L = dict(L, phi=ms[1], d=L['s'] * (gap + 0.11))
            use_lidar = False
        err = {'fwd_m': e[0], 'left_m': L['s'] * (L['want'] - abs(L['d'])), 'turn_deg': -math.degrees(L['phi'])}
        self.note_exit_geo(name)
        bad = []
        PK = self.c['park_ok']
        gmin_, gmax_ = [float(x) for x in PK.get('gap_range_m', [0.005, 0.08])]
        if not (gmin_ <= gap <= gmax_):
            bad.append('간격 %.1f cm (허용 %.1f~%.1f, 목표 %.1f)' % (100 * gap, 100 * gmin_, 100 * gmax_, 100 * float(g.get('gap_m', 0.03))))
        if abs(math.degrees(L['phi'])) > float(PK['yaw_deg']):
            bad.append('면과 %.1f°' % math.degrees(L['phi']))
        if abs(e[0]) > float(PK.get('fwd_m', 0.05)):
            bad.append('앞뒤 %.1f cm' % (100 * e[0]))
        self.log('  옆면: 간격 %.1f cm, 면 각도 %+.1f°, 앞뒤 (odom) %+.1f cm' % (100 * gap, math.degrees(L['phi']), 100 * e[0]))
        if bad:
            # 옆면 간격은 사실 -> 다시 주차할 때 그만큼 자리를 판 쪽/바깥으로 옮긴다
            s_ = -1.0 if g.get('side', 'right') == 'right' else 1.0
            o = self.st_learn.get(b, (0.0, 0.0))
            self.st_learn[b] = (o[0], o[1] + s_ * (gap - float(g.get('gap_m', 0.03))))
            self.log('  다음 주차는 자리를 좌우 %+.1f cm 옮김 (옆면으로 잰 간격)' % (100 * self.st_learn[b][1]))
            return self._fail_park(name, ', '.join(bad), t)
        # 면은 사실 -> 자리 기준 좌우·방향을 면 값으로 (앞뒤는 odom 그대로). 다른 특징이면 안 고침
        if use_lidar:
            self.set_anchor_pose(compose(sp, (e[0], err['left_m'], -L['phi'])))
        self.unc_set(0.02, 0.5)                     # 판 옆면으로 좌우·방향 확인 (앞뒤는 odom 이지만 짧음)
        if kind == 'table' and self.reg.get(self.reg_key_of(name)):
            self.reg[self.reg_key_of(name)]['used'] = True       # 이 식탁 번호는 이제 안 바꿈
            self.lock_seats(self.reg_key_of(name))
        getattr(self.io, 'parked', lambda n: None)(name)
        res = {'stage': 'park_' + name, 'ok': True, 's': round(time.time() - t, 1), 'err': err, 'gap_cm': round(100 * gap, 1),
               'move_s': round(getattr(self, 'tm_move', 0.0), 1), 'park_s': round(time.time() - t - getattr(self, 'tm_move', 0.0), 1)}
        self.results.append(res)
        self.event('park', **res)
        return True

    def side_measure(self, name, sp, sw):
        """옆면 재기 (라이다만, 카메라 안 씀): LIMO 틀에서 그 쪽(sw) 옆면 직선까지 거리 d (부호 있음, 왼쪽 +) 와 면 방향 phi,
        판 앞 끝 x (라이다로 본 옆면 앞 끝, 못 보면 None). 1) 옆 70~110° 쪽 점의 곧은 직선 (상판 면), 2) 다리 3~4 개 직사각형
        (+ 상판 크기), 3) 둘 다 없으면 등록 가구 직사각형. 반환 dict 또는 None."""
        sr = self.io.scan_raw()
        if sr is None:
            return None
        a, r = sr
        ok = np.isfinite(r) & (r > 0.05) & (r < 1.2)
        P = np.stack([self.c['lidar_x'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        reg = self.reg.get(self.reg_key_of(name))
        ms = self.model_side(sw, -0.4, 1.0, reg=reg) if reg is not None else None
        out = None
        Q = P[(P[:, 1] * sw > 0.05) & (P[:, 1] * sw < 0.45) & (P[:, 0] > -0.35) & (P[:, 0] < 0.75)]
        e = fit_edge(Q, side=sw, d_range=(0.08, 0.40)) if len(Q) >= 6 else None
        if e is not None and e['n'] >= 6 and abs(math.degrees(e['phi'])) < 25 and edge_extent(e) >= 0.15:
            # 한 다리 호 (5~6 cm) 만으로 맞춘 직선은 판 옆면이 아니다 (상판보다 1 cm 안쪽 다리 앞면, 방향도 흔들림) -> 길이 0.15 m 넘는 직선만.
            # 다리 둘을 이은 직선 (가운데가 0.15 m 넘게 빔) 은 다리 앞면 = 상판 면보다 안쪽 -> side_line 과 같이 그만큼 판 쪽으로 옮겨 상판 면으로
            # (예전: 이 두 경우가 섞여 추적한 옆면이 참보다 1~1.5 cm 멀어 판 점이 '몸 옆 1 cm' 로 보임)
            d_e = float(e['d'])
            ks = self.spec.get(self.kind_of(name)) or {}
            if ks.get('legs') and edge_gap_max(Q, e) > 0.15:
                d_e -= sw * ((min(ks['size']) - min(ks['legs'])) / 2 - float(self.spec['holder'].get('leg_r', 0.029)))
            out = {'d': d_e, 'phi': float(e['phi']), 'front': float(e['front'][0]), 'src': '라이다 옆면', 'n': int(e['n'])}
        if out is None and reg is not None:
            out = self.legs_side_edge(name, a, r, sw, reg)
        if out is None and ms is not None:
            out = {'d': sw * ms[0], 'phi': ms[1], 'front': None, 'src': '등록 가구', 'n': 0}
        elif out is not None and ms is not None and abs(abs(out['d']) - ms[0]) > 0.05:
            out['note'] = '등록과 %.1f cm 다름' % (100 * (abs(out['d']) - ms[0]))
        if out is not None and ms is not None:
            out['model'] = (sw * ms[0], ms[1])          # 등록 가구 + odom 으로 계산한 값 (라이다 값과의 차이 = 등록·odom 오차)
        return out

    def legs_side_edge(self, name, a, r, sw, reg):
        """다리 3~4 개 직사각형 (상판 아래 다리만 보이는 장) + 등록 크기로 그 쪽(sw) 옆면: {'d', 'phi', 'front', 'src', 'n'} 또는 None."""
        F = gd.extract(float(a[0]), float(a[1] - a[0]), r, self.c['lidar_x'], self.spec)
        for h in gd.find_holders(F, self.spec, self.kind_of(name)):
            if h['reject']:
                continue
            ks = self.spec.get(self.kind_of(name)) or {}
            dims = [float(x) for x in (reg.get('dims') or ks.get('size'))]
            cs = [np.asarray(q, float) for q in rect_corners(h['center'], h['yaw'], dims)]
            near = sorted(cs, key=lambda q: abs(q[1]))[:2]
            if not all(q[1] * sw > 0 for q in near):
                continue
            a_, b_ = near
            phi = math.atan2(b_[1] - a_[1], b_[0] - a_[0])
            phi = la.wrap(phi) if abs(la.wrap(phi)) <= math.pi / 2 else la.wrap(phi + math.pi)
            d = float(a_[1] - math.tan(phi) * a_[0])
            return {'d': d, 'phi': phi, 'front': float(max(a_[0], b_[0])), 'src': '다리 직사각형', 'n': h['n_legs']}
        return None

    def park_side(self, name):
        t0_ = time.time()
        try:
            return self._park_side(name)
        except ParkGone as e:
            return self._fail_park(name, str(e), t0_)

    def _park_side(self, name):
        """옆면 따라가기 주차 (리드 11/19 저녁, 라이다만): A) 판 긴 옆면과 평행, 옆면에서 start_gap_m, 판 뒤 끝보다 조금 뒤인 출발점까지
        길 고르기(Nav2/예전 길) + 그 자리 회전으로 줄 방향 B) 라이다로 옆면 거리·방향을 계속 재며 (side_measure) 간격 gap_m·평행을
        유지하고 천천히 전진: 목표 방향 = 면 방향 + atan(k_y * 간격 오차) 쪽, w = k_head * (목표 - 방향) (follow_line 과 같은 식,
        감쇠비 1.12) C) 라이다로 본 판 앞 끝이 정해진 앞뒤 자리 (자리에서 판 앞 끝 x) 에 오면 멈춤 (못 보면 등록 위치 + odom).
        카메라는 안 씀. 안전: 막힘·몸 옆 1.2 cm·등록 가구 안 점 빼기 그대로, 옆 간격이 최소 아래면 멈추고 실패 (빠졌다가 다시).
        성공 = 간격 0.5~8 cm, 앞뒤 ±5 cm, 방향 ±5°."""
        b = base_name(name)
        g = (self.eg(b) or {})
        t = time.time()
        r = self.reg.get(self.reg_key_of(name))
        if r is None:
            return self._fail_park(name, '%s 가 등록 안 됨' % self.reg_key_of(name), t)
        SF = self.c.get('side_follow') or {}
        gap = self.side_gap(b)
        sp = self.station_pose(name)
        start, x_near, x0 = self.side_start(name)
        start_gap = float(SF.get('start_gap_m', 0.13))
        self.log('== %s 옆면 따라가기 주차: 출발점 (판 옆면에서 %.0f cm, 판 뒤 끝보다 %.0f cm 뒤) -> 옆면 간격 %.0f cm 로 따라 들어감 (라이다만)' % (
            name, 100 * start_gap, 100 * (x_near - x0 - float(self.c['body_front_m'])), 100 * gap))
        self.cur_goal = (name, tuple(sp))
        self.pub_scene()
        if not self.side_relocal(name, '출발 전'):
            would = self.unc[0] >= float(SF.get('look_unc_m', 0.10)) or self.unc[1] >= math.radians(float(SF.get('look_unc_deg', 6.0)))
            if would and (r or {}).get('verified') and not SF.get('look_if_verified', False):
                # 11/23 리드 (시간 줄이기): 이미 확인 (verified) 한 가구는 보는 자리를 들르지 않고 등록 위치로 계산한 출발점까지 지도 길 한 번.
                # 출발점에서 다시 보고 (side_relocal / 안 보이면 side_look force) 고치는 것은 그대로
                self.log('  확인한 %s 라 보는 자리 (자세 불확실성 %.0f cm·%.0f°) 안 들르고 출발점으로 바로' % (
                    gd.NAME[self.kind_of(name)], 100 * self.unc[0], math.degrees(self.unc[1])))
            else:
                self.side_look(name)
        sp = self.station_pose(name)
        backs = [float(SF.get('start_back_m', 0.25))] + [float(x) for x in (SF.get('start_back_min') or [0.25, 0.15]) if float(x) < float(SF.get('start_back_m', 0.25))]
        self.side_back = None
        for k_b, bk in enumerate(backs):
            start, x_near, x0 = self.side_start(name, bk)
            try:
                self.geo_drive(start, near_to=sp)
                self.side_back = bk
                break
            except NoPath as e:
                if k_b + 1 >= len(backs):
                    return self._fail_park(name, str(e), t)
                # 판 뒤가 좁은 배치 (무작위 배치에서 다른 가구가 판 뒤 끝 0.5 m 안): 출발점을 판 쪽으로 당겨 다시 (따라갈 길이는 줄어듦)
                self.log('  출발점 (판 뒤 끝보다 %.0f cm 뒤) 으로 길이 없음 -> %.0f cm 뒤로 당겨 다시' % (100 * bk, 100 * backs[k_b + 1]))
        self.tm_move = time.time() - t
        old = self.c['yaw_tol_deg']
        self.c['yaw_tol_deg'] = 1.0
        try:
            self._start_rotate(sp)
            # 출발점에서 그 가구가 윤곽으로도 옆면으로도 안 보이면 (자세가 크게 틀림) 판 뒤 모서리를 비스듬히 보는 자리로 가서 다시 본다
            seen_ = self.live and self.side_relocal(name, '출발점')
            if self.live and not seen_:
                tr_, why_ = self.loc_trusted()
                if tr_:
                    # 11/23 리드: 출발점에서 가구가 안 보여도 위치를 믿을 만하면 (불확실성 작음·최근 맞춤·막힘 없음) 보는 자리를 다녀오지 않고 바로 따라가기.
                    # 따라가기 추적 시작이 등록 가구와 init_m (10 cm)·init_deg 안인 라이다 옆면 3 장으로 마지막 몇 cm 를 고침
                    self.log('  출발점에서 안 보이지만 위치를 믿음 (%s) -> 보는 자리 안 다녀오고 따라가기' % why_)
                else:
                    seen_ = self.side_look(name, force=True)
            if seen_:
                # 출발점에서 다시 본 가구로 자세를 고쳤거나 (odom 이 틀림) 등록 위치를 고쳤다 (가구 둘의 등록이 서로 틀어져 있었음 = '옮겨짐'):
                # 어느 쪽이든 고친 값으로 출발점을 다시 계산해 옆 redrive_side_m·앞뒤 redrive_fwd_m 넘게 틀리면 다시 가서 돎 (판 뒤라 회전 가능).
                # 예전: 등록을 고친 경우에는 자세가 그대로라 다시 안 가서 판에서 35 cm 떨어져 출발 -> 실패. 그보다 작은 옆 오차는 따라가기가 줄인다
                # (몇 cm 옮기려고 돌고-가고-돌면 큰 회전 두 번의 odom 오차가 오히려 커짐: 가짜 세상 0.09 m 다시 가기 뒤 6° 틀어짐)
                # 11/22: 다시 간 뒤에도 다시 보고 아직 틀리면 한 번 더 (최대 redrive_max). 출발 간격이 8 cm 라 옆 오차 8 cm 를 남기면 판에 붙은 채
                # 출발한다 (Webots: 옆 -10.5 cm 고친 뒤 다시 갔는데 간격 1.2 cm 로 출발 -> 바로 '몸 모서리 간격' 실패) -> redrive_side_m 0.08 -> 0.04
                for k_r in range(int(SF.get('redrive_max', 2)) + 1):
                    start, x_near, x0 = self.side_start(name, self.side_back)
                    sp = self.station_pose(name)
                    e0 = compose(inv(start), self.pose())
                    # 11/23 리드 (시간 줄이기): 옆 오차를 판 쪽 / 바깥쪽으로 나눔. 바깥쪽 (간격이 출발 간격보다 큼) 은 따라가기가 간격을 줄이며 흡수하므로
                    # redrive_side_away_m (10 cm) 까지 다시 안 감. 판 쪽은 출발 간격 8 cm - 최소 간격 1.2 cm 라 예전 그대로 redrive_side_m (4 cm).
                    # 방향은 아래 rotate_to 가 맞추므로 다시 가지 않음 (redrive_yaw_deg 넘을 때만 다시 감)
                    g_ = self.eg(b) or {}
                    sw_ = -1.0 if g_.get('side', 'right') == 'right' else 1.0
                    toward = e0[1] * sw_ > 0.0                       # 판 쪽으로 틀림 (간격이 작음)
                    lim_side = float(SF.get('redrive_side_m', 0.04)) if toward else float(SF.get('redrive_side_away_m', 0.10))
                    big_yaw = abs(math.degrees(la.wrap(self.pose()[2] - start[2]))) > float(SF.get('redrive_yaw_deg', 8.0))
                    if not (abs(e0[1]) > lim_side or abs(e0[0]) > float(SF.get('redrive_fwd_m', 0.15)) or big_yaw):
                        if abs(e0[1]) > float(SF.get('redrive_side_m', 0.04)):
                            self.log('  출발점과 옆 %+.1f cm (판 %s) - 다시 안 가고 따라가기가 줄임 (바깥쪽 %.0f cm 까지)' % (
                                100 * e0[1], '쪽' if toward else '반대쪽', 100 * float(SF.get('redrive_side_away_m', 0.10))))
                        break
                    if k_r == int(SF.get('redrive_max', 2)):
                        self.log('  출발점과 아직 앞뒤 %+.1f cm, 옆 %+.1f cm - 그대로 따라가기 (따라가기가 줄임)' % (100 * e0[0], 100 * e0[1]))
                        break
                    self.log('  고친 자세로 출발점과 앞뒤 %+.1f cm, 옆 %+.1f cm -> 출발점으로 다시 (%d)' % (100 * e0[0], 100 * e0[1], k_r + 1))
                    self.geo_drive(start, near_to=sp)
                    self._start_rotate(sp)
                    if not self.side_relocal(name, '다시 간 출발점'):
                        break
                self._start_rotate(sp)
        except NoPath as e:
            return self._fail_park(name, str(e), t)
        finally:
            self.c['yaw_tol_deg'] = old
        if not self.live:
            self.results.append({'stage': 'park_' + name, 'ok': None, 'dry': True})
            return True
        return self._side_follow(name, t)

    def _start_rotate(self, sp):
        """옆면 따라가기 출발점에서 줄 방향으로 제자리 회전 (11/23 리드: 들어가면서 맞추기). 지도 길 도착 (drive_to final_yaw) 이 이미 대략 맞추므로
        side_follow.start_rotate_deg 넘게 틀릴 때만 1° 까지 돌린다. 그 아래는 따라가기 (추적 시작 init_deg 10° 안) 가 들어가며 고친다."""
        e_ = math.degrees(la.wrap(sp[2] - self.pose()[2]))
        lim = float((self.c.get('side_follow') or {}).get('start_rotate_deg', 10.0))
        if abs(e_) <= lim:
            return
        self._guarded(self.rotate_to, sp[2], sp)

    def loc_trusted(self):
        """위치를 믿고 출발점 '보는 자리' 다녀오기를 건너뛰어도 되나 (11/23 리드). 자세 불확실성 (odom 으로 키운 값) 이 side_follow.trust_unc_m·
        trust_unc_deg 안이고, 마지막 가구 맞춤이 trust_age_s 안이고, 그 뒤 막힘 (정지) 이 없었을 때. 돌려줌 (믿음, 설명)."""
        SF = self.c.get('side_follow') or {}
        self.unc_step()
        age = time.time() - getattr(self, '_fix_t', 0.0)
        blk = getattr(self, '_block_t', 0.0) > getattr(self, '_fix_t', 0.0)
        ok = (self.unc[0] <= float(SF.get('trust_unc_m', 0.06)) and self.unc[1] <= math.radians(float(SF.get('trust_unc_deg', 3.0)))
              and age <= float(SF.get('trust_age_s', 60.0)) and not blk)
        return ok, '불확실성 %.0f cm·%.1f°, 마지막 맞춤 %.0f s 전%s' % (100 * self.unc[0], math.degrees(self.unc[1]), age, ', 그 뒤 막힘' if blk else '')

    def side_relocal(self, name, where):
        """옆면 따라가기 전에 그 가구를 여러 장 보고 (geo_look) LIMO 자세를 가구 기준으로 고친다 (11/22 밤). 보였으면 True.
        큰 회전 뒤 odom 방향 오차 (가짜 세상 회전 +5 %: 160° 돌면 8°) 가 그대로 남아 식탁에서 식기함으로 돌아올 때 식기함 기준 자세가
        20~30 cm·10~20° 틀린 채 출발점에 섰고, 옆면 따라가기가 판에서 30~50 cm 떨어져 비스듬히 시작해 실패·막힘 (FAKE_RELERR 로 확인).
        이동 중 고치기 (motion_track) 는 가까이서 보이는 윤곽이 대부분 한 끝·애매 (식탁 짧은 변 61 ≈ 식기함 긴 변 60) 라 거의 못 고쳤다.
        geo_look 은 등록 위치 근처의 애매·한 끝 윤곽도 그 가구로 받아 여러 장으로 고친다."""
        if not self.live or not self.geo_on():
            return False
        p0 = self.pose()
        seen = self.geo_look(n=int((self.c.get('side_follow') or {}).get('relocal_scans', 4)), quiet=True)
        p1 = self.pose()
        dp, dy = math.hypot(p1[0] - p0[0], p1[1] - p0[1]), math.degrees(la.wrap(p1[2] - p0[2]))
        kind = self.kind_of(name)
        if kind not in seen:
            if where == '출발점':
                return self.side_line_relocal(name)
            self.log('  %s: %s 가 안 보여 자세 그대로 (등록 기준)' % (where, gd.NAME[kind]))
            return False
        self.log('  %s: %s 다시 봄 -> LIMO 자세 %.1f cm, %+.1f° 고침' % (where, gd.NAME[kind], 100 * dp, dy))
        return True

    def side_look(self, name, force=False):
        """자세 불확실성이 클 때 (경유점으로 여러 번 돈 뒤: odom 회전 오차가 쌓임) 출발점으로 바로 가지 않고, 판 뒤 모서리를 비스듬히 (두 면이
        보이게) 보는 자리에 먼저 서서 그 가구를 여러 장 본다 (geo_look, 불확실성 안이면 0.5 m·15° 넘게 틀려도 같은 가구로 받음).
        판 바로 뒤 (출발점) 에서는 뒤 끝면 61 cm 가 식기함 긴 변 60 과 애매하고 옆면은 아주 비스듬해 판별이 자주 안 됐다
        (가짜 세상 11/22 밤: 식탁 출발점에서 '윤곽도 옆면도 안 보임' 으로 0.5 m·20° 틀린 채 따라가기)."""
        SF = self.c.get('side_follow') or {}
        if not self.live or not self.geo_on():
            return False
        if not force and self.unc[0] < float(SF.get('look_unc_m', 0.10)) and self.unc[1] < math.radians(float(SF.get('look_unc_deg', 6.0))):
            return False
        g = self.eg(base_name(name)) or {}
        sw = -1.0 if g.get('side', 'right') == 'right' else 1.0
        start, x_near, x0 = self.side_start(name)
        lk = compose(start, (-float(SF.get('look_back_m', 0.5)), -sw * float(SF.get('look_out_m', 0.45)), 0.0))
        cn = compose(start, (x_near - x0, sw * (0.11 + float(SF.get('start_gap_m', 0.13))), 0.0))   # 판 뒤 모서리 (출발점 틀)
        lk = (lk[0], lk[1], math.atan2(cn[1] - lk[1], cn[0] - lk[0]))
        self.log('  %s -> 판 뒤 모서리를 비스듬히 보는 자리에서 %s 확인' % (
            '출발점에서 안 보임' if force else '자세 불확실성 %.0f cm·%.0f°' % (100 * self.unc[0], math.degrees(self.unc[1])), gd.NAME[self.kind_of(name)]))
        try:
            self.geo_drive(lk, near_to=self.station_pose(name))
        except NoPath as e_:
            self.log('  보는 자리로 못 감 (%s) -> 그대로 출발점으로' % e_)
            return False
        self.side_relocal(name, '보는 자리')
        return True                          # 자리를 옮겼다 -> 부른 쪽이 출발점으로 다시 감

    def side_line_relocal(self, name):
        """출발점에서 가구 윤곽 판별이 안 될 때 (식탁 뒤 끝면 61 cm 는 식기함 긴 변 60 과 애매, 옆면은 비스듬해 일부만): 옆 판 면을 라이다로
        여러 장 재서 서로 맞는 3 장 넘게의 가운데값이 등록 가구 면과 옆 0.35 m·25° 안이면 그 차이만큼 LIMO 옆·방향을 고친다 (앞뒤는 못 고침).
        가짜 세상 11/22 밤: 식탁 출발점에서 '식탁 안 보임' 으로 자세 그대로 출발 -> 판에서 20~38 cm·20° 로 시작해 간격 5.5~13 cm 로 끝남."""
        b = base_name(name)
        g = self.eg(b) or {}
        sw = -1.0 if g.get('side', 'right') == 'right' else 1.0
        sp = self.station_pose(name)
        M = []
        for _ in range(8):
            m = self.side_measure(name, sp, sw)
            if m is not None and m['src'] != '등록 가구' and m.get('model'):
                M.append(m)
            time.sleep(0.1)
        best = []
        for a_ in M:
            grp = [q for q in M if abs(q['d'] - a_['d']) < 0.02 and abs(la.wrap(q['phi'] - a_['phi'])) < math.radians(3.0)]
            if len(grp) > len(best):
                best = grp
        if len(best) < 3:
            self.log('  출발점: %s 윤곽도 옆면도 안 보여 자세 그대로 (등록 기준)' % gd.NAME[self.kind_of(name)])
            return False
        d = float(np.median([q['d'] for q in best]))
        phi = float(np.median([q['phi'] for q in best]))
        for k in range(2):                  # 방향을 고치면 등록 면까지 거리도 조금 바뀜 -> 두 번
            ms = self.side_measure(name, sp, sw) if k else best[-1]
            dm, pm = (ms or {}).get('model') or (None, None)
            if dm is None:
                return False
            bd, bphi = d - dm, la.wrap(phi - pm)
            if k == 0 and (abs(bd) > 0.35 or abs(bphi) > math.radians(25.0)):
                self.log('  출발점: 옆면 (간격 %.1f cm, %+.1f°) 이 등록 가구 면과 %.0f cm·%.0f° 다름 -> 다른 물체로 보고 자세 그대로' % (
                    100 * (sw * d - 0.11), math.degrees(phi), 100 * bd, math.degrees(bphi)))
                return False
            if k == 0:
                self.log('  출발점: %s 윤곽 판별은 안 되지만 옆면 %d 장 (간격 %.1f cm, %+.1f°) -> 등록 가구 면에 맞게 LIMO 옆 %+.1f cm, %+.1f° 고침' % (
                    gd.NAME[self.kind_of(name)], len(best), 100 * (sw * d - 0.11), math.degrees(phi), -100 * bd, -math.degrees(bphi)))
            self.set_anchor_pose(compose(self.pose(), (0.0, -bd, -bphi)))     # LIMO 는 안 움직임: 잰 면 (d, phi) 그대로, 등록 면만 다시 계산
        self.unc_set(0.03, 2.0)
        return True

    def side_start(self, name, back=None):
        """park_side 출발점: 판 긴 옆면과 나란히, 옆면에서 start_gap_m, 판 뒤 끝보다 start_back_m (또는 back) 뒤 (몸 앞 끝 기준). -> (자세, 판 뒤 끝 x, 출발 x)."""
        b = base_name(name)
        g = self.eg(b) or {}
        r = self.reg.get(self.reg_key_of(name))
        if r is None:                      # 11/23 실물: 주차 도중 다시 등록 (지움) 으로 등록이 사라짐 -> 죽지 말고 이 주차만 그만둠
            raise ParkGone('%s 등록이 없어짐 (주차 도중 다시 등록·합쳐짐)' % self.reg_key_of(name))
        SF = self.c.get('side_follow') or {}
        sw = -1.0 if g.get('side', 'right') == 'right' else 1.0
        sp = self.station_pose(name)
        loc = [compose(inv(sp), (q[0], q[1], 0.0))[:2] for q in rect_corners(r['center'], r['yaw'], r['dims'])]
        x_near = min(q[0] for q in sorted(loc, key=lambda q: abs(q[1]))[:2])
        x0 = x_near - float(self.c['body_front_m']) - float(SF.get('start_back_m', 0.08) if back is None else back)
        start = compose(sp, (x0, -sw * (float(SF.get('start_gap_m', 0.13)) - self.side_gap(b)), 0.0))   # 자리 줄에서 판 반대쪽으로
        return start, x_near, x0

    def _line_to_odom(self, d, phi, o):
        """LIMO 틀 직선 y = d + x tan(phi) -> odom 틀 (그 위 한 점, 방향). o = 그 순간 odom 자세."""
        q = compose(o, (0.0, d, 0.0))
        return (q[0], q[1], la.wrap(o[2] + phi))

    def _line_from_odom(self, L, o):
        """odom 틀 직선 (점, 방향) -> 지금 LIMO 틀 (d, phi)."""
        phi = la.wrap(L[2] - o[2])
        if abs(phi) > math.pi / 2:
            phi = la.wrap(phi + math.pi)
        q = compose(inv(o), (L[0], L[1], 0.0))
        return q[1] - q[0] * math.tan(phi), phi

    def _odom_xy(self, P):
        """자리 기록 틀 점 -> odom 틀 (anchor 를 뺌)."""
        return compose(inv(self.anchor), (P[0], P[1], 0.0))[:2]

    def _line_close(self, a, b, gm, gd_):
        return abs(a[0] - b[0]) < gm and abs(la.wrap(a[1] - b[1])) < gd_

    def _side_follow(self, name, t, stop_lidar=True):
        """park_side 의 B·C 단계 (판 옆면과 나란히 선 뒤): 옆면 간격·평행을 지키며 앞으로 가다 자리(station_pose)의 앞뒤에서 멈추고 확인.
        식기함에서 팔이 알려 준 만큼 앞으로 옮겨 설 때 (holder_restop) 도 이것만 쓴다 (멈출 자리만 바뀜, 같은 안전 규칙).
        stop_lidar: 라이다로 본 판 앞 끝으로 멈춤 (처음 들어갈 때). 옮겨 설 때는 False (판 앞 끝이 이미 지나 odom 이 기준)."""
        b = base_name(name)
        kind = self.kind_of(name)
        g = (self.eg(b) or {})
        r = self.reg.get(self.reg_key_of(name))
        if r is None:
            return self._fail_park(name, '%s 가 등록 안 됨' % self.reg_key_of(name), t)
        SF = self.c.get('side_follow') or {}
        sw = -1.0 if g.get('side', 'right') == 'right' else 1.0
        gap = self.side_gap(b)
        want = 0.11 + gap
        sp = self.station_pose(name)
        loc = [compose(inv(sp), (q[0], q[1], 0.0))[:2] for q in rect_corners(r['center'], r['yaw'], r['dims'])]
        x_far = max(q[0] for q in sorted(loc, key=lambda q: abs(q[1]))[:2])
        # 따라가기 제어는 '간 거리' 기준으로 설계 (속도와 상관없이 같은 길에서 수렴): 간격 오차 y (m, 멀면 +), 판 쪽으로 돈 각 a 이면
        # 간 거리 s 에 대해 dy/ds = -a, 목표 각 a_ref = atan(k_s y), 굽음 da/ds = (a_ref - a) / L_h  (w = v x 굽음).
        # 선형화하면 y'' + y'/L_h + k_s y / L_h = 0 -> L_h = D/2, k_s = 1/(2D) 이면 임계 감쇠 (넘침 없음), 오차가 D 갈 때마다 1/e.
        # 예전 식 (시간 기준 k_head 2 /s, k_y 를 v 로 줄임, 앞 보기 0.2 m) 은 v 0.2 에서 1/e 거리가 약 0.7 m 라 판 길이 안에 다 못 줄였다
        # (가짜 세상 11/22: 출발 13 cm -> 끝 4.5~7 cm, 식탁 놓기 '간격이 큼' 으로 거절).
        D_ = float(SF.get('conv_m', 0.15))
        L_h, k_s = D_ / 2.0, 1.0 / (2.0 * D_)
        steer = math.radians(float(SF.get('max_steer_deg', 20.0)))
        w_max = float(SF.get('max_w', 0.6))
        gmin = float((self.c.get('geom') or {}).get('side_min_gap_m', 0.012))
        v_cmd = float(SF.get('v', 0.06))
        self.side_wall = (sw, want)
        self.at_board, self.board_at = True, name
        last_src, t_log = None, 0.0
        self._tight_logged = False
        stop_how = 'odom'
        # 옆면 추적 (11/22 밤): 라이다 장마다 잰 옆면을 그대로 쓰지 않고 odom 틀의 직선 하나로 따라간다. 새 장은 추적값(odom 으로 옮긴 예측)과
        # gate_m·gate_deg 안일 때만 받고 (반쯤 섞음), 아니면 버린다. 예전에는 (1) 판 끝 가까이에서 직선 맞추기가 다른 선(앞 끝면·다리 줄)을
        # 잡아 끝 확인이 10 cm·12~18° 로 튀어 실패 (실제 5 cm·1° 안), (2) 라이다를 못 본 장에 '라이다 - 등록' 차이를 걸러 내지 않고 더해
        # 반대쪽 다리 직사각형(47 cm 차이)을 잡은 채 판 쪽으로 꺾었다. 시작은 등록 가구와 init_m·init_deg 안이면서 서로 맞는 장 3 개로.
        gm_, gdeg_ = float(SF.get('gate_m', 0.03)), math.radians(float(SF.get('gate_deg', 4.0)))
        im_, ideg_ = float(SF.get('init_m', 0.10)), math.radians(float(SF.get('init_deg', 10.0)))
        trk, cand, n_rej, t_trk0 = None, [], 0, time.time()
        self._sf_w = (0.0, time.time())
        rej = []                                        # 추적과 달라 버린 라이다 장 (odom 틀): 서로 맞으면 추적을 다시 맞춤
        try:
            t1 = time.time()
            while True:
                e_sp = compose(inv(sp), self.pose())           # 등록 자리 틀 (odom)
                o_now = self.io.odom_pose()
                m = self.side_measure(name, sp, sw)
                if m is None:
                    # 스캔이 없거나, 옆에 라이다 옆면도 없고 등록 가구도 옆에 없음 (등록·자세가 크게 틀림): 이번 주차만 실패 (전체 중단 아님)
                    self.send(0.0, 0.0)
                    raise SideLost('옆면도 등록 가구 면도 못 잼 (라이다에 옆면 없음, 등록 가구가 옆에 없음)')
                lid = m['src'] != '등록 가구'
                if trk is None:
                    ok_m = True
                    if lid:
                        ok_m = m.get('model') is None or self._line_close((m['d'], m['phi']), m['model'], im_, ideg_)
                        late = time.time() - t_trk0 > float(SF.get('init_wait_s', 1.0))     # 등록과 크게 다르면 (자세가 틀림) 서로 맞는 장만으로
                        if ok_m or late:
                            cand.append(self._line_to_odom(m['d'], m['phi'], o_now))
                            cand = cand[-3:]
                            C_ = [self._line_from_odom(L_, o_now) for L_ in cand]
                            if len(C_) == 3 and all(self._line_close(a_, b_, gm_, gdeg_) for a_ in C_ for b_ in C_):
                                d0 = float(np.median([c_[0] for c_ in C_]))
                                p0 = float(np.median([c_[1] for c_ in C_]))
                                trk = self._line_to_odom(d0, p0, o_now)
                                self.log('  옆면 추적 시작: 간격 %.1f cm, 면 각도 %+.1f°%s' % (100 * (sw * d0 - 0.11), math.degrees(p0),
                                         '' if ok_m else ' (등록 가구와 %.0f cm 넘게 다름: 서로 맞는 라이다 3 장으로)' % (100 * im_)))
                    use = None
                    if trk is None and not ok_m and m.get('model') is not None:
                        # 추적 시작 전, 등록 가구와 크게 다른 장 (다른 직사각형·선) 은 제어·간격 검사에 쓰지 않고 등록 가구 값으로 (몸 옆 점 검사는 그대로)
                        use = dict(m, d=m['model'][0], phi=m['model'][1], src='등록 가구', front=None)
                else:
                    pd_ = self._line_from_odom(trk, o_now)
                    if lid and self._line_close((m['d'], m['phi']), pd_, gm_, gdeg_):
                        nd = 0.5 * (pd_[0] + m['d'])
                        nphi = la.wrap(pd_[1] + 0.5 * la.wrap(m['phi'] - pd_[1]))
                        trk = self._line_to_odom(nd, nphi, o_now)
                        n_rej, rej = 0, []
                        use = dict(m, d=nd, phi=nphi)
                    else:
                        if lid:
                            n_rej += 1
                            rej.append(self._line_to_odom(m['d'], m['phi'], o_now))
                            rej = rej[-3:]
                            R_ = [self._line_from_odom(L_, o_now) for L_ in rej]
                            # 판 앞 끝 가까이 (남은 앞뒤 resync_min_left_m 안) 는 직선 맞추기가 앞 끝면·다리 줄 같은 다른 선을 꾸준히 잡을 수 있어
                            # 다시 맞추지 않음 (Webots: 끝 0.1 m 에서 '라이다 -5.0°' 로 다시 맞춰 실제로 5° 비스듬히 섬 -> 팔이 못 집음)
                            left_now = -compose(inv(sp), self.pose())[0]
                            if n_rej >= 3 and len(R_) == 3 and left_now > float(SF.get('resync_min_left_m', 0.30)) \
                                    and all(self._line_close(a_, b_, gm_, gdeg_) for a_ in R_ for b_ in R_) \
                                    and (m.get('model') is None or self._line_close((m['d'], m['phi']), m['model'], im_, ideg_)):
                                # 추적값이 odom 으로만 옮겨지며 라이다와 벌어짐 (스키드 바퀴는 돌 때 옆으로 미끄러지는데 odom 은 그것을 모름:
                                # 11/22 Webots·실물 - 추적 16 cm·+13° 인데 라이다 10 cm·+9°, 라이다를 모두 버린 채 판 쪽으로 더 꺾음).
                                # 서로 맞는 라이다 3 장 (등록 가구와도 init 안) 이면 추적을 라이다로 다시 맞춤 (버리기만 하지 않고 합침)
                                d0 = float(np.median([c_[0] for c_ in R_]))
                                p0 = float(np.median([c_[1] for c_ in R_]))
                                self.log('  옆면 추적을 라이다로 다시 맞춤: 추적 %.1f cm, %+.1f° -> 라이다 %.1f cm, %+.1f° (서로 맞는 %d 장)' % (
                                    100 * (sw * pd_[0] - 0.11), math.degrees(pd_[1]), 100 * (sw * d0 - 0.11), math.degrees(p0), len(R_)))
                                trk = self._line_to_odom(d0, p0, o_now)
                                n_rej, rej = 0, []
                                pd_ = (d0, p0)
                            if n_rej in (1, 10):
                                self.log('  옆면 (%s) 간격 %.1f cm, %+.1f° 는 추적 %.1f cm, %+.1f° 와 달라 버림 (%d 장째)' % (
                                    m['src'], 100 * (sw * m['d'] - 0.11), math.degrees(m['phi']), 100 * (sw * pd_[0] - 0.11), math.degrees(pd_[1]), n_rej))
                        use = dict(m, d=pd_[0], phi=pd_[1], src='추적 (odom)', front=None)
                if use is None:                                # 추적 시작 전 (처음 몇 장): 그 장 그대로
                    use = m
                m = use
                if m['src'] != '등록 가구' and m.get('model'):
                    # 추적한 옆면으로 LIMO 자세(옆·방향)를 조금씩 고친다: 등록 가구 모델 점(몸 옆 1.2 cm 검사에 들어감)이 등록·odom 오차만큼
                    # 판 쪽으로 밀려 '몸 옆 1.0 cm 에 점' 으로 멈추던 것 (가짜 세상 live1119 13번 중 3번, 라이다 옆면은 4 cm)
                    bias = (m['d'] - m['model'][0], la.wrap(m['phi'] - m['model'][1]))
                    if trk is not None and abs(bias[0]) < 0.06 and abs(bias[1]) < math.radians(6.0):
                        k_ = float(SF.get('pose_fix_gain', 0.3))
                        self.set_anchor_pose(compose(self.pose(), (0.0, -k_ * bias[0], -k_ * bias[1])))
                # 앞·몸 옆 장애물 검사가 판 면 점을 가르는 기준 = 이 옆면. 판 앞 끝 (자리 틀 x_far) 너머 점은 빼지 않음
                self.board_line = {'L': trk if trk is not None else self._line_to_odom(m['d'], m['phi'], o_now),
                                   'end': self._odom_xy(compose(sp, (x_far, sw * want, 0.0))),
                                   'band': max(gap, float(SF.get('board_noise_m', 0.025)))}
                gap_now = sw * m['d'] - 0.11
                gap_corner = gap_now - float(self.c['body_front_m']) * abs(math.tan(m['phi']))   # 비스듬하면 몸 앞·뒤 모서리가 더 가까움
                # 11/23 리드: '이미 판에 붙어 들어왔고 3 cm 이내라 잘 된 거다. 부딪히기 전에만 다시 하면 된다' -> 닿았거나 곧 닿을 때만 물러남.
                # 0 < 모서리 간격 < 최소 (1.0~1.2 cm) 는 판 쪽 수정만 멈추고 (아래 th_ref <= 0) 따라가기를 이어 감
                verdict = park_gap_verdict(gap_corner, gmin, float((self.c.get('park') or {}).get('contact_gap_m', 0.003)))
                if verdict == 'contact':
                    self.send(0.0, 0.0)
                    raise SideTooClose('옆면 따라가는 중 몸 모서리 간격 %.1f cm (가운데 %.1f, %s) 로 닿음 (접촉 %.1f cm 이하)' % (
                        100 * gap_corner, 100 * gap_now, m['src'], 100 * float((self.c.get('park') or {}).get('contact_gap_m', 0.003))))
                if verdict == 'tight' and not getattr(self, '_tight_logged', False):
                    self._tight_logged = True
                    self.log('  몸 모서리 간격 %.1f cm < 최소 %.1f cm 이지만 닿지 않음 -> 물러나지 않고 판 쪽 수정만 멈춘 채 따라감' % (100 * gap_corner, 100 * gmin))
                # 앞뒤: 라이다로 본 판 앞 끝 (옆면 직선 앞 끝·다리) 이 자리에서의 판 앞 끝 x_far 에 오면 멈춤. 못 보면 등록 + odom
                left_odom = -e_sp[0]
                left = left_odom
                if stop_lidar and m.get('front') is not None and m['src'] not in ('등록 가구', '추적 (odom)') and m['front'] < 0.7:
                    left_l = m['front'] - x_far
                    if abs(left_l - left_odom) < float(SF.get('front_agree_m', 0.10)):
                        left, stop_how = left_l, m['src']
                self._move_left = left
                if m['src'] != last_src or time.time() - t_log > 2.0:
                    self.log('  옆면 (%s%s): 간격 %.1f cm, 면 각도 %+.1f°, 남은 앞뒤 %.2f m (%s)' % (
                        m['src'], (', ' + m['note']) if m.get('note') else '', 100 * gap_now, math.degrees(m['phi']), left,
                        '라이다 앞 끝' if stop_how != 'odom' else 'odom'))
                    last_src, t_log = m['src'], time.time()
                if left <= 0.003:
                    self.send(0.0, 0.0)
                    break
                # 면 틀: 방향 오차 th = -phi (LIMO 가 면보다 돈 각). 임계 감쇠라 판 쪽으로 넘치지 않는다 (예전 앞 보기 항 대신, 위 설명)
                th = -m['phi']                                  # LIMO 가 면보다 돈 각 (왼쪽 +)
                th_w = sw * th                                  # 판 쪽으로 돈 각 (+ = 판 쪽)
                err = gap_now - gap
                v = max(0.02, min(v_cmd, self.park_v(left)))       # 11/22: 0.2 로 들어가 남은 거리로 줄임 (마지막 0.12 m 0.1 아래)
                # 판 쪽 각도 상한: 이 각도로 기울면 몸 앞 모서리 간격 = gap_now - body_front·tan(각) 이 최소 간격 + 1 cm 아래로 내려가지 않게
                # (11/22 Webots: 회전 응답이 늦은 바퀴에서 20° 로 붙다 넘쳐 '몸 모서리 간격 0.9~1.1 cm' 로 주차가 되풀이 실패. 간격이 줄수록 각을 줄임)
                # 수렴 거리 (11/22 리드, 실물·Webots 같은 실패): 고정 D (0.12 m) 로 10 cm 를 0.15 m 안에 줄이려다 판 쪽으로 17° 꺾여 몸 앞 모서리가
                # 판에 1 cm 안으로 들어감 -> 남은 길이 (판 뒤 출발 35 cm + 판 옆) 에 나누어 줄임: D = clamp(conv_frac x 남은 거리, conv_m, conv_max_m).
                D_now = max(D_, min(float(SF.get('conv_max_m', 0.30)), float(SF.get('conv_frac', 0.3)) * max(0.0, left)))
                L_h, k_s = D_now / 2.0, 1.0 / (2.0 * D_now)
                # 판 쪽 각도 상한 = 몸 앞 모서리 간격 (가운데 간격 - body_front·tan 각) 이 최소 간격 + corner_margin_m 아래로 안 내려가게.
                # 간격이 줄수록 각이 작아져 (8 cm 에서 약 15°, 4 cm 에서 약 4°) 모서리가 판에 붙지 않는다
                # 여유는 목표 간격까지만: 간격 줄이기 (close_gap 1.5 cm) 때도 목표로 다가갈 수 있게 (목표 - 최소 - 3 mm 를 넘지 않음)
                cm_ = min(float(SF.get('corner_margin_m', 0.015)), max(0.003, gap - gmin - 0.003))
                st_c = math.atan(max(0.0, gap_now - gmin - cm_) / float(self.c['body_front_m']))
                th_ref = max(-steer, min(steer, st_c, math.atan(k_s * err)))   # 판 쪽 + (멀면 판 쪽으로)
                if verdict == 'tight':
                    th_ref = min(th_ref, 0.0)                          # 더 가까워지지 않게: 판 쪽으로 꺾는 수정 멈춤 (나란히나 판에서 멀어지는 쪽만)
                v_now = max(0.03, abs(getattr(self, '_v_out', (v, 0.0))[0]))   # 지금 실제로 보낸 속도 (가속 한계 뒤) 로 굽음 -> 각속도
                w = max(-w_max, min(w_max, sw * v_now * la.wrap(th_ref - th_w) / L_h))
                # 11/23 리드 (18:54 Webots: 들어가며 면 각도 +2.0 -> +7.9 -> +0.9° 로 출렁): 각속도 변화를 w_rate (rad/s^2) 로 제한해 꺾임을 부드럽게
                now_ = time.time()
                w_prev, t_prev = getattr(self, '_sf_w', (0.0, now_ - 0.05))
                dw_ = float(SF.get('w_rate', 2.0)) * max(0.02, min(0.2, now_ - t_prev))
                w = max(w_prev - dw_, min(w_prev + dw_, w))
                self._sf_w = (w, now_)
                self.send(v, w)
                self.motion_track()
                if time.time() - t1 > float(self.c['step_time_s']):
                    raise Abort('옆면 따라가기 시간 초과')
                time.sleep(0.05)
        except SideTooClose as e_:
            self.halt()
            # 판 쪽으로 비스듬한 채 멈춤: 앞으로 빠지면 판에 닿는다 -> 지금 방향 그대로 곧게 뒤로 (판에서 멀어짐, 뒤 검사 있음)
            self.side_wall = None
            self.at_board = False
            p_ = self.pose()
            try:
                self._guarded(self.straight_to, compose(p_, (-float(SF.get('retreat_m', 0.30)), 0.0, 0.0))[:2], p_[2], None, True)
            except Abort as e2:
                self.log('  물러나기 못 함: %s' % e2)
            return self._fail_park(name, '%s (뒤로 물러나 다시)' % e_, t)
        except Blocked as e_:
            self.halt()
            self.side_wall = None
            # 막힘 (판 옆이라 돌아갈 길 없음, 대개 사람): 비킬 때까지 blocked_max_s 기다린 뒤 지금 자리에서 따라가기를 이어 감
            # (11/22 Webots: 예전에는 바로 주차 실패 -> 빠지는 길도 같은 사람에게 막혀 실행 전체 중단). 다시 이어 가기는 두 번까지
            if self.block_is_furniture(0.05, 0.0):
                # 막은 것이 판 자체 (판 쪽으로 비스듬히 붙다가 판 끝이 앞에 보임): 기다려도 안 비킴 -> 예전처럼 바로 주차 실패 (빠졌다가 다시)
                P_ = self.block_points(0.05, 0.0)
                p_ = self.pose()
                self.log('  막은 것이 판 자체 (점 LIMO 틀 %s) -> 기다리지 않음' % [(round(float(q_[0]), 3), round(float(q_[1]), 3))
                                                                         for q_ in [compose(inv(p_), (q[0], q[1], 0.0)) for q in P_[:6]]])
                return self._fail_park(name, '옆면 따라가다 판에 막힘: %s' % e_, t)
            self.log('막힘 (옆면 따라가는 중): %s -> 정지, 비킬 때까지 기다림' % e_)
            self.say('blocked')
            t0 = time.time()
            n_re = getattr(self, '_sf_resume', 0)
            while time.time() - t0 < float(self.c.get('blocked_max_s', 40.0)) and n_re < 2:
                self.check_stop()
                time.sleep(0.2)
                if not self.blocked(0.05, 0.0):
                    self.wait_total += time.time() - t0
                    self.log('비었음 (%.0f s) -> 옆면 따라가기 이어 감' % (time.time() - t0))
                    self._sf_resume = n_re + 1
                    try:
                        return self._side_follow(name, t, stop_lidar)
                    finally:
                        self._sf_resume = n_re
            return self._fail_park(name, '옆면 따라가다 막힘: %s' % e_, t)
        except SideLost as e_:
            self.halt()
            return self._fail_park(name, str(e_), t)
        finally:
            self._move_left = None
            self.side_wall = None
            self.board_line = None

        def meas_ok():
            """끝 확인용 한 장: 추적값과 gate 안인 라이다 옆면만 (판 끝에서 다른 선을 잡은 장은 버림). 추적이 없으면 그 장 그대로."""
            m_ = self.side_measure(name, sp, sw)
            if m_ is None or trk is None:
                return m_
            pd2 = self._line_from_odom(trk, self.io.odom_pose())
            if m_['src'] != '등록 가구' and self._line_close((m_['d'], m_['phi']), pd2, gm_, gdeg_):
                return m_
            return None
        # 멈춘 뒤 면과 비스듬하면 작게 돌려 나란히 (몇 ° 라 몸 모서리가 1~2 cm 움직임, 회전이 쓸고 지나갈 곳 검사로 막힘)
        self.side_wall = (sw, want)
        try:
            m0 = meas_ok()
            if m0 is None and trk is not None:
                d2, p2 = self._line_from_odom(trk, self.io.odom_pose())
                m0 = {'d': d2, 'phi': p2, 'src': '추적 (odom)'}
            # 25° 까지 (예전 15°): 크게 비스듬히 끝나도 (출발 자세가 크게 틀림) 나란히 돌려 두어야 빠질 때 같은 줄로 곧게 앞으로 간다
            # (예전: 20° 로 끝난 채 자리 방향으로 빠지다 판 끝이 앞 통로에 들어와 '막힘 10 s' 중단). 회전이 쓸고 지나갈 곳 검사는 그대로
            if m0 is not None and abs(math.degrees(m0['phi'])) > float(SF.get('end_yaw_deg', 2.0)) and abs(math.degrees(m0['phi'])) < 25:
                old = self.c['yaw_tol_deg']
                self.c['yaw_tol_deg'] = 1.0
                try:
                    self._guarded(self.rotate_to, la.wrap(self.pose()[2] + m0['phi']), sp)
                except Abort as e2:
                    self.log('  나란히 돌기 못 함: %s' % e2)
                finally:
                    self.c['yaw_tol_deg'] = old
        finally:
            self.side_wall = None
        # 확인 (라이다 옆면): 성공 = 간격 0.5~8 cm, 방향 ±5°, 앞뒤 ±5 cm
        self.side_wall = (sw, want)
        try:
            raw_ = [self.side_measure(name, sp, sw) for _ in range(5)]
        finally:
            self.side_wall = None
        ms_ = raw_
        if trk is not None:
            pd_ = self._line_from_odom(trk, self.io.odom_pose())
            ms_ = [m_ for m_ in raw_ if m_ is not None and m_['src'] != '등록 가구' and self._line_close((m_['d'], m_['phi']), pd_, gm_, gdeg_)]
            lid_ = [m_ for m_ in raw_ if m_ is not None and m_['src'] != '등록 가구']
            if not ms_ and len(lid_) >= 4:
                dd_ = [sw * m_['d'] for m_ in lid_]
                pp_ = [math.degrees(m_['phi']) for m_ in lid_]
                med_ = (float(np.median([m_['d'] for m_ in lid_])), math.radians(float(np.median(pp_))))
                if max(dd_) - min(dd_) < 0.015 and max(pp_) - min(pp_) < 2.0 and self._line_close(med_, pd_, 0.08, math.radians(12.0)):
                    # 멈춘 뒤 라이다 옆면 4~5 장이 서로 맞고 (1.5 cm·2° 안) 추적과는 조금 (8 cm·12° 안) 다름 = 따라가는 동안 odom 이 옆으로
                    # 미끄러져 추적이 어긋난 것 (11/23 Webots: 추적 +0.9° 를 믿고 성공 -> 참 각도 4° 넘게 틀려 팔이 '안 닿음' 되풀이).
                    # 옆면 직선은 15° 안 직선만 잡으므로 판 끝 짧은 면이 아님 -> 라이다로 확인
                    self.log('  끝 확인: 라이다 옆면 %d 장이 서로 맞고 추적 (%.1f cm, %+.1f°) 과 달라 라이다로 확인 (%.1f cm, %+.1f°)' % (
                        len(lid_), 100 * (sw * pd_[0] - 0.11), math.degrees(pd_[1]), 100 * (sw * med_[0] - 0.11), math.degrees(med_[1])))
                    ms_ = lid_
        else:
            ms_ = [m_ for m_ in raw_ if m_ is not None]
        # 확인은 라이다로 본 옆면만 (등록 가구 값은 확인이 아님): 예전에는 라이다 옆면이 한 장도 없으면 등록 가구 값으로 '간격 3.2 cm' 성공이라 했고,
        # 자세가 0.5 m·20° 틀린 날 (가짜 세상: 경유점으로 여러 번 돈 뒤) 판과 먼 곳에 선 채 성공 -> 놓기 단계까지 감 (참 앞뒤 54 cm)
        ms_ = [x for x in ms_ if x is not None and x['src'] != '등록 가구']
        if not ms_ and trk is not None:
            # 5 장 모두 추적과 다름 (판 끝에서 다른 선): 추적값 (마지막으로 받은 라이다 옆면 + 짧은 odom) 으로 확인
            d2, p2 = self._line_from_odom(trk, self.io.odom_pose())
            ms_ = [{'d': d2, 'phi': p2, 'src': '추적 (odom)'}]
            self.log('  끝 확인 5 장이 모두 추적한 옆면과 달라 추적값으로 확인')
        if not ms_:
            return self._fail_park(name, '판 옆면이 안 보임', t)
        gap_f = float(np.median([sw * x['d'] - 0.11 for x in ms_]))
        phi_f = float(np.median([x['phi'] for x in ms_]))
        e = compose(inv(sp), self.pose())
        PK = self.c['park_ok']
        gmin_, gmax_ = [float(x) for x in PK.get('gap_range_m', [0.005, 0.08])]
        yaw_fix, yaw_acc, yaw_fail = float(PK['yaw_deg']), float(PK.get('accept_yaw_deg', 6.0)), float(PK.get('fail_yaw_deg', 10.0))
        cgap_ = float((self.c.get('park') or {}).get('contact_gap_m', 0.003))
        if gmin_ <= gap_f <= gmax_ and yaw_fix < abs(math.degrees(phi_f)) <= yaw_fail:
            # 11/23 리드: 간격이 맞고 닿을 위험이 없으면 몇 ° 비스듬함으로 빠졌다 다시 하지 않는다 (18:54 Webots: '면과 5.2°' 로 빠졌다 다시 -> 몇 분).
            # 그 자리에서 잰 각만큼 한 번 돌리고 (회전 쓸기 검사 그대로, 막히면 안 돌림) 남은 각이 accept_yaw_deg 안이면 받아들인다.
            # 잰 각은 아래 자세 (set_anchor_pose) 에 들어가 팔 요청의 LIMO 틀 좌표·방향에 반영됨
            p0_ = self.pose()[2]
            self.side_wall = (sw, want)
            old_tol = self.c['yaw_tol_deg']
            self.c['yaw_tol_deg'] = 1.0
            try:
                self._guarded(self.rotate_to, la.wrap(p0_ + phi_f), sp)
            except Abort as e2:
                self.log('  끝 각도 고치기 회전 못 함: %s' % e2)
            finally:
                self.c['yaw_tol_deg'] = old_tol
                self.side_wall = None
            turned = la.wrap(self.pose()[2] - p0_)
            self.log('  끝 확인 면 각도 %+.1f° (%.0f° 넘음, %.0f° 안) -> 그 자리에서 %+.1f° 돌림, 남은 각 %+.1f°' % (
                math.degrees(phi_f), yaw_fix, yaw_fail, math.degrees(turned), math.degrees(la.wrap(phi_f - turned))))
            phi_f = la.wrap(phi_f - turned)
        bad = []
        if not (gmin_ <= gap_f <= gmax_):
            bad.append('간격 %.1f cm' % (100 * gap_f))
        gap_corner_f = gap_f - float(self.c['body_front_m']) * abs(math.tan(phi_f))
        if abs(math.degrees(phi_f)) > yaw_acc:
            bad.append('면과 %.1f°' % math.degrees(phi_f))
        elif gap_corner_f <= cgap_:
            bad.append('몸 모서리 간격 %.1f cm (닿음)' % (100 * gap_corner_f))
        elif abs(math.degrees(phi_f)) > yaw_fix:
            self.log('  면 각도 %+.1f° 는 %.0f° 넘지만 %.0f° 안, 모서리 간격 %.1f cm -> 받아들임 (자세에 각도 반영)' % (
                math.degrees(phi_f), yaw_fix, yaw_acc, 100 * gap_corner_f))
        self.log('  옆면 따라가기 끝: 간격 %.1f cm, 면 각도 %+.1f°, 앞뒤 (등록+odom) %+.1f cm, 멈춘 기준 %s (%s)' % (
            100 * gap_f, math.degrees(phi_f), 100 * e[0], stop_how, ms_[0]['src']))
        self.note_exit_geo(name)
        if bad:
            return self._fail_park(name, ', '.join(bad), t)
        if stop_how != 'odom':
            # 라이다로 본 판 앞 끝으로 멈췄으면 그 자리가 자리 (앞뒤), 좌우·방향은 옆면 -> LIMO 자세를 그 값으로
            self.set_anchor_pose(compose(sp, (0.0, sw * (want - (gap_f + 0.11)), -phi_f)))
        else:
            self.set_anchor_pose(compose(sp, (e[0], sw * (want - (gap_f + 0.11)), -phi_f)))
        self.unc_set(0.02, 0.5)
        if kind == 'table' and self.reg.get(self.reg_key_of(name)):
            self.reg[self.reg_key_of(name)]['used'] = True
            self.lock_seats(self.reg_key_of(name))
        getattr(self.io, 'parked', lambda n: None)(name)
        res = {'stage': 'park_' + name, 'ok': True, 's': round(time.time() - t, 1), 'gap_cm': round(100 * gap_f, 1),
               'yaw_deg': round(math.degrees(phi_f), 1), 'stop': stop_how, 'move_s': round(self.tm_move, 1),
               'err': {'fwd_m': e[0], 'left_m': sw * (want - (gap_f + 0.11)), 'turn_deg': -math.degrees(phi_f)}}
        self.results.append(res)
        self.event('park', **res)
        return True

    def line_fix(self, name, sp, nm, tries=2):
        """판 끝 앞 nm (판 옆 아님) 에서 줄과 좌우 tol_side 또는 각도 tol_yaw 넘게 틀리면: 같은 줄 뒤 nm + back 점을 향해 짧게 후진
        (방금 지나온 칸, max_reverse_m 안) -> 줄 방향으로 돌고 -> 곧게 nm 점까지 (그 사이 좌우를 각도로 고침) -> 모서리 다시 재기. 반환 새 sp."""
        G = self.c.get('geom') or {}
        tol_side = float(G.get('enter_side_m', 0.015))
        tol_yaw = float(G.get('enter_yaw_deg', 1.5))
        back = max(float(self.c['max_reverse_m']), float((self.c.get('lane_follow') or {}).get('back_m', 0.35)))   # 줄 따라 다시 붙을 거리 (0.35 m 면 오차 약 1/10)
        for k in range(tries):
            Q = compose(sp, (-nm, 0.0, 0.0))
            e = compose(inv(Q), self.pose())
            if abs(e[1]) <= tol_side and abs(math.degrees(la.wrap(e[2]))) <= tol_yaw:
                return sp
            self.log('  판 앞 %.2f m 에서 좌우 %+.1f cm, %+.1f° -> 줄 뒤 %.2f m 로 물러나 다시 맞춤 (%d/%d)' % (
                nm, 100 * e[1], math.degrees(e[2]), back, k + 1, tries))
            self.event('line_fix', name=base_name(name), dy=float(e[1]), dth_deg=math.degrees(e[2]))
            # 지금 방향 그대로 back 만큼 물러난 뒤 줄을 따라 (follow_line, 방향으로 좌우를 고침) 다시 nm 점까지. 예전처럼 B·Q 를 향해
            # 제자리에서 돌았다 곧게 가는 것은 짧은 거리라 큰 회전이 들어 오차가 커졌다 (비홀로노믹)
            p = self.pose()
            try:
                self._guarded(self.straight_to, compose(p, (-back, 0.0, 0.0))[:2], p[2], sp, True)
            except Abort as e_:
                if '막힘' not in str(e_):
                    raise
                self.log('  뒤가 막혀 물러나기 못 함 -> 그 자리에서 줄 따라')
            self.side_wall = (-1.0 if (self.eg(base_name(name)) or {}).get('side', 'right') == 'right' else 1.0,
                              0.11 + float((self.eg(base_name(name)) or {}).get('gap_m', 0.03)))
            try:
                self._guarded(self.follow_line, sp, -nm, sp)
            finally:
                self.side_wall = None
            if self.corner_fix(name) is not None:
                sp = self.station_pose(name)
        return sp

    def follow_line(self, sp, x_to, near_to=None):
        """줄(자리 틀 sp 의 x 축) 을 따라 앞으로 x_to 까지 가며 좌우 오차를 방향으로 고친다 (차동 구동용, 제자리 회전 없음).
        자리 틀에서 LIMO (x, y, th): 목표 방향 th_ref = -atan(k_y * y) (±lane.max_steer_deg), w = k_head * (th_ref - th).
        진동하지 않는 근거: 줄 근처에서 선형화하면 y' = v th, th' = k_head (-k_y y - th) -> s^2 + k_head s + k_head k_y v = 0,
        감쇠비 zeta = sqrt(k_head / (4 k_y v)). k_head 2.0, k_y 5.0 /m, v 0.08 m/s 면 zeta 1.12 (과감쇠 = 부호가 바뀌는 진동 없음),
        느린 극 s = (-k_head + sqrt(k_head^2 - 4 k_head k_y v)) / 2 = -0.55 /s -> 좌우 오차가 약 0.15 m 갈 때마다 1/e. 끝 조건 = 줄 방향 앞뒤로 x_to 에 닿음 (한 번 지나감, 되풀이 없음).
        끝에서 줄 방향과 lane.end_yaw_deg 넘게 틀리면 그 자리에서 작게 돌려 맞춘다 (판 앞, 아직 판 옆 아님)."""
        L_ = self.c.get('lane_follow') or {}
        k_y, k_h = float(L_.get('k_y', 5.0)), float(L_.get('k_head', 2.0))
        steer = math.radians(float(L_.get('max_steer_deg', 15.0)))
        c = self.c
        t0, ok = time.time(), 0
        try:
            while True:
                e = compose(inv(sp), self.pose())
                left = x_to - e[0]
                self._move_left = left
                if left < 0.005:
                    self.send(0.0, 0.0)
                    ok += 1
                    if ok >= 3 or not self.live:
                        break
                    time.sleep(0.05)
                    continue
                vmax, wmax = self._lims(near_to)
                v = max(0.02, min(vmax, self.park_v(left), c['k_lin'] * left))
                th_ref = -math.atan(k_y * min(1.0, 0.08 / v) * e[1])     # 빠를 때 감쇠비 유지 (11/22 속도 올림)
                th_ref = max(-steer, min(steer, th_ref))
                w = max(-wmax, min(wmax, k_h * la.wrap(th_ref - e[2])))
                self.send(v, w)
                if not self.live:
                    self.log('  [DRY] 줄 따라 %+.2f m 예정' % left)
                    break
                self.motion_track()
                if time.time() - t0 > c['step_time_s']:
                    raise Abort('줄 따라가기 시간 초과')
                time.sleep(0.05)
        finally:
            self._move_left = None
        e = compose(inv(sp), self.pose())
        if abs(math.degrees(e[2])) > float(L_.get('end_yaw_deg', 1.5)) and self.live:
            old = c['yaw_tol_deg']
            c['yaw_tol_deg'] = 0.7
            try:
                self.rotate_to(sp[2], near_to)
            finally:
                c['yaw_tol_deg'] = old

    def fine_move(self, goal, near_to):
        """줄 맞추기용 작은 이동: 회전 -> 직진 -> 회전을 좁은 허용치(5 mm, 0.7°)로 (drive_to 기본 2 cm·2° 로는 1~2 cm 를 못 고침).
        판 앞 (자리 뒤 approach m) 에서만 쓴다."""
        old = (self.c['pos_tol_m'], self.c['yaw_tol_deg'])
        self.c['pos_tol_m'], self.c['yaw_tol_deg'] = 0.005, 0.7
        try:
            self.drive_to(goal, near_to=near_to)
        finally:
            self.c['pos_tol_m'], self.c['yaw_tol_deg'] = old

    def cam_corner(self, name, sp0, r, s, n=4):
        """본체 깊이·컬러로 식기함 판의 LIMO 쪽 앞 모서리 (자리 틀 sp0 의 xy) 를 잰다 (리드 11/19: 라이다만으로 재지 말고 카메라와 합침).
        스커트 없는 식기함 = 검은 상판(깊이 거의 0) + 흰 종이컵 다리 4개 (깊이 잘 나옴):
          - 상판 높이(geom.<종류>.board_z) 점이 30 개 넘으면 상판 앞 끝면·옆 끝을 그 점으로 직접.
          - 아니면 다리(2 cm ~ 상판 아래) 덩어리마다 원 중심 -> LIMO 쪽 다리 둘로 긴 변 방향, 가까운 다리 + 판이 다리보다 나온 양
            ((판 - 다리 간격)/2, 등록 치수 size·legs) = 모서리.
          - 컬러: 그 모서리를 화면에 비춰, 그 높이 띠에서 검은 상판 / 밝은 바닥·배경이 갈리는 열과 3 cm 안에서 맞는지 확인.
        반환 {'m': (2,), 'var': m², 'th': rad 또는 None, 'how', 'n'} 또는 None (안 보임·확인 실패, 이유는 self._cam_why)."""
        self._cam_why = ''
        hs = self.spec['holder']
        Lb, Wb = [float(v) for v in hs['size']]
        Ll, Wl = [float(v) for v in (hs.get('legs') or (Lb, Wb))]
        rleg = float(hs.get('leg_r', 0.029))
        outs = []
        for _ in range(n):
            f = self.io.depth_frame()
            time.sleep(0.1)
            if f is None:
                continue
            z, K = f
            xb, yb, h, fit = depth_cloud(z, K, self.c)
            p = self.pose()
            T = compose(inv(sp0), p)                      # base -> 자리 틀
            ct, st_ = math.cos(T[2]), math.sin(T[2])
            X, Y = T[0] + ct * xb - st_ * yb, T[1] + st_ * xb + ct * yb
            # 등록 판 둘레 10 cm 안 점만
            c_, y_ = r['center'], r['yaw']
            cc = compose(inv(sp0), (c_[0], c_[1], y_))
            u_ = np.array([math.cos(cc[2]), math.sin(cc[2])])
            dX, dY = X - cc[0], Y - cc[1]
            la_, lb_ = dX * u_[0] + dY * u_[1], -dX * u_[1] + dY * u_[0]
            inn = (np.abs(la_) < r['dims'][0] / 2 + 0.10) & (np.abs(lb_) < r['dims'][1] / 2 + 0.10)
            cam = np.array(compose(T, (float(self.c['cam_xyz'][0]), float(self.c['cam_xyz'][1]), 0.0))[:2])
            zb, zt = [float(v) for v in (self.spec.get(r.get('kind', 'holder')) or {}).get('board_z') or hs.get('board_z') or (0.09, 0.162)]
            board = inn & (h > zb + 0.01) & (h < zt + 0.01)      # 상자 상판 앞 끝면 (라이다 높이 위)
            legs = inn & (h > 0.02) & (h < zb - 0.01)            # 종이컵 다리
            # 상판 높이 학습 시료 (리드 11/19: board_z 도 실행기가 잼): 상판 점이 거의 없으면 (검은 상판) 흰 다리 꼭대기 = 상판 아래.
            # 다리 띠는 지금 board_z 와 상관없이 넓게 (2~25 cm) 보고, 상판 점이 보이면 그 위 끝 = 윗면
            wide = inn & (h > 0.02) & (h < 0.25)
            if board.sum() < 30 and wide.sum() >= 30:
                self.boardz_obs.setdefault(r.get('kind', 'holder'), []).append((float(np.percentile(h[wide], 97)), float('nan')))
            elif board.sum() >= 30:
                self.boardz_obs.setdefault(r.get('kind', 'holder'), []).append((zb, float(np.percentile(h[board], 98))))
            if board.sum() >= 30:
                # 상판 점으로 모서리를 잴 때는 그 모서리가 카메라 시야 안이어야 한다: 판 앞 0.55 m 에서는 판 끝 모서리가 카메라
                # 바로 옆(앞 2 cm, 옆 12 cm)이라 시야 밖이고, 보이는 상판 점의 가장 앞(5 %) 이 모서리보다 17~20 cm 뒤라
                # '모서리가 22.4 cm 뜀' 이 됐다 (11/19 18:59 실물). 시야 밖이면 상판 점으로는 안 잼 (다리·라이다·앞 회차 값으로)
                locs = [compose(inv(T), (q[0], q[1], 0.0))[:2] for q in
                        [compose(inv(sp0), (q2[0], q2[1], 0.0))[:2] for q2 in rect_corners(r['center'], r['yaw'], r['dims'])]]
                cand = sorted(locs, key=lambda q: abs(q[1] - float(self.c['cam_xyz'][1])))[:2]
                qc = min(cand, key=lambda q: q[0])
                Zc = qc[0] - float(self.c['cam_xyz'][0])
                vis = Zc > 0.25 and abs(math.degrees(math.atan2(qc[1] - float(self.c['cam_xyz'][1]), Zc))) < float(self.c.get('depth_fov_deg', 33.0)) - 3.0
                if vis:
                    ay = np.abs(Y[board])
                    m = np.array([float(np.percentile(X[board], 5)), s * float(np.percentile(ay, 5))])
                    outs.append((m, None, 'board'))
                    continue
                self._cam_why = '상판 모서리가 카메라 시야 밖 (앞 %.2f m)' % Zc
            if legs.sum() < 15:
                continue
            P = np.stack([X[legs], Y[legs]], axis=1)
            # 다리 덩어리: 3 cm 격자 이웃으로 묶기
            key = np.floor(P / 0.03).astype(int)
            lab = -np.ones(len(P), int)
            cells = {}
            for i, k in enumerate(map(tuple, key)):
                cells.setdefault(k, []).append(i)
            nl = 0
            for k0 in cells:
                if lab[cells[k0][0]] >= 0:
                    continue
                stack = [k0]
                while stack:
                    k = stack.pop()
                    if k not in cells or lab[cells[k][0]] >= 0:
                        continue
                    for i in cells[k]:
                        lab[i] = nl
                    stack += [(k[0] + a, k[1] + b) for a in (-1, 0, 1) for b in (-1, 0, 1)]
                nl += 1
            C = []
            for L in range(nl):
                q = P[lab == L]
                if len(q) < 8 or np.ptp(q[:, 0]) > 0.10 or np.ptp(q[:, 1]) > 0.10:
                    continue
                C.append(gd.circle_center(q, rleg, cam))
            if not C:
                continue
            C = np.array(C)
            # 등록 위치로 다리 4 개 자리를 예상해 짝짓는다 (가까운 다리가 카메라 시야 밖이면 먼 다리만 보임 -> 그걸 가까운 다리로
            # 오인하면 모서리가 50 cm 틀림, 가짜 세상 판 앞 0.55 m)
            ex_c = [np.array(q) for q in rect_corners((cc[0], cc[1]), cc[2], (Ll, Wl))]
            # LIMO 쪽 (|y| 작은) 두 다리, 그 중 x 가 작은 것 = 가까운 다리
            ex_side = sorted(sorted(ex_c, key=lambda q: abs(q[1]))[:2], key=lambda q: q[0])
            uu = (ex_side[1] - ex_side[0]) / np.linalg.norm(ex_side[1] - ex_side[0])
            got = {}
            for k_, q in enumerate(ex_side):
                dd = np.linalg.norm(C - q, axis=1)
                if dd.min() < 0.08:
                    got[k_] = C[int(np.argmin(dd))]
            if not got:
                continue
            th = None
            if 0 in got and 1 in got and abs(np.linalg.norm(got[1] - got[0]) - Ll) < 0.04:
                uu = (got[1] - got[0]) / np.linalg.norm(got[1] - got[0])
                th = math.atan2(uu[1], uu[0])
            nL = np.array([-uu[1], uu[0]])
            if nL[1] * s > 0:                               # LIMO 쪽 (자리 틀 y = 0 쪽) 을 향하게
                nL = -nL
            ms = [q - uu * ((Lb - Ll) / 2 + k_ * Ll) + nL * (Wb - Wl) / 2 for k_, q in got.items()]
            m = np.mean(ms, axis=0)
            outs.append((m, th, 'legs'))
        if len(outs) < 2:
            self._cam_why = '깊이로 판·다리를 못 봄 (%d/%d 장)' % (len(outs), n)
            return None
        M = np.array([o[0] for o in outs])
        m = np.median(M, axis=0)
        var = max(float(np.mean(np.sum((M - m) ** 2, axis=1))), 0.008 ** 2)
        ths = [o[1] for o in outs if o[1] is not None]
        th = float(np.median(ths)) if ths else None
        how = outs[-1][2]
        # 컬러 확인: 모서리(판 높이 0.14)를 화면에 비추고, 그 높이 띠에서 검은 판이 끝나는 열을 찾음
        img = self.io.color()
        conf = None
        if img is not None:
            g = img.mean(axis=2) if img.ndim == 3 else img
            f = self.io.depth_frame()
            K = f[1] if f is not None else None
            p = self.pose()
            qb = compose(inv(p), compose(sp0, (float(m[0]), float(m[1]), 0.0)))
            uv = project(K, self.c, qb[0], qb[1], float(self.c['floor_z']) + 0.14) if K is not None else None
            if uv is not None and 0 <= uv[0] < g.shape[1]:
                Zc = qb[0] - float(self.c['cam_xyz'][0])
                v0 = int(np.clip(uv[1], 0, g.shape[0] - 1))
                band = g[max(0, v0 - 12):v0 + 12]
                dark = (band < float(self.c.get('dark_max', 90))).mean(axis=0)
                u0 = int(uv[0])
                w = int(min(120, 0.08 * K[0] / max(Zc, 0.1)))
                lo_, hi_ = max(1, u0 - w), min(g.shape[1] - 1, u0 + w)
                # 판은 LIMO 쪽이 아닌 쪽 (s=+1 왼쪽 -> 화면 왼쪽, 작은 u) 에 있다: 판 쪽 열은 어둡고 반대는 밝음
                cols = [u for u in range(lo_, hi_) if (dark[u - 1] > 0.5) != (dark[u] > 0.5)]
                if cols:
                    ut = min(cols, key=lambda u: abs(u - uv[0]))
                    dy = abs(ut - uv[0]) * Zc / K[0]
                    conf = dy <= 0.03
                    if not conf:
                        self._cam_why = '컬러 검은 상판 끝이 깊이 모서리와 %.1f cm 다름' % (100 * dy)
                        return None
        if conf is None:
            var *= 4.0                                      # 컬러로 확인 못 함: 덜 믿음
        return {'m': m, 'var': var, 'th': th, 'how': how + ('+컬러' if conf else ''), 'n': len(outs)}

    def corner_fix(self, name, n=5):
        """줄 맞추는 곳에서 판 앞 끝면(정면으로 보임)의 LIMO 쪽 끝 = 자리 쪽 변의 모서리를 재서, 등록 위치로 계산한 모서리와 다른 만큼
        (자리 틀 앞뒤 dx, 좌우 dy) 을 낸다. 식탁은 65/61 중 어느 변인지 안 가려 가운데가 2 cm 틀릴 수 있어서 (가짜 세상 간격 4.9 cm)."""
        b = base_name(name)
        kind = self.kind_of(name)
        r = self.reg.get(self.reg_key_of(name))
        g = (self.eg(b) or {})
        if not r:
            return None
        s = -1.0 if g.get('side', 'right') == 'right' else 1.0
        sp0 = self.station_pose(b)
        if b in self.st_off:
            sp0 = compose(sp0, inv(self.st_off[b]))
        loc = [compose(inv(sp0), (q[0], q[1], 0.0))[:2] for q in rect_corners(r['center'], r['yaw'], r['dims'])]
        side_c = sorted(loc, key=lambda q: abs(q[1]))[:2]          # LIMO 쪽 변의 두 모서리 (판 전체가 한쪽에 있으므로 |y| 가 작은 둘)
        exp = np.array(min(side_c, key=lambda q: q[0]))           # 그중 뒤 (LIMO 가 다가가는 쪽)
        meas, meas_legs = [], []
        for _ in range(n):
            sr = self.io.scan_raw()
            time.sleep(0.1)
            if sr is None:
                continue
            a, rr = sr
            F = gd.extract(float(a[0]), float(a[1] - a[0]), rr, self.c['lidar_x'], self.spec)
            p = self.pose()
            T = compose(inv(sp0), p)
            best = None
            for ln in F['lines']:
                for end, pt in ((0, ln['p0']), (1, ln['p1'])):
                    q = np.array(compose(T, (float(pt[0]), float(pt[1]), 0.0))[:2])
                    uq = np.array(compose(T, (float(ln['u'][0]), float(ln['u'][1]), 0.0))[:2]) - np.array(T[:2])
                    if abs(uq[0]) > math.sin(math.radians(20)) or np.linalg.norm(q - exp) > 0.10:
                        continue
                    if gd._end_kind(F, ln, end) not in ('free', 'corner', 'graze'):
                        continue          # 가까이서는 끝면도 비스듬해 'graze' 로 나옴. 모서리 다음 옆면은 검어서 안 보이므로 끝 = 모서리
                    sgn = 1.0 if (q - np.array(compose(T, (float(ln['c'][0]), float(ln['c'][1]), 0.0))[:2])) @ uq > 0 else -1.0
                    q = q + sgn * uq * gd._half_sp(F, ln['beams'][end])          # 끝 = 마지막 점 + 빔 간격 절반
                    if uq[1] < 0:
                        uq = -uq
                    if best is None or np.linalg.norm(q - exp) < np.linalg.norm(best[0] - exp):
                        best = (q, math.atan2(-uq[0], uq[1]))
            if best is not None:
                meas.append(best)
            # 다리 4 개(3 개) 직사각형: 이 장에서 다리가 보이면 그 직사각형(+ 상판 크기)으로 모서리·방향을 잰다 (리드 11/19:
            # 끝면 방향을 끝면 직선 2~5 장으로 정하지 말 것. 실물 19:27 끝면 방향 -6.6° -> +11.0° 로 흔들려 0.90 m 에서 좌우 12.5 cm)
            for h in gd.find_holders(F, self.spec, kind):
                if h['reject']:
                    continue
                hc = np.array(compose(T, (h['center'][0], h['center'][1], 0.0))[:2])
                rc = np.array(compose(inv(sp0), (r['center'][0], r['center'][1], 0.0))[:2])
                if np.linalg.norm(hc - rc) > 0.15:
                    continue
                hy = la.wrap(h['yaw'] + T[2])
                ry = la.wrap(r['yaw'] - sp0[2])
                th_l = yaw_near(hy, ry, sym_of(kind)) - ry
                cs_l = [np.asarray(q, float) for q in rect_corners(hc, ry + th_l, r['dims'])]
                sc = sorted(cs_l, key=lambda q: abs(q[1]))[:2]
                meas_legs.append((np.array(min(sc, key=lambda q: q[0])), float(th_l)))
                break
        lid = None
        if len(meas_legs) >= 2:
            # 다리로 잰 것이 있으면 그것 (원 중심이라 비스듬히 봐도 덜 흔들리고, 방향은 다리 직사각형 = 긴 변 방향)
            M = np.array([q for q, _ in meas_legs])
            ml = np.median(M, axis=0)
            vl = max(float(np.mean(np.sum((M - ml) ** 2, axis=1))), 0.008 ** 2)
            lid = (ml, vl, float(np.median([a_ for _, a_ in meas_legs])))
            meas = meas_legs
        elif len(meas) >= max(2, n // 2):
            M = np.array([q for q, _ in meas])
            ml = np.median(M, axis=0)
            vl = max(float(np.mean(np.sum((M - ml) ** 2, axis=1))), 0.008 ** 2)
            # 방향은 끝면 직선으로 정하지 않는다 (짧은 검은 끝면을 비스듬히 보면 방향이 ±10° 흔들림): 등록 방향 그대로 (0)
            lid = (ml, vl, 0.0)
        # 라이다 + 카메라 합치기 (리드 11/19: 스커트 없는 검은 상판은 라이다 끝점이 흔들림, 실물 좌우 -0.5 ~ +8.0 cm).
        # 카메라 값과 3 cm 넘게 다르면 라이다를 버리고, 비슷하면 측정 분산으로 가중 평균. 카메라가 못 보는 가까운 점(판 앞 0.55 m:
        # 모서리가 카메라 시야 밖)에서는 이번 접근에서 카메라로 맞춘 값(등록 위치)에 odom 오차만큼 분산을 더해 같은 규칙으로 본다.
        cam = self.cam_corner(name, sp0, r, s) if kind == 'holder' else None
        prior = None
        if cam is None and kind == 'holder' and b in self.cam_ref:
            p0, v0 = self.cam_ref[b]
            pc = self.pose()
            dd = math.hypot(pc[0] - p0[0], pc[1] - p0[1])
            prior = {'m': exp.copy(), 'var': v0 + (0.03 * dd) ** 2 + 0.004 ** 2, 'th': 0.0, 'how': '카메라로 맞춘 값 + odom %.2f m' % dd}
        ref = cam or prior
        src = ''
        # 좌우 치우침 원인 가리기용 기록 (리드 11/19 저녁: 실물 LIMO 가 줄보다 왼쪽 약 3 cm): 같은 순간 라이다·카메라가 잰 모서리와
        # 거리 (자리 틀). 차이가 거리에 비례하면 라이다(또는 카메라) 장착 각도, 일정하면 장착 위치·다른 특징
        try:
            e_r = compose(inv(sp0), self.pose())
            self.event('corner_sources', name=b, dist=round(float(-e_r[0]), 3), exp=[round(float(x), 4) for x in exp],
                       lidar=None if lid is None else [round(float(x), 4) for x in lid[0]], lidar_n=len(meas), legs=len(meas_legs),
                       cam=None if cam is None else [round(float(x), 4) for x in cam['m']], cam_how=None if cam is None else cam['how'])
        except Exception:  # noqa: BLE001
            pass
        if lid is None and ref is None:
            self.log('  모서리 보정: 앞 끝면 모서리를 못 찾음 (라이다 %d/%d 장%s) -> 등록 위치 그대로' % (
                len(meas), n, ', 카메라: ' + self._cam_why if kind == 'holder' and self._cam_why else ''))
            return None
        if lid is None:
            if cam is None:
                return None                                  # 라이다도 카메라도 이번에 못 봄 (예전 값만 있음)
            m, th, src = cam['m'], (cam['th'] if cam['th'] is not None else 0.0), '카메라만 (%s)' % cam['how']
        elif ref is None:
            m, th, src = lid[0], lid[2], '라이다'
        else:
            ml, vl, thl = lid
            dl = float(np.linalg.norm(ml - ref['m']))
            if dl > 0.03:
                m = ref['m']
                th = ref['th'] if ref['th'] is not None else thl
                src = '라이다 버림 (카메라 %s 와 %.1f cm 다름)' % (ref['how'], 100 * dl)
                if cam is None:
                    self.log('  모서리 보정 %s: %s -> 등록 위치 그대로' % (b, src))
                    return None
            else:
                w = ref['var'] / (ref['var'] + vl)          # 라이다 가중
                m = ref['m'] + w * (ml - ref['m'])
                th = thl if ref['th'] is None or cam is None else (w * thl + (1 - w) * ref['th'])
                src = '라이다 %.0f%% + %s (%.1f cm 차)' % (100 * w, ref['how'], 100 * dl)
        meas = meas or [None] * 2
        d = m - exp
        # 거리마다 다른 특징 (리드 11/19 19:13 실물): 줄 맞추는 곳(약 1.15 m)에서는 상판 끝면을, 판 앞 0.90·0.55 m 에서는 다른 것(다리·
        # 상판 아래 끝 등)을 보아 늘 7.5~10 cm 일정하게 달랐다. 그래서 '같은 특징 기준' 으로 맞춘다: 거리 띠·측정 방법마다
        # 줄 맞추는 곳 기준과의 일정한 차이(특징 차이) 를 자동으로 재서 기억하고 (furniture_geom.yaml 의 종류별 feat_off),
        # 그 띠의 측정에서 빼고 쓴다. 장마다 다른 값(진짜 튐)만 버린다.
        e_s = compose(inv(sp0), self.pose())
        band = 'b%02d' % int(round(max(0.0, -e_s[0]) * 10))
        cat = 'cam' if (src.startswith('카메라') or '라이다 버림' in src) else ('lidar' if src.startswith('라이다') and '%' not in src else 'mix')
        fkey = '%s_%s' % (band, cat)
        offs = ((self.learned.get(kind) or {}).get('feat_off') or {}) if hasattr(self, 'learned') else {}
        off = np.asarray(offs.get(fkey, [0.0, 0.0]), float)
        d_raw = d.copy()
        if np.any(off):
            d = d - off
            m = m - off
            src += ', 특징 차이 %s %+.1f/%+.1f cm 뺌' % (fkey, 100 * off[0], 100 * off[1])
        # 앞 회차보다 3 cm 넘게 뛰는 값: 바로 버리지 않고 '다음 측정과 같은지' 로 가른다 (11/19 오후 15:37 실물에서 넣은 규칙을 고침)
        st_ = self.cf_state.setdefault(b, {'n': 0, 'pend': None})
        jump = float(np.linalg.norm(d))
        # 리드 11/19 저녁: 도착이 먼저 (성공 기준 간격 0.5~8 cm, 앞뒤 ±5 cm, 방향 ±5°). 고칠 양이 그 범위로 설명되면 (좌우 2.5 cm =
        # 간격 목표 3 cm 에서 0.5 cm 까지, 앞뒤 5 cm 안) 튐으로 보지 않고 그대로 받아 이어서 간다. 넘을 때만 아래 튐/특징 차이 판정
        PK = self.c.get('park_ok') or {}
        lat_tol = float(PK.get('side_m_jump', 0.025))
        out_rng = abs(d[1]) > lat_tol or abs(d[0]) > float(PK.get('fwd_m', 0.05))
        if st_['n'] > 0 and out_rng:
            pd = st_['pend']
            if pd is not None and float(np.linalg.norm(d - pd[0])) <= 0.03 and d[1] * s < -0.015:
                # 일정한 차이인데 판이 몸 쪽으로 더 가깝다고 나옴 -> 다른 특징일 수도 있지만 안전 쪽으로 그 값을 기준으로 받는다
                # (가짜 세상 회귀: 실제 등록 오차 5.4 cm 를 '특징 차이' 로 두고 들어가다 몸이 판에 닿음)
                self.log('  모서리 보정 %s: 두 번 이어서 같은 차이 %.1f cm 이고 판이 몸 쪽으로 더 가까움 -> 안전하게 그 값을 기준으로' % (b, 100 * jump))
            elif pd is not None and float(np.linalg.norm(d - pd[0])) <= 0.03:
                # 두 번 이어서 (거리 띠가 달라도) 3 cm 안으로 같은 차이 = 일정한 차이 -> 튐이 아니라 '기준 고침': 이 띠·방법의
                # 특징 차이로 기억하고 (다음부터 뺌), 이번 등록·자세는 그대로 둔다 (줄 맞추는 곳 기준 = 상판 끝면을 계속 씀)
                offs = dict(offs)
                offs[fkey] = [round(float(x), 4) for x in (off + d)]
                offs[pd[1]] = [round(float(x), 4) for x in pd[2]]
                ent = self.learned.setdefault(kind, {})
                ent['feat_off'] = offs
                if self.live:
                    save_yaml(self.learned_path(), self.learned)
                self.log('  모서리 보정 %s: 줄 맞추는 곳 기준과 일정하게 %.1f cm 다름 (두 번 이어서 3 cm 안: %s) -> 튐이 아니라 '
                         '다른 특징 -> 특징 차이로 기억하고 기준은 그대로' % (b, 100 * jump, ', '.join('%s %+.1f/%+.1f' % (k_, 100 * v[0], 100 * v[1]) for k_, v in offs.items())))
                self.event('feature_offset', name=b, offs=offs)
                st_['pend'] = None
                st_['n'] += 1
                return None
            st_['pend'] = (d.copy(), fkey, (off + d).copy())
            self._cf_jump = (b, jump)
            self.log('  모서리 보정 %s: 고칠 양 %.1f cm 가 앞 회차보다 3 cm 넘게 다름 (%s, %s) -> 이번 값은 안 씀 (다음 측정과 같으면 특징 차이)' % (
                b, 100 * jump, src, fkey))
            self.event('corner_fix_jump', name=b, dx=float(d[0]), dy=float(d[1]), key=fkey)
            return None
        st_['n'] += 1
        st_['pend'] = None
        if cam is not None:
            self.cam_ref[b] = (self.pose(), cam['var'] if lid is None else min(cam['var'], lid[1]))
        if r.get('from_map'):
            # 정해진 맵 가구 (크기·방향을 맵에서 앎): 틀린 것은 가구가 아니라 LIMO 자세 -> LIMO 자세를 고친다.
            # (11/19 재현 씨앗 208: 예전처럼 가구를 옮기면 LIMO 자세 오차를 따라 가구 등록이 15 cm 씩 밀려, 지도에 남은 진짜 판과 모델이
            #  두 겹이 되어 들어가는 줄이 막힘)
            ce = np.array(compose(sp0, (exp[0], exp[1], 0.0))[:2])
            cm = np.array(compose(sp0, (m[0], m[1], 0.0))[:2])
            a0 = sp0[2]
            # 잰 모서리(cm, 방향 a0 + th) -> 맵 모서리(ce, 방향 a0): 그 강체 변환을 LIMO 자세에 건다
            C = compose((ce[0], ce[1], a0), inv((cm[0], cm[1], a0 + th)))
            P = self.pose()
            P2 = compose(C, P)
            ok_, dp, dyw = self.unc_gate(P, P2)
            if not ok_:
                self.log('  모서리 보정 %s: LIMO 자세로는 %.0f cm·%.1f° 라 불확실성 밖 -> 안 씀' % (b, 100 * dp, math.degrees(dyw)))
                return None
            self.anchor = compose(C, self.anchor)
            self.unc_set(0.015, 0.7)
            r['confirmed'] = True
            r['verified'] = True
            self.log('  모서리 보정 %s: 앞 끝면 모서리가 계산보다 앞뒤 %+.1f cm, 좌우 %+.1f cm, 끝면 방향 %+.1f° (%d 장, %s) -> LIMO 자세 고침 (맵 가구)' % (
                b, 100 * d[0], 100 * d[1], math.degrees(th), len(meas), src))
            self.event('corner_fix', name=b, dx=float(d[0]), dy=float(d[1]), dth_deg=math.degrees(th), n=len(meas), robot=True)
            return d
        # 가까이서 잰 모서리가 먼 데서 등록한 위치보다 정확하다 -> 등록한 가구 자체를 고친다 (모서리를 축으로 돌리고 옮김).
        # 그러면 자리 계산·장애물 검사의 가구 모델 점·지도가 모두 같은 가구를 본다 (자리만 따로 옮기면 모델 점이 3 cm 어긋나 통로에 걸림)
        key = self.reg_key_of(name)
        ce = np.array(compose(sp0, (exp[0], exp[1], 0.0))[:2])
        cm = np.array(compose(sp0, (m[0], m[1], 0.0))[:2])
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        cn = cm + R @ (np.asarray(r['center'], float) - ce)
        r['center'] = [round(float(cn[0]), 4), round(float(cn[1]), 4)]
        r['yaw'] = round(float(la.wrap(r['yaw'] + th)), 5)
        if 'face' in r:
            r['face'] = round(float(la.wrap(r['face'] + th)), 5)
        r['confirmed'] = True                  # 가까이서 모서리까지 맞음 = 이 가구가 맞다
        self.reg[key] = r
        self.log('  모서리 보정 %s: 앞 끝면 모서리가 계산보다 앞뒤 %+.1f cm, 좌우 %+.1f cm, 끝면 방향 %+.1f° (%d 장, %s) -> 등록 위치 고침' % (
            b, 100 * d[0], 100 * d[1], math.degrees(th), len(meas), src))
        self.geo_apply(quiet=True)
        self.event('corner_fix', name=b, dx=float(d[0]), dy=float(d[1]), dth_deg=math.degrees(th), n=len(meas))
        return d

    def cam_far_end(self, name, exp_x, s_, n=3):
        """판 옆을 따라 들어가는 중 (자리 0.15 m 앞): 컬러 사진에서 검은 상판 옆면의 먼 끝 (LIMO 앞쪽 모서리) 을 잰다.
        옆면은 화면 그쪽 가장자리에서 가운데 쪽으로 멀어지며, 가장 가운데 쪽 검은 열 = 먼 모서리. 옆면 좌우 거리는 라이다 옆면
        (side_line, 가까운 부분은 정면이라 정확) -> x = 카메라 x + (옆면 y - 카메라 y) / tan(방위). 판 높이 띠의 줄은 깊이로 맞춘 바닥으로.
        반환 base x 측정 목록 (스커트 없는 상판은 라이다 끝점이 흔들려 front_fix 가 0/6 장)."""
        L = self.side_line(name)                     # 7 장 (다리만 보이는 장이 섞이면 3 장으로는 자주 모자람 -> 앞뒤를 odom 으로만 가서 1.5 cm 짧았음)
        if L is None:
            return []
        yf = s_ * abs(float(L['d']))
        x0, y0, h0 = [float(v) for v in self.c['cam_xyz']]
        out = []
        for _ in range(n):
            f = self.io.depth_frame()
            img = self.io.color()
            if f is None or img is None:
                break
            z, K = f
            fx, cx, fy, cy = K[0], K[2], K[4], K[5]
            _, _, _, ok_, (a, b) = depth_cloud(z, K, self.c, want_fit=True)
            g = img.mean(axis=2) if img.ndim == 3 else img
            Zc = max(0.08, exp_x - x0)
            rows = [int(cy - fy * ((hh + a + b * Zc) - h0) / Zc) for hh in (0.155, 0.125)]
            r0, r1 = max(0, min(rows)), min(g.shape[0], max(rows) + 1)
            if r1 - r0 < 3:
                continue
            dark = (g[r0:r1] < float(self.c.get('dark_max', 90))).mean(axis=0)
            W_ = g.shape[1]
            cols = range(0, int(cx)) if s_ > 0 else range(W_ - 1, int(cx), -1)      # 그쪽 가장자리 -> 가운데
            u_end, seen = None, False
            for u in cols:
                if dark[u] >= 0.6:
                    seen, u_end = True, u
                elif seen and dark[u] < 0.4:
                    break
            if u_end is None:
                continue
            t = -(u_end - cx) / fx                        # base y/x 방향 기울기
            if t * s_ <= 0.05:
                continue
            xe = x0 + (yf - y0) / t
            if abs(xe - exp_x) < 0.12:
                out.append(float(xe))
            time.sleep(0.1)
        return out

    def front_fix(self, name, n=6):
        """판 옆을 따라 들어가는 중: 옆면의 먼 쪽 끝 (LIMO 앞쪽 모서리) 을 라이다로 재서, 등록 가구의 그 모서리와 앞뒤로 다른 만큼 고친다.
        가까운 쪽 모서리는 판 앞에서 이미 쟀으므로 (corner_fix) 두 끝 사이 = 실제 변 길이 -> 변 가운데를 그 차이의 절반만큼, 변 길이를 그 차이만큼.
        (odom 은 1 m 에 약 3 cm 틀려 예전에는 앞뒤가 -1.5~-5.5 cm). 끝이 진짜 끝(free/corner)일 때만."""
        key = self.reg_key_of(name)
        r = self.reg.get(key)
        b = base_name(name)
        g = self.eg(b) or {}
        if not r:
            return False
        s_ = -1.0 if g.get('side', 'right') == 'right' else 1.0
        want = 0.11 + self.side_gap(b)
        p = self.pose()
        h = np.array([math.cos(p[2]), math.sin(p[2])])
        cs = [np.asarray(q) for q in rect_corners(r['center'], r['yaw'], r['dims'])]
        loc = [compose(inv(p), (q[0], q[1], 0.0))[:2] for q in cs]
        side_c = sorted(range(4), key=lambda i: abs(loc[i][1]))[:2]     # LIMO 쪽 변의 두 모서리
        far_i = max(side_c, key=lambda i: loc[i][0])
        near_i = min(side_c, key=lambda i: loc[i][0])
        exp = np.array(loc[far_i])
        meas = []
        for _ in range(n):
            sr = self.io.scan_raw()
            time.sleep(0.1)
            if sr is None:
                continue
            a, rr = sr
            F = gd.extract(float(a[0]), float(a[1] - a[0]), rr, self.c['lidar_x'], self.spec)
            best = None
            for ln in F['lines']:
                if abs(float(ln['u'][1])) > math.sin(math.radians(10)) or abs(abs(float(ln['c'][1])) - want) > 0.04 or ln['c'][1] * s_ < 0:
                    continue
                end = 1 if ln['p1'][0] > ln['p0'][0] else 0
                q = ln['p1'] if end == 1 else ln['p0']
                if abs(q[0] - exp[0]) > 0.12 or gd._end_kind(F, ln, end) not in ('free', 'corner'):
                    continue
                q = np.array(q) + np.array([gd._half_sp(F, ln['beams'][end]), 0.0])
                best = q
            if best is not None:
                meas.append(best[0])
        # 카메라와 합치기 (리드 11/19): 컬러 사진의 검은 상판 옆면 먼 끝. 라이다와 3 cm 넘게 다르면 라이다를 버리고, 비슷하면 평균
        cm = self.cam_far_end(name, float(exp[0]), s_) if self.kind_of(name) == 'holder' else []
        src = '라이다'
        if len(meas) < max(2, n // 2):
            if len(cm) < 2:
                self.log('  옆면 앞 끝을 못 잼 (라이다 %d/%d 장, 카메라 %d 장) -> 앞뒤는 odom' % (len(meas), n, len(cm)))
                return False
            meas, src = cm, '카메라만 (라이다 %d/%d 장)' % (len(meas), n)
        elif len(cm) >= 2:
            ml, mc = float(np.median(meas)), float(np.median(cm))
            vl = max(float(np.var(meas)), 0.006 ** 2)
            vc = max(float(np.var(cm)), 0.006 ** 2)
            if abs(ml - mc) > 0.03:
                meas, src = cm, '라이다 버림 (카메라와 %.1f cm 다름)' % (100 * abs(ml - mc))
            else:
                w = vc / (vc + vl)
                meas, src = [mc + w * (ml - mc)], '라이다 %.0f%% + 카메라' % (100 * w)
        d = float(np.median(meas)) - float(exp[0])
        if abs(d) < 0.003:
            return True
        if abs(d) > 0.08:
            # 등록보다 8 cm 넘게 다름 = 변 길이 잘못이 아니라 다른 판이 붙었거나 끝을 잘못 봄 -> 앞뒤 고치기에 안 씀 (자리는 이 판 위라 그대로 안전)
            self.log('  옆면 앞 끝이 등록과 %+.0f cm 다름 (다른 판이 붙었을 수 있음) -> 앞뒤는 odom' % (100 * d))
            self.event('front_fix_skip', name=b, d=d)
            return False
        if r.get('from_map') or self.kind_of(name) == 'holder':
            # 맵 가구·식기함(크기 60x40 고정)은 변 길이를 앎: 먼 끝이 d 만큼 멀게 보이면 LIMO 가 d 만큼 뒤에 있는 것 -> LIMO 자세를 앞뒤로 고침
            # (예전: 식기함도 변 길이를 d 만큼 바꿔 가운데가 d/2 만 고쳐짐)
            P = self.pose()
            self.set_anchor_pose((P[0] - h[0] * d, P[1] - h[1] * d, P[2]))
            self.log('  옆면 앞 끝: 등록보다 앞뒤 %+.1f cm (%d 장, %s) -> LIMO 자세 앞뒤 고침 (크기를 아는 가구)' % (100 * d, len(meas), src))
            self.event('front_fix', name=b, d=d, n=len(meas), robot=True)
            return False          # 자리는 그대로 (sp 다시 계산 필요 없음)
        # 가까운 쪽 모서리는 그대로, 먼 쪽 끝을 d 만큼: 변 가운데 d/2, 그 변 길이 + d
        L_old = float(np.linalg.norm(cs[far_i] - cs[near_i]))
        k = 0 if abs(L_old - float(r['dims'][0])) < abs(L_old - float(r['dims'][1])) else 1
        dims = list(r['dims'])
        dims[k] = round(float(dims[k]) + d, 4)
        c_new = np.asarray(r['center'], float) + h * d / 2
        r['center'] = [round(float(c_new[0]), 4), round(float(c_new[1]), 4)]
        r['dims'] = dims
        self.log('  옆면 앞 끝: 등록보다 앞뒤 %+.1f cm (%d 장, %s) -> 변 길이 %.3f m 로 고침, 자리 다시 계산' % (100 * d, len(meas), src, dims[k]))
        self.event('front_fix', name=b, d=d, n=len(meas), length=dims[k])
        self.geo_apply(quiet=True)
        return True

    def note_exit_geo(self, name):
        """빠지는 거리 = 판 앞 끝 (등록한 크기로 계산) + 회전 여유."""
        b = base_name(name)
        kind = self.kind_of(name)
        r = self.reg.get(self.reg_key_of(name))
        if not r:
            return
        rc = max(float(self.c['rotate_body_r']), self.rot_clear()) + float(self.c['exit_margin_m'])     # 쥔 물체만큼 더 (회전 검사와 같은 반지름)
        p = self.pose()
        cs = rect_corners(r['center'], r['yaw'], r['dims'])
        rel = [compose(inv(p), (q[0], q[1], 0.0))[:2] for q in cs]
        fx = max(q[0] for q in rel)
        g = (self.eg(b) or {})
        lat = 0.11 + float(g.get('gap_m', 0.03))
        need = fx + math.sqrt(max(0.0, rc * rc - lat * lat))
        self.exit_need[b] = need
        self.log('  빠지는 거리: 판 앞 끝 x %.2f m (등록 크기), 옆 %.2f m -> 앞으로 %.2f m 가면 회전 가능' % (fx, lat, need))

    def edge_geo(self, name):
        """놓을 점 계산용 면 (place_plan 의 edge_now 대신): 면 가운데 앞뒤 = 등록 위치 + odom, 좌우·각도 = 지금 옆 곧은 면."""
        b = base_name(name)
        g = (self.eg(b) or {})
        s = -1.0 if g.get('side', 'right') == 'right' else 1.0
        seat = self.station_pose(b)                       # 접시 자리: 면 가운데가 LIMO 앞 arm_x, 옆 -(0.11+gap)
        mid_w = compose(seat, (float(self.c['layout']['arm_x']), s * (0.11 + float(g.get('gap_m', 0.03))), 0.0))
        p = self.pose()
        mid = np.array(compose(inv(p), mid_w)[:2])
        L = self.side_line(name)
        if L is None:
            return None
        phi = L['phi']
        mid[1] = L['d'] + math.tan(phi) * mid[0]          # 좌우는 지금 면 (그 앞뒤 위치에서)
        r = self.reg.get('table') or {}
        return {'phi': phi, 'd': L['d'], 'mid': mid, 'front': mid, 'n': L['n'], 'L': float(g.get('length_m', 0.63)), 'back_cut': True}

    def go_station(self, name, tries=None):
        """자리로 가서 주차. 실패하면 빠졌다가 다시 들어가기를 retries 번 (판 옆에서 옆으로 옮기지 않는다)."""
        n = 1 + int(self.c.get('retries', 1)) if tries is None else tries
        for k in range(n):
            if k:
                self.log('== %s 다시 주차 (%d/%d): 빠졌다가 같은 줄로 다시 들어감' % (name, k + 1, n))
                rr_ = self.reg.get(self.reg_key_of(name)) or {}
                try:
                    d_b = float(rect_dist(np.array([self.pose()[:2]]), np.asarray(rr_['center'], float), rr_['yaw'], rr_['dims'])[0]) \
                        if rr_.get('center') is not None else 0.0
                except (Abort, KeyError):
                    d_b = 0.0
                try:
                    if d_b > 0.45:
                        # 판 옆까지 가지도 못하고 실패 (출발점으로 길이 없음 등, 11/23 Webots: 식기함 옆에서 식탁 '같은 줄로 -1.94 m 앞으로' 빠지려 함)
                        # -> 빠질 판이 없음. 지금 자리에서 지도 길로 다시
                        self.log('  판에서 %.2f m 떨어져 있음 (판 옆이 아님) -> 빠지기 없이 지금 자리에서 다시' % d_b)
                    else:
                        self.back_out(name)
                except NoPath as e:
                    # 같은 줄로 빠지는 길이 옮겨지지 않는 물체에 막힘 (11/22 Webots f): 실행 전체를 멈추지 않고 지금 자리에서 지도 길로 출발점부터 다시
                    self.log('  같은 줄로 못 빠짐 (%s) -> 지금 자리에서 지도 길로 다시 주차' % e)
            if self.geo_on():
                rk = self.reg_key_of(name)
                rr = self.reg.get(rk) or {}
                if rr.get('gone_checked') and not rr.get('verified'):
                    self.geo_ensure(self.kind_of(name), rk)       # 가까이서도 안 보인 맵 위치 -> 버리고 찾기
                if self.reg.get(self.reg_key_of(name)) is None:
                    r = self._fail_park(name, '%s 가 등록 안 됨 (찾기 실패 또는 합쳐짐)' % self.reg_key_of(name), time.time())
                elif (self.c.get('park_mode') or 'side_follow') == 'side_follow':
                    r = self.park_side(name)
                else:
                    r = self.park_geo(name)
            else:
                r = self.park(name)
            if r is True:
                return True
            if r == 'abort':
                break
        self.say('check')
        return False

    def back_out(self, name):
        """판 옆에서 빠진다: 앞으로 (판 끝 + 회전 여유) -> 바깥쪽 경유점 -> (다음 park 가) 자리 뒤 줄.
        판 옆에 들어가기 전(줄 맞추는 곳)에서 실패했으면 빠질 필요 없이 줄 맞추는 곳으로 다시 간다."""
        b = base_name(name)
        if not self.at_board:
            self.log('  판 옆에 들어가기 전에 실패 -> 줄 맞추는 곳부터 다시')
            # 판 끝 바로 앞(판 앞 0.55 m 점 등)에서 실패했으면 먼저 지금 방향 그대로 곧게 물러난다. 그 자리에서 뒤의 줄 맞추는 곳으로
            # 가라고 하면 Nav2 가 판 앞에서 제자리 회전부터 하는데, 회전이 판(등록 가구 칸)에 닿는다고 보면 RotationShim 이 회전을
            # 안 하고 MPPI 에 넘겨 w 0.03~0.07 로 40 s 를 돌았다 (11/19 18:59 실물). 물러나서 판에서 떨어진 뒤 돈다
            r = self.reg.get(self.reg_key_of(name))
            if r is not None:
                p = self.pose()
                P = np.array([compose(p, (dx_, dy_, 0.0))[:2] for dx_ in (-0.161, 0.0, 0.161) for dy_ in (-0.11, 0.0, 0.11)])
                d = float(rect_dist(P, r['center'], r['yaw'], r['dims']).min())
                need = float((self.c.get('lane_follow') or {}).get('clear_rot_m', 0.30))
                if d < need:
                    bm = min(float((self.c.get('lane_follow') or {}).get('back_m', 0.35)), need - d + 0.10)
                    self.log('  판에서 %.2f m -> 돌기 전에 곧게 %.2f m 물러남' % (d, bm))
                    try:
                        self._guarded(self.straight_to, compose(p, (-bm, 0.0, 0.0))[:2], p[2], None, True)
                    except Abort as e_:
                        if '막힘' not in str(e_):
                            raise
                        self.log('  뒤가 막혀 못 물러남: %s' % e_)
            return
        self.depart(name)
        w = self.wall_of(b)
        if w is None:
            return
        s = w[0]
        sp = self.station_pose(name)
        out = compose(sp, (0.0, -s * float(self.c.get('retry_out_m', 0.35)), 0.0))
        self.log('  바깥 경유점 (자리 옆 %.2f m 바깥)' % self.c.get('retry_out_m', 0.35))
        self.geo_drive(out, final_yaw=False)

    def park(self, name):
        """두 단계 주차 (판 옆에서는 곧게만 움직인다):
        1) 자리 뒤 approach m 의 같은 줄(name#pre)로 가서 그 자리 모양(다리 또는 옆면 직선)으로 줄을 맞춘다 (비스듬히 옮기기는 여기서만, 판 앞).
        2) 그 줄을 따라 곧게 들어간다 (in: 좌우는 고치지 않고 앞뒤·방향만). 3) 좌우가 side_ok 넘게 틀리면 실패 -> 빠졌다가 다시."""
        b = base_name(name)
        sp = self.station_pose(name)
        pre_name = name + '#pre'
        pre = self.station_pose(pre_name)
        t = time.time()
        g = self.eg(b)
        s = (-1.0 if g.get('side', 'right') == 'right' else 1.0) if g else 0.0
        self.log('== %s 로 이동 (자리 뒤 %.2f m 의 같은 줄에서 들어감)' % (name, self.approach(b)))
        for v in (self.c.get('via') or {}).get(b) or []:     # 가구를 가로지르지 않게 기록해 둔 경유점 (demo.sh pose <경유점 이름>)
            vp = self.station_pose(v)
            self.log('  경유점 %s' % v)
            self.drive_to(vp, final_yaw=False)
        p = self.pose()
        d = math.hypot(pre[0] - p[0], pre[1] - p[1])
        if d <= self.c['far']['check_every_m'] and not g:
            # 가까워도 들어가기 전에 한 번: 자리 쪽으로 돌아(빈 곳) 깊이·라이다 다리로 자세를 고친다 (먼 길 뒤 odom 이 20 cm 넘게 틀릴 수 있음)
            self._guarded(self.rotate_to, math.atan2(sp[1] - p[1], sp[0] - p[0]), None)
            self.far_locate(b)
        if d > self.c['far']['check_every_m']:
            # 멀면: 목표 쪽으로 돌고 -> 카메라·라이다로 자리를 찾아 자세를 고친 뒤 -> 일정 거리마다 다시 고치며 다가간다
            self._guarded(self.rotate_to, math.atan2(sp[1] - p[1], sp[0] - p[0]), None)
            self.far_locate(b)
            while True:
                p = self.pose()
                d = math.hypot(pre[0] - p[0], pre[1] - p[1])
                if d <= self.c['far']['check_every_m'] or not self.live:
                    break
                h = math.atan2(pre[1] - p[1], pre[0] - p[0])
                self._guarded(self.rotate_to, h, sp)
                step = d - self.c['far']['check_every_m'] * 0.8
                self._guarded(self.straight_to, (p[0] + step * math.cos(h), p[1] + step * math.sin(h)), h, sp)
                self._guarded(self.rotate_to, math.atan2(sp[1] - self.pose()[1], sp[0] - self.pose()[0]), sp)
                self.far_locate(b)
        # 줄 맞추는 곳보다 lane_out_m 바깥에 선다: 면에 너무 붙으면 옆면이 아주 비스듬히 보여 점이 모자라다 (가짜 세상: 면 연장선에서 6 cm 면 놓침)
        self.at_board = False
        self.geo_drive(compose(pre, (0.0, -s * float(self.c.get('lane_out_m', 0.05)), 0.0)), near_to=sp)
        st = self.find_legs(pre_name)
        if st is None:
            return self._fail_park(name, '자리 모양(다리/옆면)을 못 찾음', t)
        self.log('  자리 찾음 (%s): %s' % (st.get('source', 'legs'), la.fmt_err(st)))
        if st.get('source') == 'edge' and g:
            self.edge_len_note(name, g)
        r = self.align(pre_name, 'lane', self.c['lane'])
        if not r.get('success') and not r.get('dry'):
            return self._fail_park(name, 'lane: ' + r.get('message', ''), t)
        st = self.feed.get().get('station') or st          # 줄을 맞춘 뒤(자리를 정면에 두고) 본체 카메라로 확인
        if not self.confirm_target(pre_name, st):
            return self._fail_park(name, '라이다 모양은 맞지만 본체 카메라로 확인 안 됨', t)
        lim = dict(self.c['in'])
        lim['max_fwd_m'] = self.approach(b) + float(lim.pop('extra_fwd_m', 0.15))
        lim['max_offset_m'] = self.approach(b) + 0.3
        self.side_wall = (s, 0.11 + float(g['gap_m'])) if g else None
        self.at_board, self.board_at = True, name
        try:
            r = self.align(name, 'in', lim)
        finally:
            self.side_wall = None
        if r.get('dry'):
            self.results.append({'stage': 'park_' + name, 'ok': None, 'dry': True})
            return True
        e = r.get('errors') or {}
        side_ok, yaw_ok, fwd_ok = float(self.c['park_ok'].get('side_m', 0.025)), float(self.c['park_ok']['yaw_deg']), float(self.c['park_ok']['fwd_m'])   # 예전(teach) 주차
        bad = []
        if not r.get('success'):
            bad.append('in: ' + r.get('message', ''))
        if not abs(e.get('left_m', 9)) <= side_ok:
            bad.append('좌우 %.1f cm > %.1f' % (100 * e.get('left_m', float('nan')), 100 * side_ok))
        if not abs(e.get('turn_deg', 99)) <= yaw_ok:
            bad.append('회전 %.1f° > %.1f' % (e.get('turn_deg', float('nan')), yaw_ok))
        if not abs(e.get('fwd_m', 9)) <= fwd_ok:
            bad.append('앞뒤 %.1f cm > %.1f' % (100 * e.get('fwd_m', float('nan')), 100 * fwd_ok))
        self.note_exit(name)
        if g:
            self.edge_len_note(name, g)
        if bad:
            return self._fail_park(name, ', '.join(bad), t)
        getattr(self.io, 'parked', lambda n: None)(name)   # 가짜 세상: 참 오차 출력
        if self.live:
            # 맞춘 자리 = 그 자리 기록 -> odom 누적 오차를 지운다. 직선 자리(식탁)는 기록이 틀렸을 수 있어 '지금 추정 자세'를 배운다
            if g:
                s = -1.0 if g.get('side', 'right') == 'right' else 1.0
                it = item_of(name)
                da = along_of(self.c['items'][it]['uv'], s) - along_of(self.c['items']['plate']['uv'], s) if it else 0.0
                now = compose(self.pose(), (-e.get('fwd_m', 0.0), -e.get('left_m', 0.0), -math.radians(e.get('turn_deg', 0.0))))
                seat = compose(now, (-da, 0.0, 0.0))
                old = tuple(self.learned_pose.get(b) or self.poses[b])
                diff = compose(inv(old), seat)
                self.learned_pose[b] = seat
                self.log('  식탁 자리 배움: 기록보다 앞뒤 %+.1f cm, 좌우 %+.1f cm, %+.1f°' % (diff[0] * 100, diff[1] * 100, math.degrees(diff[2])))
            self.set_anchor_pose(compose(self.station_pose(name), (e.get('fwd_m', 0.0), e.get('left_m', 0.0), math.radians(e.get('turn_deg', 0.0)))))
        res = {'stage': 'park_' + name, 'ok': True, 's': round(time.time() - t, 1), 'err': e,
               'dist_cm': round(100 * r.get('distance_error_m', float('nan')), 1), 'yaw_deg': round(r.get('angle_error_deg', float('nan')), 2)}
        self.results.append(res)
        self.event('park', **res)
        return True

    def _fail_park(self, name, why, t):
        self.halt()
        self.log('!! %s 주차 실패: %s' % (name, why))
        b = base_name(name)
        if self.geo_on() and b in self.seat_side and self.kind_of(name) == 'table':
            # 11/24 리드 (후보 + 안 되면 다음 후보): 이 방향 (식탁이 LIMO 오른쪽/왼쪽 = 옆면의 어느 끝에서 들어가나) 을 막힘으로 기억하고
            # 남은 방향으로 자리를 다시 계산. 같은 방향만 계속 노리던 것 (Webots tl: 출발점 통로를 상자가 막아 남쪽을 빙빙)
            blk = self.c.setdefault('_park_block', {}).setdefault(b, [])
            cur = self.seat_side.get(b)
            if cur and cur not in blk:
                blk.append(cur)
                self.geo_apply(quiet=True)
                self.log('  %s 방향 (%s) 을 막힘으로 기억 -> 다음 후보: %s' % (b, cur, self.seat_side.get(b) if self.seat_side.get(b) not in blk else '없음 (다 막힘)'))
                self.event('park_block', at=b, side=cur)
        res = {'stage': 'park_' + name, 'ok': False, 'why': why, 's': round(time.time() - t, 1)}
        self.results.append(res)
        self.event('park', **res)
        return False

    def note_exit(self, name):
        """판 옆에서 빠져 제자리 회전해도 되는 앞으로 거리 = 판 앞 끝 + 회전 여유. 직선 자리는 옆면 앞 끝, 다리 자리는 앞 다리 + 판 돌출."""
        b = base_name(name)
        rc = max(float(self.c['rotate_body_r']), self.rot_clear()) + float(self.c['exit_margin_m'])     # 쥔 물체만큼 더 (회전 검사와 같은 반지름)
        st = self.feed.get().get('station') or {}
        e = st.get('edge_now')
        if st.get('source') == 'edge' and e:
            fx, lat = float(e['front'][0]), abs(float(e['d']))
        else:
            ent = la.load_stations(self.lcfg).get(name) or {}
            legs = np.asarray(ent.get('legs') or [[0.3, -0.2]])
            fx = float(legs[:, 0].max()) + float(self.c['holder_overhang_m'])
            lat = max(0.0, float(np.abs(legs[:, 1]).min()) - float(self.c['holder_overhang_m']))
        need = fx + math.sqrt(max(0.0, rc * rc - lat * lat)) if lat < rc else 0.0
        self.exit_need[b] = need
        self.log('  빠지는 거리: 판 앞 끝 x %.2f m, 옆 %.2f m -> 앞으로 %.2f m 가면 회전 가능' % (fx, lat, need))

    def depart(self, name):
        """자리를 같은 줄(lane)로 떠난다: 판 옆에서 바로 제자리 회전하면 판 모서리에 닿는다 (판 윗면은 라이다에 안 보임, 11/18 식기함 쓰러뜨림).
        앞으로 max(설정 m, 주차 때 잰 '판 앞 끝 + 회전 여유') 간다. 후진은 max_reverse_m 까지만이라 판 옆을 벗어나지 못하므로 쓰지 않는다."""
        b = base_name(name)
        if b == self.c['holder']:
            self.at_holder = False
        d = (self.c.get('depart_at') or {}).get(b) or self.c.get('depart') or {}
        if self.at_board and self.geo_on() and self.reg.get(self.reg_key_of(name)):
            # 빠지는 거리를 지금 다시 잼: 주차 때 (빈손) 잰 값은 집은 뒤 회전 반지름 (쥔 물체만큼 + carry_extra_m) 을 안 넣어
            # 빠진 뒤 첫 회전이 판 모서리에 막혀 '회전이 쓸고 지나갈 곳에 점' 을 되풀이하다 중단 (가짜 세상 11/22 밤, 숟가락 쥔 뒤)
            self.note_exit_geo(name)
        m = max(float(d.get('m', 0.55)), self.exit_need.get(b, 0.0))
        sp = self.pose()
        if self.at_board and b in self.poses and self.eg(b):
            # 판 옆: 지금 방향이 아니라 옆면 방향(주차 뒤 옆면으로 맞춘 자리 방향)으로 곧게. 1~2° 비스듬한 채 0.57 m 가면 몸 옆이 2 cm 판 쪽으로
            # 밀려 최소 간격 1.2 cm 검사에 걸림 (가짜 세상 11/19 밤, 간격 줄이기 뒤 빠지기)
            sp = (sp[0], sp[1], self.station_pose(b)[2])
        bl = self.board_line_now(name) if self.at_board else None
        if bl is not None:
            # 잰 옆면 방향으로 (등록 자리 방향이 틀렸어도 판과 나란히 빠짐)
            sp = (sp[0], sp[1], la.wrap(self.pose()[2] + self._line_from_odom(bl['L'], self.io.odom_pose())[1]))
        self.log('== %s 에서 같은 줄로 %.2f m 앞으로 (판 옆을 벗어난 뒤 회전)' % (name, m))
        self.side_wall = self.wall_of(b)
        self.board_line = bl
        ws_old = self.wait_s
        self.wait_s = float((self.c.get('depart') or {}).get('block_wait_s', 4.0))   # 앞이 막히면 40 s 말고 몇 초만 기다리고 뒤로
        try:
            self._guarded(self.straight_to, compose(sp, (m, 0.0, 0.0))[:2], sp[2], sp)
        except (Abort, Blocked) as e:
            self.wait_s = ws_old
            # 11/24 리드: 앞이 막히면 들어온 길로 뒤로 빠진다. 뒤는 라이다가 안 보이지만 방금 옆면을 따라 들어온 줄이라 비어 있음을 안다
            # (예전: 앞으로만 빠지려다 40 s 기다리고 중단). 판 뒤 끝을 회전 여유만큼 지날 때까지 같은 방향으로 후진
            if isinstance(e, Abort) and '막힘' not in str(e):
                raise
            r = self.reg.get(self.reg_key_of(name)) if self.geo_on() else None
            back = None
            if r is not None:
                p_ = self.pose()
                xs = [compose(inv((p_[0], p_[1], sp[2])), (q[0], q[1], 0.0))[0] for q in rect_corners(r['center'], r['yaw'], r['dims'])]
                back = max(0.0, -min(xs)) + float(self.c['geom'].get('clear_rot_m', 0.25)) + 0.05
            back = min(back if back is not None else 0.8, float((self.c.get('depart') or {}).get('max_back_m', 1.2)))
            self.log('  앞이 막힘 (%s) -> 들어온 줄로 %.2f m 뒤로 빠짐' % (e, back))
            self.event('depart_back', at=b, m=round(back, 2))
            self.halt()
            p_ = self.pose()
            self._guarded(self.straight_to, compose((p_[0], p_[1], sp[2]), (-back, 0.0, 0.0))[:2], sp[2], None, True)
        finally:
            self.wait_s = ws_old
            self.side_wall = None
            self.board_line = None

    def board_line_now(self, name):
        """판 옆에 선 채 옆 판 면을 여러 장으로 재서 _blocked 가 쓸 odom 틀 직선으로 (빠질 때 몸 옆 검사에서 판 면 잡음을 가르려고).
        판 앞 끝 = 등록 가구의 이쪽 옆면 앞 모서리. 못 재면 None (예전 규칙)."""
        b = base_name(name)
        if not self.eg(b) or not self.reg.get(self.reg_key_of(name)):
            return None
        L = self.side_line(name, n=5)
        if L is None:
            return None
        o = self.io.odom_pose()
        p = self.pose()
        r = self.reg[self.reg_key_of(name)]
        rel = sorted([compose(inv(p), (q[0], q[1], 0.0))[:2] for q in rect_corners(r['center'], r['yaw'], r['dims'])], key=lambda q: abs(q[1]))[:2]
        fx = max(rel, key=lambda q: q[0])
        return {'L': self._line_to_odom(L['d'], L['phi'], o), 'end': self._odom_xy(compose(p, (fx[0], fx[1], 0.0))), 'band': None}

    def wall_of(self, b):
        """판 옆면 (쪽, 거리): 식탁은 설정 간격, 식기함은 다리 기록 (가장 가까운 다리 - 판 돌출)."""
        g = self.eg(b)
        if g:
            return (-1.0 if g.get('side', 'right') == 'right' else 1.0, 0.11 + self.side_gap(b))
        legs = np.asarray((la.load_stations(self.lcfg).get(b) or {}).get('legs') or np.zeros((0, 2))).reshape(-1, 2)
        if not len(legs):
            return None
        sw = 1.0 if legs[:, 1].mean() > 0 else -1.0
        return (sw, max(0.12, float(np.abs(legs[:, 1]).min()) - float(self.c['holder_overhang_m'])))

    # ---- 팔
    def arm(self, req, stage):
        rid = 'demo_%s_%s' % (stage, datetime.now().strftime('%H%M%S'))
        req = dict(req, id=rid)
        t = time.time()
        ok, why = self.arm_idle()
        if not ok and self.live and self.io.arm_status() is not None:
            ok, why = self.arm_wait_idle(why, '팔 %s 요청' % stage)   # 앞 팔 일 (접기 등) 이 아직 끝나지 않음 -> 기다렸다가 보냄
        self.log('== 팔 %s: %s' % (stage, json.dumps(req, ensure_ascii=False)))
        if not self.live:
            self.log('  [DRY] /ts/arm/vision_req 안 보냄 (팔 상태: %s)' % ('준비됨' if ok else why))
            self.results.append({'stage': stage, 'ok': None, 'dry': True})
            return True
        if not ok:
            return self._arm_res(stage, False, '보내기 전: ' + why, t, {})
        self.finish_pending_arm()
        self.io.arm_req(req)
        out = {}
        ov = bool((self.c.get('overlap') or {}).get('enabled'))
        while True:
            try:
                self.check_stop()
            except Abort:
                self.io.arm_stop()
                raise
            v = self.io.vision() or {}
            if v.get('id') == rid and v.get('ok') is not None:
                out = v
                break
            if ov and stage.startswith(('pick', 'place')):
                ph = {e.get('phase'): e for e in getattr(self.io, 'arm_events', lambda r: [])(rid)}
                pick_ok = not stage.startswith('pick') or ('grasped' in ph and (ph['grasped'].get('held') is not False))
                if 'clear' in ph and pick_ok:
                    # 동작 겹치기 (팔 9-19): 팔이 가구에서 빠짐 = 주행해도 됨. 결과(사진·쥠 판단)는 주행하며 나중에 받는다
                    self.pending_arm = (rid, stage, t)
                    self.log('  팔 %s: clear 받음 (%.1f s) -> 바로 다음 이동, 결과는 나중에' % (stage, time.time() - t))
                    self.event('arm_clear', stage=stage, s=round(time.time() - t, 1))
                    self.results.append({'stage': stage, 'ok': True, 'why': 'clear (결과 대기)', 's': round(time.time() - t, 1), 'early': True})
                    return True
            if time.time() - t > float(self.c['arm_timeout_s']):
                self.io.arm_stop()
                return self._arm_res(stage, False, '시간 초과 %.0f s' % self.c['arm_timeout_s'], t, out)
            time.sleep(0.2)
        self.last_arm = out
        files = self.io.wrist_files(rid, self.logdir)
        self.log('  손목 사진: %s' % files)
        good = bool(out.get('ok')) and (stage != 'pick' or out.get('held') is not False)
        return self._arm_res(stage, good, out.get('why') or ('held=%s' % out.get('held')), t, out)

    def finish_pending_arm(self, timeout=30.0):
        """겹치기로 먼저 떠난 팔 요청의 결과를 받는다 (다음 팔 요청 전·끝에). 실패면 False (집기 실패면 그 물건은 실패로)."""
        pa = self.pending_arm
        if not pa:
            return True
        rid, stage, t = pa
        t1 = time.time()
        while time.time() - t1 < timeout:
            v = self.io.vision() or {}
            if v.get('id') == rid and v.get('ok') is not None:
                self.pending_arm = None
                self.last_arm = v
                files = self.io.wrist_files(rid, self.logdir)
                good = bool(v.get('ok')) and (not stage.startswith('pick') or v.get('held') is not False)
                self.log('  팔 %s 나중 결과: %s (손목 사진 %d)' % (stage, '성공' if good else '실패: %s' % v.get('why'), len(files)))
                self.event('arm_late', stage=stage, ok=good, why=v.get('why'))
                return good
            time.sleep(0.1)
        self.pending_arm = None
        self.log('  팔 %s 나중 결과가 %.0f s 안에 안 옴' % (stage, timeout))
        return False

    def _arm_res(self, stage, ok, why, t, out):
        res = {'stage': stage, 'ok': ok, 'why': why, 's': round(time.time() - t, 1),
               'held': out.get('held'), 'grip_pos': out.get('grip_pos'), 'n_looks': out.get('n_looks')}
        self.results.append(res)
        self.event('arm', **res, raw=out)
        self.log('  팔 %s %s: %s (%.0f s)' % (stage, '성공' if ok else '실패', why, res['s']))
        return ok

    # ---- 자리 기록 준비
    def setup_stations(self, items):
        """라이다 자리 파일에 계산한 자리를 넣는다 (다리 기록은 그대로):
        식탁 = 물건마다 '<식탁>@<물건>' (그 물건이 팔 앞 arm_x 에 오게 면 가운데 위치를 정한 직선 자리),
        모든 자리 = '<자리>#pre' (자리 뒤 approach m 에서 보일 모양: 줄 맞추는 곳)."""
        full = load_yaml(self.lcfg['stations_path'])
        st = full.setdefault('stations', {})
        lay = self.c['layout']
        for b, g in (self.c.get('edge_geom') or {}).items():
            s = -1.0 if g.get('side', 'right') == 'right' else 1.0
            if g.get('kind') == 'holder':      # 식기함 옆면 직선 자리: LIMO 가운데 = 판 가운데 + s0_m -> 면 가운데가 LIMO 앞 -s0_m
                ent = {'kind': 'lidar_edge_calc', 'edge': edge_geom_entry(g, -float(g.get('s0_m', 0.0)))}
                st[b] = ent
                st[b + '#pre'] = shift_entry(ent, self.approach(b))
                continue
            for it in items:
                mid_x = float(lay['arm_x']) - along_of(self.c['items'][it]['uv'], s)
                ent = {'kind': 'lidar_edge_calc', 'edge': edge_geom_entry(g, mid_x)}
                st['%s@%s' % (b, it)] = ent
                st['%s@%s#pre' % (b, it)] = shift_entry(ent, self.approach(b))
                self.log('직선 자리 %s@%s: 면 가운데가 LIMO 앞 %.3f m, 간격 %.2f m 에 오게' % (b, it, mid_x, g['gap_m']))
        b = self.c['holder']
        if (st.get(b) or {}).get('legs'):
            st[b + '#pre'] = shift_entry(st[b], self.approach(b))
        save_yaml(self.lcfg['stations_path'], full)
        return st

    # ---- 상태 (/ts/demo/status, 리모컨 앱: app/limo_remote/README 형식 + 덧붙인 칸)
    def table_assign(self):
        """앱용 {needed: 번호 없는 식탁이 있음, default: 자동 규칙으로 붙은 번호가 있음 (앱 지정·맵이 아님)}."""
        tabs = [v for v in self.reg.values() if v.get('kind') == 'table']
        return {'needed': any(not v.get('number') for v in tabs) or (not tabs and False),
                'default': any(v.get('number') and v.get('num_how') == 'auto' for v in tabs)}

    def set_status(self, **kw):
        """앱 형식 {state, step, item, result, message} + 덧붙임 {order, table, people, done, failed, left, error, seq, t}.
        단계가 바뀔 때마다 바로 보내고, run 중에는 1 초마다 다시 보낸다 (status_loop)."""
        self.st.update(kw)
        self.st['table_assign'] = self.table_assign()
        self.st['seq'] = self.st.get('seq', 0) + 1
        self.st['t'] = round(time.time(), 2)
        js = json.dumps(self.st, ensure_ascii=False)
        getattr(self.io, 'status', lambda j: None)(js)
        self.event('status', **{k: v for k, v in self.st.items() if k not in ('t',)})

    def scene_json(self):
        """앱 지도 (/ts/demo/scene): 등록 가구·지금 목표·길·출발 자리·LIMO, 모두 출발 자리(home) 기준 좌표 (x 앞, y 왼쪽, m, yaw rad).
        w = 긴 변, h = 짧은 변 (등록 치수). home 기록이 없으면 odom 틀 그대로 (frame 'odom')."""
        home = self.poses.get(self.c['start'])
        H = inv(tuple(home)) if home is not None else (0.0, 0.0, 0.0)

        def tf(x, y, yaw=0.0):
            q = compose(H, (x, y, yaw))
            return round(q[0], 3), round(q[1], 3), round(la.wrap(q[2]), 4)
        fur = []
        for k, v in sorted(self.reg.items()):
            x, y, yw = tf(v['center'][0], v['center'][1], v['yaw'])
            fur.append({'id': v.get('uid') or k, 'number': v.get('number'), 'number_by': v.get('num_how') if v.get('number') else None,
                        'merged': bool(v.get('merged')), 'kind': v.get('kind', k), 'x': x, 'y': y, 'yaw': yw,
                        'w': float(v['dims'][0]), 'h': float(v['dims'][1]), 'confirmed': bool(v.get('confirmed'))})
        out = {'frame': 'home' if home is not None else 'odom', 'furniture': fur, 'goal': None, 'path': [], 'table_numbering': self.numbering,
               'assign': self.assign,
               'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0} if home is not None else None}
        try:
            p = self.pose()
            x, y, yw = tf(*p)
            out['robot'] = {'x': x, 'y': y, 'yaw': yw}
        except Abort:
            out['robot'] = None
        if self.cur_goal is not None:
            x, y, yw = tf(*self.cur_goal[1])
            out['goal'] = {'name': self.cur_goal[0], 'x': x, 'y': y, 'yaw': yw}
        out['path'] = [list(tf(w[0], w[1])[:2]) for w in self.cur_path]
        self.scene_seq += 1
        out.update(seq=self.scene_seq, t=round(time.time(), 2))
        return json.dumps(out, ensure_ascii=False)

    def pub_scene(self):
        getattr(self.io, 'scene', lambda j: None)(self.scene_json())

    def step(self, step, it, msg):
        tn = {'none': '', 'auto': '식탁 번호: 자동 (시작 자리 LIMO 에서 가까운 식탁 = 1번), 앱에서 지정 가능', 'app': '식탁 번호: 앱 지정',
              'app+auto': '식탁 번호: 일부 앱 지정, 나머지 자동'}.get(self.numbering, self.numbering)
        if self.numbering == 'none' and any(v.get('kind') == 'table' for v in self.reg.values()):
            tn = '식탁 번호 지정 필요 (안 하면 자동)'
        self.set_status(state='running', step=step, item=it or '', result='', message=msg, table_numbering=self.numbering, table_note=tn)
        self.stage({'holder': 'to_holder', 'pick': 'scan', 'table': 'to_table'}.get(step, step))

    def stage(self, name):
        if self.on_stage is not None:
            self.on_stage(name)

    def status_loop(self):
        """1 초마다 상태를 다시 보내고, 실행 중에 온 주문은 거절을 상태로 알린다."""
        while not self._st_end:
            time.sleep(1.0)
            a = getattr(self.io, 'next_assign', lambda rn=None: None)(self)
            if a:
                self.log('식탁 번호 지정 받음: %s' % a)
                self.apply_assign(a)
            o = getattr(self.io, 'next_order', lambda: None)()
            if o:
                self.log('주문 "%s" 받음 - 실행 중이라 거절' % o)
                self.set_status(message='실행 중이라 주문 "%s" 를 받지 않았습니다' % o, rejected=o)
            else:
                self.set_status()
            self.pub_scene()

    # ---- 식기함에서 집기 (리드 11/19 밤): 물건마다 정한 주차 자리 없이 식기함 자리 하나 + 옆면 위 앞뒤 위치 s.
    #      옆면 가운데에 서서 scan -> 목표 물체 고르기 -> 안 닿으면 팔이 알려 준 만큼 옆면 따라 옮겨 서기 -> 다시 scan -> get object_id.
    #      함수마다 '한 번 시도하고 (성공, 이유 코드) 를 돌려줌'. 다시 하기 반복은 여기 두지 않는다 (BT 가 맡음).
    def holder_park(self, it=None):
        """식기함 옆면에 park_side (한 번 시도 -> (성공, 이유 코드)). 어느 옆면·어느 s 인지는 holder_plan (리드 11/22 네 옆면):
        지난 scan 으로 그 물건 위치를 알면 마지막 옆면에서 닿으면 그 옆면, 아니면 그 물체 구역 옆면 (막히면 다음 옆면).
        모르면 처음 옆면 (geo_station_poses 가 고른 긴 옆면) 가운데 s0_m. 출발점·멈출 자리는 식기함 등록 위치에서 계산."""
        b = self.c['holder']
        if self.at_holder and self.at_board:
            self.log('  이미 식기함 옆 (%s, s %+.2f m) -> 그 자리에서 scan' % (self.side_label(), self.holder_s))
            return True, 'ok'
        self.holder_gap = None
        if self.geo_on() and not self.geo_ensure('holder'):
            if b not in self.poses:
                return False, 'holder_not_found'
            self.log('  식기함을 크기로 못 찾음 -> 기록한 자리 %s 로 (보조)' % b)
        self.holder_sw = None
        plan = (self.holder_plan(it) if it else []) or [(None, float((self.eg(b) or {}).get('s0_m', 0.0)), None)]
        for n, s_, p_ in plan:
            self.holder_n, self.holder_s, self.holder_sw = n, s_, None
            sw_, s_ = self.pick_sw(self.cur_side(), s_, p_)
            self.holder_sw, self.holder_s = sw_, s_
            if n is not None or len(plan) > 1:
                self.log('  지난 scan 위치로 %s 에 섬 (s %+.2f m)' % (self.side_label(), s_))
            self.event('holder_side', side=self.cur_side(), rel=self.side_rel(), s=s_, how='park', sw=1.0 if self.holder_sw is None else self.holder_sw)
            if self.go_station(b):
                self.at_holder = True
                return True, 'ok'
            if self.at_board:              # 판 옆까지 들어갔다가 실패: 그 자리에서 돌지 않게 먼저 같은 줄로 빠진다
                self.depart(b)
                self.at_board = False
        # 계획한 옆면이 다 안 되면 (출발점·들어가는 줄에 장애물: 11/22 Webots 배치 g - 식기함-식탁 사이 상자가 처음 옆면 출발점 0.18 m 앞이라
        # 물건 4 개가 모두 '길이 없음' 으로 1 초 만에 실패) 막히지 않은 다른 옆면에 서 본다 (scan 뒤 물체 구역으로 다시 옆면을 고름)
        S = self.hsides()
        tried = {side_index(S, n) if n is not None else self.cur_side() for n, _s, _p in plan} if S else set()
        hc = np.asarray(self.reg['holder']['center'], float) if S else None
        here = np.array(self.pose()[:2])
        others = sorted([k for k in range(len(S)) if k not in tried],
                        key=lambda k: float(np.linalg.norm(hc + S[k]['u'] * S[k]['D'] - here)))
        for k in others:
            ok_f, why_f = self.side_free(k)
            if not ok_f:
                self.log('  다른 옆면 %s 도 막힘 (%s)' % (self.side_label(k), why_f))
                continue
            self.holder_n, self.holder_s, self.holder_sw = self._n_of(k), 0.0, None
            self.log('  계획한 옆면에 못 섬 -> 막히지 않은 %s 에 섬' % self.side_label(k))
            self.event('holder_side', side=k, rel=self.side_rel(), s=0.0, how='park_other', sw=1.0)
            if self.go_station(b):
                self.at_holder = True
                return True, 'ok'
            if self.at_board:
                self.depart(b)
                self.at_board = False
        return False, 'park_fail'

    def holder_plan(self, it):
        """지난 scan 으로 아는 그 물건 종류 물체 -> 설 옆면 후보 [(바깥 방향 각 또는 None = 처음 옆면, s)] (앞 것부터, 많아야 2 개).
        마지막 옆면(cur_side) 에서 닿는 물체가 있으면 그 옆면 하나 (옆면 바꾸지 않음). 위치를 모르면 []."""
        S = self.hsides()
        want = ARM_KIND.get(self.c['items'][it]['object'], self.c['items'][it]['object'])
        ps = [v['w'] for i, v in self.holder_known.items() if v['kind'] == want and (not self.fetch_id or i == self.fetch_id)]
        if not S or not ps:
            return []
        P = self.c.get('pick') or {}
        c = np.asarray(self.reg['holder']['center'], float)
        cur = self.cur_side()
        blocked = self.blocked_sides()
        cands = [side_candidates(S, c, p_, P, self.taught_x, blocked=blocked) for p_ in ps]
        for cl, p_ in zip(cands, ps):
            for k, s_ in cl:
                if k == cur:
                    return [(self._n_of(k), s_, p_)]
        best = min(((cl, p_) for cl, p_ in zip(cands, ps) if cl), key=lambda x: side_xy(S[x[0][0][0]], c, x[1])[0], default=None)
        if best is None:
            return []
        return [(self._n_of(k), s_, best[1]) for k, s_ in best[0][:2]]

    def furniture_side_fields(self, b):
        """팔 요청에 실을 가구 쪽 {"side": "left"|"right", "board_bearing_deg": 도}: 판·식탁이 LIMO 왼쪽/오른쪽 어느 쪽에 있는지 (주차한 쪽, pick.allow_right)와
        그 가구 가운데가 base_link 에서 보이는 방향 (앞 0°, 왼쪽 +, 도). 11/23 실물 17:32: 판이 LIMO 왼쪽인데 팔 scan 이 방향 없이 한 쪽 자세로만 가
        물체가 '없음'. 팔이 모르는 필드는 무시하면 예전과 같다 (docs/status/2026-11-23-arm-scan-side-request.md). 등록 가구 위치를 모르면 side 만."""
        g = self.eg(b) or {}
        out = {'side': 'left' if g.get('side', 'left') == 'left' else 'right'}
        try:
            r = (getattr(self, 'reg', None) or {}).get(self.reg_key_of(b))
            if r is not None and r.get('center') is not None:
                rel = compose(inv(self.pose()), (float(r['center'][0]), float(r['center'][1]), 0.0))
                out['board_bearing_deg'] = round(math.degrees(math.atan2(rel[1], rel[0])), 1)
        except Exception:
            pass
        return out

    def holder_scan(self, it):
        """팔 scan 한 번 -> 식기함 위의 그 물건 종류 물체 [{id, kind, xyz, reach: {ok, along_x_m, along_x_to_taught_m}}].
        reach 는 찍은 순간의 주차 자리 기준 (옮긴 뒤에는 다시 scan)."""
        self.stage('scan')
        if not self.live:
            return [], 'dry'
        P = self.c.get('pick') or {}
        old = self.c['arm_timeout_s']
        self.c['arm_timeout_s'] = float(P.get('scan_timeout_s', 40))
        try:
            req_ = dict({'cmd': 'scan', 'objects': [self.c['items'][it]['object']]}, **self.furniture_side_fields(self.c['holder']))
            ok = self.arm(req_, 'scan_' + it)
        finally:
            self.c['arm_timeout_s'] = old
        if not ok:
            return [], 'scan_fail'
        out, t_done = dict(self.last_arm or {}), time.time()
        objs = None
        while time.time() - t_done < float(P.get('objects_wait_s', 3.0)):
            o = getattr(self.io, 'arm_objects', lambda: None)()
            if o is not None and o[0] >= t_done - 0.6:
                objs = list((o[1] or {}).get('objects') or [])
                break
            time.sleep(0.1)
        if objs is None:                   # 목록을 못 받음: scan 결과의 seen 으로
            objs = [{'id': i, 'kind': str(i).split('#')[0], 'state': 'seen', 'where': 'holder'} for i in out.get('seen') or []]
        reach = out.get('reach') or {}
        want = ARM_KIND.get(self.c['items'][it]['object'], self.c['items'][it]['object'])
        self.scan_pose = self.pose()
        res = []
        known, ax = {}, []
        for o in objs:
            if o.get('state', 'seen') != 'seen' or o.get('where', 'holder') != 'holder':
                continue
            if o.get('xyz') is not None:      # 식기함 위 물체 전부 (다른 종류도): 옆면 고르기·같은 옆면끼리 묶기에 씀
                w_ = list(compose(self.anchor, (float(o['xyz'][0]), float(o['xyz'][1]), 0.0))[:2])
                known[o.get('id')] = {'kind': o.get('kind') or str(o.get('id', '')).split('#')[0], 'w': w_}
                r_ = reach.get(o.get('id')) or o.get('reach') or {}
                if r_.get('along_x_to_taught_m') is not None:    # 팔 가르친 쥐기 자리의 LIMO 앞 x = 물체 x - 가르친 자리까지
                    ax.append(compose(inv(self.scan_pose), (w_[0], w_[1], 0.0))[0] - float(r_['along_x_to_taught_m']))
            if (o.get('kind') or str(o.get('id', '')).split('#')[0]) != want:
                continue
            if self.fetch_id and o.get('id') != self.fetch_id:
                continue                   # 앱이 고른 물체만
            o = dict(o, reach=dict(reach.get(o.get('id')) or o.get('reach') or {}))
            if o.get('xyz') is not None:      # /ts/arm/objects 는 odom -> 기록 틀
                o['w'] = list(compose(self.anchor, (float(o['xyz'][0]), float(o['xyz'][1]), 0.0))[:2])
            res.append(o)
        # 11/23 15:08 실물: scan 결과 {"counts": {"plate": 1}, "seen": ["plate#1"], "reach": {}} 인데 /ts/arm/objects 목록에 그 물체가 없어
        # '없음' -> 물건 실패. 팔이 본 물체 (seen·counts) 는 목록에 없어도 넣고, reach 를 실은 결과에서 그 물체 reach 가 비면 '보였지만 안 닿음'
        # (reach_missing) 으로 본다 (자리 힌트 w 가 있으면 다른 옆면·간격 줄이기, 없으면 옆면을 따라 옮겨 가며 다시 scan: holder_pick 'search')
        has_reach = isinstance(out.get('reach'), dict)
        have = {o.get('id') for o in res}
        by_id = {o.get('id'): o for o in objs}
        for i in out.get('seen') or []:
            if str(i).split('#')[0] != want or i in have or (self.fetch_id and i != self.fetch_id):
                continue
            o0 = by_id.get(i) or {}
            if o0.get('where', 'holder') != 'holder':
                continue
            o = {'id': i, 'kind': want, 'state': 'seen', 'where': 'holder', 'reach': dict(reach.get(i) or o0.get('reach') or {})}
            if o0.get('xyz') is not None:
                o['w'] = list(compose(self.anchor, (float(o0['xyz'][0]), float(o0['xyz'][1]), 0.0))[:2])
            res.append(o)
            have.add(i)
        n_want = int((out.get('counts') or {}).get(want, 0) or 0)
        for j in range(max(0, n_want - len(res))):
            if self.fetch_id:
                break
            res.append({'id': '%s#?%d' % (want, j + 1), 'kind': want, 'state': 'seen', 'where': 'holder', 'reach': {}, 'unlocated': True})
        for o in res:
            if has_reach and not o['reach']:
                o['reach_missing'] = True
        if any(o.get('reach_missing') for o in res):
            self.log('  scan: %s 는 보였지만 reach 가 없음 -> 지금 자리에서 안 닿음으로 봄 (자리 힌트 %s)' % (
                ', '.join(o['id'] for o in res if o.get('reach_missing')), '있음' if any(o.get('w') for o in res if o.get('reach_missing')) else '없음'))
        self.holder_known = known
        if ax:
            self.taught_x = float(np.median(ax))
        self.log('  scan (%s, s %+.2f m, 간격 %.1f cm): %s' % (self.side_label(), self.holder_s, 100 * self.side_gap(self.c['holder']), ', '.join(
            '%s %s' % (o['id'], 'ok' if o['reach'].get('ok') else ('reach 없음 (안 닿음)' if o.get('reach_missing') else
                                                                    'along %s / 가르친 자리 %s' % (o['reach'].get('along_x_m'), o['reach'].get('along_x_to_taught_m'))))
            for o in res) or '없음'))
        self.event('holder_scan', item=it, s=self.holder_s, gap=self.side_gap(self.c['holder']), objects=res)
        return res, ('ok' if res else 'no_object')

    @staticmethod
    def move_of(o):
        """목표 물체에 닿게 옆면을 따라 옮길 양 (LIMO 앞 +): 가장 검증된 자리(along_x_to_taught_m) 가 있으면 그것, 없으면 가장 작은 이동(along_x_m)."""
        r = o.get('reach') or {}
        v = r.get('along_x_to_taught_m')
        return float(r['along_x_m']) if v is None and r.get('along_x_m') is not None else (None if v is None else float(v))

    def s_lim(self):
        """지금 식기함 옆면에서 LIMO 가운데가 옆면 가운데에서 갈 수 있는 앞뒤 한계 |s| (긴 옆면 60 cm 0.20, 짧은 옆면 40 cm 0.10)."""
        S = self.hsides()
        k = self.cur_side()
        P = self.c.get('pick') or {}
        if k is not None:
            return side_s_lim(S[k], P)
        return max(0.0, float((self.eg(self.c['holder']) or {}).get('length_m', 0.60)) / 2 - float(P.get('side_end_m', 0.10)))

    def restop_of(self, o):
        """목표 물체에 닿게 옮길 양: 가장 검증된 자리(along_x_to_taught_m) 로 가되 옆면 위 s 가 한계(s_lim)를 넘으면
        가장 작은 이동(along_x_m). 둘 다 넘으면 None (다른 옆면 후보가 있으면 그쪽, 없으면 건너뜀)."""
        r = o.get('reach') or {}
        lim = self.s_lim()
        for v in (r.get('along_x_to_taught_m'), r.get('along_x_m')):
            if v is not None and abs(self.holder_s + float(v)) <= lim + 1e-6:
                return float(v)
        return None

    def pick_choice(self, objs, skip=(), allow_other=True, done=()):
        """목표 물체 고르기 -> (물체, how). 지금 옆면에서 되는 것 먼저 (리드 11/22: 지금 옆면 우선, 옮기지 않음):
        ok (가르친 자리에 가까운 것) > move (옆면 따라 옮기면 닿음, s 한계 안, 옮길 양이 작은 것) > unknown (reach 없음, 팔이 판단)
        > other (다른 옆면 후보가 있음, 가장 가까운 옆면이 가까운 물체) > too_far (옮길 양이 한계 밖) > far (옆으로 멂) > no_object.
        done: 이 옆면에서 이미 한 것 ('move', 'search') -> 다시 고르지 않음 (그래도 안 닿으면 다른 옆면 후보로)."""
        c = [o for o in objs if o.get('id') not in skip]
        R = lambda o: o.get('reach') or {}    # noqa: E731
        ok = [o for o in c if R(o).get('ok')]
        if ok:
            return min(ok, key=lambda o: abs(self.move_of(o) or 0.0)), 'ok'
        mv = [o for o in c if R(o) and R(o).get('along_x_m') is not None and self.restop_of(o) is not None]
        if mv and 'move' not in done:
            return min(mv, key=lambda o: abs(self.restop_of(o))), 'move'
        unk = [o for o in c if not R(o) and not o.get('reach_missing')]
        if unk:
            return unk[0], 'unknown'
        if 'search' not in done and any(o.get('reach_missing') and o.get('w') is None for o in c):
            # 보였지만 안 닿음 + 자리 힌트 없음 (11/23 실물): 옆면을 따라 옮겨 가며 다시 scan
            return next(o for o in c if o.get('reach_missing') and o.get('w') is None), 'search'
        S, k = self.hsides(), self.cur_side()
        hc = np.asarray(self.reg['holder']['center'], float) if S else None
        far = [o for o in c if R(o).get('along_x_m') is None]
        P = self.c.get('pick') or {}
        # (11/24 리드) 간격 다시 줄이기 (closer) 는 뺐다: 주차로 이미 3 cm 로 붙어 있으므로, 안 닿으면 바로 닿는 옆면으로 옮긴다 (BT pick_side 와 같음)
        if allow_other and S and k is not None:
            blocked = self.blocked_sides(exclude={k})
            oth = [(side_candidates(S, hc, o['w'], P, self.taught_x, exclude={k}, blocked=blocked), o) for o in c if o.get('w') is not None]
            oth = [x for x in oth if x[0]]
            if oth:
                return min(oth, key=lambda x: side_xy(S[x[0][0][0]], hc, x[1]['w'])[0])[1], 'other'
            for kk, why in blocked.items():
                self.log('  다른 옆면 후보 없음: %s 막힘 (%s)' % (self.side_label(kk), why))
            for o in c:
                if o.get('w') is not None:
                    self.log('  %s 옆면별 (깊이, 앞뒤) m: %s' % (o['id'], ', '.join('%d (%.2f, %+.2f)' % ((i,) + side_xy(S[i], hc, o['w'])) for i in range(len(S)))))
        if any(R(o).get('along_x_m') is not None for o in c):
            return next(o for o in c if R(o).get('along_x_m') is not None), 'too_far'
        return (far[0], 'far') if far else (None, 'no_object')

    # ---- 식기함 다른 옆면으로 돌아가 집기 (리드 11/22 네 옆면, 11/19 밤 '반대쪽 긴 옆면' 을 일반화). 어느 옆면이든 판이 LIMO 왼쪽
    #      (edge_geom.holder.side) 이 되게 들어가므로 팔 가르친 자세·보정 그대로 (팔 세션 확인: 판 높이 같음, 간격 약 3 cm, 다시 scan 이 조건)
    def _n_of(self, k):
        """옆면 번호 -> holder_n 값 (처음 옆면이면 None: 그 자리 보정 st_learn·st_off 를 그대로 씀)."""
        S = self.hsides()
        n0 = self.side0_n()
        return None if n0 is not None and side_index(S, n0) == k else float(S[k]['n'])

    def _with_side(self, n, fn):
        old = (self.holder_n, self.holder_s, self.holder_gap)
        self.holder_n, self.holder_s, self.holder_gap = n, float((self.eg(self.c['holder']) or {}).get('s0_m', 0.0)), None
        try:
            return fn()
        finally:
            self.holder_n, self.holder_s, self.holder_gap = old

    def approach_side(self, n):
        """식기함 옆면 (바깥 방향 각 n, None = 처음 옆면) 의 park_side 출발점 {x, y, yaw_deg} (기록 틀 = 출발 자리 home 기준).
        식기함이 등록 안 됐으면 None."""
        if self.reg.get('holder') is None or self.c['holder'] not in self.poses:
            return None
        st = self._with_side(n, lambda: self.side_start(self.c['holder'])[0])
        return {'x': round(float(st[0]), 3), 'y': round(float(st[1]), 3), 'yaw_deg': round(math.degrees(la.wrap(st[2])), 1)}

    def approach_opposite(self, opp=True):
        """반대쪽 긴 옆면 출발점 (BT places.yaml holder_spots.*.approach_opposite 와 같은 꼴, feature/bt-ppa-redesign bt_nodes 의 이름).
        opp=False 면 처음 옆면 출발점 (approach). 네 옆면 모두는 approach_side."""
        n0 = self.side0_n()
        if n0 is None:
            return None
        return self.approach_side(la.wrap(n0 + math.pi) if opp else None)

    def scan_world(self, rmax=3.0):
        """지금 라이다 점 (기록 틀, N x 2). 스캔이 없으면 None."""
        sr = self.io.scan_raw()
        if sr is None:
            return None
        a, r = np.asarray(sr[0], float), np.asarray(sr[1], float)
        ok = np.isfinite(r) & (r > 0.05) & (r < rmax)
        p = self.pose()
        x, y = float(self.c['lidar_x']) + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        return np.stack([p[0] + x * math.cos(p[2]) - y * math.sin(p[2]), p[1] + x * math.sin(p[2]) + y * math.cos(p[2])], axis=1)

    def side_free(self, k, pts=None):
        """식기함 옆면 k 로 들어가 설 수 있나 -> (가능, 이유). 들어가는 줄이 다른 가구·지역 지도에 막히거나, 옆면 바깥 통로
        (옆면 길이 + 양쪽 0.3 m, 옆면에서 0.08 ~ pick.side_lane_m) 에 다른 가구·지도 막힌 칸·지금 라이다 점(의자·사람) 이 있으면 안 됨."""
        b = self.c['holder']
        hr = self.reg.get('holder')
        S = self.hsides()
        if hr is None or not S:
            return False, '식기함 등록 안 됨'
        sd = S[k]
        sp = self._with_side(self._n_of(k), lambda: self.station_pose(b))
        others = [(np.asarray(v['center'], float), float(v['yaw']), [float(x) for x in v['dims']]) for kk, v in self.reg.items() if kk != 'holder']
        hrect = (np.asarray(hr['center'], float), float(hr['yaw']), [float(x) for x in hr['dims']])
        look = float(self.st_look.get(b, (self.c.get('geom') or {}).get('look_m', {}).get('holder', 1.15)))
        why = []
        age_ = float((self.c.get('pick') or {}).get('grid_age_s', 30.0))
        if not lane_free(sp, min(look, 0.7), others, (lambda q_: self.grid_recent(q_, age_)) if self.grid is not None else None, hrect, why=why):
            return False, '들어가는 줄이 막힘 (%s)' % ', '.join(why)
        wid = float((self.c.get('pick') or {}).get('side_lane_m', 0.6))
        mid = hrect[0] + sd['u'] * sd['D']
        # 지도 칸은 옆면에서 0.08 + 칸 크기 밖부터 (11/22 Webots: 0.08 m 부터 보면 식기함 자기 스커트를 찍은 칸이 등록 자세 2~3 cm 오차 +
        # 5 cm 칸 양자화로 옆면 바깥 0.08 m 칸에 걸려, 비어 있는 네 옆면이 모두 '막힘' -> 먼 옆면 물건을 못 집음). 가구 모델·지금 라이다 점은 0.08 부터
        g_y0 = 0.08 + (self.grid.res if self.grid is not None else 0.0)
        for x in np.arange(-sd['L'] / 2 - 0.3, sd['L'] / 2 + 0.3 + 1e-6, 0.05):
            for y in np.arange(0.08, wid + 1e-6, 0.05):
                q = mid + sd['f'] * x + sd['u'] * y
                # 지도 칸은 grid_age_s 안에 다시 본 것만 (11/22 Webots: 식기함 반대쪽에 잠깐 서 있던 사람 다리 칸이 식기함 뒤라 안 지워져
                # 먼 옆면이 계속 '막힘' -> 먼 옆면 물건을 못 집음). 오래된 칸은 가서 지금 라이다로 다시 봄 (옆면 따라가기 안전 검사는 그대로)
                if any(seg_hits_rect(q, q + np.array([1e-6, 0.0]), o[0], o[1], o[2], 0.0) for o in others) or \
                        (y >= g_y0 - 1e-6 and self.grid_recent(q, float((self.c.get('pick') or {}).get('grid_age_s', 30.0)))):
                    return False, '옆면 바깥 %.2f m 에 가구·지도 장애물 (통로 %.2f m 필요, (%.2f, %.2f))' % (y, wid, q[0], q[1])
        if pts is not None and len(pts):
            d = np.asarray(pts, float) - mid
            lx, ly = d @ sd['f'], d @ sd['u']
            n_hit = int(((np.abs(lx) <= sd['L'] / 2 + 0.3) & (ly >= 0.08) & (ly <= wid)).sum())
            if n_hit >= 3:
                return False, '옆면 바깥 통로에 라이다 점 %d 개 (의자·사람?)' % n_hit
        return True, ''

    def blocked_sides(self, exclude=()):
        """막힌 식기함 옆면 {번호: 이유} (side_free). exclude (지금 서 있는 옆면 등) 는 안 봄."""
        S = self.hsides()
        pts = self.scan_world() if S else None
        out = {}
        for k in range(len(S)):
            if k in exclude:
                continue
            ok, why = self.side_free(k, pts)
            if not ok:
                out[k] = why
        return out

    @staticmethod
    def by_pos(objs, p, tol):
        """목록에서 위치 p (기록 틀) 에 tol 안으로 가장 가까운 물체 (돌아가는 동안 id 가 바뀔 수 있어 종류 + 위치로 다시 고름)."""
        c = [(float(np.linalg.norm(np.asarray(o['w'], float) - np.asarray(p, float))), o) for o in objs if o.get('w') is not None]
        c = [x for x in c if x[0] <= tol]
        return min(c, key=lambda x: x[0])[1] if c else None

    def holder_switch(self, tgt, it):
        """다른 식기함 옆면으로 돌아가 집을 준비 -> (성공, 이유 코드, 새 scan 목록 (대상이 맨 앞)). 후보 옆면 (side_candidates:
        가까운 옆면부터, 지금 옆면·막힌 옆면 뺌) 마다: 같은 줄로 빠짐 -> 그 옆면 출발점으로 (길 고르기) -> park_side (간격 목표 gap_m)
        -> 주차 실패면 다음 후보. 선 뒤 다시 scan -> 종류 + 위치(pick.reselect_m 안)로 대상 다시 고름."""
        b = self.c['holder']
        P = self.c.get('pick') or {}
        S = self.hsides()
        k0 = self.cur_side()
        hc = np.asarray(self.reg['holder']['center'], float)
        p = np.asarray(tgt['w'], float)
        blocked = self.blocked_sides(exclude={k0})
        cands = side_candidates(S, hc, p, P, self.taught_x, exclude={k0}, blocked=blocked)
        for k, why in blocked.items():
            self.log('  %s 막힘: %s' % (self.side_label(k), why))
        if not cands:
            self.event('holder_switch', id=tgt['id'], ok=False, blocked={int(k): w for k, w in blocked.items()})
            return False, ('side_blocked' if blocked else 'unreachable'), []
        parked = False
        for k, s_ in cands[:2]:
            self.log('  %s 는 %s 에서 집기 (구역 %s, s %+.2f m, 팔 가르친 자리 x %.3f)' % (
                tgt['id'], self.side_label(k), self.side_label(zone_side(S, hc, p)), s_, self.taught_x))
            self.event('holder_switch', id=tgt['id'], ok=True, side=int(k), s=s_, start=self._with_side(self._n_of(k), lambda: self.side_start(b)[0]))
            self.stage('to_holder')
            if self.at_board:
                self.depart(b)
                self.at_board = False
            self.at_holder = False
            self.holder_n, self.holder_s, self.holder_gap, self.holder_sw = self._n_of(k), s_, None, None
            sw_, s_ = self.pick_sw(k, s_, p)
            self.holder_sw, self.holder_s = sw_, s_
            self.event('holder_side', side=int(k), rel=self.side_rel(k), s=s_, how='switch', sw=1.0 if self.holder_sw is None else self.holder_sw)
            if self.go_station(b):
                parked = True
                break
            if self.at_board:
                self.depart(b)
                self.at_board = False
        if not parked:
            return False, 'park_fail', []
        self.at_holder = True
        fid, self.fetch_id = self.fetch_id, None
        try:
            objs, code = self.holder_scan(it)
        finally:
            self.fetch_id = fid
        if code != 'ok':
            return False, code, []
        tol = float(P.get('reselect_m', 0.10))
        t2 = self.by_pos(objs, p, tol)
        if t2 is None and tgt.get('hint'):
            # 자리 힌트가 실제 자리가 아님 (보였지만 안 닿음 + 자리 모름, holder_pick 'search' 뒤 '판 먼 쪽 반' 가정): 같은 종류 중 닿는 것 먼저
            R_ = lambda o: o.get('reach') or {}    # noqa: E731
            t2 = next((o for o in objs if R_(o).get('ok')), None) or next((o for o in objs if not o.get('reach_missing')), None) \
                or (objs[0] if objs else None)
        if t2 is None:
            self.log('  새 옆면 scan 에서 %.0f cm 안에 같은 종류 물체가 없음' % (100 * tol))
            return False, 'lost_target', []
        self.log('  목표 물체 %s (%s, 전 id %s)' % (t2['id'], self.side_label(), tgt['id']))
        if fid:
            self.fetch_id = t2['id']
            return True, 'ok', [t2]
        return True, 'ok', [t2] + [o for o in objs if o is not t2]

    def holder_restop(self, ds):
        """식기함 옆면을 따라 ds (LIMO 앞 +) 옮겨 선다 = 자리 s 만 바꾼 park_side. 앞으로는 옆면 따라가기(간격·평행 유지),
        뒤로는 max_reverse_m 안이면 곧게 후진, 더 멀면 같은 줄로 빠졌다가 새 s 로 다시 park_side."""
        b = self.c['holder']
        P = self.c.get('pick') or {}
        if ds is None or abs(ds) > float(P.get('max_restop_m', 0.40)) or abs(self.holder_s + ds) > self.s_lim() + 1e-6:
            return False, 'restop_too_far'
        self.holder_s += ds
        self.log('  식기함 옆면 따라 %+.1f cm 옮겨 서기 (s %+.2f m)' % (100 * ds, self.holder_s))
        self.event('holder_restop', ds=ds, s=self.holder_s)
        if abs(ds) < 0.005 or not self.live:
            return True, 'ok'
        t = time.time()
        if ds > 0:
            r = self._side_follow(b, t, stop_lidar=False)
        elif -ds <= float(self.c['max_reverse_m']):
            try:
                r = self.shift_along(ds, b)
            except Abort as e:
                self.log('  뒤로 옮기기 못 함: %s' % e)
                r = False
            if r:
                self.note_exit_geo(b)
        else:
            self.depart(b)
            self.at_board = False
            r = self.go_station(b, tries=1)
        return (True, 'ok') if r is True else (False, 'restop_fail')

    def holder_search_step(self, done):
        """보였지만 안 닿는 물체 (자리 힌트 없음): 지금 옆면 위 아직 안 본 자리 s (pick.search_step_m 간격, s 한계 안) 중 가장 가까운 곳으로
        옆면 따라 옮겨 선다. 돌려줌 (True, 'ok') 옮김 / (False, 이유) 못 옮김 / (None, '') 더 볼 자리 없음."""
        P = self.c.get('pick') or {}
        step = float(P.get('search_step_m', 0.08))
        lim = self.s_lim()
        tried = [float(x.split(':', 1)[1]) for x in done if str(x).startswith('s:')] + [self.holder_s]
        done.add('s:%.3f' % self.holder_s)
        n = int(lim / step + 1e-6)
        cand = sorted({round(k * step, 3) for k in range(-n, n + 1)} | ({round(lim, 3), round(-lim, 3)} if lim > 0 else set()),
                      key=lambda v: abs(v - self.holder_s))
        cand = [v for v in cand if all(abs(v - t) > 0.5 * step for t in tried)
                and abs(v - self.holder_s) <= float(P.get('max_restop_m', 0.40))]
        if not cand:
            return None, ''
        dead = [float(x.split(':', 1)[1]) for x in done if str(x).startswith('sfail:')]
        # 옮기다 실패한 자리 너머 (같은 방향 더 끝) 는 안 감: 앞으로 옮기기 (옆면 따라가기) 는 판 끝 가까이에서 라이다 옆면이 끝나 실패한다
        cand = [v for v in cand if not any((v >= d > 0) or (v <= d < 0) for d in dead)]
        if not cand:
            return None, ''
        s_t = cand[0]
        done.add('s:%.3f' % s_t)
        s0 = self.holder_s
        self.log('  보였지만 안 닿음 (자리 힌트 없음) -> 옆면 따라 s %+.2f -> %+.2f m 로 옮겨 다시 scan' % (s0, s_t))
        self.event('holder_search', s_from=s0, s_to=s_t)
        ok, code = self.holder_restop(s_t - s0)
        if ok:
            return ok, code
        # 그 자리로 못 옮김: 그 방향 끝은 접고, 반대 방향 남은 자리로 같은 옆면에 처음부터 다시 선다 (빠짐 -> 출발점 -> 옆면 따라가기)
        done.add('sfail:%.3f' % s_t)
        rest = [v for v in cand[1:] if not ((v >= s_t > 0) or (v <= s_t < 0))]
        mid = round((s0 + s_t) / 2.0, 3)               # 그 방향 끝을 접기 전에 가운데 자리 (판 끝 가까운 물체: 팔 앞뒤 닿는 폭 안일 수 있음)
        if abs(mid - s0) > 0.02 and all(abs(mid - t) > 0.02 for t in tried):
            rest = [mid] + rest
        if not rest:
            self.holder_s = s0
            return False, code
        s_n = rest[0]
        done.add('s:%.3f' % s_n)
        self.log('  s %+.2f 로 못 옮김 (%s) -> 같은 옆면 s %+.2f 에 다시 섬' % (s_t, code, s_n))
        b = self.c['holder']
        try:
            if self.at_board:
                self.depart(b)
                self.at_board = False
        except Abort as e:
            if '막힘' not in str(e):
                raise
            self.log('  빠지기 못 함 (%s) -> 길 찾기에 맡김' % e)
        self.holder_s = s_n
        return (True, 'ok') if self.go_station(b, tries=1) else (False, 'restop_fail')

    def holder_closer(self):
        """물체가 옆으로 멀 때 (along_x None): 옆면 간격 목표를 pick.close_gap_m 로 줄여 다시 붙는다.
        같은 자리에서 max_reverse_m 곧게 물러난 뒤 옆면 따라가기로 같은 s 까지 (최소 간격 side_min_gap_m 안전 규칙 그대로)."""
        b = self.c['holder']
        P = self.c.get('pick') or {}
        gmin = float((self.c.get('geom') or {}).get('side_min_gap_m', 0.012))
        new = max(float(P.get('close_gap_m', 0.015)), gmin + 0.002)
        if self.side_gap(b) <= new + 1e-3:
            return False, 'unreachable'
        self.log('  물체가 옆으로 멂 -> 식기함 옆면 간격 목표 %.1f -> %.1f cm 로 다시 붙음' % (100 * self.side_gap(b), 100 * new))
        self.event('holder_closer', gap=new)
        self.holder_gap = new
        if not self.live:
            return True, 'ok'
        # 같은 자리에서 곧게 물러난 뒤 옆면 따라가기로 같은 s 까지 (판 옆을 벗어나지 않음). 처음부터 다시 들어가기(depart + park_side)는
        # 가짜 세상에서 목표 1.5 cm 로 들어가다 몸 옆 1.2 cm 검사에 걸려 멈춤 -> 안 씀
        try:
            if not self.shift_along(-float(self.c['max_reverse_m']), b):
                return False, 'closer_fail'
        except Abort as e:
            self.log('  물러나기 못 함: %s' % e)
            return False, 'closer_fail'
        r = self._side_follow(b, time.time(), stop_lidar=False)
        return (True, 'ok') if r is True else (False, 'closer_fail')

    def pick_get(self, o, it):
        """get 한 번: object_id (scan 으로 고른 물체) 또는 물건 종류. 안 닿으면 팔이 need_move 로 실패 -> 'need_move'."""
        c, ic = self.c, self.c['items'][it]
        if c['pick'].get('cmd', 'get') == 'get':     # 모든 물건 공통 집기 입구 (feature/arm-daemon)
            req = {'cmd': 'get', 'object_id': o['id'], 'mode': 'carry'} if o else {'cmd': 'get', 'object': ic['object'], 'mode': 'carry'}
            if (c.get('pick') or {}).get('allow_right') or (self.eg(c['holder']) or {}).get('side', 'left') == 'right':   # 식기함 오른쪽 주차 (팔은 거울 시연으로 오른쪽을 배울 예정, 리드 11/22)
                req.update(self.furniture_side_fields(c['holder']))
        else:                                         # 예비: 예전 preset 방식
            req = {'cmd': 'pick', 'object': ic['object'], 'preset': ic['preset'], 'tol_px': int(c['pick'].get('tol_px', 25)), 'mode': 'carry'}
        self.stage('pick')
        self.last_arm = {}
        self.carry_base = self.scan_stack()           # 운반 자세 가림 비교 기준 = 집기 바로 전
        if self.arm(req, 'pick_' + it):
            if o:
                self.holder_known.pop(o.get('id'), None)
            return True, 'ok'
        nm = (self.last_arm or {}).get('need_move')
        if isinstance(nm, dict):
            self.log('  get: 팔이 안 닿음 need_move along %s / 가르친 자리 %s' % (nm.get('along_x_m'), nm.get('along_x_to_taught_m')))
        return False, ('need_move' if isinstance(nm, dict) else 'pick_fail')

    def holder_pick(self, it, can_move=True):
        """식기함 옆에 선 채로 그 물건을 집기까지 한 번 시도 -> (성공, 이유 코드). scan -> 고르기 (pick_choice) 를 되풀이:
        ok -> get / move -> 옆면 따라 옮겨 서고 scan / closer -> 간격 줄여 다시 붙고 scan / other -> 다른 옆면으로 (holder_switch, 한 번)
        -> 그 옆면에서 다시 move·closer 가능. 옮겨 서기·간격 줄이기는 옆면마다 한 번씩."""
        objs, code = self.holder_scan(it)
        if code == 'dry':
            return self.pick_get({'id': self.fetch_id} if self.fetch_id else None, it)
        if code != 'ok':
            return False, code
        done = set()
        for _ in range(14):                            # 옆면 따라 찾기 (search) 몇 자리 + 옮겨 서기·간격 줄이기·다른 옆면
            tgt, how = self.pick_choice(objs, allow_other='other' not in done, done=done)
            if how in ('ok', 'unknown'):
                self.log('  목표 물체 %s (%s, %s)' % (tgt['id'], how, self.side_label()))
                ok_g, code_g = self.pick_get(tgt, it)
                nm = (self.last_arm or {}).get('need_move')
                if ok_g or code_g != 'need_move' or not can_move or 'get_move' in done or not isinstance(nm, dict):
                    return ok_g, code_g
                # 실행기 계산으로는 닿는데 팔이 'need_move' (11/22 Webots: 숟가락 2.8 cm 모자람 -> 물건을 바로 실패) -> 팔이 알려 준 만큼
                # 옆면 따라 한 번 옮겨 서서 다시 scan (판 옆에 그대로 있으므로 옆면 따라가기 이동)
                done.add('get_move')
                ds = nm.get('along_x_to_taught_m') if nm.get('along_x_to_taught_m') is not None else nm.get('along_x_m')
                self.log('  팔이 안 닿는다고 함 -> 팔이 알려 준 %s m 만큼 옮겨 서서 다시' % ds)
                ok, code = self.holder_restop(None if ds is None else float(ds))
                if not ok:
                    return False, code_g
                objs, code = self.holder_scan(it)
                if code != 'ok':
                    return False, code
                continue
            if how in ('no_object', 'too_far', 'far') and done:     # 옮겨 서기·간격 줄이기·옆면 바꾸기를 했는데도 안 닿음
                return False, 'still_unreachable'
            if how == 'no_object':
                return False, 'no_object'
            if how == 'too_far':
                return False, 'restop_too_far'
            if how == 'far':
                return False, 'unreachable'
            if not can_move:
                return False, 'unreachable_here'
            if how == 'search':
                ok, code = self.holder_search_step(done)
                if not ok:                             # 옆면 위 자리를 다 봄 (None) 또는 옮겨 서기 실패 -> 다른 옆면 (판 먼 쪽 반을 자리 힌트로)
                    if ok is False:
                        self.log('  옆면 따라 옮기기 실패 (%s) -> 찾기를 접고 다른 옆면 후보로' % code)
                    done.add('search')
                    S, k = self.hsides(), self.cur_side()
                    if S and k is not None:
                        hc = np.asarray(self.reg['holder']['center'], float)
                        nn = float(S[k]['n'])
                        tgt['w'] = [float(hc[0] - 0.12 * math.cos(nn)), float(hc[1] - 0.12 * math.sin(nn))]
                        tgt['hint'] = True
                        self.log('  이 옆면을 따라 다 봐도 안 닿음 -> 판 먼 쪽 반에 있다고 보고 다른 옆면 후보로')
                    continue
                objs, code = self.holder_scan(it)
                if code != 'ok':
                    return False, code
                continue
            done.add(how)
            if how == 'move':
                ok, code = self.holder_restop(self.restop_of(tgt))
            elif how == 'closer':
                ok, code = self.holder_closer()
                if not ok and code == 'closer_fail':
                    # 간격 줄이기 실패 (모서리 최소 간격에 걸려 물러남): 물건을 포기하지 않고 다른 옆면 후보로 (11/22 Webots: 1.5 cm 로 다시 붙다
                    # 실패하면 그 물건이 바로 '집기 실패' 로 끝남). 지금 자리는 판 옆이 아니므로 처음부터 다시 서서 scan
                    self.log('  간격 줄이기 실패 -> 다른 옆면 후보로')
                    self.holder_gap = None
                    ok_p, code_p = self.holder_park(it)
                    if not ok_p:
                        return False, code_p
                    objs, code = self.holder_scan(it)
                    if code != 'ok':
                        return False, code
                    continue
            else:
                ok, code, objs = self.holder_switch(tgt, it)
                done.difference_update({'move', 'closer', 'search'})      # 새 옆면에서는 다시 옮겨 서기·간격 줄이기·옆면 따라 찾기 가능
                done.difference_update({x for x in done if str(x).startswith(('s:', 'sfail:'))})
                if not ok:
                    return False, code
                continue
            if not ok:
                return False, code
            objs, code = self.holder_scan(it)
            if code != 'ok':
                return False, code
        return False, 'still_unreachable'

    def item_fail(self, it, why, rec, code=None):
        rec.update(ok=False, why=why, code=code, next=NEXT_OF.get(code, 'defer') if code else None)
        jk = getattr(self, 'job_key', it)
        self.st['failed'] = self.st.get('failed', []) + [jk]
        self.st['left'] = [x for x in self.st.get('left', []) if x != jk]
        self.set_status(result='fail', message='%s 실패: %s' % (KO.get(it, it), why))
        self.log('!! %s 실패: %s -> 알리고 다음 물건' % (it, why))
        self.say('fail_' + it)
        return rec

    def shift_along(self, dx, station=None):
        """면을 따라 곧게 dx (앞 +) 옮긴다 (odom 닫힌 고리, 회전 없음). 그 물건이 팔 바로 옆에 오게."""
        if abs(dx) > float(self.c['layout']['max_shift_m']):
            return False
        sp = self.pose()
        self.log('  면을 따라 %+.1f cm 옮김' % (dx * 100))
        self.side_wall = self.wall_of(base_name(station or self.tb))
        try:
            self._guarded(self.straight_to, compose(sp, (dx, 0.0, 0.0))[:2], sp[2], sp, dx < 0)
        finally:
            self.side_wall = None
        return True

    def check_target_table(self, tname):
        """놓기 직전: LIMO 옆 (팔이 놓을 쪽) 에 있는 가구가 정말 주문한 식탁인지. 놓을 점이 등록한 그 식탁 직사각형 안이고,
        다른 등록 가구 안이 아니며, 옆면이 간격 안에 보여야 한다. 아니면 이유 (놓지 않음)."""
        key = self.reg_key_of(tname)
        r = self.reg.get(key)
        if not r:
            return '%s 가 등록 안 됨' % key
        g = self.eg(base_name(tname)) or {}
        s_ = -1.0 if g.get('side', 'right') == 'right' else 1.0
        p = self.pose()
        q = np.array(compose(p, (float(self.c['layout']['arm_x']), s_ * (0.11 + float(g.get('gap_m', 0.03)) + 0.11), 0.0))[:2])
        inside = lambda v, pad: seg_hits_rect(q, q + np.array([1e-6, 0.0]), np.asarray(v['center'], float), v['yaw'], v['dims'], pad)
        if not inside(r, 0.03):
            return '놓을 점이 %s 위가 아님 (등록 위치에서 벗어남)' % self.label(key)
        for k2, v in self.reg.items():
            if k2 != key and inside(v, 0.0):
                return '놓을 점이 다른 가구 (%s) 위' % self.label(k2)
        if self.side_line(tname) is None:            # 7 장 (상자 상판 + 다리: 어떤 장은 다리만 보여 3 장으로는 모자람)
            return '옆에 식탁 옆면이 안 보임'
        return None

    def place_item(self, tname, it):
        """놓을 점을 계산하고, 앞뒤가 어긋나면 면을 따라 옮기고, 옆으로 안 닿으면 빠졌다가 다시 주차한다. 팔 실패는 한 번 더."""
        c, ic = self.c, self.c['items'][it]
        n = 1 + int(c.get('retries', 1))
        pl = None
        if self.pending_arm and not self.finish_pending_arm():
            return False, {'why': '집기 나중 결과가 실패 (쥔 물체 없음)'}
        if self.geo_on() and self.live:
            why = self.check_target_table(tname)
            if why:
                self.log('!! 놓기 전 확인: %s -> 놓지 않음' % why)
                self.event('place_target_check', name=tname, why=why)
                return False, {'why': why}
        for k in range(n):
            pl = self.place_plan(tname, it)
            if not self.live:
                pl['ok'] = True                # DRY: 계획만 (지금 자리 기준 계산은 위 로그)
            if not pl['ok'] and pl.get('why', '').startswith('앞뒤') and ',' not in pl['why']:
                if self.shift_along(pl['dx']):
                    pl = self.place_plan(tname, it)
            if not pl['ok']:
                if k + 1 < n:
                    self.log('  놓을 점에 팔이 안 닿음 (%s) -> 빠졌다가 다시 주차' % pl['why'])
                    self.back_out(tname)
                    if not self.go_station(tname, tries=1):
                        return False, pl
                    continue
                return False, pl
            req = {'cmd': 'place', 'object': ic['object'], 'preset': ic['preset'], 'side': (self.eg(base_name(tname)) or {}).get('side', c['place']['side']),
                   'x': round(pl['x'] + float(ic.get('cmd_offset', [0, 0])[0]), 4), 'y': round(pl['y'] + float(ic.get('cmd_offset', [0, 0])[1]), 4),
                   'z_top': c['place']['z_top'], 'at': ic.get('at', c['place'].get('at', 'tip')),
                   'yaw': pl.get('yaw', 0.0)}        # 놓을 때 물건 방향 (LIMO 틀 rad, 11/22 추가: 팔이 모르면 무시해도 됨 = 예전과 같음)
            req.update({k_: v_ for k_, v_ in self.furniture_side_fields(tname).items() if k_ != 'side'})   # 11/23: side 는 위 값 (식탁 쪽) 그대로, board_bearing_deg = 식탁 가운데 방향 (팔이 모르면 무시)
            if self.arm(req, 'place_' + it):
                return True, pl
            if k + 1 < n:
                self.log('  놓기 실패 -> 한 번 더')
        return False, pl

    def order_jobs(self, queue):
        """남은 일 순서 (리드 11/22): 지금 자리(seat) 의 일들을 식기함 옆면별로 묶어 옆면 바꾸기를 줄인다 (plan_side_order,
        지난 scan 으로 안 위치). 마지막 옆면에서 되는 물건 먼저, 같은 묶음 안은 원래 순서. 위치를 모르거나 pick.group_by_side 가 꺼지면 그대로."""
        P = self.c.get('pick') or {}
        S = self.hsides()
        if not P.get('group_by_side', True) or not self.holder_known or not S or len(queue) < 2:
            return queue
        n = next((i for i, j in enumerate(queue) if j[0] != queue[0][0]), len(queue))
        head, tail = queue[:n], queue[n:]
        jobs = []
        for i, (_, it) in enumerate(head):
            want = ARM_KIND.get(self.c['items'][it]['object'], self.c['items'][it]['object'])
            jobs.append((i, [v['w'] for v in self.holder_known.values() if v['kind'] == want]))
        order = plan_side_order(jobs, S, np.asarray(self.reg['holder']['center'], float), P, self.cur_side(), self.taught_x,
                                blocked=set(self.blocked_sides()))
        new = [head[i] for i, _ in order]
        if new != head:
            self.log('  식기함 옆면별로 묶은 순서: %s' % ', '.join('%s(%s)' % (head[i][1], '?' if k is None else k) for i, k in order))
            self.event('order_jobs', order=[[head[i][1], k] for i, k in order])
        return new + tail

    def do_item(self, it, steps, last, seat=(1, 1)):
        c = self.c
        ab = self.absorbed_by(seat[0])
        if ab is not None:                      # 하는 중에 식탁이 합쳐진 것을 알게 됨
            if (c.get('geom') or {}).get('merged_order', 'reject') == 'use_merged':
                seat = (ab, seat[1])
            else:
                raise Abort('%d번 식탁은 %d번 식탁과 붙어 합쳐졌습니다 (설정 merged_order: reject). %d번 테이블로 주문해 주세요' % (seat[0], ab, ab))
        self.tb = 'table%d_seat%d' % seat
        self.job_key = it if int(self.st.get('people', 1)) == 1 else '%s#%d' % (it, seat[1])
        holder, tname = c['holder'], '%s@%s' % (self.tb, it)
        rec = {'item': it, 'ok': False}
        t0 = time.time()
        w0 = self.wait_total
        self.tm_move = 0.0
        self.log('======== %s (식기함 %s -> %s)' % (it, holder, tname))
        if 'holder' in steps:
            self.step('holder', it, '%s 가지러 식기함으로' % KO.get(it, it))
            ok, code = self.holder_park(it)
            if not ok:
                return self.item_fail(it, '식기함 주차' if code == 'park_fail' else '식기함을 못 찾음 (기록한 자리도 없음)', rec, code)
            rec['holder_s'] = round(time.time() - t0, 1)
            rec['holder_move_s'] = round(self.tm_move, 1)
        skip = bool((c.get('pick') or {}).get('skip'))       # 11/23 리드: 집기 건너뜀 (식기함 주차 -> scan -> 식탁 주차 -> 놓기 건너뜀)
        if 'pick' in steps and skip:
            self.step('pick', it, '%s 집기 건너뜀' % KO.get(it, it))
            self.say('pick_skip')
            t1 = time.time()
            self.carry_base = None
            self.carrying = False                      # 안 쥐었음: 라이다 carry 규칙·팔 확인이 쥔 물체를 가정하지 않음
            pl_ = self.holder_plan(it) if (c.get('pick') or {}).get('skip_reuse_scan', True) else []
            P_ = c.get('pick') or {}
            if self.arm_off:
                res_, code, o_ = [], 'arm_off', {}
                self.log('  [팔 끔] scan 건너뜀')
            elif pl_ and pl_[0][0] == self.holder_n and abs(float(pl_[0][1]) - float(self.holder_s)) <= float(P_.get('reach_along_m', 0.05)):
                # 11/23 리드 (시간 줄이기): 첫 scan 이 준 물체 자리로 이 옆면·이 s 에서 닿음이 예측되면 다시 scan 안 함 (집기 건너뜀 모드만.
                # 실제 집기는 예전처럼 그 자리에서 scan 한 번 뒤 get)
                res_, code = [], 'reused'
                o_ = {}
                self.log('  [집기 건너뜀] 지난 scan 의 %s 자리 (%.2f, %.2f) 가 이 옆면 s %+.2f m 에서 닿음 예측 -> scan 생략' % (
                    it, pl_[0][2][0], pl_[0][2][1], self.holder_s))
            else:
                res_, code = self.holder_scan(it)
                o_ = dict(self.last_arm or {})
            self.log('  [집기 건너뜀] scan 결과: %s, counts %s, reach %s, 물체 %s' % (
                code, o_.get('counts'), o_.get('reach'), [(x.get('id'), (x.get('reach') or {}).get('ok')) for x in res_]))
            self.event('pick_skipped', item=it, code=code, counts=o_.get('counts'), reach=o_.get('reach'), objects=[x.get('id') for x in res_])
            rec['pick_s'] = round(time.time() - t1, 1)
            rec['pick_code'] = code
            rec['pick_skipped'] = True
            rec['holder_at'] = {'s_m': round(self.holder_s, 3), 'gap_m': round(self.side_gap(holder), 3), 'side': self.cur_side(),
                                'side_name': self.side_label()}
        elif 'pick' in steps:
            self.step('pick', it, '%s 집는 중' % KO.get(it, it))
            t1 = time.time()
            self.carry_base = None
            ok, code = self.holder_pick(it, can_move='holder' in steps and self.live)
            rec['pick_s'] = round(time.time() - t1, 1)
            rec['pick_code'] = code
            rec['holder_at'] = {'s_m': round(self.holder_s, 3), 'gap_m': round(self.side_gap(holder), 3), 'side': self.cur_side(),
                                'side_name': self.side_label()}
            if not ok:
                if 'holder' in steps and self.at_holder:     # 다른 옆면으로 가다 주차 실패면 이미 판 옆이 아님
                    self.depart(holder)
                return self.item_fail(it, '집기 (%s)' % code, rec, code)
            base = self.carry_base
            self.carrying = True
            if not self.check_carry_occlusion(base):
                raise Abort('운반 자세에서 쥔 %s 이(가) 진행 방향 라이다를 가림' % it)
        if 'table' in steps:
            self.step('table', it, '%s 들고 %d번 식탁으로' % (KO.get(it, it), self.st.get('table', 1)))
            if 'holder' in steps:
                self.depart(holder)
            t1 = time.time()
            if self.geo_on() and not self.geo_ensure('table', table_key(seat[0])):
                if self.tb not in self.poses:
                    raise Abort('%s 를 쥔 채 %d번 식탁을 못 찾음 (되놓을 곳이 없어 멈춤)' % (it, seat[0]))
                self.log('  식탁을 크기로 못 찾음 -> 기록한 자리 %s 로 (보조)' % self.tb)
            if not self.go_station(tname):
                raise Abort('%s 를 쥔 채 식탁 주차 실패 (되놓을 곳이 없어 멈춤)' % it)
            rec['table_s'] = round(time.time() - t1, 1)
            rec['table_move_s'] = round(self.tm_move, 1)
        if 'place' in steps and skip:
            self.step('place', it, '%s 놓기 건너뜀' % KO.get(it, it))
            self.say('place_skip')
            rec['place_skipped'] = True                # 팔은 주행 자세 그대로, 놓기 명령 없음
        elif 'place' in steps:
            self.step('place', it, '%s 놓는 중' % KO.get(it, it))
            t1 = time.time()
            ok, pl = self.place_item(tname, it)
            rec['place_s'] = round(time.time() - t1, 1)
            rec['plan'] = pl
            if not ok:
                if 'table' in steps:
                    self.depart(tname)
                return self.item_fail(it, '놓기 (%s)' % ((pl or {}).get('why') or '팔'), rec)
            self.carrying = False
            self.lidar_mask = []
            if c.get('place_check', {}).get('enabled'):
                self.check_placed()
            getattr(self.io, 'placed', lambda *a: None)(it, pl)     # 가짜 세상: 참 배치 오차
        if 'table' in steps and not last:
            self.depart(tname)
        rec.update(ok=True, s=round(time.time() - t0, 1), wait_s=round(self.wait_total - w0, 1))
        if skip:
            rec['skipped'] = True                      # 실패 아님
        jk = getattr(self, 'job_key', it)
        self.st['done'] = self.st.get('done', []) + [jk]
        self.st['left'] = [x for x in self.st.get('left', []) if x != jk]
        self.set_status(result='skipped' if skip else 'ok', message='%s 집기·놓기 건너뜀' % KO.get(it, it) if skip else '%s 놓음' % KO.get(it, it))
        self.log('======== %s 끝 (%.0f s)' % (it, rec['s']))
        return rec

    # ---- 전체
    def run(self, steps, start_at, items, order=None, table_no=None, people=1, seat=None):
        c = self.c
        table_no = int(table_no or c.get('table_no', 1))
        seats = [(table_no, m) for m in range(1, int(people) + 1)] if seat is None else [(table_no, int(seat))]   # seat: 그 자리 하나 (/ts/fetch)
        jobs = [(st_, it) for st_ in seats for it in items]          # 한 사람 자리를 다 차린 뒤 다음 자리 (scenario order: seat_first)
        self.req_table = table_no
        self.st.update(state='running', step='', item='', result='', message='시작', order=order or '', done=[], failed=[],
                       left=['%s#%d' % (it, st_[1]) for st_, it in jobs] if people > 1 else list(items), error='',
                       table=table_no, people=int(people))
        self._st_end = False
        threading.Thread(target=self.status_loop, daemon=True).start()
        self.set_status()
        self.log('시작: %s, 단계 %s, 물건 %s, 출발 자리 %s, 로그 %s' % ('LIVE' if self.live else 'DRY (명령 안 보냄)', steps, items, start_at, self.logdir))
        if self.live and not self.arm_off:
            # 팔 상태 기다림 (11/22 Webots: 실행기를 막 켜면 /ts/arm/status 구독이 연결되기 전 첫 주행에서 '팔 상태가 안 옴' 으로 바로 중단).
            # 팔은 2 Hz 이상으로 상태를 내므로 연결만 되면 온다. arm_wait_s 안에 안 오면 예전처럼 첫 주행에서 막힘으로 처리
            t_a = time.time()
            while self.io.arm_status() is None and time.time() - t_a < float(c.get('arm_wait_s', 10.0)):
                time.sleep(0.2)
            self.log('팔 상태: %s (%.1f s 기다림)' % ('옴' if self.io.arm_status() is not None else '안 옴', time.time() - t_a))
        if not self.set_anchor(start_at):
            self.log('출발 자리 %s 기록이 없거나 자세가 안 옴 -> odom 그대로 씀' % start_at)
        try:                                   # 고정 배치 틀 = 출발 자세 (LIMO 를 놓은 자리, 리드 11/22)
            self.prior_T = tuple(self.station_pose(start_at)) if start_at in self.poses else tuple(self.pose())
        except Abort:
            self.prior_T = None
        if (c.get('prior') or {}).get('enabled') and self.prior_T is not None:
            self.log('고정 배치: 출발 자세 (%.2f, %.2f, %+.0f°) 기준 식기함 구역 x %s y %s, 식탁 구역 x %s y %s' % (
                self.prior_T[0], self.prior_T[1], math.degrees(self.prior_T[2]),
                *[(c['prior'].get(k) or {}).get(a) for k in ('holder', 'table') for a in ('zone_x', 'zone_y')]))
        st = self.setup_stations(items)
        if self.geo_on():
            o = self.io.odom_pose()
            c0 = compose(self.anchor, o)[:2] if o is not None else (0.0, 0.0)
            self.grid = OccGrid(float(self.c['geom'].get('grid_res_m', 0.05)), float(self.c['geom'].get('grid_size_m', 20.0)), c0)
            self.auto_ref = compose(self.anchor, o) if o is not None else None    # 식탁 자동 번호 기준 = 시작 자리 LIMO
            if not self.map_load():
                self.geo_load()
            self.log('크기로 찾기: 식기함 %s, 식탁 %s (± %.0f cm). 자리는 등록 위치로 계산 (teach 안 씀)' % (
                self.spec['holder']['size'], self.spec['table']['size'], 100 * float(self.spec['table'].get('tol_m', 0.03))))
            miss = []
        else:
            miss = [n for n in [c['table'], c['holder']] if n not in self.poses]
            miss += ['%s (라이다 다리)' % h for h in [c['holder']] if not (st.get(h) or {}).get('edge') and not (st.get(h) or {}).get('legs')]
        if miss:
            self.log('!! 기록 안 된 자리: %s (demo.sh pose / teach). 그 자리를 쓰는 물건은 실패로 넘어간다' % sorted(set(miss)))
        if self.geo_on() and any(v.get('from_map') for v in self.reg.values()):
            self.start_localize()
        if self.geo_on() and self.live and any(v.get('from_map') for v in self.reg.values()):
            self.verify_order_table(table_no)
        ab = self.absorbed_by(table_no)
        if ab is not None:
            # 주문한 번호의 식탁이 다른 식탁과 붙어 합쳐짐 (그 번호가 없어짐)
            if (self.c.get('geom') or {}).get('merged_order', 'reject') == 'use_merged':
                self.log('%d번 식탁은 %d번과 합쳐짐 -> 합쳐진 %d번 식탁으로 진행 (설정 merged_order: use_merged)' % (table_no, ab, ab))
                jobs = [((ab, st_[1]), it) for st_, it in jobs]
                self.st['table'] = ab
            else:
                msg = '%d번 식탁은 %d번 식탁과 붙어 합쳐졌습니다. %d번 테이블로 주문해 주세요' % (table_no, ab, ab)
                self.log('!! ' + msg)
                self.set_status(state='failed', result='fail', message=msg, error='합쳐진 식탁')
                self.say('check')
                self._st_end = True
                return False
        self.feed = self.io.make_feed(self.lcfg)
        self.plan_here()
        self.say('start')
        self.snap('start')
        ok = True
        recs = []
        try:
            ok_a, why_a = self.arm_drive_check()       # 11/23 리드: 첫 주행 전에 팔 (경보·잠김·주행 자세). 일 하는 중 주행은 arm_idle 만
            if not ok_a and self.live:
                raise Abort('주행 안 함: ' + why_a)
            queue = list(jobs)
            while queue:
                if 'holder' in steps and 'pick' in steps:
                    queue = self.order_jobs(queue)
                seat, it = queue.pop(0)
                try:
                    r = self.do_item(it, steps, not queue, seat)
                    r['seat'] = seat[1]
                except Abort as e:
                    if '기록 안 됨' in str(e) or '안 가르침' in str(e):
                        r = self.item_fail(it, str(e), {'item': it})
                    else:
                        raise
                recs.append(r)
            self.finish_pending_arm()
            if 'home' in steps:
                self.step('home', '', '처음 자리로 돌아가는 중')
                self.cur_goal = ('home', tuple(self.station_pose(c['start']))) if c['start'] in self.poses else None
                last = '%s@%s' % (self.tb, items[-1]) if 'table' in steps else None
                if last and recs and recs[-1].get('ok'):
                    self.depart(last)
                t = time.time()
                for v in (c.get('via') or {}).get(c['start']) or []:
                    self.log('  경유점 %s' % v)
                    self.drive_to(self.station_pose(v), final_yaw=False)
                    self.relocalize()
                self.relocalize()
                try:
                    self.geo_drive(self.station_pose(c['start']))
                except NoPath:
                    # 출발 자리 칸이 막힘 (사람·의자 자국): 0.5 m 안의 빈 곳까지만 (복귀 자리는 정확할 필요 없음)
                    hp = self.station_pose(c['start'])
                    done_ = False
                    for rr in (0.2, 0.35, 0.5):
                        for a_ in np.radians(np.arange(0, 360, 45)):
                            g2 = (hp[0] + rr * math.cos(a_), hp[1] + rr * math.sin(a_), hp[2])
                            try:
                                self.geo_drive(g2)
                                done_ = True
                                break
                            except NoPath:
                                continue
                        if done_:
                            self.log('  출발 자리가 막혀 %.2f m 옆에 섬' % rr)
                            break
                    if not done_:
                        raise
                self.results.append({'stage': 'home', 'ok': True, 's': round(time.time() - t, 1)})
                self.snap('home')
            ok = all(r.get('ok') for r in recs)
            self.say('done' if ok else 'done_partial')
            sk_ = ok and bool(recs) and all(r.get('skipped') for r in recs)
            self.set_status(state='done' if ok else 'failed', step='', item='', result=(('done (arm off)' if self.arm_off else 'done (pick skipped)') if sk_ else 'ok') if ok else 'fail',
                            message=('세팅 완료 (집기 건너뜀)' if sk_ else '세팅 완료') if ok else '일부 물건을 놓지 못했습니다', error='')
        except Abort as e:
            ok = False
            stopped = self.stop or self.io.stop_requested()
            self.set_status(state='stopped' if stopped else 'failed', result='fail', message='비상 정지' if stopped else '중단: %s' % e,
                            error=str(e))
            self.halt()
            if self.live:
                self.io.arm_stop()
            self.log('!! 중단: %s (바퀴 0%s)' % (e, ', /ts/arm/stop 보냄' if self.live else ''))
            self.results.append({'stage': 'abort', 'ok': False, 'why': str(e)})
            self.say('check')
        finally:
            self.halt()
            self._st_end = True
            if self.feed is not None:
                self.feed.close()
        self.log('끝 (%.0f s): %s' % (time.time() - self.t0, '성공' if ok else '실패'))
        for r in self.results:
            self.log('  %s' % json.dumps(r, ensure_ascii=False, default=float))
        for r in recs:
            self.log('  물건 %s' % json.dumps(r, ensure_ascii=False, default=float))
        self.items_done = recs
        self.event('summary', ok=ok, results=self.results, items=recs, total_s=round(time.time() - self.t0, 1))
        return ok

    # ---- 목표 이동 (/ts/nav/goal -> /ts/nav/goal/status). goto 모드와 serve 쉬는 중이 같은 코드를 쓴다.
    #      길 찾기는 다른 이동과 똑같이 실행기 geo_drive (지역 지도 5 cm 칸 + A*, nav.backend legacy, 리드 11/22·11/23). Nav2 는 안 씀
    def goal_prepare(self, prev=None, unloc_identity=False):
        """목표 이동 준비: 위치 (anchor) + 지역 지도 + 등록 가구 + 새 목표 끼어들기.
        prev = 앞서 일한 Runner (serve): 위치 추정 노드가 없으면 그 anchor 를 이어받는다 (odom 이 이어지므로 같은 틀).
        없으면 출발 자리 기록 (또는 위치 추정 노드 값) 으로 시작한다 (run 과 같음).
        unloc_identity (goto): 가구로 위치를 못 맞추고 위치 추정 노드도 없으면 map = odom 으로 시작 (리드 11/19 저녁)."""
        c = self.c
        # 막 켠 실행기: odom 과 위치 추정 노드 상태 (/ts/localizer/state 2 Hz) 가 아직 안 왔을 수 있다. 안 기다리면 출발 자리 가정·위치 추정
        # 노드 값을 못 써서 map = odom 으로 시작 -> 실행기 틀이 ts_localizer 의 map 과 달라짐 (11/23 Webots). run 은 팔 상태를 기다리는 동안 옴
        t_w = time.time()
        while time.time() - t_w < float(c.get('loc_wait_s', 3.0)) and (
                self.io.odom_pose() is None or (self.loc is not None and self.loc.fresh() is None)):
            time.sleep(0.1)
        if prev is not None and not (self.loc is not None and self.loc.fresh()):
            self.anchor = tuple(prev.anchor)
            self.log('앞 일의 위치를 이어받음: anchor (%.2f, %.2f, %+.0f°)' % (self.anchor[0], self.anchor[1], math.degrees(self.anchor[2])))
        elif not self.set_anchor(c['start']):
            self.log('출발 자리 %s 기록이 없음 -> odom 그대로' % c['start'])
        o = self.io.odom_pose()
        c0 = compose(self.anchor, o)[:2] if o is not None else (0.0, 0.0)
        self.grid = OccGrid(float(c['geom'].get('grid_res_m', 0.05)), float(c['geom'].get('grid_size_m', 20.0)), c0)
        if not self.map_load():
            self.geo_load()
        if any(v.get('from_map') for v in self.reg.values()):
            self.start_localize()
        unloc = not any(v.get('verified') for v in self.reg.values()) or not self.pose_known
        if unloc and self.loc is not None and self.loc.fresh():
            self.log('가구로 위치를 못 맞춤 -> 위치 추정 노드 값 그대로 (RViz 2D Pose Estimate 로 맞출 수 있음)')
        elif unloc and unloc_identity and prev is None:
            # 위치 맞추기가 안 됨 (보이는 가구 0 개 등): map = odom 으로 시작 (리드 11/19 저녁). 가구가 보이면 그때 고침
            self.anchor = (0.0, 0.0, 0.0)
            self.log('!! 위치 모름: 보이는 가구로 위치를 못 맞춤 -> map = odom (단위 변환) 으로 시작. 가구가 보이면 고침')
            self.event('goto_unlocalized')
        self._goal_next = None
        # 앞 일 (배달·scan) 이 판 옆에 세워 두고 끝남: 첫 목표 전에 그 Runner 로 같은 줄 앞으로 빠진다 (판 옆 3 cm 에서는 길 찾기
        # 출발 칸이 막혀 '지도에서 길이 없음', 제자리 회전은 판 모서리에 닿음). 주문 (home 단계) 은 이미 빠져 돌아와 있음
        self._leave = prev if prev is not None and prev.at_board and getattr(prev, 'board_at', None) else None

        def preempt():                                 # check_stop 이 부름: 새 목표가 오면 기억해 두고 True (가져갈 때까지 계속 True)
            g = self.io.next_goal() if hasattr(self.io, 'next_goal') else None
            if g is not None:
                self._goal_next = g
            return self._goal_next is not None
        self.preempt = preempt

    def goal_leave_board(self):
        """앞 Runner (판 옆에 선 채 끝난 배달·scan) 의 depart 로 판 옆을 벗어난다 (그 Runner 가 판·옆면·빠지는 거리를 안다).
        멈춤·새 목표·목표 시간 제한은 이 목표 것을 그대로 쓴다."""
        pv = self._leave
        pv.stop, pv.t_lim, pv.preempt = False, self.t_lim, self.preempt
        self.log('  앞 일이 %s 판 옆에서 끝남 -> 먼저 같은 줄로 빠짐' % pv.board_at)
        try:
            pv.depart(pv.board_at)
            pv.at_board, self._leave = False, None       # 못 빠지면 (멈춤·새 목표) 다음 목표가 다시 빠지기부터
        except Abort as e:
            if isinstance(e, GoalPreempted) or '멈춤' in str(e) or '막힘' not in str(e):
                raise
            # 같은 줄 앞이 막힘 (배달이 식탁 주차 중 판에 막혀 끝나 판을 보고 섬 등): 빠지기를 접고 길 찾기에 맡긴다
            # (geo_drive 가 먼저 돌 곳으로 앞·뒤 (지도에서 본 빈 칸) 로 옮긴 뒤 길을 고름). 판 옆 몸 검사·장애물 정지는 그대로
            self.log('  같은 줄로 못 빠짐 (%s) -> 길 찾기가 돌 곳부터 찾음' % e)
            pv.at_board, self._leave = False, None
            self.halt()
        except Blocked as e:
            self.log('  같은 줄로 못 빠짐 (%s) -> 길 찾기가 돌 곳부터 찾음' % e)
            pv.at_board, self._leave = False, None
            self.halt()
        finally:
            pv.t_lim, pv.preempt = None, None
            if pv.stop:
                self.stop = True                       # 빠지는 중 멈춤 -> 이 목표도 멈춤으로 끝냄
        self.anchor = tuple(pv.anchor)

    def goal_in_runner(self, frame, x, y, yaw):
        """받은 목표 -> 실행기 틀. frame 이 'odom' 으로 끝나면 (odom, /odom 등) odom 틀: 실행기 자세 = anchor ∘ odom 이므로 anchor ∘ goal.
        그 밖 (map, 빈 문자열 등) 은 실행기 틀 (= 출발 자리 기록 틀 = 위치 추정 노드의 map, /ts/demo/scene 와 같은 틀)."""
        goal = (float(x), float(y), float(yaw))
        if str(frame or '').rstrip('/').endswith('odom'):
            goal = compose(self.anchor, goal)
        return goal

    def goal_go(self, g):
        """목표 하나로 간다 (가는 중 새 목표가 오면 앞 목표 canceled -> 새 목표로 이어서). 상태는 /ts/nav/goal/status
        (going 으로 시작, done | failed | canceled 로 끝). /ts/demo/stop 이면 canceled 로 멈춘다. 돌려줌: 마지막 상태."""
        state = None
        while g is not None:
            _, frame, x, y, yaw = g
            frame = frame or 'map'
            self._goal_next = None
            self.stop = False
            if hasattr(self.io, 'clear_stop'):
                self.io.clear_stop()                       # 쉬는 동안 받은 멈춤은 이미 처리함 (이 목표는 지금 받은 것)
            self.t_lim = (time.time(), float((self.c.get('nav') or {}).get('goal_time_s', 300.0)))
            goal = self.goal_in_runner(frame, x, y, yaw)
            self.log('== 새 목표 (%s): (%.2f, %.2f, %+.0f°) -> 실행기 틀 (%.2f, %.2f, %+.0f°)' % (
                frame, x, y, math.degrees(yaw), goal[0], goal[1], math.degrees(goal[2])))
            self.event('goto_goal', frame=frame, goal=[goal[0], goal[1], goal[2]])
            nav_goal_status(self.io, 'going', frame, x, y, yaw)
            nxt, why = None, ''
            ok_a, why_a = self.arm_drive_check()       # 11/23 리드: 바퀴를 움직이기 전에 팔 (경보·잠김·주행 자세)
            if not ok_a and self.live:
                state, why = 'failed', '주행 안 함: ' + why_a
                self.t_lim = None
                self.log('  목표 못 감: %s' % why)
                self.event('goto_done', ok=False, state=state, why=why, pose=None)
                nav_goal_status(self.io, state, frame, x, y, yaw, why)
                g = None
                continue
            try:
                if self._leave is not None:
                    self.goal_leave_board()
                self.geo_drive(goal, final_yaw=True)
                state = 'done'
                self.log('  목표 도착')
            except Abort as e:
                self.halt()
                if isinstance(e, GoalPreempted) or '새 목표' in str(e):    # ('새 목표' 문장: nav2_client 대안 경로)
                    state, why, nxt = 'canceled', '새 목표가 와서 취소', self._goal_next
                    self.log('  새 목표가 와서 앞 목표 취소')
                elif '멈춤' in str(e):
                    state, why = 'canceled', '멈춤 (/ts/demo/stop)'
                    if hasattr(self.io, 'clear_stop'):
                        self.io.clear_stop()
                    if not getattr(self, '_goto_quit', False):
                        self.stop = False
                    self.log('  멈춤 받음 -> 정지, 다시 목표를 기다림')
                else:
                    state, why = 'failed', str(e)
                    self.log('  목표 못 감: %s' % e)
            except Exception as e:  # noqa: BLE001  (막힘 Blocked·옆면 SideLost·판별 코드 오류: 멈추고 실패로 알림. 기다리는 고리는 살림)
                self.halt()
                state, why = 'failed', '이동 중 오류: %r' % e
                self.log('  !! 이동 중 오류 (정지, 다음 목표 기다림): %r' % e)
                self.event('goto_error', where='drive', err=repr(e))
            finally:
                self.t_lim = None
            p = None
            try:
                p = self.pose()
            except Abort:
                pass
            self.event('goto_done', ok=state == 'done', state=state, why=why, pose=list(p) if p else None)
            nav_goal_status(self.io, state, frame, x, y, yaw, why)
            g = nxt
        return state

    def goto_loop(self):
        """목표 대기 모드 (리드 11/19 저녁, 11/23 부터 길 찾기는 실행기): 가구로 위치를 맞추고
        /ts/nav/goal (PoseStamped, frame map 또는 odom) 을 받으면 실행기 길 찾기 (지역 지도 5 cm 칸 + A*, geo_drive) 로 그리로 간다.
        상태는 /ts/nav/goal/status (nav_goal_status). 새 목표가 오면 앞 목표를 canceled 로 끝내고 바꾼다.
        /ts/demo/stop 이면 멈추고 다시 기다린다. 안전 규칙 그대로 (몸-가구 여유, 장애물 정지, 막힘 다른 길). Ctrl-C 로 끝."""
        self.goal_prepare(unloc_identity=True)
        self.log('== 목표 대기 (goto): /ts/nav/goal (PoseStamped, frame map|odom) 을 기다림. 상태 /ts/nav/goal/status. '
                 '멈춤 /ts/demo/stop, 끝 Ctrl-C. 이동: %s' % (
                     'Nav2 (비교 대안, TS_NAV_BACKEND/nav.backend nav2)' if self.nav2 is not None else '실행기 길 찾기 (지역 지도 + A*)'))
        t_look = 0.0
        while not getattr(self, '_goto_quit', False):
            g = self.io.next_goal() if hasattr(self.io, 'next_goal') else None
            if self.io.stop_requested():
                self.halt()
                self.io.clear_stop()
                self.stop = False
                self.log('멈춤 받음 -> 정지, 다시 목표를 기다림')
            if g is None:
                if time.time() - t_look > 3.0:              # 기다리는 동안 보이는 가구로 위치 고치기 (map->odom 이 맞게)
                    try:
                        self.geo_look(n=3, quiet=True)
                    except Abort:
                        pass
                    except Exception as e_:  # noqa: BLE001  (가구 판별·등록 오류로 목표 대기가 죽지 않게)
                        self.log('  !! 가구 확인 중 오류 (무시하고 계속): %r' % e_)
                        self.event('goto_error', where='look', err=repr(e_))
                    t_look = time.time()
                time.sleep(0.1)
                continue
            self.goal_go(g)
        return 0

    def marker_items(self):
        """RViz 마커 내용 (odom 틀, 실행기 틀 -> odom 은 inv(anchor)). 가구 = 상판 CUBE (board_z 높이) + 다리 CYLINDER + TEXT,
        후보 = 반투명 노랑, 주차 자리 = ARROW, 옆면 따라가기 출발점 = SPHERE, 놓을 자리 = 얇은 CYLINDER."""
        ia = inv(self.anchor)
        fz = float(self.c.get('floor_z', -0.105))

        def to_odom(x, y, yaw=0.0):
            return compose(ia, (x, y, yaw))
        out = []
        nid = 0
        for key, v in sorted(self.reg.items()):
            kind = v.get('kind', 'table')
            ks = self.spec.get(kind) or {}
            zb, zt = [float(x) for x in (ks.get('board_z') or (0.09, 0.162))]
            o = to_odom(v['center'][0], v['center'][1], v['yaw'])
            rgb = (0.55, 0.35, 0.2) if kind == 'holder' else (0.5, 0.5, 0.5)
            a = 0.9 if v.get('verified') else 0.4
            out.append({'ns': 'furniture', 'id': nid, 'type': 'cube', 'x': o[0], 'y': o[1], 'z': fz + (zb + zt) / 2, 'yaw': o[2],
                        'sx': v['dims'][0], 'sy': v['dims'][1], 'sz': zt - zb, 'rgba': rgb + (a,)})
            legs = ks.get('legs')
            if legs:
                for j, q in enumerate(rect_corners((o[0], o[1]), o[2], [float(legs[0]), float(legs[1])])):
                    out.append({'ns': 'legs', 'id': nid * 4 + j, 'type': 'cylinder', 'x': q[0], 'y': q[1], 'z': fz + zb / 2,
                                'sx': 0.058, 'sy': 0.058, 'sz': zb, 'rgba': (1.0, 1.0, 1.0, 0.9)})
            label = {'holder': '식기함'}.get(key, None) or ('식탁%s' % (v.get('number') or '') if kind == 'table' else key)
            if v.get('check'):
                label += ' (확인 필요)'
            if not v.get('verified'):
                label += ' (확인 전)'
            out.append({'ns': 'labels', 'id': nid, 'type': 'text', 'x': o[0], 'y': o[1], 'z': fz + zt + 0.12, 'sz': 0.08,
                        'rgba': (1.0, 1.0, 1.0, 1.0), 'text': label})
            nid += 1
        for k_, (t_, c_) in self.bg_hint.items():                       # 아직 등록 안 된 후보 (이동 중 판별)
            if self.bg_found(k_) is None:
                continue
            o = to_odom(c_[0], c_[1])
            out.append({'ns': 'candidates', 'id': len(out), 'type': 'cube', 'x': o[0], 'y': o[1], 'z': fz + 0.08, 'sx': 0.5, 'sy': 0.5, 'sz': 0.16,
                        'rgba': (1.0, 0.9, 0.1, 0.35)})
        for q, t_, views in self.pend[-10:]:                               # 못 가린 윤곽
            o = to_odom(q[0], q[1])
            out.append({'ns': 'candidates', 'id': len(out), 'type': 'sphere', 'x': o[0], 'y': o[1], 'z': fz + 0.1, 'sx': 0.12, 'sy': 0.12, 'sz': 0.12,
                        'rgba': (1.0, 0.9, 0.1, 0.35)})
        sid = 0
        for name, sp in sorted(self.poses.items()):
            if not (name.startswith('holder_') or name.startswith('table')) or '#' in name or '@' in name:
                continue
            o = to_odom(sp[0], sp[1], sp[2])
            out.append({'ns': 'stations', 'id': sid, 'type': 'arrow', 'x': o[0], 'y': o[1], 'z': fz + 0.02, 'yaw': o[2],
                        'sx': 0.25, 'sy': 0.03, 'sz': 0.03, 'rgba': (0.1, 0.8, 0.2, 0.9)})
            out.append({'ns': 'station_labels', 'id': sid, 'type': 'text', 'x': o[0], 'y': o[1], 'z': fz + 0.25, 'sz': 0.06,
                        'rgba': (0.6, 1.0, 0.6, 1.0), 'text': name})
            g = self.eg(name) or {}
            r = self.reg.get(self.reg_key_of(name)) if self.geo_on() else None
            if r is not None:                                               # 옆면 따라가기 출발점 (park_side 와 같은 계산)
                try:
                    SF = self.c.get('side_follow') or {}
                    sw = -1.0 if g.get('side', 'right') == 'right' else 1.0
                    loc = [compose(inv(sp), (q[0], q[1], 0.0))[:2] for q in rect_corners(r['center'], r['yaw'], r['dims'])]
                    x_near = min(q[0] for q in sorted(loc, key=lambda q: abs(q[1]))[:2])
                    x0 = x_near - float(self.c['body_front_m']) - float(SF.get('start_back_m', 0.25))
                    st = compose(sp, (x0, -sw * (float(SF.get('start_gap_m', 0.13)) - float(g.get('gap_m', 0.03))), 0.0))
                    o2 = to_odom(st[0], st[1], st[2])
                    out.append({'ns': 'side_start', 'id': sid, 'type': 'sphere', 'x': o2[0], 'y': o2[1], 'z': fz + 0.05, 'sx': 0.06, 'sy': 0.06,
                                'sz': 0.06, 'rgba': (0.2, 0.6, 1.0, 0.9)})
                    if name.startswith('table'):                            # 놓을 자리 (팔 앞 arm_x, 옆 reach_m)
                        L_ = self.c.get('layout') or {}
                        for j, it in enumerate(self.c.get('objects') or []):
                            stn = self.poses.get('%s@%s' % (name, it))
                            if stn is None:
                                continue
                            pq = compose(stn, (float(L_.get('arm_x', 0.078)), sw * float(L_.get('reach_m', 0.25)), 0.0))
                            o3 = to_odom(pq[0], pq[1])
                            out.append({'ns': 'place', 'id': sid * 10 + j, 'type': 'cylinder', 'x': o3[0], 'y': o3[1], 'z': fz + 0.17,
                                        'sx': 0.07 if it == 'plate' else 0.05, 'sy': 0.07 if it == 'plate' else 0.05, 'sz': 0.005,
                                        'rgba': (0.9, 0.3, 0.9, 0.8)})
                except Exception:  # noqa: BLE001  (그림이라 실패해도 주행에 영향 없음)
                    pass
            sid += 1
        return out

    def marker_loop(self):
        """2 Hz 로 RViz 마커 (/ts/demo/markers, odom 틀). 목표 대기 모드에서도 계속."""
        k = 0
        while not getattr(self, '_markers_stop', False):
            try:
                self.io.markers(self.marker_items(), 'odom')
            except Exception:  # noqa: BLE001
                pass
            k += 1
            if k % 2 == 0 and hasattr(self.io, 'grid') and callable(self.io.grid):   # 지역 지도 1 Hz (/ts/demo/grid)
                try:
                    self.io.grid(self.grid, self.anchor, 'odom')
                except Exception:  # noqa: BLE001  (그림이라 실패해도 주행에 영향 없음)
                    pass
            time.sleep(0.5)

    def plan_here(self):
        """지금 자리에서 보이는 식탁 옆면으로 1명 자리 배치를 계산해 로그 (읽기만). 그 물건 바로 옆에 서려면 면을 따라 얼마나 가야 하나."""
        for line in plan_lines(self.c, self.lcfg, self.io.scan_raw()):
            self.log(line)


def plan_lines(cfg, lcfg, sr):
    out = []
    if sr is None:
        return ['지금 자리 계획: 스캔 없음']
    a, r = sr
    ok = np.isfinite(r) & (r > 0.05) & (r < 1.6)
    pts = np.stack([lcfg['lidar_offset_x_m'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    lay = cfg['layout']
    for b, g in (cfg.get('edge_geom') or {}).items():
        if g.get('kind') == 'holder':
            continue
        s = -1.0 if g.get('side', 'right') == 'right' else 1.0
        e = fit_edge(pts, side=s)
        if e is None:
            out.append('지금 자리 계획 %s: %s 쪽에 곧은 면 없음' % (b, g.get('side', 'right')))
            continue
        bx = math.atan2(e['back'][1], e['back'][0] - lcfg['lidar_offset_x_m'])
        e['back_cut'] = abs(bx) > abs(a[0]) - math.radians(4.0)
        L = float(g['length_m'])
        mid = edge_mid(e, L)
        meas = math.hypot(e['front'][0] - e['back'][0], e['front'][1] - e['back'][1])
        out.append('지금 자리 계획 %s: 면 각도 %+.1f°, 선까지 %.3f m (간격 %.1f cm, 목표 %.1f), 앞 끝 x %.3f, 뒤 끝 x %.3f%s, 보이는 길이 %.3f, 점 %d, 잔차 %.1f mm' % (
            b, math.degrees(e['phi']), abs(e['d']), 100 * (abs(e['d']) - 0.11), 100 * g['gap_m'], e['front'][0], e['back'][0],
            ' (라이다 시야 끝에서 잘림 -> 가운데 = 앞 끝 - %.2f/2)' % L if e['back_cut'] else '', meas, e['n'], 1000 * e['rms']))
        P = layout_points(mid, e['phi'], s, cfg['items'])
        for it, p in P.items():
            reach = abs(float(p[1]))
            dx = float(p[0]) - float(lay['arm_x'])
            p_good = abs(float(e['d'])) - 0.11
            y_want = (0.11 + float(g['gap_m']) + float(cfg['items'][it]['uv'][1]))
            out.append('   %-10s 놓을 점 (%.3f, %+.3f): 팔 앞뒤 %+.1f cm -> %s, 옆 %.3f m (간격 %.0f cm 이면 %.3f) -> %s' % (
                it, p[0], p[1], dx * 100, '그대로' if abs(dx) <= lay['arm_x_tol'] else '면 따라 %+.1f cm 이동' % (dx * 100),
                reach, 100 * g['gap_m'], y_want,
                '닿음' if reach <= lay['reach_m'] + lay['reach_tol_m'] else '안 닿음 (간격 %.1f cm -> %.0f cm 로 다시 주차 필요)' % (100 * p_good, 100 * g['gap_m'])))
    return out


# ---------------------------------------------------------------- 명령
def load_cfgs(args):
    path = args.config or os.path.join(HERE, '..', 'config', 'demo_runner.yaml')
    cfg = load_yaml(path)
    lp = next((q for q in (os.path.join(NAV_DIR, 'lidar_align.yaml'), os.path.join(NAV_DIR, '..', 'config', 'lidar_align.yaml'))
               if os.path.exists(q)), None)
    lcfg = la.load_config(argparse.Namespace(config=lp, profile='real'))
    lcfg['tol_yaw_deg'] = cfg['fine']['tol_yaw_deg']
    lcfg['odom_topic'] = None
    cfg['lidar_x'] = lcfg['lidar_offset_x_m']
    cfg['poses_path'] = os.path.expanduser(cfg['poses_path'])
    return cfg, lcfg


def cmd_pose(cfg, io, name):
    t0 = time.time()
    while io.odom_pose() is None and time.time() - t0 < 8:
        time.sleep(0.1)
    o = io.odom_pose()
    if o is None:
        print('자세가 안 옴 (%s)' % cfg['pose_topic'])
        return 1
    d = load_yaml(cfg['poses_path'])
    d.setdefault('poses', {})[name] = [round(v, 4) for v in o]
    d.setdefault('meta', {})[name] = {'at': datetime.now().isoformat(timespec='seconds'), 'topic': cfg['pose_topic']}
    save_yaml(cfg['poses_path'], d)
    print('저장: %s = x %.3f y %.3f yaw %.1f° (%s, %s)' % (name, o[0], o[1], math.degrees(o[2]), cfg['pose_topic'], cfg['poses_path']))
    return 0


def cmd_teach_edge(cfg, lcfg, io, name, side):
    """지금 자리의 곧은 옆면을 라이다 자리 name 의 edge 로 기록 (읽기만). 있던 다리 기록은 그대로 둔다."""
    fits, t0 = [], time.time()
    while len(fits) < 20 and time.time() - t0 < 10:
        sr = io.scan_raw()
        if sr is not None:
            a, r = sr
            ok = np.isfinite(r) & (r > 0.05) & (r < 1.6)
            f = fit_edge(np.stack([lcfg['lidar_offset_x_m'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1), side=side)
            if f:
                fits.append(f)
        time.sleep(0.1)
    if len(fits) < 10:
        print('곧은 면을 %d 번만 찾음 (10 번 이상 필요)' % len(fits))
        return 1
    phi = float(np.median([f['phi'] for f in fits]))
    d = float(np.median([f['d'] for f in fits]))
    fr = np.median([f['front'] for f in fits], axis=0)
    bk = np.median([f['back'] for f in fits], axis=0)
    sd = float(np.std([f['front'][0] for f in fits]))
    data = la.load_stations(lcfg)
    ent = dict(data.get(name) or {})
    ent['edge'] = {'phi': round(phi, 5), 'd': round(d, 4), 'front': [round(float(v), 4) for v in fr], 'back': [round(float(v), 4) for v in bk],
                   'n': int(np.median([f['n'] for f in fits])), 'scans': len(fits), 'front_std_m': round(sd, 4),
                   'taught_at': datetime.now().isoformat(timespec='seconds')}
    ent.setdefault('kind', 'lidar_edge')
    full = load_yaml(lcfg['stations_path'])
    full.setdefault('stations', {})[name] = ent
    save_yaml(lcfg['stations_path'], full)
    print('저장: %s edge 각도 %.1f°, 선까지 %.3f m (간격 %.3f), 앞 끝 x %.3f (흔들림 %.1f mm), 뒤 끝 x %.3f, 점 %d (%s)' % (
        name, math.degrees(phi), d, abs(d) - 0.11, fr[0], sd * 1000, bk[0], ent['edge']['n'], lcfg['stations_path']))
    if sd > 0.01:
        print('  앞 끝이 흔들림 -> 앞뒤 위치가 부정확할 수 있음 (끝이 시야 밖이거나 물체가 이어짐)')
    return 0


def refl_samples(det, a, r, lidar_x):
    """한 장에서 반사 시료: 확정한 가구 직사각형(모서리·변)에 빔마다 처음 닿을 면을 계산해 (거리, 입사각°, 반사 옴?) 을 낸다.
    다른 것에 가려진 빔(측정이 더 가까움)은 뺀다."""
    feats = [f for f in det['feats'] if f['kind'] in ('holder', 'table', 'ambiguous') and f['how'] in ('corner', 'side') and f['ok']]
    feats.sort(key=lambda f: (f['kind'] == 'ambiguous', f['how'] != 'corner'))      # 확정한 것·모서리 먼저
    if not feats:
        return []
    cd = feats[0]['ok'][0]
    cs = [np.asarray(q) for q in rect_corners(cd['center'], cd['yaw'], cd['dims'])]
    sen = np.array([lidar_x, 0.0])
    r = gd.clean_ranges(r)
    out = []
    for i, th in enumerate(a):
        d = np.array([math.cos(th), math.sin(th)])
        best = None
        for k in range(4):
            A, B = cs[k], cs[(k + 1) % 4]
            e = B - A
            den = d[0] * e[1] - d[1] * e[0]
            if abs(den) < 1e-9:
                continue
            w = A - sen
            t = (w[0] * e[1] - w[1] * e[0]) / den
            sg = (w[0] * d[1] - w[1] * d[0]) / den
            if t > 0.05 and 0.02 <= sg <= 0.98 and (best is None or t < best[0]):
                nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
                best = (t, math.degrees(math.acos(min(1.0, abs(float(d @ nrm))))))
        if best is None:
            continue
        t, inc = best
        if np.isfinite(r[i]) and r[i] < t - 0.05:
            continue                      # 다른 것에 가려짐
        out.append((round(float(t), 3), round(inc, 1), bool(np.isfinite(r[i]) and abs(r[i] - t) < 0.05)))
    return out


def fit_refl(S, prior=(0.45, 0.2, 0.85)):
    """시료 [(거리, 입사각°, 옴?)] -> 반사 모델 cos(입사각) > clip(k r, lo, hi) 의 (맞춘 비율, k, lo, hi).
    맞춘 비율이 가장 높은 것들 (0.5 % 안) 중 지금 값(prior)에 가장 가까운 것 (시료가 경계를 덜 덮으면 값이 여럿 맞으므로)."""
    S = np.asarray(S, float)
    rr, ci, got = S[:, 0], np.cos(np.radians(S[:, 1])), S[:, 2] > 0.5
    res = []
    for k in np.arange(0.15, 0.9, 0.05):
        for lo in np.arange(0.05, 0.45, 0.05):
            for hi in np.arange(0.6, 0.99, 0.05):
                pred = ci > np.clip(k * rr, lo, hi)
                res.append((float(np.mean(pred == got)), round(float(k), 2), round(float(lo), 2), round(float(hi), 2)))
    top = max(r_[0] for r_ in res)
    near = [r_ for r_ in res if r_[0] >= top - 0.005]
    return min(near, key=lambda r_: (r_[1] - prior[0]) ** 2 + (r_[2] - prior[1]) ** 2 + (r_[3] - prior[2]) ** 2)


def cmd_refl(cfg, lcfg, io, reset=False, n=10):
    """검은 스커트 반사 재기 (읽기만, 스커트 재질이 바뀌면): 가구를 0.5~2.5 m 앞에 비스듬히 두고 자리를 바꿔 가며 3~5 번 실행.
    시료는 ~/.config/ts_demo/refl_samples.jsonl 에 쌓이고, 매번 지금까지 시료로 geom.table.refl 값을 맞춰 보여 준다."""
    path = os.path.expanduser('~/.config/ts_demo/refl_samples.jsonl')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if reset and os.path.exists(path):
        os.remove(path)
    time.sleep(2.0)
    spec = geo_spec(cfg)
    got = []
    for _ in range(n):
        sr = io.scan_raw()
        if sr is not None:
            a, r = sr
            det = gd.detect(float(a[0]), float(a[1] - a[0]), r, cfg['lidar_x'], spec)
            got += refl_samples(det, a, r, cfg['lidar_x'])
        time.sleep(0.2)
    with open(path, 'a') as f:
        for x in got:
            f.write(json.dumps(x) + '\n')
    allS = [json.loads(l) for l in open(path)] if os.path.exists(path) else []
    print('이번 시료 %d (가구 윤곽을 %s), 모두 %d' % (len(got), '찾음' if got else '못 찾음 - 가구를 정면 가까이 1~2 m 에', len(allS)))
    if len(allS) < 50:
        print('시료가 50 개 넘게 필요 (자리를 바꿔 다시 실행)')
        return 0
    A = np.asarray(allS, float)
    for lo_, hi_ in ((0, 0.6), (0.6, 1.0), (1.0, 1.5), (1.5, 2.2), (2.2, 3.5)):
        m = (A[:, 0] >= lo_) & (A[:, 0] < hi_)
        if m.sum() >= 5:
            seen = A[m & (A[:, 2] > 0.5), 1]
            print('  %.1f~%.1f m: 시료 %d, 반사 옴 %d%%, 보인 가장 비스듬한 각 %s°' % (lo_, hi_, int(m.sum()), 100 * A[m, 2].mean(), round(float(seen.max()), 1) if len(seen) else '-'))
    acc, k, lo, hi = fit_refl(allS, tuple((spec['table'].get('refl') or [0.45, 0.2, 0.85])[:3]))
    print('맞춘 값: geom.table.refl: [%.2f, %.2f, %.2f, 0.1]  (맞춘 비율 %.0f%%, 지금 설정 %s)' % (k, lo, hi, 100 * acc, spec['table'].get('refl')))
    return 0


def cmd_map(cfg, lcfg, io, what, n=12):
    """맵 만들기 (읽기만, 바퀴 안 움직임): 'save' = 지금 보이는 식기함·식탁을 판별해 맵 파일에 (번호: 앱 지정이 있으면 그것, 없으면 LIMO 에서 가까운 순).
    출발 자리(home) 를 먼저 기록해 두어야 맵이 home 기준이 된다. 'show' = 맵 파일 보기."""
    path = os.path.expanduser((cfg.get('geom') or {}).get('map_path', '~/.config/ts_demo/map.yaml'))
    if what == 'show':
        m = load_yaml(path)
        print('맵 %s (%s, %s)' % (path, m.get('frame'), m.get('saved')))
        for f in m.get('furniture') or []:
            print('  %s %s 번호 %s: (%.2f, %.2f) %+.0f°, %.2f x %.2f%s' % (f['id'], f['kind'], f.get('number'), f['x'], f['y'], math.degrees(f['yaw']),
                  f['w'], f['h'], ' (합쳐짐, 없어진 번호 %s)' % f.get('absorbed') if f.get('merged') else ''))
        return 0
    time.sleep(2.0)
    logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + '_map')
    os.makedirs(logdir, exist_ok=True)
    rn = Runner(cfg, lcfg, io, False, logdir)
    if not rn.set_anchor(cfg['start']):
        print('!! 출발 자리 %s 기록이 없음 -> 맵이 odom 틀이 됨 (demo.sh pose %s 를 먼저)' % (cfg['start'], cfg['start']))
    o = io.odom_pose()
    rn.auto_ref = compose(rn.anchor, o) if o is not None else None
    rn.assign = dict(load_yaml(os.path.expanduser(cfg['geom'].get('objects_path', '~/.config/ts_demo/objects.yaml'))).get('assign') or {})
    for _ in range(3):
        rn.geo_look(n=n // 3 or 4)
    if not rn.reg:
        print('가구를 못 찾음 (식기함·식탁이 1~2 m 앞에 정면 가까이 보이게)')
        return 1
    rn.renumber_tables()
    fur = rn.map_save()
    print('맵 저장 %s: %d 개' % (path, len(fur)))
    for f in fur:
        print('  %s %s 번호 %s: (%.2f, %.2f) %+.0f°' % (f['id'], f['kind'], f.get('number'), f['x'], f['y'], math.degrees(f['yaw'])))
    missing = {'holder'} - {f['kind'] for f in fur}
    if missing or sum(1 for f in fur if f['kind'] == 'table') < 2:
        print('  !! 아직 못 본 가구가 있음: 자리를 옮겨 다시 (demo.sh map save 는 지금 보이는 것만 더함)')
    return 0


def cmd_detect(cfg, lcfg, io, n):
    """읽기만: 지금 라이다로 식기함·식탁을 크기로 판별해 보이고, 등록되면 어디로 주차할지 계산만 한다 (파일·바퀴·팔 안 건드림)."""
    time.sleep(2.0)
    logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + '_detect')
    os.makedirs(logdir, exist_ok=True)
    rn = Runner(cfg, lcfg, io, False, logdir)
    rn.set_anchor(cfg['start'])
    sp = rn.spec
    print('등록 치수: 식기함 %s, 식탁 %s, 허용 ±%.0f cm, 다리 무늬(보조) %s' % (sp['holder']['size'], sp['table']['size'],
          100 * float(sp['table'].get('tol_m', 0.03)), sp['holder'].get('legs')))
    sr = io.scan_raw()
    if sr is None:
        print('스캔 없음')
        return 1
    a, r = sr
    det = gd.detect(float(a[0]), float(a[1] - a[0]), r, cfg['lidar_x'], sp)
    print('지금 한 장 (LIMO 기준 x 앞, y 왼쪽):')
    for line in gd.describe(det, show_rejects=False):
        print('  ' + line)
    rn.geo_load()
    seen = rn.geo_look(n=n)
    print('%d 장 판별 결과: %s' % (n, sorted(gd.NAME[k] for k in seen) or '등록할 만큼 일치한 것 없음'))
    for k, v in rn.reg.items():
        print('  %s: 가운데 (%.2f, %.2f), 긴 변 %+.0f°, 크기 %s%s' % (gd.NAME[k], v['center'][0], v['center'][1], math.degrees(v['yaw']),
              v['dims'], '' if v.get('verified') else ' (지난번 위치, 지금 안 보임)'))
    P, notes, _sides, bad, _lk = geo_station_poses(cfg, {k: v for k, v in rn.reg.items() if v.get('verified')})
    if bad:
        print('  들어갈 줄이 막힌 자리 (불가능 배치): %s' % bad)
    for k, v in P.items():
        print('  주차 자리 %s: (%.2f, %.2f, %+.0f°) (자리 기록 틀, 지금 LIMO %s)' % (k, v[0], v[1], math.degrees(v[2]),
              tuple(round(x, 2) for x in rn.pose())))
    for nt in notes:
        print('  ' + nt)
    print('로그 %s (등록 파일은 안 씀: 읽기만)' % logdir)
    return 0


def cmd_check(cfg, lcfg, io):
    time.sleep(3.0)
    print('자세 %s: %s' % (cfg['pose_topic'], io.odom_pose()))
    sr = io.scan_raw()
    print('스캔: %s' % ('없음' if sr is None else '%d 빔' % len(sr[1])))
    f = io.depth_frame()
    print('본체 깊이: %s' % ('없음' if f is None else '%dx%d, 유효 %.0f%%, 앞 장애물 검사: %s' % (
        f[0].shape[1], f[0].shape[0], 100 * (f[0] > 0).mean(), depth_obstacle(f[0], f[1], cfg))))
    a = io.arm_status()
    print('팔 상태: %s' % ('없음' if a is None else 'busy=%s alarm=%s' % (a.get('busy'), (a.get('alarm') or {}).get('state'))))
    v = io.vision()
    print('손목 노드 마지막 결과: %s' % ('없음' if v is None else {k: v.get(k) for k in ('id', 'cmd', 'ok', 'why')}))
    poses = load_yaml(cfg['poses_path']).get('poses') or {}
    print('자리 기록 (%s): %s' % (cfg['poses_path'], poses or '없음'))
    st = la.load_stations(lcfg)
    print('라이다 자리 (%s): %s' % (lcfg['stations_path'], sorted(st) or '없음'))
    g = cfg.get('geom') or {}
    print('크기로 찾기: %s, 지난번 등록 (%s): %s' % ('켬' if g.get('enabled') else '끔', g.get('objects_path'),
          (load_yaml(g.get('objects_path', '~/.config/ts_demo/objects.yaml')).get('objects') or '없음')))
    dl = io.depth_legs(lcfg)
    print('본체 깊이 다리 후보: %s' % ('사진 없음' if dl is None else '%d 개 %s, 바닥 높이 %s m' % (
        len(dl[0]), [[round(x, 3) for x in p] for p in dl[0]], None if dl[1] is None else round(dl[1], 3))))
    for line in plan_lines(cfg, lcfg, io.scan_raw()):
        print(line)
    feed = io.make_feed(lcfg)
    try:
        time.sleep(0.5)
        s = feed.get()
        print('지금 다리 후보 %d 개: %s' % (len(s.get('legs', [])), [[round(x, 3) for x in p] for p in s.get('legs', [])]))
        for name in sorted(st):
            feed.cfg.update({k: cfg['coarse'][k] for k in ('max_offset_m', 'max_offset_deg')})
            feed.select(name)
            time.sleep(0.6)
            x = feed.get().get('station') or {}
            print('  %s (%s): %s' % (name, x.get('source', 'legs'), la.fmt_err(x) if x.get('visible') else '안 맞음'))
    finally:
        feed.close()
    return 0


def parse_order(text):
    """'1번 테이블 2명' -> (1, 2). 시뮬 scenario_runner·BT order.py 와 같은 문장. 모르면 None."""
    import re
    m = re.search(r'(\d+)\s*번\s*(?:테이블|식탁)\D*?(\d+)\s*명', text or '')
    return (int(m.group(1)), int(m.group(2))) if m else None


class NavGoalBeacon:
    """/ts/nav/goal/status 다시 보내기 (앱 요청 11/23): 목표가 going 인 동안 1 Hz, 끝 상태 (done·failed·canceled·busy) 는
    그 뒤 after_s (10 s) 동안 1 Hz 더 보내고 멈춘다. 새 상태가 오면 바로 한 번 보내고 그 상태로 바꾼다. io 하나에 하나 (nav_goal_status 가 만듦).
    다시 보낼 때 JSON 은 처음과 똑같다 (t = 그 상태가 된 시각) -> 앱은 같은 t 면 같은 사건으로 본다."""

    def __init__(self, io, period_s=1.0, after_s=10.0):
        self.io, self.period_s, self.after_s = io, float(period_s), float(after_s)
        self.cur = None                # (js, state, 끝난 시각 또는 None)
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def send(self, js, state):
        with self.lock:
            self.cur = (js, state, None if state == 'going' else time.time())
            self._next = time.time() + self.period_s
        getattr(self.io, 'nav_status', lambda j: None)(js)

    def _loop(self):
        while True:
            time.sleep(0.1)
            with self.lock:
                cur = self.cur
                if cur is None or time.time() < self._next:
                    continue
                if cur[2] is not None and time.time() - cur[2] > self.after_s + 0.5 * self.period_s:   # 끝 + 1 s, 2 s, ..., 10 s 까지
                    self.cur = None
                    continue
                self._next += self.period_s
            getattr(self.io, 'nav_status', lambda j: None)(cur[0])


_NAV_BEACONS = {}
_NAV_BEACONS_LOCK = threading.Lock()


def nav_goal_status(io, state, frame, x, y, yaw, why=''):
    """/ts/nav/goal/status (std_msgs/String JSON): {"state", "goal": [x, y, yaw_deg] (받은 틀 그대로), "frame", "why", "t"}.
    state = going (목표 시작) | done | failed | canceled (새 목표·멈춤) | busy (serve 가 일하는 중이라 안 받음). why 는 failed·canceled·busy 때.
    지금 한 번 + NavGoalBeacon 이 going 동안 1 Hz, 끝 상태는 10 s 더 1 Hz."""
    d = {'state': state, 'goal': [round(float(x), 3), round(float(y), 3), round(math.degrees(float(yaw)), 1)],
         'frame': frame or 'map', 't': round(time.time(), 2)}
    if why or state in ('failed', 'canceled', 'busy'):
        d['why'] = str(why)
    js = json.dumps(d, ensure_ascii=False)
    if not hasattr(io, 'nav_status'):
        return js
    with _NAV_BEACONS_LOCK:
        bc = _NAV_BEACONS.get(id(io))
        if bc is None or bc.io is not io:
            bc = _NAV_BEACONS[id(io)] = NavGoalBeacon(io)
    bc.send(js, state)
    return js


class NavGoalDesk:
    """serve 에서 /ts/nav/goal 을 일하는 동안 거절 (주문·배달·scan 중: 팔 일을 끊지 않는다). busy 인 동안 온 목표는
    이 스레드가 바로 꺼내 /ts/nav/goal/status 로 state 'busy' 를 낸다 (일이 끝난 뒤 묵은 목표로 가지 않게). 쉬는 중 목표는 serve 고리가 받는다."""

    def __init__(self, io, period_s=0.2):
        self.io, self.period_s = io, float(period_s)
        self.busy = ''                 # 일하는 이유 (빈 문자열 = 쉬는 중)
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            time.sleep(self.period_s)
            why = self.busy
            if why:
                g = self.io.next_goal() if hasattr(self.io, 'next_goal') else None
                if g is not None:
                    _, frame, x, y, yaw = g
                    nav_goal_status(self.io, 'busy', frame, x, y, yaw, '%s 중이라 목표를 받지 않음 (끝난 뒤 다시 보내기)' % why)


class FetchDesk:
    """앱 '물체 골라 배달' 입구 (/ts/fetch, BT 연결 전까지, serve 모드).
    받기 {"req", "cmd": "fetch"(기본)|"scan", "object": "paper_cup#1", "table": 1, "seat": 1(없을 수 있음)}.
    상태 /ts/fetch/status {"req", "object", "table", "seat", "state": accepted|rejected|running|done|failed, "stage": to_holder|scan|pick|to_table|place, "reason"}:
    요청마다 일하는 동안 1 Hz, 끝난 뒤(거절 포함) 10 s 동안 1 Hz 더. 일하는 동안 온 요청은 이 스레드가 바로 거절한다."""

    def __init__(self, io, after_s=10.0):
        self.io, self.after_s = io, float(after_s)
        self.jobs = {}                 # req -> [상태 dict, 끝난 시각 또는 None]
        self.busy = False
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def pub(self, req, **kw):
        with self.lock:
            j = self.jobs.setdefault(req, [{'req': req, 'object': None, 'table': None, 'seat': None, 'state': '', 'stage': '', 'reason': ''}, None])
            j[0].update(kw)
            if j[0]['state'] in ('rejected', 'done', 'failed') and j[1] is None:
                j[1] = time.time()
            js = json.dumps(dict(j[0], t=round(time.time(), 2)), ensure_ascii=False)
        getattr(self.io, 'fetch_status', lambda j: None)(js)

    def reject(self, d, reason):
        d = d if isinstance(d, dict) else {}
        self.pub(d.get('req'), object=d.get('object'), table=d.get('table'), seat=d.get('seat'), state='rejected', reason=reason)

    def _loop(self):
        while True:
            time.sleep(1.0)
            if self.busy:              # 일하는 동안 온 요청은 거절
                m = getattr(self.io, 'next_fetch', lambda: None)()
                if m:
                    try:
                        d = json.loads(m)
                    except ValueError:
                        d = {}
                    self.reject(d, '이미 다른 일을 하는 중')
            now = time.time()
            with self.lock:
                for req in [r for r, j in self.jobs.items() if j[1] is not None and now - j[1] > self.after_s]:
                    self.jobs.pop(req)
                live = [r for r in self.jobs]
            for r in live:
                self.pub(r)


def fetch_objects(io, max_age_s=5.0):
    """/ts/arm/objects 의 식기함 위 물체 {id: 물체} (마지막 값이 max_age_s 안일 때)."""
    o = getattr(io, 'arm_objects', lambda: None)()
    if o is None or time.time() - o[0] > max_age_s:
        return {}
    return {x.get('id'): x for x in (o[1] or {}).get('objects') or [] if x.get('state', 'seen') == 'seen' and x.get('where', 'holder') == 'holder'}


def handle_fetch(cfg, lcfg, io, live, desk, msg, last):
    """/ts/fetch 요청 하나 (serve 루프에서, 일하는 동안 막힘). last = {'rn': 마지막 Runner, 'odom': 그때 odom} (scan 은 식기함 옆일 때만)."""
    try:
        d = json.loads(msg)
        assert isinstance(d, dict)
    except (ValueError, AssertionError):
        return desk.reject({}, '알아듣지 못한 요청: %s' % msg[:80])
    req, cmd = d.get('req'), d.get('cmd') or 'fetch'
    if not req:
        return desk.reject(d, 'req 없음')
    o_now = io.odom_pose()
    rn0, o0 = last.get('rn'), last.get('odom')
    at_holder = bool(rn0 is not None and rn0.at_holder and o_now is not None and o0 is not None and
                     math.hypot(o_now[0] - o0[0], o_now[1] - o0[1]) < 0.03 and abs(la.wrap(o_now[2] - o0[2])) < math.radians(2.0))
    if cmd == 'scan':
        desk.busy = True
        try:
            desk.pub(req, state='accepted', stage='scan' if at_holder else 'to_holder')
            if not at_holder:          # 식기함 옆이 아니면 먼저 식기함 옆면 가운데로 (팔 scan 은 식기함 옆에서만 뜻이 있음)
                getattr(io, 'clear_stop', lambda: None)()
                logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + ('_scan_live' if live else '_scan_dry'))
                os.makedirs(logdir, exist_ok=True)
                rn0 = Runner(cfg, lcfg, io, live, logdir)
                rn0.on_stage = lambda st: desk.pub(req, state='running', stage='to_holder' if st == 'to_holder' else st)
                desk.pub(req, state='running', stage='to_holder')
                it0 = next((k for k, v in cfg['items'].items() if v.get('object') == 'cup'), list(cfg['items'])[0])
                rn0.run(['holder'], cfg['start'], [it0], order='scan')
                last.update(rn=rn0, odom=io.odom_pose())
                if not rn0.at_holder:
                    rec = (getattr(rn0, 'items_done', None) or [{}])[0]
                    desk.pub(req, state='failed', stage='to_holder', reason=rec.get('code') or rec.get('why') or rn0.st.get('error') or '식기함 주차 실패')
                    return None
            desk.pub(req, state='running', stage='scan')
            ok = rn0.arm(dict({'cmd': 'scan'}, **rn0.furniture_side_fields(rn0.c['holder'])), 'scan_app')
            out = rn0.last_arm or {}
            desk.pub(req, state='done' if ok else 'failed', stage='scan', reason='' if ok else str(out.get('why') or '팔 scan 실패'),
                     result={k: out.get(k) for k in ('seen', 'counts', 'reach') if k in out})
        finally:
            desk.busy = False
        return None
    if cmd != 'fetch':
        return desk.reject(d, '모르는 cmd %s (fetch|scan)' % cmd)
    oid = d.get('object')
    objs = fetch_objects(io)
    if not oid or oid not in objs:
        return desk.reject(d, '물체 %s 가 /ts/arm/objects 에 없음 (식기함 위에서 보인 물체만)' % oid)
    try:
        tno = int(d.get('table'))
    except (TypeError, ValueError):
        tno = 0
    if not (1 <= tno <= int(cfg.get('tables_max', 2))):
        return desk.reject(d, '식탁 번호 %s 가 없음 (1~%d)' % (d.get('table'), int(cfg.get('tables_max', 2))))
    seat = int(d.get('seat') or 1)
    if not (1 <= seat <= int(cfg.get('people_max', 2))):
        return desk.reject(d, '자리 번호 %s 가 없음 (1~%d)' % (seat, int(cfg.get('people_max', 2))))
    kind = objs[oid].get('kind') or str(oid).split('#')[0]
    it = next((k for k, v in cfg['items'].items() if ARM_KIND.get(v.get('object'), v.get('object')) == kind), None)
    if it is None:
        return desk.reject(d, '물체 종류 %s 를 놓는 규칙이 없음 (설정 items)' % kind)
    base = dict(object=oid, table=tno, seat=seat)
    desk.busy = True
    try:
        desk.pub(req, state='accepted', stage='', **base)
        getattr(io, 'clear_stop', lambda: None)()
        logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + ('_fetch_live' if live else '_fetch_dry'))
        os.makedirs(logdir, exist_ok=True)
        rn = Runner(cfg, lcfg, io, live, logdir)
        rn.fetch_id = oid
        if at_holder:                  # 지난 일(scan 등)로 식기함 옆에 서 있음: 다시 주차하지 않고 그 자리에서 (판 옆 제자리 회전 금지)
            rn.at_holder = rn.at_board = True
            rn.holder_n, rn.holder_s, rn.holder_gap = rn0.holder_n, rn0.holder_s, rn0.holder_gap
            rn.holder_known, rn.taught_x = dict(rn0.holder_known), rn0.taught_x
            rn.exit_need = dict(rn0.exit_need)
        rn.on_stage = lambda st: desk.pub(req, state='running', stage=st)
        rn.log('앱 배달 요청 %s: %s -> %d번 식탁 %d번 자리' % (req, oid, tno, seat))
        desk.pub(req, state='running', stage='to_holder')
        ok = rn.run(['holder', 'pick', 'table', 'place'], cfg['start'], [it], order='fetch %s' % oid, table_no=tno, seat=seat)
        rec = (getattr(rn, 'items_done', None) or [{}])[0]
        why = '' if ok else (rec.get('code') or rec.get('why') or rn.st.get('error') or rn.st.get('message') or '실패')
        desk.pub(req, state='done' if ok else 'failed', reason=why, next=rec.get('next'))
        getattr(io, 'report', lambda rn: None)(rn)
        last.update(rn=rn, odom=io.odom_pose())
    finally:
        desk.busy = False
    return None


def cmd_serve(cfg, lcfg, io, live):
    """주문을 기다린다. 주문마다 새 실행 (로그 폴더 따로). 실행 중에 온 주문은 거절을 상태로 알린다 (Runner.status_loop).
    지금 실행기는 1번 식탁 1명 자리만 차린다 (table1_seat1) -> 다른 주문은 거절하고 이유를 상태로.
    쉬는 중에는 /ts/nav/goal (앱 지도에서 찍은 목표) 도 받아 goto 와 같은 코드 (Runner.goal_go, 실행기 길 찾기) 로 간다. 상태 /ts/nav/goal/status.
    주문·배달·scan 이 도는 동안 온 목표는 끊지 않고 'busy' 로 거절 (NavGoalDesk). 목표로 가는 동안 온 주문·배달은 줄을 서서 도착 뒤에 한다
    (새 목표는 앞 목표를 바꾸고, /ts/demo/stop 은 멈춘다)."""
    stop = {'v': False}
    gl = {'rn': None, 'prev': None}     # 목표 이동용 Runner (주문·배달 사이에 다시 씀), 마지막으로 일한 Runner (위치 이어받기)

    def on_sig(*_):
        stop['v'] = True
        if gl['rn'] is not None:
            gl['rn'].stop = True        # 목표로 가는 중이면 멈춤
        io.send(0.0, 0.0)
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    idle = {'state': 'idle', 'step': '', 'item': '', 'result': '', 'message': '주문을 기다립니다', 'order': '', 'seq': 0}

    def pub(**kw):
        idle.update(kw)
        idle['seq'] += 1
        idle['t'] = round(time.time(), 2)
        getattr(io, 'status', lambda j: None)(json.dumps(idle, ensure_ascii=False))

    def serve_fail(what, e):
        import traceback
        traceback.print_exc()
        io.send(0.0, 0.0)                # 바퀴 0
        try:
            io.arm_stop()
        except Exception:
            pass
        pub(state='idle', message='%s 실행 중 오류로 멈춤: %s: %s (다음 주문을 기다립니다)' % (what, type(e).__name__, e), result='fail', order='', step='', item='')
    time.sleep(2.0)
    print('주문 기다림 (/ts/order, %s)' % ('LIVE' if live else 'DRY'), flush=True)
    last = 0.0
    n_runs = 0
    desk = FetchDesk(io)                # 앱 '물체 골라 배달' (/ts/fetch -> /ts/fetch/status)
    gdesk = NavGoalDesk(io)             # 일하는 동안 온 /ts/nav/goal 은 'busy'
    fetch_last = {}
    while not stop['v']:
        f = getattr(io, 'next_fetch', lambda: None)()
        if f:
            gdesk.busy = '배달 요청'
            try:
                handle_fetch(cfg, lcfg, io, live, desk, f, fetch_last)
            except Exception as e_:          # 일 하나가 죽어도 serve 는 계속 (11/23 실물: 주차 중 TypeError 로 서버째 죽음)
                serve_fail('배달 요청', e_)
                try:
                    d_ = json.loads(f)
                    desk.pub(d_.get('req'), state='failed', reason='실행기 오류: %s' % e_)
                except Exception:
                    pass
            finally:
                gdesk.busy = ''
            if fetch_last.get('rn') is not None:
                gl.update(rn=None, prev=fetch_last['rn'])
            n_runs += 1
            idle.update(state='idle', message='주문을 기다립니다 (지난 배달 요청 끝)', order='', step='', item='')
            continue
        g = io.next_goal() if hasattr(io, 'next_goal') else None
        if g is not None:
            if not live:
                nav_goal_status(io, 'failed', g[1], *g[2:], why='DRY (serve --live 아님): 바퀴를 움직이지 않음')
                continue
            if gl['rn'] is None:
                logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + '_goal')
                os.makedirs(logdir, exist_ok=True)
                gl['rn'] = Runner(cfg, lcfg, io, live, logdir)
                gl['rn'].goal_prepare(prev=gl['prev'])
            pub(message='앱 목표로 이동 중 (/ts/nav/goal, 상태 /ts/nav/goal/status)')
            try:
                st_ = gl['rn'].goal_go(g)
            except Exception as e_:
                serve_fail('목표 이동', e_)
                nav_goal_status(io, 'failed', g[1], *g[2:], why='실행기 오류: %s' % e_)
                gl['rn'] = None
                st_ = 'failed'
            gl['prev'] = gl['rn'] or gl['prev']
            pub(message='주문을 기다립니다 (지난 목표 이동: %s)' % st_)
            continue
        if getattr(io, 'stop_requested', lambda: False)():
            io.send(0.0, 0.0)           # 쉬는 중 멈춤: 바퀴 0 (다음 일은 새로 시작)
            getattr(io, 'clear_stop', lambda: None)()
        a = getattr(io, 'next_assign', lambda rn=None: None)(None)
        if a:
            try:
                d = {str(k): str(v) for k, v in json.loads(a).items()}
                path = os.path.expanduser(cfg['geom'].get('objects_path', '~/.config/ts_demo/objects.yaml'))
                full = load_yaml(path)
                full['assign'] = d
                save_yaml(path, full)
                pub(message='식탁 번호 지정 받음 (다음 주문부터): %s' % d)
            except (ValueError, AttributeError):
                pub(message='식탁 번호 지정을 알아듣지 못했습니다: %s' % a)
        o = getattr(io, 'next_order', lambda: None)()
        if not o:
            if time.time() - last > 1.0:
                pub()
                last = time.time()
            if getattr(io, 'serve_done', lambda n: False)(n_runs):
                break
            time.sleep(0.2)
            continue
        po = parse_order(o)
        if po is None:
            pub(message='주문을 알아듣지 못했습니다: "%s" (예: 1번 테이블 1명)' % o, result='fail', order=o)
            continue
        tno, people = po
        if not (1 <= tno <= int(cfg.get('tables_max', 2)) and 1 <= people <= int(cfg.get('people_max', 2))):
            pub(message='%d번 테이블 %d명은 못 합니다 (식탁 1~%d, 1~%d명) (주문 "%s")' % (
                tno, people, int(cfg.get('tables_max', 2)), int(cfg.get('people_max', 2)), o), result='fail', order=o)
            continue
        getattr(io, 'clear_stop', lambda: None)()
        logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + ('_live' if live else '_dry'))
        os.makedirs(logdir, exist_ok=True)
        rn = Runner(cfg, lcfg, io, live, logdir)
        rn.log('주문 "%s" -> %d번 테이블 %d명' % (o, tno, people))
        gdesk.busy = '주문 실행'
        try:
            ok = rn.run(['holder', 'pick', 'table', 'place', 'home'], cfg['start'], list(cfg['objects']), order=o, table_no=tno, people=people)
        except Exception as e_:
            serve_fail('주문 "%s"' % o, e_)
            ok = False
            rn.st['state'] = 'failed'
        finally:
            gdesk.busy = ''
        gl.update(rn=None, prev=rn)
        getattr(io, 'report', lambda rn: None)(rn)
        n_runs += 1
        idle.update(state='idle', message='주문을 기다립니다 (지난 주문 "%s": %s)' % (o, rn.st.get('state')), result='ok' if ok else 'fail',
                    order='', step='', item='')
    return 0


def main():
    ap = argparse.ArgumentParser(description='LIMO 혼자 시연 실행기')
    ap.add_argument('--config')
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--live', action='store_true', help='바퀴·팔·음성 명령을 실제로 보냄 (없으면 DRY)')
    r.add_argument('--steps', default='holder,pick,table,place,home')
    r.add_argument('--start-at', help='출발 자리 이름 (기본 설정 start)')
    r.add_argument('--items', help='놓을 물건 순서 (기본 설정 objects). 예: plate 또는 plate,cup')
    r.add_argument('--fake', action='store_true', help='가짜 세상으로 시험 (ROS 없음, test_demo_fake.py)')
    r.add_argument('--skip-pick', action='store_true', help='집기 건너뜀 모드 (설정 pick.skip): 식기함 주차 -> scan -> (안 집음) -> 식탁 주차 -> (안 놓음)')
    r.add_argument('--no-arm', action='store_true', help='팔 끔 (설정 arm.off): /ts/arm/* 명령을 아무것도 안 보냄, scan 도 안 함 (주행·주차만)')
    r.add_argument('--table', type=int, help='식탁 번호 (1, 2). 기본 설정 table_no')
    r.add_argument('--people', type=int, default=1, help='인원 (1, 2). 2 이면 식탁 맞은편 자리도')
    p = sub.add_parser('pose')
    p.add_argument('name')
    te = sub.add_parser('teach-edge', help='지금 옆의 곧은 면(식탁 옆면)을 직선 자리로 기록 (읽기만)')
    te.add_argument('name')
    te.add_argument('--side', choices=['right', 'left'], default='right')
    sv = sub.add_parser('serve', help='/ts/order ("N번 테이블 M명")·/ts/fetch 를 기다렸다가 실행, /ts/demo/status 로 상태. '
                                      '쉬는 중에는 /ts/nav/goal 도 받음 (상태 /ts/nav/goal/status)')
    sv.add_argument('--live', action='store_true', help='바퀴·팔·음성 명령을 실제로 보냄 (없으면 DRY)')
    sv.add_argument('--fake', action='store_true', help='가짜 세상 (FAKE_ORDER 로 주문)')
    sv.add_argument('--skip-pick', action='store_true', help='집기 건너뜀 모드 (설정 pick.skip)')
    sv.add_argument('--no-arm', action='store_true', help='팔 끔 (설정 arm.off): /ts/arm/* 명령을 아무것도 안 보냄')
    sub.add_parser('check')
    gt = sub.add_parser('goto', help='목표 대기: /ts/nav/goal (PoseStamped, frame map|odom) 을 받으면 실행기 길 찾기 (지역 지도 + A*) 로 그리로, '
                                     '상태 /ts/nav/goal/status')
    gt.add_argument('--fake', action='store_true', help='가짜 세상 (FAKE_GOALS="x,y,deg[,frame[,초]];..." 로 목표)')
    mp = sub.add_parser('map', help='맵 만들기·보기 (읽기만): save = 지금 보이는 가구를 맵 파일로, show = 보기')
    mp.add_argument('what', choices=['save', 'show'])
    mp.add_argument('--fake', action='store_true')
    rf = sub.add_parser('refl', help='검은 스커트 반사 재기 (읽기만): 자리를 바꿔 3~5 번, 맞춘 geom.table.refl 값을 보여 줌')
    rf.add_argument('--reset', action='store_true', help='쌓인 시료를 지우고 새로')
    rf.add_argument('--fake', action='store_true')
    dt = sub.add_parser('detect', help='지금 라이다로 식기함·식탁을 크기로 판별 (읽기만)')
    dt.add_argument('--n', type=int, default=10)
    dt.add_argument('--fake', action='store_true', help='가짜 세상 스캔으로 (ROS 없음)')
    args = ap.parse_args()
    cfg, lcfg = load_cfgs(args)
    if getattr(args, 'skip_pick', False):
        cfg.setdefault('pick', {})['skip'] = True
    if getattr(args, 'no_arm', False):
        cfg.setdefault('arm', {})['off'] = True
        cfg.setdefault('pick', {})['skip'] = True
    if args.cmd in ('run', 'detect', 'serve', 'refl', 'map', 'goto') and args.fake:
        import test_demo_fake
        io = test_demo_fake.FakeIO(cfg, lcfg)
        live = True
    else:
        live = (args.cmd in ('run', 'serve') and args.live) or args.cmd == 'goto'
        io = RosIO(cfg, live)
    try:
        if args.cmd == 'pose':
            return cmd_pose(cfg, io, args.name)
        if args.cmd == 'teach-edge':
            return cmd_teach_edge(cfg, lcfg, io, args.name, -1.0 if args.side == 'right' else 1.0)
        if args.cmd == 'check':
            return cmd_check(cfg, lcfg, io)
        if args.cmd == 'detect':
            return cmd_detect(cfg, lcfg, io, args.n)
        if args.cmd == 'map':
            return cmd_map(cfg, lcfg, io, args.what)
        if args.cmd == 'refl':
            return cmd_refl(cfg, lcfg, io, args.reset)
        if args.cmd == 'goto':
            os.makedirs(os.path.join(os.path.expanduser(cfg['log_root'])), exist_ok=True)
            gdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S_goto'))
            os.makedirs(gdir, exist_ok=True)
            rn = Runner(cfg, lcfg, io, True, gdir)

            def on_sig_g(*_):
                rn._goto_quit = True
                rn.stop = True                 # 가는 중이면 멈춤 (check_stop)
                io.send(0.0, 0.0)
            signal.signal(signal.SIGINT, on_sig_g)
            signal.signal(signal.SIGTERM, on_sig_g)
            try:
                return rn.goto_loop()
            finally:
                rn.halt()
        if args.cmd == 'serve':
            return cmd_serve(cfg, lcfg, io, live)
        logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + ('_live' if live else '_dry'))
        os.makedirs(logdir, exist_ok=True)
        rn = Runner(cfg, lcfg, io, live, logdir)

        def on_sig(*_):
            rn.stop = True
            io.send(0.0, 0.0)
        signal.signal(signal.SIGINT, on_sig)
        signal.signal(signal.SIGTERM, on_sig)
        time.sleep(2.0)                 # 발견·첫 메시지
        steps = [s.strip() for s in args.steps.split(',') if s.strip()]
        items = [s.strip() for s in (args.items or ','.join(cfg['objects'])).split(',') if s.strip()]
        bad = [i for i in items if i not in cfg['items']]
        if bad:
            print('모르는 물건: %s (설정 items: %s)' % (bad, sorted(cfg['items'])))
            return 2
        ok = rn.run(steps, args.start_at or cfg['start'], items, table_no=args.table, people=args.people)
        getattr(io, 'report', lambda rn: None)(rn)
        return 0 if ok else 1
    finally:
        io.close()


if __name__ == '__main__':
    sys.exit(main())
