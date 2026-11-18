#!/usr/bin/env python3
"""LIMO 혼자 시연 실행기 (얇은 실행기): 있는 조각을 순서대로 잇는다.

  1명 자리 세팅: 물건마다 (접시 -> 컵 -> 숟가락 -> 젓가락)
    식기함 자리로 이동(odom 닫힌 고리) -> 라이다 주차(다리) -> 팔 pick carry(손목 카메라) -> 식기함에서 앞으로 빠져 회전
    -> 식탁 자리 뒤 같은 줄 (본체 카메라로 식탁 확인) -> 옆면 직선으로 줄 맞추기 -> 곧게 들어가 간격 3 cm 평행 주차
    -> 자리 배치(면 가운데 + 물건별 u, v)로 놓을 점 계산, 팔이 안 닿으면 면을 따라 앞뒤로 / 빠졌다가 다시 -> 팔 place -> 앞으로 빠짐
  -> 복귀. 실패하면 한 번 더, 그래도 안 되면 음성으로 알리고 다음 물건. 음성은 say_node(/ts/say).

  python3 demo_runner.py run   [--live] [--steps holder,pick,table,place,home] [--items plate,cup,spoon,chopsticks] [--start-at home]
  python3 demo_runner.py check                 # 토픽·자리 기록·지금 보이는 다리 확인 (읽기만)
  python3 demo_runner.py pose NAME             # 지금 odom 자세를 자리 NAME 으로 기록 (읽기만)
  python3 demo_runner.py run --fake            # 가짜 세상(라이다·바퀴·팔)으로 전체 흐름 시험 (ROS 없이)

기본은 DRY: 바퀴·팔·음성 명령을 보내지 않고 계획만 로그로 낸다. --live 일 때만 보낸다.
ROS 연결 (11/18 확인): 호스트 Humble 의 센서·바퀴(/scan /odom /cmd_vel)는 ROS_LOCALHOST_ONLY=1 에서만,
컨테이너(Jazzy, Fast DDS 도메인 0)의 /ts/arm/* 와 say_node 의 /ts/say 는 ROS_LOCALHOST_ONLY=0 + UDPv4 에서만 보인다.
그래서 한 프로세스에 rclpy 컨텍스트를 둘 만든다 (lo = 1, net = 0). FASTDDS_BUILTIN_TRANSPORTS=UDPv4 는 demo.sh 가 넣는다.
"""
import argparse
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

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_DIR = os.path.expanduser(os.environ.get('TS_NAV_DIR', os.path.join(HERE, '..', 'nav')))
sys.path.insert(0, NAV_DIR)          # lidar_align.py, align_station.py, aruco_align.py (feature/aruco-align, deploy_demo.sh 가 복사)
import lidar_align as la            # noqa: E402
import align_station as als         # noqa: E402

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


class Abort(Exception):
    pass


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


def fit_edge(pts, side=-1.0, max_side=1.0, tol=0.015, gap=0.25, rng=None, d_range=None):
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
        if abs(u[1]) > math.sin(math.radians(40)):          # LIMO 와 대략 나란한 면만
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


class EdgeFeed(la.LidarFeed):
    """lidar_align.LidarFeed + 직선 자리: 자리에 다리가 있고 보이면 다리, 아니면 가르친 곧은 면(edge)으로 같은 모양의 측정값을 낸다.
    그래서 lidar_align 의 주차 제어기(run_align)를 그대로 쓴다."""
    edge_len = {}      # 자리별로 잰 면 길이 (두 끝이 다 보이고 앞 끝이 가까울 때 잰 값들의 가운데값)
    edge_len_samples = {}

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.lock = threading.RLock()

    def _on_scan(self, msg):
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


def depth_obstacle(z, K, cfg, step=4):
    """본체 깊이로 진행 방향 장애물. 반환 이유 문자열 또는 None.
    (a) 통로(|y| < corridor) 안, 앞면에서 depth_obstacle_m 안, 바닥 위 2~40 cm 점이 많으면 막힘.
    (b) 검은 판은 깊이가 아예 안 나온다 (11/18 실측: 판 앞면·윗면 유효 0 %). 그래서 지평선 근처(카메라 높이 = 판 높이) 가운데 칸이
        대부분 비어 있으면 '검은 물체 또는 너무 가까움' 으로 보고 멈춘다. 바닥은 지평선 아래라 이 칸에 안 들어온다."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    c = cfg
    r0, r1 = int(cy - c['depth_hole_rows'][0]), int(cy + c['depth_hole_rows'][1])
    c0, c1 = int(cx - c['depth_hole_cols']), int(cx + c['depth_hole_cols'])
    win = z[max(0, r0):r1, max(0, c0):c1]
    if win.size and (win == 0).mean() > c['depth_hole_frac']:
        return '깊이 카메라 앞 가운데가 %.0f%% 비어 있음 (검은 물체 또는 너무 가까움)' % (100 * (win == 0).mean())
    zz = z[::step, ::step].astype(np.float64) / 1000.0
    v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
    ok = zz > 0.1
    zz, u, v = zz[ok], u[ok], v[ok]
    x0, y0, h0 = c['cam_xyz']
    xb, yb, hb = x0 + zz, y0 - (u - cx) / fx * zz, h0 - (v - cy) / fy * zz
    fl = float(c['floor_z'])
    m = ((xb > c['body_front_m']) & (xb < c['body_front_m'] + c['depth_obstacle_m']) & (np.abs(yb) < c['corridor_half_m'])
         & (hb > fl + 0.02) & (hb < fl + 0.40))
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


# ---------------------------------------------------------------- ROS 입출력
class RosIO:
    def __init__(self, cfg, live):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
        from std_msgs.msg import String, Empty
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, CompressedImage
        from geometry_msgs.msg import Twist
        self.rclpy, self.String, self.Empty, self.Twist = rclpy, String, Empty, Twist
        self.CompressedImage, self.qsens = CompressedImage, qos_profile_sensor_data
        self.cfg, self.live = cfg, live
        env0 = os.environ.get('ROS_LOCALHOST_ONLY')
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init()                                   # 기본 컨텍스트 = 호스트 센서·바퀴 (lidar_align.LidarFeed 도 여기 붙는다)
        os.environ['ROS_LOCALHOST_ONLY'] = '0'
        self.ctx = Context()
        rclpy.init(context=self.ctx)                   # 팔·음성
        if env0 is None:
            os.environ.pop('ROS_LOCALHOST_ONLY')
        else:
            os.environ['ROS_LOCALHOST_ONLY'] = env0
        self.lo = rclpy.create_node('ts_demo_runner')
        self.net = rclpy.create_node('ts_demo_runner_net', context=self.ctx)
        self.d = {'odom': None, 'scan': None, 'arm': None, 'vision': None, 'stop': False}
        self.lo.create_subscription(Odometry, cfg['pose_topic'], lambda m: self.d.__setitem__('odom', (time.time(), m)), 10)
        self.lo.create_subscription(LaserScan, '/scan', lambda m: self.d.__setitem__('scan', (time.time(), m)), qos_profile_sensor_data)
        from sensor_msgs.msg import Image, CameraInfo
        self.d['depth'] = self.d['K'] = None              # 본체 깊이: 주행 중 장애물·목표 찾기에 계속 받는다 (최근 1장만 둠)
        self.lo.create_subscription(Image, cfg['depth_topic'], lambda m: self.d.__setitem__('depth', (time.time(), m)), qos_profile_sensor_data)
        self.lo.create_subscription(CameraInfo, cfg['depth_info_topic'], lambda m: self.d.__setitem__('K', list(m.k)), qos_profile_sensor_data)
        for n in (self.lo, self.net):                  # 멈춤은 어느 쪽에서 보내도 받는다
            n.create_subscription(Empty, '/ts/demo/stop', lambda m: self.d.__setitem__('stop', True), 10)
        self.net.create_subscription(String, '/ts/arm/status', lambda m: self._js('arm', m), 10)
        self.net.create_subscription(String, '/ts/arm/vision', lambda m: self._js('vision', m), 10)
        self.cmd_pub = self.lo.create_publisher(Twist, cfg['cmd_vel_topic'], 10) if live else None
        self.req_pub = self.net.create_publisher(String, '/ts/arm/vision_req', 10) if live else None
        self.stop_pub = self.net.create_publisher(Empty, '/ts/arm/stop', 10) if live else None
        self.say_pub = self.net.create_publisher(String, '/ts/say', 10) if live else None
        self.traj_pub = self.net.create_publisher(String, '/ts/arm/traj', 10) if live else None
        self.exs = []
        for node, ctx in ((self.lo, None), (self.net, self.ctx)):
            ex = SingleThreadedExecutor(context=ctx) if ctx else SingleThreadedExecutor()
            ex.add_node(node)
            self.exs.append(ex)
            threading.Thread(target=self._spin, args=(ex,), daemon=True).start()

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
        """vision node 가 저장한 손목 사진(컨테이너 /tmp/ts_vision/<id>_*.jpg)을 로그로 복사 (읽기만)."""
        try:
            out = subprocess.run(['docker', 'exec', 'physical_ai_server', 'bash', '-c', 'ls /tmp/ts_vision/%s_* 2>/dev/null' % rid],
                                 capture_output=True, text=True, timeout=10).stdout.split()
            for f in out[:10]:
                subprocess.run(['docker', 'cp', 'physical_ai_server:%s' % f, dst], timeout=10)
            return out
        except Exception as e:  # noqa: BLE001
            return ['복사 실패 %r' % e]

    def close(self):
        self.send(0.0, 0.0)
        for ex in self.exs:
            ex.shutdown(timeout_sec=0.5)
        self.rclpy.try_shutdown()
        self.rclpy.try_shutdown(context=self.ctx)


# ---------------------------------------------------------------- 실행기
class Runner:
    def __init__(self, cfg, lcfg, io, live, logdir):
        self.c, self.lcfg, self.io, self.live, self.logdir = cfg, lcfg, io, live, logdir
        self.poses = (load_yaml(cfg['poses_path']).get('poses') or {})
        self.anchor = (0.0, 0.0, 0.0)          # 추정 자세 = anchor ∘ odom  (자리 기록과 같은 틀)
        self.t0 = time.time()
        self.stop = False
        self.results = []
        self.flog = open(os.path.join(logdir, 'run.log'), 'a')
        self.fev = open(os.path.join(logdir, 'events.jsonl'), 'a')
        self.feed = None
        self._last_dry = 0.0
        self.lidar_mask = []                   # [(시작°, 끝°)] 쥔 물체가 가리는 라이다 각도 (pick 뒤 잼)
        self.side_wall = None                  # (쪽 s, 거리 m): 판 옆을 따라 곧게 갈 때 그 판 면(이 거리 바깥 점)은 장애물에서 뺀다
        self.at_board = False                  # 판 옆까지 들어갔나 (다시 주차할 때 앞으로 빠져야 하나)
        self.carrying = False                  # 쥔 물체가 있으면 라이다 carry_self_r 안 점은 무시 (safe_move.py 규칙)
        self.learned = {}                      # 직선 자리: 처음 맞춘 뒤의 실제 자세 (기록한 자세가 틀렸어도 다음 번엔 여기로)
        self.exit_need = {}                    # 자리별: 판 옆에서 빠져 회전해도 되는 앞으로 갈 거리 (주차 때 잼)
        self.layout = []                       # 놓은 물건별 계산 기록

    # ---- 기록
    def log(self, msg):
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
        if time.time() - self.t0 > float(self.c['total_time_s']):
            raise Abort('전체 시간 제한 %.0f s 넘음' % self.c['total_time_s'])

    def arm_idle(self):
        a = self.io.arm_status()
        if a is None:
            return False, '팔 상태(/ts/arm/status)가 안 옴'
        if a.get('busy'):
            return False, '팔이 움직이는 중 (busy)'
        v = self.io.vision() or {}
        if v.get('ok') is None and v.get('note') == 'working':
            return False, '손목 노드가 일하는 중'
        return True, ''

    def blocked(self, v, w):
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
        if self.side_wall is not None:                 # 간격 3 cm 로 나란히 선 판 옆면은 통로(±0.13) 경계에 걸린다 -> 그 면 바깥 점은 뺌
            sw, dist = self.side_wall
            pts = pts[~(pts[:, 1] * sw > max(0.115, dist - 0.025))]   # 몸 반폭 0.11 바깥이면 곧게 갈 때 안 닿음
        c = self.c
        if v > float(c['depth_check_min_v']) or (v > 0 and self.lidar_mask):
            f = self.io.depth_frame()
            if f is None:
                return '깊이 카메라가 안 옴 (빠른 주행에는 라이다 + 깊이 둘 다 필요)'
            why = depth_obstacle(f[0], f[1], c)
            if why:
                return why
        if abs(v) > 1e-4:
            if v > 0:
                m = (pts[:, 0] > c['body_front_m'] - 0.02) & (pts[:, 0] < c['body_front_m'] + c['obstacle_m'])
            else:
                return None      # 뒤는 라이다 시야(±110°) 밖: 후진은 느린 속도·짧은 거리로만 (설정 depart)
            m &= np.abs(pts[:, 1]) < c['corridor_half_m']
            if m.sum() >= 2:
                p = pts[m][np.argmin(pts[m][:, 0])]
                return '앞 %.2f m 에 점 %d 개 (y %+.2f)' % (p[0] - c['body_front_m'], int(m.sum()), p[1])
        elif abs(w) > 1e-4:
            d = np.hypot(pts[:, 0], pts[:, 1])
            if (d < c['rotate_clear_m']).sum() >= 2:
                return '회전 반지름 %.2f m 안에 점' % c['rotate_clear_m']
        return None

    def send(self, v, w):
        """모든 바퀴 명령은 여기로: 멈춤·시간·팔 busy·장애물 검사 뒤 보낸다. DRY 면 로그만."""
        if v == 0.0 and w == 0.0:
            self.io.send(0.0, 0.0)
            return
        try:
            self.check_stop()
        except Abort:
            self.io.send(0.0, 0.0)
            raise
        ok, why = self.arm_idle()
        if not ok and self.live:
            self.io.send(0.0, 0.0)
            raise Abort('주행 안 함: ' + why)
        b = self.blocked(v, w)
        if b:
            self.io.send(0.0, 0.0)
            raise Blocked(b, v, w)
        if not self.live:
            if time.time() - self._last_dry > 1.0:
                self.log('  [DRY] cmd_vel v=%+.3f w=%+.3f (안 보냄)' % (v, w))
                self._last_dry = time.time()
            return
        self.io.send(v, w)

    def halt(self):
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
        p = tuple(self.learned.get(b) or self.poses[b])
        it = item_of(name)
        g = (self.c.get('edge_geom') or {}).get(b)
        if it and g:
            s = -1.0 if g.get('side', 'right') == 'right' else 1.0
            p = compose(p, (along_of(self.c['items'][it]['uv'], s) - along_of(self.c['items']['plate']['uv'], s), 0.0, 0.0))
        if name.endswith('#pre'):
            p = compose(p, (-self.approach(b), 0.0, 0.0))
        return p

    def approach(self, b):
        return float((self.c.get('approach') or {}).get(b, 0.75))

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
                self.log('막힘: %s -> 정지' % e)
                if not said:
                    self.say('blocked')
                    said = True
                t0 = time.time()
                while time.time() - t0 < float(self.c['blocked_wait_s']):
                    self.check_stop()
                    time.sleep(0.2)
                    if not self.blocked(e.v, e.w):     # 같은 동작(직진/회전)으로 다시 검사
                        break
                else:
                    raise Abort('막힘이 %.0f s 동안 안 풀림: %s' % (self.c['blocked_wait_s'], e))
                self.log('비었음 -> 계속')

    def _lims(self, near_to):
        if near_to is not None:
            p = self.pose()
            if math.hypot(p[0] - near_to[0], p[1] - near_to[1]) < self.c['near_m']:
                return self.c['near_linear'], self.c['near_angular']
        return self.c['max_linear'], self.c['max_angular']

    def rotate_to(self, yaw, near_to=None):
        c = self.c
        t0, ok = time.time(), 0
        while True:
            e = la.wrap(yaw - self.pose()[2])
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
            if time.time() - t0 > c['step_time_s']:
                raise Abort('회전 시간 초과')
            time.sleep(0.05)

    def straight_to(self, xy, yaw_hold, near_to=None, reverse=False):
        c = self.c
        t0, ok = time.time(), 0
        while True:
            p = self.pose()
            dx, dy = xy[0] - p[0], xy[1] - p[1]
            along = math.cos(yaw_hold) * dx + math.sin(yaw_hold) * dy
            if abs(along) < c['pos_tol_m']:
                ok += 1
                self.send(0.0, 0.0)
                if ok >= 3 or not self.live:
                    return
            else:
                ok = 0
                vmax, wmax = self._lims(near_to)
                if reverse:
                    vmax = min(vmax, c['near_linear'])
                v = max(-vmax, min(vmax, c['k_lin'] * along))
                if abs(v) < 0.01:
                    v = 0.01 if v > 0 else -0.01
                w = max(-wmax, min(wmax, c['k_head'] * la.wrap(yaw_hold - p[2])))
                self.send(v, w)
                if not self.live:
                    self.log('  [DRY] 직진 %+.2f m 예정 (최대 %.2f m/s)' % (along, vmax))
                    return
            if time.time() - t0 > c['step_time_s']:
                raise Abort('직진 시간 초과')
            time.sleep(0.05)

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

    def check_carry_occlusion(self, base):
        """운반 자세에서 쥔 물체가 라이다 평면을 가리는지: 집기 전·후 같은 자리 스캔을 비교해 가까워진 빔 = 가림.
        깊이 카메라 시야(±depth_fov_deg) 안이면 그 각도를 빼고 깊이로 대신 보고, 진행 방향 쪽(±carry_block_deg)인데 깊이 밖이면 주행 안 함."""
        now = self.io.scan_raw()
        if base is None or now is None or len(base[1]) != len(now[1]):
            self.log('!! 운반 자세 가림 검사: 스캔 비교 못 함 -> 주행 안 함')
            return False
        ang, r0 = base
        r1 = now[1]
        occ = np.isfinite(r1) & (r1 < float(self.c['carry_occ_m'])) & (~np.isfinite(r0) | (r0 - r1 > 0.1))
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
        g = (self.c.get('edge_geom') or {}).get(b) or {}
        L = self.feed.edge_len.get(b) or float(g.get('length_m', 0.63))
        return {'phi': float(np.median([e['phi'] for e in es])), 'd': float(np.median([e['d'] for e in es])),
                'mid': np.median([edge_mid(e, L) for e in es], axis=0), 'front': np.median([e['front'] for e in es], axis=0),
                'n': len(es), 'L': L, 'back_cut': bool(np.mean([bool(e.get('back_cut')) for e in es]) > 0.5)}

    def place_plan(self, name, obj):
        """주차한 뒤 라이다 직선(여러 장 가운데값)으로 물건 놓을 점을 계산하고 팔이 닿는지 본다.
        반환 {'ok', 'x', 'y', 'dx'(앞뒤로 옮겨야 할 양), 'why', ...}. 놓을 점 = 면 가운데 + 자리 배치 (u, v)."""
        b = base_name(name)
        g = (self.c.get('edge_geom') or {}).get(b)
        lay = self.c['layout']
        E = self.edge_now(name)
        if not g or E is None:
            return {'ok': False, 'why': '직선(식탁 옆면)이 안 보임', 'dx': 0.0}
        s = -1.0 if E['d'] < 0 else 1.0
        p = layout_points(E['mid'], E['phi'], s, {obj: self.c['items'][obj]})[obj]
        gap = abs(E['d']) - 0.11
        dx = float(p[0]) - float(lay['arm_x'])
        reach = abs(float(p[1]))
        out = {'obj': obj, 'x': round(float(p[0]), 4), 'y': round(float(p[1]), 4), 'gap': round(gap, 4), 'phi_deg': round(math.degrees(E['phi']), 2),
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
        for n in (self.c['holder'], self.c['table']):
            if n in self.poses and self.far_locate(n):
                return True
        return False

    def go_station(self, name, tries=None):
        """자리로 가서 주차. 실패하면 빠졌다가 다시 들어가기를 retries 번 (판 옆에서 옆으로 옮기지 않는다)."""
        n = 1 + int(self.c.get('retries', 1)) if tries is None else tries
        for k in range(n):
            if k:
                self.log('== %s 다시 주차 (%d/%d): 빠졌다가 같은 줄로 다시 들어감' % (name, k + 1, n))
                self.back_out(name)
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
            return
        self.depart(name)
        w = self.wall_of(b)
        if w is None:
            return
        s = w[0]
        sp = self.station_pose(name)
        out = compose(sp, (0.0, -s * float(self.c.get('retry_out_m', 0.35)), 0.0))
        self.log('  바깥 경유점 (자리 옆 %.2f m 바깥)' % self.c.get('retry_out_m', 0.35))
        self.drive_to(out, final_yaw=False)

    def park(self, name):
        """두 단계 주차 (판 옆에서는 곧게만 움직인다):
        1) 자리 뒤 approach m 의 같은 줄(name#pre)로 가서 그 자리 모양(다리 또는 옆면 직선)으로 줄을 맞춘다 (비스듬히 옮기기는 여기서만, 판 앞).
        2) 그 줄을 따라 곧게 들어간다 (in: 좌우는 고치지 않고 앞뒤·방향만). 3) 좌우가 side_ok 넘게 틀리면 실패 -> 빠졌다가 다시."""
        b = base_name(name)
        sp = self.station_pose(name)
        pre_name = name + '#pre'
        pre = self.station_pose(pre_name)
        t = time.time()
        g = (self.c.get('edge_geom') or {}).get(b)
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
        self.drive_to(compose(pre, (0.0, -s * float(self.c.get('lane_out_m', 0.05)), 0.0)), near_to=sp)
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
        self.at_board = True
        try:
            r = self.align(name, 'in', lim)
        finally:
            self.side_wall = None
        if r.get('dry'):
            self.results.append({'stage': 'park_' + name, 'ok': None, 'dry': True})
            return True
        e = r.get('errors') or {}
        side_ok, yaw_ok, fwd_ok = (float(self.c['park_ok'][k]) for k in ('side_m', 'yaw_deg', 'fwd_m'))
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
                old = tuple(self.learned.get(b) or self.poses[b])
                diff = compose(inv(old), seat)
                self.learned[b] = seat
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
        res = {'stage': 'park_' + name, 'ok': False, 'why': why, 's': round(time.time() - t, 1)}
        self.results.append(res)
        self.event('park', **res)
        return False

    def note_exit(self, name):
        """판 옆에서 빠져 제자리 회전해도 되는 앞으로 거리 = 판 앞 끝 + 회전 여유. 직선 자리는 옆면 앞 끝, 다리 자리는 앞 다리 + 판 돌출."""
        b = base_name(name)
        rc = max(float(self.c['rotate_body_r']), float(self.c['rotate_clear_m'])) + float(self.c['exit_margin_m'])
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
        d = (self.c.get('depart_at') or {}).get(b) or self.c.get('depart') or {}
        m = max(float(d.get('m', 0.55)), self.exit_need.get(b, 0.0))
        sp = self.pose()
        self.log('== %s 에서 같은 줄로 %.2f m 앞으로 (판 옆을 벗어난 뒤 회전)' % (name, m))
        self.side_wall = self.wall_of(b)
        try:
            self._guarded(self.straight_to, compose(sp, (m, 0.0, 0.0))[:2], sp[2], sp)
        finally:
            self.side_wall = None

    def wall_of(self, b):
        """판 옆면 (쪽, 거리): 식탁은 설정 간격, 식기함은 다리 기록 (가장 가까운 다리 - 판 돌출)."""
        g = (self.c.get('edge_geom') or {}).get(b)
        if g:
            return (-1.0 if g.get('side', 'right') == 'right' else 1.0, 0.11 + float(g['gap_m']))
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
        self.log('== 팔 %s: %s' % (stage, json.dumps(req, ensure_ascii=False)))
        if not self.live:
            self.log('  [DRY] /ts/arm/vision_req 안 보냄 (팔 상태: %s)' % ('준비됨' if ok else why))
            self.results.append({'stage': stage, 'ok': None, 'dry': True})
            return True
        if not ok:
            return self._arm_res(stage, False, '보내기 전: ' + why, t, {})
        self.io.arm_req(req)
        out = {}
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
            if time.time() - t > float(self.c['arm_timeout_s']):
                self.io.arm_stop()
                return self._arm_res(stage, False, '시간 초과 %.0f s' % self.c['arm_timeout_s'], t, out)
            time.sleep(0.2)
        files = self.io.wrist_files(rid, self.logdir)
        self.log('  손목 사진: %s' % files)
        good = bool(out.get('ok')) and (stage != 'pick' or out.get('held') is not False)
        return self._arm_res(stage, good, out.get('why') or ('held=%s' % out.get('held')), t, out)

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
            for it in items:
                mid_x = float(lay['arm_x']) - along_of(self.c['items'][it]['uv'], s)
                ent = {'kind': 'lidar_edge_calc', 'edge': edge_geom_entry(g, mid_x)}
                st['%s@%s' % (b, it)] = ent
                st['%s@%s#pre' % (b, it)] = shift_entry(ent, self.approach(b))
                self.log('직선 자리 %s@%s: 면 가운데가 LIMO 앞 %.3f m, 간격 %.2f m 에 오게' % (b, it, mid_x, g['gap_m']))
        for b in sorted({self.c['items'][it]['holder'] for it in items}):
            if (st.get(b) or {}).get('legs'):
                st[b + '#pre'] = shift_entry(st[b], self.approach(b))
        save_yaml(self.lcfg['stations_path'], full)
        return st

    def item_fail(self, it, why, rec):
        rec.update(ok=False, why=why)
        self.log('!! %s 실패: %s -> 알리고 다음 물건' % (it, why))
        self.say('fail_' + it)
        return rec

    def shift_along(self, dx):
        """면을 따라 곧게 dx (앞 +) 옮긴다 (odom 닫힌 고리, 회전 없음). 그 물건이 팔 바로 옆에 오게."""
        if abs(dx) > float(self.c['layout']['max_shift_m']):
            return False
        sp = self.pose()
        self.log('  면을 따라 %+.1f cm 옮김' % (dx * 100))
        self.side_wall = self.wall_of(base_name(self.c['table']))
        try:
            self._guarded(self.straight_to, compose(sp, (dx, 0.0, 0.0))[:2], sp[2], sp, dx < 0)
        finally:
            self.side_wall = None
        return True

    def place_item(self, tname, it):
        """놓을 점을 계산하고, 앞뒤가 어긋나면 면을 따라 옮기고, 옆으로 안 닿으면 빠졌다가 다시 주차한다. 팔 실패는 한 번 더."""
        c, ic = self.c, self.c['items'][it]
        n = 1 + int(c.get('retries', 1))
        pl = None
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
            req = {'cmd': 'place', 'object': ic['object'], 'preset': ic['preset'], 'side': c['place']['side'],
                   'x': round(pl['x'] + float(ic.get('cmd_offset', [0, 0])[0]), 4), 'y': round(pl['y'] + float(ic.get('cmd_offset', [0, 0])[1]), 4),
                   'z_top': c['place']['z_top'], 'at': ic.get('at', c['place'].get('at', 'tip'))}
            if self.arm(req, 'place_' + it):
                return True, pl
            if k + 1 < n:
                self.log('  놓기 실패 -> 한 번 더')
        return False, pl

    def do_item(self, it, steps, last):
        c, ic = self.c, self.c['items'][it]
        holder, tname = ic['holder'], '%s@%s' % (c['table'], it)
        n = 1 + int(c.get('retries', 1))
        rec = {'item': it, 'ok': False}
        t0 = time.time()
        self.log('======== %s (식기함 %s -> %s)' % (it, holder, tname))
        if 'holder' in steps:
            if not self.go_station(holder):
                return self.item_fail(it, '식기함 주차', rec)
            rec['holder_s'] = round(time.time() - t0, 1)
        if 'pick' in steps:
            base = self.io.scan_raw()
            t1 = time.time()
            ok = False
            for k in range(n):
                req = {'cmd': 'pick', 'object': ic['object'], 'preset': ic['preset'], 'tol_px': int(c['pick'].get('tol_px', 25)), 'mode': 'carry'}
                if self.arm(req, 'pick_' + it):
                    ok = True
                    break
                if k + 1 < n:
                    self.log('  집기 실패 -> 한 번 더')
            rec['pick_s'] = round(time.time() - t1, 1)
            if not ok:
                if 'holder' in steps:
                    self.depart(holder)
                return self.item_fail(it, '집기', rec)
            self.carrying = True
            if not self.check_carry_occlusion(base):
                raise Abort('운반 자세에서 쥔 %s 이(가) 진행 방향 라이다를 가림' % it)
        if 'table' in steps:
            if 'holder' in steps:
                self.depart(holder)
            t1 = time.time()
            if not self.go_station(tname):
                raise Abort('%s 를 쥔 채 식탁 주차 실패 (되놓을 곳이 없어 멈춤)' % it)
            rec['table_s'] = round(time.time() - t1, 1)
        if 'place' in steps:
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
        rec.update(ok=True, s=round(time.time() - t0, 1))
        self.log('======== %s 끝 (%.0f s)' % (it, rec['s']))
        return rec

    # ---- 전체
    def run(self, steps, start_at, items):
        c = self.c
        self.log('시작: %s, 단계 %s, 물건 %s, 출발 자리 %s, 로그 %s' % ('LIVE' if self.live else 'DRY (명령 안 보냄)', steps, items, start_at, self.logdir))
        if not self.set_anchor(start_at):
            self.log('출발 자리 %s 기록이 없거나 자세가 안 옴 -> odom 그대로 씀' % start_at)
        st = self.setup_stations(items)
        miss = [n for n in [c['table']] + [c['items'][it]['holder'] for it in items] if n not in self.poses]
        miss += ['%s (라이다 다리)' % h for h in {c['items'][it]['holder'] for it in items} if not (st.get(h) or {}).get('legs')]
        if miss:
            self.log('!! 기록 안 된 자리: %s (demo.sh pose / teach). 그 자리를 쓰는 물건은 실패로 넘어간다' % sorted(set(miss)))
        self.feed = self.io.make_feed(self.lcfg)
        self.plan_here()
        self.say('start')
        self.snap('start')
        ok = True
        recs = []
        try:
            for k, it in enumerate(items):
                try:
                    r = self.do_item(it, steps, k == len(items) - 1)
                except Abort as e:
                    if '기록 안 됨' in str(e) or '안 가르침' in str(e):
                        r = self.item_fail(it, str(e), {'item': it})
                    else:
                        raise
                recs.append(r)
            if 'home' in steps:
                last = '%s@%s' % (c['table'], items[-1]) if 'table' in steps else None
                if last and recs and recs[-1].get('ok'):
                    self.depart(last)
                t = time.time()
                for v in (c.get('via') or {}).get(c['start']) or []:
                    self.log('  경유점 %s' % v)
                    self.drive_to(self.station_pose(v), final_yaw=False)
                    self.relocalize()
                self.relocalize()
                self.drive_to(self.station_pose(c['start']))
                self.results.append({'stage': 'home', 'ok': True, 's': round(time.time() - t, 1)})
                self.snap('home')
            ok = all(r.get('ok') for r in recs)
            self.say('done' if ok else 'done_partial')
        except Abort as e:
            ok = False
            self.halt()
            if self.live:
                self.io.arm_stop()
            self.log('!! 중단: %s (바퀴 0%s)' % (e, ', /ts/arm/stop 보냄' if self.live else ''))
            self.results.append({'stage': 'abort', 'ok': False, 'why': str(e)})
            self.say('check')
        finally:
            self.halt()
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
    p = sub.add_parser('pose')
    p.add_argument('name')
    te = sub.add_parser('teach-edge', help='지금 옆의 곧은 면(식탁 옆면)을 직선 자리로 기록 (읽기만)')
    te.add_argument('name')
    te.add_argument('--side', choices=['right', 'left'], default='right')
    sub.add_parser('check')
    args = ap.parse_args()
    cfg, lcfg = load_cfgs(args)
    if args.cmd == 'run' and args.fake:
        import test_demo_fake
        io = test_demo_fake.FakeIO(cfg, lcfg)
        live = True
    else:
        live = args.cmd == 'run' and args.live
        io = RosIO(cfg, live)
    try:
        if args.cmd == 'pose':
            return cmd_pose(cfg, io, args.name)
        if args.cmd == 'teach-edge':
            return cmd_teach_edge(cfg, lcfg, io, args.name, -1.0 if args.side == 'right' else 1.0)
        if args.cmd == 'check':
            return cmd_check(cfg, lcfg, io)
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
        ok = rn.run(steps, args.start_at or cfg['start'], items)
        getattr(io, 'report', lambda rn: None)(rn)
        return 0 if ok else 1
    finally:
        io.close()


if __name__ == '__main__':
    sys.exit(main())
