#!/usr/bin/env python3
"""LIMO 가 자기 센서(odom·EKF·라이다·IMU)로 실행기(demo_runner)가 지금 '가정'하는 값을 스스로 잰다.

  잴 것
    stop      정지 지연·제동 거리: 0.12/0.2/0.3/0.4 m/s (가속 한계 0.5, 0.2 m/s^2) 로 달리다 0 명령 -> 멈출 때까지 시간·거리.
              EKF·바퀴 odom 과 '앞 벽/상자까지 라이다 거리'(실제 기준) 를 같이 본다.
              실행기 정지 모델 latency_s v + v^2/(2 brake_mps2) 의 두 값을 직접 맞춘다 (stop.latency_s, stop.brake_mps2).
    speed     명령 속도 대비 실제 속도, 움직이기 시작하는 가장 느린 직진·회전 속도.
    straight  직진 거리 오차: odom 으로 0.8 m -> 전후 라이다 스캔 맞추기(ICP) + 앞 벽 거리 변화와 비교 -> 배율 오차 %.
    rotate    회전 오차: odom 으로 ±90/180/360° -> 전후 스캔 ICP (와 IMU 적분) 와 비교 -> 배율 오차 %.
    all       stop + speed + straight + rotate
    reach-log 팔 닿기(reach_depth_m / reach_along_m) 자료 모으기: 바퀴·팔 명령을 보내지 않는다 (읽기만).
              평소처럼 demo_runner 를 돌리는 동안 /ts/arm/objects 의 reach{ok, along_x_m} 와 물체 위치를
              식기함 판(라이다 크기 찾기 geom_detect, 실행기 /ts/demo/scene) 가장자리 기준으로 기록한다.
    selftest  ROS 없이 계산(ICP·정지 맞추기·안전 검사) 시험 + 가짜 로봇으로 전체 흐름 시험.

  python3 limo_self_measure.py all --dry-run                       # 계획만 (ROS 없이)
  python3 limo_self_measure.py stop --i-am-next-to-robot           # 실제 측정 (리드가 LIMO 옆에 있을 때만)
  python3 limo_self_measure.py all --fake                          # 가짜 로봇 (ROS 없이, 시험용)
  python3 limo_self_measure.py rotate --i-am-next-to-robot --domain-id 77 --use-sim-time   # 시뮬 (따로 떨어진 도메인)
  python3 limo_self_measure.py reach-log                           # 읽기만, Ctrl-C 로 끝내면 요약

안전 (반드시):
  - 시간으로 달리지 않는다. 모든 이동은 odom 거리·각도로 끝나고, 시간 제한은 '안 움직임/고장' 일 때 멈추는 용도만.
  - 매 주기(20 Hz) 라이다 검사: 직진은 진행 방향 몸 폭 통로에 clear_m(0.35 m) + 지금 속도의 예상 정지 거리 안에 점이 있으면 즉시 정지,
    회전은 몸 회전 반지름(0.195 m) + 여유 = rot_clear_m(0.25 m) 안에 점이 있으면 시작 안 함/즉시 정지. 출발 전에도 같은 검사.
  - 시도 하나 이동 최대 1.0 m (넘으면 즉시 정지). 후진하지 않는다 (뒤 라이다 없음): 되돌아올 때는 180° 돌아 앞으로.
  - odom·라이다가 0.3 / 0.5 s 넘게 안 오면 정지. --i-am-next-to-robot 없으면 바퀴 명령을 아예 만들지 않는다.
  - Ctrl-C·예외·SIGTERM 이면 0 cmd_vel 을 여러 번 보낸다. 다른 터미널에서 demo.sh stop 도 된다.
  - 결과는 파일과 화면에만. demo_runner.yaml 은 고치지 않는다 (제안 값만 출력).
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CFG = os.path.join(HERE, '..', 'config', 'demo_runner.yaml')


class Abort(Exception):
    pass


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def pyf(o):
    """numpy -> 파이썬 기본형 (yaml/json 저장용)."""
    if isinstance(o, dict):
        return {str(k): pyf(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [pyf(v) for v in o]
    if isinstance(o, (np.floating, float)):
        f = float(o)
        return None if not math.isfinite(f) else round(f, 5)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.ndarray):
        return pyf(o.tolist())
    return o


# ================================================================ 계산 (ROS 없음)
def scan_points(a0, inc, ranges, lidar_x, rmin=0.05, rmax=8.0):
    """LaserScan -> base_link 점 (N,2). 0·inf·nan(못 잰 빔)은 버린다 (실물 /scan 은 못 잰 빔을 0 으로 준다)."""
    r = np.asarray(ranges, float)
    a = a0 + inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return np.stack([lidar_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def median_scan(scans):
    """같은 자리에서 받은 여러 장 -> 빔마다 가운데값 (잡음 줄이기). 못 잰 빔은 nan 으로 두고 가운데값에서 뺀다."""
    a0, inc = scans[0][0], scans[0][1]
    n = min(len(s[2]) for s in scans)
    R = np.array([np.asarray(s[2][:n], float) for s in scans])
    R[~np.isfinite(R) | (R <= 0.05)] = np.nan
    with np.errstate(all='ignore'):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            med = np.nanmedian(R, axis=0)
    return a0, inc, np.where(np.isfinite(med), med, np.inf)


def front_clearance(P, body_front, half_w):
    """진행 방향(앞) 몸 폭 통로 안 가장 가까운 점까지 거리 (앞면 기준, m). 없으면 inf."""
    if len(P) == 0:
        return math.inf
    m = (P[:, 0] > body_front - 0.02) & (np.abs(P[:, 1]) < half_w)
    return float(np.min(P[m, 0]) - body_front) if m.any() else math.inf


def rotate_clearance(P):
    """base_link 가운데에서 가장 가까운 점 거리 (회전 쓸림 검사)."""
    return float(np.min(np.hypot(P[:, 0], P[:, 1]))) if len(P) else math.inf


def front_range(a0, inc, ranges, lidar_x, half_deg=2.5):
    """바로 앞 빔들(±half_deg)의 앞 방향 거리 가운데값 (base_link x, m). 정지 거리의 실제 기준 (앞 벽/상자)."""
    r = np.asarray(ranges, float)
    a = a0 + inc * np.arange(len(r))
    aw = np.vectorize(wrap)(a) if len(a) else a
    m = (np.abs(aw) < math.radians(half_deg)) & np.isfinite(r) & (r > 0.05)
    if m.sum() < 2:
        return math.nan
    return float(lidar_x + np.median(r[m] * np.cos(aw[m])))


def voxel(P, size=0.02):
    if len(P) == 0:
        return P
    k = np.floor(P / size).astype(np.int64)
    _, idx = np.unique(k[:, 0] * 1000003 + k[:, 1], return_index=True)
    return P[np.sort(idx)]


def _nn(A, B, chunk=512):
    """A 의 각 점에서 B 의 가장 가까운 점 (인덱스, 거리). scipy 없이 (ts_apps 이미지에 없음)."""
    idx = np.empty(len(A), int)
    dist = np.empty(len(A))
    for i in range(0, len(A), chunk):
        d = ((A[i:i + chunk, None, :] - B[None, :, :]) ** 2).sum(-1)
        j = np.argmin(d, axis=1)
        idx[i:i + chunk] = j
        dist[i:i + chunk] = np.sqrt(d[np.arange(len(j)), j])
    return idx, dist


def normals(Q, k=6):
    """점마다 이웃 k 개 주성분으로 법선 (점-면 ICP 용)."""
    N = np.zeros_like(Q)
    good = np.zeros(len(Q), bool)
    for i in range(0, len(Q), 512):
        d = ((Q[i:i + 512, None, :] - Q[None, :, :]) ** 2).sum(-1)
        nb = np.argsort(d, axis=1)[:, :k]
        for j, row in enumerate(nb):
            X = Q[row] - Q[row].mean(0)
            w, V = np.linalg.eigh(X.T @ X)
            N[i + j] = V[:, 0]
            good[i + j] = np.sqrt(d[j, row[-1]]) < 0.15 and w[1] > 4 * max(w[0], 1e-12)   # 이웃이 가깝고 줄 모양
    return N, good


def icp2d(src, dst, init=(0.0, 0.0, 0.0), iters=60, d0=0.30, dmin=0.04, trim=0.85, voxel_m=0.02, max_pts=900):
    """2D 점-면 ICP. src(나중 스캔, 나중 몸 틀) 를 dst(먼저 스캔, 먼저 몸 틀) 에 맞추는 T = 먼저 몸 틀에서 본 나중 자세.
    init = odom 상대 자세 (보통 몇 도·몇 cm 안). 돌려줌: {x, y, yaw, rms, inliers, frac, cond}.
    cond = 법선 방향 정보량의 최소/최대 고유값 비 (작으면 한 방향 정보가 모자람: 긴 복도 등 -> 결과 믿지 말 것)."""
    S, D = voxel(np.asarray(src, float), voxel_m), voxel(np.asarray(dst, float), voxel_m)
    rng = np.random.default_rng(0)
    if len(S) > max_pts:
        S = S[rng.choice(len(S), max_pts, replace=False)]
    if len(D) > 2 * max_pts:
        D = D[rng.choice(len(D), 2 * max_pts, replace=False)]
    if len(S) < 20 or len(D) < 20:
        return None
    Nd, good = normals(D)
    x, y, th = map(float, init)
    dmax = d0
    H = np.eye(3)
    rms, nin = math.inf, 0
    for it in range(iters):
        c, s = math.cos(th), math.sin(th)
        P = S @ np.array([[c, s], [-s, c]]) + np.array([x, y])
        j, d = _nn(P, D)
        m = (d < dmax) & good[j]
        if m.sum() < 15:
            return None
        if trim < 1.0:
            cut = np.quantile(d[m], trim)
            m &= d <= cut
        p, q, n = P[m], D[j[m]], Nd[j[m]]
        r = ((p - q) * n).sum(1)
        J = np.stack([n[:, 0], n[:, 1], n[:, 1] * p[:, 0] - n[:, 0] * p[:, 1]], axis=1)   # d/d(x, y, th) (작은 각 회전은 몸 틀 원점 기준)
        H = J.T @ J
        g = J.T @ r
        try:
            dx = -np.linalg.solve(H + 1e-9 * np.eye(3), g)
        except np.linalg.LinAlgError:
            return None
        # 회전은 원점(=먼저 몸 틀) 기준이므로 평행이동에도 반영
        cth, sth = math.cos(dx[2]), math.sin(dx[2])
        x, y = cth * x - sth * y + dx[0], sth * x + cth * y + dx[1]
        th = wrap(th + dx[2])
        rms, nin = float(np.sqrt(np.mean(r ** 2))), int(m.sum())
        dmax = max(dmin, dmax * 0.8)
        if np.abs(dx[:2]).max() < 1e-5 and abs(dx[2]) < 1e-6 and dmax <= dmin:
            break
    Ht = H[:2, :2]
    ev = np.linalg.eigvalsh(Ht)
    return {'x': x, 'y': y, 'yaw': th, 'rms': rms, 'inliers': nin, 'frac': nin / len(S), 'cond': float(ev[0] / max(ev[1], 1e-12))}


def local_speed(t, s, win=0.2):
    """위치 시계열 -> 각 시각 속도 (앞뒤 win 창 직선 맞추기). 잡음에 강하게."""
    t, s = np.asarray(t, float), np.asarray(s, float)
    v = np.full(len(t), np.nan)
    for i in range(len(t)):
        m = np.abs(t - t[i]) <= win / 2
        if m.sum() >= 3 and np.ptp(t[m]) > 1e-3:
            v[i] = np.polyfit(t[m], s[m], 1)[0]
    return v


def stop_model(tau, s0, v0, L, b):
    """정지 모델: 0 명령 뒤 L 초는 그대로, 그 뒤 일정 감속 b 로 멈춤 (실행기 stop 모델과 같은 꼴)."""
    tau = np.asarray(tau, float)
    tb = v0 / b
    out = s0 + v0 * tau
    m2 = (tau >= L) & (tau < L + tb)
    out = np.where(m2, s0 + v0 * tau - 0.5 * b * (tau - L) ** 2, out)
    out = np.where(tau >= L + tb, s0 + v0 * L + v0 * v0 / (2 * b), out)
    return out


def fit_stop(t, s, t_cmd, v_thr=0.01, pre=0.6, settle_win=0.3):
    """정지 시험 한 번 분석. t: 받은 시각, s: 진행 방향 위치 (m), t_cmd: 0 명령 첫 시각.
    돌려줌: v0 (정지 직전 속도), latency_s·brake_mps2 (모델 맞춤), t_stop (속도 < v_thr 이 될 때까지), d_stop (0 명령 뒤 간 거리), rms."""
    t, s = np.asarray(t, float), np.asarray(s, float)
    tau = t - t_cmd
    pm = (tau >= -pre) & (tau <= 0)
    if pm.sum() < 3:
        return None
    v0, s0 = np.polyfit(tau[pm], s[pm], 1)
    if v0 < 0.02:
        return None
    post = tau >= 0
    if post.sum() < 4:
        return None
    end = tau >= tau.max() - settle_win
    s_end = float(np.median(s[end]))
    d_stop = s_end - s0
    # 멈춘 시각: 이 뒤로 위치가 끝값 띠(3 mm 또는 끝 잡음 3 sigma) 안에 머무는 첫 시각 (속도 미분보다 잡음에 강함)
    noise = max(float(np.std(s[pm] - (s0 + v0 * tau[pm]))), float(np.std(s[end])) if end.sum() > 3 else 0.0)
    band = max(0.003, 3.0 * noise)
    sm = s.copy()
    if len(s) >= 3:                                   # 이웃 3 개 가운데값 (튀는 점 하나로 늦게 잡지 않게)
        sm[1:-1] = np.median(np.stack([s[:-2], s[1:-1], s[2:]]), axis=0)
    out_band = np.where(post & (np.abs(sm - s_end) > band))[0]
    t_stop = 0.0 if len(out_band) == 0 else (float(tau[out_band[-1] + 1]) if out_band[-1] + 1 < len(tau) else math.nan)
    # 모델 맞추기 (격자 -> 세밀): s0, v0 는 정지 전 직선으로 고정
    fm = tau >= -pre
    tt, ss = tau[fm], s[fm]
    Ls = np.arange(0.0, 1.0001, 0.005)
    bs = np.exp(np.linspace(math.log(0.05), math.log(15.0), 160))
    best = (math.inf, 0.0, 1.0)
    for L in Ls:
        M = stop_model(tt[None, :], s0, v0, L, bs[:, None])
        e = ((M - ss[None, :]) ** 2).mean(1)
        k = int(np.argmin(e))
        if e[k] < best[0]:
            best = (float(e[k]), float(L), float(bs[k]))
    _, L, b = best
    for _ in range(3):  # 근처 세밀하게
        Ls2 = np.linspace(max(0, L - 0.01), L + 0.01, 41)
        bs2 = np.linspace(b * 0.9, b * 1.1, 41)
        for L2 in Ls2:
            M = stop_model(tt[None, :], s0, v0, L2, bs2[:, None])
            e = ((M - ss[None, :]) ** 2).mean(1)
            k = int(np.argmin(e))
            if e[k] < best[0]:
                best = (float(e[k]), float(L2), float(bs2[k]))
        _, L, b = best
    return {'v0': float(v0), 'latency_s': L, 'brake_mps2': b, 't_stop': t_stop, 'd_stop': float(d_stop),
            'd_model': float(v0 * L + v0 * v0 / (2 * b)), 'rms_m': math.sqrt(best[0]), 'n': int(fm.sum())}


def ramp_accel(t, s, v_target):
    """출발 가속 구간에서 실제 가속도 (속도 20~80 % 사이 직선 기울기)."""
    v = local_speed(t, s, 0.2)
    t = np.asarray(t, float)
    m = (v > 0.2 * v_target) & (v < 0.8 * v_target)
    if m.sum() < 3:
        return math.nan
    idx = np.where(m)[0]
    brk = np.where(np.diff(idx) > 1)[0]
    seg = idx[:brk[0] + 1] if len(brk) else idx        # 처음 이어진 구간만
    if len(seg) < 3:
        return math.nan
    return float(np.polyfit(t[seg], v[seg], 1)[0])


# ================================================================ 설정·계획
def load_runner_cfg(path):
    try:
        import yaml
        with open(os.path.expanduser(path)) as f:
            return yaml.safe_load(f) or {}
    except Exception as e:  # noqa
        print('  (demo_runner.yaml 못 읽음: %s -> 기본값)' % e)
        return {}


def make_params(args):
    rc = load_runner_cfg(args.config)
    sp, st, ps = rc.get('speed') or {}, rc.get('stop') or {}, rc.get('park_speed') or {}
    P = {
        'pose_topic': args.pose_topic or rc.get('pose_topic', '/odometry/filtered'),
        'raw_odom_topic': args.raw_odom_topic,
        'cmd_vel_topic': args.cmd_vel_topic or rc.get('cmd_vel_topic', '/cmd_vel'),
        'scan_topic': args.scan_topic,
        'imu_topic': args.imu_topic,
        'lidar_x': args.lidar_x,
        'body_front': float(rc.get('body_front_m', 0.161)),
        'half_w': float(args.half_w),
        'rotate_body_r': float(rc.get('rotate_body_r', 0.195)),
        'clear_m': float(args.clear_m),
        'rot_clear_m': float(args.rot_clear_m),
        'max_travel': float(args.max_travel),
        'rate': 20.0,
        'guess_latency': max(0.3, float(st.get('latency_s', 0.2))),     # 안전 검사용 정지 거리 추정 (보수적)
        'guess_brake': min(0.3, float(st.get('brake_mps2', 0.6))),
        'runner': {'stop.latency_s': st.get('latency_s'), 'stop.brake_mps2': st.get('brake_mps2'),
                   'speed.accel_mps2': sp.get('accel_mps2'), 'speed.carry_accel_mps2': sp.get('carry_accel_mps2'),
                   'speed.carry_decel_mps2': sp.get('carry_decel_mps2'),
                   'speed.fast_linear': sp.get('fast_linear'), 'max_linear': rc.get('max_linear'),
                   'park_speed.final_linear': ps.get('final_linear'), 'park_speed.entry_linear': ps.get('entry_linear'),
                   'min_angular': rc.get('min_angular'), 'max_angular': rc.get('max_angular'),
                   'exit_margin_m': rc.get('exit_margin_m'), 'stop_margin_m': rc.get('stop_margin_m')},
    }
    return P


def build_plan(mode, args):
    speeds = [float(v) for v in args.speeds.split(',')]
    accels = [float(a) for a in args.accels.split(',')]
    plan = []
    if mode in ('stop', 'all'):
        for _ in range(args.repeat):
            for a in accels:
                for v in speeds:
                    plan.append({'kind': 'stop', 'v': v, 'accel': a})
    if mode in ('speed', 'all'):
        plan.append({'kind': 'min_linear', 'v_from': 0.02, 'v_to': 0.15, 'step': 0.01})
        plan.append({'kind': 'min_angular', 'w_from': 0.04, 'w_to': 0.40, 'step': 0.02})
        for v in [float(x) for x in args.cruise_speeds.split(',') if x]:
            plan.append({'kind': 'stop', 'v': v, 'accel': 0.5, 'tag': 'cruise'})
    if mode in ('straight', 'all'):
        for _ in range(args.repeat):
            plan.append({'kind': 'straight', 'd': args.straight_m, 'v': 0.15})
    if mode in ('rotate', 'all'):
        for _ in range(args.repeat):
            for deg in (90, -90, 180, -180, 360, -360):
                plan.append({'kind': 'rotate', 'deg': deg, 'w': args.rot_w})
    if mode in ('arc', 'all'):
        # 12/11: 도킹 곡선 접근에 필요한 '곡선 따라가기' (스키드: 회전 명령의 일부만 실제로 돔). 11/26 측정은 한 점 (v ?, w 0.27 -> 0.066)
        for _ in range(args.repeat):
            for v in [float(x) for x in args.arc_speeds.split(',') if x]:
                for w in [float(x) for x in args.arc_rates.split(',') if x]:
                    for sg in (1, -1):
                        plan.append({'kind': 'arc', 'v': v, 'w': sg * w, 'd': args.arc_m})
    return plan


def stop_at_for(v, a, P):
    """정지 시험: 0 명령을 보낼 odom 거리. 가속 + 최소 0.12 m 순항 + 예상 정지 거리 <= max_travel."""
    d_acc = v * v / (2 * a)
    d_brk = P['guess_latency'] * v + v * v / (2 * P['guess_brake'])
    return min(P['max_travel'] - d_brk - 0.05, d_acc + 0.35), d_acc, d_brk


def describe_plan(plan, P):
    out = []
    for i, t in enumerate(plan):
        if t['kind'] == 'stop':
            at, d_acc, d_brk = stop_at_for(t['v'], t['accel'], P)
            ok = at - d_acc >= 0.10
            out.append('%2d. 정지%s  %.2f m/s, 가속 %.1f m/s^2: 가속 %.2f m + 순항 %.2f m 뒤 0 명령 (예상 정지 %.2f m, 합 %.2f <= %.1f m)%s' % (
                i + 1, '(순항)' if t.get('tag') else '', t['v'], t['accel'], d_acc, max(0, at - d_acc), d_brk, at + d_brk, P['max_travel'],
                '' if ok else '  !! 순항 거리 모자람 -> 건너뜀'))
        elif t['kind'] == 'min_linear':
            out.append('%2d. 가장 느린 직진: %.2f -> %.2f m/s, %.2f 씩, 단계마다 odom 1.5 cm 움직이면 끝 (단계당 2 s 안 움직이면 다음), 합 0.3 m 까지' % (
                i + 1, t['v_from'], t['v_to'], t['step']))
        elif t['kind'] == 'min_angular':
            out.append('%2d. 가장 느린 회전: %.2f -> %.2f rad/s, %.2f 씩, 단계마다 odom 2° 돌면 끝' % (i + 1, t['w_from'], t['w_to'], t['step']))
        elif t['kind'] == 'straight':
            out.append('%2d. 직진 %.2f m (%.2f m/s, odom 닫힌 고리) -> 전후 스캔 ICP·앞 벽 거리로 거리 오차' % (i + 1, t['d'], t['v']))
        elif t['kind'] == 'rotate':
            out.append('%2d. 회전 %+d° (%.2f rad/s, EKF 각도 닫힌 고리) -> 전후 스캔 ICP·IMU 로 각도 오차' % (i + 1, t['deg'], t['w']))
        elif t['kind'] == 'arc':
            out.append('%2d. 곡선 v %.2f m/s, w %+.2f rad/s, odom %.2f m -> 실제 회전 속도 / 명령 (EKF·IMU), 실제 직진 속도' % (
                i + 1, t['v'], t['w'], t['d']))
    return out


# ================================================================ 입출력: ROS
class RosIO:
    def __init__(self, P, live, use_sim_time=False, cmd_type='auto'):
        self.cmd_type = cmd_type
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, Imu
        from std_msgs.msg import String
        self.rclpy, self.P, self.live = rclpy, P, live
        rclpy.init()
        self.node = rclpy.create_node('ts_self_measure', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, bool(use_sim_time))])
        self.sim = use_sim_time
        self.lock = threading.Lock()
        self.h = {k: deque(maxlen=20000) for k in ('pose', 'raw', 'scan', 'imu', 'cmd')}
        self.last = {}
        n = self.node
        n.create_subscription(Odometry, P['pose_topic'], lambda m: self._odom('pose', m), 50)
        if P['raw_odom_topic'] and P['raw_odom_topic'] != P['pose_topic']:
            n.create_subscription(Odometry, P['raw_odom_topic'], lambda m: self._odom('raw', m), 50)
        n.create_subscription(LaserScan, P['scan_topic'], self._scan, qos_profile_sensor_data)
        self.Imu = Imu
        self.imu_topic = None
        self.objects, self.arm_status, self.scene = deque(maxlen=5000), deque(maxlen=2000), None
        n.create_subscription(String, '/ts/arm/objects', lambda m: self._js(self.objects, m), 10)
        n.create_subscription(String, '/ts/arm/status', lambda m: self._js(self.arm_status, m), 10)
        n.create_subscription(String, '/ts/demo/scene', self._scene, 10)
        self.closing = False
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(n)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        self._setup_imu(P['imu_topic'])
        self.pub, self.stamped = None, False
        if live:
            self._setup_cmd(P['cmd_vel_topic'])

    def _spin(self):
        while self.rclpy.ok() and not self.closing:
            try:
                self.ex.spin_once(timeout_sec=0.05)
            except Exception:  # noqa  (끝낼 때)
                break

    def now(self):
        if self.sim:
            return self.node.get_clock().now().nanoseconds * 1e-9
        return time.time()

    def sleep(self, dt):
        if not self.sim:
            time.sleep(dt)
            return
        t_end = self.now() + dt
        t_wall = time.time() + max(5.0, 20 * dt)
        while self.now() < t_end and time.time() < t_wall:
            time.sleep(0.005)

    def _odom(self, k, m):
        p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        d = (self.now(), float(p.x), float(p.y), yaw, float(tw.linear.x), float(tw.angular.z))
        with self.lock:
            self.h[k].append(d)
            self.last[k] = d

    def _scan(self, m):
        d = (self.now(), float(m.angle_min), float(m.angle_increment), np.asarray(m.ranges, np.float32))
        with self.lock:
            self.h['scan'].append(d)
            self.last['scan'] = d

    def _imu(self, m):
        d = (self.now(), float(m.angular_velocity.z))
        with self.lock:
            self.h['imu'].append(d)
            self.last['imu'] = d

    def _js(self, q, m):
        try:
            q.append((self.now(), json.loads(m.data)))
        except ValueError:
            pass

    def _scene(self, m):
        try:
            self.scene = (self.now(), json.loads(m.data))
        except ValueError:
            pass

    def _setup_imu(self, topic):
        if topic in ('none', ''):
            return
        if topic is None:          # 자동: sensor_msgs/msg/Imu 토픽 찾기
            t0 = time.time()
            while time.time() - t0 < 5.0 and topic is None:
                for name, types in self.node.get_topic_names_and_types():
                    if 'sensor_msgs/msg/Imu' in types:
                        topic = name
                        break
                time.sleep(0.2)
        if topic:
            self.imu_topic = topic
            from rclpy.qos import qos_profile_sensor_data
            self.node.create_subscription(self.Imu, topic, self._imu, qos_profile_sensor_data)

    def _setup_cmd(self, topic):
        """cmd_vel 받는 쪽 형식 (Twist / TwistStamped) 을 보고 맞춘다 (turtlebot3 Jazzy 는 TwistStamped)."""
        from geometry_msgs.msg import Twist, TwistStamped
        types = set()
        t0 = time.time()
        while time.time() - t0 < 6.0 and not types:          # 발견(discovery)에 몇 초 걸린다
            types = {i.topic_type for i in self.node.get_subscriptions_info_by_topic(topic)}
            time.sleep(0.2)
        if self.cmd_type == 'auto':
            if not types:
                raise Abort('%s 를 받는 노드가 없음 (바퀴 드라이버·ROS_DOMAIN_ID 확인, 또는 --cmd-type)' % topic)
            self.stamped = 'geometry_msgs/msg/TwistStamped' in types and 'geometry_msgs/msg/Twist' not in types
        else:
            self.stamped = self.cmd_type == 'stamped'
        self.Twist, self.TwistStamped = Twist, TwistStamped
        self.pub = self.node.create_publisher(TwistStamped if self.stamped else Twist, topic, 10)
        self.cmd_types = sorted(types)
        t0 = time.time()
        while self.pub.get_subscription_count() == 0 and time.time() - t0 < 5.0:   # 형식이 맞아 실제로 이어졌는지
            time.sleep(0.1)
        if self.pub.get_subscription_count() == 0:
            raise Abort('%s (%s) 에 이어진 받는 쪽이 없음 (형식 %s)' % (topic, 'TwistStamped' if self.stamped else 'Twist', self.cmd_types))

    def send(self, v, w):
        if self.pub is None:
            return
        if self.stamped:
            m = self.TwistStamped()
            m.header.stamp = self.node.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        else:
            m = self.Twist()
            m.linear.x, m.angular.z = float(v), float(w)
        self.pub.publish(m)
        with self.lock:
            self.h['cmd'].append((self.now(), float(v), float(w)))

    def get(self, k):
        with self.lock:
            return self.last.get(k)

    def since(self, k, t0, t1=None):
        with self.lock:
            return [d for d in self.h[k] if d[0] >= t0 and (t1 is None or d[0] <= t1)]

    def close(self):
        self.closing = True
        self.th.join(timeout=1.0)
        try:
            self.ex.shutdown()
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:  # noqa
            pass


# ================================================================ 입출력: 가짜 로봇 (ROS 없이 시험)
class FakeIO:
    """방(4.5 x 3 m) + 상자 몇 개, 차동 로봇. 알려진 '참값' 으로 측정 흐름을 시험한다:
    명령 지연 cmd_delay, 감속 brake, 바퀴 odom 배율 오차, 최소 움직임 속도, 라이다 잡음·늦음."""

    TRUTH = {'cmd_delay': 0.12, 'brake': 1.2, 'accel_max': 1.5, 'lin_scale_raw': 1.03, 'ang_scale_raw': 0.94,
             'lin_scale_ekf': 1.02, 'ang_scale_ekf': 0.985, 'v_min': 0.035, 'w_min': 0.10, 'scan_delay': 0.05}

    def __init__(self, P, seed=1):
        self.P = P
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.x = np.array([0.0, 0.0, 0.0])      # 참 자세
        self.ekf = np.array([0.0, 0.0, 0.0])
        self.raw = np.array([0.0, 0.0, 0.0])
        self.v = self.w = 0.0
        self.cmdq = deque([(-1.0, 0.0, 0.0)])
        self.h = {k: deque(maxlen=200000) for k in ('pose', 'raw', 'scan', 'imu', 'cmd')}
        self.last = {}
        self.imu_topic = '/imu (fake)'
        self.stamped, self.cmd_types = False, ['fake']
        self.next_odom = self.next_scan = self.next_imu = 0.0
        self.pending_scans = deque()
        W = [(-1.5, -1.5), (3.0, -1.5), (3.0, 1.5), (-1.5, 1.5)]
        segs = [(W[i], W[(i + 1) % 4]) for i in range(4)]
        for cx, cy, sx, sy in ((1.2, 1.1, 0.4, 0.3), (-0.8, -1.0, 0.3, 0.3), (2.2, -1.2, 0.5, 0.25), (-1.0, 0.9, 0.25, 0.4)):
            c = [(cx - sx / 2, cy - sy / 2), (cx + sx / 2, cy - sy / 2), (cx + sx / 2, cy + sy / 2), (cx - sx / 2, cy + sy / 2)]
            segs += [(c[i], c[(i + 1) % 4]) for i in range(4)]
        self.seg = np.array([[a[0], a[1], b[0], b[1]] for a, b in segs])
        self.beams = np.radians(np.arange(-180, 180, 0.5))
        self.objects, self.arm_status, self.scene = deque(), deque(), None
        self._emit()

    def now(self):
        return self.t

    def _ray(self, pose):
        lx = pose[0] + self.P['lidar_x'] * math.cos(pose[2])
        ly = pose[1] + self.P['lidar_x'] * math.sin(pose[2])
        a = pose[2] + self.beams
        dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]
        x1, y1, x2, y2 = [self.seg[:, i][None, :] for i in range(4)]
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(all='ignore'):
            tr = ((x1 - lx) * ey - (y1 - ly) * ex) / den
            us = ((x1 - lx) * dy - (y1 - ly) * dx) / den
        tr = np.where((np.abs(den) > 1e-9) & (us >= 0) & (us <= 1) & (tr > 0), tr, np.inf)
        r = tr.min(1) + self.rng.normal(0, 0.005, len(self.beams))
        r[np.abs(self.beams) > math.radians(150)] = 0.0      # 뒤쪽은 몸·팔에 가려 못 잼 (실물처럼 0)
        r[self.rng.random(len(r)) < 0.02] = 0.0
        return r.astype(np.float32)

    def _emit(self):
        t = self.t
        if t >= self.next_odom:
            self.next_odom = t + 0.02
            for k, p, v in (('pose', self.ekf, self.v * self.TRUTH['lin_scale_ekf']), ('raw', self.raw, self.v * self.TRUTH['lin_scale_raw'])):
                d = (t, float(p[0]), float(p[1]), float(p[2]), float(v), float(self.w))
                self.h[k].append(d)
                self.last[k] = d
        if t >= self.next_imu:
            self.next_imu = t + 0.01
            d = (t, float(self.w + self.rng.normal(0, 0.003)))
            self.h['imu'].append(d)
            self.last['imu'] = d
        if t >= self.next_scan:
            self.next_scan = t + 0.1
            self.pending_scans.append((t + self.TRUTH['scan_delay'], self._ray(self.x.copy())))
        while self.pending_scans and self.pending_scans[0][0] <= t:
            tr, r = self.pending_scans.popleft()
            d = (tr, float(self.beams[0]), float(self.beams[1] - self.beams[0]), r)
            self.h['scan'].append(d)
            self.last['scan'] = d

    def sleep(self, dt):
        T = self.TRUTH
        steps = max(1, int(round(dt / 0.002)))
        for _ in range(steps):
            h = 0.002
            self.t += h
            while len(self.cmdq) > 1 and self.cmdq[1][0] <= self.t - T['cmd_delay']:
                self.cmdq.popleft()
            _, vc, wc = self.cmdq[0]
            if abs(vc) < T['v_min'] and abs(self.v) < 1e-6:
                vc = 0.0
            if abs(wc) < T['w_min'] and abs(self.w) < 1e-6:
                wc = 0.0
            rate = T['accel_max'] if abs(vc) > abs(self.v) else T['brake']
            self.v += float(np.clip(vc - self.v, -rate * h, rate * h))
            self.w += float(np.clip(wc - self.w, -4.0 * h, 4.0 * h))
            for p, ls, as_ in ((self.x, 1.0, 1.0), (self.ekf, T['lin_scale_ekf'], T['ang_scale_ekf']), (self.raw, T['lin_scale_raw'], T['ang_scale_raw'])):
                p[0] += self.v * ls * math.cos(p[2]) * h
                p[1] += self.v * ls * math.sin(p[2]) * h
                p[2] = wrap(p[2] + self.w * as_ * h)
            self._emit()

    def send(self, v, w):
        self.cmdq.append((self.t, float(v), float(w)))
        self.h['cmd'].append((self.t, float(v), float(w)))

    def get(self, k):
        return self.last.get(k)

    def since(self, k, t0, t1=None):
        return [d for d in self.h[k] if d[0] >= t0 and (t1 is None or d[0] <= t1)]

    def close(self):
        pass


# ================================================================ 안전한 움직임
class Mover:
    def __init__(self, io, P, log):
        self.io, self.P, self.log = io, P, log
        self.dt = 1.0 / P['rate']
        self.min_front = math.inf

    def halt(self, n=10):
        """0 cmd_vel 을 여러 번 (예외·Ctrl-C 포함 언제나)."""
        for _ in range(n):
            try:
                self.io.send(0.0, 0.0)
                self.io.sleep(0.05)
            except Exception:  # noqa
                pass

    # ---- 센서
    def pose(self, k='pose'):
        d = self.io.get(k)
        if d is None or self.io.now() - d[0] > 0.3:
            raise Abort('%s 가 0.3 s 넘게 안 옴' % ('EKF odom' if k == 'pose' else k))
        return d

    def scan(self):
        d = self.io.get('scan')
        if d is None or self.io.now() - d[0] > 0.5:
            raise Abort('라이다 /scan 이 0.5 s 넘게 안 옴')
        return d

    def points(self):
        d = self.scan()
        return scan_points(d[1], d[2], d[3], self.P['lidar_x'])

    def stop_est(self, v):
        return self.P['guess_latency'] * abs(v) + v * v / (2 * self.P['guess_brake'])

    def check_front(self, v, need=None):
        """진행 방향에 clear_m + 예상 정지 거리 (출발 전에는 need = 계획 거리 + clear_m) 안에 점이 있으면 Abort."""
        c = front_clearance(self.points(), self.P['body_front'], self.P['half_w'])
        lim = need if need is not None else self.P['clear_m'] + self.stop_est(v)
        self.min_front = min(self.min_front, c)
        if c < lim:
            raise Abort('앞 %.2f m 에 장애물 (한계 %.2f m)' % (c, lim))
        return c

    def check_rot(self):
        c = rotate_clearance(self.points())
        if c < self.P['rot_clear_m']:
            raise Abort('회전 반경 안 %.2f m 에 점 (한계 %.2f m)' % (c, self.P['rot_clear_m']))
        return c

    def stationary(self, timeout=3.0):
        t0 = self.io.now()
        while self.io.now() - t0 < timeout:
            h = self.io.since('pose', self.io.now() - 0.5)
            if len(h) >= 5:
                ds = math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2])
                dy = abs(wrap(h[-1][3] - h[0][3]))
                if ds < 0.004 and dy < math.radians(0.3):
                    return True
            self.halt(2)
        raise Abort('LIMO 가 멈춰 있지 않음 (0.5 s 동안 4 mm / 0.3° 넘게 움직임)')

    def wait_stopped(self, max_s=3.0, quiet_s=0.6):
        """0 을 계속 보내며 odom 이 quiet_s 동안 멈출 때까지 (정지 관찰)."""
        t0 = self.io.now()
        while self.io.now() - t0 < max_s:
            self.io.send(0.0, 0.0)
            self.io.sleep(self.dt)
            h = self.io.since('pose', self.io.now() - quiet_s)
            if self.io.now() - t0 > quiet_s and len(h) >= 3:
                if math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) < 0.003 and abs(wrap(h[-1][3] - h[0][3])) < math.radians(0.3):
                    return self.io.now() - t0
        return self.io.now() - t0

    def rest_scan(self, n=8, timeout=3.0):
        """멈춘 채 n 장 -> 빔별 가운데값 스캔."""
        t0 = self.io.now()
        last, out = None, []
        while len(out) < n and self.io.now() - t0 < timeout:
            d = self.io.get('scan')
            if d is not None and d is not last:
                out.append(d[1:])
                last = d
            self.io.send(0.0, 0.0)
            self.io.sleep(0.02)
        if len(out) < 3:
            raise Abort('멈춘 스캔을 못 모음')
        return median_scan(out)

    # ---- 동작
    def drive(self, v_target, accel, dist, stop_at=None, record=None):
        """앞으로 odom 거리 dist 까지 (닫힌 고리). stop_at 주면 그 거리에서 바로 0 (정지 시험), 아니면 남은 거리로 줄여 멈춤.
        돌려줌: (0 명령 시각, 시작 자세). 이동 상한 max_travel 넘으면 즉시 정지."""
        P = self.P
        if dist > P['max_travel'] + 1e-6:
            raise Abort('계획 거리 %.2f m > 상한 %.2f m' % (dist, P['max_travel']))
        p0 = self.pose()
        h0 = (math.cos(p0[3]), math.sin(p0[3]))
        v_cmd = 0.0
        t_start = self.io.now()
        expect = dist / max(v_target, 0.02) + v_target / max(accel, 0.05) + 3.0
        target = stop_at if stop_at is not None else dist
        try:
            while True:
                p = self.pose()
                s = (p[1] - p0[1]) * h0[0] + (p[2] - p0[2]) * h0[1]
                lat = -(p[1] - p0[1]) * h0[1] + (p[2] - p0[2]) * h0[0]
                if math.hypot(p[1] - p0[1], p[2] - p0[2]) > P['max_travel']:
                    raise Abort('이동 %.2f m > 상한 %.2f m' % (math.hypot(p[1] - p0[1], p[2] - p0[2]), P['max_travel']))
                if s >= target - (0.0 if stop_at is not None else 0.003):
                    break
                self.check_front(max(v_cmd, p[4]))
                if self.io.now() - t_start > expect:
                    raise Abort('시간 초과 (%.1f s): 움직이지 않음/막힘' % expect)
                if stop_at is None:      # 남은 거리로 줄이기 (sqrt(2 a d), 최소 0.05)
                    vmax = max(0.05, math.sqrt(2 * 0.3 * max(0.0, target - s)))
                    v_goal = min(v_target, vmax)
                else:
                    v_goal = v_target
                v_cmd = min(v_goal, v_cmd + accel * self.dt) if v_goal > v_cmd else v_goal
                w_cmd = float(np.clip(-1.5 * wrap(p[3] - p0[3]) - 2.0 * lat, -0.2, 0.2))   # 곧게 (방향·옆 어긋남)
                self.io.send(v_cmd, w_cmd)
                self.io.sleep(self.dt)
        except BaseException:
            self.halt()
            raise
        t_cmd = self.io.now()
        self.io.send(0.0, 0.0)
        return t_cmd, p0

    def rotate(self, deg, w_max, w_min=0.12, accel=1.0):
        """제자리 회전 (EKF 각도 닫힌 고리, 누적 각도). 돌려줌: (odom 누적 각도 rad, 시작 자세)."""
        target = math.radians(deg)
        p0 = self.pose()
        last = p0[3]
        acc = 0.0
        w_cmd = 0.0
        t0 = self.io.now()
        expect = abs(target) / max(w_min, 0.05) + 5.0
        try:
            while True:
                p = self.pose()
                acc += wrap(p[3] - last)
                last = p[3]
                rem = target - acc
                if abs(rem) < math.radians(0.5) or rem * np.sign(target) < 0:
                    break
                self.check_rot()
                if self.io.now() - t0 > expect:
                    raise Abort('회전 시간 초과 (%.1f s)' % expect)
                w_goal = float(np.sign(rem)) * min(w_max, max(w_min, 1.5 * abs(rem)))
                w_cmd = float(np.clip(w_goal, w_cmd - accel * self.dt, w_cmd + accel * self.dt)) if abs(w_goal) > abs(w_cmd) else w_goal
                self.io.send(0.0, w_cmd)
                self.io.sleep(self.dt)
        except BaseException:
            self.halt()
            raise
        self.wait_stopped()
        p = self.pose()
        acc += wrap(p[3] - last)
        return acc, p0

    def go_to(self, q):
        """12/11: 자세 q (EKF) 로 돌아가기 (후진 없음): q 쪽으로 돌고, 거리만큼 앞으로, q 방향으로 돌기. 곡선 뒤 방향이 틀어져도 제자리로."""
        p = self.pose()
        dx, dy = q[1] - p[1], q[2] - p[2]
        d = math.hypot(dx, dy)
        if d > 0.03:
            self.stationary(); self.check_rot()
            self.rotate(math.degrees(wrap(math.atan2(dy, dx) - p[3])), 0.6)
            self.stationary()
            self.check_front(0.0, need=self.P['clear_m'] + d)
            self.drive(0.15, 0.5, min(d, self.P['max_travel']))
            self.wait_stopped()
        self.stationary(); self.check_rot()
        self.rotate(math.degrees(wrap(q[3] - self.pose()[3])), 0.6)

    def face_open(self, need):
        """12/11: 앞 통로가 need 보다 짧으면 30° 마다 통로 길이를 재 가장 긴 쪽으로 제자리 회전 (회전 반경 검사)."""
        P = self.points()
        c0 = front_clearance(P, self.P['body_front'], self.P['half_w'])
        if c0 >= need:
            return c0
        best = (c0, 0)
        for k in range(1, 12):
            a = math.radians(30 * k)
            R = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
            c = front_clearance(P @ R.T, self.P['body_front'], self.P['half_w'])
            if c > best[0]:
                best = (c, 30 * k if k <= 6 else 30 * k - 360)
        if best[1] == 0 or best[0] < need:
            raise Abort('어느 쪽도 앞 통로 %.2f m 가 안 됨 (가장 긴 쪽 %.2f m) -> LIMO 를 넓은 곳으로' % (need, best[0]))
        self.log('   앞이 %.2f m 뿐 -> %+d° 돌아 통로 %.2f m 쪽을 봄' % (c0, best[1], best[0]))
        self.stationary(); self.check_rot()
        self.rotate(best[1], 0.6)
        return best[0]

    def turn_back(self, d):
        """되돌아오기 (후진 없음): 180° 돌고, 앞으로 d, 다시 180°. 막히면 Abort -> 사람이 옮김."""
        self.stationary()
        self.check_rot()
        self.rotate(180, 0.6)
        if d > 0.02:
            self.stationary()
            self.check_front(0.0, need=self.P['clear_m'] + d)
            self.drive(0.15, 0.5, min(d, self.P['max_travel']))
            self.wait_stopped()
        self.stationary()
        self.check_rot()
        self.rotate(-180, 0.6)


def series(io, k, t0, t1, p0):
    """자세 기록 -> (시각, 진행 방향 거리, 누적 각도)."""
    h = io.since(k, t0, t1)
    if not h:
        return np.array([]), np.array([]), np.array([])
    c, s = math.cos(p0[3]), math.sin(p0[3])
    t = np.array([d[0] for d in h])
    x = np.array([(d[1] - p0[1]) * c + (d[2] - p0[2]) * s for d in h])
    yaw = np.unwrap(np.array([d[3] for d in h]))
    return t, x, yaw - yaw[0]


def lidar_series(io, t0, t1, lidar_x):
    h = io.since('scan', t0, t1)
    t = np.array([d[0] for d in h])
    r = np.array([front_range(d[1], d[2], d[3], lidar_x) for d in h])
    m = np.isfinite(r)
    return t[m], r[m]


def imu_angle(io, t0, t1):
    h = io.since('imu', t0, t1)
    if len(h) < 5:
        return None
    t = np.array([d[0] for d in h])
    w = np.array([d[1] for d in h])
    return float(np.sum(0.5 * (w[1:] + w[:-1]) * np.diff(t)))


def relpose(a, b):
    return compose(inv((a[1], a[2], a[3])), (b[1], b[2], b[3]))


# ================================================================ 시험들
class Trials:
    def __init__(self, io, P, args, log):
        self.io, self.P, self.args, self.log = io, P, args, log
        self.m = Mover(io, P, log)
        self.res = {'stop': [], 'min_linear': None, 'min_angular': None, 'straight': [], 'rotate': [], 'skipped': []}
        self.raw = []

    def ask(self, text):
        if self.args.no_pause or self.args.fake:
            return 'y'
        try:
            a = input('%s  [Enter=시작, s=건너뜀, q=끝]: ' % text).strip().lower()
        except EOFError:
            return 'q'
        return {'': 'y', 's': 's', 'q': 'q'}.get(a, 's')

    def ret(self, d):
        if self.args.return_mode == 'turn':
            self.log('   되돌아오기: 180° 돌아 %.2f m 앞으로, 다시 180°' % d)
            self.m.turn_back(d)
        else:
            self.ask('   LIMO 를 손으로 출발 자리(앞 벽을 보게)로 옮긴 뒤')

    # ---- 정지
    def stop_trial(self, t):
        P, m, io = self.P, self.m, self.io
        v, a = t['v'], t['accel']
        at, d_acc, d_brk = stop_at_for(v, a, P)
        if at - d_acc < 0.10:
            self.res['skipped'].append(dict(t, why='순항 거리 모자람'))
            self.log('   건너뜀: 1.0 m 안에 순항 거리가 모자람')
            return
        m.stationary()
        need = P['clear_m'] + at + d_brk
        c = m.check_front(0.0, need=need)
        r0 = self.front_r()
        if not math.isfinite(r0) or r0 > 6.0:
            raise Abort('바로 앞 ±2.5° 에 기준 벽/상자가 안 보임 (라이다 실제 기준 필요)')
        t0 = io.now()
        t_cmd, p0 = m.drive(v, a, at + d_brk, stop_at=at)
        m.wait_stopped(max_s=4.0)
        io.sleep(0.5)
        t1 = io.now()
        out = {'v_cmd': v, 'accel_cmd': a, 'tag': t.get('tag'), 'front_clear_start_m': c}
        tt, s, _ = series(io, 'pose', t0, t1, p0)
        out['ekf'] = fit_stop(tt, s, t_cmd)
        out['accel_meas_ekf'] = ramp_accel(tt, s, v)
        cr = (tt > t_cmd - 0.6) & (tt < t_cmd)
        out['cruise_v_ekf'] = float(np.polyfit(tt[cr], s[cr], 1)[0]) if cr.sum() > 3 else None
        if io.since('raw', t0, t1):
            tr, sr, _ = series(io, 'raw', t0, t1, p0)
            out['odom'] = fit_stop(tr, sr, t_cmd)
        tl, rl = lidar_series(io, t0, t1, P['lidar_x'])
        if len(tl) > 5:
            sl = rl[0] - rl
            out['lidar'] = fit_stop(tl, sl, t_cmd, v_thr=0.02, pre=0.8)
            cl = (tl > t_cmd - 0.8) & (tl < t_cmd)
            out['cruise_v_lidar'] = float(np.polyfit(tl[cl], sl[cl], 1)[0]) if cl.sum() > 3 else None
            out['lidar_total_m'] = float(rl[0] - np.median(rl[-4:]))
            out['ekf_total_m'] = float(s[-1]) if len(s) else None
        sc = io.since('scan', t0, t1)
        out['scan_hz'] = (len(sc) - 1) / (sc[-1][0] - sc[0][0]) if len(sc) > 2 else None
        self.res['stop'].append(out)
        self.raw.append({'kind': 'stop', 't_cmd': t_cmd, 'ekf': [tt - t_cmd, s], 'lidar': [tl - t_cmd, (rl[0] - rl) if len(rl) else []],
                         'cmd': [(c_[0] - t_cmd, c_[1]) for c_ in io.since('cmd', t0, t1)]})
        e, l_ = out.get('ekf') or {}, out.get('lidar') or {}
        self.log('   결과: 순항 %.3f m/s (명령 %.2f) | EKF 지연 %.3f s 감속 %.2f m/s^2 정지 %.3f m / %.2f s | 라이다 지연 %s 정지 %s m' % (
            out['cruise_v_ekf'] or float('nan'), v, e.get('latency_s', float('nan')), e.get('brake_mps2', float('nan')),
            e.get('d_stop', float('nan')), e.get('t_stop', float('nan')),
            '%.3f s' % l_['latency_s'] if l_ else '-', '%.3f' % l_['d_stop'] if l_ else '-'))
        self.ret(float(s[-1]) if len(s) else 0.0)

    # ---- 곡선 따라가기 (12/11)
    def arc(self, t):
        """v, w 를 일정하게 주고 odom 길 t['d'] 만큼 간다. 가속이 끝난 구간에서 실제 회전 속도 (EKF yaw 기울기) / 명령 = 추종 비율.
        안전: 매 주기 앞 통로 검사 (곡선이 완만해 직선 통로로 봄), 시간·이동 상한, 끝나면 0."""
        m, io, P = self.m, self.io, self.P
        v, w, d = t['v'], t['w'], t['d']
        m.stationary()
        m.face_open(P['clear_m'] + d + m.stop_est(v) + 0.05)
        m.check_front(0.0, need=P['clear_m'] + d + m.stop_est(v))
        p0 = m.pose()
        t0 = io.now()
        v_cmd, s, prev = 0.0, 0.0, p0
        t_cruise = None
        try:
            while s < d:
                p = m.pose()
                s += math.hypot(p[1] - prev[1], p[2] - prev[2])
                prev = p
                if math.hypot(p[1] - p0[1], p[2] - p0[2]) > P['max_travel']:
                    raise Abort('이동 상한')
                if io.now() - t0 > d / max(v, 0.02) + 5.0:
                    raise Abort('시간 초과: 안 움직임/막힘')
                m.check_front(max(v_cmd, p[4]))
                v_cmd = min(v, v_cmd + 0.5 * m.dt)
                if t_cruise is None and v_cmd >= v:
                    t_cruise = io.now() + 0.3          # 가속 끝 + 지연 여유
                io.send(v_cmd, w * v_cmd / v)          # 가속 중에도 같은 곡률
                io.sleep(m.dt)
        finally:
            m.halt()
        t1 = io.now()
        m.wait_stopped()
        h = [x for x in io.since('pose', t_cruise or t0, t1)]
        out = {'v_cmd': v, 'w_cmd': w, 'd': d}
        if len(h) >= 6:
            tt = np.array([x[0] for x in h])
            yaw = np.unwrap(np.array([x[3] for x in h]))
            xy = np.array([[x[1], x[2]] for x in h])
            out['w_meas'] = float(np.polyfit(tt, yaw, 1)[0])
            out['v_meas'] = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)) / max(tt[-1] - tt[0], 1e-3))
            out['ratio'] = out['w_meas'] / w if abs(w) > 1e-6 else None
            out['cruise_s'] = float(tt[-1] - tt[0])
        self.res.setdefault('arc', []).append(out)
        self.log('   결과: 명령 v %.2f w %+.2f -> 실제 v %s w %s, 회전 추종 %s (순항 %s s)' % (
            v, w, '%.3f' % out['v_meas'] if 'v_meas' in out else '-', '%+.3f' % out['w_meas'] if 'w_meas' in out else '-',
            '%.2f' % out['ratio'] if out.get('ratio') is not None else '-', '%.1f' % out['cruise_s'] if 'cruise_s' in out else '-'))
        m.go_to(p0)            # 곡선이라 '180° + 같은 거리' 로는 제자리로 안 옴 (12/11 실물: 3 번 만에 벽 0.37 m)

    def front_r(self):
        d = self.m.rest_scan(5)
        return front_range(d[0], d[1], d[2], self.P['lidar_x'])

    # ---- 가장 느린 속도
    def min_linear(self, t):
        m, io = self.m, self.io
        m.stationary()
        m.check_front(0.0, need=self.P['clear_m'] + 0.35)
        p0 = m.pose()
        total = 0.0
        found = None
        v = t['v_from']
        try:
            while v <= t['v_to'] + 1e-9 and found is None and total < 0.3:
                ps = m.pose()
                ts = io.now()
                while io.now() - ts < 2.0:
                    m.check_front(v)
                    io.send(v, 0.0)
                    io.sleep(m.dt)
                    p = m.pose()
                    total = math.hypot(p[1] - p0[1], p[2] - p0[2])
                    if math.hypot(p[1] - ps[1], p[2] - ps[2]) > 0.015:
                        found = v
                        break
                    if total > 0.3:
                        break
                v = round(v + t['step'], 4)
        finally:
            m.halt()
        m.wait_stopped()
        self.res['min_linear'] = {'v_min_mps': found, 'moved_m': total}
        self.log('   가장 느린 직진: %s' % ('%.2f m/s' % found if found else '못 찾음'))
        self.ret(total)

    def min_angular(self, t):
        m, io = self.m, self.io
        m.stationary()
        m.check_rot()
        found = None
        w = t['w_from']
        try:
            while w <= t['w_to'] + 1e-9 and found is None:
                ys = m.pose()[3]
                ts = io.now()
                while io.now() - ts < 2.0:
                    m.check_rot()
                    io.send(0.0, w)
                    io.sleep(m.dt)
                    if abs(wrap(m.pose()[3] - ys)) > math.radians(2.0):
                        found = w
                        break
                w = round(w + t['step'], 4)
        finally:
            m.halt()
        m.wait_stopped()
        self.res['min_angular'] = {'w_min_rps': found}
        self.log('   가장 느린 회전: %s' % ('%.2f rad/s' % found if found else '못 찾음'))

    # ---- 직진 거리
    def straight(self, t):
        P, m, io = self.P, self.m, self.io
        m.stationary()
        m.check_front(0.0, need=P['clear_m'] + t['d'] + m.stop_est(t['v']))
        S0 = m.rest_scan()
        a0 = m.pose()
        r0 = front_range(*S0, P['lidar_x'])
        raw0 = io.get('raw')
        t0 = io.now()
        m.drive(t['v'], 0.3, t['d'])
        m.wait_stopped()
        S1 = m.rest_scan()
        a1 = m.pose()
        raw1 = io.get('raw')
        r1 = front_range(*S1, P['lidar_x'])
        rel = relpose(a0, a1)
        icp = icp2d(scan_points(*S1, P['lidar_x']), scan_points(*S0, P['lidar_x']), init=rel)
        out = {'d_cmd': t['d'], 'ekf_m': math.hypot(rel[0], rel[1])}
        if raw0 and raw1 and raw1[0] > t0:
            rr = relpose(raw0, raw1)
            out['odom_m'] = math.hypot(rr[0], rr[1])
        if math.isfinite(r0) and math.isfinite(r1):
            out['lidar_front_m'] = r0 - r1
        if icp:
            out['icp'] = icp
            out['icp_m'] = math.hypot(icp['x'], icp['y'])
            out['icp_ok'] = icp['rms'] < 0.03 and icp['frac'] > 0.5 and icp['cond'] > 0.02
        ref = out.get('icp_m') if out.get('icp_ok') else out.get('lidar_front_m')
        if ref:
            out['ref'] = 'icp' if out.get('icp_ok') else 'lidar_front'
            out['ekf_err_pct'] = 100 * (out['ekf_m'] - ref) / ref
            if 'odom_m' in out:
                out['odom_err_pct'] = 100 * (out['odom_m'] - ref) / ref
        self.res['straight'].append(out)
        self.log('   결과: EKF %.3f m, 바퀴 odom %s, ICP %s, 앞 벽 %s -> EKF 오차 %s' % (
            out['ekf_m'], '%.3f' % out['odom_m'] if 'odom_m' in out else '-',
            '%.3f (rms %.3f)' % (out['icp_m'], icp['rms']) if icp else '실패',
            '%.3f' % out['lidar_front_m'] if 'lidar_front_m' in out else '-',
            '%+.1f %%' % out['ekf_err_pct'] if 'ekf_err_pct' in out else '-'))
        self.ret(out['ekf_m'])

    # ---- 회전
    def rotate(self, t):
        P, m, io = self.P, self.m, self.io
        m.stationary()
        m.check_rot()
        S0 = m.rest_scan()
        raw0 = io.get('raw')
        t0 = io.now()
        acc, p0 = m.rotate(t['deg'], t['w'], w_min=0.12)
        S1 = m.rest_scan()
        t1 = io.now()
        a1 = m.pose()
        rel = relpose(p0, a1)
        out = {'deg_cmd': t['deg'], 'ekf_deg': math.degrees(acc)}
        h = io.since('raw', t0, t1)
        if raw0 and h:
            yaw = np.unwrap([raw0[3]] + [d[3] for d in h])
            out['odom_deg'] = math.degrees(yaw[-1] - yaw[0])
        ia = imu_angle(io, t0, t1)
        if ia is not None:
            out['imu_deg'] = math.degrees(ia)
        icp = icp2d(scan_points(*S1, P['lidar_x']), scan_points(*S0, P['lidar_x']), init=rel)
        if icp:
            true = acc + wrap(icp['yaw'] - acc)      # 누적 각도로 (360° 도 됨): odom 근처에서 ICP 의 감긴 각도
            out['icp'] = icp
            out['icp_deg'] = math.degrees(true)
            out['icp_ok'] = icp['rms'] < 0.03 and icp['frac'] > 0.5
            if out['icp_ok']:
                for k in ('ekf', 'odom', 'imu'):
                    if k + '_deg' in out:
                        out[k + '_err_pct'] = 100 * (out[k + '_deg'] - out['icp_deg']) / out['icp_deg']
                out['center_shift_m'] = math.hypot(icp['x'], icp['y'])
        self.res['rotate'].append(out)
        self.log('   결과: EKF %+.1f°, 바퀴 odom %s, IMU %s, ICP %s -> EKF 오차 %s' % (
            out['ekf_deg'], '%+.1f°' % out['odom_deg'] if 'odom_deg' in out else '-', '%+.1f°' % out['imu_deg'] if 'imu_deg' in out else '-',
            '%+.2f° (rms %.3f)' % (out['icp_deg'], icp['rms']) if icp else '실패',
            '%+.2f %%' % out['ekf_err_pct'] if 'ekf_err_pct' in out else '-'))

    def run(self, plan):
        for i, t in enumerate(plan):
            label = describe_plan([t], self.P)[0][4:]
            self.log('\n[%d/%d] %s' % (i + 1, len(plan), label))
            a = self.ask('  준비되면')
            if a == 'q':
                break
            if a == 's':
                self.res['skipped'].append(dict(t, why='사용자'))
                continue
            try:
                getattr(self, {'stop': 'stop_trial', 'min_linear': 'min_linear', 'min_angular': 'min_angular',
                               'straight': 'straight', 'rotate': 'rotate', 'arc': 'arc'}[t['kind']])(t)
            except Abort as e:
                self.m.halt()
                self.log('   중단: %s  (바퀴 0 보냄)' % e)
                self.res['skipped'].append(dict(t, why=str(e)))
                if self.ask('   계속할까요? 자리를 확인하고') == 'q':
                    break
        self.m.halt()
        return self.res


# ================================================================ 요약·제안
def _vals(lst, src, key):
    return [r[src][key] for r in lst if r.get(src) and r[src].get(key) is not None and math.isfinite(r[src][key])]


def summarize(res, P, info):
    lines, sug = [], {}
    if res.get('arc'):
        lines.append('곡선 따라가기 (회전 추종 = 실제 회전 / 명령, 스키드라 1 보다 작음):')
        lines.append('  명령 v  명령 w   실제 v   실제 w   추종')
        for r in res['arc']:
            lines.append('  %.2f   %+.2f   %s   %s   %s' % (r['v_cmd'], r['w_cmd'], '%.3f' % r['v_meas'] if 'v_meas' in r else '  -  ',
                                                     '%+.3f' % r['w_meas'] if 'w_meas' in r else '  -  ',
                                                     '%.2f' % r['ratio'] if r.get('ratio') is not None else '-'))
    st = res['stop']
    if st:
        lines.append('정지 (0 명령 -> 멈춤):')
        lines.append('  명령   가속  순항(EKF)  순항(라이다)  지연EKF  지연라이다  감속EKF  정지거리EKF  정지거리라이다  정지시간EKF')
        for r in st:
            e, l_ = r.get('ekf') or {}, r.get('lidar') or {}
            f = lambda d, k, fmt: (fmt % d[k]) if d.get(k) is not None and math.isfinite(d[k]) else '-'  # noqa
            lines.append('  %.2f  %.1f  %9s  %11s  %7s  %9s  %7s  %10s  %13s  %10s' % (
                r['v_cmd'], r['accel_cmd'], '%.3f' % r['cruise_v_ekf'] if r.get('cruise_v_ekf') else '-',
                '%.3f' % r['cruise_v_lidar'] if r.get('cruise_v_lidar') else '-',
                f(e, 'latency_s', '%.3f'), f(l_, 'latency_s', '%.3f'), f(e, 'brake_mps2', '%.2f'),
                f(e, 'd_stop', '%.3f'), f(l_, 'd_stop', '%.3f'), f(e, 't_stop', '%.2f')))
        # 지연·감속 나누기는 50 Hz odom 으로만 (라이다 10 Hz 는 감속 구간 점이 4~5 개라 둘이 맞바뀜, selftest 참고).
        # 라이다는 '실제로 간 정지 거리' 기준으로 아래 덮기 검사에 쓴다.
        Lmax = max(_vals(st, 'ekf', 'latency_s') + _vals(st, 'odom', 'latency_s') or [math.nan])
        bmin = min(_vals(st, 'ekf', 'brake_mps2') + _vals(st, 'odom', 'brake_mps2') or [math.nan])
        hz = [r['scan_hz'] for r in st if r.get('scan_hz')]
        scan_dt = 1.0 / float(np.median(hz)) if hz else 0.1
        Lo = _vals(st, 'ekf', 'latency_s') + _vals(st, 'odom', 'latency_s')
        Ll = _vals(st, 'lidar', 'latency_s')
        lidar_lag = max(0.0, float(np.median(Ll)) - float(np.median(Lo))) if Lo and len(Ll) >= 3 else 0.05   # 라이다 전달 늦음 (가운데값끼리)
        info['lidar_lag_s'] = lidar_lag
        if math.isfinite(Lmax) and math.isfinite(bmin):
            # 실행기 latency_s = 바퀴 반응(odom 지연 최대) + 라이다 전달 늦음 + 장애물이 든 스캔을 최대 한 장 늦게 봄
            lat = math.ceil((Lmax + lidar_lag + scan_dt) / 0.05 - 1e-9) * 0.05
            brk = max(0.05, math.floor(bmin / 0.05 + 1e-9) * 0.05)
            # 잰 정지 거리를 모두 덮게 (모델이 잰 값보다 작으면 지연을 늘림). 라이다는 잡음 5 mm 를 빼고 스캔 반 장만 더함
            for r in st:
                for src, extra, tol in (('ekf', 1.0, 0.0), ('odom', 1.0, 0.0), ('lidar', 0.5, 0.005)):
                    d = r.get(src)
                    if d and math.isfinite(d['d_stop']):
                        v0 = d['v0']
                        while lat * v0 + v0 * v0 / (2 * brk) < d['d_stop'] + extra * v0 * scan_dt - tol and lat < 2.0:
                            lat += 0.05
            sug['stop.latency_s'] = round(lat, 2)
            if brk > 3.0:      # 맞춤 격자 끝 근처 = 사실상 즉시 정지 (시뮬 diff drive 등). 실행기에는 보수적으로 3.0 까지만
                lines.append('  !! 감속 %.1f m/s^2 = 사실상 즉시 정지 (시뮬?) -> 제안은 3.0 으로 자름' % brk)
                brk = 3.0
            sug['stop.brake_mps2'] = round(brk, 2)
            lines.append('  -> 바퀴 반응 지연 최대 %.3f s + 라이다 전달 늦음 %.3f s + 스캔 한 장 %.2f s, 최소 감속 %.2f m/s^2' % (Lmax, lidar_lag, scan_dt, bmin))
            cd = P['runner'].get('speed.carry_decel_mps2')
            if cd and cd > bmin:
                lines.append('  !! speed.carry_decel_mps2 %.2f 가 실제 감속 %.2f 보다 큼' % (cd, bmin))
        acc = {}
        for r in st:
            if r.get('accel_meas_ekf') and math.isfinite(r['accel_meas_ekf']) and not r.get('tag'):
                acc.setdefault(r['accel_cmd'], []).append(r['accel_meas_ekf'])
        for a, vs in sorted(acc.items()):
            lines.append('  출발 가속: 명령 한계 %.1f -> 실제 %.2f m/s^2 (가운데값)' % (a, float(np.median(vs))))
        info['accel_achieved'] = {a: float(np.median(vs)) for a, vs in acc.items()}
        for key in ('speed.accel_mps2', 'speed.carry_accel_mps2'):
            a = P['runner'].get(key)
            if a in acc:      # 명령 한계를 로봇이 따라가면 그대로, 못 따라가면 실제 값 (계획 계산이 맞게)
                got = float(np.median(acc[a]))
                sug[key + (' (그대로, 실제 %.2f)' % got if got >= 0.9 * a else ' (실제로 못 냄)')] = a if got >= 0.9 * a else round(got, 2)
        ratio = [(r['v_cmd'], r['cruise_v_lidar'] or r['cruise_v_ekf']) for r in st if (r.get('cruise_v_lidar') or r.get('cruise_v_ekf'))]
        if ratio:
            lines.append('  실제/명령 속도: ' + ', '.join('%.2f -> %.3f (%.0f %%)' % (v, a, 100 * a / v) for v, a in ratio))
    if res.get('min_linear'):
        v = res['min_linear']['v_min_mps']
        lines.append('가장 느린 직진: %s' % ('%.2f m/s' % v if v else '못 찾음'))
        if v:
            fl = P['runner'].get('park_speed.final_linear')
            sug['park_speed.final_linear (>= 1.5 x 최소)'] = max(fl or 0, round(1.5 * v, 2))
    if res.get('min_angular'):
        w = res['min_angular']['w_min_rps']
        lines.append('가장 느린 회전: %s' % ('%.2f rad/s' % w if w else '못 찾음'))
        if w:
            sug['min_angular (>= 1.2 x 최소)'] = round(max(1.2 * w, 0.05), 2)
    for k, name in (('straight', '직진'), ('rotate', '회전')):
        R = res[k]
        if not R:
            continue
        for src in ('ekf', 'odom', 'imu'):
            e = [r[src + '_err_pct'] for r in R if r.get(src + '_err_pct') is not None]
            if e:
                lines.append('%s 배율 오차 (%s - 기준) / 기준: 평균 %+.2f %%, 최대 |%.2f| %% (%d 번)' % (
                    name, {'ekf': 'EKF', 'odom': '바퀴 odom', 'imu': 'IMU'}[src], float(np.mean(e)), float(np.max(np.abs(e))), len(e)))
                info['%s_%s_err_pct' % (k, src)] = float(np.mean(e))
        ref = [r.get('ref', 'icp') for r in R if r.get('ekf_err_pct') is not None]
        if k == 'straight' and ref:
            lines.append('  (기준: %s)' % ', '.join(sorted(set(ref))))
    ee = [abs(info[k]) for k in ('straight_ekf_err_pct', 'rotate_ekf_err_pct') if k in info]
    if ee:
        sug['odom_err_pct (exit_margin_m 주석이 3 % 로 가정)'] = round(max(ee), 1)
    if res['skipped']:
        lines.append('건너뜀/중단 %d 개: ' % len(res['skipped']) + '; '.join('%s %s' % (s['kind'], s.get('why')) for s in res['skipped']))
    return lines, sug


# ================================================================ 팔 닿기 기록 (읽기만)
def obj_vs_rect(o_base, rect):
    """base_link 물체 점 -> 판 직사각형(가운데·방향·크기) 기준: 가장 가까운 옆면에서 안쪽 깊이, 그 옆면 위 위치."""
    cx, cy, yaw = rect['center'][0], rect['center'][1], rect['yaw']
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = o_base[0] - cx, o_base[1] - cy
    u, v = c * dx + s * dy, -s * dx + c * dy
    hu, hv = rect['dims'][0] / 2, rect['dims'][1] / 2
    depths = {'long+': hv - v, 'long-': hv + v, 'short+': hu - u, 'short-': hu + u}
    side = min(depths, key=depths.get)
    return {'side': side, 'depth_m': depths[side], 'u': u, 'v': v}


def reach_log(io, P, args, log, out_dir):
    try:
        import geom_detect as gd
    except Exception:  # noqa
        gd = None
    rc = load_runner_cfg(args.config)
    spec = None
    if gd is not None:
        g = (rc.get('geom') or {})
        spec = {k: dict(gd.DEFAULT_SPEC[k], **{kk: vv for kk, vv in (g.get(k) or {}).items() if kk in gd.DEFAULT_SPEC[k]}) for k in gd.DEFAULT_SPEC}
    path = os.path.join(out_dir, 'reach_log.jsonl')
    f = open(path, 'a')
    log('팔 닿기 기록 (읽기만): %s. demo_runner 를 평소처럼 돌리세요. Ctrl-C 로 끝.' % path)
    n_seen = 0
    last_obj_t = 0.0
    samples = []
    try:
        while True:
            io.sleep(0.1)
            objs = [o for o in list(io.objects) if o[0] > last_obj_t]
            if not objs:
                continue
            t_o, js = objs[-1]
            last_obj_t = t_o
            pose = io.get('pose')
            raw = io.get('raw')
            scan = io.get('scan')
            rect = None
            if gd is not None and scan is not None and abs(scan[0] - t_o) < 1.0:
                try:
                    det = gd.detect(scan[1], scan[2], np.asarray(scan[3], float), P['lidar_x'], spec)
                    hs = [ft for ft in det['feats'] if ft.get('kind') == 'holder' and not ft.get('reject')]
                    if hs:
                        h = min(hs, key=lambda ft: math.hypot(*ft['center']))
                        rect = {'center': h['center'], 'yaw': h['yaw'], 'dims': h['dims'], 'how': h.get('how')}
                except Exception as e:  # noqa
                    rect = {'error': str(e)}
            st = io.arm_status[-1] if io.arm_status else None
            rec = {'t': t_o, 'objects': js.get('objects') if isinstance(js, dict) else js, 'pose_ekf': pose[1:4] if pose else None,
                   'pose_odom': raw[1:4] if raw else None, 'holder_rect_base': rect,
                   'scene': io.scene[1] if io.scene and t_o - io.scene[0] < 5 else None,
                   'arm_status': st[1] if st and t_o - st[0] < 30 else None}
            # 물체를 몸(base_link) 틀로: /ts/arm/objects xyz 는 odom 틀 (실행기 holder_scan 주석). EKF 와 바퀴 odom 둘 다
            for o in rec['objects'] or []:
                if o.get('xyz') is None:
                    continue
                for k, p in (('base_from_ekf', pose), ('base_from_odom', raw)):
                    if p is None:
                        continue
                    b = compose(inv((p[1], p[2], p[3])), (float(o['xyz'][0]), float(o['xyz'][1]), 0.0))
                    o[k] = [round(b[0], 4), round(b[1], 4)]
                    if rect and 'center' in rect:
                        o[k.replace('base', 'holder')] = pyf(obj_vs_rect(b, rect))
            f.write(json.dumps(pyf(rec), ensure_ascii=False) + '\n')
            f.flush()
            samples.append(rec)
            n_seen += 1
            if n_seen % 20 == 1:
                log('  %d 개 기록 (물체 %d)' % (n_seen, len(rec['objects'] or [])))
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
    log('\n' + '\n'.join(reach_summary(samples)))
    return path


def reach_summary(samples):
    ok_d, no_d, ok_a, no_a = [], [], [], []
    for s in samples:
        for o in s.get('objects') or []:
            r = o.get('reach') or {}
            hv = o.get('holder_from_ekf') or o.get('holder_from_odom')
            if 'ok' not in r:
                continue
            if hv:
                (ok_d if r['ok'] else no_d).append(hv['depth_m'])
            if r.get('along_x_m') is not None:
                (ok_a if r['ok'] else no_a).append(abs(float(r['along_x_m'])))
            elif r['ok']:
                ok_a.append(0.0)
    out = ['팔 닿기 요약 (기록 %d 번):' % len(samples)]
    if ok_d or no_d:
        out.append('  판 가장자리에서 안쪽 깊이: 닿음 최대 %s m, 안 닿음 최소 %s m -> reach_depth_m 후보 = 닿음 최대 (지금 0.16)' % (
            '%.3f' % max(ok_d) if ok_d else '-', '%.3f' % min(no_d) if no_d else '-'))
    if ok_a or no_a:
        out.append('  |along_x_m|: 닿음 %d 번, 안 닿음 최소 %s m (팔이 옮기라고 한 거리, 실행기 reach_along_m 지금 0.05)' % (
            len(ok_a), '%.3f' % min(no_a) if no_a else '-'))
    if len(out) == 1:
        out.append('  reach 가 들어 있는 /ts/arm/objects 를 못 받음')
    return out


# ================================================================ selftest (ROS 없음)
def selftest():
    ok = True

    def chk(name, cond, detail=''):
        nonlocal ok
        print('  [%s] %s %s' % ('OK' if cond else '실패', name, detail))
        ok &= bool(cond)

    rng = np.random.default_rng(3)
    # 1. ICP: 방 + 상자 스캔을 알려진 자세로 움직여 맞추기
    fk = FakeIO({'lidar_x': 0.103})
    S0 = fk._ray(np.array([0.0, 0.0, 0.0]))
    for true, init in (((0.0, 0.0, math.radians(90)), (0.01, -0.01, math.radians(87))),
                       ((0.02, 0.01, math.radians(180)), (0.0, 0.0, math.radians(176))),
                       ((0.0, 0.0, math.radians(3.5)), (0.0, 0.0, 0.0)),
                       ((0.8, 0.02, 0.01), (0.83, 0.0, 0.0))):
        S1 = fk._ray(np.array(true))
        r = icp2d(scan_points(fk.beams[0], 0.5 * math.pi / 180, S1, 0.103), scan_points(fk.beams[0], 0.5 * math.pi / 180, S0, 0.103), init=init)
        chk('ICP 참 (%.2f, %.2f, %.1f°)' % (true[0], true[1], math.degrees(true[2])),
            r and abs(wrap(r['yaw'] - true[2])) < math.radians(0.3) and math.hypot(r['x'] - true[0], r['y'] - true[1]) < 0.01,
            '-> (%.3f, %.3f, %.2f°) rms %.4f' % (r['x'], r['y'], math.degrees(r['yaw']), r['rms']) if r else '-> 실패')
    # 2. 정지 맞추기: 알려진 지연·감속 + 잡음
    for L, b, v0, hz, nz in ((0.15, 1.0, 0.4, 50, 0.001), (0.30, 0.5, 0.12, 50, 0.001), (0.2, 0.8, 0.3, 10, 0.004)):
        t = np.arange(-1.0, 2.5, 1.0 / hz) + rng.uniform(0, 1.0 / hz)
        s = stop_model(t, 0.3, v0, L, b) + rng.normal(0, nz, len(t))
        r = fit_stop(t, s, 0.0, v_thr=0.01 if hz > 20 else 0.02, pre=0.8)
        chk('정지 맞춤 L %.2f b %.1f v %.2f (%d Hz)' % (L, b, v0, hz),
            # 지연·감속은 서로 맞바뀔 수 있어 (감속 구간이 짧으면) 정지 거리를 가장 엄하게 본다
            # 10 Hz (라이다) 는 정지 거리·시간만 본다
            r and (hz <= 20 or (abs(r['latency_s'] - L) < 0.05 and abs(r['brake_mps2'] - b) / b < 0.35))
            and abs(r['d_stop'] - (v0 * L + v0 * v0 / 2 / b)) < 0.01 and abs(r['d_model'] - (v0 * L + v0 * v0 / 2 / b)) < 0.015
            and abs(r['t_stop'] - (L + v0 / b)) < 0.25,
            '-> L %.3f b %.2f d %.3f (참 %.3f) t_stop %.2f' % (r['latency_s'], r['brake_mps2'], r['d_stop'], v0 * L + v0 * v0 / 2 / b, r['t_stop']) if r else '실패')
    # 3. 안전 검사
    P = np.array([[0.161 + 0.30, 0.05], [0.161 + 1.0, 0.5], [-0.3, 0.0]])
    chk('앞 통로 거리', abs(front_clearance(P, 0.161, 0.16) - 0.30) < 1e-9)
    chk('회전 반경', abs(rotate_clearance(P) - 0.3) < 1e-9)
    chk('못 잰 빔(0) 버림', len(scan_points(0.0, 0.1, [0.0, float('inf'), 1.0], 0.1)) == 1)
    # 4. 가짜 로봇: 앞 1.0 m 에 상자 -> 달리던 중 멈추고 상자와 떨어져 있어야
    Pm = {'lidar_x': 0.103, 'body_front': 0.161, 'half_w': 0.16, 'clear_m': 0.35, 'rot_clear_m': 0.25, 'max_travel': 1.0, 'rate': 20.0,
          'guess_latency': 0.3, 'guess_brake': 0.3}
    fk = FakeIO(Pm)
    bx = 0.161 + 1.0
    fk.seg = np.vstack([fk.seg, [[bx, -0.3, bx, 0.3]]])
    fk.sleep(0.3)
    mv = Mover(fk, Pm, print)
    try:
        mv.drive(0.4, 0.5, 1.0)
        stopped = False
    except Abort as e:
        stopped = True
        why = str(e)
    fk.sleep(1.0)
    gap = bx - (fk.x[0] + 0.161)
    chk('달리는 중 앞 장애물 정지', stopped and gap > 0.25, '(%s, 멈춘 뒤 앞면~상자 %.2f m, 마지막 명령 %s)' % (why if stopped else '안 멈춤', gap, fk.h['cmd'][-1][1:]))
    # 5. 회전: 몸 옆 0.2 m 에 점 -> 회전 안 함
    fk = FakeIO(Pm)
    fk.seg = np.vstack([fk.seg, [[0.0, 0.2, 0.1, 0.2]]])
    fk.sleep(0.3)
    try:
        Mover(fk, Pm, print).rotate(90, 0.5)
        rot_ok = False
    except Abort:
        rot_ok = abs(fk.x[2]) < 1e-6
    chk('회전 반경 안 점 -> 회전 안 함', rot_ok)
    # 6. 상한: 1.0 m 넘는 계획은 거절
    try:
        Mover(FakeIO(Pm), Pm, print).drive(0.2, 0.5, 1.2)
        cap = False
    except Abort:
        cap = True
    chk('1.0 m 넘는 계획 거절', cap)
    return ok


def fake_check(res, P):
    """가짜 로봇 참값과 비교."""
    T = FakeIO.TRUTH
    ok = True
    st = [r for r in res['stop'] if r.get('ekf')]
    if st:
        L = np.median([r['ekf']['latency_s'] for r in st])
        b = np.median([r['ekf']['brake_mps2'] for r in st])
        Ll = np.median([r['lidar']['latency_s'] for r in st if r.get('lidar')])
        print('  가짜 참값: 명령 지연 %.2f s, 감속 %.2f, EKF 거리 배율 %.3f / 회전 %.3f, 최소 %.3f m/s %.2f rad/s' % (
            T['cmd_delay'], T['brake'], T['lin_scale_ekf'], T['ang_scale_ekf'], T['v_min'], T['w_min']))
        print('  잰 값: EKF 지연 %.3f, 라이다 지연 %.3f (스캔 늦음 %.2f 포함), EKF 감속 %.2f (EKF 는 거리 배율 %.2f 만큼 큼)' % (
            L, Ll, T['scan_delay'], b, T['lin_scale_ekf']))
        c1 = abs(L - T['cmd_delay']) < 0.04 and abs(b / T['lin_scale_ekf'] - T['brake']) / T['brake'] < 0.15
        print('  정지 %s' % ('맞음' if c1 else '어긋남'))
        ok &= c1
    for k, sc in (('straight', T['lin_scale_ekf']), ('rotate', T['ang_scale_ekf'])):
        e = [r['ekf_err_pct'] for r in res[k] if r.get('ekf_err_pct') is not None]
        if e:
            print('  %s EKF 오차 잰 값 %+.2f %% (참 %+.2f %%)' % (k, np.mean(e), 100 * (sc - 1)))
            ok &= abs(np.mean(e) - 100 * (sc - 1)) < 0.6
        else:
            print('  %s 결과 없음' % k)
            ok = False
    vm = (res.get('min_linear') or {}).get('v_min_mps')
    wm = (res.get('min_angular') or {}).get('w_min_rps')
    print('  가장 느린 직진 %s (참 %.3f), 회전 %s (참 %.2f)' % (vm, T['v_min'], wm, T['w_min']))
    ok &= vm is not None and abs(vm - math.ceil(T['v_min'] * 100) / 100) < 0.011
    ok &= wm is not None and abs(wm - T['w_min']) < 0.021
    if res['skipped']:
        print('  건너뜀: %s' % res['skipped'])
        ok = False
    return ok


# ================================================================ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['stop', 'speed', 'straight', 'rotate', 'arc', 'all', 'reach-log', 'selftest', 'plan'])
    ap.add_argument('--i-am-next-to-robot', action='store_true', help='리드가 LIMO 옆에 있음 (없으면 바퀴 명령을 만들지 않음)')
    ap.add_argument('--dry-run', action='store_true', help='계획만 출력 (ROS 연결 안 함)')
    ap.add_argument('--fake', action='store_true', help='가짜 로봇으로 (ROS 없이 시험)')
    ap.add_argument('--domain-id', type=int, help='ROS_DOMAIN_ID (시뮬 시험은 다른 세션과 겹치지 않는 번호로)')
    ap.add_argument('--use-sim-time', action='store_true', help='시뮬 시계 (/clock)')
    ap.add_argument('--config', default=DEFAULT_CFG, help='demo_runner.yaml (읽기만)')
    ap.add_argument('--pose-topic', help='EKF odom (기본: demo_runner.yaml pose_topic)')
    ap.add_argument('--raw-odom-topic', default='/odom', help='바퀴 odom (비교용, none 이면 안 씀)')
    ap.add_argument('--cmd-vel-topic')
    ap.add_argument('--cmd-type', choices=['auto', 'twist', 'stamped'], default='auto', help='cmd_vel 형식 (auto = 받는 쪽을 보고)')
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--imu-topic', help='기본: sensor_msgs/Imu 토픽 자동 찾기, none = 안 씀')
    ap.add_argument('--lidar-x', type=float, default=0.103, help='laser_link 가 base_link 앞 (m, lidar_align.yaml lidar_offset_x_m)')
    ap.add_argument('--half-w', type=float, default=0.16, help='앞 통로 반폭 (몸 반폭 0.11 + 5 cm)')
    ap.add_argument('--clear-m', type=float, default=0.35, help='진행 방향 이 안에 점 = 정지 (+ 지금 속도 예상 정지 거리)')
    ap.add_argument('--rot-clear-m', type=float, default=0.25, help='회전: 몸 가운데 이 반지름 안에 점 = 정지 (몸 회전 반지름 0.195 + 여유)')
    ap.add_argument('--max-travel', type=float, default=1.0, help='시도 하나 최대 이동 (m, 1.0 넘게는 안 됨)')
    ap.add_argument('--speeds', default='0.12,0.2,0.3,0.4')
    ap.add_argument('--accels', default='0.5,0.2')
    ap.add_argument('--cruise-speeds', default='0.05,0.08,0.10', help='speed 모드: 낮은 속도 순항·정지')
    ap.add_argument('--straight-m', type=float, default=0.8)
    ap.add_argument('--rot-w', type=float, default=0.5)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--arc-speeds', default='0.10,0.15,0.25,0.40', help='arc: 직진 속도들 (m/s)')
    ap.add_argument('--arc-rates', default='0.15,0.3,0.6', help='arc: 회전 명령들 (rad/s, 좌우 둘 다)')
    ap.add_argument('--arc-m', type=float, default=0.30, help='arc: 한 번에 갈 odom 길 (m)')
    ap.add_argument('--return', dest='return_mode', choices=['turn', 'manual'], default='turn',
                    help='직진 시도 뒤 되돌아오기: turn = 180° 돌아 앞으로 (후진 없음), manual = 사람이 옮기고 Enter')
    ap.add_argument('--no-pause', action='store_true', help='시도마다 Enter 묻지 않음')
    ap.add_argument('--out', default='~/ts_demo/logs/self_measure')
    args = ap.parse_args()
    args.max_travel = min(args.max_travel, 1.0)
    if args.raw_odom_topic == 'none':
        args.raw_odom_topic = None

    if args.mode == 'selftest':
        print('selftest (ROS 없음):')
        ok = selftest()
        print('가짜 로봇 전체 흐름:')
        args.fake, args.no_pause = True, True
        P = make_params(args)
        io = FakeIO(P)
        res = Trials(io, P, args, lambda s: None).run(build_plan('all', args))
        ok2 = fake_check(res, P)
        print('selftest %s' % ('통과' if ok and ok2 else '실패'))
        sys.exit(0 if ok and ok2 else 1)

    P = make_params(args)
    mode = 'all' if args.mode == 'plan' else args.mode
    plan = [] if mode == 'reach-log' else build_plan(mode, args)
    print('LIMO 스스로 재기: %s' % args.mode)
    print('  토픽: 자세 %s, 바퀴 odom %s, cmd %s, 라이다 %s, IMU %s' % (P['pose_topic'], P['raw_odom_topic'], P['cmd_vel_topic'], P['scan_topic'],
                                                             P['imu_topic'] or '자동'))
    print('  안전: 앞 %.2f m + 예상 정지 거리, 회전 반경 %.2f m, 시도당 최대 %.2f m, 후진 없음, 되돌아오기 %s' % (
        P['clear_m'], P['rot_clear_m'], P['max_travel'], args.return_mode))
    for ln in describe_plan(plan, P):
        print(ln)
    if args.dry_run or args.mode == 'plan':
        print('(--dry-run: 계획만. ROS 연결·바퀴 명령 없음)')
        return
    if args.domain_id is not None:
        os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    moving = mode != 'reach-log'
    if moving and not args.fake and not args.i_am_next_to_robot:
        print('바퀴를 움직이는 측정입니다. 리드가 LIMO 옆에 있을 때 --i-am-next-to-robot 을 붙여 다시 실행하세요.')
        sys.exit(2)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    out_dir = os.path.join(os.path.expanduser(args.out), stamp + ('_fake' if args.fake else ''))
    os.makedirs(out_dir, exist_ok=True)
    logf = open(os.path.join(out_dir, 'log.txt'), 'a')

    def log(s):
        print(s)
        logf.write(s + '\n')
        logf.flush()

    try:
        io = FakeIO(P) if args.fake else RosIO(P, live=moving, use_sim_time=args.use_sim_time, cmd_type=args.cmd_type)
    except Abort as e:
        log('멈춤: %s' % e)
        sys.exit(1)
    mover = Mover(io, P, log)

    def on_term(sig, frm):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        if mode == 'reach-log':
            t0 = time.time()
            while io.get('pose') is None and time.time() - t0 < 5:
                time.sleep(0.1)
            reach_log(io, P, args, log, out_dir)
            return
        t0 = time.time()
        while time.time() - t0 < 5 and (io.get('pose') is None or io.get('scan') is None):
            io.sleep(0.1)
        if io.get('pose') is None or io.get('scan') is None:
            raise Abort('자세(%s) 나 라이다(%s) 를 못 받음 (ROS_DOMAIN_ID·토픽 확인)' % (P['pose_topic'], P['scan_topic']))
        log('  IMU: %s, cmd_vel 형식: %s' % (io.imu_topic, 'TwistStamped' if io.stamped else 'Twist'))
        pts = mover.points()
        log('  지금 앞 통로 %.2f m, 가장 가까운 점 %.2f m' % (front_clearance(pts, P['body_front'], P['half_w']), rotate_clearance(pts)))
        if not args.fake and not args.no_pause:
            if input('위 계획대로 LIMO 를 움직입니다. 주변을 비우고 "yes" 입력: ').strip() != 'yes':
                print('취소')
                return
        tr = Trials(io, P, args, log)
        res = tr.run(plan)
        info = {}
        lines, sug = summarize(res, P, info)
        log('\n==== 요약 ====')
        for ln in lines:
            log(ln)
        log('\n==== demo_runner.yaml 제안 값 (자동으로 고치지 않음, 리드가 확인 후 직접) ====')
        for k, v in sug.items():
            cur = P['runner'].get(k.split(' ')[0])
            log('  %-45s %s   (지금 %s)' % (k, v, '-' if cur is None else cur))
        if not sug:
            log('  (제안할 값 없음: 측정이 모자람)')
        out = {'when': stamp, 'mode': args.mode, 'fake': args.fake, 'params': {k: v for k, v in P.items() if k != 'runner'},
               'runner_now': P['runner'], 'imu_topic': io.imu_topic, 'results': res, 'derived': info, 'suggest': sug}
        try:
            import yaml
            with open(os.path.join(out_dir, 'result.yaml'), 'w') as f:
                yaml.safe_dump(pyf(out), f, allow_unicode=True, sort_keys=False)
        except ImportError:
            pass
        with open(os.path.join(out_dir, 'result.json'), 'w') as f:
            json.dump(pyf(out), f, ensure_ascii=False, indent=1)
        with open(os.path.join(out_dir, 'raw_series.json'), 'w') as f:
            json.dump(pyf(tr.raw), f)
        log('\n결과: %s/result.yaml (원자료 raw_series.json)' % out_dir)
        if args.fake:
            log('가짜 참값과 비교: %s' % ('맞음' if fake_check(res, P) else '어긋남'))
    except (KeyboardInterrupt, Abort, Exception) as e:
        mover.halt(20)
        if isinstance(e, KeyboardInterrupt):
            log('\nCtrl-C: 바퀴 0 보냄')
        else:
            log('\n멈춤: %s: %s (바퀴 0 보냄)' % (type(e).__name__, e))
            if not isinstance(e, Abort):
                import traceback
                traceback.print_exc()
    finally:
        if moving:
            mover.halt(10)
        io.close()
        logf.close()


if __name__ == '__main__':
    main()
