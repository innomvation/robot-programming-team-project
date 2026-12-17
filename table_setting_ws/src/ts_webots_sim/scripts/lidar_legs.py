#!/usr/bin/env python3
"""라이다 다리(종이컵) 찾기·정합 계산 — 실물형 모드(SCEN_REAL=1) 마지막 주차용.

~/rpt-aruco (브랜치 feature/aruco-align, 97799d2 위 미커밋) table_setting_ws/src/ts_navigation/scripts/lidar_align.py 의
순수 계산 함수(scan_points, circle_center, detect_legs, fit_rigid, estimate_pose)를 그대로 옮겼다 (그 브랜치는 읽기만 함).
설정 값은 같은 곳의 config/lidar_align.yaml / DEFAULTS. 바퀴 움직이기(AlignController)는 실행기(scenario_runner.py)가 같은 제한 값으로 한다.
"""
import math

import numpy as np

CFG = {   # lidar_align.py DEFAULTS + config/lidar_align.yaml (sim 묶음). leg_radius 만 시뮬 다리 값
    'lidar_offset_x_m': 0.103, 'lidar_offset_y_m': 0.0, 'lidar_yaw_deg': 0.0,
    'max_range_m': 1.5, 'teach_range_m': 1.0, 'jump_m': 0.04,
    'leg_min_width_m': 0.015, 'leg_max_width_m': 0.12, 'leg_min_points': 3,
    'leg_radius_m': 0.035, 'match_tol_m': 0.03, 'max_offset_m': 0.30, 'max_offset_deg': 35.0,
    'max_linear': 0.03, 'max_angular': 0.15, 'max_fwd_m': 0.08, 'max_side_m': 0.08, 'max_turn_deg': 15.0,
    'tol_xy_m': 0.01, 'tol_side_m': 0.01, 'tol_yaw_deg': 1.0, 'time_limit_s': 45.0, 'max_rounds': 3,
    'side_alpha_deg': 14.0, 'check_frames': 8, 'fov_deg': 110.0,
}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_points(ranges, angle_min, angle_inc, cfg, range_min=0.05):
    """LaserScan -> (빔 번호, base_link 점 (N,2), 거리). 유효한 점만."""
    r = np.asarray(ranges, dtype=np.float64)
    idx = np.arange(len(r))
    ok = np.isfinite(r) & (r > range_min) & (r <= float(cfg['max_range_m']) + 0.3)
    a = angle_min + angle_inc * idx + math.radians(cfg['lidar_yaw_deg'])
    pts = np.stack([cfg['lidar_offset_x_m'] + r * np.cos(a), cfg['lidar_offset_y_m'] + r * np.sin(a)], axis=1)
    return idx[ok], pts[ok], r[ok], r


def circle_center(p, radius, sensor):
    """반지름을 아는 원을 점들에 맞춘 중심 (가우스-뉴턴). 점은 원의 라이다 쪽 호."""
    cen = p.mean(axis=0)
    u = cen - sensor
    u /= max(1e-9, np.linalg.norm(u))
    c = cen + u * radius * 0.6
    for _ in range(8):
        d = p - c
        n = np.linalg.norm(d, axis=1)
        n = np.where(n < 1e-9, 1e-9, n)
        res = n - radius
        J = -d / n[:, None]
        step, *_ = np.linalg.lstsq(J, -res, rcond=None)
        c = c + step
        if np.linalg.norm(step) < 1e-5:
            break
    if not np.all(np.isfinite(c)) or np.linalg.norm(c - cen) > 2 * radius or np.dot(c - cen, u) < 0:
        c = cen + u * radius * 0.6     # 점이 너무 적거나 이상하면 가운데에서 바깥쪽으로 조금
    return c


def detect_legs(ranges, angle_min, angle_inc, cfg):
    """다리 후보 중심들 (N,2) base_link 와 각 묶음 정보."""
    bidx, pts, rr, rall = scan_points(ranges, angle_min, angle_inc, cfg)
    if len(bidx) == 0:
        return np.zeros((0, 2)), []
    sensor = np.array([cfg['lidar_offset_x_m'], cfg['lidar_offset_y_m']])
    segs, start = [], 0
    for i in range(1, len(bidx) + 1):
        if i == len(bidx) or bidx[i] - bidx[i - 1] > 2 or abs(rr[i] - rr[i - 1]) > cfg['jump_m']:
            segs.append((start, i))
            start = i
    n_all = len(rall)
    out, info = [], []
    for s, e in segs:
        if e - s < int(cfg['leg_min_points']):
            continue
        p = pts[s:e]
        width = float(np.linalg.norm(p[-1] - p[0]))
        if not (cfg['leg_min_width_m'] <= width <= cfg['leg_max_width_m']):
            continue
        rmean = float(rr[s:e].mean())
        if rmean > cfg['max_range_m']:
            continue
        # 양옆 빔이 둘 다 더 가까우면 다른 물체 사이 틈으로 보이는 뒤쪽(벽 등)이다 -> 버린다.
        # 한쪽만 가까우면 다리 일부가 가려진 것: 남은 호에 반지름을 아는 원을 맞추므로 쓴다.
        closer = 0
        for nb in (bidx[s] - 1, bidx[e - 1] + 1):
            if 0 <= nb < n_all and np.isfinite(rall[nb]) and rall[nb] < rmean - cfg['jump_m']:
                closer += 1
        if closer == 2:
            continue
        c = circle_center(p, float(cfg['leg_radius_m']), sensor)
        out.append(c)
        info.append({'n': int(e - s), 'width_m': round(width, 3), 'range_m': round(rmean, 3)})
    return (np.array(out) if out else np.zeros((0, 2))), info


def fit_rigid(q, p):
    """p ≈ R(th) q + t 인 (t, th). q = 지금 LIMO 기준 다리, p = 가르친 자리 기준 다리
    -> t = 가르친 자리에서 본 지금 LIMO 위치, th = 지금 LIMO 방향."""
    qc, pc = q.mean(axis=0), p.mean(axis=0)
    a, b = q - qc, p - pc
    th = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])), float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])))
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = pc - R @ qc
    return t, th, R


def estimate_pose(taught, cand, cfg, prior=None):
    """가르친 다리(taught, 가르친 자리 기준)와 지금 다리 후보(cand, 지금 LIMO 기준)를 짝지어 자세를 낸다.
    두 다리 사이 거리가 같은 짝(가르친 i,j ↔ 지금 a,b) 마다 강체 정합 -> 나머지 다리도 가까우면 짝에 넣어 다시 정합.
    가장 많은 다리가 맞고, 잔차가 작고, (같으면) 이전 해에 가까운 해를 고른다. 없으면 None."""
    T, C = np.asarray(taught, float), np.asarray(cand, float)
    if len(T) < 2 or len(C) < 2:
        return None
    tol = float(cfg['match_tol_m'])
    best = None
    for i in range(len(T)):
        for j in range(i + 1, len(T)):
            dT = np.linalg.norm(T[i] - T[j])
            for a in range(len(C)):
                for b in range(len(C)):
                    if a == b or abs(np.linalg.norm(C[a] - C[b]) - dT) > 1.5 * tol:
                        continue
                    t, th, R = fit_rigid(C[[a, b]], T[[i, j]])
                    if np.linalg.norm(t) > cfg['max_offset_m'] or abs(math.degrees(th)) > cfg['max_offset_deg']:
                        continue
                    Cw = C @ R.T + t
                    pairs, used = [], set()
                    for ti in range(len(T)):
                        d = np.linalg.norm(Cw - T[ti], axis=1)
                        k = int(np.argmin(d))
                        if d[k] < tol and k not in used:
                            pairs.append((ti, k))
                            used.add(k)
                    if len(pairs) < 2:
                        continue
                    ti_, ci_ = zip(*pairs)
                    t, th, R = fit_rigid(C[list(ci_)], T[list(ti_)])
                    rms = float(np.sqrt(np.mean(np.sum((C[list(ci_)] @ R.T + t - T[list(ti_)]) ** 2, axis=1))))
                    pen = rms
                    if prior is not None:
                        pen += 0.05 * (np.linalg.norm(t - prior[:2]) + 0.2 * abs(wrap(th - prior[2])))
                    key = (-len(pairs), pen)
                    if best is None or key < best[0]:
                        best = (key, np.array([t[0], t[1], th]), pairs, rms)
    if best is None:
        return None
    return {'pose': best[1], 'pairs': best[2], 'rms': best[3]}


