#!/usr/bin/env python3
"""어디서 출발해도 위치 찾기 — 전역 스캔 맞추기 (ROS 와 상관없는 순수 계산, 11/18).

방법: 제자리에서 돌며 모은 라이다 점(출발 자세 기준 2D)을 벽만 있는 정적 지도에 통째로 맞춘다.
  1. 굵게: 지도 빈 곳 전체(5 cm 격자) x 방향 전체(2도) 를 다 해 본다 (거리장 점수 = 점이 벽 가까이 떨어질수록 큼).
  2. 점수 상위 후보 여러 개 (서로 30 cm·20도 넘게 다른 것) 를 가늘게(1 cm, 0.5도) 다듬는다.
  3. 벽만으로는 구분이 안 되는 후보가 남는다 (직사각형 방은 180도 돌린 자세가 똑같이 맞음).
     그래서 물체 지도(식기함·식탁 다리 위치)를 약한 단서로 쓴다: 후보 자세로 본 다리 후보가 저장된 다리 근처(45 cm 안,
     30 cm 옮긴 것까지 허용)에 몇 개 떨어지는지. 벽 점수가 비슷한(90 % 이상) 후보 중 이 점수가 가장 큰 것.
결과 자세로 AMCL 에 /initialpose 를 주고, AMCL 이 벽 지도로 계속 따라간다 (global_localizer.py).
"""
import math

import numpy as np
from scipy import ndimage


def load_map(yaml_path):
    import yaml
    import os
    y = yaml.safe_load(open(yaml_path))
    img_path = os.path.join(os.path.dirname(yaml_path), y['image'])
    with open(img_path, 'rb') as f:
        data = f.read()
    # P5 헤더
    parts, idx = [], 0
    while len(parts) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] != b'\n':
                idx += 1
            continue
        s = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        parts.append(data[s:idx])
    idx += 1
    W, H = int(parts[1]), int(parts[2])
    img = np.frombuffer(data[idx:idx + W * H], np.uint8).reshape(H, W)[::-1]   # 행 0 = y 작은 쪽
    occ = img < 100
    free = img > 250
    return {'occ': occ, 'free': free, 'res': float(y['resolution']), 'origin': (float(y['origin'][0]), float(y['origin'][1]))}


class GlobalMatcher:
    def __init__(self, m, coarse=0.05, sigma_c=0.08, sigma_f=0.03, wall_clear=0.15):
        self.m = m
        res = m['res']
        self.res = res
        self.ox, self.oy = m['origin']
        self.dist = ndimage.distance_transform_edt(~m['occ']) * res          # 가장 가까운 벽까지 (m)
        H, W = self.dist.shape
        # 굵은 격자: 블록 최소값
        k = int(round(coarse / res))
        self.k = k
        Hc, Wc = H // k, W // k
        dc = self.dist[:Hc * k, :Wc * k].reshape(Hc, k, Wc, k).min(axis=(1, 3))
        self.lf_c = np.exp(-dc ** 2 / (2 * sigma_c ** 2)).astype(np.float32)
        fr = m['free'][:Hc * k, :Wc * k].reshape(Hc, k, Wc, k).all(axis=(1, 3))
        self.cand_c = fr & (dc >= wall_clear)
        self.coarse = k * res            # 실제 굵은 칸 크기 (해상도의 정수배)
        self.lf_f = np.exp(-self.dist ** 2 / (2 * sigma_f ** 2))
        self.sigma_f = sigma_f

    # ---- 점수
    def fine_score(self, pts, poses):
        """poses (K,3) -> 각 자세의 평균 거리장 점수 (가는 격자, 바깥 0)."""
        out = np.zeros(len(poses))
        H, W = self.lf_f.shape
        for n, (x, y, th) in enumerate(poses):
            c, s = math.cos(th), math.sin(th)
            wx = x + c * pts[:, 0] - s * pts[:, 1]
            wy = y + s * pts[:, 0] + c * pts[:, 1]
            i = np.floor((wx - self.ox) / self.res).astype(int)
            j = np.floor((wy - self.oy) / self.res).astype(int)
            ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
            v = np.zeros(len(pts))
            v[ok] = self.lf_f[j[ok], i[ok]]
            out[n] = v.mean()
        return out

    def inlier_ratio(self, pts, pose, tol=0.05, objects=None, models=None, grow=0.45):
        """벽 tol 안에 떨어지는 점 비율. objects 를 주면 식탁·식기함 자리(grow 만큼 넓힌 판) 안 점은 세지 않는다
        (11/18 (3): 치마 식탁 옆면이 라이다에 길게 보여 벽 비율이 떨어지는 것을 '위치 틀림' 으로 보지 않게)."""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        wx = x + c * pts[:, 0] - s * pts[:, 1]
        wy = y + s * pts[:, 0] + c * pts[:, 1]
        if objects and models and len(pts):
            keep = np.ones(len(pts), bool)
            for o in objects.values():
                m = models[o['model']]
                oc, os_ = math.cos(math.radians(o['pose'][2])), math.sin(math.radians(o['pose'][2]))
                dx, dy = wx - o['pose'][0], wy - o['pose'][1]
                lx, ly = oc * dx + os_ * dy, -os_ * dx + oc * dy
                keep &= ~((np.abs(lx) < m['size'][0] / 2 + grow) & (np.abs(ly) < m['size'][1] / 2 + grow))
            if keep.sum() >= 20:
                wx, wy, pts = wx[keep], wy[keep], pts[keep]
        H, W = self.dist.shape
        i = np.floor((wx - self.ox) / self.res).astype(int)
        j = np.floor((wy - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
        d = np.full(len(pts), 9.0)
        d[ok] = self.dist[j[ok], i[ok]]
        return float(np.mean(d < tol))

    # ---- 전역 찾기
    def search(self, pts, yaw_step_deg=2.0, max_pts=300, keep=0.8, max_cands=8, voxel=0.08):
        """pts (N,2) = 출발 자세(로봇 몸) 기준 점. 반환 후보 목록 [{'pose': (x, y, th), 'score': 가는 점수}] (점수 큰 순)."""
        # 굵게 쓸 점: 복셀로 줄임
        q = np.unique(np.floor(pts / voxel).astype(np.int64), axis=0, return_index=True)[1]
        pc = pts[np.sort(q)]
        if len(pc) > max_pts:
            pc = pc[np.random.default_rng(0).choice(len(pc), max_pts, replace=False)]
        Hc, Wc = self.lf_c.shape
        rmax = float(np.max(np.linalg.norm(pc, axis=1))) + 0.1
        pad = int(math.ceil(rmax / self.coarse)) + 2
        lfp = np.zeros((Hc + 2 * pad, Wc + 2 * pad), np.float32)
        lfp[pad:pad + Hc, pad:pad + Wc] = self.lf_c
        yaws = np.radians(np.arange(0.0, 360.0, yaw_step_deg))
        vol = np.zeros((len(yaws), Hc, Wc), np.float32)
        # 굵은 격자 칸 가운데 = 칸 시작 + coarse/2 -> 점의 칸 차이
        for a, th in enumerate(yaws):
            c, s = math.cos(th), math.sin(th)
            dx = np.round((c * pc[:, 0] - s * pc[:, 1]) / self.coarse).astype(int)
            dy = np.round((s * pc[:, 0] + c * pc[:, 1]) / self.coarse).astype(int)
            S = vol[a]
            for ddx, ddy in zip(dx, dy):
                S += lfp[pad + ddy:pad + ddy + Hc, pad + ddx:pad + ddx + Wc]
        vol /= len(pc)
        vol[:, ~self.cand_c] = 0.0
        # 후보 고르기 (비최대 억제)
        cands = []
        flat = vol.copy()
        best = float(flat.max())
        r_cells = int(round(0.3 / self.coarse))
        r_yaw = int(round(20 / yaw_step_deg))
        while len(cands) < max_cands:
            a, j, i = np.unravel_index(int(np.argmax(flat)), flat.shape)
            sc = float(flat[a, j, i])
            if sc < keep * best or sc <= 0:
                break
            x = self.ox + (i * self.k + self.k / 2.0) * self.res
            y = self.oy + (j * self.k + self.k / 2.0) * self.res
            cands.append({'pose': (x, y, float(yaws[a])), 'coarse': sc})
            for da in range(-r_yaw, r_yaw + 1):
                flat[(a + da) % len(yaws), max(0, j - r_cells):j + r_cells + 1, max(0, i - r_cells):i + r_cells + 1] = 0.0
        # 가늘게 다듬기 (모든 점 사용, 최대 1500)
        pf = pts if len(pts) <= 1500 else pts[np.random.default_rng(1).choice(len(pts), 1500, replace=False)]
        for cd in cands:
            p = np.array(cd['pose'])
            for (span, step, aspan, astep) in ((0.06, 0.02, 3.0, 1.0), (0.02, 0.005, 1.0, 0.25)):
                g = np.arange(-span, span + 1e-9, step)
                ga = np.radians(np.arange(-aspan, aspan + 1e-9, astep))
                P = np.array([(p[0] + u, p[1] + v, p[2] + w) for u in g for v in g for w in ga])
                sc = self.fine_score(pf, P)
                p = P[int(np.argmax(sc))]
            cd['pose'] = (float(p[0]), float(p[1]), math.atan2(math.sin(p[2]), math.cos(p[2])))
            cd['score'] = float(self.fine_score(pf, [p])[0])
            cd['inlier'] = self.inlier_ratio(pf, p)
        cands.sort(key=lambda c: -c['score'])
        return cands


def semantic_score(pose, legs_local, objects, models, gate=0.45):
    """후보 자세로 본 다리 후보가 물체 지도의 다리 근처에 떨어지는 정도. 반환 (점수, 맞은 수)."""
    if legs_local is None or len(legs_local) == 0:
        return 0.0, 0
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    L = np.stack([x + c * legs_local[:, 0] - s * legs_local[:, 1], y + s * legs_local[:, 0] + c * legs_local[:, 1]], axis=1)
    exp_legs = []
    for o in objects.values():
        m = models[o['model']]
        ox, oy, oyaw = o['pose'][0], o['pose'][1], math.radians(o['pose'][2])
        cc, ss = math.cos(oyaw), math.sin(oyaw)
        for lx, ly in m['legs']:
            exp_legs.append((ox + cc * lx - ss * ly, oy + ss * lx + cc * ly))
    E = np.array(exp_legs)
    d = np.min(np.linalg.norm(L[:, None, :] - E[None, :, :], axis=2), axis=1)
    hit = d < gate
    return float(np.sum(np.exp(-d[hit] ** 2 / (2 * 0.2 ** 2)))), int(np.sum(hit))


def skirt_cue(pose, pts_local, objects, models):
    """치마 식탁 단서 (11/18 (3)): 후보 자세로 본 점 중 치마 물체 자리(30 cm 옮김까지) 근처 비율 x 4 (다리 점수와 비슷한 크기)."""
    if pts_local is None or len(pts_local) == 0 or not any(models[o['model']].get('skirt') for o in objects.values()):
        return 0.0
    import sys
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'semantic_map'))
    import semmap_core as C
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    P = pts_local[::max(1, len(pts_local) // 600)]
    W = np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]], axis=1)
    return 4.0 * C.skirt_cue_score(W, objects, models) / len(W)


def choose(cands, legs_local, objects, models, wall_keep=0.9, pts_local=None):
    """벽 점수가 최선의 wall_keep 이상인 후보 중 물체 단서 점수가 가장 큰 것. 반환 (후보, 설명 dict).
    물체 단서 = 다리(식기함 종이컵) + 치마 식탁 자리 근처 점 비율 (pts_local 을 줄 때)."""
    if not cands:
        return None, {'reason': 'no candidate'}
    best = cands[0]['score']
    pool = [c for c in cands if c['score'] >= wall_keep * best]
    for c in pool:
        c['sem'], c['sem_hits'] = semantic_score(c['pose'], legs_local, objects, models) if objects else (0.0, 0)
        if objects:
            c['sem'] += skirt_cue(c['pose'], pts_local, objects, models)
    pool.sort(key=lambda c: (-c['sem'], -c['score']))
    ch = pool[0]
    amb = len(pool) > 1 and pool[1]['sem'] >= 0.8 * ch['sem'] and \
        math.dist(pool[1]['pose'][:2], ch['pose'][:2]) > 0.3
    return ch, {'n_pool': len(pool), 'ambiguous': bool(amb), 'pool': [(round(c['pose'][0], 3), round(c['pose'][1], 3),
                                                                      round(math.degrees(c['pose'][2]), 1), round(c['score'], 3),
                                                                      round(c.get('sem', 0.0), 2)) for c in pool]}
