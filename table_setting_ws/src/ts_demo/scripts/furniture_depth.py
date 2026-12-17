#!/usr/bin/env python3
"""몸통 깊이 카메라 한 장으로 '윗면이 약 16 cm 인 낮은 판'(식기함·식탁 후보)을 찾고 크기를 잰다. ROS 없음 (numpy + OpenCV).

왜 윗면 평면을 바로 맞추지 않나: 몸통 카메라 높이는 바닥에서 약 0.175 m (시뮬, 실물 사진도 거의 같은 높이) 이고 판 윗면은
0.162~0.167 m 라서 윗면은 거의 옆에서 스치듯 보인다 (가까이서만 몇 줄). 그래서 이 모듈은 '윗면 높이 띠'(바닥에서 0.115~0.18 m)
에 들어오는 점 = 판의 앞 옆면(두께)과 보이는 윗면 조각을 바닥 위에 내려 찍고, 그 모양에서 직사각형을 맞춘다.
- 한 옆면만 보이면 그 변의 길이만 알고 (양 끝이 '진짜 끝'인지 따로 검사), 다른 변(깊이 방향)은 모름.
- 모서리 쪽에서 두 옆면이 보이면 두 변 다 잴 수 있다.
- 끝 검사: 끝 점 바로 바깥 픽셀의 깊이가 더 멀면(배경) 진짜 끝, 더 가까우면 다른 물체에 가려짐, 화면 끝이면 잘림.

추가 단서: 다리 띠(0.015~0.08 m)의 점 덩어리 수(종이컵 다리 / 막힌 옆면), 판 위로 솟은 물건(식기) 점 수·높이, 윗면 높이 추정.
바닥 평면은 매 장 깊이에서 다시 맞춘다 (카메라가 1~2° 기울어도 3 m 앞 높이가 5~10 cm 틀어지기 때문).

좌표: base_link (x 앞, y 왼쪽, z 위). 입력 T_base_cam = 광학 좌표(z 앞, x 오른쪽, y 아래) -> base_link 4x4.
"""
import math

import cv2
import numpy as np

SPEC = {'holder': (0.60, 0.40), 'table': (0.65, 0.61)}
TOP_H = {'holder': 0.167, 'table': 0.162}

# 시뮬 LIMO (webots_ros2_limo robot_launch.py + limo_sensors.py): camera_color_optical_frame 위치, base_link 는 바닥 위 0.145 m
DEFAULT_T_BASE_CAM = np.array([[0.0, 0.0, 1.0, 0.096],
                               [-1.0, 0.0, 0.0, -0.015],
                               [0.0, -1.0, 0.0, 0.030],
                               [0.0, 0.0, 0.0, 1.0]])
DEFAULT_FLOOR_Z = -0.145
DEFAULT_K = (490.8955383300781, 490.8955383300781, 317.5404357910156, 217.3939208984375)

P = dict(
    stride=2,            # 픽셀 건너뛰기
    max_range=3.0,
    band=(0.115, 0.185),  # 윗면 높이 띠 (바닥 기준 m)
    low=(0.015, 0.08),   # 다리 띠
    cell=0.02,           # 바닥 격자 (m)
    min_pts=25,
    floor_tol=0.012,
    sigma=0.02,          # 변 길이 오차 (m) - 분류 확률 (시뮬 잰 변 중앙 오차 0.3 cm, 실물은 다시 잴 것)
    min_side=0.10,       # 이보다 짧게 보인 축은 '안 보임'
    end_pad=0.0055,     # 진짜 끝(bounded) 하나마다 더하는 길이 (m)
    solid_penalty=0.15, # 밑이 막힌 후보의 식기함·식탁 점수 배수 (다리 있는 가구를 기대)
    rgb_thr=45.0,        # 판 색과 같다고 볼 BGR 차이 합
    rgb_max_ext=0.15,    # 색으로 늘릴 수 있는 최대 길이 (m)
)


def backproject(depth_m, K, stride):
    fx, fy, cx, cy = K
    h, w = depth_m.shape
    vs, us = np.mgrid[0:h:stride, 0:w:stride]
    z = depth_m[::stride, ::stride]
    ok = np.isfinite(z) & (z > 0.05)
    z, us, vs = z[ok], us[ok], vs[ok]
    pts = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], axis=1)
    return pts, us, vs


def fit_floor(pb, floor_z, tol, iters=120, rng=None):
    """바닥 평면 RANSAC. 반환 (n(위쪽 단위벡터), d) 로 높이 = n.p + d. 실패하면 이름값."""
    rng = rng or np.random.default_rng(0)
    cand = pb[(pb[:, 2] < floor_z + 0.06) & (pb[:, 2] > floor_z - 0.08) & (pb[:, 0] < 2.5)]
    nominal = (np.array([0.0, 0.0, 1.0]), -floor_z)
    if len(cand) < 200:
        return nominal, 0
    best, best_n = nominal, 0
    for _ in range(iters):
        s = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n = n / nn
        if n[2] < 0:
            n = -n
        if n[2] < math.cos(math.radians(8)):
            continue
        d = -n @ s[0]
        k = int((np.abs(cand @ n + d) < tol).sum())
        if k > best_n:
            best, best_n = (n, d), k
    if best_n < 150:
        return nominal, best_n
    n, d = best
    inl = cand[np.abs(cand @ n + d) < tol]
    c = inl.mean(0)
    _, _, vt = np.linalg.svd(inl - c, full_matrices=False)
    n = vt[2] if vt[2][2] > 0 else -vt[2]
    return (n, -n @ c), best_n


def _components(xy, cell, min_pts, grow=3):
    if len(xy) == 0:
        return []
    ij = np.floor(xy / cell).astype(int)
    lo = ij.min(0)
    ij -= lo
    shp = ij.max(0) + 1
    if shp[0] * shp[1] > 4_000_000:
        return []
    grid = np.zeros((shp[0] + 2, shp[1] + 2), np.uint8)
    grid[ij[:, 0] + 1, ij[:, 1] + 1] = 1
    grid = cv2.dilate(grid, np.ones((grow, grow), np.uint8))
    n, lab = cv2.connectedComponents(grid, connectivity=8)
    ids = lab[ij[:, 0] + 1, ij[:, 1] + 1]
    out = []
    for k in range(1, n):
        m = ids == k
        if m.sum() >= min_pts:
            out.append(np.nonzero(m)[0])
    return out


def fit_orientation(q, tol=0.02):
    """직사각형 방향: 점이 네 변(1~99 % 범위 끝) 가까이에 가장 많이 몰리는 방향 (옆면이 주로 보이므로).
    최소 넓이 직사각형은 L 자 + 윗면 조각에서 대각선으로 기울 때가 있어 쓰지 않는다. 반환 (각, 가운데, (길이1, 길이2))."""
    m = q.mean(0)
    d = q - m

    def score(a):
        e1 = np.array([math.cos(a), math.sin(a)])
        s1, s2 = d @ e1, d @ np.array([-e1[1], e1[0]])
        l1, h1 = np.percentile(s1, [1, 99])
        l2, h2 = np.percentile(s2, [1, 99])
        near = (np.minimum(np.abs(s1 - l1), np.abs(s1 - h1)) < tol) | (np.minimum(np.abs(s2 - l2), np.abs(s2 - h2)) < tol)
        return near.sum() - 0.5 * len(q) * (h1 - l1) * (h2 - l2), (l1, h1, l2, h2)
    best = max(((score(a)[0], a) for a in np.radians(np.arange(0, 90, 3.0))))
    a0 = best[1]
    best = max(((score(a)[0], a) for a in a0 + np.radians(np.arange(-3, 3.01, 0.5))))
    a = best[1]
    l1, h1, l2, h2 = score(a)[1]
    e1 = np.array([math.cos(a), math.sin(a)])
    e2 = np.array([-e1[1], e1[0]])
    c = m + e1 * (l1 + h1) / 2 + e2 * (l2 + h2) / 2
    return a, c, (h1 - l1, h2 - l2)


class FrameGeom:
    """한 장의 점 구름 + 투영 도우미."""

    def __init__(self, depth_m, K, T_base_cam, floor_z, params):
        self.K, self.T, self.p = K, T_base_cam, params
        self.depth = depth_m
        self.h, self.w = depth_m.shape
        pc, self.us, self.vs = backproject(depth_m, K, params['stride'])
        self.pb = pc @ T_base_cam[:3, :3].T + T_base_cam[:3, 3]
        self.rng_cam = pc[:, 2]
        (self.n, self.d), self.floor_inliers = fit_floor(self.pb, floor_z, params['floor_tol'])
        self.hgt = self.pb @ self.n + self.d
        # 바닥 위 2D 좌표: 바닥 평면에 내린 점의 base x, y
        self.xy = (self.pb - np.outer(self.hgt, self.n))[:, :2]
        self.Tinv = np.linalg.inv(T_base_cam)

    def to_floor3d(self, xy, h):
        """바닥 2D 점 + 높이 -> base_link 3D."""
        xy = np.atleast_2d(xy)
        z0 = -(self.d + self.n[0] * xy[:, 0] + self.n[1] * xy[:, 1]) / self.n[2]
        p = np.column_stack([xy, z0])
        return p + np.outer(np.full(len(p), h), self.n)

    def project(self, pb):
        pc = np.atleast_2d(pb) @ self.Tinv[:3, :3].T + self.Tinv[:3, 3]
        fx, fy, cx, cy = self.K
        z = pc[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            return np.column_stack([fx * pc[:, 0] / z + cx, fy * pc[:, 1] / z + cy]), z


def end_state(fg, xy_end, outward, h_top, ref_range):
    """끝 점 바깥 3~12 cm 의 '빈 공간 검사': 그 자리(판 옆면 높이)를 지나는 카메라 빛이 그 점보다 멀리서 끝나면 비어 있음.
    반환 'bounded'(진짜 끝) / 'clipped'(화면·깊이 범위 밖) / 'occluded'(더 가까운 물체에 가려짐) / 'continues'(물체가 더 이어짐)
    / 'unknown'(깊이 없음 등). 판의 깊이 방향 먼 끝은 빛이 판 자체에 막혀 'occluded' 가 되므로 길이를 모른다고 본다."""
    votes = {'free': 0, 'occ': 0, 'cont': 0, 'clip': 0, 'none': 0}
    for dist in (0.03, 0.06, 0.09, 0.12):
        for dh in (0.012, 0.03):
            pb = fg.to_floor3d(xy_end + outward * dist, h_top - dh)
            uv, z = fg.project(pb)
            u, v = uv[0]
            zp = z[0]
            if not (np.isfinite(u) and np.isfinite(v)) or zp <= 0.05:
                votes['clip'] += 1
                continue
            ui, vi = int(round(u)), int(round(v))
            if not (2 <= ui < fg.w - 2 and 2 <= vi < fg.h - 2) or zp > fg.p['max_range']:
                votes['clip'] += 1
                continue
            win = fg.depth[vi - 1:vi + 2, ui - 1:ui + 2].ravel()
            win = win[win > 0]
            tol = 0.03 + 0.01 * zp * zp
            if len(win) == 0:
                # 구멍: 둘레 9x9 에 그 점 근처 깊이(같은 물체)가 있으면 물체 위 구멍, 없으면 범위 밖 배경으로 본다
                big = fg.depth[max(0, vi - 4):vi + 5, max(0, ui - 4):ui + 5].ravel()
                big = big[big > 0]
                if len(big) and np.any(big < zp + tol):
                    votes['cont'] += 1
                else:
                    votes['none'] += 1
                continue
            zm = float(np.median(win))
            if zm > zp + tol:
                votes['free'] += 1
            elif zm < zp - tol:
                votes['occ'] += 1
            else:
                votes['cont'] += 1
    n = sum(votes.values())
    # 깊이 없음: 가까운 물체 옆이면 대개 3 m 너머 배경 (실물 DaBai 는 먼 곳을 0 으로 줌)
    # (구멍은 둘레를 보고 '물체 위 구멍' 이면 이어짐으로 셌다)
    free = votes['free'] + (votes['none'] if ref_range < 2.6 else 0)
    if votes['clip'] >= n / 2:
        return 'clipped'
    if free >= 0.6 * (n - votes['clip']) and votes['cont'] <= 1:
        return 'bounded'
    if votes['cont'] >= votes['occ'] and votes['cont'] > 0:
        return 'continues'
    if votes['occ'] > 0:
        return 'occluded'
    return 'unknown'


def color_extend(fg, rgb, end_pt, outward, h, ref_col, step=0.005):
    """실물 깊이는 검은 판 양 끝 몇 cm 를 잃는다 (11/19 실물 한 장: 컬러 165 px 폭인 판이 깊이에서는 135 px).
    그래서 깊이 끝 -2 cm ~ +rgb_max_ext 사이를 판 옆면 높이로 따라가며 컬러가 가장 크게 바뀌는 곳(판 끝 경계)을 찾는다.
    조건: 경계까지의 색이 판 색과 비슷하고, 경계의 색 차이가 rgb_thr 보다 크고, 늘린 구간의 깊이가 60 % 이상 '없음'.
    아니면 0 (깊이 끝 그대로)."""
    med, thr = ref_col
    ks = np.arange(-0.02, fg.p['rgb_max_ext'] + 1e-9, step)
    pb = fg.to_floor3d(end_pt[None, :] + np.outer(ks, outward), h)
    uv, z = fg.project(pb)
    ok = np.isfinite(uv).all(1) & (z > 0) & (uv[:, 0] >= 1) & (uv[:, 0] < fg.w - 1) & (uv[:, 1] >= 1) & (uv[:, 1] < fg.h - 1)
    if ok.sum() < 6:
        return 0.0
    n = int(np.argmin(ok)) if not ok.all() else len(ok)
    if n < 6:
        return 0.0
    cols = np.array([rgb[int(round(v)) - 1:int(round(v)) + 2, int(round(u)) - 1:int(round(u)) + 2].reshape(-1, 3).mean(0)
                     for u, v in uv[:n]], np.float32)
    grad = np.zeros(n)
    grad[1:-1] = np.abs(cols[2:] - cols[:-2]).sum(1)
    same = np.abs(cols - med).sum(1) <= 1.5 * thr
    best, bk = 0.0, 0
    k0 = int(round(0.02 / step))
    for k in range(k0, n - 1):
        if not same[k0:k].all() if k > k0 else False:
            break
        if grad[k] > best:
            best, bk = grad[k], k
    if best < thr or ks[bk] <= 0:
        return 0.0
    # 늘린 구간의 깊이는 대부분 '없음' 이어야 함 (실물의 끝 빠짐). 깊이가 멀쩡히 배경을 보이면 깊이 끝이 맞는 것.
    seg = uv[k0:bk + 1]
    dz = np.array([fg.depth[int(round(v)), int(round(u))] for u, v in seg])
    if (dz <= 0).mean() < 0.6:
        return 0.0
    return float(ks[bk])


def classify(sides, solid=False):
    """sides = [(축 길이, bounded 여부), (…)] -> 클래스 확률 dict. 잰 변(양 끝 bounded)은 가우스, 안 잰 변은 '이보다 크거나 같다'."""
    sig = P['sigma']
    score = {}
    for cls, (a, b) in SPEC.items():
        best = 0.0
        for dims in ((a, b), (b, a)):
            s = 1.0
            for (ln, bd), d in zip(sides, dims):
                if ln is None:
                    continue
                if bd:
                    s *= math.exp(-0.5 * ((ln - d) / sig) ** 2)
                elif ln > d + 2 * sig:
                    s *= math.exp(-0.5 * ((ln - d) / sig) ** 2)
            best = max(best, s)
        score[cls] = best
    measured = [ln for ln, bd in sides if ln is not None and bd]
    # 'other' 는 '2 시그마 밖' 만큼의 고정 점수: 잰 변이 등록 치수와 2σ 이상 다르면 other 가 이긴다.
    # 잰 변이 없으면 (끝이 다 잘림) 판단 보류 쪽으로.
    other = math.exp(-0.5 * 2.0 ** 2) if measured else 0.5
    if solid:
        # 실물 식기함·식탁은 종이컵 다리 (밑이 비어 보임). 밑까지 막힌 상자는 크기가 맞아도 덜 믿는다.
        score = {k: v * P['solid_penalty'] for k, v in score.items()}
    tot = sum(score.values()) + other
    out = {k: v / tot for k, v in score.items()}
    out['other'] = other / tot
    return out


def analyze(depth, K=DEFAULT_K, rgb=None, T_base_cam=DEFAULT_T_BASE_CAM, floor_z=DEFAULT_FLOOR_Z, params=None):
    """depth: (H, W) uint16 mm 또는 float m (컬러에 맞춘 깊이). rgb: 같은 크기 BGR (있으면 판 끝을 색으로 늘려 봄).
    반환 dict(floor=..., objects=[...])."""
    p = dict(P, **(params or {}))
    depth_m = depth.astype(np.float32) / 1000.0 if depth.dtype == np.uint16 else depth.astype(np.float32)
    depth_m = np.where((depth_m > 0) & (depth_m <= p['max_range']), depth_m, 0)
    fg = FrameGeom(depth_m, K, T_base_cam, floor_z, p)
    hgt, xy = fg.hgt, fg.xy
    cam_xy = T_base_cam[:2, 3]
    band = (hgt > p['band'][0]) & (hgt < p['band'][1])
    idx_band = np.nonzero(band)[0]
    objs = []
    for comp in _components(xy[idx_band], p["cell"], p["min_pts"], grow=5):
        ii = idx_band[comp]
        q = xy[ii].astype(np.float32)
        a, c, (rw, rh) = fit_orientation(q)
        if max(rw, rh) < 0.12 or max(rw, rh) > 1.6:
            continue
        e1 = np.array([math.cos(a), math.sin(a)])
        e2 = np.array([-e1[1], e1[0]])
        s1, s2 = (q - c) @ e1, (q - c) @ e2
        ref_range = float(np.median(fg.rng_cam[ii]))
        h_top = float(np.percentile(hgt[ii], 95))
        ref_col = None
        if rgb is not None:
            cols = rgb[fg.vs[ii], fg.us[ii]].reshape(-1, 3).astype(np.float32)
            med = np.median(cols, 0)
            ref_col = (med, max(p['rgb_thr'], 3.0 * float(np.median(np.abs(cols - med).sum(1)))))
        axes = []
        for e, s in ((e1, s1), (e2, s2)):
            lo, hi = float(np.percentile(s, 1)), float(np.percentile(s, 99))
            ln = hi - lo
            if ln < p['min_side']:
                axes.append(dict(dir=e, length=None, ends=['unseen', 'unseen'], lo=lo, hi=hi))
                continue
            ends, rgb_ext = [], []
            for sgn, val in ((-1, lo), (1, hi)):
                sel = np.abs(s - val) < 0.03
                # 끝 근처 점들의 다른 축 평균에 둔다 (그 끝이 실제로 있는 곳)
                other = (s2 if e is e1 else s1)[sel]
                oe = e2 if e is e1 else e1
                end_pt = c + e * val + oe * (float(np.median(other)) if len(other) else 0.0)
                ext = color_extend(fg, rgb, end_pt, e * sgn, h_top - 0.015, ref_col) if ref_col is not None else 0.0
                if sgn < 0:
                    lo -= ext
                else:
                    hi += ext
                rgb_ext.append(round(ext, 3))
                ends.append(end_state(fg, end_pt + e * sgn * ext, e * sgn, h_top, ref_range))
            # 1~99 % 범위와 2 px 간격 표본 때문에 진짜 끝까지 못 가는 몫 (시뮬 정답과 비교해 변 길이가 중앙값 1.1 cm 짧았음)
            if ends[0] == 'bounded':
                lo -= p['end_pad']
            if ends[1] == 'bounded':
                hi += p['end_pad']
            ln = hi - lo
            axes.append(dict(dir=e, length=ln, ends=ends, lo=lo, hi=hi, rgb_ext=rgb_ext))
        # 다리 띠: 직사각형 (보이는 범위 + 3 cm) 안의 낮은 점 덩어리
        lo_m = (hgt > p['low'][0]) & (hgt < p['low'][1]) & (fg.rng_cam < p['max_range'])
        li = np.nonzero(lo_m)[0]
        rel = xy[li] - c
        t1, t2 = rel @ e1, rel @ e2
        ext = 0.03
        # 깊이 방향으로 안 본 축은 카메라 반대쪽으로 0.65 m 까지 (뒤쪽 다리도 판 밑으로 보임)
        lim = []
        for ax, t in ((axes[0], t1), (axes[1], t2)):
            lo, hi = ax['lo'] - ext, ax['hi'] + ext
            if ax['length'] is None:
                away = 1 if (c - cam_xy) @ ax['dir'] > 0 else -1
                lo, hi = (lo, hi + 0.65) if away > 0 else (lo - 0.65, hi)
            lim.append((lo, hi))
        inr = (t1 > lim[0][0]) & (t1 < lim[0][1]) & (t2 > lim[1][0]) & (t2 < lim[1][1])
        legs = _components(xy[li[inr]], 0.015, 6)
        leg_w = [float(np.ptp(xy[li[inr]][g], axis=0).max()) for g in legs]
        n_legs = sum(1 for w in leg_w if 0.02 <= w <= 0.12)
        n_wide = sum(1 for w in leg_w if w > 0.2)
        sides = [(ax['length'], ax['length'] is not None and all(x == 'bounded' for x in ax['ends'])) for ax in axes]
        probs = classify(sides, solid=(n_wide > 0 and n_legs == 0))
        # 위 물건: 윗면보다 1.5~35 cm 위, 같은 범위
        up_m = (hgt > h_top + 0.015) & (hgt < h_top + 0.35)
        ui = np.nonzero(up_m)[0]
        rel = xy[ui] - c
        u1, u2 = rel @ e1, rel @ e2
        inu = (u1 > lim[0][0]) & (u1 < lim[0][1]) & (u2 > lim[1][0]) & (u2 < lim[1][1])
        n_up = int(inu.sum())
        up_h = float(np.percentile(hgt[ui[inu]], 95) - h_top) if n_up >= 5 else 0.0
        # 위치: 두 변 다 쟀으면 직사각형 가운데, 아니면 가장 그럴듯한 클래스의 다른 변 길이만큼 카메라 반대쪽으로
        best = max(probs, key=probs.get)
        ax_info = [dict(dir=ax['dir'].round(4).tolist(), lo=round(ax['lo'], 3), hi=round(ax['hi'], 3),
                        bounded=bool(ax['length'] is not None and all(x == 'bounded' for x in ax['ends'])),
                        seen=ax['length'] is not None, away=1 if (c - cam_xy) @ ax['dir'] > 0 else -1) for ax in axes]
        center, center_q = center_for(c, ax_info, best)
        center_known = center_q == 'both'
        # 보이는 옆면 선분 (라이다 직선처럼 쓰라고): 카메라 쪽 변
        faces = []
        for k, ax in enumerate(axes):
            if ax['length'] is None:
                continue
            oax = axes[1 - k]
            toward = -1 if (c - cam_xy) @ oax['dir'] > 0 else 1
            near = oax['hi'] if toward > 0 else oax['lo']
            if oax['length'] is None:
                near = (oax['lo'] + oax['hi']) / 2
            p0 = c + ax['dir'] * ax['lo'] + oax['dir'] * near
            p1 = c + ax['dir'] * ax['hi'] + oax['dir'] * near
            faces.append(dict(p0=p0.round(3).tolist(), p1=p1.round(3).tolist(), length=round(ax['length'], 3), ends=ax['ends']))
        yaw = math.atan2(axes[0]['dir'][1], axes[0]['dir'][0])
        objs.append(dict(
            probs={k: round(v, 3) for k, v in probs.items()}, cls=best, center=center,
            center_known=bool(center_known), center_quality=center_q, rect=dict(c=c.round(3).tolist(), axes=ax_info), yaw=round(yaw, 3),
            sides=[dict(length=None if ax['length'] is None else round(ax['length'], 3), ends=ax['ends'],
                        rgb_ext=ax.get('rgb_ext', [0.0, 0.0])) for ax in axes],
            faces=faces, top_h=round(h_top, 3), range=round(ref_range, 2), n_pts=int(len(ii)),
            legs=n_legs, solid_low=n_wide > 0, items_above=n_up, items_h=round(up_h, 3),
            pix=_pix_box(fg, ii)))
    return dict(floor=dict(n=fg.n.round(4).tolist(), d=round(float(fg.d), 4), inliers=int(fg.floor_inliers)), objects=objs)


def center_for(c, ax_info, cls):
    """가운데 추정. 반환 ((x, y), 품질). 품질: both = 두 변 다 잼, one_side = 한 변 + 클래스 치수로 깊이 방향을 채움,
    partial = 옆으로도 잘려 보인 범위의 가운데일 뿐 (위치를 믿으면 안 됨)."""
    c = np.asarray(c, float)
    d = [np.array(a['dir']) for a in ax_info]
    mid = [(a['lo'] + a['hi']) / 2 for a in ax_info]
    bnd = [a['bounded'] for a in ax_info]
    if all(bnd):
        return (c + d[0] * mid[0] + d[1] * mid[1]).round(3).tolist(), 'both'
    if cls in SPEC and sum(bnd) == 1:
        k = 0 if bnd[0] else 1
        o = 1 - k
        kd = ax_info[k]['hi'] - ax_info[k]['lo']
        a_, b_ = SPEC[cls]
        other_len = b_ if abs(kd - a_) < abs(kd - b_) else a_
        ao = ax_info[o]
        near = ao['lo'] if ao['away'] > 0 else ao['hi']
        if not ao['seen']:
            near = (ao['lo'] + ao['hi']) / 2
        return (c + d[k] * mid[k] + d[o] * (near + ao['away'] * other_len / 2)).round(3).tolist(), 'one_side'
    return (c + d[0] * mid[0] + d[1] * mid[1]).round(3).tolist(), 'partial'


def _pix_box(fg, ii):
    u, v = fg.us[ii], fg.vs[ii]
    return [int(u.min()), int(v.min()), int(u.max()) + 1, int(v.max()) + 1]
