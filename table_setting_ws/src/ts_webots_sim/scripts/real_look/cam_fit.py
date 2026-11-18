#!/usr/bin/env python3
"""손목 카메라 값 추정: 시범이 컵을 쥐기 직전 프레임들(닫기 30 프레임 전 ~ 5 프레임 뒤)에서
실물 컵 마스크(real_mask.py)와 모형 투영 컵(cam_model.py, 컵 = 시범 FK 쥔 손끝 위치의 엎은 종이컵)이 겹치도록(IoU 최대).
usage: cam_fit.py INFO.json STATES.json REAL_DIR OUT.json [params,...]
  params = 고를 값 이름 (기본 fov,pitch,ext,ox,oz,yaw,roll,k1). 나머지는 기본값."""
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cam_model as M  # noqa: E402
from real_mask import cup_mask  # noqa: E402

info, S, rd, out = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))['state'], sys.argv[3], sys.argv[4]
names = (sys.argv[5] if len(sys.argv) > 5 else 'fov,pitch,ext,ox,oz,yaw,roll,k1').split(',')
CUP = (0.035, 0.0265, 0.092)
Z0 = 0.0155                                # 엎은 컵 입구(아래) = 판 윗면 0.16 - 기준점 0.145 (+0.5 mm)
data = []
for e, v in info.items():
    for i in range(v['close'] - int(os.environ.get('FIT_BACK', 30)), v['close'] + 6, 5):
        m = cup_mask(cv2.imread('%s/%04d.jpg' % (rd, i)))
        if m is not None:
            data.append((i, v['grasp_fk'], cv2.resize(m, (160, 120), interpolation=cv2.INTER_NEAREST)))
print('frames', len(data))


def sim_mask(q, g, P):
    # cz = 컵(판 윗면) 높이 보정, ch = 컵 높이 보정 (m). 시범 판 높이·컵 크기 실측 전이라 같이 추정해 볼 수 있게
    pts = M.cone_points((g[0], g[1], Z0 + P.get('cz', 0.0)), CUP[0], CUP[1], CUP[2] + P.get('ch', 0.0))
    uv = M.project(M.camera(q, P), pts, P)
    m = np.zeros((120, 160), np.uint8)
    ok = ~np.isnan(uv[:, 0])
    if ok.sum() > 3:
        cv2.fillConvexPoly(m, cv2.convexHull((uv[ok] / 4).astype(np.int32)), 1)
    return m


def score(P):
    ious = []
    for i, g, rm in data:
        sm = sim_mask(S[i], g, P)
        ious.append((sm & rm).sum() / max(1, (sm | rm).sum()))
    return float(np.mean(ious)), ious


def edge_px(P):
    """윗 테두리(컵 마스크 맨 위 줄)·좌우 가장자리 어긋남 평균 (640x480 픽셀)."""
    d = []
    for i, g, rm in data:
        sm = sim_mask(S[i], g, P)
        for a, b in ((rm, sm),):
            ys_r, ys_s = np.where(a.any(1))[0], np.where(b.any(1))[0]
            if len(ys_r) and len(ys_s):
                d.append(abs(ys_r[0] - ys_s[0]) * 4)
            row = 100   # 아래쪽 한 줄의 좌우 끝
            xr, xs = np.where(a[row])[0], np.where(b[row])[0]
            if len(xr) and len(xs):
                d += [abs(xr[0] - xs[0]) * 4, abs(xr[-1] - xs[-1]) * 4]
    return float(np.mean(d))


FIX = json.loads(os.environ.get('FIT_FIX', '{}'))
M.DEFAULT.update(FIX)
M.DEFAULT.setdefault('cz', 0.0)
M.DEFAULT.setdefault('ch', 0.0)
x0 = np.array([M.DEFAULT[n] for n in names])
M.DEFAULT.setdefault('cz', 0.0)
M.DEFAULT.setdefault('ch', 0.0)
scale = {'cz': 0.02, 'ch': 0.02, 'fov': 0.2, 'pitch': 0.2, 'ext': 0.03, 'ox': 0.02, 'oy': 0.02, 'oz': 0.02, 'yaw': 0.1, 'roll': 0.1, 'k1': 0.2, 'k2': 0.1}
sc = np.array([scale[n] for n in names])
f = lambda z: 1 - score(dict(zip(names, x0 + z * sc)))[0]
base = score({})[0]
best = None
for start in (np.zeros(len(names)), np.random.RandomState(0).randn(len(names)) * 0.5, np.random.RandomState(1).randn(len(names)) * 0.5):
    r = minimize(f, start, method='Powell', options={'maxiter': 4000, 'xtol': 1e-3, 'ftol': 1e-4})
    if best is None or r.fun < best.fun:
        best = r
P = dict(zip(names, (x0 + best.x * sc).round(4).tolist()))
res = {'params': P, 'iou_before': base, 'iou_after': 1 - best.fun, 'edge_px_before': edge_px({}), 'edge_px_after': edge_px(P),
       'n_frames': len(data)}
print(json.dumps(res))
json.dump(res, open(out, 'w'), indent=1)
