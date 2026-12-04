#!/usr/bin/env python3
"""지금 라이다 스캔을 room_1204 지도 (원본, 가구 포함) 에 맞춰 LIMO base_link 자세를 찾는다 (ICP, 여러 시작값).
결과: 지도 틀 (x, y, yaw) 와 맞은 점 비율."""
import json, math, sys
import numpy as np, yaml
from PIL import Image
from scipy.spatial import cKDTree

LASER_X = 0.103
y = yaml.safe_load(open('room_1204.yaml')); im = np.array(Image.open('room_1204.pgm')); H, W = im.shape
res = y['resolution']; ox, oy = y['origin'][:2]
vs, us = np.nonzero(im < 100)
M = np.stack([ox + (us + 0.5) * res, oy + (H - 1 - vs + 0.5) * res], 1)
tree = cKDTree(M)

scans = json.load(open('scan_now.json'))
pts = []
for s in scans:
    r = np.array(s['r'], float); a = s['a0'] + s['da'] * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.12) & (r < 8.0)
    pts.append(np.stack([LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1))
P = np.concatenate(pts)[::2]


def tf(p, x, yv, t):
    c, s = math.cos(t), math.sin(t)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], yv + s * p[:, 0] + c * p[:, 1]], 1)


def icp(x, yv, t, it=60):
    for k in range(it):
        Q = tf(P, x, yv, t); d, i = tree.query(Q)
        gate = 0.5 if k < 20 else (0.2 if k < 40 else 0.08)
        m = d < gate
        if m.sum() < 30: return x, yv, t, 0.0, 9
        A, B = Q[m], M[i[m]]
        ca, cb = A.mean(0), B.mean(0)
        Hm = (A - ca).T @ (B - cb); U, S, Vt = np.linalg.svd(Hm); R = Vt.T @ U.T
        if np.linalg.det(R) < 0: Vt[1] *= -1; R = Vt.T @ U.T
        dt = math.atan2(R[1, 0], R[0, 0]); tr = cb - R @ ca
        c, s = math.cos(dt), math.sin(dt)
        x, yv = c * x - s * yv + tr[0], s * x + c * yv + tr[1]; t += dt
    d, _ = tree.query(tf(P, x, yv, t))
    return x, yv, t, float((d < 0.05).mean()), float(np.median(d))


g = [float(v) for v in sys.argv[1:4]] if len(sys.argv) > 3 else [1.1, -1.8, 0.15]
best = None
for dx in (-0.6, -0.3, 0, 0.3, 0.6):
    for dy in (-0.6, -0.3, 0, 0.3, 0.6):
        for dth in (-0.4, -0.2, 0, 0.2, 0.4):
            r = icp(g[0] + dx, g[1] + dy, g[2] + dth)
            if best is None or r[3] > best[3]: best = r
x, yv, t, fit, med = best
print(json.dumps({'x': round(x, 3), 'y': round(yv, 3), 'yaw': round(t, 4), 'yaw_deg': round(math.degrees(t), 1),
                  'fit_5cm': round(fit, 3), 'median_m': round(med, 3), 'points': len(P)}))
