import cv2, json, numpy as np, os, random
from masks import hold_frames, rep, src
from edge import rim_x

def fit_line(xs, H=480):
    """(y, x, 세기) 점들에서 오른쪽으로 갈수록 위로 가는 직선 x = a*y + b (a<0) 을 RANSAC 으로. 가로 위치가 튀는 점 (세로선·잡음) 은 버린다."""
    P = np.array([[y, x, s] for y, x, s in xs], dtype=np.float64); P = P[P[:, 2] >= np.percentile(P[:, 2], 35)]
    rng = random.Random(7); best = None
    for _ in range(400):
        i, j = rng.sample(range(len(P)), 2)
        if abs(P[i, 0] - P[j, 0]) < 60: continue
        a = (P[i, 1] - P[j, 1]) / (P[i, 0] - P[j, 0]); b = P[i, 1] - a * P[i, 0]
        if not (-1.3 < a < -0.08): continue
        inl = np.abs(P[:, 1] - (a * P[:, 0] + b)) < 9
        score = inl.sum()
        if best is None or score > best[0]: best = (score, a, b, inl)
    if best is None: return None
    sc, a, b, inl = best
    a, b = np.polyfit(P[inl, 0], P[inl, 1], 1)                      # 정상 점으로 다시 맞춤
    return {'a': float(a), 'b': float(b), 'inliers': int(sc), 'n': int(len(P))}

out = {}
for ep in range(56):
    try:
        close, n, idx, small, full = hold_frames(ep)
        g, xs = rim_x(full); fit = fit_line(xs)
        rec = {'close': close, 'n': n, 'hold_from': idx[0], 'hold_to': idx[-1], 'fit': fit}
        if fit:
            x_bottom = fit['a'] * 480 + fit['b']; rec['x_bottom'] = float(x_bottom); rec['x_top'] = float(fit['b'])
        out[ep] = rec
        print(ep, 'hold %d-%d' % (idx[0], idx[-1]), None if not fit else 'x_bottom %.0f inl %d/%d' % (rec['x_bottom'], fit['inliers'], fit['n']), flush=True)
    except Exception as e:
        out[ep] = {'error': repr(e)}; print(ep, 'ERR', e, flush=True)
json.dump(out, open('rims.json', 'w'), indent=1)
