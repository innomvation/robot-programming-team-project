#!/usr/bin/env python3
"""실물 LIMO 움직임 응답 맞춤 (dockdiag_1126_202503, 20:32 도킹 실패 구간).
입력: /cmd_vel (바퀴로 간 명령, Twist) , /odometry/filtered (자세 -> 미분으로 실제 v, w).
모형: u_f = 1차 지연(시간 상수 tau) 을 거친 명령 u(t - delay),  v_real = Kv(|v|, 도는지) * v_f,  w_real = Kw(|v|) * w_f
  delay·tau: 제자리 회전·빠른 주행 구간 (Kw≈1) 에서 격자 탐색 (제곱 오차 최소)
  Kv·Kw: 명령 |v| 구간별 최소제곱. 같은 구간에 0.5 s 넘게 머문 표본만 (가속 중 섞임 빼기). 바퀴 미끄러짐 튐은 ±0.25 s 미분으로 평균
출력: delay, tau, 구간별 Kv·Kw, 남은 오차. json 으로도 저장."""
import json, math, pickle, sys
import numpy as np
D = pickle.load(open(sys.argv[1], 'rb'))
out = sys.argv[2] if len(sys.argv) > 2 else None
c = np.array(D['/cmd_vel']); o = np.array([x[:5] for x in D['/odometry/filtered']], dtype=float)
t0, t1 = c[0, 0] - 0.5, c[-1, 0] + 0.5
dt = 0.05
T = np.arange(t0, t1, dt)
# 명령: 바로 앞 명령 유지 (zero-order hold). 0.5 s 넘게 안 오면 0 (ts_nav_bridge 의 오래된 명령 0 과 같게)
idx = np.searchsorted(c[:, 0], T, side='right') - 1
vc = np.where(idx >= 0, c[np.clip(idx, 0, None), 1], 0.0); wc = np.where(idx >= 0, c[np.clip(idx, 0, None), 2], 0.0)
stale = (idx < 0) | (T - c[np.clip(idx, 0, None), 0] > 0.5)
vc[stale] = 0.0; wc[stale] = 0.0
# 실제: odom 자세 미분 (±0.15 s 중앙 차분), 받은 시각 기준
ot = o[:, 0]
def at(tt):
    x = np.interp(tt, ot, o[:, 2]); y = np.interp(tt, ot, o[:, 3]); h = np.interp(tt, ot, np.unwrap(o[:, 4])); return x, y, h
h_ = 0.25
xa, ya, ha = at(T - h_); xb, yb, hb = at(T + h_); xm, ym, hm = at(T)
vr = ((xb - xa) * np.cos(hm) + (yb - ya) * np.sin(hm)) / (2 * h_)
wr = (hb - ha) / (2 * h_)
def lpf(u, tau):
    if tau <= 0:
        return u.copy()
    a = dt / (tau + dt); y = np.zeros_like(u)
    for i in range(1, len(u)):
        y[i] = y[i - 1] + a * (u[i] - y[i - 1])
    return y
def shift(u, d):
    k = int(round(d / dt)); return np.concatenate([np.zeros(k), u[:len(u) - k]]) if k else u.copy()
fast = (np.abs(vc) < 0.02) | (np.abs(vc) >= 0.2)
best = None
for d in np.arange(0.0, 0.41, 0.05):
    for tau in np.arange(0.0, 0.61, 0.05):
        wf = lpf(shift(wc, d), tau); vf = lpf(shift(vc, d), tau)
        e = np.mean(((wf - wr) ** 2)[fast]) + np.mean(((vf - vr) ** 2)[np.abs(vc) >= 0.2])
        if best is None or e < best[0]:
            best = (e, d, tau)
_, delay, tau = best
V, W = lpf(shift(vc, delay), tau), lpf(shift(wc, delay), tau)
VR, WR = vr, wr
bins = [(0.0, 0.02, '제자리 회전 |v|<0.02'), (0.02, 0.08, '느린 곡선 0.02~0.08'), (0.08, 0.20, '중간 0.08~0.20'), (0.20, 0.50, '빠름 0.20~0.50')]
bid = np.full(len(T), -1)
for i, (lo, hi, _) in enumerate(bins):
    bid[(np.abs(vc) >= lo) & (np.abs(vc) < hi)] = i
steady = np.zeros(len(T), bool); run = 0
for i in range(len(T)):
    run = run + 1 if i and bid[i] == bid[i - 1] else 0
    steady[i] = run * dt >= 0.5
res = {'delay_s': float(delay), 'tau_s': float(tau), 'bins': [], 'source': 'dockdiag_1126_202503 20:32:07-20:32:36'}
print('실물 LIMO 응답 맞춤 (dockdiag_1126_202503 20:32:07~20:32:36, %d 개 명령, 표본 %.2f s)' % (len(c), dt))
print('지연 %.2f s + 1차 시간 상수 %.2f s (제자리 회전·빠른 주행 구간 격자 탐색)' % (delay, tau))
for i, (lo, hi, name) in enumerate(bins):
    m = (bid == i) & steady
    mw = m & (np.abs(W) > 0.05)
    mvs = m & (np.abs(V) > 0.01) & (np.abs(W) <= 0.05)
    mvc = m & (np.abs(V) > 0.01) & (np.abs(W) > 0.05)
    ls = lambda a, b, mm: float(np.sum(a[mm] * b[mm]) / np.sum(a[mm] ** 2)) if mm.sum() > 5 else None
    kw, kvs, kvc = ls(W, WR, mw), ls(V, VR, mvs), ls(V, VR, mvc)
    rw = float(np.sqrt(np.mean((WR[mw] - kw * W[mw]) ** 2))) if kw is not None else None
    res['bins'].append({'lo': lo, 'hi': hi, 'name': name, 'Kw': kw, 'Kv_straight': kvs, 'Kv_turning': kvc,
                        'n_w': int(mw.sum()), 'n_vs': int(mvs.sum()), 'n_vc': int(mvc.sum()), 'w_rmse': rw})
    f = lambda x: '-' if x is None else '%.2f' % x
    print('  %-22s Kw %s (표본 %d, 남은 오차 %s rad/s) | Kv 곧게 %s (표본 %d) · 돌면서 %s (표본 %d)' % (name, f(kw), mw.sum(), f(rw), f(kvs), mvs.sum(), f(kvc), mvc.sum()))
if out:
    json.dump(res, open(out, 'w'), ensure_ascii=False, indent=1)
