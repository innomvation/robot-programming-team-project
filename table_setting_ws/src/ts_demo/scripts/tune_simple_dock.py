#!/usr/bin/env python3
"""우리 단순 도킹 제어기 (dock_ctrl.py) 값 찾기. 파이썬만, 실물 없이. v_dock 단계마다 k_h, k_y, w_max, slow_m 을 찾는다.

  source /opt/ros/jazzy/setup.bash
  python3 tune_simple_dock.py [--jobs 10]

흉내 조건은 tune_dock_params.py 와 같다 (명령 지연 0.3 s, TF 멈춤 5 %, 가속 한계 가정 1.0 m/s²·3.0 rad/s², 12/11 실물 추종 비율 limo_track_1211 ±10 %,
Approach 0.3 s). 다른 점: 대기 자리에서 방향이 15° 넘게 틀리면 먼저 맞추므로 출발 방향은 ±15°, 옆은 ±15 cm. 재시도 없음.
기준: 끝 옆 2 cm·방향 3° 안. 어기면 실패와 같게 감점. 흉내일 뿐이다.
"""
import argparse
import math
import multiprocessing as mp
import os
import random
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.join(HERE, '..', 'nav2'), os.path.join(HERE, '..', '..', 'ts_task_manager', 'scenarios', 'table_setting')):
    sys.path.insert(0, p)
import dock_ctrl                  # noqa: E402
import test_dock_approach as T    # noqa: E402
import tune_dock_params as P      # noqa: E402
import limo_track_1211 as L       # noqa: E402
import ts_dock_detector as dd     # noqa: E402

NAMES = ('k_h', 'k_y', 'w_max', 'slow_m')
LO = (0.3, 0.3, 0.3, 0.05)
HI = (6.0, 8.0, 1.9, 0.60)
V_END = 0.10
STALE_S = 0.25                       # odom 이 이보다 오래 안 오면 명령 0


def episodes(per, seed, slip=None, e=0.15, h=15.0):
    r = random.Random(seed)
    return [(r.uniform(-e, e), r.uniform(-h, h), slip if slip is not None else r.uniform(0.9, 1.1), r.randrange(10 ** 6))
            for _ in range(per)]


def episode(job):
    p, v_dock, ep = job
    k_h, k_y, w_max, slow_m = p
    e0, h0, slip, seed = ep
    rnd = random.Random(seed)
    x, y, h = -1.0, e0, math.radians(h0)
    bel, freeze, q, t, dt = (x, y, h), 0.0, [], 0.0, 0.1
    bias = rnd.gauss(0, 0.005)
    va = wa = 0.0
    a = dt / (dt + 0.1)
    done_t, stale = None, 0
    while t < 30.0:
        if freeze > 0:
            freeze -= dt
        else:
            bel = (x, y, h)
            if rnd.random() < 0.05:
                freeze = rnd.uniform(0.5, 1.5)
        bx, by, bh = bel
        dx, dy, _ = dd.follow_along(0.0, bias + rnd.gauss(0, 0.002), 0.0, bx, by, 0.10)
        s, lat, herr = dock_ctrl.to_line(bx, by, bh, dx, dy, 0.0)
        stale = 0 if freeze <= 0 else stale + 1
        if done_t is None:
            v, w, done = dock_ctrl.command(s, lat, herr, v_dock, k_h, k_y, w_max, slow_m, V_END)
            if done:
                done_t = t
            elif stale * dt > STALE_S:                       # 위치가 안 들어오면 선다 (BT 노드와 같게)
                v = w = 0.0
        else:
            v = w = 0.0
        q.append((v, w))
        v, w = q.pop(0) if len(q) > 3 else (0.0, 0.0)
        if abs(y - 0.14) < 0.20 or y > 0.0:
            k = T.approach_scale(x, y, h, v, w, T=0.3)
            v, w = v * k, w * k
        va += max(-P.ACC_V * dt, min(P.ACC_V * dt, a * (v * L.kv(v) - va)))
        wa += max(-P.ACC_W * dt, min(P.ACC_W * dt, a * (w * min(1.05, L.kw(v, w) * slip) - wa)))
        for _ in range(4):
            x += va * dt / 4 * math.cos(h)
            y += va * dt / 4 * math.sin(h)
            h += wa * dt / 4
        if T.hits(x, y, h, 0.161, 0.11):
            return {'why': 'touch', 't': t, 'lat': abs(y), 'yaw': abs(math.degrees(h)), 'over': max(x, 0.0)}
        t += dt
        if done_t is not None and t - done_t > 0.8:        # 선 뒤 남은 미끄러짐까지
            lat, yaw = abs(y), abs(math.degrees(math.atan2(math.sin(h), math.cos(h))))
            why = 'over' if x > 0.05 else 'short' if x < -0.05 else 'yaw' if yaw > 3.0 else 'lat' if lat > 0.02 else 'ok'
            return {'why': why, 't': done_t, 'lat': lat, 'yaw': yaw, 'over': x}
    return {'why': 'timeout', 't': t, 'lat': abs(y), 'yaw': abs(math.degrees(h)), 'over': x}


def summary(R):
    ok = [r for r in R if r['why'] == 'ok']
    cost = sorted(r['t'] + (0 if r['why'] == 'ok' else 200 if r['why'] == 'touch' else 100) for r in R)
    c = {k: sum(1 for r in R if r['why'] == k) for k in ('touch', 'over', 'short', 'yaw', 'lat', 'timeout')}
    return dict(c, n=len(R), ok=len(ok), fit=-(0.7 * statistics.fmean(cost) + 0.3 * statistics.fmean(cost[-max(1, len(cost) // 20):])),
                t_mean=statistics.fmean(r['t'] for r in ok) if ok else -1, t_max=max((r['t'] for r in ok), default=-1),
                lat_max=max((r['lat'] for r in ok), default=0), yaw_max=max((r['yaw'] for r in ok), default=0))


def evaluate(job):
    p, v, eps = job
    return summary([episode((p, v, e)) for e in eps])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument('--gens', type=int, default=40)
    ap.add_argument('--pop', type=int, default=64)
    ap.add_argument('--speeds', default='0.25,0.40,0.60')
    A = ap.parse_args()
    r = random.Random(1)
    span = [h - l for l, h in zip(LO, HI)]
    final = episodes(320, 7)
    hard = episodes(160, 8, slip=0.8)
    with mp.Pool(A.jobs) as pool:
        for v in (float(x) for x in A.speeds.split(',')):
            mean, std = [2.0, 2.0, 1.0, 0.25], [0.35 * s for s in span]
            best = []
            for g in range(A.gens):
                eps = episodes(120, 1000 + g % 5)
                clip = lambda c: tuple(min(h, max(l, x)) for x, l, h in zip(c, LO, HI))
                cand = [clip([r.uniform(l, h) for l, h in zip(LO, HI)]) for _ in range(A.pop // 4 if g < 3 else 2)]
                cand += [clip([r.gauss(m, s) for m, s in zip(mean, std)]) for _ in range(A.pop - len(cand))]
                res = pool.map(evaluate, [(c, v, eps) for c in cand])
                order = sorted(range(len(cand)), key=lambda i: -res[i]['fit'])
                elite = [cand[i] for i in order[:max(6, A.pop // 6)]]
                mean = [statistics.fmean(e[k] for e in elite) for k in range(4)]
                std = [max(0.02 * span[k], statistics.pstdev([e[k] for e in elite])) for k in range(4)]
                best += elite[:3]
            res = pool.map(evaluate, [(c, v, final) for c in best])
            c, m = max(zip(best, res), key=lambda z: z[1]['fit'])
            h = evaluate((c, v, hard))
            print('v_dock %.2f: %s' % (v, ', '.join('%s %.2f' % kv for kv in zip(NAMES, c))))
            print('   통과 %d/%d, 평균 %.1f s, 최악 %.1f s, 끝 옆 최대 %.1f cm, 방향 최대 %.1f° | 실패: 닿음 %d 지나침 %d 못 감 %d 방향 %d 옆 %d 시간 %d | '
                  '추종 20 %% 나쁨 통과 %d/%d' % (m['ok'], m['n'], m['t_mean'], m['t_max'], 100 * m['lat_max'], m['yaw_max'], m['touch'], m['over'],
                                          m['short'], m['yaw'], m['lat'], m['timeout'], h['ok'], h['n']), flush=True)


if __name__ == '__main__':
    main()
