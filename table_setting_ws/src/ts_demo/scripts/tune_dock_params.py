#!/usr/bin/env python3
"""표준 도킹(DockRobot) 접근 제어기 값 자동 탐색. "빠를수록 높은 점수". 파이썬만, 실물·ROS 없이.

  source /opt/ros/jazzy/setup.bash
  python3 tune_dock_params.py [--gens 30] [--pop 48] [--jobs 10]

test_dock_approach.py (Nav2 Jazzy approachDock + SmoothControlLaw 흉내) 에 아래를 더했다.
  - 지금 설정: SlowZone 끔, Approach 0.3 s (몸 폭 11 cm), max_retries 3 (시간 초과면 대기 자리로 물러났다 다시)
  - 스키드 미끄러짐: |v| 0.02~0.08 m/s 곡선에서 회전을 1/8~1/2 만 따라감 (판마다 무작위), 0.20 m/s 이상은 거의 다 따라감
    (11/26 실물: 명령 w 0.27 -> 0.066 = 약 1/4. 0.08~0.20 은 잰 값이 없어 직선으로 이음)
  - 명령 지연 0.3 s, 바퀴 1차 지연 0.1 s, TF 멈춤 5 %
2차 탐색: --yaw-fail --slip-lo 0.1667 --slip-mode 0.25 --v-max-hi 0.40
3차 탐색: --yaw-fail --lat-fail --slip-lo 0.1667 --slip-mode 0.25 --fix-vmin 0.10 --fix-vmax 0.25|0.40|0.60
점수 = -평균(걸린 시간 + 감점). 감점: 실패 100, 가구 닿음 200, 끝 옆 > 2 cm 20, 끝 방향 > 3° 20. 최악 판도 함께 본다.
가속 한계 1.0 m/s², 3.0 rad/s² 와 0.5 m/s 넘는 속도의 미끄러짐(거의 없음)은 가정이다 (실물 확인 필요).
흉내일 뿐이다: 1등 값은 Webots·실물에서 확인하기 전에는 쓰지 않는다.
"""
import argparse
import json
import math
import multiprocessing as mp
import os
import random
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'nav2'))
import test_dock_approach as T  # noqa: E402
import ts_dock_detector as dd   # noqa: E402

NAMES = ('k_phi', 'k_delta', 'beta', 'lambda', 'v_linear_min', 'v_linear_max', 'v_angular_max', 'slowdown_radius', 'staging')
LO = (1.0, 1.0, 0.05, 1.0, 0.03, 0.10, 0.30, 0.10, 0.50)
HI = (10.0, 8.0, 2.00, 4.0, 0.25, 0.50, 1.90, 1.00, 1.00)
NOW = (3.0, 2.0, 0.4, 2.0, 0.10, 0.25, 0.75, 0.25, 1.0)      # feature/std-docking a476fb4 (Jazzy 기본 + v_max 0.25)
OLD = (8.0, 4.0, 0.4, 2.0, 0.05, 0.15, 0.75, 0.25, 1.0)      # 11/26 값
E0 = (-0.12, -0.054, 0.0, 0.03, 0.054, 0.08, 0.12, 0.15)     # 대기 자리 옆 어긋남 (test_dock_approach.py 와 같음)
H0 = (-5, -2.5, 0, 2.5, 5)
# 가속 한계 (가정값, 실물 LIMO 가속은 확인 필요)
ACC_V = float(os.environ.get('ACC_V', 1.0))                  # m/s²
ACC_W = float(os.environ.get('ACC_W', 3.0))                  # rad/s²
OPT = {'yaw_pen': 20.0, 'lat_pen': 20.0, 'slip': (0.125, 0.5, None)}          # (--yaw-fail, --slip-mode 로 바꿈)


def episodes(per, seed, slip=None, wide=False):
    """고정 씨앗의 판 목록 (e0, h0, 미끄러짐 비율, 씨앗). wide: 대기 자리 도착이 크게 틀린 경우 (옆 ±25 cm, 방향 ±25°)."""
    r = random.Random(seed)
    out = []
    for e0 in E0:
        for h0 in H0:
            for _ in range(per):
                lo, hi, mode = OPT['slip']
                s = slip if slip is not None else (r.uniform(lo, hi) if mode is None else r.triangular(lo, hi, mode))
                if wide:
                    out.append((r.uniform(-0.25, 0.25), r.uniform(-25, 25), s, r.randrange(10 ** 6)))
                else:
                    out.append((e0, h0, s, r.randrange(10 ** 6)))
    return out


def kw(av, slip):
    if av < 0.01:
        return 1.0
    if av < 0.02:
        return 1.0 + (slip - 1.0) * (av - 0.01) / 0.01
    if av < 0.08:
        return slip
    if av < 0.20:
        return slip + (0.99 - slip) * (av - 0.08) / 0.12
    return 0.99


def attempt(p, e0, h0, slip, rnd, limit=30.0):
    """접근 한 번. (결과 'ok'|'timeout'|'touch', 시간, x, y, h)"""
    kphi, kdel, beta, lam, vmin, vmax, wmax, sr, stage = p
    vmin = min(vmin, vmax)
    x, y, h = -stage, e0, math.radians(h0)
    bel, freeze, q, t, dt = (x, y, h), 0.0, [], 0.0, 0.1
    bias = rnd.gauss(0, 0.005)
    va = wa = 0.0
    a = dt / (dt + 0.1)                                   # 바퀴 1차 지연
    far = x                                              # 가장 앞까지 간 거리 (지나침 판단)
    while t < limit:
        if freeze > 0:
            freeze -= dt
        else:
            bel = (x, y, h)
            if rnd.random() < 0.05:
                freeze = rnd.uniform(0.5, 1.5)
        bx, by, bh = bel
        dx, dy, _ = dd.follow_along(0.0, bias + rnd.gauss(0, 0.002), 0.0, bx, by, 0.10)
        if math.hypot(bx - dx, by - dy) < 0.03:
            return 'ok', t, x, y, h, far
        tx, ty = dx + 0.25 - bx, dy - by
        c, s = math.cos(bh), math.sin(bh)
        q.append(T.law(c * tx + s * ty, -s * tx + c * ty, -bh, kphi, kdel, beta, lam, sr, vmin, vmax, wmax))
        v, w = q.pop(0) if len(q) > 3 else (0.0, 0.0)
        # Approach 0.3 s: 닿을 만한 거리일 때만 자세히 계산
        if abs(y - 0.14) < 0.20 or y > 0.0:
            k = T.approach_scale(x, y, h, v, w, T=0.3)
            v, w = v * k, w * k
        dv = a * (v - va)
        dw = a * (w * kw(abs(v), slip) - wa)
        va += max(-ACC_V * dt, min(ACC_V * dt, dv))
        wa += max(-ACC_W * dt, min(ACC_W * dt, dw))
        for _ in range(4):
            x += va * dt / 4 * math.cos(h)
            y += va * dt / 4 * math.sin(h)
            h += wa * dt / 4
        far = max(far, x)
        if T.hits(x, y, h, 0.161, 0.11):
            return 'touch', t, x, y, h, far
        t += dt
    return 'timeout', t, x, y, h, far


def episode(p, ep):
    e0, h0, slip, seed = ep
    rnd = random.Random(seed)
    total, retries, over = 0.0, 0, False
    while True:
        res, t, x, y, h, far = attempt(p, e0, h0, slip, rnd)
        total += t
        over = over or far > 0.10
        if res != 'timeout' or retries >= 3 or total >= 60.0:
            break
        retries += 1
        total += abs(x + p[8]) / max(0.10, p[5]) + 1.0       # 대기 자리로 후진
        e0, h0 = max(-0.12, min(0.15, y * 0.5 + rnd.gauss(0, 0.02))), rnd.uniform(-5, 5)
    ok = res == 'ok' and total <= 60.0
    lat, yaw = abs(y), abs(math.degrees(math.atan2(math.sin(h), math.cos(h))))
    pen = 0.0
    if res == 'touch':
        pen += 200.0
    elif not ok:
        pen += 100.0
    else:
        pen += (OPT['lat_pen'] if lat > 0.02 else 0.0) + (OPT['yaw_pen'] if yaw > 3.0 else 0.0)
    why = 'touch' if res == 'touch' else (('over' if over else 'slow') if not ok else None)
    return ok, res == 'touch', total, lat, yaw, retries, total + pen, why, over


def evaluate(job):
    p, eps = job
    R = [episode(p, e) for e in eps]
    ok = [r for r in R if r[0]]
    cost = sorted(r[6] for r in R)
    return {
        'n': len(R), 'ok': len(ok), 'touch': sum(r[1] for r in R),
        'score': -statistics.fmean(cost), 'worst5': -statistics.fmean(cost[-max(1, len(cost) // 20):]),
        't_mean': statistics.fmean(r[2] for r in ok) if ok else None, 't_max': max((r[2] for r in ok), default=None),
        'lat_max': max((r[3] for r in ok), default=None), 'yaw_max': max((r[4] for r in ok), default=None),
        'acc_bad': sum(1 for r in ok if r[3] > 0.02 or r[4] > 3.0), 'yaw_bad': sum(1 for r in ok if r[4] > 3.0),
        'lat_bad': sum(1 for r in ok if r[3] > 0.02), 'f_touch': sum(1 for r in R if r[7] == 'touch'),
        'f_over': sum(1 for r in R if r[7] == 'over'), 'f_slow': sum(1 for r in R if r[7] == 'slow'), 'overshoot_any': sum(1 for r in R if r[8]), 'retries': sum(r[5] for r in R),
    }


def fitness(m):
    return 0.7 * m['score'] + 0.3 * m['worst5']          # 평균과 최악 5 % 를 함께


def clip(v):
    p = [min(h, max(lo, x)) for x, lo, h in zip(v, LO, HI)]
    p[4] = min(p[4], p[5])
    return tuple(p)


def search(pool, gens, pop, seed=1):
    """CEM (교차 엔트로피): 좋은 후보들의 평균·퍼짐으로 다음 세대를 뽑는다."""
    r = random.Random(seed)
    span = [h - lo for lo, h in zip(LO, HI)]
    mean = list(NOW)
    std = [0.35 * s for s in span]
    best = []
    for g in range(gens):
        eps = episodes(2, 1000 + g % 5)                   # 세대마다 5 가지 판 묶음을 돌려 씀
        cand = [clip([r.uniform(lo, h) for lo, h in zip(LO, HI)]) for _ in range(pop // 4 if g < 3 else 2)]
        cand += [clip([r.gauss(m, s) for m, s in zip(mean, std)]) for _ in range(pop - len(cand))]
        res = pool.map(evaluate, [(c, eps) for c in cand])
        order = sorted(range(len(cand)), key=lambda i: -fitness(res[i]))
        elite = [cand[i] for i in order[:max(6, pop // 6)]]
        mean = [statistics.fmean(e[k] for e in elite) for k in range(len(NAMES))]
        std = [max(0.02 * span[k], statistics.pstdev([e[k] for e in elite])) for k in range(len(NAMES))]
        best += elite[:4]
        m = res[order[0]]
        print('세대 %2d: 최고 %.1f (성공 %d/%d, 평균 %.1f s)' % (g, fitness(m), m['ok'], m['n'], m['t_mean'] or -1), flush=True)
    return best + [clip(mean)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gens', type=int, default=30)
    ap.add_argument('--pop', type=int, default=48)
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument('--out', default='')
    ap.add_argument('--yaw-fail', action='store_true', help='끝 방향 > 3° 를 실패와 같은 감점 (100)')
    ap.add_argument('--slip-mode', type=float, default=0.0, help='미끄러짐 중심값 (예 0.25). 0 이면 균등')
    ap.add_argument('--slip-lo', type=float, default=0.125)
    ap.add_argument('--v-max-hi', type=float, default=0.50)
    ap.add_argument('--lat-fail', action='store_true', help='끝 옆 > 2 cm 를 실패와 같은 감점')
    ap.add_argument('--fix-vmax', type=float, default=0.0)
    ap.add_argument('--fix-vmin', type=float, default=0.0)
    A = ap.parse_args()
    global HI
    HI = HI[:5] + (A.v_max_hi,) + HI[6:]
    OPT['slip'] = (A.slip_lo, 0.5, A.slip_mode or None)
    if A.yaw_fail:
        OPT['yaw_pen'] = 100.0
    if A.lat_fail:
        OPT['lat_pen'] = 100.0
    global LO
    if A.fix_vmax:                                           # 3차: 최대 속도는 주고 붙는 법만 찾는다
        LO = LO[:5] + (A.fix_vmax,) + LO[6:]
        HI = HI[:5] + (A.fix_vmax,) + HI[6:]
    if A.fix_vmin:
        LO = LO[:4] + (A.fix_vmin,) + LO[5:]
        HI = HI[:4] + (A.fix_vmin,) + HI[5:]
    final = episodes(8, 7)                                # 최종 비교용 고정 판 (320)
    hard = episodes(4, 8, slip=0.125)                     # 미끄러짐 1/8 만 (160)
    wide = episodes(4, 9, wide=True)                      # 대기 자리 도착이 크게 틀린 경우 (160)
    with mp.Pool(A.jobs) as pool:
        cands = search(pool, A.gens, A.pop)
        cands = list(dict.fromkeys(tuple(round(v, 3) for v in c) for c in cands))
        res = pool.map(evaluate, [(c, final) for c in cands])
        top = []
        for i in sorted(range(len(cands)), key=lambda i: -fitness(res[i])):
            c = cands[i]
            if all(max(abs(a - b) / (h - lo) for a, b, lo, h in zip(c, d, LO, HI) if h > lo) > 0.15 for d, _ in top):
                top.append((c, res[i]))                   # 서로 다른 후보 3개
            if len(top) == 3:
                break
        rows = [('지금 (a476fb4)', NOW), ('11/26 값', OLD)] + [('후보 %d' % (k + 1), c) for k, (c, _) in enumerate(top)]
        out = []
        for name, p in rows:
            a, b, w = pool.map(evaluate, [(p, final), (p, hard), (p, wide)])
            out.append({'name': name, 'params': dict(zip(NAMES, p)), 'all': a, 'slip18': b, 'wide': w})
    print()
    for o in out:
        a = o['all']
        o['pass'] = a['ok'] - a['acc_bad']                   # 성공 + 끝 오차 기준 안
        a, b, w = o['all'], o['slip18'], o['wide']
        print('%s: %s' % (o['name'], ', '.join('%s %.2f' % kv for kv in o['params'].items())))
        print('   기준 통과 %d/%d | 실패 이유: 가구 닿음 %d, 지나침 %d, 시간 초과 %d, (성공 중) 방향>3° %d, 옆>2cm %d | 한 번이라도 10 cm 넘게 지나침 %d 판' % (
            o['pass'], a['n'], a['f_touch'], a['f_over'], a['f_slow'], a['yaw_bad'], a['lat_bad'], a['overshoot_any']))
        print('   성공 %d/%d (닿음 %d), 평균 %.1f s, 최악 %.1f s, 끝 옆 최대 %.1f cm, 방향 최대 %.1f°, 오차 초과 %d (방향 3° 초과 %d), 재시도 %d | '
              '미끄러짐 1/8: %d/%d, 평균 %.1f s | 대기 자리 크게 틀림: %d/%d (닿음 %d)' % (
                  a['ok'], a['n'], a['touch'], a['t_mean'] or -1, a['t_max'] or -1, 100 * (a['lat_max'] or 0), a['yaw_max'] or 0,
                  a['acc_bad'], a['yaw_bad'], a['retries'], b['ok'], b['n'], b['t_mean'] or -1, w['ok'], w['n'], w['touch']))
    if A.out:
        json.dump(out, open(A.out, 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
