#!/usr/bin/env python3
"""Nav2 도킹 마지막 접근 흉내 (11/26 저녁 실물 'Timed out approaching dock' 을 실물 없이 다시 만듦).

  python3 test_dock_approach.py         # ~20 s

흉내 내는 것 (Nav2 Jazzy 소스를 그대로 옮김):
  - docking_server.approachDock: 10 Hz 루프, 먼저 isDocked (SimpleNonChargingDock: 로봇 중심이 주차 자리 docking_threshold 원 안),
    목표 = 주차 자리 + 앞 0.25 m (backward_projection), dock_approach_timeout 30 s
  - nav2_graceful_controller SmoothControlLaw (k_phi, k_delta, beta 0.4, lambda 2, slowdown_radius 0.25, v 0.05~0.15, w 0.75)
  - 명령이 collision_monitor 를 거침: SlowZone (몸 앞 0.40·옆 0.18 에 가구 = 절반), Approach (몸 + 1 cm 를 지금 명령으로 1 s 그려 닿으면 줄임)
  - 명령 지연 0.3 s (Jetson 부하), TF 멈춤 (5e79ba4: ekf·TF 가 0.5~1.5 s 멈춤) 을 장마다 5 % 확률로
가구: 주차 자리 = 원점 (방향 +x), 가구는 왼쪽, 옆면 y = 0.14 (간격 3 cm + 반폭 11 cm), 길이 65 cm 의 가운데. 대기 자리 1.0 m 뒤.
대기 자리 어긋남: 옆 -12 ~ +15 cm (가구 쪽 +; 실물 자리 찾기 -5.4 cm + 대기 자리 도착 허용 12 cm), 방향 ±5°.
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'nav2'))
import ts_dock_detector as dd  # noqa: E402

FUR = (-0.325, 0.325, 0.14, 0.80)
HX, HY = 0.171, 0.12                       # Approach 발자국 (LIMO 322 x 220 mm + 1 cm)


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


def law(tx, ty, th, kphi, kdel, beta=0.4, lam=2.0, sr=0.25, vmin=0.05, vmax=0.15, wmax=0.75):
    """SmoothControlLaw::calculateRegularVelocity (목표가 로봇 틀 (tx, ty, th))."""
    los = math.atan2(-ty, tx)
    r = math.hypot(tx, ty)
    phi, delta = norm(th + los), norm(los)
    curv = -1.0 / r * (kdel * (delta - math.atan(-kphi * phi)) + (1 + kphi / (1 + (kphi * phi) ** 2)) * math.sin(delta))
    v = vmax / (1 + beta * abs(curv) ** lam)
    v = max(vmin, min(vmax, min(vmax * r / sr, v)))
    w = max(-wmax, min(wmax, curv * v))
    return (w / curv if curv != 0 else v), w


def hits(x, y, h, hx=HX, hy=HY):
    x0, x1, y0, y1 = FUR
    c, s = math.cos(h), math.sin(h)
    for px, py in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)):
        wx, wy = x + c * px - s * py, y + s * px + c * py
        if x0 <= wx <= x1 and y0 <= wy <= y1:
            return True
    for fx, fy in ((x0, y0), (x1, y0)):
        lx, ly = c * (fx - x) + s * (fy - y), -s * (fx - x) + c * (fy - y)
        if abs(lx) <= hx and abs(ly) <= hy:
            return True
    return False


def approach_scale(x, y, h, v, w, T=1.0, dt=0.05):
    def ok(k):
        px, py, ph = x, y, h
        for _ in range(int(T / dt)):
            px += k * v * dt * math.cos(ph)
            py += k * v * dt * math.sin(ph)
            ph += k * w * dt
            if hits(px, py, ph):
                return False
        return True
    if ok(1.0):
        return 1.0
    lo, hi = 0.0, 1.0
    for _ in range(12):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if ok(m) else (lo, m)
    return lo


def slow(x, y, h):
    x0, x1, y0, _ = FUR
    c, s = math.cos(h), math.sin(h)
    for k in range(21):
        fx = x0 + (x1 - x0) * k / 20
        lx, ly = c * (fx - x) + s * (y0 - y), -s * (fx - x) + c * (y0 - y)
        if -0.17 <= lx <= 0.40 and abs(ly) <= 0.18:
            return 0.5
    return 1.0


def run(e0, h0, kphi, kdel, follow_m, stall_p=0.05, lat=3, seed=0, T=30.0, thr=0.03):
    rnd = random.Random(seed)
    x, y, h = -1.0, e0, math.radians(h0)
    bel, freeze, q, t, dt = (x, y, h), 0.0, [], 0.0, 0.1
    bias = rnd.gauss(0, 0.005)                                  # 자리 찾기 옆 치우침
    while t < T:
        if freeze > 0:
            freeze -= dt
        else:
            bel = (x, y, h)
            if rnd.random() < stall_p:
                freeze = rnd.uniform(0.5, 1.5)
        bx, by, bh = bel
        dx, dy, _ = dd.follow_along(0.0, bias + rnd.gauss(0, 0.002), 0.0, bx, by, follow_m) if follow_m else (0.0, bias, 0)
        if math.hypot(bx - dx, by - dy) < thr:                   # isDocked
            return True, t, y, math.degrees(h)
        tx, ty = dx + 0.25 - bx, dy - by
        c, s = math.cos(bh), math.sin(bh)
        q.append(law(c * tx + s * ty, -s * tx + c * ty, -bh, kphi, kdel))
        v, w = q.pop(0) if len(q) > lat else (0.0, 0.0)
        k = slow(x, y, h)
        v, w = v * k, w * k
        k = approach_scale(x, y, h, v, w)
        v, w = v * k, w * k
        for _ in range(10):
            x += v * dt / 10 * math.cos(h)
            y += v * dt / 10 * math.sin(h)
            h += w * dt / 10
        if hits(x, y, h, 0.161, 0.11):
            return False, t, y, None
        t += dt
    return False, t, y, None


def score(kphi, kdel, follow_m, stall_p):
    n = tot = 0
    ts, yaws, lats = [], [], []
    for e0 in (-0.12, -0.054, 0.0, 0.03, 0.054, 0.08, 0.12, 0.15):
        for h0 in (-5, -2.5, 0, 2.5, 5):
            for sd in range(6):
                ok, t, y, yaw = run(e0, h0, kphi, kdel, follow_m, stall_p, seed=sd)
                tot += 1
                if ok:
                    n += 1
                    ts.append(t)
                    yaws.append(abs(yaw))
                    lats.append(abs(y))
    return n, tot, (max(ts) if ts else 0), (max(yaws) if yaws else 0), (max(lats) if lats else 0)


if __name__ == '__main__':
    rows = [('예전 (k_phi 3, k_delta 2, 따라감 없음)', 3.0, 2.0, 0.0),
            ('지금 (k_phi 8, k_delta 4, 따라감 0.10 m)', 8.0, 4.0, 0.10)]
    fails = []
    for name, kp, kd, fm in rows:
        for sp in (0.0, 0.05):
            n, tot, tmax, ymax, lmax = score(kp, kd, fm, sp)
            print('%-40s TF 멈춤 %2d %%: 성공 %3d/%d, 가장 오래 %.1f s, 끝 방향 최대 %.1f°, 끝 옆 최대 %.1f cm' % (
                name, int(sp * 100), n, tot, tmax, ymax, 100 * lmax))
            if name.startswith('지금') and (n < tot or tmax > 20.0 or lmax > 0.02 or (sp == 0.0 and ymax > 2.0)):
                fails.append('%s 멈춤 %.2f' % (name, sp))
    print('\n결과: %s' % ('모두 통과' if not fails else '실패 ' + ', '.join(fails)))
    sys.exit(1 if fails else 0)
