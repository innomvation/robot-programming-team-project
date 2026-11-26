#!/usr/bin/env python3
"""라이다 한 장으로 식기함·식탁을 '크기'로 찾는다 (가르치기 없이). ROS 없음, numpy 만.

  식기함 = 종이컵 다리 4개 위 판 (판 윗면 16 cm 는 라이다 높이 위라 안 보이고, 다리만 점 덩어리로 보인다)
           -> 다리 덩어리(폭 3~9 cm) 3~4개가 등록한 다리 간격 (가로 x 세로) 직사각형을 이루면 식기함.
              추가 검사: 직각, 직사각형 안에 다른 점이 없음, 안 보인 네 번째 다리 자리를 빔이 지나가 버리지 않음.
  식탁   = 곧은 옆면 (라이다에 직선) -> 길이가 등록한 변 (65 / 61 cm) ± 허용 오차이고 두 끝이 '진짜 끝'(뒤 배경으로
           끊기거나 직각 모서리)인 직선. 끝이 다른 물체에 가려졌거나 시야 끝에서 잘렸으면 길이를 모르므로 안 씀.

좌표: base_link (x 앞, y 왼쪽). 라이다는 base_link 앞 lidar_x (실물 0.103 m).
실물 /scan 은 못 잰 빔을 0 으로 준다 -> 여기서는 0 을 '없음(inf)' 으로 바꿔 쓴다 (0 을 가까운 점으로 보면 다리 양옆이 '더 가깝다' 로 보여 다리를 버림).
"""
import itertools
import math

import numpy as np

DEFAULT_SPEC = {
    'holder': {'size': [0.60, 0.40], 'legs': [0.497, 0.312], 'board': [0.60, 0.40], 'leg_w': [0.025, 0.09], 'leg_r': 0.029, 'tol_m': 0.03},
    'table': {'size': [0.65, 0.61], 'tol_m': 0.03},
}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clean_ranges(r, rmin=0.05):
    r = np.asarray(r, float).copy()
    r[~np.isfinite(r) | (r <= rmin)] = np.inf
    return r


def scan_xy(a0, inc, r, lidar_x=0.103):
    r = clean_ranges(r)
    a = a0 + inc * np.arange(len(r))
    with np.errstate(invalid='ignore'):
        P = np.stack([lidar_x + r * np.cos(a), r * np.sin(a)], axis=1)
    return a, r, P


def clusters(a, r, P, rmax=3.0, gap_beams=2):
    """빔 순서대로 이웃 점끼리 묶는다. 반환 [(시작 빔, 끝 빔(포함), 빔 번호 배열)]."""
    ok = np.where(np.isfinite(r) & (r < rmax))[0]
    out, cur = [], []
    inc = float(a[1] - a[0]) if len(a) > 1 else 0.0154
    for i in ok:
        if cur:
            j = cur[-1]
            lim = max(0.06, 3.0 * r[i] * inc * (i - j))
            if i - j > gap_beams or np.linalg.norm(P[i] - P[j]) > lim:
                out.append(np.array(cur))
                cur = []
        cur.append(i)
    if cur:
        out.append(np.array(cur))
    return out


def circle_center(p, radius, sensor):
    """반지름을 아는 원 중심 (라이다 쪽 호). lidar_align.circle_center 와 같은 계산."""
    cen = p.mean(axis=0)
    u = cen - sensor
    u /= max(1e-9, np.linalg.norm(u))
    c = cen + u * radius * 0.6
    if len(p) >= 3:
        for _ in range(8):
            d = p - c
            n = np.maximum(np.linalg.norm(d, axis=1), 1e-9)
            J = -d / n[:, None]
            step, *_ = np.linalg.lstsq(J, -(n - radius), rcond=None)
            c = c + step
            if np.linalg.norm(step) < 1e-5:
                break
    if not np.all(np.isfinite(c)) or np.linalg.norm(c - cen) > 2 * radius or np.dot(c - cen, u) < 0:
        c = cen + u * radius * 0.6
    return c


def split_lines(Q, thr):
    """점 (순서대로) 을 꺾이는 곳에서 나눈다 (split). 반환 [(시작, 끝)] (Q 안 번호, 끝 포함)."""
    out = []
    stack = [(0, len(Q) - 1)]
    while stack:
        s, e = stack.pop()
        if e - s < 2:
            out.append((s, e))
            continue
        A, B = Q[s], Q[e]
        v = B - A
        L = np.linalg.norm(v)
        if L < 1e-6:
            out.append((s, e))
            continue
        n = np.array([-v[1], v[0]]) / L
        d = np.abs((Q[s:e + 1] - A) @ n)
        k = int(np.argmax(d))
        if d[k] > thr and 0 < k < e - s:
            stack.append((s, s + k))
            stack.append((s + k, e))
        else:
            out.append((s, e))
    return sorted(out)


def merge_lines(Q, segs, rms_max=0.007, dev_max=0.02):
    """나눈 조각 중 이웃끼리 한 직선으로 맞으면 다시 합친다 (가까이서 보면 점 흔들림 1 cm 로 한 면이 여러 조각으로 쪼개짐, 실측 scan14)."""
    out = []
    for s, e in segs:
        if out:
            s0, _ = out[-1]
            q = Q[s0:e + 1]
            if len(q) >= 3:
                c, u, n, t, rms = fit_line(q)
                if rms <= rms_max and float(np.max(np.abs((q - c) @ n))) <= dev_max:
                    out[-1] = (s0, e)
                    continue
        out.append((s, e))
    return out


def fit_line(Q):
    c = Q.mean(axis=0)
    w, V = np.linalg.eigh(np.cov((Q - c).T)) if len(Q) > 2 else (None, None)
    u = V[:, 1] if V is not None else (Q[-1] - Q[0]) / max(1e-9, np.linalg.norm(Q[-1] - Q[0]))
    n = np.array([-u[1], u[0]])
    t = (Q - c) @ u
    return c, u, n, t, float(np.sqrt(np.mean(((Q - c) @ n) ** 2)))


def extract(a0, inc, ranges, lidar_x=0.103, spec=None, inten=None):
    """스캔 -> 특징: 다리 덩어리, 직선 조각. 다른 판별 함수들이 쓴다. inten (라이다 반사 세기, ranges 와 같은 길이) 이 있으면
    직선마다 반사 세기 가운데값 'refl' 을 단다 (없으면 None)."""
    I = np.asarray(inten, float) if inten is not None and len(inten) == len(ranges) else None
    spec = spec or DEFAULT_SPEC
    import warnings
    warnings.filterwarnings('ignore', category=RuntimeWarning, module=__name__)
    raw = np.asarray(ranges, float)
    a, r, P = scan_xy(a0, inc, ranges, lidar_x)
    sensor = np.array([lidar_x, 0.0])
    cl = clusters(a, r, P)
    legs, lines = [], []
    hs = spec['holder']
    for c in cl:
        Q = P[c]
        width = float(np.linalg.norm(Q[-1] - Q[0]))
        rmean = float(np.mean(r[c]))
        # 앞뒤 빔이 둘 다 더 가까우면 = 다른 물체 사이 틈으로 보인 뒤쪽 -> 다리 아님
        closer = 0
        for nb in (c[0] - 1, c[-1] + 1):
            if 0 <= nb < len(r) and np.isfinite(r[nb]) and r[nb] < rmean - 0.04:
                closer += 1
        if hs['leg_w'][0] <= width <= hs['leg_w'][1] and len(c) >= 2 and rmean < 2.2 and closer < 2:
            ext = np.ptp((Q - Q.mean(axis=0)) @ (Q[-1] - Q[0]) / max(width, 1e-6)) if width > 0 else 0
            legs.append({'c': circle_center(Q, float(hs['leg_r']), sensor), 'w': width, 'n': int(len(c)), 'r': rmean,
                         'beams': (int(c[0]), int(c[-1])), 'ext': float(ext)})
        if len(c) >= 5 and width > 0.15:
            thr = 0.015
            for s, e in merge_lines(Q, split_lines(Q, thr)):
                if e - s + 1 < 5:
                    continue
                q = Q[s:e + 1]
                cc, u, n, t, rms = fit_line(q)
                if rms > 0.012:
                    continue
                if u @ (q[-1] - q[0]) < 0:
                    u, n, t = -u, -n, -t
                b0, b1 = int(c[s]), int(c[e])
                refl = None
                if I is not None:
                    v = I[c[s:e + 1]]
                    v = v[np.isfinite(v) & (v > 0)]
                    refl = float(np.median(v)) if len(v) >= 3 else None
                lines.append({'c': cc, 'u': u, 'n': n, 'p0': cc + u * t.min(), 'p1': cc + u * t.max(), 'len': float(np.ptp(t)),
                              'rms': rms, 'npts': int(e - s + 1), 'beams': (b0, b1), 'cl': (int(c[0]), int(c[-1])), 'refl': refl})
    return {'a': a, 'r': r, 'P': P, 'legs': legs, 'lines': lines, 'sensor': sensor, 'inc': inc, 'zero': np.isfinite(raw) & (raw <= 0.05),
            'inten': I, 'refl_split': float((spec.get('table') or {}).get('refl_split', REFL_SPLIT)),
            'graze_deg': float(spec['table'].get('graze_deg', 45.0)),
            'refl': tuple(float(x) for x in spec['table'].get('refl', (0.45, 0.2, 0.85, 0.1)))}


def _next_valid(F, b, step, look=4):
    """끝 빔 b 다음 (step 방향) 으로 look 빔 안에서 처음 잰 빔 번호 (실물 드라이버는 끊기는 곳 빔을 0 으로 줌 -> 0 은 건너뜀). 없으면 None."""
    r, n_all = F['r'], len(F['r'])
    for k in range(1, look + 1):
        j = b + step * k
        if j < 0 or j >= n_all:
            return None
        if np.isfinite(r[j]):
            return j
    return None


GRAZE_JUMP = 0.30       # 끝 다음 잰 빔이 이보다 멀면 '비스듬해서 끊김' 이 아니라 진짜 끝 (11/25 실물 식기함 긴 변 끝: 1.50 -> 다음 2.68 m)
STUB_PTS = 3            # 같은 덩어리에서 직선 끝 너머 남은 점이 이보다 적으면 그 끝은 끝 (11/25 실물 식탁: 섞인 빔 1 개, 식기함: 모서리 2 점)
CORNER_TURN_DEG = 45.0  # 직선 끝 너머 남은 점들이 직선 연장에서 이보다 꺾이면 모서리 (짧은 검은 옆면은 점이 5 개 안 돼 직선이 안 됨, 11/25 실물)


def _end_kind(F, ln, end):
    """직선 끝이 진짜 끝인가: 'free' (다음 빔이 없거나 더 멀다 = 끝 뒤로 배경), 'corner' (같은 덩어리에서 직각으로 꺾임),
    'occluded' (다음 빔이 더 가깝다 = 가려짐), 'fov' (시야 끝), 'cont' (비슷한 방향으로 이어짐), 'graze' (비스듬해 끝을 모름)."""
    r, n_all = F['r'], len(F['r'])
    b = ln['beams'][1] if end == 1 else ln['beams'][0]
    step = 1 if end == 1 else -1
    cl0, cl1 = ln['cl']
    inside = (cl0 <= b + step <= cl1)
    if inside:            # 같은 덩어리가 이어짐 -> 이어진 직선과 각도
        for o in F['lines']:
            if o is ln or o['cl'] != ln['cl']:
                continue
            if (end == 1 and o['beams'][0] in (b, b + 1, b + 2)) or (end == 0 and o['beams'][1] in (b, b - 1, b - 2)):
                ang = math.degrees(math.acos(min(1.0, abs(float(o['u'] @ ln['u'])))))
                return 'corner' if ang > 60 else 'cont'
        # 이어진 직선이 없음 (남은 점이 5 개 안 됨): 남은 점이 몇 개뿐이면 끝, 직선 연장에서 꺾이면 모서리
        rest = [j for j in (range(b + 1, cl1 + 1) if end == 1 else range(b - 1, cl0 - 1, -1)) if np.isfinite(r[j])]
        if len(rest) < STUB_PTS:
            kind = 'free'
        else:
            v = F['P'][rest[-1]] - F['P'][b]
            ext = ln['u'] * step
            cosv = float(v @ ext) / max(1e-9, float(np.linalg.norm(v)))
            if cosv > math.cos(math.radians(CORNER_TURN_DEG)):
                return 'cont'
            return 'corner'
    else:
        nb = b + step
        if nb < 0 or nb >= n_all:
            return 'fov'
        j = _next_valid(F, b, step)
        if j is None:
            if b + step * 5 < 0 or b + step * 5 >= n_all:
                return 'fov'
            kind = 'free'                      # 끝 뒤로 못 잰 빔만 (배경이 멀거나 반사 없음)
        else:
            kind = 'occluded' if r[j] < r[b] - 0.03 else 'free'
    if kind == 'free':
        j = _next_valid(F, b, step)
        if j is not None and r[j] > r[b] + GRAZE_JUMP:
            return 'free'                      # 끝 바로 뒤가 훨씬 멂 = 판 끝 너머 배경 (비스듬히 끊긴 것이 아님)
        # 빔이 면을 아주 비스듬히 스치는 끝(검은 면은 비스듬하면 반사가 안 옴)은 실제 모서리보다 앞에서 끊긴다 -> 길이를 모름
        p = F['P'][b]
        v = p - F['sensor']
        rng = max(1e-9, float(np.linalg.norm(v)))
        cosi = abs(float(v @ ln['n'])) / rng          # cos(입사각)
        # 검은 면 반사 모델 (11/18 실측 스캔): 반사가 오는 가장 비스듬한 각이 거리에 따라 줄어든다 (0.5 m 77°, 1 m 63°, 1.5 m 47°, 2 m+ 32°)
        # = cos(입사각) > clip(k r, lo, hi). 끝이 그 문턱 + margin 보다 비스듬하면 그 뒤는 '안 보였을 수 있음' -> 진짜 끝인지 모름
        k, lo, hi, mg = F.get('refl', (0.45, 0.2, 0.85, 0.1))
        if cosi < min(0.99, max(lo, min(hi, k * rng)) + mg) or cosi < math.sin(math.radians(F.get('graze_deg', 45.0))):
            return 'graze'
    return kind


def points_in_rect(P, center, yaw, half, shrink):
    c, s = math.cos(yaw), math.sin(yaw)
    d = P - np.asarray(center)
    lx, ly = d @ np.array([c, s]), d @ np.array([-s, c])
    hx, hy = half[0] - shrink, half[1] - shrink
    ok = np.isfinite(lx)
    return int(np.sum(ok & (np.abs(lx) < hx) & (np.abs(ly) < hy)))


def beam_passes(F, p, margin=0.08):
    """점 p 쪽 빔이 p 보다 margin 넘게 멀리까지 갔나 (그 자리에 물체가 없음). 시야 밖·못 잰 빔이면 None (모름)."""
    s = F['sensor']
    d = p - s
    ang = math.atan2(d[1], d[0])
    a = F['a']
    i = int(round((ang - a[0]) / F['inc']))
    if i < 1 or i >= len(a) - 1:
        return None
    rr = F['r'][i - 1:i + 2]
    rr = rr[np.isfinite(rr)]
    if not len(rr):
        return None
    dist = float(np.linalg.norm(d))
    if float(rr.min()) > dist + margin:
        return True
    return False


def find_holders(F, spec=None, kind='holder'):
    """다리 3~4개가 다리 간격 직사각형을 이루는 후보 (kind = holder / table, 같은 모델에 다리 간격만 다름).
    다리 간격은 사람이 재서 적지 않는다 (리드 11/19): 설정·지난 학습값 legs 는 '대략값' 이고, 직각으로 만나는 두 다리 간격이
    그 값 ± legs_tol (기본 7 cm) 안이면 후보로 받아 **잰 간격 그대로** 직사각형 모델을 만든다 (실행기가 여러 각도에서 모아 학습).
    반환 [{'center', 'yaw'(긴 변 방향, ±90° 안), 'n_legs', 'sides' (L, W, D 잰 값), 'meas' (L, W), 'dev' (대략값과 차), 'rms', 'score'}]."""
    spec = spec or DEFAULT_SPEC
    hs = dict(spec['holder'])
    hs.update({k: v for k, v in (spec.get(kind) or {}).items() if v is not None})
    if not hs.get('legs'):
        return []
    Lr, Wr = float(hs['legs'][0]), float(hs['legs'][1])
    tol = float(hs.get('legs_tol', 0.07))
    tol_fit = float(hs.get('tol_m', 0.03))
    legs = F['legs']
    C = np.array([g['c'] for g in legs]).reshape(-1, 2)
    out = []
    for j in range(len(C)):                       # j = 직각 꼭짓점
        for i, k in itertools.permutations(range(len(C)), 2):
            if len({i, j, k}) < 3:
                continue
            a_, b_ = C[i] - C[j], C[k] - C[j]
            la_, lb_ = np.linalg.norm(a_), np.linalg.norm(b_)
            if not (abs(la_ - Lr) <= tol and abs(lb_ - Wr) <= tol) or la_ < lb_:
                continue
            cosang = float(a_ @ b_) / (la_ * lb_)
            if abs(cosang) > math.sin(math.radians(8)):
                continue
            Lm, Wm = float(la_), float(lb_)
            model = np.array([[sx * Lm / 2, sy * Wm / 2] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            # 모델: j = (-L/2,-W/2), i = (+L/2,-W/2), k = (-L/2,+W/2), 4번째 = i + k - j
            yaw = math.atan2(a_[1], a_[0])
            ex, ey = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
            sg = 1.0 if float(b_ @ ey) >= 0 else -1.0
            cen = C[j] + ex * Lm / 2 + sg * ey * Wm / 2
            pred = [cen + m[0] * ex + m[1] * sg * ey for m in model]
            used, pairs = set(), []
            for m_i, q in enumerate(pred):
                d = np.linalg.norm(C - q, axis=1)
                kk = int(np.argmin(d))
                if d[kk] < tol_fit * 1.5 and kk not in used:
                    pairs.append((m_i, kk))
                    used.add(kk)
            if len(pairs) < 3:
                continue
            M = model[[p[0] for p in pairs]] * np.array([1.0, sg])
            Q = C[[p[1] for p in pairs]]
            mc, qc = M.mean(axis=0), Q.mean(axis=0)
            A, B = M - mc, Q - qc
            th = math.atan2(float(np.sum(A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0])), float(np.sum(A[:, 0] * B[:, 0] + A[:, 1] * B[:, 1])))
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            t = qc - R @ mc
            res = Q - (M @ R.T + t)
            rms = float(np.sqrt(np.mean(np.sum(res ** 2, axis=1))))
            if rms > 0.025:
                continue
            missing = [m for m in range(4) if m not in [p[0] for p in pairs]]
            why = None
            for m in missing:          # 안 보인 다리 자리를 빔이 지나가 버리면 그 자리에 다리가 없다 -> 아님
                q = R @ (model[m] * np.array([1.0, sg])) + t
                if beam_passes(F, q, margin=0.10):
                    why = '4번째 다리 자리가 비어 있음'
            inside = points_in_rect(F['P'], t, th, (Lm / 2, Wm / 2), 0.045)
            if inside >= 2:
                why = '직사각형 안에 점 %d' % inside
            sides = {}
            for (m1, q1), (m2, q2) in itertools.combinations(pairs, 2):
                dm = np.linalg.norm(model[m1] - model[m2])
                key = 'L' if abs(dm - Lm) < 1e-6 else ('W' if abs(dm - Wm) < 1e-6 else 'D')
                sides.setdefault(key, []).append(float(np.linalg.norm(C[q1] - C[q2])))
            ws = [legs[p[1]]['w'] for p in pairs]
            sd = {k: round(float(np.mean(v)), 3) for k, v in sides.items()}
            meas = (sd.get('L', Lm), sd.get('W', Wm))
            dev = float(math.hypot(meas[0] - Lr, meas[1] - Wr))
            if why is None and 'D' in sd and abs(sd['D'] - math.hypot(meas[0], meas[1])) > 0.02:
                why = '대각 %.3f 이 직사각형 (%.3f) 과 안 맞음' % (sd['D'], math.hypot(meas[0], meas[1]))
            if why is None and dev > tol_fit and len(pairs) < 4:
                why = '대략값과 %.0f cm 다른 크기는 다리 4 개가 다 보여야 씀' % (100 * dev)
            cand = {'kind': kind, 'center': t.tolist(), 'yaw': wrap(th) if abs(wrap(th)) <= math.pi / 2 else wrap(th + math.pi),
                    'n_legs': len(pairs), 'legs': [C[p[1]].tolist() for p in pairs], 'rms': rms,
                    'sides': sd, 'meas': [round(float(meas[0]), 4), round(float(meas[1]), 4)], 'dev': round(dev, 4),
                    'leg_w': round(float(np.mean(ws)), 3), 'reject': why, 'score': len(pairs) * 10 - rms * 100 - dev * 50}
            if not any(np.linalg.norm(np.array(o['center']) - t) < 0.05 for o in out):
                out.append(cand)
    out.sort(key=lambda c: (c['reject'] is not None, -c['score']))
    return out


GOOD_END = ('free', 'corner')
REFL_SPLIT = 25.0       # 라이다 반사 세기 경계 (11/25 실물 scan.json: 검은 식기함 옆면 가운데값 11, 흰 식탁 옆면 42~43, 선반·벽 22~29)
REFL_DARK = 0.7         #   검정 = 가운데값 <= 경계 x 이것 (17.5), 흰색 = >= 경계 x REFL_WHITE (35). 사이 (선반·벽 회색) 는 반사로 안 가림
REFL_WHITE = 1.4
SIDE1_MIN = 0.45        # 끝을 다 모르는 한 변도 이보다 길고 반사 색이 분명하면 그 색 종류의 긴 변으로 본다 (식기함 짧은 변 40 + tol 보다 김)
AMB_EXTRA = 0.015       # 다른 종류가 tol 보다 이만큼 더 넓게도 맞으면 '애매' (식기함 긴 변 0.60 ↔ 식탁 0.61: 0.575 를 식기함으로 단정하지 않게)
SP_MAX = 0.035          # (예전) 고정 빔 간격 한계. 지금은 _end_ok / _sp_tol 로 거리에 따라 (11/25 실물 2.6 m 식탁 끝 반 간격 0.0205 > 0.0175 로 버림)
END_HALF_MAX = 0.03     # 끝 빔 간격의 절반 (= 끝 위치 흔들림, 빔 각 x 거리 / 2) 이 이보다 크면 (약 3.9 m 넘게 멀면) 그 끝은 길이에 안 씀
SP_FREE = 0.01          # 끝 흔들림이 이 안이면 허용 오차 그대로, 넘는 만큼은 길이 허용 오차에 더한다 (먼 끝일수록 길이를 덜 엄격히)


def _half_sp(F, b):
    return 0.5 * float(F['r'][b]) * F['inc'] if np.isfinite(F['r'][b]) else 0.0


def _end_ok(F, b):
    return _half_sp(F, b) <= END_HALF_MAX


def _sp_tol(F, *bs):
    """끝 빔들의 위치 흔들림이 SP_FREE 를 넘는 만큼 (길이 허용 오차에 더함)."""
    return sum(max(0.0, _half_sp(F, b) - SP_FREE) for b in bs)


def _end_add(F, b, step):
    """끝점 보정 = 끝 빔 간격의 절반 (진짜 끝은 마지막 점과 다음 빔 사이). 실물 드라이버는 거리가 끊기는 곳 빔을 0 으로 주는데
    어느 쪽 빔을 지우는지 확인 못 해서 (가짜 세상: 먼 쪽) 한 칸을 더하지 않는다 (더하면 가짜 세상에서 0.69 처럼 길게 잼)."""
    return _half_sp(F, b)


def side_fits(L, exact, dims, tol):
    """변 길이 L 이 등록 치수 dims 의 어느 변과 맞나 (번호 목록). exact=False (한쪽 끝이 가려짐·시야 밖) 이면 L 은 '최소 길이'."""
    return [k for k, d in enumerate(dims) if (abs(L - d) <= tol if exact else L <= d + tol)]


def rays_through(F, center, yaw, half, shrink=0.05):
    """라이다에서 스캔 점까지 빔이 직사각형 안(가장자리 shrink 안쪽)을 지나간 수. 물체가 정말 있으면 빔이 그 안을 못 지나간다
    (방 모서리처럼 오목한 L 자, 벽 앞 빈 곳을 직사각형으로 잘못 본 경우를 거른다)."""
    P = F['P'][np.isfinite(F['r'])]
    s = F['sensor']
    c, si = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, si], [-si, c]])
    s_l = R @ (s - np.asarray(center))
    D = (P - s) @ R.T
    hx, hy = max(0.01, half[0] - shrink), max(0.01, half[1] - shrink)
    t0, t1 = np.zeros(len(D)), np.ones(len(D))
    ok = np.ones(len(D), bool)
    for k, h in ((0, hx), (1, hy)):
        d = D[:, k]
        with np.errstate(divide='ignore', invalid='ignore'):
            ta, tb = (-h - s_l[k]) / d, (h - s_l[k]) / d
        lo, hi = np.minimum(ta, tb), np.maximum(ta, tb)
        par = np.abs(d) < 1e-12
        ok &= ~(par & (np.abs(s_l[k]) >= h))
        lo, hi = np.where(par, -np.inf, lo), np.where(par, np.inf, hi)
        t0, t1 = np.maximum(t0, lo), np.minimum(t1, hi)
    return int(np.sum(ok & (t0 < t1)))


def _rect_cand(F, kind, dims, center, yaw, how, sides, spec):
    half = (dims[0] / 2, dims[1] / 2)
    yaw = wrap(yaw) if abs(wrap(yaw)) <= math.pi / 2 else wrap(yaw + math.pi)
    inside = points_in_rect(F['P'], center, yaw, half, 0.04)
    thru = rays_through(F, center, yaw, half)
    s = F['sensor'] - np.asarray(center)
    sl = (abs(s @ np.array([math.cos(yaw), math.sin(yaw)])), abs(s @ np.array([-math.sin(yaw), math.cos(yaw)])))
    why = None
    if sl[0] < half[0] and sl[1] < half[1]:
        why = '라이다가 직사각형 안'
    elif inside >= 2:
        why = '직사각형 안에 점 %d' % inside
    elif thru >= 3:
        why = '빔 %d 개가 직사각형 안을 지나감' % thru
    return {'kind': kind, 'center': [float(center[0]), float(center[1])], 'yaw': yaw, 'dims': list(dims), 'how': how,
            'sides': sides, 'reject': why}


def _corner_has_known_side(f, kinds):
    """모서리 특징: 두 끝이 진짜 끝인(exact) 변 중 하나라도 어느 종류의 상판 변 길이 ± tol 과 맞나."""
    sd = f['sides']
    for k_ in ('a', 'b'):
        L, exact = sd[k_]
        if not exact:
            continue
        for kind, (dims, tol) in kinds.items():
            if any(abs(L - d) <= tol for d in dims):
                return True
    return False


def resolvable(f, spec=None):
    """애매 특징을 구역(고정 배치)·깊이로 가를 수 있나 (리드 11/22): 두 끝이 진짜 끝인 한 변('side'), 또는 진짜 길이 변이 기대 길이와
    맞는 모서리만. 한 끝 후보('end')·잘린 변('partial')·두 변이 다 잘린 모서리는 안 됨 (11/19 20:04: 그런 것으로는 새로 등록하지 않음)."""
    if f.get('how') == 'side':
        return True
    if f.get('how') != 'corner':
        return False
    spec = spec or DEFAULT_SPEC
    kinds = {k: ([float(v) for v in spec[k]['size']], float(spec[k].get('tol_m', 0.03))) for k in ('holder', 'table') if spec.get(k, {}).get('size')}
    return _corner_has_known_side(f, kinds)


def refl_kind(F, line_ids):
    """직선들 점의 반사 세기 가운데값 -> 'holder' (검정) / 'table' (흰색) / None (반사 없음·회색)."""
    I = F.get('inten')
    if I is None:
        return None, None
    v = []
    for li in line_ids:
        b0, b1 = F['lines'][li]['beams']
        x = I[min(b0, b1):max(b0, b1) + 1]
        v.extend(x[np.isfinite(x) & (x > 0)].tolist())
    if len(v) < 5:
        return None, None
    med = float(np.median(v))
    sp = float(F.get('refl_split', REFL_SPLIT))
    return ('holder' if med <= sp * REFL_DARK else 'table' if med >= sp * REFL_WHITE else None), med


def merge_near(cands, d=0.15):
    """같은 종류 후보 중 가운데가 d 안인 것 (한 변을 식탁 61 변·65 변 둘로 본 것, 2 cm 차) 을 하나로: 가운데 = 평균,
    방향·치수 = 잰 변 길이에 더 맞는 것 ('fit' 작은 것). 버리지 않는다 (11/25 실물: 둘 다 버려 '다가가 봄' 만 반복)."""
    out = []
    for c in cands:
        for g in out:
            if g[0]['kind'] == c['kind'] and math.hypot(g[0]['center'][0] - c['center'][0], g[0]['center'][1] - c['center'][1]) < d:
                g.append(c)
                break
        else:
            out.append([c])
    res = []
    for g in out:
        if len(g) == 1:
            res.append(g[0])
            continue
        best = dict(min(g, key=lambda c: c.get('fit', 0.0)))
        best['center'] = [float(np.mean([c['center'][0] for c in g])), float(np.mean([c['center'][1] for c in g]))]
        best['merged_n'] = len(g)
        res.append(best)
    return res


def find_rects(F, spec=None):
    """곧은 옆면(스커트) 직사각형 윤곽으로 식기함·식탁을 판별한다.
    직선 조각 -> 직각으로 만나는 두 조각(모서리) 또는 두 끝이 진짜 끝인 한 조각 -> 변 길이를 등록 치수(± tol)와 맞춘다.
    한쪽 끝이 가려졌거나 시야 밖이면 그 변 길이는 '최소 길이'로만 쓴다.
    반환 [{'kind': 'holder'|'table'|'ambiguous', 'cands': [후보...], 'how', 'sides'}] (후보 = 종류별 가운데·방향)."""
    spec = spec or DEFAULT_SPEC
    kinds = {k: ([float(v) for v in spec[k]['size']], float(spec[k].get('tol_m', 0.03))) for k in ('holder', 'table') if spec.get(k, {}).get('size')}
    # 붙은 식탁 두 개 (리드 11/19): 65x61 두 개가 긴 변끼리/짧은 변끼리 붙으면 약 130x61 / 65x122 직사각형 하나 -> '합쳐진 식탁' (종류는 table)
    for i_, ms in enumerate((spec.get('table') or {}).get('merged_sizes') or []):
        kinds['table#m%d' % i_] = ([float(v) for v in ms], float(spec['table'].get('tol_m', 0.03)))
    label = lambda k: k.split('#')[0]
    long_seen = lambda sd: max(float(sd['a'][0]), float((sd.get('b') or (0, 0))[0])) > 0.8   # 합쳐진 식탁 가정은 0.8 m 넘는 변을 봤을 때만
    L = F['lines']
    for ln in L:
        ln['ends'] = (_end_kind(F, ln, 0), _end_kind(F, ln, 1))
    feats, used = [], set()
    # 1) 모서리: 앞 조각의 끝과 다음 조각의 시작이 이웃 빔이고 거의 직각
    for i, a in enumerate(L):
        for j, b in enumerate(L):
            if i == j or b['beams'][0] - a['beams'][1] < 0 or b['beams'][0] - a['beams'][1] > 3:
                continue
            if abs(float(a['u'] @ b['u'])) > math.sin(math.radians(12)):
                continue
            if np.linalg.norm(a['p1'] - b['p0']) > 0.08:
                continue
            # 두 직선의 교점 = 모서리
            A = np.array([a['u'], -b['u']]).T
            try:
                t = np.linalg.solve(A, b['c'] - a['c'])
            except np.linalg.LinAlgError:
                continue
            C = a['c'] + a['u'] * t[0]
            ua = a['p0'] - C
            ub = b['p1'] - C
            la_ = float(np.linalg.norm(ua)) + _end_add(F, a['beams'][0], -1)
            lb_ = float(np.linalg.norm(ub)) + _end_add(F, b['beams'][1], 1)
            if la_ < 0.12 or lb_ < 0.12:
                continue
            ua, ub = ua / np.linalg.norm(ua), ub / np.linalg.norm(ub)
            if float((C - F['sensor']) @ (ua + ub)) < 0:      # 오목한 모서리 (방 구석): 두 변이 라이다 쪽으로 뻗음 -> 물체 아님
                continue
            ea = a['ends'][0] in GOOD_END and _end_ok(F, a['beams'][0])
            eb = b['ends'][1] in GOOD_END and _end_ok(F, b['beams'][1])
            xa, xb = _sp_tol(F, a['beams'][0]), _sp_tol(F, b['beams'][1])
            sides = {'a': (round(la_, 3), ea), 'b': (round(lb_, 3), eb), 'corner': [round(float(C[0]), 3), round(float(C[1]), 3)]}
            cands = []
            for kind, (dims, tol) in kinds.items():
                fa, fb = side_fits(la_, ea, dims, tol + xa + AMB_EXTRA), side_fits(lb_, eb, dims, tol + xb + AMB_EXTRA)
                sa, sb = side_fits(la_, ea, dims, tol), side_fits(lb_, eb, dims, tol)
                sfa, sfb = side_fits(la_, ea, dims, tol + xa), side_fits(lb_, eb, dims, tol + xb)
                for ia in fa:
                    for ib in fb:
                        if ia == ib:
                            continue
                        cen = C + ua * dims[ia] / 2 + ub * dims[ib] / 2
                        long_dir = ua if ia == 0 else ub
                        if '#m' in kind and not long_seen(sides):
                            continue
                        cd = _rect_cand(F, label(kind), dims, cen, math.atan2(long_dir[1], long_dir[0]), 'corner', sides, spec)
                        cd['merged'] = '#m' in kind
                        cd['strict'] = ia in sa and ib in sb
                        cd['strict_far'] = ia in sfa and ib in sfb
                        cd['fit'] = abs(la_ - dims[ia]) * ea + abs(lb_ - dims[ib]) * eb
                        cands.append(cd)
            used.update((i, j))
            feats.append({'how': 'corner', 'sides': sides, 'cands': cands, 'lines': (i, j)})
    # 2) 한 조각: 두 끝이 진짜 끝이면 길이로, 아니면 최소 길이만 (위치는 못 정함 -> 'partial')
    for i, ln in enumerate(L):
        if i in used or ln['len'] < 0.15:
            continue
        Lc = ln['len'] + _end_add(F, ln['beams'][0], -1) + _end_add(F, ln['beams'][1], 1)
        exact = ln['ends'][0] in GOOD_END and ln['ends'][1] in GOOD_END and _end_ok(F, ln['beams'][0]) and _end_ok(F, ln['beams'][1])
        xt = _sp_tol(F, *ln['beams'])
        sides = {'a': (round(Lc, 3), exact), 'ends': ln['ends']}
        cands = []
        if exact:
            n_in = ln['n'] if float(ln['n'] @ (ln['c'] - F['sensor'])) > 0 else -ln['n']
            mid = (ln['p0'] + ln['p1']) / 2
            for kind, (dims, tol) in kinds.items():
                strict = side_fits(Lc, True, dims, tol)
                strict_far = side_fits(Lc, True, dims, tol + xt)
                for k in side_fits(Lc, True, dims, tol + xt + AMB_EXTRA):
                    other = dims[1 - k]
                    cen = mid + n_in * other / 2
                    d = ln['u'] if k == 0 else n_in
                    if '#m' in kind and not long_seen(sides):
                        continue
                    cd = _rect_cand(F, label(kind), dims, cen, math.atan2(d[1], d[0]), 'side', sides, spec)
                    cd['merged'] = '#m' in kind
                    cd['strict'] = k in strict
                    cd['strict_far'] = k in strict_far
                    cd['fit'] = abs(Lc - dims[k])
                    cands.append(cd)
        how = 'side' if exact else 'partial'
        good = [ln['ends'][k] in GOOD_END and _end_ok(F, ln['beams'][k]) for k in (0, 1)]
        if not exact and any(good) and Lc >= 0.15:
            # 한 끝만 진짜 끝 (다른 끝은 가림·시야 밖·비스듬): 그 끝 = 모서리 점, 변 방향 = 직선 -> 이미 등록한 물체 확인용 후보 ('end').
            # 어느 변인지(짧은/긴) 모르므로 가능한 것을 다 내고, 실행기가 등록 위치에 가장 가까운 것만 쓴다 (새로 등록하지는 않음)
            how = 'end'
            n_in = ln['n'] if float(ln['n'] @ (ln['c'] - F['sensor'])) > 0 else -ln['n']
            k0 = 0 if good[0] else 1
            C = ln['p0'] if k0 == 0 else ln['p1']
            ua = ln['u'] if k0 == 0 else -ln['u']
            for kind, (dims, tol) in kinds.items():
                for k in side_fits(Lc, False, dims, tol):
                    other = dims[1 - k]
                    cen = C + ua * dims[k] / 2 + n_in * other / 2
                    d = ua if k == 0 else n_in
                    if '#m' in kind and not long_seen(sides):
                        continue
                    cd = _rect_cand(F, label(kind), dims, cen, math.atan2(d[1], d[0]), 'end', sides, spec)
                    cd['merged'] = '#m' in kind
                    cd['strict'] = True
                    cands.append(cd)
        rk, med = refl_kind(F, (i,))
        if (not exact and rk and Lc >= SIDE1_MIN and 'fov' not in ln['ends'] and 'occluded' not in ln['ends']
                and rk in kinds):
            # 한 변 (끝을 다 모름, 11/25 실물 녹화: 비스듬·0 빔으로 끝이 'cont'/'graze'): 반사 색이 분명하면 그 종류 긴 쪽 변으로 본다.
            # 길이는 '최소 길이' (끝이 잘렸을 수 있음) 로 그 종류 변 + tol 안이어야 함. 한 끝이 진짜 끝이면 그 끝에 맞추고, 아니면 변 가운데에.
            dims, tol = kinds[rk]
            n_in = ln['n'] if float(ln['n'] @ (ln['c'] - F['sensor'])) > 0 else -ln['n']
            k0 = 0 if good[0] else (1 if good[1] else None)
            fit = [k for k in side_fits(Lc, False, dims, tol + xt) if dims[k] + tol >= SIDE1_MIN]
            sc = []
            for k in fit:
                other = dims[1 - k]
                if k0 is None:
                    cen = (ln['p0'] + ln['p1']) / 2 + n_in * other / 2
                    ua = ln['u']
                else:
                    C = ln['p0'] if k0 == 0 else ln['p1']
                    ua = ln['u'] if k0 == 0 else -ln['u']
                    cen = C + ua * dims[k] / 2 + n_in * other / 2
                d = ua if k == 0 else n_in
                cd = _rect_cand(F, rk, dims, cen, math.atan2(d[1], d[0]), 'side1', sides, spec)
                cd['merged'], cd['strict'], cd['fit'] = False, True, abs(Lc - dims[k])
                sc.append(cd)
            if sc:
                how, cands = 'side1', sc
        sides['refl'] = None if med is None else round(med, 1)
        feats.append({'how': how, 'sides': sides, 'cands': cands, 'lines': (i,)})
    for f in feats:
        ok = [c for c in f['cands'] if c['reject'] is None]
        ks = sorted({c['kind'] for c in ok})
        if f['how'] == 'end':        # 한 끝 후보는 늘 '애매' (등록 위치 확인용으로만)
            f['kind'] = 'ambiguous' if ok else None
        elif f['how'] == 'corner' and not _corner_has_known_side(f, kinds):
            # 모서리 두 변이 다 잘린 변(최소 길이) 이거나 어느 기대 길이(상판·다리 간격 ± tol) 와도 안 맞으면 새로 등록하지 않는다.
            # 애매로 두어 등록 위치 확인·다른 각도에서 다시 보기에만 씀 (11/19 20:04 실물: 두 변 0.22·0.337 '최소' 모서리를 식기함으로
            # 등록해 2.8 m 떨어진 선반·의자 쪽으로 감)
            f['kind'] = 'ambiguous' if ok else None
        elif f['how'] == 'side' and ks == ['table'] and 'holder' in {c['kind'] for c in f['cands']}:
            # 한 변만 (두 끝이 진짜 끝) 이고 그 길이가 두 종류 다에 맞음 (식기함 긴 변 60 ≈ 식탁 짧은 변 61): 한쪽 후보가 안쪽 점·빔으로 빠져도
            # 길이로는 못 가림 -> 애매 (11/22 Webots f: 0.599 한 변의 60x40 꽉 찬 상자를 식기함 후보만 빠져 '2번 식탁' 으로 등록).
            # 식탁 직사각형 (깊이 65) 은 식기함 직사각형 (깊이 40) 을 거의 다 품으므로 식기함만 안쪽 점·빔으로 빠지는 것은 끝 오차뿐
            # (반대로 식탁만 빠지면 = 깊이 40 뒤로 빔이 지나감 = 진짜 식기함 근거라 그대로 둠)
            f['kind'] = 'ambiguous' if ok else None
        elif len(ks) == 1:           # 한 종류만: 허용 오차(tol) 안에 드는 것만
            st = [c for c in ok if c['strict']]
            if not st and any(c.get('strict_far') for c in ok):
                # 먼 끝 (빔 간격이 넓어 끝 위치가 흔들림) 때문에만 tol 을 넘음: 길이만으로 단정하지 않고 애매 (반사 색이 있으면 아래에서 가름).
                # 11/23 실물 tb_p046: 2.9 m 의 검은 물건 변 0.558 을 넓힌 허용 오차로 식기함이라 할 뻔함
                f['kind'] = 'ambiguous'
                ok = [c for c in ok if c.get('strict_far')]
            else:
                ok = st
                f['kind'] = ks[0] if ok else None
        else:                        # 두 종류 다 (tol + AMB_EXTRA 안) -> 애매: 기억 위치로 가린다
            f['kind'] = 'ambiguous' if ks else None
        if f['kind'] == 'ambiguous' and f['how'] in ('side', 'corner'):
            # 길이로 못 가린 변 (식기함 60 ≈ 식탁 61): 라이다 반사 색으로 가른다 (검은 식기함 / 흰 식탁, 11/25 실물). 반사가 없거나 회색이면 그대로 애매
            rk, med = refl_kind(F, f['lines'])
            if rk and any(c['kind'] == rk for c in ok):
                f['kind'], f['by'] = rk, 'refl %.0f' % med
                ok = [c for c in ok if c['kind'] == rk]
        if f['kind'] in ('holder', 'table'):
            ok = merge_near(ok)
        f['ok'] = ok
    return feats


def leg_feats(F, spec=None):
    """종이컵 다리 4개 직사각형 모델 (11/19 오후 리드: 식기함·식탁 모두 스커트 없이 검은 상자 상판 + 네 모서리 종이컵 다리).
    라이다 덩어리를 종이컵 원으로 맞춘 중심 3~4 개가 다리 간격 직사각형을 이루면 가구. 종류는 다리 간격 (긴, 짧은) 이 어느
    종류의 대략값(설정 또는 학습값)에 가장 가까운가로 (식기함 49.7 x 31.2 와 식탁 짧은 쪽이 크게 다름). 대략값과 3 cm 넘게
    다르면 'check' (처음 보는 크기 -> 실행기가 '확인 필요' 로 알림). 상판 = 잰 다리 직사각형 + 상판이 다리 중심보다 나온 양
    ((size - legs)/2, 종류별 대략값). 직선 윤곽(find_rects) 과 같은 꼴로 낸다."""
    spec = spec or DEFAULT_SPEC
    out = []
    used = []
    cands = []
    for kind in ('holder', 'table'):
        ks = spec.get(kind) or {}
        if not ks.get('legs') or not ks.get('size'):
            continue
        over = [(float(ks['size'][i]) - float(ks['legs'][i])) / 2 for i in (0, 1)]
        for h in find_holders(F, spec, kind):
            if h['reject']:
                continue
            dims = [round(h['meas'][0] + 2 * over[0], 4), round(h['meas'][1] + 2 * over[1], 4)]
            cands.append((h['dev'], -h['score'], kind, dims, h))
    for dev, _, kind, dims, h in sorted(cands, key=lambda x: (x[0], x[1])):      # 대략값에 가장 가까운 종류 먼저
        cen = np.asarray(h['center'])
        if any(np.linalg.norm(cen - u) < 0.25 for u in used):
            continue                       # 같은 다리 무리를 두 종류로 쓰지 않음
        used.append(cen)
        tol = float((spec.get(kind) or {}).get('tol_m', 0.03))
        c = {'kind': kind, 'center': h['center'], 'yaw': h['yaw'], 'dims': dims, 'how': 'legs', 'sides': h['sides'], 'reject': None,
             'strict': True, 'meas': h['meas'], 'dev': dev, 'check': dev > tol, 'n_legs': h['n_legs']}
        out.append({'how': 'legs', 'sides': h['sides'], 'cands': [c], 'ok': [c], 'kind': kind, 'n_legs': h['n_legs'],
                    'meas': h['meas'], 'dev': dev, 'check': dev > tol})
    return out


def detect(a0, inc, ranges, lidar_x=0.103, spec=None, inten=None):
    """한 장 판별: {'feats': [...], 'features': F}. feats 의 kind 가 holder/table 이면 그 종류, ambiguous 면 기억 위치로 가린다.
    inten (반사 세기) 을 주면 길이로 애매한 변을 반사 색으로 가르고, 끝을 모르는 긴 한 변도 색으로 판별한다 (라이다만)."""
    F = extract(a0, inc, ranges, lidar_x, spec, inten)
    feats = find_rects(F, spec) + leg_feats(F, spec)
    return {'feats': feats, 'features': F}


def finder_pick(det, spec=None):
    """가구 찾기 노드 (nav2/ts_furniture_finder.py) 의 한 장 판별 (ROS 없이 실물 녹화로 다시 돌려 볼 수 있게 여기 둠).
    반환 (picks, pend): picks = [(kind, 후보)] (LIMO 틀), pend = [(x, y, 반사)] 못 가린 윤곽의 '가구 가운데 추정' (LIMO 틀).
    pend 가운데 = 변 가운데에서 가구 안쪽으로 깊이 절반 (반사 색으로 식기함 0.40 / 식탁 0.61, 모르면 0.50) - 변 가운데로 가면
    가구 앞에서 다시 그 변만 본다 (11/25 실물)."""
    spec = spec or DEFAULT_SPEC
    F = det['features']
    picks, pend = [], []
    for f in det['feats']:
        cands = [c for c in f.get('cands') or [] if not c.get('reject')]
        kind = f.get('kind')
        if kind in ('holder', 'table'):
            pick = [c for c in f.get('ok') or [] if c['kind'] == kind]
            if len(pick) > 1:
                # 변 하나만 보이면 가운데가 그 변 앞·뒤 두 후보 -> 보이는 변 너머 (LIMO 에서 먼 쪽) 가 가구
                pick = [max(pick, key=lambda c: math.hypot(c['center'][0], c['center'][1]))]
            if pick:
                picks.append((kind, pick[0]))
                continue
        rk, med = refl_kind(F, f.get('lines') or ())
        if cands:
            c = cands[0]
            pend.append((float(c['center'][0]), float(c['center'][1]), med))
            continue
        # 끝이 잘린 변 (비스듬함·가려짐·시야 끝): 가구 변 길이 (≤ 65 cm + 허용) 안이고 3 m 안이면 다가가 볼 후보
        for li in f.get('lines') or ():
            ln = F['lines'][li]
            mid = (np.asarray(ln['p0']) + np.asarray(ln['p1'])) / 2
            if 0.25 <= ln['len'] <= 0.70 and float(np.hypot(*mid)) < 3.0:
                depth = {'holder': spec['holder']['size'][1], 'table': spec['table']['size'][1]}.get(rk, 0.50)
                n_in = ln['n'] if float(ln['n'] @ (ln['c'] - F['sensor'])) > 0 else -ln['n']
                q = mid + n_in * float(depth) / 2
                pend.append((float(q[0]), float(q[1]), ln.get('refl')))
    return picks, pend


NAME = {'holder': '식기함', 'table': '식탁', 'ambiguous': '애매(식기함/식탁)', None: '아님'}


def fmt_side(s):
    return '%.3f%s' % (s[0], '' if s[1] else '+(최소)')


def describe(det, show_rejects=True):
    out = []
    F = det['features']
    for f in det['feats']:
        if f['how'] == 'partial' and not show_rejects:
            continue
        if f['kind'] is None and not show_rejects:
            continue
        sd = f['sides']
        if f['how'] == 'corner':
            geo = '모서리 (%.2f, %+.2f), 두 변 %s / %s m' % (sd['corner'][0], sd['corner'][1], fmt_side(sd['a']), fmt_side(sd['b']))
        elif f['how'] == 'legs':
            geo = '다리 %d 개, 다리 간격 %s' % (f.get('n_legs', 0), sd)
        else:
            geo = '한 변 %s m (끝 %s/%s%s)' % (fmt_side(sd['a']), sd['ends'][0], sd['ends'][1],
                                           '' if sd.get('refl') is None else ', 반사 %.0f' % sd['refl'])
        line = '%s [%s] %s%s' % (NAME[f['kind']], f['how'], geo, (' (%s)' % f['by']) if f.get('by') else '')
        for c in (f['ok'] if not show_rejects else f['cands']):
            line += '\n     -> %s 가정: 가운데 (%.2f, %+.2f), 긴 변 %+.0f°%s' % (NAME[c['kind']], c['center'][0], c['center'][1],
                                                                   math.degrees(c['yaw']), '' if c['reject'] is None else ' (아님: %s)' % c['reject'])
        out.append(line)
    if not out:
        out.append('곧은 면·직사각형 후보 없음 (다리 덩어리 %d)' % len(F['legs']))
    return out
