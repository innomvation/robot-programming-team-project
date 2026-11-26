#!/usr/bin/env python3
"""저장한 가구 자리 (지도 파일) 를 '미리 아는 자리 (prior)' 로 쓰는 규칙 (11/26 리드: 시연 사이에 가구를 옮길 수 있게 '다시 찾기').
ROS 없음 (numpy·yaml 만). nav2/ts_furniture_finder.py 와 시험 test_furniture_prior.py 가 같은 코드를 쓴다.

  1. 주문 때: 지도 파일의 식기함·식탁 자리 근처 (radius_m 0.5 m, yaw_deg 20° 안, 같은 종류·크기) 에서만 찾는다.
     그 창 안에서는 옆면 하나로도 종류를 확정한다 = 길이가 그 종류 변에 맞고, 라이다 반사 색이 그 종류와 다르지 않음.
       반사 색이 없거나 회색이면 길이가 허용 오차 (tol) 안이고 두 끝이 진짜 끝인 변·모서리만.
     창 밖의 비슷한 것 (다른 검은 상자·선반) 은 보지 않는다. hits_min 장이 5 cm·6° 안에서 맞으면 확인.
  2. 다시 찾기 (relearn): 둘러보고 찾은 것을 '제안' 으로 내고, 사람이 확인 (accept) 해야 지도 파일에 저장한다.
지도 파일 (~/.config/ts_demo/map.yaml): 예전 읽는 쪽 (ts_localizer, demo_runner) 과 같게 x/y/yaw 는 출발 자리 (poses.yaml home) 기준,
같은 값의 map 틀 값을 map_x/map_y/map_yaw 로 함께 적는다 (map = home ∘ (x, y, yaw), 위치 추정 노드와 같은 계산).
"""
import math
import os
import time

import yaml

DEFAULTS = {
    'radius_m': 0.5,        # 저장 자리에서 이 안만 (가운데끼리)
    'yaw_deg': 20.0,        # 방향 차 (식기함 180°, 식탁 90° 주기로 봄)
    'size_tol_m': 0.05,     # 저장한 크기와 종류 크기 (geom_detect DEFAULT_SPEC) 차
    'hits_min': 3,          # 이만큼의 장이 같은 자리로 맞아야 확인
    'agree_m': 0.05,        # 같은 자리로 볼 거리
    'agree_deg': 6.0,       # 같은 자리로 볼 방향 차
    'looks': 2,             # 저장 자리 근처를 이만큼 보고도 못 찾으면 '옮겨진 것 같음' -> 넓게 찾기
}
NAME = {'holder': '식기함', 'table': '식탁'}
STALE_TEXT = '가구가 옮겨진 것 같아요, 다시 찾기 해 주세요'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def wrap_p(a, per):
    """a 를 주기 per 로 (-per/2, per/2] 에."""
    return a - per * round(a / per)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def period(kind):
    """직사각형 방향을 같게 보는 주기. 식탁 (65 x 61) 은 한 변만 보면 61/65 를 못 가려 90° 갈리므로 90° 주기로 맞추고, 방향은 저장값 쪽으로."""
    return math.pi / 2 if kind == 'table' else math.pi


def opts(o=None):
    d = dict(DEFAULTS)
    d.update({k: v for k, v in (o or {}).items() if v is not None})
    return d


# ---------------------------------------------------------------- 지도 파일
def home_of(poses_path):
    if poses_path and os.path.exists(poses_path):
        h = ((yaml.safe_load(open(poses_path)) or {}).get('poses') or {}).get('home')
        if h is not None:
            return (float(h[0]), float(h[1]), float(h[2]))
    return (0.0, 0.0, 0.0)


def load_map(map_path, poses_path=None):
    """지도 파일 -> ([{key, kind, center (map), yaw (map), dims, number}], 머리 정보). 없으면 ([], {})."""
    if not map_path or not os.path.exists(map_path):
        return [], {}
    m = yaml.safe_load(open(map_path)) or {}
    H = (0.0, 0.0, 0.0) if m.get('frame') == 'map' else home_of(poses_path)
    out = []
    for f in m.get('furniture') or []:
        if f.get('kind') not in ('holder', 'table'):
            continue
        w = compose(H, (float(f['x']), float(f['y']), float(f['yaw'])))
        out.append({'key': f.get('id') or f['kind'], 'kind': f['kind'], 'center': [w[0], w[1]], 'yaw': w[2],
                    'dims': [float(f['w']), float(f['h'])], 'number': f.get('number')})
    return out, {k: m.get(k) for k in ('saved', 'saved_unix', 'by', 'frame')}


def map_doc(items, H, by='ts_furniture_finder relearn'):
    """확인된 가구 [{key, kind, x, y, yaw (map), dims, number, frames_agreed, confidence}] -> 지도 파일 내용."""
    fur = []
    for it in items:
        f = compose(inv(H), (it['x'], it['y'], it['yaw']))
        e = {'id': it['key'], 'kind': it['kind'], 'x': round(f[0], 4), 'y': round(f[1], 4), 'yaw': round(f[2], 5),
             'w': float(it['dims'][0]), 'h': float(it['dims'][1]),
             'map_x': round(it['x'], 4), 'map_y': round(it['y'], 4), 'map_yaw': round(it['yaw'], 5),
             'hits': int(it.get('frames_agreed') or 0)}
        if it.get('number'):
            e['number'] = int(it['number'])
        if it.get('corrected'):
            e['corrected'] = True
        fur.append(e)
    now = time.time()
    return {'frame': 'home', 'home_in_map': [round(v, 5) for v in H], 'furniture': fur,
            'saved': time.strftime('%Y-%m-%dT%H:%M:%S%z', time.localtime(now)), 'saved_unix': round(now, 1), 'by': by}


def save_map(map_path, doc):
    os.makedirs(os.path.dirname(map_path) or '.', exist_ok=True)
    if os.path.exists(map_path):
        os.replace(map_path, map_path + '.bak')
    tmp = map_path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=False)
    os.replace(tmp, map_path)


# ---------------------------------------------------------------- 저장 자리 근처에서 한 장 맞추기
def size_ok(prior, spec, tol):
    want = sorted(float(v) for v in spec[prior['kind']]['size'])
    have = sorted(float(v) for v in prior['dims'])
    return all(abs(a - b) <= tol for a, b in zip(want, have))


def to_robot(prior, robot):
    """map 틀 저장 자리 -> LIMO 틀 (robot = LIMO 의 map 자세)."""
    w = compose(inv(robot), (prior['center'][0], prior['center'][1], prior['yaw']))
    return dict(prior, center=[w[0], w[1]], yaw=w[2])


def _evidence(gd, F, f, kind):
    """특징 f 가 kind 라는 근거가 되나 -> (쓸 수 있나, 길이만 엄격히 볼 것인가, 반사 가운데값, 이유)."""
    how = f.get('how')
    if how == 'legs':
        return True, True, None, '다리'
    if how not in ('side', 'corner', 'side1', 'end'):
        return False, True, None, '끝을 모르는 변'
    rk, med = gd.refl_kind(F, f.get('lines') or ())
    if rk is not None and rk != kind:
        return False, True, med, '반사 색이 %s' % NAME.get(rk, rk)
    if rk == kind:
        return True, False, med, '반사 색 일치'
    # 반사 색 없음·회색: 두 끝을 다 본 변·모서리의 길이만으로
    if how in ('side', 'corner'):
        return True, True, med, '길이만 (반사 모름)'
    return False, True, med, '끝을 다 모르고 반사 색도 모름'


def match_frame(gd, det, priors_rb, spec, o=None):
    """한 장 판별 (geom_detect.detect 결과) 에서 저장 자리 근처의 같은 종류를 찾는다.
    priors_rb = LIMO 틀 저장 자리 목록. 반환 {key: {center, yaw (LIMO 틀), how, refl, d, dyaw, by}} (못 찾은 key 는 없음)."""
    o = opts(o)
    F = det['features']
    R, Y = float(o['radius_m']), math.radians(float(o['yaw_deg']))
    out = {}
    for p in priors_rb:
        if not size_ok(p, spec, float(o['size_tol_m'])):
            continue
        per = period(p['kind'])
        best = None
        for f in det['feats']:
            ok, strict, med, by = _evidence(gd, F, f, p['kind'])
            if not ok:
                continue
            for c in f.get('cands') or []:
                if c.get('reject') or c['kind'] != p['kind'] or c.get('merged') or c.get('check'):
                    continue
                if strict and not c.get('strict'):
                    continue
                d = math.hypot(c['center'][0] - p['center'][0], c['center'][1] - p['center'][1])
                dy = abs(wrap_p(c['yaw'] - p['yaw'], per))
                if d > R or dy > Y:
                    continue
                # 표: 거리 + 방향 (같은 변을 61/65 로 본 두 가정 중 저장 방향에 맞는 쪽)
                score = d / R + dy / Y + 0.5 * abs(wrap_p(c['yaw'] - p['yaw'], math.pi)) / math.pi
                if best is None or score < best[0]:
                    yaw = p['yaw'] + wrap_p(c['yaw'] - p['yaw'], per)      # 방향은 저장 방향 쪽 가지로
                    best = (score, {'center': [float(c['center'][0]), float(c['center'][1])], 'yaw': wrap(yaw),
                                    'how': f['how'], 'refl': None if med is None else round(med, 1), 'd': round(d, 3),
                                    'dyaw_deg': round(math.degrees(dy), 1), 'by': by})
        if best:
            out[p['key']] = best[1]
    return out


class PriorVote:
    """저장 자리마다 장별 맞춘 값 (map 틀) 을 모아 hits_min 장이 agree 안에서 같으면 확인."""

    def __init__(self, priors, o=None):
        self.o = opts(o)
        self.priors = {p['key']: p for p in priors}
        self.hits = {k: [] for k in self.priors}
        self.frames = 0

    def frame(self, robot, matches):
        """robot = 그 장의 LIMO map 자세, matches = match_frame 결과 (LIMO 틀)."""
        self.frames += 1
        for k, m in matches.items():
            w = compose(robot, (m['center'][0], m['center'][1], m['yaw']))
            self.hits[k].append((w[0], w[1], w[2], m))

    def result(self, key):
        p, H = self.priors[key], self.hits[key]
        if not H:
            return None
        per = period(p['kind'])
        A, Ay = float(self.o['agree_m']), math.radians(float(self.o['agree_deg']))
        best = []
        for h in H:                      # 가장 많이 모이는 한 점을 기준으로
            g = [q for q in H if math.hypot(q[0] - h[0], q[1] - h[1]) < A and abs(wrap_p(q[2] - h[2], per)) < Ay]
            if len(g) > len(best):
                best = g
        xs, ys = sorted(q[0] for q in best), sorted(q[1] for q in best)
        y0 = best[0][2]
        ym = y0 + sum(wrap_p(q[2] - y0, per) for q in best) / len(best)
        return {'key': key, 'kind': p['kind'], 'x': xs[len(xs) // 2], 'y': ys[len(ys) // 2], 'yaw': wrap(ym), 'dims': list(p['dims']),
                'number': p.get('number'), 'frames_agreed': len(best), 'frames_looked': self.frames,
                'confirmed': len(best) >= int(self.o['hits_min']), 'how': best[0][3]['how'], 'refl': best[0][3]['refl'],
                'moved_m': round(math.hypot(xs[len(xs) // 2] - p['center'][0], ys[len(ys) // 2] - p['center'][1]), 3)}

    def confirmed(self):
        return {k: r for k in self.priors for r in [self.result(k)] if r and r['confirmed']}

    def missing(self):
        c = self.confirmed()
        return [k for k in self.priors if k not in c]


# ---------------------------------------------------------------- 제안 · 확인
def proposal_item(key, kind, x, y, yaw, dims, hits, looked, look_scans, number=None):
    conf = min(1.0, hits / float(max(1, look_scans)))      # 한 번 볼 때 장 수 (look_scans) 중 같은 자리로 맞은 비율
    return {'key': key, 'kind': kind, 'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 5), 'yaw_deg': round(math.degrees(yaw), 1),
            'dims': [round(float(v), 3) for v in dims], 'frames_agreed': int(hits), 'frames_looked': int(looked),
            'confidence': round(conf, 2), 'number': number}


def apply_confirm(proposal, req, now=None, ttl_s=600.0):
    """확인 요청 (dict) 을 제안에 적용 -> (저장할 항목 목록 또는 None, 이유).
    req = {accept: bool, proposal_id?: str, corrections?: {key: {x?, y?, yaw_deg? | yaw?}}} (고칠 값은 map 틀 절대값)."""
    now = time.time() if now is None else now
    if not proposal:
        return None, '확인할 제안이 없음 (먼저 다시 찾기)'
    if req.get('proposal_id') and req['proposal_id'] != proposal['id']:
        return None, '제안 번호가 다름 (%s, 지금 제안 %s)' % (req['proposal_id'], proposal['id'])
    if now - float(proposal['t']) > ttl_s:
        return None, '제안이 오래됨 (%.0f 초 > %.0f 초), 다시 찾기 필요' % (now - float(proposal['t']), ttl_s)
    if not req.get('accept'):
        return None, '취소 (저장 안 함)'
    items = [dict(it) for it in proposal['items']]
    keys = {it['key'] for it in items}
    for k, c in (req.get('corrections') or {}).items():
        if k not in keys:
            return None, '고칠 가구 %s 가 제안에 없음 (%s)' % (k, ', '.join(sorted(keys)))
        if not isinstance(c, dict):
            return None, '고칠 값 형식이 틀림: %s' % k
        it = next(i for i in items if i['key'] == k)
        try:
            if 'x' in c:
                it['x'] = float(c['x'])
            if 'y' in c:
                it['y'] = float(c['y'])
            if 'yaw_deg' in c:
                it['yaw'] = math.radians(float(c['yaw_deg']))
            elif 'yaw' in c:
                it['yaw'] = float(c['yaw'])
        except (TypeError, ValueError):
            return None, '고칠 값이 숫자가 아님: %s' % k
        it['yaw'], it['corrected'] = wrap(it['yaw']), True
        it['yaw_deg'] = round(math.degrees(it['yaw']), 1)
    if not any(i['kind'] == 'holder' for i in items) or not any(i['kind'] == 'table' for i in items):
        return None, '식기함·식탁이 다 있어야 저장 (제안: %s)' % ', '.join(sorted(keys))
    return items, '확인'


def localizer_list(items, verified=True):
    """/ts/localizer/furniture 형식 [{kind, center, yaw, dims, verified, key, number}] (map 틀)."""
    return [{'kind': i['kind'], 'center': [i['x'], i['y']], 'yaw': i['yaw'], 'dims': list(i['dims']), 'verified': verified,
             'key': i['key'], 'number': i.get('number')} for i in items]
