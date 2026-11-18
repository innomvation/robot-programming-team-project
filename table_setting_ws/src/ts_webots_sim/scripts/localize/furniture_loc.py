"""11/18 (5) 가구 기준 위치 찾기 계산 (벽 없는 시연장용, 노드: furniture_localizer.py). ROS 없이 시험할 수 있게 계산만.

리드: 실제 시연장(강의실)에는 벽이 없다 -> 벽에 맞추는 AMCL 은 못 쓴다. 가구 배치 = 지도.
  1. 찾기: 라이다 점(odom 좌표)에서 치마 직사각형(곧은 변 + 직각 모서리 + 잰 변 길이)을 찾는다 (semmap_core.fit_skirt, 방 전체 찾기 모드).
     식기함 60 x 40 과 식탁 65 x 61 은 긴 변이 비슷하므로 직각 모서리와 짧은 변 길이(40)로 가른다.
  2. 맞추기: 찾은 직사각형들을 물체 지도(가구 배치)에 맞춘다. 직사각형은 180도(식탁은 거의 정사각형이라 90도도) 대칭이고 식탁 2개는 모양이 같으므로
     한 쌍(찾은 것 하나 = 지도 물체 하나, 대칭 하나)마다 map<-odom 후보를 만들고, 다른 찾은 것들이 지도 물체와 얼마나 맞는지(상대 배치)로 고른다.
  3. 옮겨진 가구: 고른 후보에서 다른 가구들과 상대 배치가 안 맞는 것 = 옮겨진 것 (위치 계산에서 빼고, 물체 지도가 갱신).
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'semantic_map'))
import semmap_core as C  # noqa: E402


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], C.wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def sym_steps(model):
    """직사각형 대칭 (rad). 거의 정사각형(변 차이 6 cm 안)이면 90도도 (라이다로 긴 변을 확실히 못 가름)."""
    sx, sy = model['size']
    return [0.0, math.pi] + ([math.pi / 2, -math.pi / 2] if abs(sx - sy) < 0.06 else [])


def detect_rects(P, sensor_xy, models, pts_all=None, max_per_model=3, sensors_all=None):
    """점 P (N,2) 에서 모델별 치마 직사각형 찾기. 반환 [(모델 이름, (x, y, th), fit)] (점수 높은 것부터, 겹치면 하나만)."""
    P = np.asarray(P, float).reshape(-1, 2)
    out = []
    for mname, m in models.items():
        if not m.get('skirt'):
            continue
        used = np.zeros(len(P), bool)
        hx, hy = m['size'][0] / 2, m['size'][1] / 2
        n_good = 0
        for _ in range(max_per_model * 3):
            # 가장 점수 높은 가설(점이 많은 가까운 다른 가구에 이 모양을 억지로 맞춘 것일 수 있음)이 '믿을 만' 하지 않아도
            # 그 점들을 빼고 계속 찾는다 (예전엔 거기서 멈춰 3 m 밖 식기함을 못 찾았다, 11/19 무작위 배치 시험)
            got = []
            for th0 in (0.0, math.pi / 2):     # fit_skirt 찾기 모드는 사전 방향 ±50도 안만 -> 두 번이면 모든 방향
                f = C.fit_skirt(m, (0.0, 0.0, th0), P, sensor_xy, global_search=True, exclude=used, pts_all=pts_all, sensors_all=sensors_all)
                if f is not None:
                    got.append(f)
            if not got:
                break
            goods = [f for f in got if C.good_skirt(f)]
            if m.get('pair_of'):
                # 붙인 식탁(130 x 61)은 긴 변이 한 식탁(65)보다 길게(0.9 m 넘게) 보여야 한다 (식탁·식기함 하나에 억지로 맞춘 것 버림)
                goods = [f for f in goods if max([v[2] - v[1] for k, v in f['faces'].items() if k[1] == 'y'] or [0.0]) >= 0.9]
            pick = max(goods or got, key=lambda f: f['score'])
            if goods:
                out.append((mname, tuple(float(v) for v in pick['pose']), pick))
                n_good += 1
            for f in got:
                used |= C.rect_boundary_dist(C.to_local(P, f['pose']), hx, hy) < 0.06
            if n_good >= max_per_model or used.all():
                break
    # 같은 자리를 두 모양으로 찾은 것(한 변만 보이면 식기함 60 과 식탁 61 을 못 가름)은 둘 다 남기고 '자리 번호' 를 같게 한다.
    # 맞추기(match_layout)가 상대 배치로 어느 모양인지 고른다
    out.sort(key=lambda d: -d[2]['score'])
    places = []
    res = []
    for d in out:
        for k, pc in enumerate(places):
            if math.hypot(d[1][0] - pc[0], d[1][1] - pc[1]) < 0.3:
                break
        else:
            k = len(places)
            places.append(d[1][:2])
        d[2]['place'] = k
        res.append(d)
    return res


def _ang_err(a, b, steps):
    return min(abs(C.wrap(a - b - s)) for s in steps)


def match_layout(dets, objects, models, tol_xy=0.45, tol_yaw=math.radians(25)):
    """찾은 직사각형(odom) <-> 물체 지도(map). 반환 dict 또는 None:
    T (map<-odom), pairs [(det 번호, 물체 이름, 위치 차 m, 방향 차 rad)], moved [물체 이름: 맞았지만 5 cm·4도 넘게 다른 것], n.
    tol: 가구를 ±0.3 m·±20도 옮겨도 어느 것이 어느 것인지 고를 수 있게 넓게. 위치는 맞은 것 중 '서로 맞는' 무리로 다시 계산."""
    names = list(objects)
    cands = []
    for i, (mn, dp, _) in enumerate(dets):
        for n in names:
            if objects[n]['model'] != mn:
                continue
            o = objects[n]['pose']
            op = (o[0], o[1], math.radians(o[2]))
            for sstep in sym_steps(models[mn]):
                dv = (dp[0], dp[1], C.wrap(dp[2] + sstep))
                T = compose(op, inverse(dv))
                cands.append((T, i, n))
    best = None
    for T, i0, n0 in cands:
        pairs, used, used_pl = [], set(), set()
        err = 0.0
        for j, (mn, dp, fj) in enumerate(dets):
            if fj.get('place', j) in used_pl:
                continue
            q = compose(T, dp)
            bj = None
            for n in names:
                if n in used or objects[n]['model'] != mn:
                    continue
                o = objects[n]['pose']
                e = math.hypot(q[0] - o[0], q[1] - o[1])
                ea = _ang_err(q[2], math.radians(o[2]), sym_steps(models[mn]))
                if e < tol_xy and ea < tol_yaw and (bj is None or e < bj[1]):
                    bj = (n, e, ea)
            if bj:
                used.add(bj[0])
                used_pl.add(fj.get('place', j))
                pairs.append((j, bj[0], bj[1], bj[2]))
                err += bj[1] + 0.3 * bj[2]
        key = (len(pairs), -err)
        if best is None or key > best[0]:
            best = (key, T, pairs)
    if best is None:
        return None
    _, T, pairs = best
    # 다시 계산: 맞은 쌍마다 map<-odom 을 구하고, 서로 6 cm·4도 안으로 모이는 가장 큰 무리(= 안 옮겨진 가구)의 평균
    Ts = []
    for j, n, _, _ in pairs:
        mn, dp, _ = dets[j]
        o = objects[n]['pose']
        op = (o[0], o[1], math.radians(o[2]))
        q = compose(T, dp)
        s_best = min(sym_steps(models[mn]), key=lambda st: abs(C.wrap(q[2] + st - op[2])))
        Ts.append((n, compose(op, inverse((dp[0], dp[1], C.wrap(dp[2] + s_best))))))
    group = []
    for n, Ti in Ts:
        g = [(n2, T2) for n2, T2 in Ts if math.hypot(T2[0] - Ti[0], T2[1] - Ti[1]) < 0.06 and abs(C.wrap(T2[2] - Ti[2])) < math.radians(4)]
        if len(g) > len(group):
            group = g
    th = math.atan2(sum(math.sin(t[2]) for _, t in group), sum(math.cos(t[2]) for _, t in group))
    Tf = (float(np.mean([t[0] for _, t in group])), float(np.mean([t[1] for _, t in group])), th)
    relative = False
    if len(group) < 2 and len(Ts) >= 2:
        # 서로 맞는 무리가 없음 = 맞은 가구가 모두 따로 옮겨짐 -> 벽 없이는 절대 위치를 알 수 없다 (상대 배치만 의미 있음).
        # 식기함을 기준(앵커)으로 둔다 (일은 식기함에서 시작). 다른 가구는 물체 지도가 각각 갱신
        hold = [(n, t) for n, t in Ts if objects[n]['model'] == 'holder']
        group = hold[:1] if hold else Ts[:1]
        Tf = group[0][1]
        relative = True
    gnames = {n for n, _ in group}
    moved = [n for n, _ in Ts if n not in gnames]
    # 믿을 수 있나: 직사각형은 180도 대칭이라 가구 하나로는 못 정하고, 같은 모양 식탁 2개만으로도 서로 바꾼 배치(180도)와 구분이 안 된다.
    # 그래서 식기함 + 다른 가구 하나 이상이 맞아야 믿는다
    has_holder = any(objects[n]['model'] == 'holder' for _, n, _, _ in pairs)
    return {'T': Tf, 'pairs': pairs, 'moved': moved, 'anchor': sorted(gnames), 'n': len(pairs), 'relative': relative,
            'ok': len(pairs) >= 2 and has_holder}


def object_correction(model, pose_odom_pred, P, sensor_xy, pts_all=None, gate=0.3):
    """추적: 물체 예측 자세(odom) 근처에서 치마 맞추기. 반환 잰 자세(odom) 또는 None."""
    f = C.fit_skirt(model, pose_odom_pred, P, sensor_xy, gate=gate, pts_all=pts_all)
    if f is None or not C.good_skirt(f):
        return None
    return tuple(float(v) for v in f['pose'])


def _candidates(dets, objects, models, tol_xy=0.45, tol_yaw=math.radians(25), keep=8):
    """찾은 직사각형으로 map<-odom 후보들 (맞은 수 많은 순, 서로 30 cm·20도 넘게 다른 것만)."""
    names = list(objects)
    scored = []
    for i, (mn, dp, _) in enumerate(dets):
        for n in names:
            if objects[n]['model'] != mn:
                continue
            o = objects[n]['pose']
            op = (o[0], o[1], math.radians(o[2]))
            for sstep in sym_steps(models[mn]):
                T = compose(op, inverse((dp[0], dp[1], C.wrap(dp[2] + sstep))))
                cnt, used_pl = 0, set()
                for j, (mn2, dp2, f2) in enumerate(dets):
                    if f2.get('place', j) in used_pl:
                        continue
                    q = compose(T, dp2)
                    for n2 in names:
                        if objects[n2]['model'] != mn2:
                            continue
                        o2 = objects[n2]['pose']
                        if math.hypot(q[0] - o2[0], q[1] - o2[1]) < tol_xy and _ang_err(q[2], math.radians(o2[2]), sym_steps(models[mn2])) < tol_yaw:
                            cnt += 1
                            used_pl.add(f2.get('place', j))
                            break
                scored.append((cnt, T))
    scored.sort(key=lambda t: -t[0])
    out = []
    for cnt, T in scored:
        if all(math.hypot(T[0] - U[0], T[1] - U[1]) > 0.3 or abs(C.wrap(T[2] - U[2])) > math.radians(20) for _, U in out):
            out.append((cnt, T))
        if len(out) >= keep:
            break
    return out


def localize(P, sensor_xy, objects, models, pts_all=None, gate=0.45, sensors_all=None):
    """한 자리에서 모은 점(odom)으로 map<-odom 구하기. 후보마다 지도의 모든 가구를 예측 자세 근처에서 다시 맞춰(fit_skirt) 확인하고,
    식기함 + 다른 가구 하나 이상이 확인되는 후보 중 확인 수가 많고 오차가 작은 것. 반환 dict (match_layout 과 같은 꼴) 또는 None."""
    dets = detect_rects(P, sensor_xy, models, pts_all=pts_all, sensors_all=sensors_all)
    cands = _candidates(dets, objects, models)
    best = None
    no_holder = []          # 식기함이 안 보였지만 가구 2개 이상이 맞은 후보 (식탁 2개만 보이면 180도 바꾼 배치와 구분이 안 됨)
    for cnt, T in cands:
        Ti = []
        for n, o in objects.items():
            m = models[o['model']]
            op = (o["pose"][0], o['pose'][1], math.radians(o['pose'][2]))
            pred = compose(inverse(T), op)
            f = C.fit_skirt(m, pred, P, sensor_xy, gate=gate, pts_all=pts_all, sensors_all=sensors_all)
            if f is not None and C.good_skirt(f):
                dp = tuple(float(v) for v in f['pose'])
            else:
                # 다시 맞추기가 안 되면 처음 찾은 직사각형 중 같은 모양이 예측 자리 45 cm·25도 안에 있으면 그것 (옮겨진 가구)
                near = [d for d in dets if d[0] == o['model'] and math.hypot(d[1][0] - pred[0], d[1][1] - pred[1]) < gate
                        and _ang_err(d[1][2], pred[2], sym_steps(m)) < math.radians(25)]
                if not near:
                    continue
                dp = min(near, key=lambda d: math.hypot(d[1][0] - pred[0], d[1][1] - pred[1]))[1]
                f = {'rms': 0.01}
            s_best = min(sym_steps(m), key=lambda st: abs(C.wrap(dp[2] + st - pred[2])))
            Ti.append((n, compose(op, inverse((dp[0], dp[1], C.wrap(dp[2] + s_best)))), f['rms']))
        names_ok = [n for n, _, _ in Ti]
        has_holder = any(objects[n]['model'] == 'holder' for n in names_ok)
        if len(Ti) >= 2 and not has_holder:
            # 반대 증거: 이 후보에서 식기함이 있어야 할 자리를 라이다 빔이 뚫고 지나갔나 (지나갔으면 틀린 후보, 가려져 안 보인 것이면 0)
            thru = 0
            for n, o in objects.items():
                if o['model'] != 'holder':
                    continue
                m = models[o['model']]
                pred = compose(inverse(T), (o['pose'][0], o['pose'][1], math.radians(o['pose'][2])))
                thru += C.see_through(pts_all if pts_all is not None else P, sensor_xy if sensors_all is None else sensors_all, pred,
                                      m['size'][0] / 2, m['size'][1] / 2)
            no_holder.append((len(Ti), thru, T, Ti))
            continue
        if len(Ti) < 2:
            continue
        group = []
        for n, Tn, _ in Ti:
            g = [(n2, T2) for n2, T2, _ in Ti if math.hypot(T2[0] - Tn[0], T2[1] - Tn[1]) < 0.06 and abs(C.wrap(T2[2] - Tn[2])) < math.radians(4)]
            if len(g) > len(group):
                group = g
        relative = len(group) < 2
        if relative:
            group = [(n, Tn) for n, Tn, _ in Ti if objects[n]['model'] == 'holder'][:1]
        th = math.atan2(sum(math.sin(t[2]) for _, t in group), sum(math.cos(t[2]) for _, t in group))
        Tf = (float(np.mean([t[0] for _, t in group])), float(np.mean([t[1] for _, t in group])), th)
        spread = max(math.hypot(t[0] - Tf[0], t[1] - Tf[1]) for _, t, _ in Ti)
        key = (len(Ti), len(group), -spread)
        if best is None or key > best[0]:
            # 확인 안 된 지도 가구 중 그 자리가 '비어 보이는'(빔이 뚫고 지나간) 것 = 지도 자리에서 없어짐 (옮겨졌는데 아직 못 본 것)
            missing = []
            for n, o in objects.items():
                if n in names_ok:
                    continue
                m = models[o['model']]
                pred = compose(inverse(Tf), (o['pose'][0], o['pose'][1], math.radians(o['pose'][2])))
                th_ = C.see_through(pts_all if pts_all is not None else P, sensor_xy if sensors_all is None else sensors_all, pred,
                                    m['size'][0] / 2, m['size'][1] / 2)
                if th_ > 20:
                    missing.append(n)
            gn = {n for n, _ in group}
            best = (key, {'T': Tf, 'n': len(Ti), 'verified': names_ok, 'anchor': sorted(gn), 'moved': [n for n in names_ok if n not in gn],
                          'relative': relative, 'ok': True, 'n_dets': len(dets), 'n_cands': len(cands), 'missing': missing})
    if best is None and no_holder:
        # 식기함이 안 보임: 식기함 자리가 비어 보이지 않는(빔이 안 지나간) 후보가 하나뿐이면 그것 (서로 30 cm·20도 안이면 같은 후보)
        alive = [c for c in no_holder if c[1] <= 3]
        uniq = []
        for c in sorted(alive, key=lambda c: -c[0]):
            if all(math.hypot(c[2][0] - u[2][0], c[2][1] - u[2][1]) > 0.3 or abs(C.wrap(c[2][2] - u[2][2])) > math.radians(20) for u in uniq):
                uniq.append(c)
        if len(uniq) == 1:
            n_, thru, T, Ti = uniq[0]
            group = []
            for n, Tn, _ in Ti:
                g = [(n2, T2) for n2, T2, _ in Ti if math.hypot(T2[0] - Tn[0], T2[1] - Tn[1]) < 0.06 and abs(C.wrap(T2[2] - Tn[2])) < math.radians(4)]
                if len(g) > len(group):
                    group = g
            provisional = len(group) < 2
            if provisional:
                # 식탁 2개가 서로 안 맞음 = 하나가 옮겨졌는데 식기함이 안 보여 어느 것인지 모름 -> 가까운(잘 잰) 식탁을 임시 기준으로,
                # 식기함이 보이면 노드가 다시 정한다 (furniture_localizer._track)
                sx, sy = float(np.mean(np.asarray(sensor_xy).reshape(-1, 2)[:, 0])), float(np.mean(np.asarray(sensor_xy).reshape(-1, 2)[:, 1]))
                def dist_(n):
                    o = objects[n]['pose']
                    q = compose(inverse(T), (o[0], o[1], 0.0))
                    return math.hypot(q[0] - sx, q[1] - sy)
                n0 = min((n for n, _, _ in Ti), key=dist_)
                group = [(n, Tn) for n, Tn, _ in Ti if n == n0]
            th = math.atan2(sum(math.sin(t[2]) for _, t in group), sum(math.cos(t[2]) for _, t in group))
            Tf = (float(np.mean([t[0] for _, t in group])), float(np.mean([t[1] for _, t in group])), th)
            gn = {n for n, _ in group}
            return {'T': Tf, 'n': len(Ti), 'verified': [n for n, _, _ in Ti], 'anchor': sorted(gn),
                    'moved': [] if provisional else [n for n, _, _ in Ti if n not in gn], 'relative': False, 'ok': True,
                    'n_dets': len(dets), 'n_cands': len(cands), 'holder_unseen': True, 'provisional': provisional}
    return best[1] if best else None


# ---------------------------------------------------------------- 11/19 완전 무작위 배치: 지도 없이 찾기 (식기함 1 + 식탁 2)
def merge_found(found, dets, tol=0.3):
    """찾은 직사각형을 자리별로 모은다 (odom). found = [{'xy', 'cands': {모델: (자세, 점수)}}]."""
    for mn, pose, f in dets:
        for pl in found:
            if math.hypot(pl['xy'][0] - pose[0], pl['xy'][1] - pose[1]) < tol:
                break
        else:
            pl = {'xy': pose[:2], 'cands': {}}
            found.append(pl)
        old = pl['cands'].get(mn)
        if old is None or f['score'] > old[1]:
            pl['cands'][mn] = (tuple(pose), float(f['score']))
            pl['xy'] = pose[:2]
    return found


def pair_halves(pose, half=0.325):
    """붙인 식탁(130 x 61) 자세 -> 두 반쪽(각 65 x 61) 자세 (같은 방향)."""
    return [compose(pose, (-half, 0.0, 0.0)), compose(pose, (half, 0.0, 0.0))]


SIZES = {'holder': (0.60, 0.40), 'table': (0.65, 0.61), 'table_pair': (1.30, 0.61)}


def _overlap(pa, sa, pb, sb, margin=0.05):
    """두 직사각형이 겹치나 (각 꼭짓점이 다른 사각형 안 + margin). 가구는 서로 겹칠 수 없다."""
    for (p1, s1, p2, s2) in ((pa, sa, pb, sb), (pb, sb, pa, sa)):
        hx, hy = s1[0] / 2, s1[1] / 2
        cs = C.to_world(np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy], [0.0, 0.0]]), p1)
        loc = C.to_local(cs, p2)
        if np.any((np.abs(loc[:, 0]) < s2[0] / 2 - margin) & (np.abs(loc[:, 1]) < s2[1] / 2 - margin)):
            return True
    return False


def _consistent(items):
    """[(모델, 자세)] 가 서로 안 겹치면 True."""
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            if _overlap(items[i][1], SIZES[items[i][0]], items[j][1], SIZES[items[j][0]]):
                return False
    return True


def assign(found, n_tables=2):
    """자리들 중 식기함 1 + 식탁 n 을 고른다 (자리마다 한 모양). 점수 합이 가장 큰 것. 반환 {'holder': 자세, 'tables': [자세..]} 또는 None."""
    best = None
    idx = range(len(found))
    for h in idx:
        if 'holder' not in found[h]['cands']:
            continue
        rest = [i for i in idx if i != h and 'table' in found[i]['cands']]
        if len(rest) < n_tables:
            continue
        rest.sort(key=lambda i: -found[i]['cands']['table'][1])
        hp = found[h]['cands']['holder'][0]
        pick = []
        for i in rest:                     # 식기함·다른 식탁과 겹치지 않는 것만 (붙인 식탁 반쪽에 식기함 모양을 억지로 맞춘 것 등)
            if _consistent([('holder', hp)] + [('table', found[j]['cands']['table'][0]) for j in pick] + [('table', found[i]['cands']['table'][0])]):
                pick.append(i)
            if len(pick) == n_tables:
                break
        if len(pick) < n_tables:
            continue
        sc = found[h]['cands']['holder'][1] + sum(found[i]['cands']['table'][1] for i in pick)
        if best is None or sc > best[0]:
            best = (sc, {'holder': found[h]['cands']['holder'][0], 'tables': [found[i]['cands']['table'][0] for i in pick], 'pair': None})
    # 11/19: 식탁 두 개를 붙여 놓았으면 라이다엔 130 x 61 하나로 보인다 -> 식기함 + 붙인 식탁 하나
    for h in idx:
        if 'holder' not in found[h]['cands']:
            continue
        for i in idx:
            if i == h or 'table_pair' not in found[i]['cands']:
                continue
            sc = found[h]['cands']['holder'][1] + found[i]['cands']['table_pair'][1]
            if not _consistent([('holder', found[h]['cands']['holder'][0]), ('table_pair', found[i]['cands']['table_pair'][0])]):
                continue
            if best is None or sc > best[0]:
                pp = found[i]['cands']['table_pair'][0]
                best = (sc, {'holder': found[h]['cands']['holder'][0], 'tables': pair_halves(pp), 'pair': pp})
    return best[1] if best else None


def holder_side(points_local, expect_xy, r=0.07):
    """식기함 위 높은 물건(수저통의 수저, 바닥 0.27~0.42 m) 점(식기함 좌표)이 기대 자리(expect_xy) 쪽인지 180도 돌린 쪽인지.
    반환 +1 (그대로), -1 (180도 돌림), 0 (모름: 점이 모자람)."""
    P = np.asarray(points_local, float).reshape(-1, 2)
    if len(P) == 0:
        return 0, 0, 0
    E = np.asarray(expect_xy, float).reshape(-1, 2)
    a = int(sum(np.sum(np.linalg.norm(P - e, axis=1) < r) for e in E))
    b = int(sum(np.sum(np.linalg.norm(P + e, axis=1) < r) for e in E))
    if max(a, b) < 15 or (min(a, b) > 0.3 * max(a, b)):
        return 0, a, b
    return (1 if a > b else -1), a, b
