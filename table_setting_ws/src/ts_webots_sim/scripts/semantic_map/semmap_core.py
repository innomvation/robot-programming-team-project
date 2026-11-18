#!/usr/bin/env python3
"""물체 지도(식기함·식탁) 계산 — ROS·Webots 와 상관없는 순수 계산 (11/18 리드: 옮겨진 식탁·식기함을 알아보고 지도 갱신).

정적 지도(벽·고정 구조물)와 따로, 움직일 수 있는 큰 물체를 "물체 지도" 로 관리한다:
  이름 -> {model, pose [x, y, yaw도] (지도 좌표, 물체 가운데), last_seen (s), confidence (0~1), updated_at, n_seen}
물체 모양(model): 판 크기, 다리 위치(물체 좌표), 다리 반지름, 윗면 높이, 치마(skirt: 판 둘레를 바닥까지 가림) 여부.

측정 (한 번 = 라이다 한 장 + 본체 깊이 한 장, 둘 다 지도 좌표 2D 로 바꾼 것):
  - 라이다(높이 0.111 m): 판 아래라 다리(종이컵)만 보인다 -> 다리 중심 후보 (lidar_legs.detect_legs).
    치마를 두르면 다리 대신 긴 직선(판 둘레) -> 직선 점을 판 둘레 모양에 맞춘다.
  - 본체 깊이(Orbbec, 0.3~3 m, 좌우 ±33도, 높이 0.175 m): 다리 높이 띠(0.03~0.14 m)의 점 묶음 -> 다리 중심 후보,
    판 앞면 띠(0.143~0.165 m)의 점 -> 판 사각형 안에 들어가야 함 (방향을 잡아 줌).
  - 맞추기: 다리 두 개 사이 거리가 모양의 다리 짝 거리와 같으면 그 짝으로 자세 후보 -> 다른 다리도 짝지어 강체 정합 ->
    판 앞면 점이 판 밖으로 나가는 만큼 벌점 (가우스-뉴턴으로 다듬음). 저장된 자세(사전값)에 가까운 해를 고른다.
갱신 규칙 (update_rule): 저장값과 5 cm 또는 5도 넘게 다르고, 그런 측정이 3번 연속 서로 3 cm·3도 안에서 같으면 갱신.
  가까우면 "확인" (last_seen·confidence 만 올림). 지도에 없는 다리 사각형이 3번 연속 보이면 새 물체로 등록.
"""
import copy
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import lidar_legs as LL  # noqa: E402

LIDAR_Z = 0.111


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def to_world(pts, pose):
    """pts (N,2) 물체 좌표 -> 지도. pose = (x, y, yaw rad)."""
    return np.asarray(pts, float) @ rot(pose[2]).T + np.array(pose[:2])


def to_local(pts, pose):
    return (np.asarray(pts, float) - np.array(pose[:2])) @ rot(pose[2])


# ---------------------------------------------------------------- 모양
def model_legs(m):
    """물체 좌표 다리 중심 (4,2)."""
    return np.array(m['legs'], float)


def leg_pairs(m):
    """(i, j, 거리) 모든 다리 짝."""
    L = model_legs(m)
    out = []
    for i in range(len(L)):
        for j in range(i + 1, len(L)):
            out.append((i, j, float(np.linalg.norm(L[i] - L[j]))))
    return out


def symmetric_yaws(m):
    """다리 배치가 겹치는 회전 (사각형 = 0, 180도). 판 크기가 정사각형에 가까우면 90도도."""
    return [0.0, math.pi]


def rect_outside(pts_local, hx, hy):
    """판 사각형(반폭 hx, hy) 밖으로 나간 거리 (안이면 0)."""
    dx = np.maximum(np.abs(pts_local[:, 0]) - hx, 0.0)
    dy = np.maximum(np.abs(pts_local[:, 1]) - hy, 0.0)
    return np.hypot(dx, dy)


def rect_boundary_dist(pts_local, hx, hy):
    """판 둘레까지 거리 (치마 직선용)."""
    ax, ay = np.abs(pts_local[:, 0]), np.abs(pts_local[:, 1])
    out = rect_outside(pts_local, hx, hy)
    inside = out == 0
    out[inside] = np.minimum(hx - ax[inside], hy - ay[inside])
    return out


# ---------------------------------------------------------------- 측정 준비
def lidar_leg_centers(scan_ranges, angle_min, angle_inc, laser_pose, leg_r, max_range=2.5, min_points=2):
    """LaserScan -> 지도 좌표 다리 중심 (N,2), 그리고 모든 유효 점 (M,2) 지도 좌표.
    laser_pose = 지도에서 laser 자세 (x, y, yaw rad). lidar_legs 는 base_link 기준 -> 오프셋 0 으로 laser 기준 계산."""
    cfg = dict(LL.CFG)
    cfg.update({'lidar_offset_x_m': 0.0, 'lidar_offset_y_m': 0.0, 'lidar_yaw_deg': 0.0, 'max_range_m': max_range,
                'leg_min_points': min_points, 'leg_radius_m': leg_r, 'leg_max_width_m': 0.09, 'leg_min_width_m': 0.008})
    legs, info = LL.detect_legs(scan_ranges, angle_min, angle_inc, cfg)
    r = np.asarray(scan_ranges, float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05) & (r < 12.0) & ~((r < 0.25) & (np.abs(a) < math.radians(45)))      # 앞 0.25 m 안 = 쥔 물건 (접시가 라이다 앞을 가림)
    pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    return to_world(legs, laser_pose) if len(legs) else np.zeros((0, 2)), to_world(pts, laser_pose), info


def depth_points(depth_m, K, T_map_cam, step=2, rmin=0.3, rmax=3.0):
    """깊이 영상(m, HxW) + 내부값 K(3x3) + 지도<-광학 좌표 변환(4x4) -> 지도 좌표 점 (N,3)."""
    H, W = depth_m.shape
    v, u = np.mgrid[0:H:step, 0:W:step]
    z = depth_m[::step, ::step]
    ok = np.isfinite(z) & (z >= rmin) & (z <= rmax)
    u, v, z = u[ok].astype(float), v[ok].astype(float), z[ok]
    x = (u - K[0, 2]) / K[0, 0] * z
    y = (v - K[1, 2]) / K[1, 1] * z
    P = np.stack([x, y, z, np.ones_like(z)], axis=0)
    Q = (T_map_cam @ P)[:3].T
    return Q


def cluster_2d(pts, cell=0.02):
    """격자 이웃(8방향)으로 이어진 묶음. 반환 라벨 배열."""
    if len(pts) == 0:
        return np.zeros(0, int)
    ij = np.floor(pts / cell).astype(np.int64)
    key = {}
    for n, (i, j) in enumerate(map(tuple, ij)):
        key.setdefault((i, j), []).append(n)
    lab = -np.ones(len(pts), int)
    cur = 0
    for k0 in key:
        if lab[key[k0][0]] >= 0:
            continue
        stack = [k0]
        for n in key[k0]:
            lab[n] = cur
        while stack:
            i, j = stack.pop()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    k = (i + di, j + dj)
                    if k in key and lab[key[k][0]] < 0:
                        for n in key[k]:
                            lab[n] = cur
                        stack.append(k)
        cur += 1
    return lab


def depth_leg_centers(pts2, sensor_xy, leg_r, min_pts=6, max_w=0.09):
    """깊이 다리 높이 띠 점 (N,2) -> 다리 중심 후보. 묶음 폭이 다리만 한 것만, 반지름을 아는 원 맞추기 (카메라 쪽 호)."""
    lab = cluster_2d(pts2, 0.02)
    out = []
    for c in range(lab.max() + 1 if len(lab) else 0):
        p = pts2[lab == c]
        if len(p) < min_pts:
            continue
        ext = np.linalg.norm(p.max(axis=0) - p.min(axis=0))
        if ext > max_w or ext < 0.01:
            continue
        out.append(LL.circle_center(p, leg_r, np.asarray(sensor_xy, float)))
    return np.array(out) if out else np.zeros((0, 2))


# ---------------------------------------------------------------- 맞추기
def _fit_pairs(obs, mod):
    """obs ≈ R mod + t (mod = 물체 좌표 다리, obs = 지도 좌표) -> 물체 자세 (x, y, th)."""
    t, th, R = LL.fit_rigid(np.asarray(mod, float), np.asarray(obs, float))
    return np.array([t[0], t[1], th])


def _canon_yaw(th, prior_th, sym):
    """다리 배치 대칭(0/180도) 중 사전값에 가장 가까운 방향."""
    best = th
    for s in sym:
        c = wrap(th + s)
        if abs(wrap(c - prior_th)) < abs(wrap(best - prior_th)):
            best = c
    return best


def associate(legs_w, model, pose, tol):
    """지도 다리 후보 ↔ 모양 다리 짝 (가까운 것, 한 번씩)."""
    pred = to_world(model_legs(model), pose)
    pairs, used = [], set()
    if len(legs_w) == 0:
        return pairs
    for i, p in enumerate(pred):
        d = np.linalg.norm(legs_w - p, axis=1)
        k = int(np.argmin(d))
        if d[k] < tol and k not in used:
            pairs.append((i, k, float(d[k])))
            used.add(k)
    return pairs


def refine(pose, model, legs_w, edge_w, skirt_w, tol=0.03, iters=8, w_edge=0.3):
    """가우스-뉴턴: 다리 짝(점-점) + 판 앞면 점(판 밖이면 벌점) + 치마 점(둘레까지 거리)."""
    p = np.array(pose, float)
    hx, hy = model['size'][0] / 2, model['size'][1] / 2
    ML = model_legs(model)
    for _ in range(iters):
        rows, res = [], []
        pairs = associate(legs_w, model, p, tol)
        c, s = math.cos(p[2]), math.sin(p[2])
        for i, k, _d in pairs:
            m = ML[i]
            pred = np.array([p[0] + c * m[0] - s * m[1], p[1] + s * m[0] + c * m[1]])
            r = pred - legs_w[k]
            dth = np.array([-s * m[0] - c * m[1], c * m[0] - s * m[1]])
            rows += [[1, 0, dth[0]], [0, 1, dth[1]]]
            res += [r[0], r[1]]
        for pts, kind, w in ((edge_w, 'out', w_edge), (skirt_w, 'bnd', 1.0)):
            if pts is None or len(pts) == 0:
                continue
            loc = to_local(pts, p)
            d = rect_outside(loc, hx, hy) if kind == 'out' else rect_boundary_dist(loc, hx, hy)
            sel = d > 1e-4 if kind == 'out' else d < 0.25
            if not np.any(sel):
                continue
            # 수치 미분 (점이 적어서 충분)
            eps = [1e-3, 1e-3, 1e-3]
            J = []
            for a in range(3):
                q = p.copy()
                q[a] += eps[a]
                lq = to_local(pts[sel], q)
                dq = rect_outside(lq, hx, hy) if kind == 'out' else rect_boundary_dist(lq, hx, hy)
                J.append((dq - d[sel]) / eps[a])
            J = np.array(J).T
            nrm = math.sqrt(max(1, int(np.sum(sel)) / 10.0))     # 점이 많아도 다리보다 세지 않게
            rows += list(J * w / nrm)
            res += list(d[sel] * w / nrm)
        if len(res) < 3:
            break
        A, b = np.array(rows, float), np.array(res, float)
        step, *_ = np.linalg.lstsq(A, -b, rcond=None)
        step[:2] = np.clip(step[:2], -0.05, 0.05)
        step[2] = float(np.clip(step[2], -0.05, 0.05))
        p = p + step
        if np.linalg.norm(step[:2]) < 1e-4 and abs(step[2]) < 1e-4:
            break
    p[2] = wrap(p[2])
    return p


def fit_object(model, prior, legs_w, edge_w=None, skirt_w=None, gate=0.55, pair_tol=0.025, match_tol=0.03):
    """한 물체 자세 측정. prior = 저장된 자세 (x, y, th rad). 반환 dict 또는 None.
    gate: 사전값에서 이만큼 안(다리 기준)의 관측만 쓴다 (30 cm 옮김 + 20도 돌림 = 다리 최대 0.42 m 움직임)."""
    prior = np.array(prior, float)
    ML = model_legs(model)
    pred0 = to_world(ML, prior)
    if len(legs_w):
        near = np.min(np.linalg.norm(legs_w[:, None, :] - pred0[None, :, :], axis=2), axis=1) < gate
        legs = legs_w[near]
    else:
        legs = legs_w
    rad = max(model['size']) / 2 + gate
    def _gate(P):
        if P is None or len(P) == 0:
            return P
        return P[np.linalg.norm(P - prior[:2], axis=1) < rad]
    edge, skirt = _gate(edge_w), _gate(skirt_w)
    sym = symmetric_yaws(model)
    cands = []
    pairs_m = leg_pairs(model)
    for a in range(len(legs)):
        for b in range(len(legs)):
            if a == b:
                continue
            d = np.linalg.norm(legs[a] - legs[b])
            for i, j, dm in pairs_m:
                if abs(d - dm) < pair_tol:
                    pz = _fit_pairs(legs[[a, b]], ML[[i, j]])
                    pz[2] = _canon_yaw(pz[2], prior[2], sym)
                    if np.linalg.norm(pz[:2] - prior[:2]) < gate + 0.05 and abs(wrap(pz[2] - prior[2])) < math.radians(45):
                        cands.append(pz)
    if not cands and skirt is not None and len(skirt) >= 10:
        cands.append(prior.copy())
    best = None
    for c in cands:
        pr = associate(legs, model, c, match_tol)
        if len(pr) < 2 and (skirt is None or len(skirt) < 10):
            continue
        r = refine(c, model, legs, edge, skirt, tol=match_tol, iters=8 if skirt is None else 30)
        pr = associate(legs, model, r, match_tol)
        rms = math.sqrt(np.mean([d * d for _, _, d in pr])) if pr else 0.0
        out_e = 0.0
        if edge is not None and len(edge):
            out_e = float(np.mean(rect_outside(to_local(edge, r), model['size'][0] / 2, model['size'][1] / 2) > 0.02))
        key = (-len(pr), rms + 0.02 * out_e + 0.01 * np.linalg.norm(r[:2] - prior[:2]))
        if best is None or key < best[0]:
            best = (key, r, pr, rms, out_e)
    if best is None:
        return None
    _, r, pr, rms, out_e = best
    n_edge = 0 if edge is None else len(edge)
    sk_med = None
    if skirt is not None and len(skirt):
        sk_med = float(np.median(rect_boundary_dist(to_local(skirt, r), model['size'][0] / 2, model['size'][1] / 2)))
    return {'pose': r, 'n_legs': len(pr), 'rms': rms, 'edge_out': out_e, 'n_edge': n_edge,
            'n_skirt': 0 if skirt is None else len(skirt), 'skirt_med': sk_med}


def good_fit(f, model, min_legs=3):
    """믿을 만한 측정인가: 다리 3개 이상 (판 앞면 점이 판 밖으로 30 % 넘게 나가지 않음), 잔차 2 cm 안. 치마면 둘레 직선 점 20개 이상, 중앙 거리 1 cm 안."""
    if f is None:
        return False
    if f['rms'] > 0.02:
        return False
    if f['n_legs'] >= min_legs:
        return f['edge_out'] < 0.3
    # 다리 2개로는 믿지 않는다: 대각선 짝이면 방향이 두 가지(식기함 ±30도 -> 60도 차이)로 맞고, 판 앞면 점으로도 못 가렸다 (11/18 시험에서 -41도로 잘못 갱신)
    if model.get('skirt') and f['n_skirt'] >= 20 and f.get('skirt_med') is not None and f['skirt_med'] < 0.01:
        return True
    return False


def find_new_objects(legs_w, models, known_poses, used_tol=0.12, pair_tol=0.025):
    """지도에 없는 물체: 어느 저장 물체 다리와도 가깝지 않은 다리 후보에서, 모양 다리 3개 이상이 맞는 배치. 반환 [(model_name, pose)]."""
    if len(legs_w) < 3:
        return []
    free = []
    for p in legs_w:
        ok = True
        for (mname, pose) in known_poses:
            pred = to_world(model_legs(models[mname]), pose)
            if np.min(np.linalg.norm(pred - p, axis=1)) < 0.45:
                ok = False
                break
        if ok:
            free.append(p)
    free = np.array(free)
    out = []
    if len(free) < 3:
        return out
    for mname, m in models.items():
        ML = model_legs(m)
        for a in range(len(free)):
            for b in range(len(free)):
                if a == b:
                    continue
                d = np.linalg.norm(free[a] - free[b])
                for i, j, dm in leg_pairs(m):
                    if abs(d - dm) > pair_tol:
                        continue
                    pz = _fit_pairs(free[[a, b]], ML[[i, j]])
                    pr = associate(free, m, pz, 0.02)
                    if len(pr) >= 4:      # 새 물체는 다리 4개가 다 맞을 때만 (3개면 다른 물체 다리끼리 우연히 맞는 일이 있었음)
                        pz = refine(pz, m, free, None, None)
                        pz[2] = _canon_yaw(pz[2], 0.0, symmetric_yaws(m))
                        clash = False             # 저장된 물체 판과 겹치면 새 물체가 아님
                        for (kn, kp) in known_poses:
                            km = models[kn]
                            if np.linalg.norm(np.array(kp[:2]) - pz[:2]) < (max(km['size']) + max(m['size'])) / 2:
                                clash = True
                        if not clash and all(np.linalg.norm(pz[:2] - o[1][:2]) > 0.1 for o in out):
                            out.append((mname, pz))
    return out


# ---------------------------------------------------------------- 물체 지도 + 갱신 규칙
class ObjectMap:
    """물체 지도 + 갱신 규칙. poses 는 [x, y, yaw도] 로 저장 (yaml 에 사람이 읽기 쉽게)."""

    def __init__(self, data, pos_tol=0.05, yaw_tol=5.0, n_confirm=3, agree_pos=0.03, agree_yaw=3.0):
        self.models = data['models']
        self.objects = data['objects']
        for o in self.objects.values():
            o.setdefault('confidence', 0.5)
            o.setdefault('last_seen', None)
            o.setdefault('updated_at', None)
            o.setdefault('n_seen', 0)
        self.pos_tol, self.yaw_tol, self.n_confirm = pos_tol, yaw_tol, n_confirm
        self.agree_pos, self.agree_yaw = agree_pos, agree_yaw
        self.pending = {}      # 이름 -> 측정 목록 (저장값과 다르고 서로 같은)
        self.new_pending = []  # [(model, [poses])]
        self.events = []       # (t, 이름, 'update'|'new'|'confirm', 이전, 새)

    def data(self):
        return {'models': self.models, 'objects': self.objects}

    def prior(self, name):
        p = self.objects[name]['pose']
        return np.array([p[0], p[1], math.radians(p[2])])

    @staticmethod
    def _diff(a, b):
        return float(np.linalg.norm(np.array(a[:2]) - np.array(b[:2]))), abs(wrap_deg(a[2] - b[2]))

    def observe(self, name, pose_rad, t):
        """측정 하나 반영. 반환 'confirm' | 'pending' | 'update'."""
        o = self.objects[name]
        meas = [float(pose_rad[0]), float(pose_rad[1]), math.degrees(float(pose_rad[2]))]
        o['n_seen'] = o.get('n_seen', 0) + 1
        dp, dy = self._diff(meas, o['pose'])
        if dp <= self.pos_tol and dy <= self.yaw_tol:
            o['last_seen'] = t
            o['confidence'] = round(min(1.0, o['confidence'] + 0.1), 3)
            self.pending.pop(name, None)
            return 'confirm'
        pend = self.pending.get(name, [])
        if pend:
            m = np.mean([q[:2] for q in pend], axis=0)
            my = math.degrees(math.atan2(np.mean([math.sin(math.radians(q[2])) for q in pend]),
                                         np.mean([math.cos(math.radians(q[2])) for q in pend])))
            ap, ay = self._diff(meas, [m[0], m[1], my])
            if ap > self.agree_pos or ay > self.agree_yaw:
                pend = []
        pend.append(meas)
        self.pending[name] = pend
        if len(pend) < self.n_confirm:
            return 'pending'
        m = np.mean([q[:2] for q in pend], axis=0)
        my = math.degrees(math.atan2(np.mean([math.sin(math.radians(q[2])) for q in pend]),
                                     np.mean([math.cos(math.radians(q[2])) for q in pend])))
        old = list(o['pose'])
        o['pose'] = [round(float(m[0]), 4), round(float(m[1]), 4), round(my, 2)]
        o['last_seen'] = t
        o['updated_at'] = t
        o['confidence'] = 0.6
        self.pending.pop(name, None)
        self.events.append((t, name, 'update', old, list(o['pose'])))
        return 'update'

    def observe_new(self, mname, pose_rad, t):
        meas = [float(pose_rad[0]), float(pose_rad[1]), math.degrees(float(pose_rad[2]))]
        for ent in self.new_pending:
            if ent[0] == mname:
                ap, ay = self._diff(meas, ent[1][-1])
                if ap < self.agree_pos * 2 and ay < self.agree_yaw * 2:
                    ent[1].append(meas)
                    if len(ent[1]) >= self.n_confirm:
                        k = 1
                        while '%s_new%d' % (mname, k) in self.objects:
                            k += 1
                        name = '%s_new%d' % (mname, k)
                        m = np.mean([q[:2] for q in ent[1]], axis=0)
                        self.objects[name] = {'model': mname, 'pose': [round(float(m[0]), 4), round(float(m[1]), 4), round(ent[1][-1][2], 2)],
                                              'last_seen': t, 'updated_at': t, 'confidence': 0.5, 'n_seen': len(ent[1])}
                        self.new_pending.remove(ent)
                        self.events.append((t, name, 'new', None, self.objects[name]['pose']))
                        return name
                    return None
        self.new_pending.append((mname, [meas]))
        return None


def delta(nominal, actual):
    """물체를 nominal -> actual 로 옮기는 변환 T (지도 좌표에서 점 p -> T p). (x, y, yaw도) 둘 다. 반환 (c, s, tx, ty, dyaw도)."""
    th = math.radians(actual[2] - nominal[2])
    c, s = math.cos(th), math.sin(th)
    tx = actual[0] - (c * nominal[0] - s * nominal[1])
    ty = actual[1] - (s * nominal[0] + c * nominal[1])
    return (c, s, tx, ty, actual[2] - nominal[2])


def apply_delta(T, pose):
    """자세 (x, y, yaw도) 또는 점 (x, y) 에 변환 적용."""
    c, s, tx, ty, dy = T
    x, y = pose[0], pose[1]
    out = (c * x - s * y + tx, s * x + c * y + ty)
    if len(pose) >= 3:
        return out + (wrap_deg(pose[2] + dy),) + tuple(pose[3:])
    return out


def invert_delta(T):
    c, s, tx, ty, dy = T
    return (c, -s, -(c * tx + s * ty), -(-s * tx + c * ty), -dy)


def places_from_objects(places, nominal, objmap):
    """ts_task_manager places.yaml 모양(holder_spots, tables.N.seats.M.approach/place) 을 새 물체 자세로 다시 계산 (강체 변환)."""
    out = copy.deepcopy(places)
    def xf(d, T):
        p = apply_delta(T, (d['x'], d['y'], d.get('yaw_deg', 0.0)))
        d['x'], d['y'], d['yaw_deg'] = round(p[0], 4), round(p[1], 4), round(p[2], 2)
    if 'holder' in objmap and 'holder' in nominal:
        T = delta(nominal['holder'], objmap['holder']['pose'])
        for spot in out.get('holder_spots', {}).values():
            for k in ('approach', 'approach_alt'):
                if k in spot:
                    xf(spot[k], T)
    for tn, tab in out.get('tables', {}).items():
        name = 'table%s' % tn
        if name not in objmap or name not in nominal:
            continue
        T = delta(nominal[name], objmap[name]['pose'])
        for seat in tab.get('seats', {}).values():
            xf(seat['approach'], T)
            for d in seat.get('place', {}).values():
                xf(d, T)
    return out


# ---------------------------------------------------------------- 치마(옆면) 식탁: 곧은 옆면 직선·모서리로 자세 재기 (11/18 (3))
# 실물 식탁은 라이다 높이(0.111 m)에서 다리가 아니라 곧은 옆면으로 보인다 (rpt-demo demo_runner.yaml edge_geom 주석, 11/18 실물).
# 그래서 라이다 점에서 곧은 조각(RANSAC 직선 + 끊긴 곳 나누기)을 찾고, 조각 하나(끝 두 개)나 모서리(서로 수직인 두 조각)로
# 판 가운데 후보를 만든 뒤 "둘레 가까이 떨어지는 점 - 판 안쪽에 떨어지는 점(치마 때문에 안쪽은 안 보여야 함)" 점수로 고르고 다듬는다.
def line_segments(P, tol=0.012, min_pts=8, min_len=0.10, gap=0.06, max_segs=10, iters=120, rng=None):
    """점 (N,2) -> 곧은 조각 목록 [{'a', 'b' (끝점), 'u' (방향), 'n' (점 수), 'idx' (점 번호)}]. 긴 것부터."""
    P = np.asarray(P, float).reshape(-1, 2)
    rng = rng or np.random.default_rng(0)
    left = np.arange(len(P))
    segs = []
    while len(left) >= min_pts and len(segs) < max_segs:
        Q = P[left]
        best = None
        for _ in range(iters):
            i, j = rng.choice(len(Q), 2, replace=False)
            v = Q[j] - Q[i]
            Ln = np.linalg.norm(v)
            if Ln < 0.03 or Ln > 0.8:
                continue
            nrm = np.array([-v[1], v[0]]) / Ln
            inl = np.abs((Q - Q[i]) @ nrm) < tol
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < min_pts:
            break
        I = left[best]
        R = P[I]
        c = R.mean(axis=0)
        w, V = np.linalg.eigh(np.cov((R - c).T))
        u = V[:, 1]
        t = (R - c) @ u
        o = np.argsort(t)
        t, I = t[o], I[o]
        cuts = np.where(np.diff(t) > gap)[0]
        used = np.zeros(len(P), bool)
        found = False
        for part in np.split(np.arange(len(t)), cuts + 1):
            if len(part) < min_pts or t[part[-1]] - t[part[0]] < min_len:
                continue
            Ip = I[part]
            Rp = P[Ip]
            cp = Rp.mean(axis=0)
            w2, V2 = np.linalg.eigh(np.cov((Rp - cp).T))
            up = V2[:, 1]
            tp = (Rp - cp) @ up
            segs.append({'a': cp + up * tp.min(), 'b': cp + up * tp.max(), 'u': up, 'n': len(Ip), 'idx': Ip,
                         'rms': float(np.sqrt(np.mean(((Rp - cp) @ np.array([-up[1], up[0]])) ** 2)))})
            found = True
        used[I] = True                 # 이 직선 위 점은 (짧은 조각이라도) 빼고 다음 직선
        left = np.array([k for k in left if not used[k]])
        if not found and best.sum() < 2 * min_pts:
            break
    segs.sort(key=lambda s: -np.linalg.norm(s['b'] - s['a']))
    return segs


def _yaw_from_dir(u, prior_th):
    """조각 방향 u 가 판의 x 축(긴 변) 이거나 y 축일 때의 판 방향 중 사전 방향에 가장 가까운 것 (0/90/180/270 중)."""
    base = math.atan2(u[1], u[0])
    best = None
    for k in range(4):
        th = wrap(base + k * math.pi / 2)
        if best is None or abs(wrap(th - prior_th)) < abs(wrap(best - prior_th)):
            best = th
    return best


def rect_score(pts, pose, hx, hy, sig=0.012, inside_pen=1.0, inside_m=0.03):
    """둘레 가까운 점 수(가우스) - 판 안쪽 깊이 inside_m 넘게 들어간 점 수 x inside_pen."""
    loc = to_local(pts, pose)
    d = rect_boundary_dist(loc, hx, hy)
    near = np.exp(-d ** 2 / (2 * sig ** 2))
    inside = (np.abs(loc[:, 0]) < hx - inside_m) & (np.abs(loc[:, 1]) < hy - inside_m)
    return float(near.sum() - inside_pen * inside.sum())


def skirt_hypotheses(segs, model, prior_th, sensor_xy, corner_tol=0.06, perp_tol_deg=12.0):
    """조각들 -> 판 가운데 후보 [(x, y, th)]. 조각 끝 두 개(어느 끝이 모서리인지 모름) + 모서리(수직인 두 조각 끝이 만남)."""
    hx, hy = model['size'][0] / 2, model['size'][1] / 2
    out = []
    S = np.asarray(sensor_xy, float)
    for s in segs:
        th = _yaw_from_dir(s['u'], prior_th)
        ex = np.array([math.cos(th), math.sin(th)])          # 판 x 축
        ey = np.array([-ex[1], ex[0]])
        along_x = abs(float(s['u'] @ ex)) > 0.7               # 이 조각이 x 축과 나란한 변(길이 2 hx) 인가
        half_len, half_off = (hx, hy) if along_x else (hy, hx)
        ua = ex if along_x else ey
        nv = ey if along_x else ex                           # 변에 수직
        mid = (s['a'] + s['b']) / 2
        if float((mid - S) @ nv) < 0:                         # 판 가운데는 센서에서 먼 쪽
            nv = -nv
        a, b = s['a'], s['b']
        if float((b - a) @ ua) < 0:
            a, b = b, a
        for c0 in (a + ua * half_len, b - ua * half_len, mid):   # a 가 모서리 / b 가 모서리 / 조각 가운데 = 변 가운데
            out.append((c0 + nv * half_off, th))
    for i in range(len(segs)):                                # 모서리
        for j in range(i + 1, len(segs)):
            si, sj = segs[i], segs[j]
            if abs(float(si['u'] @ sj['u'])) > math.sin(math.radians(perp_tol_deg)):
                continue
            for pi_ in (si['a'], si['b']):
                for pj in (sj['a'], sj['b']):
                    if np.linalg.norm(pi_ - pj) > corner_tol:
                        continue
                    corner = (pi_ + pj) / 2
                    oi = si['b'] if pi_ is si['a'] else si['a']
                    oj = sj['b'] if pj is sj['a'] else sj['a']
                    di = (oi - corner) / max(1e-6, np.linalg.norm(oi - corner))
                    dj = (oj - corner) / max(1e-6, np.linalg.norm(oj - corner))
                    th = _yaw_from_dir(si['u'], prior_th)
                    ex = np.array([math.cos(th), math.sin(th)])
                    if abs(float(di @ ex)) > 0.7:
                        c0 = corner + di * hx + dj * hy
                    else:
                        c0 = corner + di * hy + dj * hx
                    out.append((c0, th))
    return [np.array([c[0][0], c[0][1], c[1]]) for c in out]


def refine_skirt(pose, pts, hx, hy, band=0.04, iters=25):
    """둘레 근처(band 안) 점의 둘레까지 거리 제곱합을 가우스-뉴턴으로 (점 고르기를 매번 다시)."""
    p = np.array(pose, float)
    for _ in range(iters):
        loc = to_local(pts, p)
        d = rect_boundary_dist(loc, hx, hy)
        sel = d < band
        if sel.sum() < 6:
            break
        Ps = pts[sel]
        d0 = d[sel]
        sgn = np.where(rect_outside(loc[sel], hx, hy) > 0, 1.0, -1.0)
        J = []
        for a, e in enumerate((1e-3, 1e-3, 1e-3)):
            q = p.copy()
            q[a] += e
            lq = to_local(Ps, q)
            dq = rect_boundary_dist(lq, hx, hy) * np.where(rect_outside(lq, hx, hy) > 0, 1.0, -1.0)
            J.append((dq - d0 * sgn) / e)
        J = np.array(J).T
        step, *_ = np.linalg.lstsq(J, -(d0 * sgn), rcond=None)
        step[:2] = np.clip(step[:2], -0.03, 0.03)
        step[2] = float(np.clip(step[2], -0.03, 0.03))
        p = p + step
        band = max(0.02, band * 0.85)
        if np.linalg.norm(step[:2]) < 2e-4 and abs(step[2]) < 2e-4:
            break
    p[2] = wrap(p[2])
    return p


def skirt_faces(pts, pose, hx, hy, tol=0.02):
    """둘레 tol 안 점을 변(+x, -x, +y, -y)별로 나눈 것: {변: (점 수, 변 방향 위치 최소, 최대)}."""
    loc = to_local(pts, pose)
    d = rect_boundary_dist(loc, hx, hy)
    # 점마다 가장 가까운 변 하나에만 (모서리 근처 점이 두 변에 다 세어져 '모서리가 보임' 으로 잘못 판정되던 것 고침, 11/18 (3))
    dist4 = np.stack([np.abs(loc[:, 0] - hx), np.abs(loc[:, 0] + hx), np.abs(loc[:, 1] - hy), np.abs(loc[:, 1] + hy)], axis=1)
    near_face = np.argmin(dist4, axis=1)
    out = {}
    for fi, (k, (ax, sg, h)) in enumerate({'+x': (0, 1, hx), '-x': (0, -1, hx), '+y': (1, 1, hy), '-y': (1, -1, hy)}.items()):
        m = (d < tol) & (np.abs(loc[:, ax] * sg - h) < tol) & (near_face == fi)
        if m.sum():
            t = loc[m, 1 - ax]
            out[k] = (int(m.sum()), float(t.min()), float(t.max()))
    return out


def face_overrun(P, pose, hx, hy, faces, tol=0.03, beyond=(0.03, 0.15)):
    """보인 변의 직선이 모델 모서리 너머로 이어지는 점 수 (변마다 최대). 크면 실제 물체가 이 모양보다 길다
    (예: 식탁 61 cm 변에 식기함 40 cm 짧은 변을 맞춤) -> 이 모양이 아님. 식기함 60 과 식탁 61 처럼 비슷한 변은 못 가르므로
    짧은 변(40)·직각 모서리·판 안쪽 점과 같이 본다."""
    loc = to_local(P, pose)
    worst = 0
    for k in faces:
        ax, sg = (0, 1) if k == '+x' else (0, -1) if k == '-x' else (1, 1) if k == '+y' else (1, -1)
        h, half = (hx, hy) if ax == 0 else (hy, hx)
        on = np.abs(loc[:, ax] * sg - h) < tol
        t = np.abs(loc[on, 1 - ax]) - half
        worst = max(worst, int(np.sum((t > beyond[0]) & (t < beyond[1]))))
    return worst


def see_through(pts_all, sensor, pose, hx, hy, shrink=0.025, end_margin=0.03):
    """반대 증거: 센서에서 점까지 빔이 (2.5 cm 줄인) 판을 뚫고 지나간 수. 치마로 둘러싸인 물체는 뒤가 안 보이므로
    판 자리를 지나 뒤(벽 등)에 닿은 빔이 있으면 그 자리에 그 크기의 물체가 없다는 뜻 (예: 식기함 40 cm 변 너머를 61 cm 식탁으로 맞춤)."""
    if pts_all is None or len(pts_all) == 0:
        return 0
    sensor = np.asarray(sensor, float)
    Q = to_local(np.asarray(pts_all, float).reshape(-1, 2), pose)
    if sensor.ndim == 2 and len(sensor) == len(Q):
        # 점마다 찍은 라이다 자리 (한 바퀴 돌며 모은 점: 라이다가 몸 가운데에서 10 cm 앞이라 돌면서 원을 그림.
        # 가운데 한 점으로 보면 모서리를 스치는 빔이 판을 뚫은 것처럼 셈 -> 진짜 식탁을 버렸다)
        S = to_local(sensor, pose)
    else:
        S = to_local(sensor.reshape(1, 2), pose)[0]
    D = Q - S
    L = np.linalg.norm(D, axis=1)
    ok = L > end_margin + 0.05
    D, L = D[ok], L[ok]
    tmax = (L - end_margin) / L
    t0 = np.zeros(len(D))
    t1 = tmax.copy()
    S = np.broadcast_to(S, Q.shape)[ok]
    for ax, h in ((0, hx - shrink), (1, hy - shrink)):
        d = D[:, ax]
        sa = S[:, ax]
        with np.errstate(divide='ignore', invalid='ignore'):
            ta = (-h - sa) / d
            tb = (h - sa) / d
        lo, hi = np.minimum(ta, tb), np.maximum(ta, tb)
        par = np.abs(d) < 1e-9
        inside_slab = np.abs(sa) < h
        lo = np.where(par, np.where(inside_slab, -np.inf, np.inf), lo)
        hi = np.where(par, np.where(inside_slab, np.inf, -np.inf), hi)
        t0 = np.maximum(t0, lo)
        t1 = np.minimum(t1, hi)
    return int(np.sum(t0 < t1))


def face_lengths(pts_all, sensor, pose, hx, hy, faces, beyond_deg=2.5, gap=0.03, tol=0.06):
    """변 길이 확인: 보인 변의 두 끝이 모두 '진짜 끝'(끝 바로 바깥 빔이 변 직선 연장보다 3 cm 넘게 멀리 닿음)이면 보인 길이를 잰 것으로 친다.
    반환 (잰 변 수, 모델 길이와 tol 넘게 다른 변 수). 식기함 짧은 변 40 cm vs 식탁 61/65 cm 가르기 (긴 변 60 vs 61 은 못 가름)."""
    if pts_all is None or len(pts_all) == 0:
        return 0, 0
    S = to_local(np.asarray(sensor, float).reshape(1, 2), pose)[0]
    Q = to_local(np.asarray(pts_all, float).reshape(-1, 2), pose) - S
    bq = np.arctan2(Q[:, 1], Q[:, 0])
    rq = np.linalg.norm(Q, axis=1)
    n_meas = n_bad = 0
    # 변 끝점 (로컬): 직각인 다른 변의 끝과 4 cm 안이면 그 끝은 모서리 = 진짜 끝
    E = {}
    for k, (n, t0, t1) in faces.items():
        ax = 0 if k[1] == 'x' else 1
        sg = 1 if k[0] == '+' else -1
        h = hx if ax == 0 else hy
        pts_ = []
        for t in (t0, t1):
            e = np.zeros(2)
            e[ax], e[1 - ax] = sg * h, t
            pts_.append(e)
        E[k] = pts_
    for k, (n, t0, t1) in faces.items():
        if n < 6:
            continue
        ax = 0 if k[1] == 'x' else 1
        sg = 1 if k[0] == '+' else -1
        h, half = (hx, hy) if ax == 0 else (hy, hx)
        ends = [e - S for e in E[k]]
        both = True
        for i, e in enumerate(ends):
            if any(k2[1] != k[1] and min(np.linalg.norm(E[k][i] - q) for q in E[k2]) < 0.04 for k2 in E):
                continue
            o = ends[1 - i]
            be, bo = math.atan2(e[1], e[0]), math.atan2(o[1], o[0])
            away = math.copysign(1.0, wrap(be - bo))
            db = np.array([wrap(b - be) for b in bq]) * away
            sel = (db > 0.002) & (db < math.radians(beyond_deg))
            if not sel.any():
                both = False
                break
            j = np.where(sel)[0][np.argmin(db[sel])]
            d = np.array([math.cos(bq[j]), math.sin(bq[j])])
            # 이 빔이 변 직선(로컬 축 ax = sg*h)에 닿는 거리
            den = d[ax]
            r_line = (sg * h - S[ax]) / den if abs(den) > 1e-6 else 99.0
            if not (r_line < 0 or rq[j] > r_line + gap):
                both = False
                break
        if both:
            n_meas += 1
            if abs((t1 - t0) - 2 * half) > tol:
                n_bad += 1
    return n_meas, n_bad


def fit_skirt(model, prior, pts_w, sensor_xy, gate=0.55, global_search=False, exclude=None, pts_all=None, sensors_all=None):
    """치마 식탁 자세 측정. pts_w = 지도 좌표 라이다 점 (벽 근처 뺀 것). prior = (x, y, th rad).
    global_search: 사전 위치 제한 없이 (방 어디든, 다른 물체에 속한 점 exclude 마스크 뺀 것). 반환 dict 또는 None."""
    hx, hy = model['size'][0] / 2, model['size'][1] / 2
    prior = np.array(prior, float)
    P = np.asarray(pts_w, float).reshape(-1, 2)
    if exclude is not None and len(P):
        P = P[~exclude]
    if not global_search and len(P):
        P = P[np.linalg.norm(P - prior[:2], axis=1) < max(hx, hy) * 1.45 + gate]
    if len(P) < 10:
        return None
    segs = line_segments(P, max_segs=30, iters=300) if global_search else line_segments(P)   # 방 전체 찾기: 다른 가구·사람 자국 직선이 많아 더 많이
    segs = [s for s in segs if np.linalg.norm(s['b'] - s['a']) < 2 * max(hx, hy) + 0.06]
    if not segs:
        return None
    hyps = skirt_hypotheses(segs, model, prior[2], sensor_xy)
    best = None
    for h in hyps:
        if not global_search and (np.linalg.norm(h[:2] - prior[:2]) > gate + 0.05 or abs(wrap(h[2] - prior[2])) > math.radians(40)):
            continue
        if global_search and abs(wrap(h[2] - prior[2])) > math.radians(50):
            continue
        r = refine_skirt(h, P, hx, hy)
        if not global_search and np.linalg.norm(r[:2] - prior[:2]) > gate + 0.05:
            continue
        sc = rect_score(P, r, hx, hy) - 2.0 * see_through(pts_all, sensor_xy if sensors_all is None else sensors_all, r, hx, hy)
        if best is None or sc > best[0]:
            best = (sc, r)
    if best is None:
        return None
    sc, r = best
    loc = to_local(P, r)
    d = rect_boundary_dist(loc, hx, hy)
    near = d < 0.02
    faces = skirt_faces(P, r, hx, hy)
    inside = int(np.sum((np.abs(loc[:, 0]) < hx - 0.03) & (np.abs(loc[:, 1]) < hy - 0.03)))
    rms = float(np.sqrt(np.mean(d[near] ** 2))) if near.any() else 1.0
    # 변을 따라 위치가 정해지려면: 서로 수직인 두 변이 보이거나 (모서리), 한 변이 거의 다(끝 두 개) 보여야 한다
    big = {k: v for k, v in faces.items() if v[0] >= 6 and v[2] - v[1] >= 0.06}     # 변 하나로 치려면 점 6개 + 6 cm 이상 퍼짐
    perp = any(k[1] == 'x' for k in big) and any(k[1] == 'y' for k in big)
    full = any((v[2] - v[1]) >= 2 * (hy if k[1] == 'x' else hx) - 0.07 for k, v in big.items())
    over = face_overrun(P, r, hx, hy, big)
    thru = see_through(pts_all, sensor_xy if sensors_all is None else sensors_all, r, hx, hy)
    # 변 길이 확인은 한 자리 스캔에서만 (끝 바깥 빔 방향을 한 센서 자리로 봄). 돌며 모은 점은 건너뜀
    n_len, n_badlen = face_lengths(pts_all, sensor_xy, r, hx, hy, big) if sensors_all is None else (0, 0)
    return {'pose': r, 'score': sc, 'n_near': int(near.sum()), 'rms': rms, 'faces': faces, 'inside': inside, 'overrun': over, 'thru': thru, 'n_len': n_len, 'bad_len': n_badlen, 'global': bool(global_search),
            'corner': bool(perp), 'full_face': bool(full), 'n_legs': 0, 'edge_out': 0.0, 'n_edge': 0,
            'n_skirt': int(near.sum()), 'skirt_med': float(np.median(d[near])) if near.any() else None, 'kind': 'skirt'}


def good_skirt(f, min_pts=15):
    """믿을 만한 치마 측정: 둘레 점 15개 이상, 잔차 1.2 cm 안, 판 안쪽 점 3개 이하, 모서리 또는 한 변 전체."""
    if f is None:
        return False
    # 반대 증거 수는 모은 점 수에 비례해 본다: 한 장 스캔(둘레 점 수십 개)은 예전 그대로(안쪽 3, 뚫음 3, 넘침 1),
    # 한 바퀴 모은 점(수백~수천 개)은 몇 개의 번진 점(먼 가구, 돌 때 방향 오차)으로 맞는 가구를 버리지 않게 비율(안쪽·뚫음 1 %, 넘침 2 %)로
    n = f['n_near']
    return (n >= min_pts and f['rms'] < 0.012 and f['inside'] <= max(3, 0.01 * n) and f.get('overrun', 0) <= max(1, 0.02 * n)
            and f.get('thru', 0) <= max(3, 0.01 * n) and f.get('bad_len', 0) == 0

            and (f['corner'] or f['full_face']))


def skirt_cue_score(pts_map, objects, models, gate=0.45):
    """위치 찾기 대칭 깨기용: 지도 좌표 점 중 치마 물체 둘레(30 cm 옮김까지 허용 = gate 만큼 넓힌 판 안) 근처 점 비율 점수."""
    if pts_map is None or len(pts_map) == 0:
        return 0.0
    hit = np.zeros(len(pts_map), bool)
    for o in objects.values():
        m = models[o['model']]
        if not m.get('skirt'):
            continue
        pose = (o['pose'][0], o['pose'][1], math.radians(o['pose'][2]))
        loc = to_local(pts_map, pose)
        hit |= (np.abs(loc[:, 0]) < m['size'][0] / 2 + gate) & (np.abs(loc[:, 1]) < m['size'][1] / 2 + gate)
    return float(hit.sum())
