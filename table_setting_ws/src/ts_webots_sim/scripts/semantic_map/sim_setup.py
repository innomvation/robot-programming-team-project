"""시뮬 시험용: Webots 감독으로 LIMO 를 아무 데나 옮기고(무작위 출발), 식탁·식기함을 옮긴다 (11/18 물체 지도 시험).

식기함을 옮길 때는 판 위 물건(접시·컵·수저·수저통)도 같이 강체로 옮긴다 (실물에서 판을 통째로 민 것과 같음).
옮김 표기: "table1:0.2,0,0;holder:0,0,10"  (이름:dx m, dy m, 돌림 도 — 물체 가운데 기준 돌림). 실행기·시험 controller 가 같이 쓴다.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import scenario_layout as L  # noqa: E402
import gen_objects  # noqa: E402

NOMINAL = gen_objects.nominal()
HOLDER_ITEMS = ['PLATE1', 'PLATE2', 'CUP1', 'CUP2', 'SPOON1', 'SPOON2', 'CHOP1', 'CHOP2']
HOLDER_NAMES = ['chopsticks_holder', 'spoon_holder']


def parse_moves(s):
    out = {}
    for tok in (s or '').split(';'):
        tok = tok.strip()
        if not tok:
            continue
        name, _, v = tok.partition(':')
        dx, dy, dyaw = (float(a) for a in v.split(','))
        out[name.strip()] = (dx, dy, dyaw)
    return out


def actual_pose(name, mv):
    n = NOMINAL[name]
    dx, dy, dyaw = mv
    return (n[0] + dx, n[1] + dy, n[2] + dyaw)


def _rot_z(axis_angle, dth):
    """회전(축-각) 앞에 z 축 dth 돌림을 곱한 축-각."""
    ax, ay, az, a = axis_angle
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    ax, ay, az = ax / n, ay / n, az / n
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    R = [[c + ax * ax * C, ax * ay * C - az * s, ax * az * C + ay * s],
         [ay * ax * C + az * s, c + ay * ay * C, ay * az * C - ax * s],
         [az * ax * C - ay * s, az * ay * C + ax * s, c + az * az * C]]
    cz, sz = math.cos(dth), math.sin(dth)
    Z = [[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]
    M = [[sum(Z[i][k] * R[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    tr = max(-1.0, min(1.0, (M[0][0] + M[1][1] + M[2][2] - 1) / 2))
    ang = math.acos(tr)
    if ang < 1e-9:
        return [0, 0, 1, 0]
    if abs(ang - math.pi) < 1e-6:
        x = math.sqrt(max(0, (M[0][0] + 1) / 2))
        y = math.sqrt(max(0, (M[1][1] + 1) / 2))
        z = math.sqrt(max(0, (M[2][2] + 1) / 2))
        if x > 1e-6:
            y, z = M[0][1] / (2 * x), M[0][2] / (2 * x)
        elif y > 1e-6:
            z = M[1][2] / (2 * y)
        return [x, y, z, ang]
    s2 = 2 * math.sin(ang)
    return [(M[2][1] - M[1][2]) / s2, (M[0][2] - M[2][0]) / s2, (M[1][0] - M[0][1]) / s2, ang]


def _move_node(node, center, mv, base=None):
    """노드를 center 둘레로 mv (dx, dy, dyaw도) 만큼. base = (처음 translation, 처음 rotation) (되돌리기용)."""
    tr, rf = node.getField('translation'), node.getField('rotation')
    p0, r0 = base if base else (list(tr.getSFVec3f()), list(rf.getSFRotation()))
    th = math.radians(mv[2])
    c, s = math.cos(th), math.sin(th)
    rx, ry = p0[0] - center[0], p0[1] - center[1]
    tr.setSFVec3f([center[0] + c * rx - s * ry + mv[0], center[1] + s * rx + c * ry + mv[1], p0[2]])
    rf.setSFRotation(_rot_z(r0, th))
    node.resetPhysics()
    return (p0, r0)


def _find_by_name(sup, name):
    root = sup.getRoot().getField('children')
    for i in range(root.getCount()):
        n = root.getMFNode(i)
        f = n.getField('name')
        if f is not None and f.getSFString() == name:
            return n
    return None


class Mover:
    """처음 자리를 기억하고, 매번 처음 자리 기준으로 옮긴다 (시험을 여러 번 해도 쌓이지 않게)."""

    def __init__(self, sup):
        self.sup = sup
        self.base = {}
        self.nodes = {'holder': [sup.getFromDef('HOLDER')] + [sup.getFromDef(d) for d in HOLDER_ITEMS] +
                      [_find_by_name(sup, n) for n in HOLDER_NAMES]}
        for t in L.TABLES:
            self.nodes['table%d' % t] = [sup.getFromDef('TABLE%d' % t)]
        for k, ns in self.nodes.items():
            for n in ns:
                if n is not None:
                    self.base[n.getId()] = (list(n.getField('translation').getSFVec3f()), list(n.getField('rotation').getSFRotation()))

    def move(self, moves):
        """moves = {이름: (dx, dy, dyaw도)}. 빠진 이름은 처음 자리로."""
        for name, ns in self.nodes.items():
            mv = moves.get(name, (0.0, 0.0, 0.0))
            c = NOMINAL[name]
            for n in ns:
                if n is not None:
                    _move_node(n, c, mv, self.base[n.getId()])


def place_robot(sup, pose):
    """LIMO 를 (x, y, yaw도) 로 순간 이동 (바퀴 오도메트리는 모름 = '납치된 로봇')."""
    limo = sup.getFromDef('LIMO')
    limo.getField('translation').setSFVec3f([pose[0], pose[1], L.LIMO_Z])
    limo.getField('rotation').setSFRotation([0, 0, 1, math.radians(pose[2])])
    limo.resetPhysics()


def free_start(rng, moves=None, margin=0.05, room_margin=0.05):
    """방 안 무작위 출발 자세: 제자리 돌기(모든 방향)에 몸이 식탁·식기함·벽에 안 닿는 곳."""
    import semmap_core as C
    obst = []
    for name in NOMINAL:
        mv = (moves or {}).get(name, (0, 0, 0))
        a = actual_pose(name, mv)
        size = (L.H['size_x'], L.H['size_y']) if name == 'holder' else (L.T['size_x'], L.T['size_y'])
        obst.append((a, size))
    rr = math.hypot(L.R['front'], L.R['half_width']) + margin
    while True:
        # 주행 계획이 쓰는 바닥 안(L.ROOM) 기준 (벽 안쪽 면보다 좁음). 벽 기준으로 뽑으면 출발 자리가 '막힘' 이라 경로가 없었다 (11/18 (3) 시험 27번)
        x = rng.uniform(L.ROOM[0] + rr + room_margin, (L.ROOM[1] if L.NOWALLS else min(L.ROOM[1], L.WALL_X)) - rr - room_margin)
        y = rng.uniform(L.ROOM[2] + rr + room_margin, L.ROOM[3] - rr - room_margin)
        ok = True
        for (a, size) in obst:
            loc = C.to_local([[x, y]], (a[0], a[1], math.radians(a[2])))[0]
            dx = max(abs(loc[0]) - size[0] / 2, 0.0)
            dy = max(abs(loc[1]) - size[1] / 2, 0.0)
            if math.hypot(dx, dy) < rr:
                ok = False
                break
        if ok:
            return (x, y, rng.uniform(-180.0, 180.0))


def _rect_corners(pose, size):
    import semmap_core as C
    hx, hy = size[0] / 2, size[1] / 2
    return C.to_world([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], (pose[0], pose[1], math.radians(pose[2])))


def _rect_dist(a, b):
    """두 볼록 사각형(꼭짓점 4개) 사이 거리 (겹치면 0)."""
    import numpy as np

    def inside(p, q):
        s = None
        for i in range(4):
            e = q[(i + 1) % 4] - q[i]
            c = e[0] * (p[1] - q[i][1]) - e[1] * (p[0] - q[i][0])
            if s is None:
                s = c > 0
            elif (c > 0) != s:
                return False
        return True

    if any(inside(p, b) for p in a) or any(inside(p, a) for p in b):
        return 0.0
    best = 9.0
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(4):
                u, v = Q[i], Q[(i + 1) % 4]
                t = max(0.0, min(1.0, float(np.dot(p - u, v - u) / np.dot(v - u, v - u))))
                best = min(best, float(np.linalg.norm(p - (u + t * (v - u)))))
    return best


# 11/19 리드 결정: 실제 시연은 식탁 2개 + 식기함을 거리·배치 모두 무작위로 (강의실, 벽 없음). 약 4 x 5 m 안에서 자리·방향(0~360도) 완전 무작위.
# 최소 조건: 가구 사이 0.8 m 이상 (= 집기·놓기 면 앞 0.6 m 가 다른 가구 없이 빔), 가구는 구역 안. 구역 밖 바닥은 비어 있음. 못 맞춘 뽑기는 '불가능 배치'로 센다.
# 식탁 번호: 식기함에서 가까운 식탁 = 1번.
AREA = (-2.85, 1.15, -3.8, 1.2)       # x0, x1, y0, y1 (4 x 5 m, 예전 방 가운데)


def _stations_reachable(poses, rects, lane=0.6, margin=0.01):
    """일에 쓰는 서는 자리(식기함 두 긴 변 holder_a·b, 식탁 1·2 의 자리 1·2) 마다 LIMO 몸 사각형이 들어가는 길(서는 자리에서 긴 변을 따라
    앞이나 뒤로 lane m)이 다른 가구와 닿지 않는 쪽이 하나는 있어야 한다. 가구 사이 0.8 m 만으로는 다른 식탁이 들어가는 길을 막는
    배치가 있었다 (11/19 시험: 자리에서 식기함으로 '경로 없음'). 못 맞추면 불가능 배치."""
    import numpy as np
    import semmap_core as C

    def fp_rect(pose):
        return _rect_corners(pose, (2 * L.R['front'] + 2 * margin, 2 * L.R['half_width'] + 2 * margin))   # LIMO 몸 (주행 계획 _fp_pts 와 같은 크기)

    def free(pose, own):
        r = fp_rect(pose)
        return all(_rect_dist(r, rects[n]) > 0.0 for n in rects if n != own)

    need = [('holder', L.STATIONS['holder_a']), ('holder', L.STATIONS['holder_b'])]
    for t in (1, 2):
        for seat in (1, 2):
            need.append(('table%d' % t, L.seat_pose('plate', 0, t, seat, 0.0)))
    for own, st in need:
        T = C.delta(NOMINAL[own], poses[own])
        g = C.apply_delta(T, st)
        if not free(g, own):
            return False
        okdir = False
        for sg in (1, -1):
            pts = [(g[0] + sg * d * math.cos(math.radians(g[2])), g[1] + sg * d * math.sin(math.radians(g[2])), g[2]) for d in np.linspace(0.1, lane, 6)]
            if all(free(p, own) for p in pts):
                okdir = True
                break
        if not okdir:
            return False
    return True


def random_layout(rng, area=AREA, gap=0.8, clear=0.0, max_draws=2000):
    """반환 (moves, 불가능 뽑기 수). moves = 배치 자세 기준 (dx, dy, dyaw도) — 실행기·판정이 쓰는 꼴 그대로."""
    names = ['holder', 'table1', 'table2']
    bad = 0
    for _ in range(max_draws):
        poses = {n: (float(rng.uniform(area[0], area[1])), float(rng.uniform(area[2], area[3])), float(rng.uniform(-180.0, 180.0)))
                 for n in names}
        rects = {n: _rect_corners(poses[n], (L.H['size_x'], L.H['size_y']) if n == 'holder' else (L.T['size_x'], L.T['size_y']))
                 for n in names}
        ok = all(_rect_dist(rects[a], rects[b]) >= gap for i, a in enumerate(names) for b in names[i + 1:])
        for r in rects.values():
            ok &= bool(r[:, 0].min() >= area[0] + clear and r[:, 0].max() <= area[1] - clear and
                       r[:, 1].min() >= area[2] + clear and r[:, 1].max() <= area[3] - clear)
        if ok:
            ok = _stations_reachable(poses, rects)
        if not ok:
            bad += 1
            continue
        h = poses['holder']
        d1 = math.hypot(poses['table1'][0] - h[0], poses['table1'][1] - h[1])
        d2 = math.hypot(poses['table2'][0] - h[0], poses['table2'][1] - h[1])
        if d2 < d1:                       # 식기함에서 가까운 식탁 = 1번
            poses['table1'], poses['table2'] = poses['table2'], poses['table1']
        mv = {n: (poses[n][0] - NOMINAL[n][0], poses[n][1] - NOMINAL[n][1], poses[n][2] - NOMINAL[n][2]) for n in names}
        return mv, bad
    raise RuntimeError('배치 못 찾음 (%d 번 불가능)' % bad)


def random_moves(rng, dpos=0.3, dyaw=20.0, gap=0.55, wall_gap=0.03, room_gap=0.45, only=None):
    """무작위 시험 배치 (11/18 (3) 리드: 식탁·식기함 ±0.3 m, ±20도). 식탁 1·2 와 식기함을 함께 옮긴다.
    조건: 물체 사이 gap(LIMO 가 지나갈 틈) 이상, 식기함은 벽(앞)과 wall_gap 이상, 나머지 방 벽과 room_gap 이상.
    식기함의 LIMO 서는 자리(두 긴 변 옆)가 벽 안에 있어야 함."""
    names = list(NOMINAL)
    for _ in range(2000):
        mv = {n: (float(rng.uniform(-dpos, dpos)), float(rng.uniform(-dpos, dpos)), float(rng.uniform(-dyaw, dyaw))) if only in (None, n)
              else (0.0, 0.0, 0.0) for n in names}
        rects = {}
        for n in names:
            size = (L.H['size_x'], L.H['size_y']) if n == 'holder' else (L.T['size_x'], L.T['size_y'])
            rects[n] = _rect_corners(actual_pose(n, mv[n]), size)
        ok = True
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if _rect_dist(rects[a], rects[b]) < gap:
                    ok = False
        for n, r in rects.items():
            x0, x1 = r[:, 0].min(), r[:, 0].max()
            y0, y1 = r[:, 1].min(), r[:, 1].max()
            if x1 > L.WALL_X - (wall_gap if n == 'holder' else room_gap) or x0 < L.ROOM_WALLS['x0'] + room_gap or \
                    y0 < L.ROOM_WALLS['y0'] + room_gap or y1 > L.ROOM_WALLS['y1'] - room_gap:
                ok = False
        if ok:
            return mv if only is None else {only: mv[only]}
    raise RuntimeError('배치 못 찾음')
