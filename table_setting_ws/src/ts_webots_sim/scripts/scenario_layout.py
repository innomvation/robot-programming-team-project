#!/usr/bin/env python3
"""11/18 새 시나리오 (자리 세팅: 물건 4종 x 자리 1~2, 식탁 2개 중 하나) 의 배치·서는 자리·경로·팔 계획. 한 곳에서 계산한다.

읽는 값: config/environment.yaml 의 `scenario:` 섹션 (좌표계 설명도 거기). 팔 계산: omx_ik.py (실물 관절 한계 포함).
쓰는 곳: gen_scenario_world.py (월드), controllers/scenario_runner/scenario_runner.py (실행).
집기 자세 = 실물 시범의 "쥔 순간" 관절값 (scenario.demo, scripts/extract_demo_grasp.py). 시범 손끝 위치와 시뮬 물건 위치가
1 cm 넘게 다르면 시범의 손 기울기(q2+q3+q4)와 손목 돌림(q5)은 그대로 두고 위치만 IK 로 맞춘다 (check 가 차이를 출력).

usage:
  scenario_layout.py check     모든 물건 x 자리(두 식탁)의 집기·놓기 계획을 계산해 관절 한계 안인지 확인 (Webots 없이)
  scenario_layout.py show      배치 좌표 출력
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import env_config  # noqa: E402
import omx_ik  # noqa: E402

_C = env_config.load()
SC = _C['scenario']
_D = env_config.derived()
LIMO_Z = _D['limo_z']                     # LIMO 몸체 기준점 높이 (omx_ik 의 z 기준)
H, T, S, I, R = SC['holder'], SC['table'], SC['seat'], SC['items'], SC['robot']
DEMO = SC['demo']

# ---------------------------------------------------------------- 식기함 (월드)
HOLDER_X = (0.0, H['size_x'])
HOLDER_Y = (-H['size_y'] / 2, H['size_y'] / 2)
WALL_X = H['size_x'] + SC['wall_gap']
TOP = H['top']
LIMO_SIDE_Y = H['size_y'] / 2 + H['wheel_gap'] + R['half_width']
STATIONS = {   # 서는 자리 (x, y, yaw deg). 둘 다 벽을 봄
    'holder_a': (H['limo_x'], LIMO_SIDE_Y, 0.0),     # 왼쪽 = 접시 자리
    'holder_b': (H['limo_x'], -LIMO_SIDE_Y, 0.0),    # 오른쪽 = 컵·수저 자리
}
HOME = (-0.40, LIMO_SIDE_Y, 0.0)
PLATE_R = I['plate_d'] / 2
PLATE_FOOT_R = 0.045                      # 접시 충돌 모양 = 굽(지름 9 cm, 높이 6 mm). 테두리(4.5~7 cm)는 손가락이 끼운다
PLATE_COLLIDE_H = 0.006
COL_Y = HOLDER_Y[0] + H['col_edge_in']
PLATE_Y = HOLDER_Y[1] - H['plate_edge_in'] - PLATE_R
STICK_BOTTOM = TOP + 0.005                # 통 바닥 두께 5 mm


def _items():
    ax, bx = STATIONS['holder_a'][0], STATIONS['holder_b'][0]
    it = {'plate': [], 'cup': [], 'spoon': [], 'chopsticks': []}
    for dx in H['plate_dx']:
        it['plate'].append({'xy': (ax + dx, PLATE_Y), 'z': TOP})
    for dx in H['cup_dx']:
        it['cup'].append({'xy': (bx + dx, COL_Y), 'z': TOP})
    for name, dx, length in (('chopsticks', H['chop_dx'], I['chop_len']), ('spoon', H['spoon_dx'], I['spoon_len'])):
        for s in (-1, 1):   # 벽에서 먼 것부터
            it[name].append({'xy': (bx + dx + s * H['stick_spread'], COL_Y), 'z': STICK_BOTTOM, 'len': length,
                             'holder_xy': (bx + dx, COL_Y)})
    return it


ITEMS = _items()
ITEM_STATION = {'plate': 'holder_a', 'cup': 'holder_b', 'spoon': 'holder_b', 'chopsticks': 'holder_b'}

# ---------------------------------------------------------------- 식탁·자리
# 식탁: 긴 변(62.5)이 x(벽 쪽) 방향. 자리 1 = 식기함 쪽 긴 변(+y), 자리 2 = 반대쪽 긴 변(-y). 마주 봄
TABLES = {i + 1: tuple(c) for i, c in enumerate(T['centers'])}


def table_rect(t):
    c = TABLES[t]
    return (c[0] - T['size_x'] / 2, c[0] + T['size_x'] / 2, c[1] - T['size_y'] / 2, c[1] + T['size_y'] / 2)


def seat_frame(t, seat):
    x0, x1, y0, y1 = table_rect(t)
    cx = TABLES[t][0]
    if seat == 1:
        return {'edge': (cx, y1), 'v': (0.0, -1.0), 'u': (-1.0, 0.0)}
    return {'edge': (cx, y0), 'v': (0.0, 1.0), 'u': (1.0, 0.0)}


SIDE_GAP = R['table_gap'] + R['half_width']   # 식탁 가장자리 → LIMO 중심 (긴 변 옆에 나란히 섬)
SEAT_YAW = 0.0                            # 자리 앞에서는 벽 쪽(+x)을 보고 식탁 긴 변과 나란히
WEST_X = min(table_rect(t)[0] for t in TABLES) - 0.45   # 식탁 서쪽 끝에서 45 cm: 돌아가는 줄


def seat_lane_y(t, seat):
    x0, x1, y0, y1 = table_rect(t)
    return y1 + SIDE_GAP if seat == 1 else y0 - SIDE_GAP


def seat_point(t, seat, uv):
    s = seat_frame(t, seat)
    u, v = uv
    return (s['edge'][0] + u * s['u'][0] + v * s['v'][0], s['edge'][1] + u * s['u'][1] + v * s['v'][1])


def spot(item, t, seat):
    return seat_point(t, seat, S[item])


# ---------------------------------------------------------------- 좌표 변환
def to_base(p, pose):
    x, y, yaw = pose[0], pose[1], math.radians(pose[2])
    dx, dy = p[0] - x, p[1] - y
    return (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy)


def to_world(p, pose):
    x, y, yaw = pose[0], pose[1], math.radians(pose[2])
    return (x + math.cos(yaw) * p[0] - math.sin(yaw) * p[1], y + math.sin(yaw) * p[0] + math.cos(yaw) * p[1])


def joint1_world(pose):
    return to_world((omx_ik.J1[0], omx_ik.J1_Y), pose)


def _rot(v, a):
    return (math.cos(a) * v[0] - math.sin(a) * v[1], math.sin(a) * v[0] + math.cos(a) * v[1])


def _unit(dx, dy):
    n = math.hypot(dx, dy)
    return (dx / n, dy / n)


# ---------------------------------------------------------------- 팔 기본
FOLD = [0.0, -1.0, 0.75, 1.15, 0.0]       # 빈손 이동 자세 (몸 위로 접음)


def pitch_of(q):
    return q[1] + q[2] + q[3]


def _ik(pose, p_world, zw, pitch, q5):
    """pitch, q5: rad."""
    b = to_base(p_world, pose)
    return omx_ik.ik_q5(b[0], b[1], zw - LIMO_Z, q5, pitch)


def _line(pose, p0, z0, p1, z1, pitch, q5, step=0.03):
    n = max(1, int(math.ceil(math.hypot(p1[0] - p0[0], p1[1] - p0[1], z1 - z0) / step)))
    return [_ik(pose, (p0[0] + i / n * (p1[0] - p0[0]), p0[1] + i / n * (p1[1] - p0[1])), z0 + i / n * (z1 - z0), pitch, q5)
            for i in range(1, n + 1)]


def _carry_q(pose, side, zw, pitch, q5, r=0.17):
    """들고 이동하는 자세: 몸 옆 위 (side +1 = 왼쪽, -1 = 오른쪽). 안 되면 가까운 높이·거리를 찾는다."""
    last = None
    for dz in (0.0, -0.02, -0.04, -0.06, -0.08, 0.02, 0.04):
        for rr in (r, r + 0.03, r - 0.03, r + 0.06):
            try:
                return _ik(pose, to_world((omx_ik.J1[0], side * rr), pose), zw + dz, pitch, q5)
            except ValueError as e:
                last = e
    raise ValueError('carry: %s' % last)


def tool_world(q, pose):
    f = omx_ik.fk(q)
    return to_world(f[:2], pose) + (f[2] + LIMO_Z,)


def gap_of(g):
    """시뮬 손가락 패드 사이 (gripper_joint_1 = g, cups.py 와 같은 식)."""
    return 0.0183 + 0.118 * math.sin(g) - 0.018 * math.cos(g)


def cmd_for_gap(gap):
    lo, hi = -0.2, 1.0
    for _ in range(60):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if gap_of(m) < gap else (lo, m)
    return (lo + hi) / 2


GRIP = {   # 그리퍼 명령 (gripper_joint_1, rad): 벌림, 닫기 (닫기 = 쥐는 폭 - 2 mm, 살살)
    'plate': (0.55, cmd_for_gap(0.004)),      # 접시 테두리 (테두리엔 충돌 모양 없음, 보이는 테두리를 끼운다)
    'cup': (0.70, cmd_for_gap(0.052)),        # 엎은 컵 몸통 (지름 약 5.5 cm)
    'spoon': (0.55, cmd_for_gap(0.010)),      # 숟가락 손잡이 폭 1.2 cm
    'chopsticks': (0.55, cmd_for_gap(0.020)), # 포장 젓가락 폭 2.2 cm
}


def stick_geom(item):
    """수저: (전체 길이, 쥔 점 → 손잡이 끝 길이). 쥔 높이 = grip_z (바닥 30 cm)."""
    L = I['chop_len'] if item == 'chopsticks' else I['spoon_len']
    return L, STICK_BOTTOM + L - I['grip_z']


# ---------------------------------------------------------------- 집기 (시범 관절값)
def grasp_target(item, k, pose):
    """시뮬 물건에서 쥘 손끝 점 (월드 x, y, z) 와 시범 손끝 점."""
    obj = ITEMS[item][k]
    d = DEMO[item][k]
    fw = tool_world(d['grasp'], pose)
    if item == 'plate':
        c = obj['xy']
        u = _unit(fw[0] - c[0], fw[1] - c[1])
        r = min(max(math.hypot(fw[0] - c[0], fw[1] - c[1]), PLATE_FOOT_R + 0.008), PLATE_R - 0.005)
        tgt = (c[0] + r * u[0], c[1] + r * u[1], max(fw[2], TOP + 0.012))   # 아래 손가락이 판에 안 닿게
    elif item == 'cup':
        c = obj['xy']
        tgt = (c[0], c[1], min(max(fw[2], TOP + 0.06), TOP + 0.088))
    else:
        c = obj['xy']
        tgt = (c[0], c[1], I['grip_z'])
    return tgt, fw


def plan_pick(item, k, pose):
    """식기함 자리에서 물건 k 를 집는 계획. steps = [('arm', T, [q..]) | ('grip', g, T) | ('attach',) ...]."""
    d = DEMO[item][k]
    tgt, fw = grasp_target(item, k, pose)
    pg, q5g = pitch_of(d['grasp']), d['grasp'][4]
    shift = math.dist(tgt, fw)
    if shift < 0.003:
        qg = omx_ik.check_limits(list(d['grasp']))
    else:
        qg = _ik(pose, tgt, tgt[2], pg, q5g)
    # 다가가는 자세 = 시범 1 s 전 자세를 같은 만큼 옮긴 것, 그 위 5 cm 에서 내려온다
    pw = tool_world(d['pre'], pose)
    pre_p = (pw[0] + tgt[0] - fw[0], pw[1] + tgt[1] - fw[1], pw[2] + tgt[2] - fw[2])
    if math.dist(pre_p, tgt) < 0.02:      # 시범이 거의 그 자리에서 쥔 경우: 손 방향 반대로 4 cm 물러난 점
        j1 = joint1_world(pose)
        u = _unit(tgt[0] - j1[0], tgt[1] - j1[1])
        pre_p = (tgt[0] - 0.04 * u[0] * math.cos(pg), tgt[1] - 0.04 * u[1] * math.cos(pg), tgt[2] + 0.04 * math.sin(pg))
    pp, q5p = pitch_of(d['pre']), d['pre'][4]
    try:
        q_pre = _ik(pose, pre_p, pre_p[2], pp, q5p)
        q_hi = _ik(pose, pre_p, pre_p[2] + 0.05, pp, q5p)
    except ValueError:
        q_pre = _ik(pose, tgt, tgt[2] + 0.05, pg, q5g)
        q_hi = q_pre
    try:
        approach = _line(pose, pre_p, pre_p[2], tgt, tgt[2], pg, q5g, step=0.02)[:-1] + [qg]
    except ValueError:
        approach = [qg]
    side = 1 if to_base(tgt, pose)[1] > 0 else -1
    o, c = GRIP[item]
    if item in ('plate', 'cup'):
        lift_z = tgt[2] + (0.06 if item == 'plate' else 0.05)
        up = None
        for dz in (lift_z - tgt[2], 0.04, 0.03):
            try:
                up = _line(pose, tgt, tgt[2], tgt, tgt[2] + dz, pg, q5g)
                break
            except ValueError:
                continue
        if up is None:
            raise ValueError('%s %d lift' % (item, k + 1))
        carry = _carry_q(pose, side, 0.33 if item == 'plate' else 0.36, pg, q5g)
    else:
        # 수저: 아래 끝이 통 테두리 + 2 cm 가 될 때까지 곧게 든다. 높이 올라갈수록 손을 덜 숙인다 (닿는 기울기 중 시범에 가장 가까운 값)
        zl = TOP + I['cup_h'] + 0.02 + (I['grip_z'] - STICK_BOTTOM)
        up = []
        n = max(1, int(math.ceil((zl - tgt[2]) / 0.025)))
        p_cur = pg
        for i in range(1, n + 1):
            z = tgt[2] + (zl - tgt[2]) * i / n
            q = None
            p = p_cur
            while p > math.radians(-5):
                try:
                    q = _ik(pose, tgt, z, p, q5g)
                    break
                except ValueError:
                    p -= math.radians(2)
            if q is None:
                raise ValueError('%s %d lift z %.3f' % (item, k + 1, z))
            p_cur = p
            up.append(q)
        carry = _carry_q(pose, side, zl, p_cur, q5g, r=0.20)
    steps = [('grip', o, 0.4), ('arm', 3.0, [q_hi]), ('arm', 1.2, [q_pre]), ('arm', 1.6, approach), ('grip', c, 1.0),
             ('attach',), ('arm', 1.8, up), ('arm', 2.5, [carry])]
    # 놓을 때 쓰는 값: 물건 기준점이 손끝에서 어디 있는지 (팔 방향 기준), 손 기울기
    j1 = joint1_world(pose)
    a1 = math.atan2(tgt[1] - j1[1], tgt[0] - j1[0])
    ref = ITEMS[item][k]['xy']
    off = _rot((ref[0] - tgt[0], ref[1] - tgt[1]), -a1)
    return {'steps': steps, 'carry': carry, 'pitch': pg, 'q5': q5g, 'tool': tgt, 'zg': tgt[2], 'demo_fk': fw,
            'shift': shift, 'off': off, 'dz': tgt[2] - TOP}


# 계획 없이도 자리 앞 서는 자세를 정할 수 있게: 식기함 자리에서 계산한 손끝-물건 관계
def pick_ref(item, k):
    return plan_pick(item, k, STATIONS[ITEM_STATION[item]])


# ---------------------------------------------------------------- 놓기
def place_tool_xy(item, k, t, seat, a1=None):
    """놓을 때 손끝 점 (월드 x, y). a1 = joint1 → 손끝 방향 (모르면 자리 안쪽 방향)."""
    c = spot(item, t, seat)
    s = seat_frame(t, seat)
    if item in ('plate', 'cup'):
        pk = pick_ref(item, k)
        if a1 is None:
            a1 = math.atan2(s['v'][1], s['v'][0])
        o = _rot(pk['off'], a1)
        return (c[0] - o[0], c[1] - o[1])
    L, above = stick_geom(item)
    d = -L / 2 + above              # 손잡이 끝이 손님 쪽(v 작은 쪽), 쥔 점은 거기서 above 만큼 안쪽
    return (c[0] + d * s['v'][0], c[1] + d * s['v'][1])


def seat_pose(item, k, t, seat):
    """자리 앞 서는 자세: 식탁 긴 변 옆에 나란히(+x 를 봄), joint1 이 놓을 손끝 점과 옆으로 일직선 (팔 ±90도)."""
    tool = place_tool_xy(item, k, t, seat)
    return (tool[0] - omx_ik.J1[0], seat_lane_y(t, seat), SEAT_YAW)


def stick_place_pose(pg):
    """수저: 손목을 반 바퀴 돌리고(q5 ± pi), 손 기울기 = 90도 - 쥘 때 기울기 -> 수저가 수평으로 눕고 손잡이가 로봇 쪽."""
    return math.pi / 2 - pg


def plan_place(item, k, t, seat, pose, pk):
    """pk = plan_pick 결과 (손 기울기·손목·든 자세)."""
    top = T['top']
    o, c = GRIP[item]
    j1 = joint1_world(pose)
    if item in ('plate', 'cup'):
        pg, q5 = pk['pitch'], pk['q5']
        tool = place_tool_xy(item, k, t, seat)
        for _ in range(4):        # 손끝 위치에 따라 팔 방향이 바뀌므로 몇 번 맞춘다
            a1 = math.atan2(tool[1] - j1[1], tool[0] - j1[0])
            tool = place_tool_xy(item, k, t, seat, a1)
        zp = top + pk['dz'] + 0.003
        za = zp + 0.06
        last = None
        for dp in (0, 5, 10, 15):   # 시범 기울기로 안 닿으면 조금 덜 숙여 놓는다 (든 물건이 dp 도 기운 채 내려앉음)
            try:
                p_ = pg - math.radians(dp)
                above = _ik(pose, tool, za, p_, q5)
                down = _line(pose, tool, za, tool, zp + 0.003 * dp / 5, p_, q5)
                up = _line(pose, tool, zp, tool, za, p_, q5)
                break
            except ValueError as e:
                last = e
        else:
            raise ValueError(last)
        steps = [('arm', 3.0, [above]), ('arm', 2.0, down), ('grip', o, 0.6), ('detach',), ('arm', 1.5, up),
                 ('arm', 3.0, [FOLD])]
        return {'steps': steps, 'tool': tool, 'zp': zp, 'tilt': dp}
    tool = place_tool_xy(item, k, t, seat)
    thick = I['chop_t'] if item == 'chopsticks' else 0.012
    pl = stick_place_pose(pk['pitch'])
    q5r = pk['q5'] - math.pi if pk['q5'] - math.pi >= -3.14 else pk['q5'] + math.pi
    zp = top + thick / 2 + 0.006
    za = zp + 0.08
    rolled = list(pk['carry'])
    rolled[4] = q5r
    above = _ik(pose, tool, za, pl, q5r)
    down = _line(pose, tool, za, tool, zp, pl, q5r)
    up = _line(pose, tool, zp, tool, za, pl, q5r)
    steps = [('arm', 2.5, [rolled]), ('arm', 3.0, [above]), ('arm', 2.0, down), ('grip', o, 0.6), ('detach',),
             ('arm', 1.5, up), ('arm', 3.5, [FOLD])]
    return {'steps': steps, 'tool': tool, 'zp': zp}


# ---------------------------------------------------------------- 경로 (웨이포인트, 월드)
# 지금 줄을 따라 곧게 서쪽 줄(WEST_X)까지 → 서쪽 줄을 따라 남북으로 → 목표 줄에서 +x 로 곧게 들어간다.
# 서쪽 줄은 식탁·식기함에서 45 cm 이상 떨어져 있어 거기서 제자리 돌기를 해도 아무것에도 안 닿는다.
def route(start, goal):
    sx, sy = start[0], start[1]
    wps = []
    if abs(sx - WEST_X) > 0.02:
        wps.append((WEST_X, sy))
    wps.append((WEST_X, goal[1]))
    wps.append((goal[0], goal[1]))
    out = []
    for p in wps:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 0.01:
            out.append(p)
    return out, goal[2]


# 충돌 확인용 장애물 사각형 (x0, x1, y0, y1): 식기함 판, 식탁, 벽
OBSTACLES = {'holder': (HOLDER_X[0], HOLDER_X[1], HOLDER_Y[0], HOLDER_Y[1]), 'wall': (WALL_X, WALL_X + 0.5, -9.0, 9.0)}
for _t in TABLES:
    OBSTACLES['table%d' % _t] = table_rect(_t)


def footprint_hit(pose, margin=0.01):
    """LIMO 바닥 사각형(322 x 220 mm) + margin 이 장애물과 겹치면 그 이름, 아니면 None."""
    hl, hw = R['front'] + margin, R['half_width'] + margin
    pts = []
    for a in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for b in (-1.0, -0.5, 0.0, 0.5, 1.0):
            if abs(a) == 1.0 or abs(b) == 1.0:
                pts.append(to_world((a * hl, b * hw), pose))
    for name, (x0, x1, y0, y1) in OBSTACLES.items():
        for p in pts:
            if x0 < p[0] < x1 and y0 < p[1] < y1:
                return name
    return None


# ---------------------------------------------------------------- 작업 순서
ORDER_ITEMS = ['plate', 'cup', 'spoon', 'chopsticks']   # 접시 -> 컵 -> 숟가락 -> 젓가락


def tasks(order=None, people=None, table=None):
    """[(물건, 식기함의 몇 번째(0, 1), 식탁, 자리)]. seat_first = 자리 1 을 다 차린 뒤 자리 2."""
    order = order or SC.get('order', 'seat_first')
    people = int(people or SC.get('people', 2))
    table = int(table or SC.get('table_no', 1))
    if not 1 <= people <= 2:
        raise ValueError('people must be 1 or 2 (식기함에 물건이 2개씩)')
    if table not in TABLES:
        raise ValueError('table %d not in %s' % (table, sorted(TABLES)))
    seats = list(range(1, people + 1))
    if order == 'item_first':
        return [(it, s - 1, table, s) for it in ORDER_ITEMS for s in seats]
    if order == 'seat_first':
        return [(it, s - 1, table, s) for s in seats for it in ORDER_ITEMS]
    raise ValueError('order must be seat_first or item_first')


def parse_order(text):
    """'1번 테이블 2명' / '2 1' -> (table, people)."""
    import re
    nums = [int(x) for x in re.findall(r'\d+', text or '')]
    if len(nums) >= 2:
        return nums[0], nums[1]
    if len(nums) == 1:
        return nums[0], None
    return None, None


def _fmt(q):
    return '[' + ', '.join('%.3f' % v for v in q) + ']'


def check():
    ok = True
    for item in ORDER_ITEMS:
        for k in range(2):
            st = STATIONS[ITEM_STATION[item]]
            try:
                pk = plan_pick(item, k, st)
                print('%-10s %d pick  OK pitch %.0f q5 %.2f  tool (%.3f, %.3f, %.3f)  demo fk (%.3f, %.3f, %.3f) -> moved %.1f cm' % (
                    item, k + 1, math.degrees(pk['pitch']), pk['q5'], *pk['tool'], *pk['demo_fk'], 100 * pk['shift']))
            except ValueError as e:
                ok = False
                print('%-10s %d pick  FAIL %s' % (item, k + 1, e))
                continue
            for t in TABLES:
                seat = k + 1
                pose = seat_pose(item, k, t, seat)
                try:
                    pl = plan_place(item, k, t, seat, pose, pk)
                    print('%-10s   place table %d seat %d OK  LIMO (%.3f, %.3f, %.0f)  tool (%.3f, %.3f) z %.3f  spot (%.3f, %.3f)' % (
                        '', t, seat, pose[0], pose[1], pose[2], pl['tool'][0], pl['tool'][1], pl['zp'], *spot(item, t, seat)))
                except ValueError as e:
                    ok = False
                    print('%-10s   place table %d seat %d FAIL %s' % ('', t, seat, e))
    print('CHECK=%s' % ('OK' if ok else 'FAIL'))
    return ok


def show():
    print('holder x %s y %s top %.3f, wall x %.3f, west lane x %.3f' % (HOLDER_X, HOLDER_Y, TOP, WALL_X, WEST_X))
    for k, v in STATIONS.items():
        print('station %s %s' % (k, v))
    for k, v in ITEMS.items():
        for i, o in enumerate(v):
            print('item %s %d %s' % (k, i + 1, o))
    for t in TABLES:
        print('table %d rect %s lanes %.3f / %.3f' % (t, tuple(round(v, 4) for v in table_rect(t)), seat_lane_y(t, 1), seat_lane_y(t, 2)))
    print('tasks (default):', tasks())


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'check'
    if cmd == 'show':
        show()
    else:
        sys.exit(0 if check() else 1)
