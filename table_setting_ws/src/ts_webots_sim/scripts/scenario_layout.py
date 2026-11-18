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
import arm_geom  # noqa: E402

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
PLATE_RIM_T = 0.006                       # 실물형: 테두리 충돌 원판 두께 (보이는 테두리 높이 안). 실물 접시 테두리 두께는 확인 필요
PLATE_RIM_Z = I['plate_h'] - 0.006        # 그 원판 중심 높이 (접시 바닥 기준)
# 실물형 접시 수직 집기 (SCEN_PLATE_VERTICAL=1, 11/18 리드 ④): 손을 수직으로 세워 테두리 바로 위에서 곧게 내려가 테두리 벽을
# 손가락 사이에 끼우고 (손목 돌림으로 손가락 닫는 방향 = 접시 반지름 방향) 곧게 든다. 이때 접시 충돌 모양은 '오목한 접시'
# (바닥판 + 테두리 벽 24 조각) 로 바꾼다 — 안쪽 손가락이 테두리 안으로 내려갈 자리가 있어야 하기 때문. 실물 접시 테두리 모양은 확인 필요.
PLATE_VERTICAL = os.environ.get('SCEN_PLATE_VERTICAL') == '1'
PLATE_DISH = PLATE_VERTICAL or os.environ.get('SCEN_PLATE_DISH') == '1'   # 오목한 접시 모양만 (비교 시험: 예전 시범 자세 + 오목한 접시)
PLATE_WALL_R = 0.066                      # 테두리 벽 가운데 반지름 (벽 0.064~0.068)
PLATE_WALL_T = 0.004                      # 벽 두께 (반지름 방향)
PLATE_FLOOR_T = 0.004                     # 바닥판 두께 (반지름 0.064)
PLATE_PINCH_Z = 0.010                     # 손끝 기준점 높이 (접시 바닥 기준). 손가락 패드 = 손끝 -2.6 ~ +9.4 mm → 벽 7.4~18 mm 를 끼움
# 실물형 일회용 접시 (SCEN_PLATE_FLAT=1, 11/18 리드 피드백: 실물 접시는 세운 벽이 없다). 시범 영상(platb) 쥔 순간을 보고 정한 모양 — 치수는 영상 추정, 확인 필요.
#   리드 사진(흰 플라스틱 일회용 접시, 11/18): 평평한 격자 바닥(반지름 4.5 cm) -> 낮게 비스듬히 올라가는 골 무늬 테두리(4.5 ~ 6.6 cm, 높이 0 -> 1.5 cm)
#   -> 맨 끝 얇고 좁은 입술(6.6 ~ 7 cm, 판에서 1.5 cm 떠 있음). 두께 2 mm (실물은 더 얇음, 물리 안정 때문에 두껍게). 치수는 사진·영상 추정, 확인 필요.
#   집기 SCEN_PLATE_GRASP: A = 손을 세워 가장자리를 반지름 방향으로 꽉 집기, B = 손을 눕혀 가장자리를 위아래로(손가락 하나 위, 하나 아래) 집기.
PLATE_FLAT = os.environ.get('SCEN_PLATE_FLAT') == '1'
PLATE_GRASP = os.environ.get('SCEN_PLATE_GRASP', 'A') if PLATE_FLAT else None
PLATE_FLOOR_R = 0.045                     # 평평한 바닥 반지름
PLATE_SLOPE_R = 0.066                     # 비스듬한 테두리 끝 = 입술 시작
PLATE_LIP_Z = 0.015                       # 입술 아랫면 높이 (접시 바닥 기준)
PLATE_SHEET_T = 0.002                     # 판 두께
if PLATE_FLAT:
    PLATE_VERTICAL = False
    PLATE_DISH = False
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
    # 통 안 두 개는 팔(joint1) 쪽 반지름 방향으로 앞뒤에 둔다 (실물: 집을 것을 로봇 쪽에, 다른 것은 컵 먼 쪽 벽에 기대 둠 - environment.yaml B7·B8).
    # 예전엔 x 로 ±1.2 cm 나란히 = 손가락 닫는 방향으로 옆이라(젓가락 사이 2 mm) 벌린 손가락이 옆 것을 쳐서 집기가 거의 다 빈손이었다 (11/18 (4) 시험).
    sb = STATIONS['holder_b']
    cy_, sy_ = math.cos(math.radians(sb[2])), math.sin(math.radians(sb[2]))
    j1b = (sb[0] + cy_ * omx_ik.J1[0] - sy_ * omx_ik.J1_Y, sb[1] + sy_ * omx_ik.J1[0] + cy_ * omx_ik.J1_Y)
    for name, dx, length in (('chopsticks', H['chop_dx'], I['chop_len']), ('spoon', H['spoon_dx'], I['spoon_len'])):
        hx_, hy_ = bx + dx, COL_Y
        ux, uy = j1b[0] - hx_, j1b[1] - hy_
        n_ = math.hypot(ux, uy)
        ux, uy = ux / n_, uy / n_
        for s in (1, -1):   # 팔 쪽 것부터
            it[name].append({'xy': (hx_ + s * H['stick_spread'] * ux, hy_ + s * H['stick_spread'] * uy), 'z': STICK_BOTTOM, 'len': length,
                             'holder_xy': (hx_, hy_)})
    return it


ITEMS = _items()
ITEM_STATION = {'plate': 'holder_a', 'cup': 'holder_b', 'spoon': 'holder_b', 'chopsticks': 'holder_b'}

# 방 둘레 벽 (안쪽 면, 월드). 바닥(Plane 4.6 x 4.8, 가운데 (-0.6, -1.3)) 끝. 실물 위치는 확인 필요
ROOM_WALLS = {'x0': -2.9, 'y0': -3.7, 'y1': 1.1}


def leg_points():
    """식기함·식탁 종이컵 다리 중심 (월드 x, y) — 라이다로 보는 것 (gen_scenario_world.py 와 같은 식)."""
    out = []
    cx = sum(HOLDER_X) / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append(('holder', (cx + sx * (H['size_x'] / 2 - 0.06), sy * (H['size_y'] / 2 - 0.06))))
    for t, c in TABLES.items():
        for sx in (-1, 1):
            for sy in (-1, 1):
                out.append(('table%d' % t, (c[0] + sx * (T['size_x'] / 2 - 0.06), c[1] + sy * (T['size_y'] / 2 - 0.06))))
    return out


LEG_R_LIDAR = 0.035 + (0.0265 - 0.035) * 0.111 / 0.15   # 라이다 높이(0.111 m)에서 종이컵 다리 반지름 (아래 0.035 -> 위 0.0265)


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


PLATE_CLOSE = float(os.environ.get('SCEN_PLATE_CLOSE', '-0.15'))   # 일회용 접시: 끝까지 닫기 명령 (얇은 입술 2 mm 는 cmd_for_gap 식(0 = 패드 맞닿음)보다 더 닫아야 패드가 닿음, 시뮬에서 확인)
SQUEEZE = 0.006 if os.environ.get('SCEN_REAL') == '1' else 0.002   # 실물형(마찰로 쥐기)은 6 mm 더 닫아 꽉 쥔다
GRIP = {   # 그리퍼 명령 (gripper_joint_1, rad): 벌림, 닫기 (닫기 = 쥐는 폭 - SQUEEZE)
    'plate': ((cmd_for_gap(0.032), PLATE_CLOSE) if PLATE_FLAT and PLATE_GRASP in ('A', 'A0') else  # A: 가장자리를 꽉
              (cmd_for_gap(0.014), PLATE_CLOSE) if PLATE_FLAT else    # B: 1.4 cm 만 벌림 (아래 손가락 패드 6 mm 가 판과 입술 아랫면(1.5 cm) 사이로 들어가게), 두께 2 mm 를 위아래로 꽉
              (cmd_for_gap(0.030), cmd_for_gap(PLATE_WALL_T - SQUEEZE)) if PLATE_VERTICAL else   # 수직 집기: 벽 4 mm 를 3 cm 벌려 끼움
              (0.55, cmd_for_gap(PLATE_RIM_T - SQUEEZE))),      # 접시 테두리 (테두리엔 충돌 모양 없음, 보이는 테두리를 끼운다)
    'cup': (0.70, cmd_for_gap(0.054 - SQUEEZE)),        # 엎은 컵 몸통 (지름 약 5.5 cm)
    'spoon': (0.55, cmd_for_gap(0.012 - SQUEEZE)),      # 숟가락 손잡이 폭 1.2 cm
    # 포장 젓가락 폭 2.2 cm. 벌림: 통 안 옆 젓가락이 닫는 방향으로 2.4 cm 옆(사이 2 mm)이라 0.55(6.5 cm) 로 벌리면 손가락 패드(3.25~3.85 cm)가
    # 옆 젓가락(1.3~3.5 cm)을 쳐서 둘 다 19~24도 기울어 빈손이 됐다 (11/18 (4) 시뮬: 젓가락 집기 23/26 실패). 8.5 cm 로 벌려 패드가 옆 것 바깥(4.25 cm~)으로 지나가게
    'chopsticks': (cmd_for_gap(0.085), cmd_for_gap(0.022 - SQUEEZE)),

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
        dz = STICK_REACH.get(item, 0.0)
        if dz:   # 손끝 점을 수저 축보다 팔 바깥쪽(다가가는 방향)으로 더 넣는다
            j1 = joint1_world(pose)
            u = _unit(c[0] - j1[0], c[1] - j1[1])
            tgt = (c[0] + dz * u[0], c[1] + dz * u[1], I['grip_z'])
    return tgt, fw


# 숟가락 손잡이(두께 4 mm)는 패드(길이 12 mm) 가운데보다 3~5 mm 앞·5~10 mm 위에서 닿아 닫을 때 밀려 나갔다 (11/18 (4) 시뮬 쥐기 기록).
# 손끝 점을 다가가는 방향으로 더 넣어 손잡이가 패드 가운데에 오게 한다. 젓가락(두께 9 mm)은 그대로 잡혔다
STICK_REACH = {'spoon': float(os.environ.get('SCEN_SPOON_REACH', '0.006'))}


def _vq5(pose, p_world, zw, rad_angle):
    """수직 손(pitch 90도)에서 손가락 닫는 방향이 월드 각 rad_angle (접시 반지름 방향) 이 되는 q5 와 그 IK.
    omx_ik.ik: yaw 0 = 손가락이 LIMO y 로 닫힘 → 닫는 방향 = yaw + 90도. 같은 방향(180도 반대도 같음) 중 한계 안인 쪽."""
    b = to_base(p_world, pose)
    last = None
    for flip in (0.0, math.pi):
        yaw = rad_angle - math.radians(pose[2]) - math.pi / 2 + flip
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        try:
            return omx_ik.ik(b[0], b[1], zw - LIMO_Z, yaw=yaw, pitch=math.pi / 2)
        except ValueError as e:
            last = e
    raise ValueError(last)


def plan_pick_plate_vertical(k, pose):
    """접시 수직 집기 계획 (SCEN_PLATE_VERTICAL=1). 테두리 위 점 = 접시 중심에서 joint1 쪽 (닿지 않으면 ±30·60도 돌린 점)."""
    obj = ITEMS['plate'][k]
    c = obj['xy']
    j1 = joint1_world(pose)
    a0 = math.atan2(j1[1] - c[1], j1[0] - c[0])
    zg = TOP + 0.0005 + PLATE_PINCH_Z
    last = None
    for da in (0, 30, -30, 60, -60):
        a = a0 + math.radians(da)
        tgt = (c[0] + PLATE_WALL_R * math.cos(a), c[1] + PLATE_WALL_R * math.sin(a), zg)
        try:
            qg = _vq5(pose, tgt, zg, a)
            q5 = qg[4]
            q_hi = _ik(pose, tgt, zg + 0.08, math.pi / 2, q5)
            q_pre = _ik(pose, tgt, zg + 0.04, math.pi / 2, q5)
            approach = _line(pose, tgt, zg + 0.04, tgt, zg, math.pi / 2, q5, step=0.01)
            up = _line(pose, tgt, zg, tgt, zg + 0.06, math.pi / 2, q5, step=0.02)
            side = 1 if to_base(tgt, pose)[1] > 0 else -1
            carry = _carry_q(pose, side, 0.33, math.pi / 2, q5)
            break
        except ValueError as e:
            last = e
    else:
        raise ValueError('plate %d vertical: %s' % (k + 1, last))
    o, cl = GRIP['plate']
    steps = [('grip', o, 0.4), ('arm', 3.0, [q_hi]), ('arm', 1.2, [q_pre]), ('arm', 1.6, approach), ('grip', cl, 1.0),
             ('attach',), ('arm', 1.8, up), ('arm', 2.5, [carry])]
    a1 = math.atan2(tgt[1] - j1[1], tgt[0] - j1[0])
    off = _rot((c[0] - tgt[0], c[1] - tgt[1]), -a1)
    return {'steps': steps, 'carry': carry, 'pitch': math.pi / 2, 'q5': q5, 'tool': tgt, 'zg': zg, 'demo_fk': tgt,
            'shift': 0.0, 'off': off, 'dz': zg - TOP, 'rim_angle_deg': da}


PLATE_A_IN = float(os.environ.get('SCEN_PLATE_A_IN', '0.002'))   # A: 패드 가운데를 입술 끝에서 얼마나 안쪽에 (m)
PLATE_A_DZ = float(os.environ.get('SCEN_PLATE_A_DZ', '0.0'))     # A: 입술 높이에서 위아래로 (m)
PAD_MID = (0.0887, -0.0034)               # 두 손가락 패드 가운데 (link5 좌표, 시뮬에서 잼). 손끝 기준점(0.09193, -0.0016)과 3.2·1.8 mm 다름


def _pad_target(pose, m_world, zm, pitch, q5):
    """패드 가운데를 (m_world, zm) 에 두는 손끝 기준점 (월드) 과 IK."""
    import numpy as _np
    sys.path.insert(0, os.path.join(HERE, 'real_look'))
    import cam_model as _M
    yaw = math.radians(pose[2])
    tgt = (m_world[0], m_world[1], zm)
    for _ in range(4):
        q = _ik(pose, tgt, tgt[2], pitch, q5)
        R5 = _M.link5(q)[:3, :3]
        d = R5 @ _np.array([omx_ik.TOOL - 0.0287 - PAD_MID[0], omx_ik.TOOL_Y - PAD_MID[1], 0.0])
        dw = (math.cos(yaw) * d[0] - math.sin(yaw) * d[1], math.sin(yaw) * d[0] + math.cos(yaw) * d[1], d[2])
        tgt = (m_world[0] + dw[0], m_world[1] + dw[1], zm + dw[2])
    return tgt, _ik(pose, tgt, tgt[2], pitch, q5)


def _q5_radial(pose, tgt, zw, pitch, rad_angle):
    """손가락 닫는 방향(link5 y)이 접시 접선에 수직(= 반지름-수직 면 안)이 되는 q5. 시범 q5(약 -1.4) 쪽 해를 고름."""
    import numpy as _np
    sys.path.insert(0, os.path.join(HERE, 'real_look'))
    import cam_model as _M
    b = to_base(tgt, pose)
    ta = rad_angle - math.radians(pose[2]) + math.pi / 2          # 접선 방향 (몸체 좌표)
    tv = _np.array([math.cos(ta), math.sin(ta), 0.0])
    best = None
    for q5 in _np.linspace(-math.pi, math.pi, 73):
        try:
            q = omx_ik.ik_q5(b[0], b[1], zw - LIMO_Z, q5, pitch)
        except ValueError:
            continue
        cst = abs(float(_M.link5(q)[:3, 1] @ tv)) + 0.05 * abs(q5 + 1.4)
        if best is None or cst < best[0]:
            best = (cst, q5)
    if best is None:
        raise ValueError('plate A: no q5')
    return best[1]


def plan_pick_plate_flat(k, pose):
    """실물형 일회용 접시 (SCEN_PLATE_FLAT=1). 쥘 점 = 접시 중심에서 joint1 쪽 가장자리 (닿지 않으면 ±30·60도 돌린 점).
    A: 손 수직(pitch 90도), 손가락 닫는 방향 = 반지름. 손끝 = 가장자리 가운데(r 6.6 cm), 가장자리 높이. 안쪽 손가락은 비스듬한 테두리 위, 바깥 손가락은 접시 밖으로 내려가 가장자리를 꽉 집는다.
    B: 손을 바깥에서 반지름 방향으로 눕혀(20도 숙임) 들어가고 손목을 90도 돌려 손가락이 위아래로 닫힘. 손끝 = 가장자리 끝에서 6 mm 안."""
    obj = ITEMS['plate'][k]
    c = obj['xy']
    j1 = joint1_world(pose)
    a0 = math.atan2(j1[1] - c[1], j1[0] - c[0])
    zl = TOP + 0.0005 + PLATE_LIP_Z + PLATE_SHEET_T / 2          # 가장자리 판 가운데 높이 (월드)
    last = None
    for da in (0, 30, -30, 60, -60):
        a = a0 + math.radians(da)
        try:
            if PLATE_GRASP == 'A0':      # 손 수직, 반지름 방향으로 꽉 (비교용: 안쪽 손가락이 비스듬한 테두리를 미끄러져 안 들림)
                r = (PLATE_SLOPE_R + PLATE_R) / 2 + 0.001
                tgt = (c[0] + r * math.cos(a), c[1] + r * math.sin(a), zl)
                qg = _vq5(pose, tgt, zl, a)
                q5, pitch = qg[4], math.pi / 2
                q_hi = _ik(pose, tgt, zl + 0.08, pitch, q5)
                q_pre = _ik(pose, tgt, zl + 0.04, pitch, q5)
                approach = _line(pose, tgt, zl + 0.04, tgt, zl, pitch, q5, step=0.01)
            elif PLATE_GRASP == 'A':     # 시범처럼: 손을 시범 기울기(약 65도)로 숙이고, 손가락이 반지름-수직 면에서 닫힘 (안쪽 위 / 바깥 아래로 가장자리를 꽉)
                pitch = pitch_of(DEMO['plate'][k]['grasp'])
                r = PLATE_R - PLATE_A_IN
                m = (c[0] + r * math.cos(a), c[1] + r * math.sin(a))
                q5 = _q5_radial(pose, (m[0], m[1], zl), zl, pitch, a)
                tgt, qg = _pad_target(pose, m, zl + PLATE_A_DZ, pitch, q5)
                q_hi = _ik(pose, tgt, tgt[2] + 0.08, pitch, q5)
                q_pre = _ik(pose, tgt, tgt[2] + 0.04, pitch, q5)
                approach = _line(pose, tgt, tgt[2] + 0.04, tgt, tgt[2], pitch, q5, step=0.01)
            else:
                pitch = math.radians(20)
                r = PLATE_R - 0.004
                m = (c[0] + r * math.cos(a), c[1] + r * math.sin(a))
                q5 = None
                for q5c in (math.pi / 2, -math.pi / 2):     # 손가락이 위아래로 닫히는 손목 돌림 (한계 안인 쪽)
                    try:
                        tgt, qg = _pad_target(pose, m, zl, pitch, q5c)
                        q5 = q5c
                        break
                    except ValueError as e:
                        last = e
                if q5 is None:
                    raise ValueError(last)
                out = (tgt[0] + 0.05 * math.cos(a), tgt[1] + 0.05 * math.sin(a))     # 5 cm 바깥에서 같은 높이로 들어감
                q_hi = _ik(pose, out, tgt[2] + 0.05, pitch, q5)
                q_pre = _ik(pose, out, tgt[2], pitch, q5)
                approach = _line(pose, out, tgt[2], tgt, tgt[2], pitch, q5, step=0.01)
            up = _line(pose, tgt, tgt[2], tgt, tgt[2] + 0.06, pitch, q5, step=0.02)
            side = 1 if to_base(tgt, pose)[1] > 0 else -1
            carry = _carry_q(pose, side, 0.33, pitch, q5)
            break
        except ValueError as e:
            last = e
    else:
        raise ValueError('plate %d flat %s: %s' % (k + 1, PLATE_GRASP, last))
    o, cl = GRIP['plate']
    steps = [('grip', o, 0.4), ('arm', 3.0, [q_hi]), ('arm', 1.2, [q_pre]), ('arm', 1.6, approach), ('grip', cl, 1.0),
             ('attach',), ('arm', 1.8, up), ('arm', 2.5, [carry])]
    a1 = math.atan2(tgt[1] - j1[1], tgt[0] - j1[0])
    off = _rot((c[0] - tgt[0], c[1] - tgt[1]), -a1)
    return {'steps': steps, 'carry': carry, 'pitch': pitch, 'q5': q5, 'tool': tgt, 'zg': zl, 'demo_fk': tgt,
            'shift': 0.0, 'off': off, 'dz': zl - TOP, 'rim_angle_deg': da}


def plan_pick(item, k, pose):
    """식기함 자리에서 물건 k 를 집는 계획. steps = [('arm', T, [q..]) | ('grip', g, T) | ('attach',) ...]."""
    if item == 'plate' and PLATE_FLAT:
        return plan_pick_plate_flat(k, pose)
    if item == 'plate' and PLATE_VERTICAL:
        return plan_pick_plate_vertical(k, pose)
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
        # 컵: 옆 컵(윗면 0.252 m) 위를 지나 carry 로 돌므로 든 컵 아래 끝이 그보다 높게 12 cm 든다. 5 cm 만 들면 돌면서
        # 옆 컵에 걸려 손에서 빠졌다 (11/19 시험: 식기함을 떠나 2 s 만에 '빠짐'). 닿게 손 기울기를 조금(최대 10도) 바꿈
        lift_z = tgt[2] + (0.06 if item == 'plate' else 0.12)
        up = None
        for dz in ((lift_z - tgt[2], 0.04, 0.03) if item == 'plate' else (0.12, 0.10, 0.08, 0.05)):
            for pd_ in ((0,) if item == 'plate' else (0, -5, 5, -10)):
                try:
                    up = _line(pose, tgt, tgt[2], tgt, tgt[2] + dz, pg + math.radians(pd_), q5g)
                    break
                except ValueError:
                    continue
            if up is not None:
                break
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
        carry = None
        for pd_ in (0, -5, 5, -10, 10):      # 몸 가까이(0.14 m) 들고 다닌다: 옆 통(joint1 에서 0.19 m)을 지나지 않게
            try:
                carry = _ik(pose, to_world((omx_ik.J1[0], side * 0.14), pose), zl - 0.02, p_cur + math.radians(pd_), q5g)
                break
            except ValueError:
                continue
        if carry is None:
            carry = _carry_q(pose, side, zl, p_cur, q5g, r=0.20)
        # 든 높이에서 joint1 쪽으로 곧게 물러난 뒤 옆으로 돈다. 바로 carry 로 가면 joint1 이 돌며 든 수저 아래 끝(통 테두리 + 2 cm)이
        # 옆 통의 젓가락(테두리 위 12.5 cm)·같은 통의 남은 것을 쓸고 지나가 넘어뜨렸다 (11/18 (4) 시뮬: 숟가락 운반 뒤 젓가락 9~13도)
        j1_ = joint1_world(pose)
        bdir = math.atan2(tgt[1] - j1_[1], tgt[0] - j1_[0])
        back = None
        for r_ret in (0.13, 0.12, 0.15):
            for dz_ in (0.0, -0.015, -0.03):
                for pd_ in (0, 3, -3, 6, -6):
                    try:
                        back = _ik(pose, (j1_[0] + r_ret * math.cos(bdir), j1_[1] + r_ret * math.sin(bdir)), zl + dz_,
                                   p_cur + math.radians(pd_), q5g)
                        break
                    except ValueError:
                        continue
                if back is not None:
                    break
            if back is not None:
                break
        if back is not None:
            up = up + [back]
    steps = [('grip', o, 0.4), ('arm', 3.0, [q_hi]), ('arm', 1.2, [q_pre]), ('arm', 1.6, approach), ('grip', c, 1.0),
             ('attach',), ('arm', 1.8, up), ('arm', 2.5, [carry])]
    if item in ('spoon', 'chopsticks'):
        # 접은 자세에서 q_hi 로 한 번에 가면 joint1 이 돌면서 손이 수저 윗끝(0.375 m) 높이를 옆으로 쓸고 지나가 젓가락이 20도 넘어졌다
        # (11/18 (4) 시뮬). 접은 채 joint1 만 먼저 돌리고, 그 다음 팔을 펴서 수저 쪽으로 곧게 나간다
        q_turn = list(FOLD)
        q_turn[0] = q_hi[0]
        steps = [steps[0], ('arm', 1.5, [q_turn])] + steps[1:]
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


def seat_pose(item, k, t, seat, yaw=SEAT_YAW):
    """자리 앞 서는 자세: 식탁 긴 변 옆에 나란히(yaw 0 = 벽 쪽 +x 를 봄, 180 = 반대), joint1 이 놓을 손끝 점과 옆으로 일직선 (팔 ±90도).
    두 방향 다 놓기 계획이 되면 주행 계획이 시간이 덜 드는 쪽을 고른다."""
    tool = place_tool_xy(item, k, t, seat)
    c = math.cos(math.radians(yaw))
    return (tool[0] - c * omx_ik.J1[0], seat_lane_y(t, seat), float(yaw))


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


# ---------------------------------------------------------------- 주행 계획 (11/18 팀장: 시간 최우선)
# 한 구간 = [곧게 빠지기] + 베지어 곡선 1개 (또는 앞뒤를 한 번 바꾸는 점을 낀 곡선 2개) + [자리 앞 30 cm 곧게 들어가기].
#   - 넓은 곳은 1.0 m/s 직진·2.0 rad/s 회전 (실물 LIMO 최대 1 m/s: AgileX LIMO 사양서), 가감속 1.0 m/s^2
#   - 식기함·식탁에서 30 cm 안(LIMO 바닥 사각형 기준)은 0.3 m/s, 마지막 곧게 들어가기는 0.25 m/s
#   - 곡선으로 이어 가서 제자리 돌기를 없앤다. 후보 경로를 여러 개 만들어 충돌 없는 것 중 예상 시간이 가장 짧은 것.
# 예전 route() 는 항상 서쪽 줄(x = -1.41)을 거쳤다 -> 출발점(-0.40)에서 식기함(+0.30)으로 가는 첫 이동이
# 1 m 후진으로 시작했다 (11/18 "처음 시작할 때 후진" 원인). 지금은 앞이 비면 곧장 앞으로 간다.
V_FAST, W_MAX, A_MAX = 1.0, 2.0, 1.0     # 11/18 리드 "아주 빠르게": 실물 LIMO 최대 1 m/s (전: 0.5 m/s·1.0 rad/s·0.5 m/s^2)
A_LAT = 0.8                # 곡선 옆 가속도 한계 (m/s^2, 4륜 미끄럼 줄이기)
W_PLAN = 1.3               # 곡선 속도 계획에 쓰는 회전 속도 (명령 한계 1.0 과의 차이는 따라가며 고치는 데 남겨 둠. 시뮬 4륜 미끄럼: 1.0 명령 -> 0.85)
V_SLOW, V_DOCK = 0.30, 0.25               # 같은 요청 (전: 0.15·0.12)
SLOW_DIST = 0.30
DOCK_LEN = 0.30
APPROACH_CLEAR = 0.10     # 곧게 들어가기 시작점의 LIMO 바닥 사각형 ↔ 식탁·식기함 최소 거리
CUSP_T = 0.6               # 앞뒤 바꿀 때 멈췄다 가는 데 더 드는 시간 (추정)
PATH_MARGIN = 0.012        # 곧은 조각(빠지기·들어가기) 확인 때 LIMO 바닥 사각형 여유 (서는 자리 틈이 3 cm 라 그보다 작게)
CURVE_MARGIN = 0.045       # 곡선 조각 여유 (따라가며 안쪽으로 몇 cm 파고들 수 있음). 굽은 정도(곡률 2.5 /m 이상이면 전부)에 비례
ROOM = (-2.7, 0.95, -3.6, 1.0)   # 바닥 안 (x0, x1, y0, y1). 몸 모서리가 이 안에 있어야 한다
NOWALLS = os.environ.get('SCEN_NOWALLS') == '1'
if NOWALLS:   # 11/19 벽 없는 강의실: 가구 무작위 구역(4 x 5 m) + 1 m 를 다닐 수 있는 바닥으로, 벽 장애물 없음
    ROOM = (-3.85, 2.15, -4.8, 2.2)
# 장애물 사각형 (x0, x1, y0, y1): 식기함 판, 식탁, 벽
OBSTACLES = {'holder': (HOLDER_X[0], HOLDER_X[1], HOLDER_Y[0], HOLDER_Y[1])}
if not NOWALLS:
    OBSTACLES['wall'] = (WALL_X, WALL_X + 0.5, -9.0, 9.0)
for _t in TABLES:
    OBSTACLES['table%d' % _t] = table_rect(_t)
SLOW_OBS = [k for k in OBSTACLES if k != 'wall']


def _fp_pts(pose, margin=0.0):
    hl, hw = R['front'] + margin, R['half_width'] + margin
    out = []
    for a in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for b in (-1.0, -0.5, 0.0, 0.5, 1.0):
            if abs(a) == 1.0 or abs(b) == 1.0:
                out.append(to_world((a * hl, b * hw), pose))
    return out


def blocked(pose, margin=PATH_MARGIN):
    """장애물 이름 또는 'room' (바닥 밖), 아니면 None."""
    pts = _fp_pts(pose, margin)
    for name, (x0, x1, y0, y1) in OBSTACLES.items():
        for p in pts:
            if x0 < p[0] < x1 and y0 < p[1] < y1:
                return name
    for p in pts:
        if not (ROOM[0] < p[0] < ROOM[1] and ROOM[2] < p[1] < ROOM[3]):
            return 'room'
    return None


def clearance(pose):
    """LIMO 바닥 사각형 → 식기함·식탁 가장 가까운 거리 (m)."""
    best = 9.0
    for p in _fp_pts(pose):
        for k in SLOW_OBS:
            x0, x1, y0, y1 = OBSTACLES[k]
            best = min(best, math.hypot(max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1)))
    return best


def _hd(yaw_deg, d):
    a = math.radians(yaw_deg)
    return (d * math.cos(a), d * math.sin(a))


def _seg_straight(pose, length, d, kind):
    t = _hd(pose[2], d)
    n = max(2, int(math.ceil(length / 0.01)) + 1)
    return {'dir': d, 'kind': [kind] * n,
            'pts': [(pose[0] + t[0] * length * i / (n - 1), pose[1] + t[1] * length * i / (n - 1), pose[2]) for i in range(n)]}


def _seg_bezier(p0, p1, d, k0, k1):
    """p0 → p1 (자세 x, y, yaw도). d = +1 앞으로 / -1 뒤로. 로봇 yaw 는 진행 방향(뒤로 갈 땐 반대)."""
    t0, t1 = _hd(p0[2], d), _hd(p1[2], d)
    P = [(p0[0], p0[1]), (p0[0] + k0 * t0[0], p0[1] + k0 * t0[1]), (p1[0] - k1 * t1[0], p1[1] - k1 * t1[1]), (p1[0], p1[1])]
    est = math.dist(P[0], P[1]) + math.dist(P[1], P[2]) + math.dist(P[2], P[3])
    n = max(3, int(math.ceil(est / 0.01)) + 1)
    pts = []
    for i in range(n):
        u = i / (n - 1)
        a, b, c, e = (1 - u) ** 3, 3 * u * (1 - u) ** 2, 3 * u * u * (1 - u), u ** 3
        x = a * P[0][0] + b * P[1][0] + c * P[2][0] + e * P[3][0]
        y = a * P[0][1] + b * P[1][1] + c * P[2][1] + e * P[3][1]
        dx = 3 * ((1 - u) ** 2 * (P[1][0] - P[0][0]) + 2 * u * (1 - u) * (P[2][0] - P[1][0]) + u * u * (P[3][0] - P[2][0]))
        dy = 3 * ((1 - u) ** 2 * (P[1][1] - P[0][1]) + 2 * u * (1 - u) * (P[2][1] - P[1][1]) + u * u * (P[3][1] - P[2][1]))
        if math.hypot(dx, dy) < 1e-9:
            yaw = p0[2] if u < 0.5 else p1[2]
        else:
            yaw = math.degrees(math.atan2(dy, dx) + (0.0 if d > 0 else math.pi))
        pts.append((x, y, yaw))
    pts[0], pts[-1] = tuple(p0), tuple(p1)
    return {'dir': d, 'kind': ['drive'] * n, 'pts': pts}


def _merge(segs):
    """같은 방향으로 이어지는 조각을 하나로 (멈추지 않고 이어 달림)."""
    out = []
    for s in segs:
        if s is None or len(s['pts']) < 2:
            continue
        if s['dir'] == 0:          # 제자리 돌기 조각은 따로
            out.append(s)
            continue
        if out and out[-1]['dir'] == s['dir']:
            out[-1]['pts'] += s['pts'][1:]
            out[-1]['kind'] += s['kind'][1:]
        else:
            out.append({'dir': s['dir'], 'pts': list(s['pts']), 'kind': list(s['kind'])})
    return out


def profile(seg):
    """조각의 누적 거리 s, 속도 한계 vlim, 가감속을 넣은 속도 v (시작·끝 0), 예상 시간."""
    pts = seg['pts']
    n = len(pts)
    S = [0.0]
    for i in range(1, n):
        S.append(S[-1] + math.dist(pts[i][:2], pts[i - 1][:2]))
    vl = []
    for i in range(n):
        j0, j1 = max(0, i - 2), min(n - 1, i + 2)
        ds = S[j1] - S[j0]
        dyaw = abs(math.radians(wrap_deg(pts[j1][2] - pts[j0][2])))
        kap = dyaw / ds if ds > 1e-6 else 0.0
        v = min(V_FAST, W_PLAN / max(kap, 1e-6), math.sqrt(A_LAT / max(kap, 1e-6)))   # 회전 속도·옆 가속도 한계
        if seg['kind'][i] == 'dock':
            v = min(v, V_DOCK)
        elif clearance(pts[i]) < SLOW_DIST:
            v = min(v, V_SLOW)
        vl.append(v)
    v = list(vl)
    v[0] = v[-1] = 0.0
    for i in range(1, n):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * A_MAX * (S[i] - S[i - 1])))
    for i in range(n - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * A_MAX * (S[i + 1] - S[i])))
    t = 0.0
    for i in range(1, n):
        t += (S[i] - S[i - 1]) / max((v[i] + v[i - 1]) / 2, 0.02)
    seg['S'], seg['vlim'], seg['v'], seg['time'] = S, vl, v, t
    return seg


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def _seg_free(seg, margin=PATH_MARGIN, step=2, curve=False):
    """curve=True: 굽은 곳일수록 여유를 크게 (따라가는 오차가 굽은 곳에서 생김). 곧은 곳은 PATH_MARGIN."""
    pts = seg['pts']
    n = len(pts)
    for i in list(range(0, n, step)) + [n - 1]:
        m = margin
        if curve:
            j0, j1 = max(0, i - 4), min(n - 1, i + 4)
            ds = max(1e-6, math.dist(pts[j0][:2], pts[j1][:2]))
            kap = abs(math.radians(wrap_deg(pts[j1][2] - pts[j0][2]))) / ds
            m = margin + (CURVE_MARGIN - margin) * min(1.0, kap / 2.5)
        if blocked(pts[i], m):
            return False
    return True


# 실물형 모드(SCEN_REAL=1): 라이다 위치 추정으로 달리므로 느린 버전 값 (0.5 m/s, 1.0 rad/s, 가감속 0.5: 실물 가감속 한계는 확인 필요)
if os.environ.get('SCEN_REAL') == '1':
    V_FAST, W_MAX, A_MAX, V_SLOW, V_DOCK, W_PLAN, A_LAT = 0.5, 1.0, 0.5, 0.15, 0.12, 0.6, 0.5
# 빠른 실물형 (SCEN_FAST=1, 11/18 리드 "2분 안"): 넓은 곳 1 m/s(실물 최대). 1 m/s 곡선에서 경로를 벗어나던 문제 때문에 곡선 옆 가속·회전 계획 값은 낮게 둔다 (곡선이 완만해짐).
FAST = os.environ.get('SCEN_FAST') == '1'
if FAST:
    V_FAST, W_MAX, A_MAX, V_SLOW, V_DOCK, W_PLAN, A_LAT = float(os.environ.get('SCEN_FAST_V', '0.8')), 1.2, 0.8, 0.25, 0.2, 0.7, 0.35
    CURVE_MARGIN = 0.07     # 빠르면 곡선에서 5~8 cm 벗어나 식탁 앞 '충돌 위험' 정지가 났다 -> 곡선을 식탁에서 더 띄운다
REV_FREE, REV_PENALTY = 0.30, 2.0   # 후진은 30 cm 까지는 그대로, 넘는 부분은 시간 x2 로 쳐서 전진 경로가 고르게 (라이다·깊이 카메라가 앞을 봄)
W_ROT = W_MAX                       # 넓은 곳 제자리 돌기 (rad/s)


def rot_time(y0, y1):
    a = abs(math.radians(wrap_deg(y1 - y0)))
    return a / W_ROT + 0.5          # 가감속 몫


def sweep_free(p, yaw, margin=0.02):
    """p 자리에서 yaw 까지 제자리로 돌 때 몸이 장애물에 안 닿는지 (5도 간격)."""
    dy = wrap_deg(yaw - p[2])
    n = max(1, int(abs(dy) / 5))
    return all(not blocked((p[0], p[1], p[2] + dy * i / n), margin) for i in range(n + 1))


def _join_rot_lead(rot0, lead):
    """제자리 조금 돌기 + 곧게 빠지기를 한 조각처럼 넘긴다 (consider 가 목록을 펼침)."""
    return [rot0] + ([lead] if lead is not None else [])


def plan_leg(start, goals, leads=(0.0, 0.15, 0.3, 0.45, 0.6), cusp=True):
    """start → goals 중 하나 (자세 x, y, yaw도). 반환 {'segs': [...], 'time': s, 'goal': 자세, 'dock_s': 마지막 조각에서 곧게 들어가기 시작 거리}.
    후보: 빠지기(앞/뒤, 길이 leads) x 들어가기(앞/뒤) x 곡선 손잡이 길이, 앞뒤가 다르면 바꾸는 점(격자) 하나."""
    start = tuple(start)
    best = None
    cands = []
    for g in goals:
        g = tuple(g)
        for s1 in (1, -1):
            # 곧게 들어가기 시작점: 서는 자리 30 cm 앞, 그 점이 아직 식탁·식기함 옆이면 옆을 벗어날 때까지 더 앞에서 (최대 1 m).
            # 곡선은 장애물 옆이 아닌 곳에서 끝나고, 장애물 옆은 곧게만 지나간다 (11/18 식탁 모서리에 걸려 멈춘 것 고침)
            ln = DOCK_LEN
            while ln < 1.0 and clearance((g[0] - _hd(g[2], s1 * ln)[0], g[1] - _hd(g[2], s1 * ln)[1], g[2])) < APPROACH_CLEAR:
                ln += 0.05
            h = _hd(g[2], s1 * ln)
            pre = (g[0] - h[0], g[1] - h[1], g[2])
            dock = _seg_straight(pre, ln, s1, 'dock')
            nd = int(round((ln - DOCK_LEN) / 0.01))
            dock['kind'] = ['appr'] * nd + ['dock'] * (len(dock['pts']) - nd)
            if blocked(pre) or not _seg_free(dock, step=3):
                continue
            for s0 in (1, -1):
                # 곧게 빠지기도 들어가기와 같은 규칙: 출발점이 식탁·식기함 옆이면 옆을 벗어날 때까지 곧게 (최대 1.6 m).
                # 붙인 식탁(130 cm) 긴 변 옆 자리에서는 0.6 m 빠지기로는 옆을 못 벗어나 제자리 돌면 닿아 '경로 없음' 이었다 (11/19 시험 P1·P2)
                # 자리에서는 몸이 가구 옆면과 1~2도 어긋나 있어 긴 빠지기가 옆면에 닿는다 -> 제자리에서 조금(±4도 안) 돌려 나란히 한 뒤 빠지는 것도 후보
                for dy0 in (0.0, 1.0, -1.0, 2.0, -2.0, 4.0, -4.0):
                    st0 = (start[0], start[1], start[2] + dy0)
                    rot0 = None
                    if dy0:
                        if not sweep_free(start, st0[2]):
                            continue
                        rot0 = {'dir': 0, 'from': start[2], 'to': float(st0[2]), 'pts': [start, st0], 'kind': ['rot', 'rot']}
                    ln0 = 0.15
                    while ln0 < 1.6 and clearance((st0[0] + _hd(st0[2], s0 * ln0)[0], st0[1] + _hd(st0[2], s0 * ln0)[1], st0[2])) < APPROACH_CLEAR:
                        ln0 += 0.05
                    n_ok = 0
                    for a in sorted(set(leads) | ({round(ln0, 2)} if ln0 > max(leads) else set())):
                        if a > 0:
                            lead = _seg_straight(st0, a, s0, 'lead')
                            if not _seg_free(lead, margin=0.004, step=3):   # 출발점이 장애물에 1 cm 안으로 붙어 있어도 빠질 수 있게
                                continue
                            L0 = lead['pts'][-1]
                        else:
                            if dy0:
                                continue
                            lead, L0 = None, start
                        if rot0 is not None:
                            lead = _join_rot_lead(rot0, lead)
                        cands.append((g, s0, s1, a, lead, L0, pre, dock))
                        n_ok += 1
                    if n_ok and not dy0 and ln0 <= max(leads):
                        break           # 돌지 않고도 옆을 벗어나는 빠지기가 있으면 충분

    def consider(segs, g):
        nonlocal best
        flat = []
        for x_ in segs:
            if isinstance(x_, list):
                flat += x_
            else:
                flat.append(x_)
        m = _merge(flat)
        T = CUSP_T * (len(m) - 1)
        cost = 0.0
        for s_ in m:
            if s_['dir'] == 0:
                s_['time'] = rot_time(s_['from'], s_['to'])
            else:
                profile(s_)
                if s_['dir'] < 0 and s_['S'][-1] > REV_FREE:   # 후진 벌점: 30 cm 넘는 부분의 시간을 두 배로 친다
                    cost += (REV_PENALTY - 1.0) * s_['time'] * (s_['S'][-1] - REV_FREE) / s_['S'][-1]
            T += s_['time']
        cost += T
        if best is None or cost < best['cost']:
            last = m[-1]
            best = {'segs': m, 'time': T, 'cost': cost, 'goal': g, 'dock_s': last['S'][-1] - DOCK_LEN}

    # 1) 앞뒤를 바꾸지 않는 곡선
    for g, s0, s1, a, lead, L0, pre, dock in cands:
        if s0 != s1:
            continue
        d = math.dist(L0[:2], pre[:2])
        if d < 0.01 and abs(wrap_deg(L0[2] - pre[2])) < 1:
            consider([lead, dock], g)
            continue
        for k in (0.3, 0.45, 0.6):
            if best and (d / V_FAST + DOCK_LEN / V_DOCK) > best['cost']:
                break
            bz = _seg_bezier(L0, pre, s0, k * d, k * d)
            if _seg_free(bz, curve=True):
                consider([lead, bz, dock], g)
    # 1b) 곧게 빠진 뒤(식기함·식탁에서는 후진 허용) 넓은 곳에서 제자리 돌기 -> 앞으로 곡선 -> 앞으로 들어가기 (11/18 리드: 긴 이동은 전진)
    for g, s0, s1, a, lead, L0, pre, dock in cands:
        if s1 != 1:
            continue
        for yaw in range(-180, 180, 15):
            R = (L0[0], L0[1], float(yaw))
            if abs(wrap_deg(yaw - L0[2])) < 10 or not sweep_free(L0, yaw):
                continue
            d = math.dist(R[:2], pre[:2])
            lb = rot_time(L0[2], yaw) + d / V_FAST + DOCK_LEN / V_DOCK + (a / V_SLOW if a else 0.0)
            if best and lb > best['cost']:
                continue
            rot = {'dir': 0, 'from': L0[2], 'to': float(yaw), 'pts': [L0, R], 'kind': ['rot', 'rot']}
            for k in (0.3, 0.45):
                bz = _seg_bezier(R, pre, 1, k * d, k * d)
                if _seg_free(bz, curve=True):
                    consider([lead, rot, bz, dock], g)
                    break
    if not cusp:
        return best
    # 2) 앞뒤를 한 번 바꾸는 곡선 (바꾸는 점 M: 격자). 아래쪽 시간 추정이 지금 최선보다 작은 것만 계산
    mids = []
    # 바꾸는 점 격자: 주행 바닥 범위(ROOM) 전체 (예전엔 옛 방 크기 x -2.4~0.6, y -3.4~0.8 로 고정이라
    # 벽 없는 시연장 지도(식기함 기준)에서 그 밖 가구 둘레는 후보가 없었다)
    gs = 0.3 if NOWALLS else 0.2       # 벽 없는 바닥은 넓어(6 x 7 m) 0.2 m 격자면 계획이 20 s 걸림 -> 0.3 m
    for ix in range(int(math.ceil((ROOM[0] + 0.2) / gs)), int(math.floor((ROOM[1] - 0.2) / gs)) + 1):
        for iy in range(int(math.ceil((ROOM[2] + 0.2) / gs)), int(math.floor((ROOM[3] - 0.2) / gs)) + 1):
            x, y = gs * ix, gs * iy
            for yaw in range(-180, 180, 45):
                if not blocked((x, y, yaw), 0.03):
                    mids.append((x, y, float(yaw)))
    tries = []
    for c in cands:
        g, s0, s1, a, lead, L0, pre, dock = c
        if s0 == s1:
            continue
        for M in mids:
            lb = (math.dist(L0[:2], M[:2]) + math.dist(M[:2], pre[:2])) / V_FAST + DOCK_LEN / V_DOCK + CUSP_T + a / V_SLOW
            tries.append((lb, c, M))
    tries.sort(key=lambda r: r[0])
    for lb, c, M in tries[:4000]:
        if best and lb > best['cost']:
            break
        g, s0, s1, a, lead, L0, pre, dock = c
        d1, d2 = math.dist(L0[:2], M[:2]), math.dist(M[:2], pre[:2])
        b1 = _seg_bezier(L0, M, s0, 0.45 * d1, 0.45 * d1)
        if not _seg_free(b1, curve=True):
            continue
        b2 = _seg_bezier(M, pre, s1, 0.45 * d2, 0.45 * d2)
        if _seg_free(b2, curve=True):
            consider([lead, b1, b2, dock], g)
    return best


def seat_goals(item, k, t, seat):
    """자리 옆 서는 자세 후보 (yaw 0, 180) 중 놓기 계획이 되는 것."""
    out = []
    pk = pick_ref(item, k)
    for yaw in (0.0, 180.0):
        p = seat_pose(item, k, t, seat, yaw)
        try:
            plan_place(item, k, t, seat, p, pk)
            out.append(p)
        except ValueError:
            pass
    return out


# 충돌 확인용 (실행기에서 매 스텝): 가는 쪽으로 앞당긴 자세의 바닥 사각형이 장애물과 겹치는지
def footprint_hit(pose, margin=0.01):
    return blocked(pose, margin)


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


# ---------------------------------------------------------------- 손목 카메라 브래킷 충돌 (11/18)
# 늘어난 브래킷(environment.yaml robot.camera_bracket_extension, scripts/arm_geom.py)이 집기·놓기 동안 식기함·물건·식탁에 닿는지.
# 팔 경로 = 앞 자세 → 각 자세를 관절 공간 직선으로 (시뮬 팔 컨트롤러의 위치 보간), 구간마다 BRACKET_SAMPLES 점.
# 물건 모양은 월드(gen_scenario_world.py)를 감싸는 원기둥·상자. 이미 옮긴 물건도 그대로 둔다 (보수적).
BRACKET_MARGIN = 0.01
BRACKET_SAMPLES = 6


def obstacles(t=None, gone=()):
    """[(이름, ('box', x0, x1, y0, y1, z0, z1) | ('cyl', cx, cy, r, z0, z1))] (월드). t = 놓는 식탁 번호 (None = 식기함 쪽).
    gone = 이미 집어 가서 없는 물건 이름들 (같은 종류의 앞 번호)."""
    if t is not None:
        x0, x1, y0, y1 = table_rect(t)
        return [('식탁 %d' % t, ('box', x0, x1, y0, y1, 0.0, T['top']))]
    out = [('식기함', ('box', HOLDER_X[0], HOLDER_X[1], HOLDER_Y[0], HOLDER_Y[1], 0.0, TOP))]
    for k, o in enumerate(ITEMS['plate']):
        out.append(('plate %d' % (k + 1), ('cyl', o['xy'][0], o['xy'][1], PLATE_R, TOP, TOP + I['plate_h'])))
    for k, o in enumerate(ITEMS['cup']):
        out.append(('cup %d' % (k + 1), ('cyl', o['xy'][0], o['xy'][1], I['cup_rim_d'] / 2, TOP, TOP + I['cup_h'])))
    for name in ('chopsticks', 'spoon'):
        hx, hy = ITEMS[name][0]['holder_xy']
        out.append(('%s 통' % name, ('cyl', hx, hy, I['cup_rim_d'] / 2, TOP, TOP + I['cup_h'])))
        for k, o in enumerate(ITEMS[name]):
            out.append(('%s %d' % (name, k + 1), ('cyl', o['xy'][0], o['xy'][1], 0.012, o['z'], o['z'] + o['len'])))
    return [o for o in out if o[0] not in gone]


def _dist(p, ob):
    """점 ↔ 물건 거리 (m). 안에 들어가 있으면 음수 = -(가장 가까운 면까지 깊이)."""
    if ob[0] == 'box':
        _, x0, x1, y0, y1, z0, z1 = ob
        d = [max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1), max(z0 - p[2], 0.0, p[2] - z1)]
        if any(d):
            return math.sqrt(sum(v * v for v in d))
        return -min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1], p[2] - z0, z1 - p[2])
    _, cx, cy, r, z0, z1 = ob
    rr = math.hypot(p[0] - cx, p[1] - cy)
    dr = max(rr - r, 0.0)
    dz = max(z0 - p[2], 0.0, p[2] - z1)
    if dr or dz:
        return math.hypot(dr, dz)
    return -min(r - rr, p[2] - z0, z1 - p[2])


def bracket_world(q, pose, ext=None):
    return [(n, to_world(b[:2], pose) + (b[2] + LIMO_Z,)) for n, b in arm_geom.bracket_points(q, ext)]


def bracket_check(steps, pose, q0, obs, held=None, ext=None):
    """steps = plan_pick/plan_place 의 steps. held = 손에 든 물건 이름 ('attach' 뒤로는 검사에서 뺌, 'detach' 뒤로는 다시 넣음).
    반환 (가장 가까운 거리 m, 그 물건·점 설명, 닿음 설명 또는 None)."""
    q_prev, best, hit, skip = list(q0), (9.0, ''), None, None
    for st in steps:
        if st[0] == 'attach':
            skip = held
        elif st[0] == 'detach':
            skip = None
        if st[0] != 'arm':
            continue
        for q in st[2]:
            for i in range(1, BRACKET_SAMPLES + 1):
                a = i / float(BRACKET_SAMPLES)
                qq = [x + (y - x) * a for x, y in zip(q_prev, q)]
                for n, p in bracket_world(qq, pose, ext):
                    for on, ob in obs:
                        if on == skip:
                            continue
                        d = _dist(p, ob)
                        if d < best[0]:
                            best = (d, '%s ↔ %s' % (n, on))
                        if d < BRACKET_MARGIN and hit is None:
                            hit = '브래킷 %s 가 %s 에 %.1f cm (여유 %.0f cm 미만), q %s' % (n, on, d * 100, BRACKET_MARGIN * 100, _fmt(qq))
            q_prev = list(q)
    return best[0], best[1], hit


def bracket_verdict(steps, pose, q0, obs, held=None):
    """연장한 브래킷으로 검사하고, 닿으면 연장 0 (원래 모양) 으로도 검사한다. 원래 모양에서도 닿는 것은 연장 때문이 아니므로
    경고만 (지지대 아래쪽은 그리퍼 몸통 자체, 손가락이 감싸는 물건과 가까운 것이 정상). 반환 (거리, 설명, 실패 이유 또는 None, 경고 또는 None)."""
    d, w, hit = bracket_check(steps, pose, q0, obs, held)
    if not hit:
        return d, w, None, None
    d0, w0, hit0 = bracket_check(steps, pose, q0, obs, held, ext=0.0)
    if hit0:
        if d < 0:
            return d, w, None, ('연장 전 모양에서도 닿음 (%.1f cm, %s). 연장하면 %.1f cm 들어감 — 시뮬 충돌 모양이 있으면 막힘 '
                                '(SCEN_BRACKET_COLLIDE=0 으로 끌 수 있음), 실물 카메라도 닿는 자세' % (d0 * 100, w0, -d * 100))
        return d, w, None, '연장 전 모양에서도 %.1f cm (%s) — 연장 때문 아님' % (d0 * 100, w0)
    return d, w, hit + ' (연장 0 이면 %.1f cm)' % (d0 * 100), None


def _fmt(q):
    return '[' + ', '.join('%.3f' % v for v in q) + ']'


def check():
    ok = True
    for item in ORDER_ITEMS:
        for k in range(2):
            st = STATIONS[ITEM_STATION[item]]
            try:
                pk = plan_pick(item, k, st)
                gone = ['%s %d' % (item, j + 1) for j in range(k)]
                bd, bw, bh, bwarn = bracket_verdict(pk['steps'], st, FOLD, obstacles(gone=gone), held='%s %d' % (item, k + 1))
                if bh and item == 'plate' and PLATE_FLAT and bd >= -0.005:   # 일회용 접시: 0.5 cm 안쪽까지는 경고만 (접은 자세에서 오는 경로 기준이라 보수적, 시뮬 시험에서 막히지 않음)
                    bwarn, bh = bh, None
                if bh:
                    raise ValueError(bh)
                print('%-10s %d pick  OK pitch %.0f q5 %.2f  tool (%.3f, %.3f, %.3f)  demo fk (%.3f, %.3f, %.3f) -> moved %.1f cm  bracket %.1f cm (%s)%s' % (
                    item, k + 1, math.degrees(pk['pitch']), pk['q5'], *pk['tool'], *pk['demo_fk'], 100 * pk['shift'], 100 * bd, bw,
                    ('  WARN ' + bwarn) if bwarn else ''))
            except ValueError as e:
                ok = False
                print('%-10s %d pick  FAIL %s' % (item, k + 1, e))
                continue
            for t in TABLES:
                seat = k + 1
                pose = seat_pose(item, k, t, seat)
                try:
                    pl = plan_place(item, k, t, seat, pose, pk)
                    bd, bw, bh, bwarn = bracket_verdict(pl['steps'], pose, pk['carry'], obstacles(t))
                    if bh:
                        raise ValueError(bh)
                    print('%-10s   place table %d seat %d OK  LIMO (%.3f, %.3f, %.0f)  tool (%.3f, %.3f) z %.3f  spot (%.3f, %.3f)  bracket %.1f cm%s' % (
                        '', t, seat, pose[0], pose[1], pose[2], pl['tool'][0], pl['tool'][1], pl['zp'], *spot(item, t, seat), 100 * bd,
                        ('  WARN ' + bwarn) if bwarn else ''))
                except ValueError as e:
                    ok = False
                    print('%-10s   place table %d seat %d FAIL %s' % ('', t, seat, e))
    print('bracket extension %.3f m, margin %.0f cm' % (arm_geom.BRACKET_EXT, BRACKET_MARGIN * 100))
    print('CHECK=%s' % ('OK' if ok else 'FAIL'))
    return ok


def show():
    print('holder x %s y %s top %.3f, wall x %.3f' % (HOLDER_X, HOLDER_Y, TOP, WALL_X))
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
