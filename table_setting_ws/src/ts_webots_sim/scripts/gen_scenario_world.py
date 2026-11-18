#!/usr/bin/env python3
"""11/18 새 시나리오 월드 만들기: 벽 + 식기함(검정 판 40 x 60, 윗면 16 cm, 종이컵 다리) + 접시 2 + 엎은 종이컵 2 +
젓가락통(포장 나무젓가락 2) + 숟가락통(숟가락 2) + 식탁(62.5 x 60, 윗면 16 cm, 자리 2개 표시) + LIMO(OMX-F) +
실행용 감독 로봇(scenario_sup). 값은 scripts/scenario_layout.py (config/environment.yaml `scenario:`).

usage: gen_scenario_world.py [--out PATH]   (기본 worlds/generated/scenario_2seat.wbt, 만든 경로를 출력)
SCEN_LOOK=real : 같은 배치·같은 충돌 모양에 실물 겉모습만 입힌 월드 (기본 출력 worlds/generated/scenario_2seat_real.wbt).
  실물 손목 영상에서 잘라 낸 사진 질감(worlds/textures/real_look, scripts/real_look/make_textures.py), 매끈한 종이컵,
  줄무늬 종이컵 수저통, 그림자 있는 조명, 실물에 맞춘 손목 카메라 값 (config/environment.yaml `real_look:`).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenario_layout as L  # noqa: E402

PKG = os.path.abspath(os.path.join(HERE, '..'))
f = lambda v: ('%.5f' % v).rstrip('0').rstrip('.') if abs(v) > 1e-9 else '0'


def app(rgb, rough=1.0):
    return 'PBRAppearance { baseColor %s %s %s roughness %s metalness 0 }' % (f(rgb[0]), f(rgb[1]), f(rgb[2]), f(rough))


def box(c, size, rgb):
    return 'Pose { translation %s %s %s children [ Shape { appearance %s geometry Box { size %s %s %s } } ] }' % (
        f(c[0]), f(c[1]), f(c[2]), app(rgb), f(size[0]), f(size[1]), f(size[2]))


def cyl(c, r, h, rgb):
    return 'Pose { translation %s %s %s children [ Shape { appearance %s geometry Cylinder { radius %s height %s } } ] }' % (
        f(c[0]), f(c[1]), f(c[2]), app(rgb), f(r), f(h))


def cyla(c, r, h, a):
    return 'Pose { translation %s %s %s children [ Shape { appearance %s geometry Cylinder { radius %s height %s } } ] }' % (
        f(c[0]), f(c[1]), f(c[2]), a, f(r), f(h))


def cup_stack(r_bottom, r_top, h, rgb, n=4, z0=0.0):
    """종이컵(원뿔대)을 원기둥 n 개로. r_bottom = 아래, r_top = 위."""
    out = []
    for i in range(n):
        a = (i + 0.5) / n
        out.append(cyl((0, 0, z0 + h * a), r_bottom + (r_top - r_bottom) * a, h / n, rgb))
    return out


def cup_bound(r_bottom, r_top, h, n=4):
    out = []
    for i in range(n):
        a = (i + 0.5) / n
        out.append('Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] }' % (
            f(h * a), f(r_bottom + (r_top - r_bottom) * a), f(h / n)))
    return 'Group { children [ %s ] }' % ' '.join(out)


WHITE = (0.95, 0.95, 0.93)
REAL = os.environ.get('SCEN_REAL') == '1'   # 실물형: 접시 테두리·수저통에 충돌 모양 (마찰로 쥐기, 수저는 통에 기대 섬)
BLACK = (0.08, 0.08, 0.08)
LOOK = os.environ.get('SCEN_LOOK') == 'real'   # 실물 겉모습 (11/18 리드: 시뮬 손목 화면을 실물처럼)
RL = L._C.get('real_look', {})
TEX = '../textures/real_look/'


def tex(name, scale=(1, 1), rgb=(1, 1, 1), rough=0.9):
    return ('PBRAppearance { baseColor %s %s %s roughness %s metalness 0 baseColorMap ImageTexture { url [ "%s%s.jpg" ] } '
            'textureTransform TextureTransform { scale %s %s } }' % (f(rgb[0]), f(rgb[1]), f(rgb[2]), f(rough), TEX, name, f(scale[0]), f(scale[1])))


def look(role, rgb, scale=(1, 1)):
    """실물 겉모습이면 사진 질감, 아니면 예전 단색 (예전 월드는 글자 하나 안 바뀜)."""
    if LOOK and role in RL.get('textures', {}):
        t = RL['textures'][role]
        return tex(t['map'], scale, t.get('tint', (1, 1, 1)), t.get('rough', 0.9))
    return app(rgb)


def boxa(c, size, a):
    return 'Pose { translation %s %s %s children [ Shape { appearance %s geometry Box { size %s %s %s } } ] }' % (
        f(c[0]), f(c[1]), f(c[2]), a, f(size[0]), f(size[1]), f(size[2]))


def frustum(r_bottom, r_top, h, a, n=40, z0=0.0):
    """매끈한 종이컵(원뿔대) 겉면 + 윗면/아랫면 (실물 겉모습 전용). 질감은 둘레로 한 바퀴."""
    pts, tc, idx, tci = [], [], [], []
    for i in range(n + 1):
        t = 2 * math.pi * i / n
        for z, r in ((z0, r_bottom), (z0 + h, r_top)):
            pts.append('%s %s %s' % (f(r * math.cos(t)), f(r * math.sin(t)), f(z)))
            tc.append('%s %s' % (f(i / n), f((z - z0) / h)))
    for i in range(n):
        a0, a1, b0, b1 = 2 * i, 2 * i + 2, 2 * i + 1, 2 * i + 3
        idx.append('%d %d %d %d -1' % (a0, a1, b1, b0))
    k = len(pts)
    for z, r in ((z0, r_bottom), (z0 + h, r_top)):
        pts.append('0 0 %s' % f(z))
        for i in range(n + 1):
            t = 2 * math.pi * i / n
            pts.append('%s %s %s' % (f(r * math.cos(t)), f(r * math.sin(t)), f(z)))
    for c, z, up in ((k, z0, False), (k + n + 2, z0 + h, True)):
        for i in range(n):
            tri = (c, c + 1 + i, c + 2 + i) if up else (c, c + 2 + i, c + 1 + i)
            idx.append('%d %d %d -1' % tri)
    return ('Shape { appearance %s geometry IndexedFaceSet { coord Coordinate { point [ %s ] } texCoord TextureCoordinate { point [ %s ] } '
            'coordIndex [ %s ] texCoordIndex [ %s ] creaseAngle 0.8 } }' % (
                a, ', '.join(pts), ', '.join(tc), ' '.join(idx[:n]) + ' ' + ' '.join(idx[n:]),
                ' '.join('%d %d %d %d -1' % (2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1) for i in range(n)) + ' ' +
                ' '.join('0 0 0 -1' for _ in range(2 * n))))


def cam_fields():
    """실물에 맞춘 손목 카메라 (config real_look.camera, scripts/real_look/cam_fit.py). Webots 는 왜곡 없이 더 넓게(render_fov) 찍고,
    렌즈 왜곡·흐림·잡음·JPEG 은 scripts/real_look/postproc.py 가 640x480 실물 화각으로 바꾼다 (Webots Lens 는 모서리가 검게 비어서)."""
    c = RL['camera']
    return (' cameraFieldOfView %s cameraPitch %s cameraYaw %s cameraRoll %s armColor %s %s %s' % (
        f(c['render_fov']), f(c['pitch']), f(c['yaw']), f(c['roll']), *(f(v) for v in RL['arm_rgb'])))


CUT_DAMP = float(os.environ.get('SCEN_CUTLERY_DAMP', '0.9'))   # 수저 속도 감쇠 (0 = 끔)
SKIRT = os.environ.get('SCEN_SKIRT') == '1'   # 식탁 옆면 가림(치마). 물체 지도 모드(run_semmap.sh)는 기본 켬


# 손가락 패드 접촉. 예전 'coulombFriction 1.5 bounce 0 softCFM 0.0001' 은 쥔 수저(10 g, 두께 4~9 mm)가 멈춰 있어도 1~14도로 떨고
# 그리퍼가 조금씩 닫히며 몇 초 뒤 빠졌다 (11/18 (4) 시뮬 기록). 고무 패드처럼 마찰 3 + 조금 무른 접촉으로 바꾸니 숟가락을 식탁까지 들고 감.
# (A: 마찰 1.5 + 구름 마찰은 여전히 2번 다 빠짐.) 실물 패드 마찰은 확인 필요. SCEN_FINGER_CONTACT 로 바꿔 시험
FINGER_CONTACT = 'coulombFriction 3 bounce 0 softCFM 0.001 softERP 0.4'


# 11/18 (5) 리드: 실제 시연장(강의실)에는 벽이 없다 -> SCEN_NOWALLS=1 이면 벽을 빼고 바닥을 넓히고, 강의실 책상·의자(다리만 보임)를
# 일하는 곳 밖 1.5~4 m 에 무작위로 둔다 (SCEN_CLUTTER_SEED). 지나가는 사람(SCEN_WALKERS 명)은 실행기가 움직인다.
# 바닥 마찰 SCEN_FLOOR_MU (기본 1.0, 강의실 바닥은 더 미끄러울 수 있어 0.5 도 시험)
NOWALLS = os.environ.get('SCEN_NOWALLS') == '1'
FLOOR_SIZE = '12 12' if NOWALLS else '4.6 4.8'


def _legs(cx, cy, yaw, sx, sy, r, h, rgb):
    out = []
    c, s_ = math.cos(yaw), math.sin(yaw)
    for a in (-1, 1):
        for b in (-1, 1):
            lx, ly = a * (sx / 2 - 0.03), b * (sy / 2 - 0.03)
            out.append(cyla((cx + c * lx - s_ * ly, cy + s_ * lx + c * ly, h / 2), r, h, app(rgb, 0.5)))
    return out


def classroom():
    """강의실 책상(0.6 x 0.45, 다리 4개, 윗면 0.72 m)·의자(0.4 x 0.4, 다리 4개, 앉는 면 0.45 m). 일하는 곳(바닥 계획 범위 + 0.25 m) 밖,
    식탁·식기함(배치 자세)에서 1.8~4.3 m (가구를 ±0.3 m 옮겨도 1.5~4 m)."""
    import numpy as np
    rng = np.random.default_rng(int(os.environ.get('SCEN_CLUTTER_SEED', '0') or 0))
    x0, x1, y0, y1 = L.ROOM
    furn = [((L.HOLDER_X[0] + L.HOLDER_X[1]) / 2, 0.0)] + [tuple(c[:2]) for c in L.TABLES.values()]
    kids = []
    placed = []
    n_desk = int(os.environ.get('SCEN_CLUTTER_N', '8'))
    tries = 0
    while len(placed) < n_desk and tries < 2000:
        tries += 1
        x, y = rng.uniform(x0 - 4.0, x1 + 4.0), rng.uniform(y0 - 4.0, y1 + 4.0)
        if x0 - 0.6 < x < x1 + 0.6 and y0 - 0.6 < y < y1 + 0.6:
            continue
        d = min(math.hypot(x - fx, y - fy) for fx, fy in furn)
        if not (1.8 <= d <= 4.3) or abs(x + 0.6) > 5.5 or abs(y + 1.3) > 5.5:
            continue
        if any(math.hypot(x - px, y - py) < 1.0 for px, py in placed):
            continue
        placed.append((x, y))
        yaw = float(rng.choice([0.0, math.pi / 2])) + rng.uniform(-0.2, 0.2)
        kids += _legs(x, y, yaw, 0.6, 0.45, 0.015, 0.70, (0.55, 0.55, 0.58))
        kids.append(boxa((x, y, 0.71), (0.6 * abs(math.cos(yaw)) + 0.45 * abs(math.sin(yaw)), 0.6 * abs(math.sin(yaw)) + 0.45 * abs(math.cos(yaw)), 0.02),
                         app((0.75, 0.62, 0.45), 0.6)))
        cx_, cy_ = x - 0.45 * math.sin(yaw), y + 0.45 * math.cos(yaw)      # 의자 = 책상 앞 0.45 m
        kids += _legs(cx_, cy_, yaw, 0.4, 0.4, 0.012, 0.45, (0.3, 0.3, 0.32))
        kids.append(boxa((cx_, cy_, 0.46), (0.4, 0.4, 0.02), app((0.25, 0.35, 0.6), 0.6)))
    walkers = []
    for k in range(int(os.environ.get('SCEN_WALKERS', '0') or 0)):
        legs_ = ' '.join(cyla((0, dy, 0.42), 0.06, 0.84, app((0.2, 0.22, 0.3), 0.6)) for dy in (-0.1, 0.1))
        body = boxa((0, 0, 1.15), (0.25, 0.42, 0.62), app((0.7, 0.3, 0.25), 0.6))
        walkers.append('DEF WALKER%d Solid { translation 0 0 -5 name "walker%d" children [ %s %s ] }' % (k + 1, k + 1, legs_, body))
    return 'Solid { name "classroom" children [ %s ] }\n%s' % (' '.join(kids), '\n'.join(walkers))


def track():
    """바닥 트랙 (보이기만, 충돌 없음): 흰 판 + 검은 선 3 cm (scripts/localize/track_map.py)."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'localize'))
    import track_map as TM
    kids = [boxa((TM.CENTER[0], TM.CENTER[1], 0.0005), (TM.SIZE[0], TM.SIZE[1], 0.001), app((0.95, 0.95, 0.95), 0.9))]
    for x0, y0, x1, y1 in TM.lines():
        sx = abs(x1 - x0) + TM.LINE_W
        sy = abs(y1 - y0) + TM.LINE_W
        kids.append(boxa(((x0 + x1) / 2, (y0 + y1) / 2, 0.0012), (sx, sy, 0.001), app((0.05, 0.05, 0.05), 0.9)))
    return 'Solid { name "track" children [ %s ] }' % ' '.join(kids)


def world():
    I, T, S = L.I, L.T, L.S
    w = []
    w.append('''#VRML_SIM R2025a utf8
# GENERATED by scripts/gen_scenario_world.py (config/environment.yaml `scenario:`) - do not edit, change the config and run it again.
EXTERNPROTO "../../protos/LimoOmx.proto"
EXTERNPROTO "../../protos/OmxFArm.proto"
WorldInfo {
  info [ "11/18 2인 자리 세팅 시나리오 (물건 4종 x 2자리)" ]
  basicTimeStep %s
  contactProperties [
    ContactProperties { material1 "wheel" material2 "default" coulombFriction 1.0 forceDependentSlip 0.01 bounce 0 }
    ContactProperties { material1 "wheel" material2 "floor" coulombFriction %s forceDependentSlip 0.01 bounce 0 }
    ContactProperties { material1 "finger" %s }
  ]
}
DEF VIEW Viewpoint {
  orientation -0.33 0.33 0.88 1.69
  position -0.25 -2.75 1.95
}
%s
Solid {
  translation -0.6 -1.3 0
  children [ Shape { appearance %s geometry Plane { size %s } } ]
  name "floor"
  contactMaterial "floor"
  boundingObject Plane { size %s }
}''' % (os.environ.get('SCEN_DT', '10'), os.environ.get('SCEN_FLOOR_MU', '1.0'), os.environ.get('SCEN_FINGER_CONTACT', FINGER_CONTACT),
       RL['lights'] if LOOK else '''Background { skyColor [0.85 0.87 0.9] }
DirectionalLight { direction -0.4 0.3 -1 intensity 1.6 castShadows FALSE }
DirectionalLight { direction 0.4 -0.6 -1 intensity 0.7 castShadows FALSE }''',
       look('floor', None, (4.6 / 0.25, 4.8 / 0.25)) if LOOK else 'PBRAppearance { baseColor 0.78 0.76 0.72 roughness 1 metalness 0 }',
       FLOOR_SIZE, FLOOR_SIZE))
    if NOWALLS:
        w.append(classroom())
    if os.environ.get('SCEN_TRACK') == '1':
        w.append(track())
    # 벽 (x = WALL_X, 식기함 쪽만)
    wx = L.WALL_X + 0.01
    if not NOWALLS:
        w.append('Solid { name "wall" children [ %s ] boundingObject Pose { translation %s -1.3 0.25 children [ Box { size 0.02 4.8 0.5 } ] } }' % (
            boxa((wx, -1.3, 0.25), (0.02, 4.8, 0.5), look('wall', (0.92, 0.92, 0.9), (4.8 / 0.5, 1))), f(wx)))
    # 방 둘레 낮은 벽 (11/18 실물형: 라이다 위치 추정(AMCL)이 볼 것. 실물 식당 벽 위치는 확인 필요). 바닥 끝에 높이 0.3
    for name, c, size in (('wall_w', (L.ROOM_WALLS['x0'] - 0.01, (L.ROOM_WALLS['y0'] + L.ROOM_WALLS['y1']) / 2, 0.15), (0.02, L.ROOM_WALLS['y1'] - L.ROOM_WALLS['y0'], 0.3)),
                          ('wall_s', ((L.ROOM_WALLS['x0'] + L.WALL_X) / 2, L.ROOM_WALLS['y0'] - 0.01, 0.15), (L.WALL_X - L.ROOM_WALLS['x0'], 0.02, 0.3)),
                          ('wall_n', ((L.ROOM_WALLS['x0'] + L.WALL_X) / 2, L.ROOM_WALLS['y1'] + 0.01, 0.15), (L.WALL_X - L.ROOM_WALLS['x0'], 0.02, 0.3))):
        if NOWALLS:
            continue
        w.append('Solid { name "%s" children [ %s ] boundingObject Pose { translation %s %s %s children [ Box { size %s %s %s } ] } }' % (
            name, boxa(c, size, look('wall', (0.92, 0.92, 0.9), (max(size[0], size[1]) / 0.5, 0.6))), f(c[0]), f(c[1]), f(c[2]), f(size[0]), f(size[1]), f(size[2])))
    # 식기함: 검정 판 + 종이컵 다리 4개 (다리 높이 = 윗면 - 판 두께)
    H = L.H
    th = H['thickness']
    cx, cy = sum(L.HOLDER_X) / 2, 0.0
    legh = L.TOP - th
    legs = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (cx + sx * (H['size_x'] / 2 - 0.06), cy + sy * (H['size_y'] / 2 - 0.06))
            legs.append('Pose { translation %s %s 0 children [ %s ] }' % (f(p[0]), f(p[1]), frustum(0.035, 0.0265, legh, look('paper', WHITE)) if LOOK else ' '.join(cup_stack(0.035, 0.0265, legh, WHITE))))
    if SKIRT:   # 11/18 리드 정정: 실물 식기함도 밑에 가림판(치마)을 둘러 라이다엔 다리 대신 직사각형 옆면만 보임 (식탁과 같은 식)
        sx_, sy_ = H['size_x'], H['size_y']
        zc, hz, tk = (0.01 + L.TOP - th) / 2, L.TOP - th - 0.01, 0.004
        for (cx_, cy_, ex_, ey_) in ((sx_ / 2 - tk / 2, 0, tk, sy_), (-sx_ / 2 + tk / 2, 0, tk, sy_), (0, sy_ / 2 - tk / 2, sx_, tk), (0, -sy_ / 2 + tk / 2, sx_, tk)):
            legs.append(boxa((cx + cx_, cy + cy_, zc), (ex_, ey_, hz), look('board', BLACK, (max(ex_, ey_) / 0.12, hz / 0.12))))
    w.append('''DEF HOLDER Solid {
  name "holder"
  children [
    %s
    %s
  ]
  boundingObject Pose { translation %s %s %s children [ Box { size %s %s %s } ] }
}''' % (boxa((cx, cy, L.TOP - th / 2), (H['size_x'], H['size_y'], th), look('board', BLACK, (H['size_x'] / 0.12, H['size_y'] / 0.12))), '\n    '.join(legs),
        f(cx), f(cy), f(L.TOP / 2), f(H['size_x']), f(H['size_y']), f(L.TOP)))
    # 접시
    pr, ph = L.PLATE_R, I['plate_h']
    for k, o in enumerate(L.ITEMS['plate']):
        x, y = o['xy']
        if L.PLATE_FLAT:   # 실물형 일회용 접시: 평평한 바닥 + 비스듬한 테두리 + 납작한 가장자리 (벽 없음). scenario_layout.PLATE_FLAT 주석
            t_ = L.PLATE_SHEET_T
            parts = ['Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] }' % (f(t_ / 2), f(L.PLATE_FLOOR_R), f(t_))]
            vis = [cyla((0, 0, t_ / 2), L.PLATE_FLOOR_R, t_, look('plate', WHITE))]
            dr, dz = L.PLATE_SLOPE_R - L.PLATE_FLOOR_R, L.PLATE_LIP_Z
            ls_, beta = math.hypot(dr, dz), math.atan2(dz, dr)
            rm_s, rm_l = (L.PLATE_FLOOR_R + L.PLATE_SLOPE_R) / 2, (L.PLATE_SLOPE_R + pr) / 2
            n_ = 24
            for i in range(n_):
                a_ = 2 * math.pi * i / n_
                # 비스듬한 조각: z 축 a_ 돌림 후 y 축 -beta (바깥쪽이 올라감) -> 축-각
                ca, sa, cb, sb = math.cos(a_), math.sin(a_), math.cos(-beta), math.sin(-beta)
                R = [[ca * cb, -sa, ca * sb], [sa * cb, ca, sa * sb], [-sb, 0, cb]]
                ang = math.acos(max(-1, min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)))
                ax = (R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1])
                nn = math.sqrt(sum(v * v for v in ax)) or 1.0
                seg = 'Pose { translation %s %s %s rotation %s %s %s %s children [ %%s ] }' % (
                    f(rm_s * ca), f(rm_s * sa), f(dz / 2 + t_ / 2), f(ax[0] / nn), f(ax[1] / nn), f(ax[2] / nn), f(ang))
                size = 'Box { size %s %s %s }' % (f(ls_ + 0.001), f(2 * math.pi * rm_s / n_ + 0.002), f(t_))
                parts.append(seg % size)
                vis.append(seg % ('Shape { appearance %s geometry %s }' % (look('plate', WHITE), size)))
                seg = 'Pose { translation %s %s %s rotation 0 0 1 %s children [ %%s ] }' % (f(rm_l * ca), f(rm_l * sa), f(dz + t_ / 2), f(a_))
                size = 'Box { size %s %s %s }' % (f(pr - L.PLATE_SLOPE_R), f(2 * math.pi * rm_l / n_ + 0.002), f(t_))
                parts.append(seg % size)
                vis.append(seg % ('Shape { appearance %s geometry %s }' % (look('plate', WHITE), size)))
            w.append('''DEF PLATE%d Solid {
  translation %s %s %s
  name "plate%d"
  children [ %s ]
  boundingObject Group { children [ %s ] }
  physics Physics { density -1 mass %s }
}''' % (k + 1, f(x), f(y), f(L.TOP + 0.0005), k + 1, ' '.join(vis), ' '.join(parts),
                 f(float(os.environ.get('SCEN_PLATE_MASS', I['plate_mass'])))))   # 일회용 플라스틱 접시 무게 비교용 (설정 0.06 은 추정)
            continue
        if L.PLATE_DISH:   # 오목한 접시: 바닥판 + 테두리 벽 24 조각 (보이는 모양 = 충돌 모양). scenario_layout.PLATE_VERTICAL 주석
            parts, vis = ['Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] }' % (
                f(L.PLATE_FLOOR_T / 2), f(L.PLATE_WALL_R - L.PLATE_WALL_T / 2), f(L.PLATE_FLOOR_T))], []
            vis.append(cyla((0, 0, L.PLATE_FLOOR_T / 2), L.PLATE_WALL_R - L.PLATE_WALL_T / 2, L.PLATE_FLOOR_T, look('plate', WHITE)))
            hw = ph - L.PLATE_FLOOR_T
            for i in range(24):
                a_ = 2 * math.pi * i / 24
                seg = 'Pose { translation %s %s %s rotation 0 0 1 %s children [ %%s ] }' % (
                    f(L.PLATE_WALL_R * math.cos(a_)), f(L.PLATE_WALL_R * math.sin(a_)), f(L.PLATE_FLOOR_T + hw / 2), f(a_))
                size = 'Box { size %s %s %s }' % (f(L.PLATE_WALL_T), f(2 * math.pi * L.PLATE_WALL_R / 24 + 0.002), f(hw))
                parts.append(seg % size)
                vis.append(seg % ('Shape { appearance %s geometry %s }' % (look('plate', WHITE), size)))
            w.append('''DEF PLATE%d Solid {
  translation %s %s %s
  name "plate%d"
  children [ %s ]
  boundingObject Group { children [ %s ] }
  physics Physics { density -1 mass %s }
}''' % (k + 1, f(x), f(y), f(L.TOP + 0.0005), k + 1, ' '.join(vis), ' '.join(parts), f(I['plate_mass'])))
            continue
        w.append('''DEF PLATE%d Solid {
  translation %s %s %s
  name "plate%d"
  children [ %s %s %s ]
  boundingObject %s
  physics Physics { density -1 mass %s }
}''' % (k + 1, f(x), f(y), f(L.TOP + 0.0005), k + 1, cyla((0, 0, 0.002), pr * 0.72, 0.004, look('plate', WHITE)),
            cyla((0, 0, ph / 2 + 0.003), pr, ph - 0.006, look('plate', WHITE)),
            cyla((0, 0, ph - 0.0015), pr * 0.70, 0.0012, look('plate_in', (0.86, 0.86, 0.84))),
            ('Group { children [ Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] } '
             'Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] } ] }' % (
                 f(L.PLATE_COLLIDE_H / 2), f(L.PLATE_FOOT_R), f(L.PLATE_COLLIDE_H), f(L.PLATE_RIM_Z), f(pr), f(L.PLATE_RIM_T))) if REAL else
            'Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] }' % (f(L.PLATE_COLLIDE_H / 2), f(L.PLATE_FOOT_R), f(L.PLATE_COLLIDE_H)),
            f(I['plate_mass'])))
    # 엎은 종이컵 (입구가 아래)
    rr, rb, hc = I['cup_rim_d'] / 2, I['cup_base_d'] / 2, I['cup_h']
    for k, o in enumerate(L.ITEMS['cup']):
        x, y = o['xy']
        w.append('''DEF CUP%d Solid {
  translation %s %s %s
  name "cup%d"
  children [ %s ]
  boundingObject %s
  physics Physics { density -1 mass %s }
}''' % (k + 1, f(x), f(y), f(L.TOP + 0.0005), k + 1, (frustum(rr, rb, hc, look('paper', WHITE)) + ' ' +    # + 입구 말린 테두리
                cyla((0, 0, 0.002), rr + 0.0015, 0.004, look('paper', WHITE))) if LOOK else ' '.join(cup_stack(rr, rb, hc, WHITE, 6)), cup_bound(rr, rb, hc),
            f(I['cup_mass'])))
    # 수저통 (세운 종이컵, 고정, 충돌 모양 없음: 수저는 집기 전까지 감독이 제자리에 붙잡아 둔다)
    j1b = L.joint1_world(L.STATIONS['holder_b'])
    for name in ('chopsticks', 'spoon'):
        hx, hy = L.ITEMS[name][0]['holder_xy']
        bo = ''
        if REAL:   # 세운 종이컵 통: 바닥 + 벽 12 조각 (안쪽 반지름 = 아래 rb -> 위 rr 의 평균, 두께 3 mm)
            ri = (rb + rr) / 2
            parts = ['Pose { translation 0 0 0.0025 children [ Cylinder { radius %s height 0.005 } ] }' % f(rb)]
            for k in range(12):
                a_ = 2 * math.pi * k / 12
                parts.append('Pose { translation %s %s %s rotation 0 0 1 %s children [ Box { size 0.003 %s %s } ] }' % (
                    f((ri + 0.0015) * math.cos(a_)), f((ri + 0.0015) * math.sin(a_)), f(hc / 2), f(a_), f(2 * math.pi * ri / 12 + 0.002), f(hc)))
            bo = ' boundingObject Group { children [ %s ] }' % ' '.join(parts)
        w.append('Solid { translation %s %s %s name "%s_holder" children [ %s ]%s }' % (
            f(hx), f(hy), f(L.TOP), name, frustum(rb, rr, hc, look('holder_' + name, None, (2, 1))) if LOOK else
            ' '.join(cup_stack(rb, rr, hc, (0.97, 0.97, 0.97) if name == 'spoon' else (0.93, 0.95, 0.97), 6)), bo))
    # 수저: 원점 = 아래 끝 가운데, +z 로 길이. 얇은 쪽(x)이 손가락 닫는 방향
    wrap = [(0.95, 0.45, 0.1), (0.85, 0.12, 0.1)]
    for name, defn in (('chopsticks', 'CHOP'), ('spoon', 'SPOON')):
        for k, o in enumerate(L.ITEMS[name]):
            x, y = o['xy']
            rad = math.atan2(y - j1b[1], x - j1b[0])
            yaw = rad                        # 로컬 y(넓은 쪽) = 반지름에 수직 = 손가락 닫는 방향 -> 눕히면 얇은 쪽(x)이 위아래 (납작하게 놓임)
            Ln = o['len']
            if name == 'chopsticks':
                t, wd = I['chop_t'], I['chop_w']
                kids = [boxa((0, 0, Ln * 0.42), (t, wd, Ln * 0.84), look('wrap', wrap[k])) if LOOK else box((0, 0, Ln * 0.42), (t, wd, Ln * 0.84), wrap[k]),
                        box((0, 0, Ln * 0.92), (t * 0.8, wd * 0.8, Ln * 0.16), (0.85, 0.7, 0.45))]
                bound = 'Pose { translation 0 0 %s children [ Box { size %s %s %s } ] }' % (f(Ln / 2), f(t), f(wd), f(Ln))
                mass = 0.01
            else:
                hl, bl = Ln - 0.05, 0.05
                sc = tuple(RL['spoon_rgb']) if LOOK else (0.75, 0.76, 0.78)   # 실물 숟가락 = 흰 플라스틱 (유하민 11/17 영상)
                kids = [box((0, 0, bl + hl / 2), (0.004, 0.012, hl), sc),
                        'Pose { translation 0 0 %s children [ Transform { scale 0.5 1.75 2.5 children [ Shape { appearance %s geometry Sphere { radius 0.01 subdivision 2 } } ] } ] }' % (
                            f(bl / 2), app(sc, 0.6 if LOOK else 0.4))]
                bound = 'Group { children [ Pose { translation 0 0 %s children [ Box { size 0.004 0.012 %s } ] } Pose { translation 0 0 %s children [ Box { size 0.01 0.035 %s } ] } ] }' % (
                    f(bl + hl / 2), f(hl), f(bl / 2), f(bl))
                mass = 0.02
            w.append('''DEF %s%d Solid {
  translation %s %s %s
  rotation 0 0 1 %s
  name "%s%d"
  children [ %s ]
  boundingObject %s
  physics Physics { density -1 mass %s%s }
}''' % (defn, k + 1, f(x), f(y), f(o['z']), f(yaw), name, k + 1, ' '.join(kids), bound, f(mass),
        # 실물형(마찰로 쥐기): 10~20 g 수저가 손가락 패드 사이에서 0.5 s 마다 1도<->14도로 떨다(10 ms 스텝 접촉 떨림) 미끄러져 빠졌다 (11/18 (4)).
        # 속도 감쇠로 떨림만 없앤다 (무게는 그대로)
        ' damping Damping { linear %s angular %s }' % (f(CUT_DAMP), f(CUT_DAMP)) if REAL and CUT_DAMP > 0 else ''))
    # 식탁 (2개): 검정 상판 + 자리 2개 표시(옅은 파랑 테두리) + 종이컵 다리. 긴 변이 x
    sx, sy = T['size_x'], T['size_y']
    for t, tc in L.TABLES.items():
        kids = [boxa((0, 0, T['top'] - th / 2), (sx, sy, th), look('table', BLACK, (sx / 0.12, sy / 0.12)))]
        if SKIRT:   # 11/18 실물: 라이다 높이(0.111 m)에서 다리가 아니라 곧은 옆면으로 보임 -> 판 둘레를 바닥 1 cm 위까지 검은 판으로 가림
            zc, hz, tk = (0.01 + T['top'] - th) / 2, T['top'] - th - 0.01, 0.004
            for (cx_, cy_, ex_, ey_) in ((sx / 2 - tk / 2, 0, tk, sy), (-sx / 2 + tk / 2, 0, tk, sy), (0, sy / 2 - tk / 2, sx, tk), (0, -sy / 2 + tk / 2, sx, tk)):
                kids.append(boxa((cx_, cy_, zc), (ex_, ey_, hz), look('table', BLACK, (max(ex_, ey_) / 0.12, hz / 0.12))))
        for p in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            kids.append('Pose { translation %s %s 0 children [ %s ] }' % (f(p[0] * (sx / 2 - 0.06)), f(p[1] * (sy / 2 - 0.06)),
                                                                         frustum(0.035, 0.0265, T['top'] - th, look('paper', WHITE)) if LOOK else
                                                                         ' '.join(cup_stack(0.035, 0.0265, T['top'] - th, WHITE))))
        for seat in ((1, 2) if not LOOK else ()):   # 실물 겉모습: 자리 테두리·번호 점(보기용 표시)은 실물에 없어서 뺌
            s_ = L.seat_frame(t, seat)
            c = L.seat_point(t, seat, (0, S['depth'] / 2))
            lx, ly = c[0] - tc[0], c[1] - tc[1]
            su, sv = s_['u'], s_['v']
            for (a, b, la, lb) in ((0.5, 0, 0.006, 1), (-0.5, 0, 0.006, 1), (0, 0.5, 1, 0.006), (0, -0.5, 1, 0.006)):
                ox = a * S['width'] * su[0] + b * S['depth'] * sv[0]
                oy = a * S['width'] * su[1] + b * S['depth'] * sv[1]
                ex = (la if la != 1 else S['width']) * abs(su[0]) + (lb if lb != 1 else S['depth']) * abs(sv[0])
                ey = (la if la != 1 else S['width']) * abs(su[1]) + (lb if lb != 1 else S['depth']) * abs(sv[1])
                kids.append(box((lx + ox, ly + oy, T['top'] + 0.0004), (ex, ey, 0.0008), (0.45, 0.65, 0.85)))
        # 식탁 번호 표시: 서쪽 끝 상판 위 흰 점 t 개 (보기용)
        for i in (range(t) if not LOOK else ()):
            kids.append(cyl((-sx / 2 + 0.03, (i - (t - 1) / 2) * 0.03, T['top'] + 0.001), 0.009, 0.002, WHITE))
        w.append('''DEF TABLE%d Solid {
  translation %s %s 0
  name "table%d"
  children [ %s ]
  boundingObject Pose { translation 0 0 %s children [ Box { size %s %s %s } ] }
}''' % (t, f(tc[0]), f(tc[1]), t, '\n    '.join(kids), f(T['top'] / 2), f(sx), f(sy), f(T['top'])))
    hx, hy, hyaw = L.HOME
    w.append('''DEF LIMO LimoOmx {
  translation %s %s %s
  rotation 0 0 1 %s
  name "LIMO"
  selfCollision TRUE
  controller "<extern>"
  armMount 0 0 %s
  armSlot [ OmxFArm { cameraBracketExtension %s cameraBracketCollision %s%s } ]
}
Robot {
  name "scenario_sup"
  supervisor TRUE
  controller "<extern>"  # scripts/run_scenario.sh 가 controllers/scenario_runner 를 붙인다
}''' % (f(hx), f(hy), f(L.LIMO_Z), f(math.radians(hyaw)), f(L._D['mount_z']), f(L._C['robot']['camera_bracket_extension']),
        'FALSE' if os.environ.get('SCEN_BRACKET_COLLIDE') == '0' else 'TRUE', cam_fields() if LOOK else ''))
    return '\n'.join(w) + '\n'


if __name__ == '__main__':
    out = os.path.join(PKG, 'worlds', 'generated', 'scenario_2seat_real.wbt' if LOOK else 'scenario_2seat.wbt')
    if '--out' in sys.argv:
        out = sys.argv[sys.argv.index('--out') + 1]
    os.makedirs(os.path.dirname(out), exist_ok=True)
    open(out, 'w').write(world())
    print(out)
