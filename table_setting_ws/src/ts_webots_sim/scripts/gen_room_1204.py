#!/usr/bin/env python3
"""12/04 시연장 (room_1204) Webots 월드를 만든다 -> worlds/room_1204.wbt

재료 (모두 실물에서):
- 방 모양: worlds/room_1204/room_1204_walls.json (SLAM 지도에서 뽑은 펜스 꼭짓점 13개, 지도 좌표 m)
- 출발 자리: worlds/room_1204/home_1204.json (라이다 스캔을 지도에 맞춰 구함)
- 텍스처: worlds/textures/room_1204/ (12/04 LIMO 컬러 카메라 녹화 사진의 바닥·쿠션 펜스 색)

실물 모습 (녹화 사진으로 확인):
- 방 경계 = 바닥에 눕힌 검은 원통 쿠션 펜스 (벽이 아님). 지름 FENCE_D (사진으로 잰 추정, 확인 필요)
- 장애물 C·D = 주황 꼬깔콘 (라이다 지름 30 cm 높이에서). 콘 크기 추정
- 식기함 = 종이컵 다리 4개 위 검은 판 + 검은 스커트 60x40 (실측 크기, 스커트 12/04 리드). 식탁 = 검은 윗면 + 흰 스커트 65x61 (실측 크기, 12/04 리드). 높이는 확인 필요
- 월드 좌표 = room_1204 지도 좌표. LIMO 는 출발 자리에 놓는다.
실행: python3 scripts/gen_room_1204.py   (ts_webots_sim 폴더에서)
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SRC = os.path.join(PKG, 'worlds', 'room_1204')
OUT = os.path.join(PKG, 'worlds', 'room_1204.wbt')
TEX = 'textures/room_1204/'          # 월드 파일 기준 상대 경로

FENCE_D = 0.30                       # 쿠션 펜스 지름 (m). 사진 추정, 확인 필요
CONE = {'h': 0.70, 'r': 0.19, 'base': 0.38}   # 꼬깔콘 (m). 추정, 라이다 높이(약 0.1 m)에서 지름 약 0.3 m 가 되게
HOLDER = {'x': 2.197, 'y': -0.017, 'yaw': 0.11, 'w': 0.60, 'd': 0.40, 'top': 0.114}   # top 확인 필요
TABLE = {'x': 5.595, 'y': -0.433, 'yaw': 0.10, 'w': 0.65, 'd': 0.61, 'top': 0.114}    # top 확인 필요
BOARD_T = 0.02                       # 판 두께 (추정)
SKIRT_T = 0.005                      # 스커트 두께 (추정)
SKIRT_GAP = 0.01                     # 스커트 아래 바닥과 틈 (추정)


def f(v):
    return ('%.4f' % v).rstrip('0').rstrip('.') if abs(v) > 1e-9 else '0'


def tex_app(url, scale=(1, 1), rough=0.9):
    return ('PBRAppearance { baseColorMap ImageTexture { url [ "%s" ] } roughness %s metalness 0 '
            'textureTransform TextureTransform { scale %s %s } }' % (TEX + url, f(rough), f(scale[0]), f(scale[1])))


def col_app(rgb, rough=0.8):
    return 'PBRAppearance { baseColor %s %s %s roughness %s metalness 0 }' % (*map(f, rgb), f(rough))


def fence(walls):
    """꼭짓점 사이마다 눕힌 원통 + 꼭짓점마다 공 (이음새 메움). 정적 (physics 없음) 이라 LIMO 가 밀지 못함."""
    r = FENCE_D / 2
    out = []
    n = len(walls)
    for i in range(n):
        (x0, y0), (x1, y1) = walls[i], walls[(i + 1) % n]
        L = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        cyl = 'Cylinder { height %s radius %s subdivision 24 }' % (f(L), f(r))
        out.append(
            'Solid {\n  translation %s %s %s\n  rotation 0 0 1 %s\n  name "fence_%d"\n'
            '  children [ Pose { rotation 0 1 0 1.5708 children [ Shape { appearance %s geometry %s } ] } ]\n'
            '  boundingObject Pose { rotation 0 1 0 1.5708 children [ %s ] }\n}\n'
            % (f((x0 + x1) / 2), f((y0 + y1) / 2), f(r), f(yaw), i,
               tex_app('fence.jpg', (2, max(1, round(L / 0.25))), 0.75), cyl, cyl))
        out.append(
            'Solid {\n  translation %s %s %s\n  name "fence_joint_%d"\n'
            '  children [ Shape { appearance %s geometry Sphere { radius %s subdivision 2 } } ]\n'
            '  boundingObject Sphere { radius %s }\n}\n' % (f(x0), f(y0), f(r), i, col_app((0.12, 0.12, 0.13), 0.7), f(r), f(r)))
    return ''.join(out)


def cone(name, x, y):
    h, r, b = CONE['h'], CONE['r'], CONE['base']
    stripe = lambda z, rr: ('Pose { translation 0 0 %s children [ Shape { appearance %s geometry Cylinder { height 0.05 radius %s } } ] }'
                            % (f(z), col_app((0.92, 0.92, 0.92), 0.3), f(rr)))
    return ('Solid {\n  translation %s %s 0\n  name "%s"\n  children [\n'
            '    Pose { translation 0 0 0.015 children [ Shape { appearance %s geometry Box { size %s %s 0.03 } } ] }\n'
            '    Pose { translation 0 0 %s children [ Shape { appearance %s geometry Cone { bottomRadius %s height %s subdivision 24 } } ] }\n'
            '    %s\n    %s\n  ]\n'
            '  boundingObject Group { children [ Pose { translation 0 0 0.015 children [ Box { size %s %s 0.03 } ] } '
            'Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] } ] }\n}\n'
            % (f(x), f(y), name, col_app((0.85, 0.3, 0.2)), f(b), f(b), f(h / 2 + 0.03), col_app((0.9, 0.35, 0.25), 0.6), f(r), f(h),
               stripe(0.45, r * 0.42), stripe(0.30, r * 0.62), f(b), f(b), f(h / 2 + 0.03), f(r * 0.6), f(h)))


def board(defn, name, c, top_rgb, leg, skirt=None):
    """판 + 다리 4개. leg = ('cup', rgb) 종이컵 / ('post', rgb) 네모 다리."""
    w, d, top = c['w'], c['d'], c['top']
    lh = top - BOARD_T
    kids = ['Pose { translation 0 0 %s children [ Shape { appearance %s geometry Box { size %s %s %s } } ] }'
            % (f(top - BOARD_T / 2), col_app(top_rgb, 0.6), f(w), f(d), f(BOARD_T))]
    bo = ['Pose { translation 0 0 %s children [ Box { size %s %s %s } ] }' % (f(top - BOARD_T / 2), f(w), f(d), f(BOARD_T))]
    for sx in (-1, 1):
        for sy in (-1, 1):
            px, py = sx * (w / 2 - 0.06), sy * (d / 2 - 0.06)
            if leg[0] == 'cup':
                g = 'Cylinder { height %s radius 0.037 subdivision 20 }' % f(lh)   # 종이컵 다리 (원통으로 근사)
                gb = 'Cylinder { height %s radius 0.035 }' % f(lh)
            else:
                g = gb = 'Box { size 0.04 0.04 %s }' % f(lh)
            kids.append('Pose { translation %s %s %s children [ Shape { appearance %s geometry %s } ] }'
                        % (f(px), f(py), f(lh / 2), col_app(leg[1], 0.7), g))
            bo.append('Pose { translation %s %s %s children [ %s ] }' % (f(px), f(py), f(lh / 2), gb))
    if skirt is not None:   # 스커트: 판 네 변에서 아래로 늘어뜨린 얇은 판 (바닥에서 SKIRT_GAP 띄움). 라이다가 보는 면
        sh = top - BOARD_T - SKIRT_GAP
        sz = SKIRT_GAP + sh / 2
        for sx, sy, lx, ly in ((0, d / 2, w, SKIRT_T), (0, -d / 2, w, SKIRT_T), (w / 2, 0, SKIRT_T, d), (-w / 2, 0, SKIRT_T, d)):
            px, py = sx - math.copysign(SKIRT_T / 2, sx) if sx else 0, sy - math.copysign(SKIRT_T / 2, sy) if sy else 0
            kids.append('Pose { translation %s %s %s children [ Shape { appearance %s geometry Box { size %s %s %s } } ] }'
                        % (f(px), f(py), f(sz), col_app(skirt, 0.6), f(lx), f(ly), f(sh)))
            bo.append('Pose { translation %s %s %s children [ Box { size %s %s %s } ] }' % (f(px), f(py), f(sz), f(lx), f(ly), f(sh)))
    return ('DEF %s Solid {\n  translation %s %s 0\n  rotation 0 0 1 %s\n  name "%s"\n  children [\n    %s\n  ]\n'
            '  boundingObject Group { children [ %s ] }\n}\n'
            % (defn, f(c['x']), f(c['y']), f(c['yaw']), name, '\n    '.join(kids), ' '.join(bo)))


def main():
    walls = json.load(open(os.path.join(SRC, 'room_1204_walls.json')))
    home = json.load(open(os.path.join(SRC, 'home_1204.json')))['home_in_room_1204_map']
    W = walls['walls']
    xs, ys = [p[0] for p in W], [p[1] for p in W]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    fs = max(max(xs) - min(xs), max(ys) - min(ys)) + 4.0
    obs = walls['obstacles']
    s = []
    s.append('#VRML_SIM R2025a utf8\n# GENERATED by scripts/gen_room_1204.py (12/04 시연장 실측) - do not edit, change the script and run it again.\n')
    s.append('EXTERNPROTO "../protos/LimoOmx.proto"\nEXTERNPROTO "../protos/OmxFArm.proto"\n')
    s.append('WorldInfo {\n  basicTimeStep 10\n  contactProperties [\n    ContactProperties { material1 "wheel" material2 "default" '
             'coulombFriction 1.0 forceDependentSlip 0.01 bounce 0 }\n  ]\n}\n')
    s.append('Viewpoint {\n  orientation 0.24 0.22 -0.95 1.75\n  position %s %s 4.2\n}\n' % (f(cx - 0.6), f(cy + 4.6)))
    s.append('Background { skyColor [0.85 0.86 0.88] }\nDirectionalLight { direction -0.3 -0.2 -1 intensity 1.0 castShadows TRUE }\n')
    s.append('PointLight { location %s %s 2.6 intensity 0.8 radius 12 attenuation 0 0 0.05 }\n' % (f(cx), f(cy)))
    s.append('Solid {\n  translation %s %s 0\n  name "floor"\n  children [ Shape { appearance %s geometry Plane { size %s %s } } ]\n'
             '  boundingObject Plane { size %s %s }\n}\n' % (f(cx), f(cy), tex_app('floor.jpg', (fs / 2.0, fs / 2.0), 0.35), f(fs), f(fs), f(fs), f(fs)))
    s.append('DEF LIMO LimoOmx {\n  translation %s %s 0.145\n  rotation 0 0 1 %s\n  name "LIMO"\n  selfCollision TRUE\n'
             '  controller "<extern>"\n  armMount 0 0 0.06\n  armSlot [ OmxFArm { } ]\n}\n' % (f(home['x']), f(home['y']), f(home['yaw'])))
    s.append(fence(W))
    for name, o in zip(('cone_C', 'cone_D'), obs):
        s.append(cone(name, o['x'], o['y']))
    s.append(board('HOLDER', 'holder', HOLDER, (0.08, 0.08, 0.09), ('cup', (0.15, 0.25, 0.45)), skirt=(0.06, 0.06, 0.07)))   # 12/04 리드: 스커트 검정
    s.append(board('TABLE', 'table1', TABLE, (0.08, 0.08, 0.09), ('post', (0.85, 0.85, 0.85)), skirt=(0.93, 0.93, 0.92)))   # 12/04 리드: 윗면 검정, 스커트 흰색
    open(OUT, 'w').write(''.join(s))
    print('wrote', OUT, '- 펜스 구간', len(W), '꼬깔콘', len(obs))


if __name__ == '__main__':
    main()
