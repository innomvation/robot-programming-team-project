#!/usr/bin/env python3
"""12/14 시연장 배치 Webots 월드를 만든다 -> worlds/room_1214.wbt

재료:
- 배치: worlds/room_1214/layout_1214.json (식기함·식탁·LIMO 출발 자리·벽·식기함 위 물건, '식기함 기준' 좌표)
- 식기함·식탁 모양 함수와 바닥 텍스처: scripts/gen_room_1204.py 를 그대로 가져다 쓴다 (그 파일은 고치지 않음)
- 방 경계는 실물의 쿠션 펜스 대신 곧은 벽 4개 (12/14 하민 요청). 벽 안쪽 면 = 사진에서 펜스가 바닥에 닿는 방 쪽 선.
- 월드 좌표: LIMO 출발 자리 = 원점, LIMO 가 +x 를 봄 (SLAM 지도를 출발 자리에서 시작할 때와 같은 틀).

배치를 어떻게 구했나 (real_photo_1214.jpg 한 장, 사람이 서서 찍은 사진):
1. 식기함 윗면 네 꼭짓점(60x40 cm, 실측)으로 카메라 자세를 풀었다 (OpenCV solvePnP, IPPE).
   초점거리는 모르므로, 같은 높이(16.2 cm)에 있는 식탁 윗면 네 변이 실측 65x61 cm 에 가장 가깝게 나오는 값을 골랐다
   (f = 2100 px, 이때 식탁 변 61.3 / 63.3 / 60.5 / 66.1 cm, 식기함 재투영 오차 1.2 px).
2. 식탁 윗면·LIMO 왼쪽 바퀴 접지점·펜스(방 쪽 바닥 닿는 선)를 그 카메라로 바닥에 되돌려 식기함 기준 좌표를 얻었다.
   식탁 중심 앞 1.82 m·오른쪽 0.63 m, 방향 같음 / LIMO 중심 뒤 0.85 m·오른쪽 0.73 m, 식탁 쪽을 봄.
   벽 안쪽 면: 왼쪽 0.50 m, 먼 쪽 2.40 m, 가까운 쪽 -1.25 m (사진의 펜스 점 가운데값).
확인 필요: 오른쪽 벽은 사진에 안 보여 추정값(-1.80 m). 위치 오차는 식기함 근처 약 5 cm, 식탁·먼 벽 10~20 cm 로 본다
  (사진 한 장, 손으로 찍은 점). 실물 줄자로 재면 layout_1214.json 만 고치고 다시 실행한다.
월드를 열면 처음 시점이 사진을 찍은 자리·방향이다 (사진과 나란히 비교용).
실행: python3 scripts/gen_room_1214.py   (ts_webots_sim 폴더에서)
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_room_1204 as g  # noqa: E402  (모양 함수 재사용)
g.SKIRT_GAP = 0.09   # 사진: 식기함·식탁 모두 판(스커트) 아래로 종이컵 다리가 보임. 판 아래 면 0.09 m (demo_runner.yaml geom board_z)

PKG = os.path.dirname(HERE)
SRC = os.path.join(PKG, 'worlds', 'room_1214')
OUT = os.path.join(PKG, 'worlds', 'room_1214.wbt')
f = g.f
WALL_RGB = (0.80, 0.80, 0.78)


class Frame:
    """식기함 기준 좌표 -> 월드 좌표 (LIMO 출발 자리가 원점, LIMO 방향이 +x)."""

    def __init__(self, start):
        self.x0, self.y0, self.a0 = start['x'], start['y'], start['yaw']

    def pt(self, x, y):
        dx, dy = x - self.x0, y - self.y0
        c, s = math.cos(-self.a0), math.sin(-self.a0)
        return c * dx - s * dy, s * dx + c * dy

    def pose(self, p):
        x, y = self.pt(p['x'], p['y'])
        return dict(p, x=x, y=y, yaw=p.get('yaw', 0.0) - self.a0)


def rot_mat(ax, ang):
    x, y, z = ax
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s, C = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def axis_angle(R):
    ang = math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)))
    s = 2 * math.sin(ang) or 1.0
    return (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s, ang


def walls(fr, w):
    """안쪽 면 4개로 정한 직사각형 방의 벽 (정적, LIMO 가 밀지 못함). 모서리는 두께만큼 겹쳐 틈이 없게."""
    t, h = w['thickness'], w['height']
    x0, x1, y0, y1 = w['near_x'], w['far_x'], w['right_y'], w['left_y']
    lx, ly = x1 - x0 + 2 * t, y1 - y0 + 2 * t
    parts = [('wall_far', x1 + t / 2, (y0 + y1) / 2, t, ly), ('wall_near', x0 - t / 2, (y0 + y1) / 2, t, ly),
             ('wall_left', (x0 + x1) / 2, y1 + t / 2, lx, t), ('wall_right', (x0 + x1) / 2, y0 - t / 2, lx, t)]
    out = []
    for name, cx, cy, sx, sy in parts:
        x, y = fr.pt(cx, cy)
        box = 'Box { size %s %s %s }' % (f(sx), f(sy), f(h))
        out.append('Solid {\n  translation %s %s %s\n  rotation 0 0 1 %s\n  name "%s"\n  children [ Shape { appearance %s geometry %s } ]\n'
                   '  boundingObject %s\n}\n' % (f(x), f(y), f(h / 2), f(-fr.a0), name, g.col_app(WALL_RGB, 0.9), box, box))
    return ''.join(out)


def items(h, it):
    """식기함 위 물건 (사진 위치). h = 월드 좌표의 식기함, 물건 좌표는 식기함 기준."""
    top = h['top']
    c, s = math.cos(h['yaw']), math.sin(h['yaw'])
    at = lambda p: (h['x'] + c * p['x'] - s * p['y'], h['y'] + s * p['x'] + c * p['y'])  # noqa: E731
    out = []
    x, y = at(it['cup'])   # 엎어 놓은 종이컵 (입구가 아래). 원통으로 근사, 지름 7.4 cm 높이 9 cm (추정)
    out.append('DEF CUP Solid {\n  translation %s %s %s\n  name "cup"\n  children [ Shape { appearance %s geometry Cylinder { height 0.09 radius 0.037 subdivision 24 } } ]\n'
               '  boundingObject Cylinder { height 0.09 radius 0.037 }\n  physics Physics { density -1 mass 0.01 }\n}\n'
               % (f(x), f(y), f(top + 0.045 + 0.001), g.col_app((0.95, 0.95, 0.95), 0.5)))
    x, y = at(it['plate'])  # 종이 접시 지름 17 cm (추정)
    out.append('DEF PLATE Solid {\n  translation %s %s %s\n  name "plate"\n  children [ Shape { appearance %s geometry Cylinder { height 0.012 radius 0.085 subdivision 32 } } ]\n'
               '  boundingObject Cylinder { height 0.012 radius 0.085 }\n  physics Physics { density -1 mass 0.015 }\n}\n'
               % (f(x), f(y), f(top + 0.006 + 0.001), g.col_app((0.96, 0.96, 0.96), 0.5)))
    ch = it['chopsticks']   # 종이 포장 젓가락 22 cm (추정), 빨강·흰 포장
    x, y = at(ch)
    out.append('DEF CHOPSTICKS Solid {\n  translation %s %s %s\n  rotation 0 0 1 %s\n  name "chopsticks"\n  children [ Shape { appearance %s geometry Box { size 0.22 0.025 0.008 } } ]\n'
               '  boundingObject Box { size 0.22 0.025 0.008 }\n  physics Physics { density -1 mass 0.01 }\n}\n'
               % (f(x), f(y), f(top + 0.004 + 0.001), f(h['yaw'] + ch['yaw']), g.col_app((0.85, 0.2, 0.2), 0.6)))
    return ''.join(out)


def main():
    L = json.load(open(os.path.join(SRC, 'layout_1214.json')))
    fr = Frame(L['limo_start'])
    H, T, W = fr.pose(L['holder']), fr.pose(L['table']), L['walls_inner']
    cx, cy = fr.pt((W['near_x'] + W['far_x']) / 2, (W['left_y'] + W['right_y']) / 2)
    fs = max(W['far_x'] - W['near_x'], W['left_y'] - W['right_y']) + 4.0
    cam = L['photo_camera']   # 사진을 찍은 카메라 자세 (사진에서 푼 그대로) -> 월드를 열면 사진과 같은 구도
    camx, camy = fr.pt(cam['x'], cam['y'])
    Rz = rot_mat((0, 0, 1), -fr.a0)
    Rc = rot_mat(cam['axis'], cam['angle'])
    ax = axis_angle([[sum(Rz[i][k] * Rc[k][j] for k in range(3)) for j in range(3)] for i in range(3)])
    s = []
    s.append('#VRML_SIM R2025a utf8\n# GENERATED by scripts/gen_room_1214.py (12/14 시연장 배치, 사진에서 계산) - do not edit, change room_1214/layout_1214.json and run it again.\n')
    s.append('EXTERNPROTO "../protos/LimoOmx.proto"\nEXTERNPROTO "../protos/OmxFArm.proto"\n')
    s.append('WorldInfo {\n  basicTimeStep 10\n  contactProperties [\n    ContactProperties { material1 "wheel" material2 "default" '
             'coulombFriction 1.0 forceDependentSlip 0.01 bounce 0 }\n  ]\n}\n')
    s.append('Viewpoint {\n  orientation %s %s %s %s\n  position %s %s %s\n  fieldOfView 1.0\n}\n' % (*map(f, ax), f(camx), f(camy), f(cam['z'])))
    s.append('Background { skyColor [0.85 0.86 0.88] }\nDirectionalLight { direction -0.3 -0.2 -1 intensity 1.0 castShadows TRUE }\n')
    s.append('PointLight { location %s %s 2.6 intensity 0.8 radius 12 attenuation 0 0 0.05 }\n' % (f(cx), f(cy)))
    s.append('Solid {\n  translation %s %s 0\n  name "floor"\n  children [ Shape { appearance %s geometry Plane { size %s %s } } ]\n'
             '  boundingObject Plane { size %s %s }\n}\n' % (f(cx), f(cy), g.tex_app('floor.jpg', (fs / 2.0, fs / 2.0), 0.35), f(fs), f(fs), f(fs), f(fs)))
    s.append('DEF LIMO LimoOmx {\n  translation 0 0 0.145\n  name "LIMO"\n  selfCollision TRUE\n'
             '  controller "<extern>"\n  armMount 0 0 0.06\n  armSlot [ OmxFArm { } ]\n}\n')
    s.append(walls(fr, W))
    # 사진: 식기함 = 검은 상자 (윗면·옆면 검정), 다리 종이컵 / 식탁 = 검은 윗면 + 흰 스커트, 다리 흰 종이컵
    s.append(g.board('HOLDER', 'holder', H, (0.08, 0.08, 0.09), ('cup', (0.93, 0.93, 0.93)), skirt=(0.06, 0.06, 0.07)))
    s.append(g.board('TABLE', 'table1', T, (0.08, 0.08, 0.09), ('cup', (0.93, 0.93, 0.93)), skirt=(0.93, 0.93, 0.92)))
    s.append(items(H, L['items_on_holder']))
    open(OUT, 'w').write(''.join(s))
    r = lambda p: '(%.2f, %.2f, %.1f°)' % (p['x'], p['y'], math.degrees(p['yaw']))  # noqa: E731
    print('wrote', OUT)
    print('월드 좌표 (LIMO 출발 = 원점): 식기함', r(H), '식탁', r(T))
    for name, (a, b) in (('벽 모서리 왼앞', (W['far_x'], W['left_y'])), ('오른앞', (W['far_x'], W['right_y'])),
                         ('오른뒤', (W['near_x'], W['right_y'])), ('왼뒤', (W['near_x'], W['left_y']))):
        print('  %s (%.2f, %.2f)' % ((name,) + fr.pt(a, b)))


if __name__ == '__main__':
    main()
