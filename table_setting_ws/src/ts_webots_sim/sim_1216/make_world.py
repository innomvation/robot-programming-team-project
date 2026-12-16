#!/usr/bin/env python3
"""[시뮬 전용] 12/16 실물 성공 배치 (furniture_map_1216.yaml) 그대로의 Webots 월드를 만든다.

  make_world.py 원본.wbt 출력.wbt 가구지도.yaml [--gui]

- Webots 세상 틀 = map 틀 (sim_truth_localizer 와 같은 가정). 가구 자리는 지도 파일의 map_x·map_y·map_yaw, 크기는 w·h.
- LIMO 는 지도의 home_in_map (출발 자리) 에 둔다.
- 12/04 시연장 울타리·꼬깔콘은 뺀다 (12/16 실물 방에는 없음). 바닥·벽 그림은 room_1204_swap 처럼 floor.jpg·fence.jpg.
- 벽 = 실물 SLAM 지도 room_1214b (데스크탑 ~/maps/remap_1214b) 의 벽 칸, 실제 크기. 가구 덩어리로 map 틀에 맞춤 (1b 설명).
  room_1216b·room_1215c 는 못 씀 (1216b 없음, 1215c 는 가구 배치가 달라 맞출 수 없음). 마킹 칸 = 가구 자리 바닥 테이프
- 식기함 위에 접시·컵·젓가락 (DEF ITEM_PLATE·ITEM_CUP·ITEM_CHOPSTICKS) 을 둔다. 물리 없음 (감독이 자리만 옮김).
- 가구 높이는 raise_furniture.py 가 따로 바꾼다 (식기함 16.7 cm, 식탁 16.2 cm, 11/23 실측).
"""
import math
import re
import sys

import yaml

src, dst, fmap = sys.argv[1:4]
gui = '--gui' in sys.argv
s = open(src).read()
M = yaml.safe_load(open(fmap))
F = {f['id']: f for f in M['furniture']}
home = M['home_in_map']

# 1) 울타리·꼬깔콘 (이름 없는 Solid { ... name "fence_..." / "cone_..." }) 를 뺀다
out, i = [], 0
for m in re.finditer(r'^Solid \{\n.*?^\}\n', s, flags=re.S | re.M):
    blk = m.group(0)
    if re.search(r'name "(fence|cone)', blk):
        out.append(s[i:m.start()])
        i = m.end()
out.append(s[i:])
s = ''.join(out)


def set_pose(s, name, x, y, yaw, z=None):
    a = s.index('DEF %s ' % name)
    b = s.index('\n}', a)
    t = s[a:b]
    t, n1 = re.subn(r'translation [-\d.e]+ [-\d.e]+ ([-\d.e]+)', lambda m: 'translation %.4f %.4f %s' % (x, y, m.group(1) if z is None else '%.4f' % z), t, count=1)
    if 'rotation' in t.split('children')[0]:
        t, n2 = re.subn(r'rotation [-\d.e]+ [-\d.e]+ [-\d.e]+ [-\d.e]+', 'rotation 0 0 1 %.4f' % yaw, t, count=1)
    else:
        t, n2 = re.subn(r'(translation [^\n]+\n)', r'\1  rotation 0 0 1 %.4f\n' % yaw, t, count=1)
    assert n1 == 1 and n2 == 1, (name, n1, n2)
    return s[:a] + t + s[b:]


s = set_pose(s, 'LIMO', home[0], home[1], home[2])
s = set_pose(s, 'HOLDER', F['holder']['map_x'], F['holder']['map_y'], F['holder']['map_yaw'])
s = set_pose(s, 'TABLE', F['table1']['map_x'], F['table1']['map_y'], F['table1']['map_yaw'])
# 크기 확인 (지도 w×h 와 월드 상판이 같아야 함)
for name, fid in (('HOLDER', 'holder'), ('TABLE', 'table1')):
    a = s.index('DEF %s ' % name)
    sz = re.search(r'Box \{ size ([\d.]+) ([\d.]+) 0\.02', s[a:]).groups()
    assert abs(float(sz[0]) - F[fid]['w']) < 1e-6 and abs(float(sz[1]) - F[fid]['h']) < 1e-6, (name, sz, F[fid]['w'], F[fid]['h'])

# 1b) 벽 = 실물 SLAM 지도 room_1214b 의 벽 칸 (walls_1214b/make_walls.py 가 만든 walls_1214b.json, map 틀, 높이 0.5)
#     맞춤: 지도의 식기함·식탁 덩어리 두 개를 furniture_map_1216 자리에 강체로 맞춤 (21.0°, 가구마다 0.09 m)
#     뺀 것: 가구 자국, 식탁 옆 다른 LIMO (1.1, -1.8), 다른 팀이 쓰던 반쪽을 가린 검은 판 → 그쪽 (오른쪽 아래) 은 열어 둠
import json, os
WJ = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'walls_1214b', 'walls_1214b.json')))
wall_txt = ''
for k, w in enumerate(WJ):
    box = 'Box { size %.3f %.3f 0.5 }' % (w['sx'], w['sy'])
    wall_txt += ('Solid {\n  translation %.4f %.4f 0.25\n  rotation 0 0 1 %.4f\n  name "wall_%d"\n'
                 '  children [ Shape { appearance PBRAppearance { baseColorMap ImageTexture { url [ "../textures/room_1204/fence.jpg" ] } roughness 0.75 metalness 0'
                 ' textureTransform TextureTransform { scale %.2f 2 } } geometry %s } ]\n'
                 '  boundingObject %s\n}\n') % (w['x'], w['y'], w['yaw'], k, max(1.0, max(w['sx'], w['sy']) / 0.3), box, box)
# 마킹 칸 = 가구 놓을 자리 바닥 테이프 (live_layout.py 자홍 상자와 같은 자리·크기). 충돌 없음, 두께 2 mm
for fid in ('holder', 'table1'):
    f = F[fid]
    for nm, (lx, ly, sx, sy) in {'a': (0, f['h'] / 2, f['w'] + 0.04, 0.03), 'b': (0, -f['h'] / 2, f['w'] + 0.04, 0.03),
                                 'c': (f['w'] / 2, 0, 0.03, f['h'] + 0.04), 'd': (-f['w'] / 2, 0, 0.03, f['h'] + 0.04)}.items():
        c, sn = math.cos(f['map_yaw']), math.sin(f['map_yaw'])
        wall_txt += ('Solid {\n  translation %.4f %.4f 0.001\n  rotation 0 0 1 %.4f\n  name "mark_%s_%s"\n'
                     '  children [ Shape { appearance PBRAppearance { baseColor 1 0 1 roughness 1 metalness 0 } geometry Box { size %.3f %.3f 0.002 } } ]\n}\n'
                     ) % (f['map_x'] + c * lx - sn * ly, f['map_y'] + sn * lx + c * ly, f['map_yaw'], fid, nm, sx, sy)
a = s.index('DEF HOLDER ')
s = s[:a] + wall_txt + s[a:]

# 2) 바닥을 방 가운데로, 위 카메라도
cx, cy = 0.6, -0.4
s = re.sub(r'translation 3\.346 -0\.881 0\n  name "floor"', 'translation %.3f %.3f 0\n  name "floor"' % (cx, cy), s)
s = re.sub(r'PointLight \{ location [-\d.]+ [-\d.]+', 'PointLight { location %.3f %.3f' % (cx, cy), s)
s = re.sub(r'Camera \{ translation [-\d.]+ [-\d.]+ [-\d.]+', 'Camera { translation %.3f %.3f 3.6' % (cx, cy), s)
# 바닥·벽 모양 = 유하민 room_1204_swap 월드 (PR #83) 와 같은 그림: 바닥 floor.jpg (원본 그대로 둠), 벽 상자에 fence.jpg.
#   그 월드의 가구 모델 (검은 윗면·스커트, 파란 다리 컵 / 흰 다리) 은 원본 gen_room_1204 와 같아서 이미 들어 있음.
#   그 월드의 12/04 울타리 자리·식탁 자리는 안 씀 (오늘 방과 다름) — 벽 자리는 room_1214b 지도, 가구 자리는 furniture_map_1216.
if gui:
    s = re.sub(r'Viewpoint \{.*?\n\}', 'Viewpoint {\n  orientation -0.38 0.38 0.84 1.74\n  position %.3f %.3f 4.6\n}' % (cx + 0.2, cy - 3.6), s, count=1, flags=re.S)

# 3) 식기함 위 물건 (식기함 틀: 판 윗면 0.167). 쥐는 쪽 = LIMO 가 서는 ① 옆면 (식기함 -y 쪽, holder_s1)
H = F['holder']
hc, hs = math.cos(H['map_yaw']), math.sin(H['map_yaw'])


def on_holder(lx, ly):
    return H['map_x'] + hc * lx - hs * ly, H['map_y'] + hs * lx + hc * ly


TOP = 0.167
items = {
    'PLATE': ((-0.15, -0.08), 'Pose { translation 0 0 0.008 children [ Shape { appearance PBRAppearance { baseColor 0.95 0.95 0.93 roughness 0.3 metalness 0 } geometry Cylinder { height 0.016 radius 0.09 subdivision 32 } } ] }'),
    'CUP': ((0.05, -0.08), 'Pose { translation 0 0 0.045 children [ Shape { appearance PBRAppearance { baseColor 0.95 0.75 0.2 roughness 0.5 metalness 0 } geometry Cylinder { height 0.09 radius 0.035 subdivision 24 } } ] }'),
    'CHOPSTICKS': ((0.2, -0.08), 'Pose { translation 0 0.01 0.005 children [ Shape { appearance PBRAppearance { baseColor 0.55 0.3 0.1 roughness 0.6 metalness 0 } geometry Box { size 0.006 0.21 0.008 } } ] } '
                   'Pose { translation 0 -0.01 0.005 children [ Shape { appearance PBRAppearance { baseColor 0.55 0.3 0.1 roughness 0.6 metalness 0 } geometry Box { size 0.006 0.21 0.008 } } ] }'),
}
add = []
for k, ((lx, ly), shape) in items.items():
    x, y = on_holder(lx, ly)
    add.append('DEF ITEM_%s Solid {\n  translation %.4f %.4f %.4f\n  rotation 0 0 1 %.4f\n  name "item_%s"\n  children [ %s ]\n}\n'
               % (k, x, y, TOP, H['map_yaw'], k.lower(), shape))
s = s.replace('Robot {\n  name "ts_demo_sup"', ''.join(add) + 'Robot {\n  name "ts_demo_sup"')
s = s.replace('# GENERATED by scripts/gen_room_1204.py', '# GENERATED by sim_1216/make_world.py (furniture_map_1216) from gen_room_1204.py')
open(dst, 'w').write(s)
print('벽 상자 %d 개 (room_1214b 지도), 마킹 칸 2 개' % len(WJ))
print('월드: LIMO (%.3f, %.3f, %.1f°), 식기함 (%.3f, %.3f, %.1f°), 식탁1 (%.3f, %.3f, %.1f°)' % (
    home[0], home[1], math.degrees(home[2]), H['map_x'], H['map_y'], math.degrees(H['map_yaw']),
    F['table1']['map_x'], F['table1']['map_y'], math.degrees(F['table1']['map_yaw'])))
