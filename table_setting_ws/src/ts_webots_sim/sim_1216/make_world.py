#!/usr/bin/env python3
"""[시뮬 전용] 12/16 실물 성공 배치 (furniture_map_1216.yaml) 그대로의 Webots 월드를 만든다.

  make_world.py 원본.wbt 출력.wbt 가구지도.yaml [--gui]

- Webots 세상 틀 = map 틀 (sim_truth_localizer 와 같은 가정). 가구 자리는 지도 파일의 map_x·map_y·map_yaw, 크기는 w·h.
- LIMO 는 지도의 home_in_map (출발 자리) 에 둔다.
- 12/04 시연장 울타리·꼬깔콘은 뺀다 (12/16 실물 방에는 없음).
- 벽 4 개 = origin/feature/sim-room-1214 의 room_1214.wbt (12/14 시연장 사진 기반, 데스크탑에 있는 유일한 벽 있는 월드).
  그 월드는 LIMO 출발 자리가 원점이므로, 벽을 '출발 자리 틀' 로 보고 furniture_map_1216 home_in_map 으로 옮긴다.
  (가정: 12/16 출발 자리가 12/14 출발 자리와 방 안에서 같은 곳. room_1216b 지도가 저장소에 없어 벽을 지도에서 못 뽑음)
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

# 1b) 벽 (room_1214.wbt 값 그대로: 출발 자리 틀 x, y, yaw, 길이 x 두께, 높이 0.4)
WALLS = [('wall_far', 4.9342, 0.1985, 0.05, 5.05), ('wall_near', -2.0888, 0.0299, 0.05, 5.05),
         ('wall_left', 1.3627, 2.6135, 7.075, 0.05), ('wall_right', 1.4827, -2.3851, 7.075, 0.05)]
WYAW = 0.024
hc0, hs0 = math.cos(home[2]), math.sin(home[2])
wall_txt = ''
for nm, lx, ly, sx, sy in WALLS:
    x, y = home[0] + hc0 * lx - hs0 * ly, home[1] + hs0 * lx + hc0 * ly
    box = 'Box { size %.3f %.3f 0.4 }' % (sx, sy)
    wall_txt += ('Solid {\n  translation %.4f %.4f 0.2\n  rotation 0 0 1 %.4f\n  name "%s"\n'
                 '  children [ Shape { appearance PBRAppearance { baseColor 0.8 0.8 0.78 roughness 0.9 metalness 0 } geometry %s } ]\n'
                 '  boundingObject %s\n}\n') % (x, y, home[2] + WYAW, nm, box, box)
a = s.index('DEF HOLDER ')
s = s[:a] + wall_txt + s[a:]

# 2) 바닥을 새 배치 가운데로, 위 카메라도
cx = home[0] + hc0 * 1.4227 - hs0 * 0.1142     # 바닥 가운데 = room_1214.wbt 바닥 자리 (벽 가운데)
cy = home[1] + hs0 * 1.4227 + hc0 * 0.1142
s = re.sub(r'(name "floor"[^\n]*\n)', r'\1', s)
s = re.sub(r'translation 3\.346 -0\.881 0\n  name "floor"', 'translation %.3f %.3f 0\n  name "floor"' % (cx, cy), s)
s = re.sub(r'PointLight \{ location [-\d.]+ [-\d.]+', 'PointLight { location %.3f %.3f' % (cx, cy), s)
s = re.sub(r'Camera \{ translation [-\d.]+ [-\d.]+ [-\d.]+', 'Camera { translation %.3f %.3f 3.6' % (cx, cy), s)
# Webots 실행기가 월드를 /tmp 로 복사해 상대 경로 바닥 그림을 못 찾는다 (분홍 MISSING TEXTURE) → 무늬 없는 바닥색
s = re.sub(r'baseColorMap ImageTexture \{ url \[ "\.\./textures/room_1204/floor\.jpg" \] \} roughness 0\.35 metalness 0 textureTransform TextureTransform \{ scale [\d.]+ [\d.]+ \}',
           'baseColor 0.72 0.68 0.62 roughness 0.5 metalness 0', s)
if gui:   # 화면 보기: 가구·LIMO 가 한 화면에 (남쪽 위에서 비스듬히 내려봄), 따라가지 않음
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
print('벽 4 개 (room_1214.wbt, 출발 자리 틀)')
print('월드: LIMO (%.3f, %.3f, %.1f°), 식기함 (%.3f, %.3f, %.1f°), 식탁1 (%.3f, %.3f, %.1f°)' % (
    home[0], home[1], math.degrees(home[2]), H['map_x'], H['map_y'], math.degrees(H['map_yaw']),
    F['table1']['map_x'], F['table1']['map_y'], math.degrees(F['table1']['map_yaw'])))
