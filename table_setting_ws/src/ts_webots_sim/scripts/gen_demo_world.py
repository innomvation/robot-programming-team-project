#!/usr/bin/env python3
"""Webots 실행기 시연 월드 만들기 -> worlds/generated/limo_demo_runner.wbt

  python3 gen_demo_world.py [--out 경로]

LIMO + OMX-F, 식기함(DEF HOLDER), 식탁(DEF TABLE), 식기함 위 물건 4 개(DEF ITEM_plate ...), 지나가는 사람 2 명(DEF PERSON1/2),
에피소드 감독(supervisor) 로봇 'ts_demo_sup' (controller <extern>, demo_sim_supervisor.py 가 webots-controller 로 붙음).
가구·물건·사람 자리는 에피소드마다 감독이 옮긴다 (여기 값은 처음 자리일 뿐).
가구: 상판 + 옆면(스커트, 바닥 위 0.09 m 부터) + 종이컵 다리 4 개. 물건·사람은 물리 없음 (감독이 움직임).
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import demo_sim_common as C  # noqa: E402

PKG = os.path.abspath(os.path.join(HERE, '..'))


def app(rgb, rough=0.9):
    return 'PBRAppearance { baseColor %.3f %.3f %.3f roughness %.2f metalness 0 }' % (rgb[0], rgb[1], rgb[2], rough)


def furniture(def_, name, spec, pose, top_rgb, skirt_rgb):
    (tx, ty), tz = spec['top'], spec['top_z']
    (sx, sy), z0 = spec['skirt'], spec['skirt_z0']
    bz = tz - C.BOARD_T
    lx, ly = spec['legs'][0] / 2, spec['legs'][1] / 2
    shapes, bounds = [], []
    shapes.append('Pose { translation 0 0 %.4f children [ Shape { appearance %s geometry Box { size %.3f %.3f %.3f } } ] }' % (
        bz + C.BOARD_T / 2, app(top_rgb), tx, ty, C.BOARD_T))
    shapes.append('Pose { translation 0 0 %.4f children [ Shape { appearance %s geometry Box { size %.3f %.3f %.3f } } ] }' % (
        (z0 + bz) / 2, app(skirt_rgb), sx, sy, bz - z0))
    bounds.append('Pose { translation 0 0 %.4f children [ Box { size %.3f %.3f %.3f } ] }' % ((z0 + tz) / 2, tx, ty, tz - z0))
    for i, (x, y) in enumerate(((lx, ly), (-lx, ly), (-lx, -ly), (lx, -ly))):
        # 엎은 종이컵 (아래 넓고 위 좁음): 원뿔대를 원기둥 3 단으로. 색은 감독이 에피소드마다 바꿈 (DEF <가구>_LEG<i>)
        col = C.LEG_COLORS[i % len(C.LEG_COLORS)]
        mat = 'DEF %s_LEG%d PBRAppearance { baseColor %.3f %.3f %.3f roughness 0.8 metalness 0 }' % (def_, i, col[0], col[1], col[2])
        for j in range(3):
            r = C.LEG_R + (C.LEG_R_TOP - C.LEG_R) * (j + 0.5) / 3
            shapes.append('Pose { translation %.4f %.4f %.4f children [ Shape { appearance %s geometry Cylinder { radius %.4f height %.4f } } ] }' % (
                x, y, C.LEG_H * (j + 0.5) / 3, mat if j == 0 else 'USE %s_LEG%d' % (def_, i), r, C.LEG_H / 3))
        bounds.append('Pose { translation %.4f %.4f %.4f children [ Cylinder { radius %.3f height %.3f } ] }' % (
            x, y, C.LEG_H / 2, (C.LEG_R + C.LEG_R_TOP) / 2, C.LEG_H))
    return '''DEF %s Solid {
  translation %.3f %.3f 0
  rotation 0 0 1 %.4f
  name "%s"
  children [
    %s
  ]
  boundingObject Group { children [
    %s
  ] }
}
''' % (def_, pose[0], pose[1], pose[2], name, '\n    '.join(shapes), '\n    '.join(bounds))


def item(name, xy, z):
    w = app((0.97, 0.97, 0.97), 0.5)
    if name == 'plate':
        g = 'Pose { children [ Shape { appearance %s geometry Cylinder { radius 0.070 height 0.012 } } ] }' % w
    elif name == 'cup':
        g = ('Pose { translation 0 0 -0.023 children [ Shape { appearance %s geometry Cylinder { radius 0.031 height 0.046 } } ] }\n'
             '    Pose { translation 0 0 0.023 children [ Shape { appearance %s geometry Cylinder { radius 0.035 height 0.046 } } ] }') % (w, w)
    elif name == 'spoon':
        # 숟가락 머리(동그란 쪽) = 자기 틀 +x (놓는 yaw 가 머리 방향), 손잡이 = -x
        g = ('Pose { translation -0.03 0 0 children [ Shape { appearance %s geometry Box { size 0.12 0.014 0.006 } } ] }\n'
             '    Pose { translation 0.055 0 0 children [ Shape { appearance %s geometry Cylinder { radius 0.02 height 0.008 } } ] }') % (
            app((0.75, 0.75, 0.8), 0.3), app((0.75, 0.75, 0.8), 0.3))
    else:
        g = ('Pose { translation 0 0.008 0 children [ Shape { appearance %s geometry Box { size 0.20 0.007 0.007 } } ] }\n'
             '    Pose { translation 0 -0.008 0 children [ Shape { appearance %s geometry Box { size 0.20 0.007 0.007 } } ] }') % (
            app((0.6, 0.4, 0.2)), app((0.6, 0.4, 0.2)))
    return '''DEF ITEM_%s Solid {
  translation %.3f %.3f %.3f
  name "item_%s"
  children [
    %s
  ]
}
''' % (name, xy[0], xy[1], z, name, g)


def clutter(name, xy):
    kind, (sx, sy, h) = C.CLUTTER[name]
    col = {'solid6040': (0.15, 0.15, 0.17), 'cabinet': (0.55, 0.45, 0.35), 'case4535': (0.06, 0.06, 0.07), 'tb_black': (0.05, 0.05, 0.06), 'bench': (0.20, 0.50, 0.25),
           'wall_back': (0.85, 0.85, 0.82), 'wall_l': (0.85, 0.85, 0.82), 'wall_r': (0.85, 0.85, 0.82)}.get(name, (0.35, 0.38, 0.42))
    sh, bo = [], []
    if kind == 'box':
        sh.append('Pose { translation 0 0 %.3f children [ Shape { appearance %s geometry Box { size %.3f %.3f %.3f } } ] }' % (h / 2, app(col), sx, sy, h))
        bo.append('Pose { translation 0 0 %.3f children [ Box { size %.3f %.3f %.3f } ] }' % (h / 2, sx, sy, h))
    elif kind in ('chair', 'stool'):
        legs = [(sx / 2 - 0.02, sy / 2 - 0.02), (-sx / 2 + 0.02, sy / 2 - 0.02), (-sx / 2 + 0.02, -sy / 2 + 0.02), (sx / 2 - 0.02, -sy / 2 + 0.02)]
        if kind == 'stool':
            legs = [(0.13 * math.cos(a), 0.13 * math.sin(a)) for a in (0.0, 2.094, 4.189)]
        for x, y in legs:
            sh.append('Pose { translation %.3f %.3f %.3f children [ Shape { appearance %s geometry Cylinder { radius 0.015 height %.3f } } ] }' % (x, y, h / 2, app((0.2, 0.2, 0.2)), h))
            bo.append('Pose { translation %.3f %.3f %.3f children [ Cylinder { radius 0.015 height %.3f } ] }' % (x, y, h / 2, h))
        seat = 'Box { size %.3f %.3f 0.03 }' % (sx, sy) if kind == 'chair' else 'Cylinder { radius %.3f height 0.03 }' % (sx / 2)
        sh.append('Pose { translation 0 0 %.3f children [ Shape { appearance %s geometry %s } ] }' % (h, app((0.6, 0.2, 0.2)), seat))
        if kind == 'chair':
            sh.append('Pose { translation %.3f 0 %.3f children [ Shape { appearance %s geometry Box { size 0.03 %.3f 0.4 } } ] }' % (-sx / 2, h + 0.2, app((0.6, 0.2, 0.2)), sy))
    elif kind == 'bin':
        sh.append('Pose { translation 0 0 %.3f children [ Shape { appearance %s geometry Cylinder { radius %.3f height %.3f } } ] }' % (h / 2, app((0.3, 0.5, 0.3)), sx / 2, h))
        bo.append('Pose { translation 0 0 %.3f children [ Cylinder { radius %.3f height %.3f } ] }' % (h / 2, sx / 2, h))
    else:   # backpack: 불규칙 (몸통 + 앞주머니 + 비스듬한 윗부분)
        parts = [((0, 0, 0.17), (0.30, 0.20, 0.34)), ((0.06, 0.13, 0.12), (0.18, 0.08, 0.20)), ((-0.03, -0.02, 0.37), (0.24, 0.16, 0.10))]
        for (x, y, z), (a, b, c) in parts:
            sh.append('Pose { translation %.3f %.3f %.3f rotation 0 0 1 0.3 children [ Shape { appearance %s geometry Box { size %.3f %.3f %.3f } } ] }' % (x, y, z, app((0.2, 0.3, 0.6)), a, b, c))
            bo.append('Pose { translation %.3f %.3f %.3f rotation 0 0 1 0.3 children [ Box { size %.3f %.3f %.3f } ] }' % (x, y, z, a, b, c))
    return '''DEF CLUTTER_%s Solid {
  translation %.2f %.2f 0
  name "clutter_%s"
  children [
    %s
  ]
  boundingObject Group { children [ %s ] }
}
''' % (name, xy[0], xy[1], name, '\n    '.join(sh), ' '.join(bo))


PED_PROTO = 'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/humans/pedestrian/protos/Pedestrian.proto'
PED_Z = 1.27       # Pedestrian 원점 = 엉덩이 높이 (proto 기본 translation 0 0 1.27)


def person(k, xy):
    """[시뮬 전용] 방해하는 사람 = Webots 기본 Pedestrian (리드 11/22: 눈에 띄게, 밝은 옷). 컨트롤러 없음 - 감독이 옮기고 다리·팔 각도를 흔든다
    (controllerArgs 가 비어 있으면 proto 가 관절 없는 굳은 몸이 되므로 아무 인자 하나를 넣음). 라이다는 그린 모양을 보므로 다리가 점으로 잡힌다."""
    shirt = (1.0, 0.45, 0.0) if k == 1 else (1.0, 0.1, 0.6)
    return '''DEF PERSON%d Pedestrian {
  translation %.2f %.2f %.2f
  name "person%d"
  controller "<none>"
  controllerArgs [ "--animated-by-supervisor" ]
  shirtColor %.2f %.2f %.2f
  pantsColor 0.1 0.15 0.5
  shoesColor 0.95 0.95 0.95
}
''' % (k, xy[0], xy[1], PED_Z, k, *shirt)


def look_at(eye, tgt):
    """Webots Viewpoint (카메라는 -z 를 보고 y 가 위가 아니라, R2025a 는 x 앞·z 위 틀): eye 에서 tgt 를 보는 축-각."""
    fx, fy, fz = tgt[0] - eye[0], tgt[1] - eye[1], tgt[2] - eye[2]
    n = math.sqrt(fx * fx + fy * fy + fz * fz)
    f = (fx / n, fy / n, fz / n)
    up = (0.0, 0.0, 1.0)
    l = (up[1] * f[2] - up[2] * f[1], up[2] * f[0] - up[0] * f[2], up[0] * f[1] - up[1] * f[0])
    ln = math.sqrt(sum(v * v for v in l))
    l = tuple(v / ln for v in l)
    u = (f[1] * l[2] - f[2] * l[1], f[2] * l[0] - f[0] * l[2], f[0] * l[1] - f[1] * l[0])
    # 회전 행렬 열 = (x=f, y=l, z=u)
    m = [[f[0], l[0], u[0]], [f[1], l[1], u[1]], [f[2], l[2], u[2]]]
    tr = m[0][0] + m[1][1] + m[2][2]
    ang = math.acos(max(-1.0, min(1.0, (tr - 1) / 2)))
    if abs(ang) < 1e-6:
        return (0, 0, 1, 0)
    ax = (m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])
    an = math.sqrt(sum(v * v for v in ax)) or 1.0
    return (ax[0] / an, ax[1] / an, ax[2] / an, ang)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(PKG, 'worlds', 'generated', 'limo_demo_runner.wbt'))
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    proto = os.path.relpath(os.path.join(PKG, 'protos'), os.path.dirname(out))
    eye, tgt = (0.6, -4.6, 6.6), (0.8, 0.2, 0.0)
    vp = look_at(eye, tgt)
    holder = (1.05, 0.75, math.pi / 2)
    table = (2.3, -1.05, 0.0)
    s = ['#VRML_SIM R2025a utf8',
         '# GENERATED by scripts/gen_demo_world.py - do not edit (Webots 실행기 시연, run_webots_demo.sh)',
         'EXTERNPROTO "%s/LimoOmx.proto"' % proto,
         'EXTERNPROTO "%s/OmxFArm.proto"' % proto,
         'EXTERNPROTO "%s"' % PED_PROTO,
         '''WorldInfo {
  basicTimeStep 10
  contactProperties [
    ContactProperties { material1 "wheel" material2 "default" coulombFriction 1.0 forceDependentSlip 0.01 bounce 0 }
  ]
}''',
         'DEF VIEW Viewpoint {\n  orientation %.4f %.4f %.4f %.4f\n  position %.2f %.2f %.2f\n}' % (vp + eye),
         'Background { skyColor [0.75 0.8 0.85] }',
         'DirectionalLight { direction -0.4 -0.3 -1 intensity 1.1 castShadows FALSE }',
         'DirectionalLight { direction 0.4 0.5 -1 intensity 0.4 }',
         '''Solid {
  children [ Shape { appearance PBRAppearance { baseColor 0.82 0.80 0.76 roughness 1 metalness 0 } geometry Plane { size 14 14 } } ]
  name "floor"
  boundingObject Plane { size 14 14 }
}''',
         # 바닥 격자 (1 m) - 화면에서 거리 감
         ]
    for i in range(-6, 7):
        s.append('Pose { translation %d 0 0.0005 children [ Shape { appearance %s geometry Box { size 0.01 12 0.0005 } } ] }' % (i, app((0.55, 0.55, 0.55))))
        s.append('Pose { translation 0 %d 0.0005 children [ Shape { appearance %s geometry Box { size 12 0.01 0.0005 } } ] }' % (i, app((0.55, 0.55, 0.55))))
    s.append('''DEF LIMO LimoOmx {
  translation 0 0 %.3f
  name "LIMO"
  controller "<extern>"
  armMount 0 0 0.06
  armSlot [ OmxFArm { } ]
}''' % C.LIMO_Z)
    # 실물은 둘 다 검은 우드락 (사진 ~/ts_furniture_data/real/20261123/h040·tbl_now). 영상에서 가르기 쉽게 식탁 윗면만 조금 밝은 검정
    s.append(furniture('HOLDER', 'holder', C.HOLDER, holder, (0.07, 0.07, 0.08), (0.07, 0.07, 0.08)))
    s.append(furniture('TABLE', 'table', C.TABLE, table, (0.16, 0.16, 0.17), (0.07, 0.07, 0.08)))
    for k, it in enumerate(C.ORDER):
        x, y, _ = C.compose(holder, (-0.2 + 0.13 * k, 0.0, 0.0))
        s.append(item(it, (x, y), C.HOLDER['top_z'] + C.ITEMS[it]['half_h']))
    for k, nm in enumerate(C.CLUTTER_ORDER):     # 헷갈리는 물체: 처음에는 바닥 밖 (감독이 배치마다 옮김)
        s.append(clutter(nm, (-9.0, -9.0 + 0.9 * k)))
    s.append(person(1, (9.0, 9.0)))
    s.append(person(2, (9.0, -9.0)))
    s.append('''Robot {
  translation %.2f %.2f %.2f
  rotation %.4f %.4f %.4f %.4f
  children [ Camera { name "rec_cam" width 1280 height 720 fieldOfView 1.0 far 60 } ]   # 녹화·사진용 (감독이 시점에 맞춰 옮김)
  name "ts_demo_sup"
  supervisor TRUE
  controller "<extern>"  # demo_sim_supervisor.py (webots-controller --robot-name=ts_demo_sup)
}''' % (eye + vp[:4] if len(vp) >= 4 else eye + (0, 0, 1, 0)))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write('\n'.join(s) + '\n')
    # 화면 배치 (Webots 가 월드 옆 .<이름>.wbproj 를 읽음, WebotsLauncher 가 임시 사본 옆에 복사): 3D 화면만 크게
    # - 장면 트리(scene tree) 폭 0, 글 편집기·콘솔 창 숨김 (Qt 창 배치 상태의 '보임' 바이트 01 -> 00)
    persp = ('000000ff00000000fd00000002000000010000011c000002eafc0200000001fb0000001400540065007800740045006400690074006f0072'
             '0000000017000002ea0000003f00ffffff00000003000003bb000000d9fc0100000001fb0000001a0043006f006e0073006f006c00650041'
             '006c006c0041006c006c0000000000000003bb0000006900ffffff0000029d000002ea00000001000000020000000100000008fc00000000')
    proj = os.path.join(os.path.dirname(out), '.' + os.path.splitext(os.path.basename(out))[0] + '.wbproj')
    with open(proj, 'w') as f:
        f.write('Webots Project File version R2025a\n'
                'perspectives: %s\n'
                'simulationViewPerspectives: 000000ff000000010000000200000000000004000100000002010000000100\n'
                'sceneTreePerspectives: 000000ff0000000100000003000001e1000000cd000000000100000002010000000200\n'
                'maximizedDockId: -1\ncentralWidgetVisible: 1\northographicViewHeight: 1\ntextFiles: -1\nconsoles: Console:All:All\n' % persp)
    print(out)


if __name__ == '__main__':
    main()
