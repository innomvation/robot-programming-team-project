#!/usr/bin/env python3
"""Write a Webots world from config/environment.yaml, so changing the YAML changes the sim scene.

Scene = worlds/limo_omx_two_seats.wbt (same floor, contact properties, LIMO + OMX-F, probe robot) with the
table, holder(s), chopstick(s) and the arm mount taken from the config.

usage: gen_world.py [--holders 1|2] [--out PATH]
  --holders 1  (default) one holder (11/5 demo)                   -> worlds/generated/limo_omx_env.wbt
  --holders 2  two holders (holder.second_xy) for check_two_seats -> worlds/generated/limo_omx_env_two.wbt
Holder (config holder.B3_type):
  cup  (11-02, real holder) round cup B3_inner_diameter x B4 (static), the target stick DEF CHOP standing in a small
       floor slot B7 from the centre towards the robot (wide side along the arm's radial direction, so the fingers
       press the wide faces), B8 other sticks DEF NB1.. leaning on the far rim (physics, so the probe sees if they move).
       --holders 2 is not supported with the cup (two cups would overlap): it writes the old one-stick holders.
  hole (10-31) one stick per square tube holder.
  stand / tray (11-02 paper-cup demo) solid stand (stand) or open box (tray) B3_tray_length x B3_tray_width x B4
       (static, DEF HOLDER), 3 paper cups mouth down
       in a 2-tier pyramid (DEF CUP1 top, CUP2 bottom near the arm, CUP3 bottom far; positions from scripts/cups.py),
       each cup = 4 stacked cylinders following the taper (no hollow / frustum primitive). Table A6_type box = solid box.
Another config: TS_ENV_CONFIG=/path/to/environment.yaml. Prints the output path.
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import env_config  # noqa: E402

PKG = os.path.abspath(os.path.join(HERE, '..'))
WALL = 0.005            # holder wall / floor plate thickness (sim model)
GRAY = 'PBRAppearance { baseColor 0.7 0.7 0.75 roughness 1 metalness 0 }'
WOOD = 'PBRAppearance { baseColor 0.8 0.6 0.35 roughness 1 metalness 0 }'


def f(v):
    return ('%.5f' % v).rstrip('0').rstrip('.') if abs(v) > 1e-12 else '0'


def holder_solid(defn, name, x, y, c):
    h = c['holder']
    z0 = h['B2_base_height']
    hole = h['B3_hole']
    wall_h = h['B4_height'] - WALL
    off = hole / 2 + WALL / 2
    outer = hole + 2 * WALL
    parts = [((0, 0, WALL / 2), (outer, outer, WALL)),
             ((off, 0, WALL + wall_h / 2), (WALL, outer, wall_h)),
             ((-off, 0, WALL + wall_h / 2), (WALL, outer, wall_h)),
             ((0, off, WALL + wall_h / 2), (hole, WALL, wall_h)),
             ((0, -off, WALL + wall_h / 2), (hole, WALL, wall_h))]
    if z0 > 1e-4:   # holder on a stand: a box from the floor up to B2
        parts.append(((0, 0, -z0 / 2), (0.06, 0.06, z0)))
    vis = '\n'.join('    Pose { translation %s %s %s children [ Shape { appearance %s geometry Box { size %s %s %s } } ] }'
                    % (f(p[0]), f(p[1]), f(p[2]), GRAY, f(s[0]), f(s[1]), f(s[2])) for p, s in parts)
    col = '\n'.join('      Pose { translation %s %s %s children [ Box { size %s %s %s } ] }'
                    % (f(p[0]), f(p[1]), f(p[2]), f(s[0]), f(s[1]), f(s[2])) for p, s in parts)
    return ('DEF %s Solid {\n  translation %s %s %s\n  name "%s"\n  children [\n%s\n  ]\n'
            '  boundingObject Group {\n    children [\n%s\n    ]\n  }\n}\n' % (defn, f(x), f(y), f(z0), name, vis, col))


def chop_solid(defn, name, x, y, c, d, z=None, rot=None, square=True):
    """A chopstick box: local x = wide side (C2_width), y = thin side (C2_thickness), z = long axis.
    square=True keeps the 10-31 square section (C2_width x C2_width) for the hole holder."""
    s = c['chopstick']
    w, L = s['C2_width'], s['C1_length']
    t = w if square else d['stick_thick']
    r = rot or (0, 0, 1, 0)
    return ('DEF %s Solid {\n  translation %s %s %s\n  rotation %s %s %s %s\n  name "%s"\n  contactMaterial "chopstick"\n'
            '  children [ Shape { appearance %s geometry Box { size %s %s %s } } ]\n'
            '  boundingObject Box { size %s %s %s }\n  physics Physics { density -1 mass %s }\n}\n'
            % (defn, f(x), f(y), f(d['stick_center_z'] if z is None else z), *(f(v) for v in r), name, WOOD,
               f(w), f(t), f(L), f(w), f(t), f(L), f(s['C4_mass'])))


CUP_SEGMENTS = 24                 # wall = ring of boxes (no hollow cylinder primitive), one every 15 deg
SLOT_H, SLOT_GAP, SLOT_WALL = 0.02, 0.0004, 0.002   # target slot in the cup floor (sim stand-in, see README)
NB_LEAN_DEG = 12.0                # other sticks lean on the far rim at this angle from vertical
NB_AZ_DEG = (30, -30, 75, -75, 0, 50, -50)          # their azimuths from the far side (first B8 are used)


def cup_parts(c, d):
    """[(translation, size, yaw)] of the cup boxes in the cup frame (centre of the cup bottom)."""
    h = c['holder']
    ri, wall, fl, hh = d['cup_inner_r'], h['B3_wall'], d['holder_plate'], h['B4_height']
    rm = ri + wall / 2
    chord = 2 * (ri + wall) * math.tan(math.pi / CUP_SEGMENTS)
    parts = []
    for i in range(CUP_SEGMENTS):
        a = 2 * math.pi * i / CUP_SEGMENTS
        parts.append(((rm * math.cos(a), rm * math.sin(a), hh / 2), (wall, chord, hh), a))
    # target slot: four thin walls around the stick bottom (inside length x width = stick + SLOT_GAP)
    tx, ty = d['holders'][0][0] - d['cup_xy'][0], d['holders'][0][1] - d['cup_xy'][1]
    yaw = d['target_width_yaw']
    iw, it = d['stick_width'] + SLOT_GAP, d['stick_thick'] + SLOT_GAP
    ca, sa = math.cos(yaw), math.sin(yaw)
    for lx, ly, sx, sy in (((iw + SLOT_WALL) / 2, 0, SLOT_WALL, it + 2 * SLOT_WALL),
                           (-(iw + SLOT_WALL) / 2, 0, SLOT_WALL, it + 2 * SLOT_WALL),
                           (0, (it + SLOT_WALL) / 2, iw, SLOT_WALL), (0, -(it + SLOT_WALL) / 2, iw, SLOT_WALL)):
        parts.append(((tx + ca * lx - sa * ly, ty + sa * lx + ca * ly, fl + SLOT_H / 2), (sx, sy, SLOT_H), yaw))
    return parts


def cup_solid(c, d):
    h = c['holder']
    x, y = d['cup_xy']
    z0 = h['B2_base_height']
    ro, fl = d['cup_outer_r'], d['holder_plate']
    parts = cup_parts(c, d)
    pose = lambda p, sz, a, g: ('Pose { translation %s %s %s rotation 0 0 1 %s children [ %s ] }'
                                % (f(p[0]), f(p[1]), f(p[2]), f(a), g % (f(sz[0]), f(sz[1]), f(sz[2]))))
    vis = ['    Pose { translation 0 0 %s children [ Shape { appearance %s geometry Cylinder { radius %s height %s } } ] }'
           % (f(fl / 2), GRAY, f(ro), f(fl))]
    vis += ['    ' + pose(p, sz, a, 'Shape { appearance %s geometry Box { size %%s %%s %%s } }' % GRAY) for p, sz, a in parts]
    col = ['      Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] }' % (f(fl / 2), f(ro), f(fl))]
    col += ['      ' + pose(p, sz, a, 'Box { size %s %s %s }') for p, sz, a in parts]
    if z0 > 1e-4:   # cup on a stand
        vis.append('    Pose { translation 0 0 %s children [ Shape { appearance %s geometry Box { size 0.1 0.1 %s } } ] }' % (f(-z0 / 2), GRAY, f(z0)))
        col.append('      Pose { translation 0 0 %s children [ Box { size 0.1 0.1 %s } ] }' % (f(-z0 / 2), f(z0)))
    return ('DEF HOLDER Solid {\n  translation %s %s %s\n  name "chopstick_cup"\n  children [\n%s\n  ]\n'
            '  boundingObject Group {\n    children [\n%s\n    ]\n  }\n}\n' % (f(x), f(y), f(z0), '\n'.join(vis), '\n'.join(col)))


def _axis_angle(R):
    """3x3 rotation (rows) -> Webots axis-angle."""
    tr = R[0][0] + R[1][1] + R[2][2]
    ang = math.acos(max(-1.0, min(1.0, (tr - 1) / 2)))
    if ang < 1e-9:
        return (0, 0, 1, 0)
    ax = (R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1])
    n = math.sqrt(sum(v * v for v in ax))
    if n < 1e-9:   # 180 deg
        i = max(range(3), key=lambda j: R[j][j])
        v = [math.sqrt(max(0.0, (R[j][j] + 1) / 2)) for j in range(3)]
        return (v[0], v[1], v[2], ang)
    return (ax[0] / n, ax[1] / n, ax[2] / n, ang)


def cup_sticks(c, d):
    """Target stick (DEF CHOP, upright in the slot) and the other sticks (DEF NB1..) leaning on the far rim."""
    h = c['holder']
    out = []
    tx, ty = d['holders'][0]
    floor = h['B2_base_height'] + d['holder_plate']
    L, t = d['stick_len'], d['stick_thick']
    zc = max(d['stick_top_z'] - L / 2, floor + L / 2 + 0.0005)    # never inside the cup floor
    out.append(chop_solid('CHOP', 'chopstick', tx, ty, c, d, z=zc, rot=(0, 0, 1, d['target_width_yaw']), square=False))
    cx, cy = d['cup_xy']
    far = math.atan2(cy - ty, cx - tx)          # from the target through the cup centre = away from the robot
    ri, rim = d['cup_inner_r'], d['rim_z']
    th = math.radians(NB_LEAN_DEG)
    for j in range(int(h.get('B8_other_sticks') or 0)):
        az = far + math.radians(NB_AZ_DEG[j % len(NB_AZ_DEG)])
        # (radial, z) plane of this azimuth: the stick's lower face rests on the rim's inner edge (ri, rim)
        ar, az_ = math.sin(th), math.cos(th)                    # axis towards the top end
        nr, nz = math.cos(th), -math.sin(th)                    # normal to the outer/lower face
        p0r, p0z = ri - nr * (t / 2 + 0.0005), rim - nz * (t / 2 + 0.0005)
        zb = floor + 0.001 + (d['stick_width'] / 2) * math.sin(th)   # bottom end centre (its low corner above the floor)
        sb = (zb - p0z) / az_
        br = p0r + sb * ar
        mr, mz = br + L / 2 * ar, zb + L / 2 * az_
        ex, ey = math.cos(az), math.sin(az)
        # local axes: x = wide side (tangential), y = thin side (radial-ish normal), z = long axis
        zax = (ar * ex, ar * ey, az_)
        yax = (nr * ex, nr * ey, nz)
        xax = (yax[1] * zax[2] - yax[2] * zax[1], yax[2] * zax[0] - yax[0] * zax[2], yax[0] * zax[1] - yax[1] * zax[0])
        R = [[xax[i], yax[i], zax[i]] for i in range(3)]
        out.append(chop_solid('NB%d' % (j + 1), 'chopstick_other%d' % (j + 1), cx + mr * ex, cy + mr * ey, c, d,
                              z=mz, rot=_axis_angle(R), square=False))
    return out


CUP_SEGMENTS_Z = 4
CUP_LOOK = 'PBRAppearance { baseColor 0.95 0.95 0.92 roughness 1 metalness 0 }'


def tray_solid(c, d):
    import cups as cp
    h = c['holder']
    L, W, hh, t, fl = h['B3_tray_length'], h['B3_tray_width'], h['B4_height'], h['B3_wall'], h['B3_floor']
    if cp.STAND:   # 11-02 real 식기함: solid flat-topped stand, the cups stand on its top
        parts = [((0, 0, hh / 2), (L, W, hh))]
    else:
        parts = [((0, 0, fl / 2), (L, W, fl)),
                 ((L / 2 - t / 2, 0, hh / 2), (t, W, hh)), ((-(L / 2 - t / 2), 0, hh / 2), (t, W, hh)),
                 ((0, W / 2 - t / 2, hh / 2), (L - 2 * t, t, hh)), ((0, -(W / 2 - t / 2), hh / 2), (L - 2 * t, t, hh))]
    vis = '\n'.join('    Pose { translation %s %s %s children [ Shape { appearance %s geometry Box { size %s %s %s } } ] }'
                    % (f(p[0]), f(p[1]), f(p[2]), GRAY, f(z[0]), f(z[1]), f(z[2])) for p, z in parts)
    col = '\n'.join('      Pose { translation %s %s %s children [ Box { size %s %s %s } ] }'
                    % (f(p[0]), f(p[1]), f(p[2]), f(z[0]), f(z[1]), f(z[2])) for p, z in parts)
    x, y = cp.TRAY_C
    return ('DEF HOLDER Solid {\n  translation %s %s %s\n  rotation 0 0 1 %s\n  name "tray"\n  children [\n%s\n  ]\n'
            '  boundingObject Group {\n    children [\n%s\n    ]\n  }\n}\n' % (f(x), f(y), f(h['B2_base_height']), f(cp.TRAY_YAW), vis, col))


def cup_solids(c, d):
    """Paper cups mouth down; Solid origin = centre of the rim (lowest) plane."""
    import cups as cp
    cu = c['cups']
    out = []
    seg = cp.CUP_H / CUP_SEGMENTS_Z
    for kk, (x, y, z) in cp.initial_cups().items():
        geo = []
        for i in range(CUP_SEGMENTS_Z):
            r = cp.cup_d((i + 0.5) * seg) / 2
            geo.append((f((i + 0.5) * seg), f(r), f(seg)))
        vis = '\n'.join('    Pose { translation 0 0 %s rotation 1 0 0 1.5708 children [ Shape { appearance %s geometry Cylinder { radius %s height %s } } ] }'
                        % (zz, CUP_LOOK, r, hgt) for zz, r, hgt in geo)
        vis = vis.replace(' rotation 1 0 0 1.5708', '')
        col = '\n'.join('      Pose { translation 0 0 %s children [ Cylinder { radius %s height %s } ] }' % (zz, r, hgt) for zz, r, hgt in geo)
        out.append('DEF CUP%d Solid {\n  translation %s %s %s\n  name "paper_cup%d"\n  contactMaterial "cup"\n  children [\n%s\n  ]\n'
                   '  boundingObject Group {\n    children [\n%s\n    ]\n  }\n  physics Physics { density -1 mass %s }\n}\n'
                   % (kk, f(x), f(y), f(z + 0.0005), kk, vis, col, f(cu['E4_mass'])))
    return out


def table_solid(c, d):
    t = c['table']
    if d.get('table_type') == 'box':   # 11-02 demo table: a solid box
        return ('DEF TABLE Solid {\n  translation %s %s 0\n  rotation 0 0 1 %s\n  name "table"\n  children [\n'
                '    Pose { translation 0 0 %s children [ Shape { appearance PBRAppearance { baseColor 0.55 0.4 0.25 roughness 1 metalness 0 }'
                ' geometry Box { size %s %s %s } } ] }\n  ]\n'
                '  boundingObject Pose { translation 0 0 %s children [ Box { size %s %s %s } ] }\n}\n'
                % (f(d['table_x']), f(d['table_y']), f(math.radians(d['table_yaw_deg'])), f(t['A1_top_height'] / 2),
                   f(t['A2_depth']), f(t['A2_width']), f(t['A1_top_height']), f(t['A1_top_height'] / 2),
                   f(t['A2_depth']), f(t['A2_width']), f(t['A1_top_height'])))
    top, th = t['A1_top_height'], t['A3_top_thickness']
    dep, wid, r = t['A2_depth'], t['A2_width'], t['leg_radius']
    leg_h = top - th
    # collision top 4 cm thick (a 1 cm slab let the falling 6 mm stick tunnel through at 10 ms), never below the floor
    ct = min(0.04, top - 0.005)
    lx, ly = dep / 2 - r, wid / 2 - r
    legs = [(sx * lx, sy * ly) for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1))]
    leg_vis = ['    Pose { translation %s %s %s children [ %s ] }' % (
        f(x), f(y), f(leg_h / 2), ('DEF LEG Shape { appearance PBRAppearance { baseColor 0.95 0.95 0.95 roughness 1 metalness 0 }'
                                     ' geometry Cylinder { radius %s height %s } }' % (f(r), f(leg_h))) if i == 0 else 'USE LEG')
               for i, (x, y) in enumerate(legs)]
    leg_col = ['      Pose { translation %s %s %s children [ Cylinder { radius %s height %s } ] }'
               % (f(x), f(y), f(leg_h / 2), f(r), f(leg_h)) for x, y in legs]
    return ('DEF TABLE Solid {\n  translation %s %s 0\n  rotation 0 0 1 %s\n  name "table"\n  children [\n'
            '    Pose { translation 0 0 %s children [ Shape { appearance PBRAppearance { baseColor 0.05 0.05 0.05 roughness 1 metalness 0 }'
            ' geometry Box { size %s %s %s } } ] }\n%s\n  ]\n'
            '  boundingObject Group {\n    children [\n      Pose { translation 0 0 %s children [ Box { size %s %s %s } ] }\n%s\n    ]\n  }\n}\n'
            % (f(d['table_x']), f(d['table_y']), f(math.radians(d['table_yaw_deg'])), f(top - th / 2), f(dep), f(wid), f(th),
               '\n'.join(leg_vis), f(top - ct / 2), f(dep), f(wid), f(ct), '\n'.join(leg_col)))


def world(c, holders, out):
    d = c['d']
    rel = os.path.relpath(os.path.join(PKG, 'protos'), os.path.dirname(os.path.abspath(out)))
    hs = d['holders'][:holders]
    if len(hs) < holders:
        raise SystemExit('config has only %d holder position(s)' % len(hs))
    parts = ['#VRML_SIM R2025a utf8\n'
             '# GENERATED by scripts/gen_world.py from %s - do not edit, change the config and run it again.\n'
             'EXTERNPROTO "%s/LimoOmx.proto"\nEXTERNPROTO "%s/OmxFArm.proto"\n' % (
                 os.path.relpath(d['config_path'], PKG), rel, rel),
             """WorldInfo {
  # 10 ms like the original LIMO world: at 4 ms limo_sensors' /odom reported the wrong sign
  basicTimeStep 10
  contactProperties [
    ContactProperties {
      material1 "wheel"
      material2 "default"
      coulombFriction 1.0
      forceDependentSlip 0.01
      bounce 0
    }
    ContactProperties {
      material1 "finger"
      material2 "cup"
      coulombFriction 1.5
      bounce 0
      softCFM 0.0001
    }
    ContactProperties {
      material1 "finger"
      material2 "chopstick"
      coulombFriction 2.0
      bounce 0
      softCFM 0.0001
    }
  ]
}
Viewpoint {
  orientation -0.3 0.3 0.9 1.9
  position 0.6 -1.2 0.9
}
Background { skyColor [0.4 0.6 0.8] }
DirectionalLight { direction -0.5 -0.5 -1 }
Solid {
  children [ Shape { geometry Plane { size 5 5 } } ]
  name "floor"
  boundingObject Plane { size 5 5 }
}
""",
             'DEF LIMO LimoOmx {\n  translation 0 0 %s\n  name "LIMO"\n  selfCollision TRUE\n  controller "<extern>"\n'
             '  armMount %s %s %s   # config D1-D3\n  armSlot [ OmxFArm { cameraBracketExtension %s } ]\n}\n' % (
                 f(d['limo_z']), f(d['mount_x']), f(d['mount_y']), f(d['mount_z']), f(c['robot']['camera_bracket_extension']))]
    if d['holder_type'] in ('tray', 'stand'):
        parts.append(tray_solid(c, d))
        parts.extend(cup_solids(c, d))
    elif d['holder_type'] == 'cup' and holders == 1:
        parts.append(cup_solid(c, d))
        parts.extend(cup_sticks(c, d))
    else:
        # cup type: two cups would overlap -> the old one-stick holders at the target position (B1 + B7) and second_xy
        for i, (x, y) in enumerate(hs):
            sfx = '' if i == 0 else str(i + 1)
            parts.append(holder_solid('HOLDER' + sfx, 'chopstick_holder' + sfx, x, y, c))
            parts.append(chop_solid('CHOP' + sfx, 'chopstick' + sfx, x, y, c, d))
    parts.append(table_solid(c, d))
    parts.append('Robot {\n  name "grasp_probe"\n  supervisor TRUE\n  controller "<extern>"  # started by the check scripts via webots-controller\n}\n')
    return ''.join(parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--holders', type=int, default=1, choices=(1, 2))
    ap.add_argument('--out')
    a = ap.parse_args()
    c = env_config.load()
    out = a.out or os.path.join(PKG, 'worlds', 'generated', 'limo_omx_env%s.wbt' % ('' if a.holders == 1 else '_two'))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    txt = world(c, a.holders, out)
    with open(out, 'w') as fh:
        fh.write(txt)
    for w in c['d']['warnings']:
        print('WARNING: ' + w, file=sys.stderr)
    print(os.path.abspath(out))


if __name__ == '__main__':
    main()
