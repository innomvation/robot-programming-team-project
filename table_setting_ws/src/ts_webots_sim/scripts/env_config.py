#!/usr/bin/env python3
"""Load config/environment.yaml (real measurements, keys = measurement sheet IDs) and derive the numbers the
scripts use (table centre, grasp height, arm mount offset ...).

Another file: TS_ENV_CONFIG=/path/to/file.yaml. Missing keys fall back to the 10-31 sim values (DEFAULTS).
Needs PyYAML (python3-yaml; installed with ROS 2 Humble and Jazzy).

usage:
  env_config.py shell     KEY=VALUE lines for bash (eval "$(python3 scripts/env_config.py shell)")
  env_config.py show      the derived values, one per line
"""
import copy
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PATH = os.path.join(HERE, '..', 'config', 'environment.yaml')

# 10-31 sim values (same as config/environment.yaml when it was created)
DEFAULTS = {
    'table': {'A1_top_height': 0.09, 'A2_depth': 0.60, 'A2_width': 0.80, 'A3_top_thickness': 0.01,
              'A4_near_edge_x': 0.67, 'A5_center_y': 0.0, 'yaw_deg': 0.0, 'leg_radius': 0.03, 'A6_type': 'legs'},
    'holder': {'B1_x': -0.040, 'B1_y': 0.225, 'B2_base_height': 0.0, 'B3_hole': 0.014, 'B4_height': 0.055,
               'B5_stick_top_height': 0.2151, 'B6_tilt_deg': 0.0, 'second_xy': [0.030, 0.230],
               # 11-02 round cup (B3_type cup): B1 = cup centre, target stick B7 towards the robot, B8 other sticks
               'B3_type': 'hole', 'B3_inner_diameter': 0.09, 'B3_wall': 0.003, 'B3_floor': 0.003,
               'B7_target_offset': 0.025, 'B8_other_sticks': 4,
               # 11-02 paper-cup demo (B3_type tray): tray B3_tray_length x B3_tray_width x B4, long side yaw (None = towards joint1)
               'B3_tray_length': 0.155, 'B3_tray_width': 0.11, 'B3_tray_yaw_deg': None},
    # 11-02 paper cups, mouth down, 2-tier pyramid in the tray (scripts/cups.py)
    'setting': {'guest_edge': '-y', 'cup_left': 0.038, 'cup_inner': 0.039},
    'cups': {'park_x': None, 'place_dx': 0.0, 'drive_speed': 0.05, 'carry_speed': 0.05, 'drive_acc': 0.05,
             'carry_acc': 0.05, 'step': 0.03, 'seg_time': 2.0, 'swing_time': 4.0, 'close_time': 3.0,
             'grasp_check_below': 0.025, 'pyramid_offset': [0.0, 0.0], 'pyramid_yaw_deg': None, 'count': 1, 'E1_height': 0.092, 'E2_rim_diameter': 0.07, 'E3_base_diameter': 0.053, 'E4_mass': 0.005,
             'grip_h_top': 0.082, 'grip_h_bottom': 0.082, 'pitch_deg': [90, 80, 70, 60], 'open_cmd': 0.70,
             'release_cmd': 0.60, 'squeeze': 0.005, 'lift_clear': 0.03, 'carry_clear': 0.04, 'place_drop': 0.004,
             'targets': [[-0.038, 0.0385], [0.038, 0.0], [-0.038, -0.0385]]},
    'chopstick': {'C1_length': 0.21, 'C2_width': 0.006, 'C2_thickness': None, 'C3_shape': 'square', 'C4_mass': 0.008},
    # 11-02 side grasp (scripts/side_place.py pick): gripper tilted grasp_pitch_deg below horizontal, lift until the
    # stick bottom is rim_clear above the holder rim. top_down = the 10-31 grasp (gripper vertical, pitch 90).
    'grasp': {'grasp_pitch_deg': 10.0, 'rim_clear': 0.025, 'above_dz': 0.06, 'pad_inset': 0.0034},
    'robot': {'body_origin_height': 0.145, 'D1_arm_mount_height': 0.205, 'D2_joint1_x': -0.01125,
              'D3_joint1_y': 0.0, 'D7_gripper_max_open': None, 'D8_gripper_open_cmd': 0.70,
              'gripper_close_cmd': -0.05, 'camera_bracket_extension': 0.05},
    'seats': {'seat_width': 0.40, 'seat_depth': 0.30, 'right_in': 0.05, 'depth_in': 0.05, 'inset': 0.02,
              'grip_from_top': 0.025},
}
JOINT1_FROM_MOUNT = (-0.01125, 0.034)   # OMX-F URDF: joint1 axis relative to the arm base (x, z)
HOLDER_PLATE = 0.005                    # holder floor plate thickness (sim model, B3_type hole)


class Cfg(dict):
    __getattr__ = dict.get


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def path():
    return os.path.abspath(os.environ.get('TS_ENV_CONFIG') or DEFAULT_PATH)


_cache = {}


def load(p=None):
    """Raw sections (dict of dicts) merged over DEFAULTS, plus derived values under 'd'."""
    p = os.path.abspath(p or path())
    if p in _cache:
        return _cache[p]
    import yaml
    with open(p) as f:
        raw = yaml.safe_load(f) or {}
    c = _merge(DEFAULTS, raw)
    t, h, s, r, st, gr = c['table'], c['holder'], c['chopstick'], c['robot'], c['seats'], c['grasp']
    d = Cfg()
    d['config_path'] = p
    # table centre: near edge + half depth along the table x axis (yaw)
    a = math.radians(t['yaw_deg'])
    half = t['A2_depth'] / 2
    d['table_x'] = t['A4_near_edge_x'] + half * math.cos(a)
    d['table_y'] = t['A5_center_y'] + half * math.sin(a)
    d['table_yaw_deg'] = t['yaw_deg']
    d['table_top'] = t['A1_top_height']
    d['table_depth'], d['table_width'] = t['A2_depth'], t['A2_width']
    # axis-aligned table box (base_pose.py, standing release): valid for yaw 0
    d['table_x0'], d['table_x1'] = t['A4_near_edge_x'], t['A4_near_edge_x'] + t['A2_depth']
    d['table_half_y'] = t['A2_width'] / 2
    # holders and chopstick
    cup = h.get('B3_type') == 'cup'
    d['holder_type'] = h.get('B3_type') if h.get('B3_type') in ('cup', 'tray', 'stand') else 'hole'
    d['table_type'] = t.get('A6_type') or 'legs'
    d['cup_xy'] = (h['B1_x'], h['B1_y'])
    plate = h['B3_floor'] if cup else HOLDER_PLATE
    if cup:
        # target stick: B7 from the cup centre towards the joint1 axis at the start pose (the side nearest the robot)
        dx, dy = r['D2_joint1_x'] - h['B1_x'], r['D3_joint1_y'] - h['B1_y']
        n = math.hypot(dx, dy) or 1.0
        tgt = (h['B1_x'] + h['B7_target_offset'] * dx / n, h['B1_y'] + h['B7_target_offset'] * dy / n)
    else:
        tgt = (h['B1_x'], h['B1_y'])
    d['holders'] = [tgt] + ([tuple(h['second_xy'])] if h.get('second_xy') else [])
    # heading (world) of the target stick's WIDE side = radial from joint1 at the start: the fingers (closing across
    # the thin side, q5 = 0) then press the wide faces
    d['target_width_yaw'] = math.atan2(tgt[1] - r['D3_joint1_y'], tgt[0] - r['D2_joint1_x'])
    d['holder_z'] = h['B2_base_height']
    d['holder_plate'] = plate
    d['rim_z'] = h['B2_base_height'] + h['B4_height']
    d['cup_inner_r'] = h['B3_inner_diameter'] / 2
    d['cup_outer_r'] = h['B3_inner_diameter'] / 2 + h['B3_wall']
    d['stick_len'] = s['C1_length']
    d['stick_width'] = s['C2_width']
    d['stick_thick'] = s['C2_thickness'] or s['C2_width']
    d['stick_top_z'] = h['B5_stick_top_height']
    d['stick_center_z'] = h['B5_stick_top_height'] - s['C1_length'] / 2
    d['grip_from_top'] = st['grip_from_top']
    d['grasp_zw'] = h['B5_stick_top_height'] - st['grip_from_top']    # tool point height (world) at the grasp
    # side grasp: lift the tool until the stick bottom is rim_clear above the rim
    d['grasp_pitch_deg'] = gr['grasp_pitch_deg']
    d['lift_zw'] = d['rim_z'] + gr['rim_clear'] + (s['C1_length'] - st['grip_from_top'])
    d['above_dz'] = gr['above_dz']
    d['pad_inset'] = gr['pad_inset']
    # arm mount: D1 = floor -> mount plate, D2/D3 = joint1 axis in the LIMO body frame
    d['limo_z'] = r['body_origin_height']
    d['mount_z'] = r['D1_arm_mount_height'] - r['body_origin_height']
    d['mount_x'] = r['D2_joint1_x'] - JOINT1_FROM_MOUNT[0]
    d['mount_y'] = r['D3_joint1_y']
    d['joint1_x'], d['joint1_y'] = r['D2_joint1_x'], r['D3_joint1_y']
    d['grip_open'] = r['D8_gripper_open_cmd']
    d['grip_close'] = r['gripper_close_cmd']
    # warnings: stick floating above / sunk into the holder floor
    bottom = d['stick_top_z'] - s['C1_length']
    floor = h['B2_base_height'] + plate
    d['warnings'] = []
    if abs(bottom - floor) > 0.005:
        d['warnings'].append('B5: stick bottom %.4f m but holder floor top %.4f m (B2 + %.3f plate) - check B2/B5/C1'
                             % (bottom, floor, plate))
    if abs(h.get('B6_tilt_deg') or 0) > 0.1:
        d['warnings'].append('B6: tilted chopsticks are not modelled (world keeps it upright)')
    c['d'] = d
    _cache[p] = c
    return c


def derived(p=None):
    return load(p)['d']


def shell_lines(p=None):
    c = load(p)
    d = c['d']
    hs = ' '.join('%.4f,%.4f' % xy for xy in d['holders'])
    vals = [('ENV_CONFIG', d['config_path']), ('TABLE_X', d['table_x']), ('TABLE_Y', d['table_y']),
            ('TABLE_YAW', d['table_yaw_deg']), ('TABLE_TOP', d['table_top']), ('LIMO_Z', d['limo_z']),
            ('HOLDERS_CFG', hs), ('HOLDER1_X', d['holders'][0][0]), ('HOLDER1_Y', d['holders'][0][1]),
            ('GRASP_ZW_CFG', d['grasp_zw']), ('GRIP_OPEN_CFG', d['grip_open']), ('GRIP_CLOSE_CFG', d['grip_close']),
            ('MOUNT_Z_CFG', d['mount_z']), ('LIFT_ZW_CFG', d['lift_zw']), ('RIM_Z', d['rim_z']),
            ('HOLDER_TYPE', d['holder_type']), ('CUP_X', d['cup_xy'][0]), ('CUP_Y', d['cup_xy'][1]),
            ('GRASP_PITCH_CFG', float(d['grasp_pitch_deg']))]
    out = []
    for k, v in vals:
        out.append('%s=%s' % (k, ('%.4f' % v) if isinstance(v, float) else "'%s'" % v))
    return out


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'show'
    if cmd == 'shell':
        print('\n'.join(shell_lines()))
    elif cmd == 'show':
        d = derived()
        for k in sorted(d):
            print('%s: %s' % (k, d[k]))
    else:
        print(__doc__)
        sys.exit(1)
    for w in derived()['warnings']:
        print('WARNING: ' + w, file=sys.stderr)
