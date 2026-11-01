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
              'A4_near_edge_x': 0.67, 'A5_center_y': 0.0, 'yaw_deg': 0.0, 'leg_radius': 0.03},
    'holder': {'B1_x': -0.040, 'B1_y': 0.225, 'B2_base_height': 0.0, 'B3_hole': 0.014, 'B4_height': 0.055,
               'B5_stick_top_height': 0.2151, 'B6_tilt_deg': 0.0, 'second_xy': [0.030, 0.230]},
    'chopstick': {'C1_length': 0.21, 'C2_width': 0.006, 'C3_shape': 'square', 'C4_mass': 0.008},
    'robot': {'body_origin_height': 0.145, 'D1_arm_mount_height': 0.205, 'D2_joint1_x': -0.01125,
              'D3_joint1_y': 0.0, 'D7_gripper_max_open': None, 'D8_gripper_open_cmd': 0.70,
              'gripper_close_cmd': -0.05},
    'seats': {'seat_width': 0.40, 'seat_depth': 0.30, 'right_in': 0.05, 'depth_in': 0.05, 'inset': 0.02,
              'grip_from_top': 0.025},
}
JOINT1_FROM_MOUNT = (-0.01125, 0.034)   # OMX-F URDF: joint1 axis relative to the arm base (x, z)
HOLDER_PLATE = 0.005                    # holder floor plate thickness (sim model)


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
    t, h, s, r, st = c['table'], c['holder'], c['chopstick'], c['robot'], c['seats']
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
    d['holders'] = [(h['B1_x'], h['B1_y'])] + ([tuple(h['second_xy'])] if h.get('second_xy') else [])
    d['holder_z'] = h['B2_base_height']
    d['stick_len'] = s['C1_length']
    d['stick_top_z'] = h['B5_stick_top_height']
    d['stick_center_z'] = h['B5_stick_top_height'] - s['C1_length'] / 2
    d['grip_from_top'] = st['grip_from_top']
    d['grasp_zw'] = h['B5_stick_top_height'] - st['grip_from_top']    # tool point height (world) at the grasp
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
    floor = h['B2_base_height'] + HOLDER_PLATE
    d['warnings'] = []
    if abs(bottom - floor) > 0.005:
        d['warnings'].append('B5: stick bottom %.4f m but holder floor top %.4f m (B2 + %.3f plate) - check B2/B5/C1'
                             % (bottom, floor, HOLDER_PLATE))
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
            ('MOUNT_Z_CFG', d['mount_z'])]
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
