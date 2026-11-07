#!/usr/bin/env python3
"""How much each error source moves the wrist-camera cup estimate (wrist_cup_locate.py), offline from saved frames.
usage: wrist_cup_error_study.py DIR [DIR ...]   (each DIR has frame.npy + state.json from wrist_cup_locate.py)
Prints the xy error (mm, mean over the frames) for: the ideal case, a wrong disc height, a wrong radius, the camera
turned by a small angle (pitch = up/down, yaw = left/right, as from joint-angle error), the camera shifted, and
detection noise / bias on the cup edge (pixels)."""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wrist_cup_locate as L  # noqa: E402


def rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def run(rgb, st, z=0.0, r=0.0, dR=None, dp=None, v_noise=0.0, v_bias=0.0, rng=None):
    st = list(st)
    if dR is not None:   # rotate the camera about its own axes
        R = np.array(st[19:28]).reshape(3, 3) @ dR
        st[19:28] = R.ravel().tolist()
    if dp is not None:
        st[16:19] = (np.array(st[16:19]) + dp).tolist()
    tc = L.top_contour(L.cup_mask(rgb))
    u, v = tc
    v = v + v_bias + (rng.normal(0, v_noise, len(v)) if v_noise else 0)
    cam_p, cam_R = np.array(st[16:19]), np.array(st[19:28]).reshape(3, 3)
    true_c = np.array(st[1:4])
    zd = true_c[2] + L.HALF + z
    pts = L.backproject(u, v, cam_p, cam_R, zd)[:, :2]
    away = pts.mean(0) - cam_p[:2]
    c, _ = L.fit_circle_known_r(pts, L.R_TOP + r, pts.mean(0) - (L.R_TOP + r) * away / np.linalg.norm(away))
    return float(np.linalg.norm(c - true_c[:2]) * 1e3)


def main():
    data = [(np.load(os.path.join(d, 'frame.npy')), json.load(open(os.path.join(d, 'state.json')))) for d in sys.argv[1:]]
    rng = np.random.default_rng(0)
    cases = [('ideal', {})]
    cases += [('disc height %+d mm' % (z * 1e3), {'z': z}) for z in (-0.005, 0.005)]
    cases += [('radius %+d mm' % (r * 1e3), {'r': r}) for r in (-0.001, 0.001)]
    cases += [('camera pitch %+.2f deg' % a, {'dR': rot('y', a)}) for a in (0.25, 0.5, 1.0)]
    cases += [('camera yaw %+.2f deg' % a, {'dR': rot('z', a)}) for a in (0.25, 0.5, 1.0)]
    cases += [('camera shift 2 mm %s' % ax, {'dp': np.eye(3)[i] * 0.002}) for i, ax in enumerate('xyz')]
    cases += [('edge noise %.0f px' % n, {'v_noise': n, 'rng': rng}) for n in (1.0, 3.0)]
    cases += [('edge bias %+.0f px' % b, {'v_bias': b}) for b in (2.0,)]
    print('cam dist m:', [round(float(np.linalg.norm(np.array(s[16:19]) - np.array(s[1:4]))), 3) for _, s in data])
    for name, kw in cases:
        e = [run(rgb, st, **kw) for rgb, st in data]
        print('%-26s xy error %.1f mm (max %.1f)' % (name, np.mean(e), np.max(e)))


if __name__ == '__main__':
    main()
