#!/usr/bin/env python3
"""Locate the top paper cup from the wrist camera (no depth) with known sizes, and compare with the truth (Webots).

Method ("known size + known height", report 4-11):
  1. cup pixels = light grey-blue (Webots colours; the real robot would use YOLO segmentation instead)
  2. for every image column, the topmost cup pixel. Seen from above and behind, the top of the silhouette is the far
     edge of the top cup's base disc (the cup is mouth down, the base is its highest, flat, round face)
  3. back-project those pixels onto the horizontal plane of the base disc (height known: holder top + cup stack)
  4. fit a circle of the known base radius to them -> its centre = the cup's xy; z = disc height - half the cup.
Camera pose: from /rl_cup/state (cup_probe: the true wrist camera pose = perfect FK and hand-eye calibration).
Intrinsics: Webots wrist_camera 640x480, horizontal FOV 1.22 rad, no distortion (a smaller image, e.g. 320x240, is
handled by scaling the intrinsics).
It grabs N frames once the arm has stopped facing the cups (before the policy starts), prints the result as one JSON
line and saves an annotated image.
usage: wrist_cup_locate.py OUT_DIR [--n 5] [--z-err 0] [--r-err 0]
  --z-err / --r-err: add this error (m) to the assumed disc height / radius (to see how much those matter)"""
import argparse
import json
import math
import os

import numpy as np
import rclpy
from PIL import Image as PI, ImageDraw
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray

W, H, FOV = 640, 480, 1.22
FX = (W / 2) / math.tan(FOV / 2)
CX, CY = W / 2 - 0.5, H / 2 - 0.5
R_TOP = 0.02756        # radius of the top layer of the Webots cup (4 stacked cylinders); the real cup base: 0.0265
HALF = 0.046           # cup centre -> base along the axis


def cup_mask(rgb):
    """cup pixels: light grey-blue, then cleaned (opening + the largest blob + holes filled) so that pixel noise and
    the blurred cup / holder border do not leak into the outline"""
    from scipy import ndimage
    a = rgb.astype(float)
    if min(a.shape[:2]) >= 120:
        a = ndimage.uniform_filter(a, size=(3, 3, 1))   # average out pixel noise before the colour test
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    br = (r + g + b) / 3
    m = (b - r >= 12) & (b - r <= 30) & (br > 165)
    k = max(1, int(round(min(m.shape) / 160)))          # ~3 px at 480 rows
    m = ndimage.binary_opening(m, iterations=k)
    lab, n = ndimage.label(m)
    if n == 0:
        return m
    sizes = ndimage.sum(m, lab, range(1, n + 1))
    m = lab == (1 + int(np.argmax(sizes)))
    return ndimage.binary_fill_holes(m)


def top_contour(mask):
    """(u, v) of the topmost cup pixel per column, only columns whose cup run starts in the upper cup blob"""
    cols = np.where(mask.any(0))[0]
    if len(cols) < 20:
        return None
    v = mask[:, cols].argmax(0)
    vmin = v.min()
    keep = v < vmin + 0.6 * (np.median(v) - vmin + 40)   # drop columns that only touch lower cups
    u, v = cols[keep], v[keep]
    # the topmost blob's columns: the longest run of consecutive columns
    br = np.where(np.diff(u) > 2)[0]
    seg = np.split(np.arange(len(u)), br + 1)
    s = max(seg, key=len)
    return u[s].astype(float), v[s].astype(float) - 0.5      # pixel top edge


def backproject(u, v, cam_p, cam_R, z):
    d_cam = np.stack([np.ones_like(u), -(u - CX) / FX, -(v - CY) / FX], 1)
    d = d_cam @ cam_R.T
    t = (z - cam_p[2]) / d[:, 2]
    return cam_p + d * t[:, None]


def fit_circle_known_r(xy, r, c0):
    c = c0.copy()
    for _ in range(50):   # Gauss-Newton on |p - c| = r
        dv = xy - c
        dist = np.linalg.norm(dv, axis=1)
        res = dist - r
        J = -dv / dist[:, None]
        step = np.linalg.lstsq(J, -res, rcond=None)[0]
        c += step
        if np.linalg.norm(step) < 1e-7:
            break
    return c, float(np.sqrt(np.mean(res ** 2)))


def set_resolution(w, h):
    """pinhole intrinsics for a w x h image from the same lens (horizontal FOV kept), e.g. a downscaled frame"""
    global W, H, FX, CX, CY
    W, H = w, h
    FX = (w / 2) / math.tan(FOV / 2)
    CX, CY = w / 2 - 0.5, h / 2 - 0.5


def locate(rgb, st, z_err=0.0, r_err=0.0):
    if rgb.shape[1] != W or rgb.shape[0] != H:
        set_resolution(rgb.shape[1], rgb.shape[0])
    cam_p, cam_R = np.array(st[16:19]), np.array(st[19:28]).reshape(3, 3)
    true_c = np.array(st[1:4])
    z_disc = true_c[2] + HALF + z_err        # "known height" (exact in the sim unless z_err)
    m = cup_mask(rgb)
    tc = top_contour(m)
    if tc is None:
        return None
    u, v = tc
    pts = backproject(u, v, cam_p, cam_R, z_disc)[:, :2]
    # start the fit from the arc's centroid pushed toward the camera by r
    away = pts.mean(0) - cam_p[:2]
    c0 = pts.mean(0) - (R_TOP + r_err) * away / np.linalg.norm(away)
    c, rms = fit_circle_known_r(pts, R_TOP + r_err, c0)
    est = np.array([c[0], c[1], z_disc - HALF])
    return {'est': est, 'true': true_c, 'err_mm': (est - true_c) * 1e3, 'fit_rms_mm': rms * 1e3, 'n_px': int(len(u)),
            'cam_dist_m': float(np.linalg.norm(cam_p - true_c)), 'mask': m, 'uv': (u, v)}


class Locator(Node):
    def __init__(self, a):
        super().__init__('wrist_cup_locate', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.a, self.st, self.q, self.qprev, self.res = a, None, None, None, []
        self.create_subscription(Float64MultiArray, '/rl_cup/state', lambda m: setattr(self, 'st', list(m.data)), 10)
        self.create_subscription(JointState, '/joint_states', self.js, 10)
        self.create_subscription(Image, '/camera1/image_raw', self.img, 5)

    def js(self, m):
        d = dict(zip(m.name, m.position))
        if all(k in d for k in ('joint1', 'joint2', 'joint3', 'joint4')):
            self.qprev, self.q = self.q, np.array([d['joint1'], d['joint2'], d['joint3'], d['joint4']])

    def img(self, m):
        if self.st is None or self.q is None or self.qprev is None or len(self.st) < 28 or len(self.res) >= self.a.n:
            return
        # arm turned to the cups (joint1 ~ +90 deg), stopped, tool still far from the cup
        still = np.abs(self.q - self.qprev).max() < 1e-4
        far = np.linalg.norm(np.array(self.st[7:10]) - np.array(self.st[1:4])) > 0.08
        if not (abs(self.q[0] - math.pi / 2) < 0.02 and still and far):
            return
        rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
        if m.encoding.lower().startswith('bgr'):
            rgb = rgb[..., ::-1]
        r = locate(rgb, self.st, self.a.z_err, self.a.r_err)
        if r is None:
            return
        self.res.append(r)
        if len(self.res) == 1:
            im = PI.fromarray(np.ascontiguousarray(rgb)).convert('RGB')
            dr = ImageDraw.Draw(im)
            for uu, vv in zip(*r['uv']):
                dr.point((uu, vv), fill=(255, 0, 0))
            im.save(os.path.join(self.a.out, 'wrist_locate.png'))
            np.save(os.path.join(self.a.out, 'frame.npy'), np.ascontiguousarray(rgb))     # for offline error studies
            json.dump(self.st, open(os.path.join(self.a.out, 'state.json'), 'w'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--n', type=int, default=5)
    ap.add_argument('--z-err', type=float, default=0.0)
    ap.add_argument('--r-err', type=float, default=0.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Locator(a)
    while rclpy.ok() and len(node.res) < a.n:
        rclpy.spin_once(node, timeout_sec=0.1)
    e = np.array([r['err_mm'] for r in node.res])
    out = {'n': len(e), 'err_mm_mean': e.mean(0).round(2).tolist(), 'err_mm_std': e.std(0).round(2).tolist(),
           'err_xy_mm': float(np.linalg.norm(e.mean(0)[:2])), 'fit_rms_mm': float(np.mean([r['fit_rms_mm'] for r in node.res])),
           'pixels': node.res[0]['n_px'], 'cam_dist_m': round(node.res[0]['cam_dist_m'], 3),
           'true': node.res[0]['true'].round(4).tolist(), 'z_err': a.z_err, 'r_err': a.r_err}
    print('LOCATE ' + json.dumps(out), flush=True)
    json.dump(out, open(os.path.join(a.out, 'locate.json'), 'w'))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
