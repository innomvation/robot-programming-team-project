#!/usr/bin/env python3
"""Webots 손목 카메라 원본(왜곡 없음, 화각 render_fov) -> 실물처럼 (640x480, 화각 fov, 렌즈 왜곡 k1, 색 보정, 흐림, 잡음, JPEG).
값 = config/environment.yaml real_look.camera. 닫힌 고리 다리(sim_policy_bridge.py)와 비교 렌더가 같이 쓴다.
usage: postproc.py IN_DIR OUT_DIR   (폴더의 jpg/png 를 모두 바꿈)"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
W, H = 640, 480
_maps = {}


def cfg():
    import env_config
    return env_config.load()['real_look']['camera']


def _map(c, shape):
    key = (c['fov'], c['k1'], c['render_fov'], shape)
    if key not in _maps:
        h0, w0 = shape[:2]
        f_out = (W / 2) / math.tan(c['fov'] / 2)
        f_src = (w0 / 2) / math.tan(c['render_fov'] / 2)
        u, v = np.meshgrid(np.arange(W, dtype=np.float32) + 0.5, np.arange(H, dtype=np.float32) + 0.5)
        xd, yd = (u - W / 2) / (W / 2), (v - H / 2) / (W / 2)      # 가로 반폭 정규화 (cam_model.project 와 같은 식)
        xu, yu = xd.copy(), yd.copy()
        for _ in range(20):                                         # xd = xu (1 + k1 r_u^2) 를 거꾸로 풂
            d = 1 + c['k1'] * (xu * xu + yu * yu)
            xu, yu = xd / d, yd / d
        sx = (xu * (W / 2) / f_out) * f_src + w0 / 2 - 0.5
        sy = (yu * (W / 2) / f_out) * f_src + h0 / 2 - 0.5
        _maps[key] = (sx.astype(np.float32), sy.astype(np.float32))
    return _maps[key]


def realize(img, c=None, rng=None, jpeg=True):
    """img = BGR uint8 Webots 원본. 반환 = BGR uint8 640x480."""
    c = c or cfg()
    sx, sy = _map(c, img.shape)
    out = cv2.remap(img, sx, sy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float32) / 255
    g = np.array(c.get('gain', [1, 1, 1]), np.float32)[::-1]       # 설정은 RGB, 영상은 BGR
    out = np.clip(out * g, 0, 1) ** (1.0 / c.get('gamma', 1.0))
    out = out * 255
    if c.get('blur', 0) > 0:
        out = cv2.GaussianBlur(out, (0, 0), c['blur'])
    if c.get('noise', 0) > 0:
        out = out + (rng or np.random).normal(0, c['noise'], out.shape)
    out = np.clip(out, 0, 255).astype(np.uint8)
    if jpeg and c.get('jpeg'):
        out = cv2.imdecode(cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, int(c['jpeg'])])[1], cv2.IMREAD_COLOR)
    return out


if __name__ == '__main__':
    src, dst = sys.argv[1:3]
    os.makedirs(dst, exist_ok=True)
    c = cfg()
    rng = np.random.RandomState(0)
    for n in sorted(os.listdir(src)):
        if n.endswith(('.jpg', '.png')):
            cv2.imwrite(os.path.join(dst, n[:-4] + '.jpg'), realize(cv2.imread(os.path.join(src, n)), c, rng, jpeg=False),
                        [cv2.IMWRITE_JPEG_QUALITY, int(c['jpeg'])])
