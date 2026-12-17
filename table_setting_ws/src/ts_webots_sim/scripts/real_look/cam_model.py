#!/usr/bin/env python3
"""손목 카메라 모형 (Webots proto 와 같은 사슬): 관절값 + 카메라 값 -> 카메라 자세, 3D 점 -> 화면 픽셀.
사슬 = protos/LimoOmx.proto(armMount) + protos/OmxFArm.proto (joint1..5 앵커, 카메라 Pose). 좌표 = LIMO 몸체 기준점 (x 앞, y 왼쪽, z 위).
카메라 값 P = dict(fov, pitch, ext, ox, oy, oz, yaw, roll, k1, k2) (기본 = proto 기본값, ext = cameraBracketExtension)."""
import math

import numpy as np

W, H = 640, 480
MOUNT_Z = 0.06
DEFAULT = dict(fov=1.22, pitch=0.6435, ext=0.05, ox=0.0, oy=0.0, oz=0.0, yaw=0.0, roll=0.0, k1=0.0, k2=0.0)


def _t(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def _r(axis, a):
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4)
    i, j = {'x': (1, 2), 'y': (2, 0), 'z': (0, 1)}[axis]
    m[i, i], m[i, j], m[j, i], m[j, j] = c, -s, s, c
    return m


def link5(q):
    q1, q2, q3, q4, q5 = q[:5]
    return (_t(0, 0, MOUNT_Z) @ _t(-0.01125, 0, 0.034) @ _r('z', q1) @ _t(0, 0, 0.0635) @ _r('y', q2)
            @ _t(0.0415, 0, 0.11315) @ _r('y', q3) @ _t(0.162, 0, 0) @ _r('y', q4) @ _t(0.0287, 0, 0) @ _r('x', q5))


def camera(q, P):
    P = {**DEFAULT, **P}
    return (link5(q) @ _t(0.0491 + P['ox'], -0.0003 + P['oy'], 0.0361 + P['ext'] + P['oz'])
            @ _r('z', P['yaw']) @ _r('y', P['pitch']) @ _r('x', P['roll']))


def project(Tc, pts, P):
    """pts (N,3) 기준점 좌표 -> (N,2) 픽셀 (u 오른쪽, v 아래), 앞에 없는 점은 nan. Webots Lens 와 같은 방사 왜곡 (정규화 반지름)."""
    P = {**DEFAULT, **P}
    inv = np.linalg.inv(Tc)
    p = (inv[:3, :3] @ np.asarray(pts).T + inv[:3, 3:4]).T
    f = (W / 2) / math.tan(P['fov'] / 2)
    with np.errstate(divide='ignore', invalid='ignore'):
        xn, yn = -p[:, 1] / p[:, 0], -p[:, 2] / p[:, 0]
    r2 = (xn * xn + yn * yn) * (f / (W / 2)) ** 2      # Webots: 반지름은 가로 반폭으로 정규화
    d = 1 + P['k1'] * r2 + P['k2'] * r2 * r2
    uv = np.stack([W / 2 + f * xn * d, H / 2 + f * yn * d], 1)
    uv[p[:, 0] <= 0.005] = np.nan
    return uv


def cone_points(c, r_bottom, r_top, h, n=48):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    out = []
    for z, r in ((0.0, r_bottom), (h, r_top)):
        out.append(np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a), np.full(n, c[2] + z)], 1))
    return np.concatenate(out)
