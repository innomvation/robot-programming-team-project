"""[학습 데이터 전용] Webots 감독(supervisor) 컨트롤러: 몸통 카메라 높이에서 식기함·식탁·헷갈리는 물건 사진을 자동으로 찍고
정답 상자(YOLO 글자 파일)·깊이(16UC1 mm PNG, 실물과 같은 유효 범위)·정답 자세(JSON)를 같이 저장한다.

장면마다 바꾸는 것: 가구 위치·방향·색(검정 많이), 판 두께, 다리(종이컵 색·무늬, 막힌 옆면), 위에 놓인 식기, 헷갈리는 물건
(크기가 다른 낮은 판, 검은 상자, 의자·둥근 의자, 통, 상자), 정답 없는 잡동사니(멀티탭, 사람 다리, 높은 작업대), 바닥·벽 무늬,
조명 방향·세기·그림자, 카메라 높이·기울기·잡음.

정답 상자는 Webots 분할(segmentation) 영상에서 물체마다 다른 색으로 칠한 픽셀의 범위로 만든다 -> 가려지거나 화면 끝에서
잘린 부분은 상자에 들어가지 않는다 (사람이 실물 사진에 그리는 상자와 같은 규칙: 보이는 부분만).

환경 변수: CAPTURE_OUT (저장 폴더), CAPTURE_N (사진 수, 기본 2000), CAPTURE_SEED, CAPTURE_VIEWS (장면당 사진 수, 기본 8),
CAPTURE_TEX (무늬 폴더, 없으면 만든다).
클래스: 0 holder(식기함 60x40, 윗면 0.167) 1 table(식탁 65x61, 윗면 0.162) 2 distractor(헷갈리는 물건).
"""
import json
import math
import os
import random
import sys

import cv2
import numpy as np
from controller import Supervisor

OUT = os.path.expanduser(os.environ.get('CAPTURE_OUT', '~/ts_furniture_data/capture/run0'))
N = int(os.environ.get('CAPTURE_N', '2000'))
SEED = int(os.environ.get('CAPTURE_SEED', '0'))
VIEWS = int(os.environ.get('CAPTURE_VIEWS', '8'))
TEX = os.path.expanduser(os.environ.get('CAPTURE_TEX', '~/ts_furniture_data/textures'))

# 실물 카메라 (limo_sensors.py 와 같은 값)
FX = FY = 490.8955383300781
CX, CY = 317.5404357910156, 217.3939208984375
W, H = 640, 480
CROP = (44, 4)
DEPTH_MIN, DEPTH_MAX = 0.3, 3.0
DEPTH_ROWS, DEPTH_COLS = (22, 400), (0, 628)

HOLDER = dict(L=0.60, W=0.40, top=0.167)
TABLE = dict(L=0.65, W=0.61, top=0.162)
CLASSES = {'holder': 0, 'table': 1, 'distractor': 2}

rng = random.Random(SEED)
nprng = np.random.default_rng(SEED)


# ---------------------------------------------------------------- 무늬 (바닥·벽) 만들기
def _noise(n, scale, rs):
    small = rs.random((max(2, n // scale), max(2, n // scale))).astype(np.float32)
    return cv2.resize(small, (n, n), interpolation=cv2.INTER_CUBIC)


def make_textures(folder, n_floor=40, n_wall=60):
    os.makedirs(folder, exist_ok=True)
    rs = np.random.default_rng(1234)
    floors, walls = [], []
    for i in range(n_floor):
        p = os.path.join(folder, f'floor_{i:02d}.png')
        floors.append(p)
        if os.path.exists(p):
            continue
        n = 1024
        kind = i % 4
        base = np.array([rs.uniform(90, 200)] * 3) if kind < 2 else rs.uniform(40, 220, 3)
        if kind == 1:
            base = base * np.array([0.95, 1.0, 1.05])  # 약간 노란 콘크리트
        img = np.ones((n, n, 3), np.float32) * base
        for sc, amp in ((256, 25), (64, 18), (16, 10), (4, 8)):
            img += (_noise(n, sc, rs)[..., None] - 0.5) * amp * rs.uniform(0.5, 1.5)
        for _ in range(rs.integers(0, 8)):  # 얼룩
            c = rs.integers(0, n, 2)
            r = int(rs.integers(20, 160))
            mask = np.zeros((n, n), np.float32)
            cv2.circle(mask, (int(c[0]), int(c[1])), r, 1.0, -1)
            mask = cv2.GaussianBlur(mask, (0, 0), r / 2)
            img -= mask[..., None] * rs.uniform(10, 50)
        if rs.random() < 0.6:  # 차선·테이프 선
            for _ in range(rs.integers(1, 4)):
                col = (240, 240, 240) if rs.random() < 0.6 else (90, 210, 230)  # BGR 흰색 / 노랑
                th = int(rs.integers(6, 22))
                if rs.random() < 0.5:
                    y = int(rs.integers(0, n))
                    cv2.line(img, (0, y), (n, y + int(rs.integers(-200, 200))), col, th)
                else:
                    cv2.ellipse(img, (int(rs.integers(0, n)), int(rs.integers(0, n))),
                                (int(rs.integers(200, 900)), int(rs.integers(200, 900))), 0, 0, 360, col, th)
        cv2.imwrite(p, np.clip(img, 0, 255).astype(np.uint8))
    for i in range(n_wall):
        p = os.path.join(folder, f'wall_{i:02d}.png')
        walls.append(p)
        if os.path.exists(p):
            continue
        n = 1024
        kind = i % 3
        if kind == 0:  # 흰 벽 + 아래 회색 골판
            img = np.ones((n, n, 3), np.float32) * rs.uniform(180, 245)
            y0 = int(n * rs.uniform(0.75, 0.9))
            img[y0:] = rs.uniform(70, 140)
            for x in range(0, n, int(rs.integers(6, 14))):
                img[y0:, x:x + 2] *= 0.7
            for x in range(0, n, int(rs.integers(150, 300))):
                img[:y0, x:x + 3] *= 0.85
        elif kind == 1:  # 선반 (칸 + 작은 상자·장비)
            img = np.ones((n, n, 3), np.float32) * rs.uniform(30, 90)
            rows = int(rs.integers(4, 8))
            cols = int(rs.integers(3, 7))
            for r in range(rows):
                for c in range(cols):
                    x0, y0 = c * n // cols + 8, r * n // rows + 8
                    x1, y1 = (c + 1) * n // cols - 8, (r + 1) * n // rows - 14
                    k = 0
                    x = x0
                    while x < x1 - 20:
                        w = int(rs.integers(25, 120))
                        h = int((y1 - y0) * rs.uniform(0.4, 0.95))
                        col = rs.uniform(60, 240, 3) if rs.random() < 0.5 else np.array([rs.uniform(150, 230)] * 3)
                        cv2.rectangle(img, (x, y1 - h), (min(x + w, x1), y1), col.tolist(), -1)
                        if rs.random() < 0.4:
                            cv2.rectangle(img, (x + 5, y1 - h + 5), (min(x + w, x1) - 5, y1 - h // 2), (40, 50, 40), -1)
                        x += w + int(rs.integers(2, 15))
                        k += 1
        else:  # 아무 색 + 큰 무늬
            img = np.ones((n, n, 3), np.float32) * rs.uniform(30, 240, 3)
            for _ in range(rs.integers(0, 12)):
                x, y = rs.integers(0, n, 2)
                cv2.rectangle(img, (int(x), int(y)), (int(x + rs.integers(30, 400)), int(y + rs.integers(30, 400))),
                              rs.uniform(0, 255, 3).tolist(), -1)
        for sc, amp in ((64, 12), (8, 6)):
            img += (_noise(n, sc, rs)[..., None] - 0.5) * amp
        cv2.imwrite(p, np.clip(img, 0, 255).astype(np.uint8))
    return floors, walls


# ---------------------------------------------------------------- VRML 조각
def fmt(v):
    return ' '.join(f'{x:.4f}' for x in v)


def app(color, rough=None):
    rough = rng.uniform(0.4, 1.0) if rough is None else rough
    return f'PBRAppearance {{ baseColor {fmt(color)} roughness {rough:.2f} metalness 0 }}'


def box(t, size, color, yaw=0.0, rough=None):
    return (f'Pose {{ translation {fmt(t)} rotation 0 0 1 {yaw:.4f} children [ Shape {{ appearance {app(color, rough)} '
            f'geometry Box {{ size {fmt(size)} }} }} ] }}')


def cyl(t, r, h, color, rough=None):
    return (f'Pose {{ translation {fmt(t)} children [ Shape {{ appearance {app(color, rough)} '
            f'geometry Cylinder {{ radius {r:.4f} height {h:.4f} subdivision 20 }} }} ] }}')


def sphere(t, r, color):
    return f'Pose {{ translation {fmt(t)} children [ Shape {{ appearance {app(color)} geometry Sphere {{ radius {r:.4f} subdivision 1 }} }} ] }}'


def solid(name, x, y, yaw, parts, rec=None):
    recs = f'recognitionColors [ {fmt(rec)} ]' if rec is not None else ''
    return (f'Solid {{ translation {x:.4f} {y:.4f} 0 rotation 0 0 1 {yaw:.4f} name "{name}" {recs} '
            f'children [ {" ".join(parts)} ] }}')


def dark():
    v = rng.uniform(0.01, 0.08)
    return [v, v, v * rng.uniform(0.95, 1.15)]


def furniture_color():
    u = rng.random()
    if u < 0.55:
        return dark()
    if u < 0.70:
        v = rng.uniform(0.1, 0.35)
        return [v, v, v]
    if u < 0.82:
        return [rng.uniform(0.35, 0.6), rng.uniform(0.22, 0.4), rng.uniform(0.1, 0.25)]  # 나무색
    if u < 0.90:
        v = rng.uniform(0.7, 0.95)
        return [v, v, v]
    return [rng.random(), rng.random(), rng.random()]


CUP_COLORS = [[0.95, 0.95, 0.93], [0.9, 0.35, 0.1], [0.95, 0.8, 0.1], [0.15, 0.25, 0.6], [0.8, 0.1, 0.1], [0.6, 0.6, 0.6]]


def cup_color():
    """다리 컵 색: 절반은 실물에 있는 색, 절반은 아무 색 (11/23 리드: 컵 색이 섞여 있고 아무 때나 바뀜 -> 색으로 배우지 않게)."""
    if rng.random() < 0.5:
        return rng.choice(CUP_COLORS)
    return [round(rng.random(), 3) for _ in range(3)]


def cup_leg(x, y, h, r):
    """뒤집은 종이컵 다리 (단색 또는 위아래 두 색). 다리마다 따로 고름."""
    c1 = cup_color()
    if rng.random() < 0.4:
        c2 = cup_color()
        f = rng.uniform(0.3, 0.7)
        return [cyl([x, y, h * f / 2], r, h * f, c1), cyl([x, y, h * f + h * (1 - f) / 2], r * 0.92, h * (1 - f), c2)]
    return [cyl([x, y, h / 2], r, h, c1)]


def slab_parts(L, Wd, top, color, legs='cups', thick=None):
    """판 + 다리. 반환 (부분 목록, 판 두께)."""
    thick = thick or rng.uniform(0.025, 0.08)
    parts = [box([0, 0, top - thick / 2], [L, Wd, thick], color)]
    if rng.random() < 0.35:  # 쟁반 테두리 (식기함 실물처럼 판 둘레가 조금 솟음)
        lip = rng.uniform(0.005, 0.015)
        for sx in (-1, 1):
            parts.append(box([sx * (L / 2 - 0.01), 0, top + lip / 2], [0.02, Wd, lip], color))
        for sy in (-1, 1):
            parts.append(box([0, sy * (Wd / 2 - 0.01), top + lip / 2], [L, 0.02, lip], color))
    under = top - thick
    if legs == 'solid':
        parts.append(box([0, 0, under / 2], [L - 0.01, Wd - 0.01, under], color))
    elif legs == 'cups':
        r = rng.uniform(0.028, 0.04)
        ix, iy = rng.uniform(0.03, 0.08), rng.uniform(0.03, 0.08)
        for sx in (-1, 1):
            for sy in (-1, 1):
                parts += cup_leg(sx * (L / 2 - ix), sy * (Wd / 2 - iy), under, r)
    else:  # 각목 다리
        s = rng.uniform(0.03, 0.06)
        col = furniture_color()
        for sx in (-1, 1):
            for sy in (-1, 1):
                parts.append(box([sx * (L / 2 - s), sy * (Wd / 2 - s), under / 2], [s, s, under], col))
    return parts, thick


def items_on(L, Wd, top, n):
    """판 위 식기 (정답 없음, 따로 Solid -> 가구 상자에 안 들어감). 반환 가구 기준 부분 목록."""
    parts = []
    for _ in range(n):
        x, y = rng.uniform(-L / 2 + 0.06, L / 2 - 0.06), rng.uniform(-Wd / 2 + 0.06, Wd / 2 - 0.06)
        k = rng.random()
        if k < 0.35:
            parts.append(cyl([x, y, top + 0.007], rng.uniform(0.07, 0.11), 0.012, [0.96, 0.96, 0.95]))
        elif k < 0.85:
            col = rng.choice(CUP_COLORS)
            parts.append(cyl([x, y, top + 0.045], 0.035, 0.09, col))
            if rng.random() < 0.5:
                for j in range(rng.randint(1, 3)):
                    parts.append(box([x + rng.uniform(-0.01, 0.01), y + rng.uniform(-0.01, 0.01), top + 0.13],
                                     [0.006, 0.006, 0.21], [rng.uniform(0.5, 1), rng.uniform(0.3, 0.9), 0.3]))
        else:
            parts.append(box([x, y, top + 0.01], [0.04, 0.2, 0.012], [rng.uniform(0.6, 1)] * 3, yaw=rng.uniform(0, 3.14)))
    return parts


def star_base(r, color):
    parts = []
    a0 = rng.uniform(0, 1)
    for k in range(5):
        a = a0 + k * 2 * math.pi / 5
        parts.append(box([math.cos(a) * r / 2, math.sin(a) * r / 2, 0.06], [r, 0.04, 0.03], color, yaw=a))
        parts.append(sphere([math.cos(a) * r, math.sin(a) * r, 0.025], 0.025, [0.1, 0.1, 0.1]))
    return parts


# ---------------------------------------------------------------- 물체 종류
def near_dims(L, Wd, tol=0.08):
    for d in (HOLDER, TABLE):
        for a, b in ((d['L'], d['W']), (d['W'], d['L'])):
            if abs(L - a) < tol and abs(Wd - b) < tol:
                return True
    return False


def make_object(kind):
    """반환 dict(kind, cls, parts, extra_parts(정답 없는 위 물건), L, W, top, legs, footprint radius)."""
    col = furniture_color()
    o = dict(kind=kind, extra=[])
    if kind in ('holder', 'table'):
        d = HOLDER if kind == 'holder' else TABLE
        L, Wd = d['L'] + rng.uniform(-0.01, 0.01), d['W'] + rng.uniform(-0.01, 0.01)
        top = d['top'] + rng.uniform(-0.004, 0.004)
        legs = rng.choices(['cups', 'solid', 'posts'], [0.8, 0.08, 0.12])[0]
        parts, thick = slab_parts(L, Wd, top, col, legs)
        pn = (rng.choice([0, 2, 3, 4, 5, 6, 7]) if rng.random() < 0.85 else 0) if kind == 'holder' else \
             (rng.choice([1, 2, 3, 4]) if rng.random() < 0.4 else 0)
        o.update(cls=kind, parts=parts, L=L, W=Wd, top=top, thick=thick, legs=legs, n_items=pn)
        o['extra'] = items_on(L, Wd, top, pn)
    elif kind == 'lookalike':
        while True:
            L, Wd = rng.uniform(0.3, 1.3), rng.uniform(0.25, 0.8)
            top = rng.choice([rng.uniform(0.10, 0.30), rng.uniform(0.14, 0.19)])
            if not (near_dims(L, Wd) and abs(top - 0.165) < 0.04):
                break
        legs = rng.choices(['cups', 'solid', 'posts'], [0.6, 0.2, 0.2])[0]
        parts, thick = slab_parts(L, Wd, top, col, legs)
        o.update(cls='distractor', parts=parts, L=L, W=Wd, top=top, legs=legs)
        if rng.random() < 0.3:
            o['extra'] = items_on(L, Wd, top, rng.randint(1, 4))
    elif kind == 'blackbox':
        L, Wd, h = rng.uniform(0.2, 0.9), rng.uniform(0.2, 0.6), rng.uniform(0.08, 0.55)
        o.update(cls='distractor', parts=[box([0, 0, h / 2], [L, Wd, h], col if rng.random() < 0.5 else dark())], L=L, W=Wd, top=h)
    elif kind == 'stool':
        h = rng.uniform(0.42, 0.65)
        c = dark()
        parts = star_base(rng.uniform(0.22, 0.3), c) + [cyl([0, 0, h / 2], 0.025, h, [0.2, 0.2, 0.2]),
                                                       cyl([0, 0, h], rng.uniform(0.16, 0.2), 0.07, c)]
        o.update(cls='distractor', parts=parts, L=0.6, W=0.6, top=h + 0.035)
    elif kind == 'chair':
        h = rng.uniform(0.42, 0.5)
        c = dark() if rng.random() < 0.7 else furniture_color()
        parts = star_base(0.3, [0.1, 0.1, 0.1]) + [cyl([0, 0, h / 2], 0.025, h, [0.2, 0.2, 0.2]),
                                                   box([0, 0, h], [0.48, 0.48, 0.08], c),
                                                   box([-0.22, 0, h + 0.3], [0.05, 0.45, 0.5], c)]
        o.update(cls='distractor', parts=parts, L=0.65, W=0.65, top=h + 0.55)
    elif kind == 'bin':
        L, Wd, h = rng.uniform(0.4, 0.8), rng.uniform(0.3, 0.5), rng.uniform(0.25, 0.45)
        c = rng.choice([[0.25, 0.35, 0.55], [0.4, 0.4, 0.42], [0.1, 0.1, 0.1], [0.6, 0.2, 0.2]])
        o.update(cls='distractor', parts=[box([0, 0, h / 2], [L, Wd, h], c), box([0, 0, h + 0.01], [L + 0.03, Wd + 0.03, 0.03], c)],
                 L=L, W=Wd, top=h)
    elif kind == 'cardboard':
        L, Wd, h = rng.uniform(0.2, 0.6), rng.uniform(0.2, 0.5), rng.uniform(0.15, 0.5)
        o.update(cls='distractor', parts=[box([0, 0, h / 2], [L, Wd, h], [rng.uniform(0.55, 0.7), rng.uniform(0.4, 0.5), rng.uniform(0.25, 0.32)])],
                 L=L, W=Wd, top=h)
    # ---- 정답 없는 잡동사니 (배경)
    elif kind == 'powerstrip':
        o.update(cls=None, parts=[box([0, 0, 0.02], [0.45, 0.06, 0.04], [0.05, 0.05, 0.05])]
                 + [sphere([-0.15 + 0.06 * k, 0, 0.042], 0.006, [0.9, 0.1, 0.1]) for k in range(6)], L=0.45, W=0.1, top=0.04)
    elif kind == 'person':
        c = rng.choice([dark(), [0.15, 0.2, 0.35], [0.4, 0.4, 0.4]])
        parts = []
        for sy in (-0.12, 0.12):
            parts += [cyl([0, sy, 0.5], 0.06, 0.9, c), box([0.05, sy, 0.04], [0.26, 0.1, 0.08], [0.1, 0.1, 0.12])]
        parts.append(box([0, 0, 1.15], [0.25, 0.4, 0.5], rng.choice(CUP_COLORS)))
        o.update(cls=None, parts=parts, L=0.4, W=0.4, top=1.4)
    elif kind == 'worktable':
        L, Wd, h = rng.uniform(1.2, 1.8), rng.uniform(0.6, 0.8), rng.uniform(0.7, 0.8)
        fc = rng.choice([[0.2, 0.5, 0.2], [0.3, 0.3, 0.3], [0.1, 0.1, 0.1]])
        parts = [box([0, 0, h], [L, Wd, 0.04], [0.3, 0.3, 0.3])]
        for sx in (-1, 1):
            for sy in (-1, 1):
                parts.append(box([sx * (L / 2 - 0.03), sy * (Wd / 2 - 0.03), h / 2], [0.04, 0.04, h], fc))
            parts.append(box([sx * (L / 2 - 0.03), 0, 0.1], [0.04, Wd, 0.04], fc))
        o.update(cls=None, parts=parts, L=L, W=Wd, top=h)
    o['radius'] = 0.5 * math.hypot(o['L'], o['W'])
    return o


# ---------------------------------------------------------------- 장면·카메라
def rot_axis_angle(R):
    """회전 행렬 -> Webots 축-각 (사원수를 거쳐 180° 근처에서도 안정)."""
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        v = [0.0, 0.0, 0.0]
        v[i] = 0.25 * s
        v[j] = (R[j, i] + R[i, j]) / s
        v[k] = (R[k, i] + R[i, k]) / s
        q = [(R[k, j] - R[j, k]) / s, *v]
    w, x, y, z = q
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    ang = 2 * math.acos(min(1.0, w))
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-9:
        return [0.0, 0.0, 1.0, 0.0]
    return [float(x / n), float(y / n), float(z / n), float(ang)]


def cam_R(yaw, pitch, roll):
    cz, sz = math.cos(yaw), math.sin(yaw)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cx, sx = math.cos(roll), math.sin(roll)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    return Rz @ Ry @ Rx


class Capture:
    def __init__(self):
        self.sv = Supervisor()
        self.dt = int(self.sv.getBasicTimeStep())
        self.cam = self.sv.getDevice('rgb')
        self.cam.enable(self.dt)
        self.cam.recognitionEnable(self.dt)
        self.cam.enableRecognitionSegmentation()
        self.rf = self.sv.getDevice('depth')
        self.rf.enable(self.dt)
        self.root = self.sv.getRoot().getField('children')
        self.me = self.sv.getSelf()
        self.floors, self.walls = make_textures(TEX)
        self.nodes = []
        for d in ('images', 'labels', 'depth', 'gt'):
            os.makedirs(os.path.join(OUT, d), exist_ok=True)
        self.depth_area = np.zeros((H, W), bool)
        self.depth_area[DEPTH_ROWS[0]:DEPTH_ROWS[1], DEPTH_COLS[0]:DEPTH_COLS[1]] = True

    def set_tex(self, defname, path):
        f = self.sv.getFromDef(defname).getField('url')
        if f.getCount() == 0:
            f.insertMFString(0, path)
        else:
            f.setMFString(0, path)

    def randomize_env(self):
        self.set_tex('FLOOR_TEX', rng.choice(self.floors))
        s = rng.uniform(1.5, 6)
        self.sv.getFromDef('FLOOR_TT').getField('scale').setSFVec2f([s, s])
        for k in range(4):
            self.set_tex(f'WALL_TEX{k}', rng.choice(self.walls))
        sun = self.sv.getFromDef('SUN')
        el = rng.uniform(0.4, 1.4)
        az = rng.uniform(-math.pi, math.pi)
        sun.getField('direction').setSFVec3f([math.cos(az) * math.cos(el), math.sin(az) * math.cos(el), -math.sin(el)])
        sun.getField('intensity').setSFFloat(rng.uniform(0.2, 1.6))
        sun.getField('castShadows').setSFBool(rng.random() < 0.6)
        sun.getField('color').setSFColor([rng.uniform(0.85, 1), rng.uniform(0.85, 1), rng.uniform(0.85, 1)])
        self.sv.getFromDef('FILL').getField('intensity').setSFFloat(rng.uniform(0.0, 0.8))
        lamp = self.sv.getFromDef('LAMP')
        lamp.getField('intensity').setSFFloat(rng.uniform(0.0, 1.5))
        lamp.getField('location').setSFVec3f([rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(1.5, 2.8)])
        bg = self.sv.getFromDef('BG')
        bg.getField('luminosity').setSFFloat(rng.uniform(0.3, 1.5))
        rgb = self.sv.getFromDef('RGB')
        rgb.getField('noise').setSFFloat(rng.choice([0.0, 0.005, 0.01, 0.02, 0.035]))
        rgb.getField('exposure').setSFFloat(rng.uniform(0.6, 1.6))

    def clear(self):
        for n in self.nodes:
            n.remove()
        self.nodes = []

    def build_scene(self):
        self.clear()
        objs = []
        u = rng.random()
        kinds = []
        if u > 0.05:
            if rng.random() < 0.85:
                kinds.append('holder')
            kinds += ['table'] * rng.choices([0, 1, 2], [0.2, 0.6, 0.2])[0]
            if not kinds:
                kinds.append(rng.choice(['holder', 'table']))
        kinds += rng.choices(['lookalike', 'blackbox', 'stool', 'chair', 'bin', 'cardboard'],
                             [0.35, 0.15, 0.15, 0.12, 0.12, 0.11], k=rng.randint(1, 6))
        kinds += rng.choices(['powerstrip', 'person', 'worktable'], [0.4, 0.3, 0.3], k=rng.randint(0, 3))
        placed = []
        for i, kind in enumerate(kinds):
            o = make_object(kind)
            for _ in range(60):
                x, y = rng.uniform(-3.6, 3.6), rng.uniform(-3.6, 3.6)
                if all(math.hypot(x - p['x'], y - p['y']) > o['radius'] + p['radius'] + 0.15 for p in placed):
                    break
            else:
                continue
            o.update(x=x, y=y, yaw=rng.uniform(-math.pi, math.pi), id=len(placed) + 1)
            # 물체마다 다른 분할 색 (정답 없는 물체는 색 없음 -> 분할 영상에서 배경)
            o['rec'] = [o['id'] / 64.0, 1.0 - o['id'] / 64.0, 0.5] if o['cls'] else None
            self.root.importMFNodeFromString(-1, solid(f'obj{o["id"]}', x, y, o['yaw'], o['parts'], o['rec']))
            self.nodes.append(self.root.getMFNode(-1))
            if o['extra']:
                self.root.importMFNodeFromString(-1, solid(f'items{o["id"]}', x, y, o['yaw'], o['extra']))
                self.nodes.append(self.root.getMFNode(-1))
            placed.append(o)
        self.objs = placed

    def place_camera(self):
        targets = [o for o in self.objs if o['cls'] in ('holder', 'table')]
        for _ in range(100):
            if targets and rng.random() < 0.8:
                t = rng.choice(targets)
                d = rng.choice([rng.uniform(0.45, 1.5), rng.uniform(0.45, 3.6)])
                a = rng.uniform(-math.pi, math.pi)
                cx, cy = t['x'] + d * math.cos(a), t['y'] + d * math.sin(a)
                yaw = math.atan2(t['y'] - cy, t['x'] - cx) + rng.gauss(0, 0.3)
            else:
                cx, cy = rng.uniform(-4, 4), rng.uniform(-4, 4)
                yaw = rng.uniform(-math.pi, math.pi)
            if abs(cx) > 4.6 or abs(cy) > 4.6:
                continue
            if all(math.hypot(cx - o['x'], cy - o['y']) > o['radius'] + 0.12 for o in self.objs):
                break
        h = rng.uniform(0.165, 0.195)
        pitch = rng.uniform(-0.03, 0.07)   # + = 아래를 봄
        roll = rng.gauss(0, 0.012)
        R = cam_R(yaw, pitch, roll)
        self.me.getField('translation').setSFVec3f([cx, cy, h])
        self.me.getField('rotation').setSFRotation(rot_axis_angle(R))
        self.me.resetPhysics()
        return dict(x=cx, y=cy, z=h, yaw=yaw, pitch=pitch, roll=roll)

    def grab(self):
        top, left = CROP
        rgb = np.frombuffer(self.cam.getImage(), np.uint8).reshape(self.cam.getHeight(), self.cam.getWidth(), 4)
        rgb = rgb[top:top + H, left:left + W, :3].copy()
        seg = np.frombuffer(self.cam.getRecognitionSegmentationImage(), np.uint8).reshape(
            self.cam.getHeight(), self.cam.getWidth(), 4)[top:top + H, left:left + W, :3]
        dep = np.ctypeslib.as_array(self.rf.getRangeImage(data_type='buffer'), (self.rf.getHeight(), self.rf.getWidth()))
        dep = np.array(dep[top:top + H, left:left + W], np.float32)
        return rgb, seg, dep

    def labels(self, seg):
        out = []
        segf = seg.astype(np.int16)
        for o in self.objs:
            if not o['cls']:
                continue
            bgr = np.array([o['rec'][2], o['rec'][1], o['rec'][0]]) * 255.0
            m = np.all(np.abs(segf - bgr) <= 3, axis=2)
            n = int(m.sum())
            if n < 120:
                continue
            ys, xs = np.nonzero(m)
            x0, x1, y0, y1 = int(xs.min()), int(xs.max()) + 1, int(ys.min()), int(ys.max()) + 1
            if x1 - x0 < 6 or y1 - y0 < 5:
                continue
            out.append(dict(id=o['id'], cls=o['cls'], kind=o['kind'], bbox=[x0, y0, x1, y1], pixels=n,
                            truncated=bool(x0 == 0 or y0 == 0 or x1 == W or y1 == H)))
        return out

    def run(self):
        k = len(os.listdir(os.path.join(OUT, 'images')))
        print(f'[capture] out={OUT} start={k} target={N}', flush=True)
        while k < N:
            self.randomize_env()
            self.build_scene()
            self.sv.step(self.dt)
            for _ in range(VIEWS):
                cam = self.place_camera()
                self.sv.step(self.dt)
                self.sv.step(self.dt)
                rgb, seg, dep = self.grab()
                labs = self.labels(seg)
                if not labs and rng.random() < 0.7:   # 빈 사진은 일부만 남김 (배경 예시)
                    continue
                name = f'{SEED:03d}_{k:06d}'
                cv2.imwrite(os.path.join(OUT, 'images', name + '.jpg'), rgb, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(75, 95)])
                valid = np.isfinite(dep) & (dep >= DEPTH_MIN) & (dep <= DEPTH_MAX) & self.depth_area
                cv2.imwrite(os.path.join(OUT, 'depth', name + '.png'), np.where(valid, np.round(dep * 1000), 0).astype(np.uint16))
                with open(os.path.join(OUT, 'labels', name + '.txt'), 'w') as f:
                    for l in labs:
                        x0, y0, x1, y1 = l['bbox']
                        f.write(f'{CLASSES[l["cls"]]} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} {(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}\n')
                gt = dict(camera=cam, K=[FX, FY, CX, CY], labels=labs,
                          objects=[{kk: o[kk] for kk in ('id', 'kind', 'cls', 'x', 'y', 'yaw', 'L', 'W', 'top') if kk in o}
                                   | {kk: o.get(kk) for kk in ('legs', 'n_items', 'thick')} for o in self.objs])
                with open(os.path.join(OUT, 'gt', name + '.json'), 'w') as f:
                    json.dump(gt, f)
                k += 1
                if k % 100 == 0:
                    print(f'[capture] {k}/{N}', flush=True)
                if k >= N:
                    break
        print('[capture] done', flush=True)
        self.sv.simulationQuit(0)


if __name__ == '__main__':
    Capture().run()
