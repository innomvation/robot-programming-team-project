# 사용: python3 calib_solve.py ../data/wrist_calib   (c*.jpg 사진, q*.txt 관절각, disc.json 컵 윗면 타원)
# 2026-11-07 결과: 점을 풀면 11~13 px 이지만 높이가 6 cm 틀림, 손으로 맞춘 점으로 고정하면 29 px -> 팔 각도 계산(FK) 오차가 커서 미완.
# 손목 카메라 자가 보정: 고정된 점(맨 위 컵 윗면 중심)을 여러 팔 자세에서 본 픽셀로
# 카메라 위치(그리퍼 기준)·방향·초점거리와 그 점의 위치를 함께 맞춘다.
import json, math, os, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../ts_webots_sim/scripts'))
import omx_ik as k

D = sys.argv[1]
UP = 0.085            # 사용자 측정: 손가락 끝 가운데 -> 렌즈, 그리퍼 축을 따라 손목 쪽으로 8.5 cm
DISC = 0.053          # 종이컵 밑면(엎었을 때 윗면) 지름 (확인 필요, 시뮬 실물 값 0.0265 반지름)
disc = json.load(open(D + '/disc.json'))
import re
Q = {int(i): [float(v) for v in re.findall(r'-?\d+\.?\d*(?:e-?\d+)?', open(D + '/q%s.txt' % i).read())[:5]] for i in disc}


def rot(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis); x, y, z = axis; c, s = math.cos(a), math.sin(a); C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def tool_frame(q):
    q1, q2, q3, q4, q5 = q
    p = np.array(k.fk(q))
    a = q2 + q3 + q4                                     # 그리퍼가 수평에서 아래로 숙인 각
    d = np.array([math.cos(q1), math.sin(q1), 0.0])      # 팔이 향한 수평 방향
    x = d * math.cos(a) + np.array([0, 0, -math.sin(a)])  # 손가락 방향
    y = np.array([-math.sin(q1), math.cos(q1), 0.0])     # 팔 평면에 수직 (왼쪽)
    R = np.c_[x, y, np.cross(x, y)]
    R = R @ rot([1, 0, 0], q5)                           # 손목 롤
    return p, R


def euler(a, b, c):
    return rot([0, 0, 1], a) @ rot([0, 1, 0], b) @ rot([1, 0, 0], c)


disc = {int(a): b for a, b in disc.items()}
ids = sorted(disc)
import omx_ik as _k
_g = [1.3146, 0.6934, -0.5308, 1.5018, 0.0046]
_t = _k.fk(_g)
FIX = (_t[0], _t[1], _t[2] + 0.046)   # 손으로 맞춘 잡기 자세의 손끝 = 컵 몸통 가운데 -> 윗면 중심은 4.6 cm 위
obs = np.array([disc[i][:2] for i in ids])
maj = np.array([disc[i][2] for i in ids])
F = {i: tool_frame(Q[i]) for i in ids}


def project(par, i):
    py, pz, ea, eb, ec, f, k1 = par
    X, Y, Z = FIX
    p, R = F[i]
    c = p + R @ np.array([-UP, py, pz])
    Rc = R @ euler(ea, eb, ec)                           # 카메라 축: z 앞, x 오른쪽, y 아래 (OpenCV)
    v = Rc.T @ (np.array([X, Y, Z]) - c)
    xn, yn = v[0] / v[2], v[1] / v[2]; d = 1 + k1 * (xn * xn + yn * yn)
    return np.array([f * xn * d + 319.5, f * yn * d + 239.5]), v[2]


def res(par):
    out = []
    for j, i in enumerate(ids):
        uv, depth = project(par, i)
        out += list((uv - obs[j]) / 4.0)                 # 픽셀 (약 4 px 오차 기준)
        out.append((par[5] * DISC / max(depth, 1e-3) - maj[j]) / 30.0)   # 원 크기 = 거리
        if depth <= 0: out.append(100.0)
    return np.array(out)


rng = np.random.default_rng(0)
best = None
for t in range(400):
    x0 = [rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), *rng.uniform(-math.pi, math.pi, 3), rng.uniform(300, 700),
          0.0]
    try:
        r = least_squares(res, x0, loss='soft_l1', f_scale=1.0,
                          bounds=([-0.25, -0.25, -10, -10, -10, 150, -0.6], [0.25, 0.25, 10, 10, 10, 1500, 0.6]))
    except Exception:
        continue
    if best is None or r.cost < best.cost:
        best = r
par = best.x
px = np.array([np.linalg.norm(project(par, i)[0] - obs[j]) for j, i in enumerate(ids)])
py, pz, ea, eb, ec, f, k1 = par
X, Y, Z = FIX
print('렌즈 왜곡 k1 %.3f' % k1)
p, R = F[ids[0]]
Rc = euler(ea, eb, ec)
axis_in_tool = Rc[:, 2]
print('픽셀 오차 평균 %.1f px, 최대 %.1f px' % (px.mean(), px.max()))
print('카메라 위치 (그리퍼 기준, 손가락 방향 x / 왼쪽 y / z): (%.3f, %.3f, %.3f) m' % (-UP, py, pz))
print('카메라 광축 (그리퍼 기준): (%.2f, %.2f, %.2f) -> 손가락 방향과 %.0f도' % (*axis_in_tool, math.degrees(math.acos(np.clip(axis_in_tool[0], -1, 1)))))
print('초점거리 %.0f px -> 가로 화각 %.0f도' % (f, math.degrees(2 * math.atan(320 / f))))
print('맨 위 컵 윗면 중심 (팔 좌표): (%.3f, %.3f, %.3f), 바닥에서 %.3f m' % (X, Y, Z, Z + 0.145))
json.dump({'up': UP, 'py': py, 'pz': pz, 'euler': [ea, eb, ec], 'f': f, 'k1': k1, 'point': [X, Y, Z], 'px_err_mean': float(px.mean())},
          open(D + '/calib_result.json', 'w'))
