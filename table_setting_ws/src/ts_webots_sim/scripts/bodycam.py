#!/usr/bin/env python3
"""본체 깊이 카메라(Orbbec DaBai DC1)로 식기함 판을 멀리서(0.5~3 m) 보고 LIMO 자세를 고치는 계산 (SCEN_BODYCAM=1, 11/18 리드).

- 깊이 영상: /camera/depth/image_raw (16UC1 mm, 컬러에 맞춘 640x480, fx = fy = 490.9, cx 317.5, cy 217.4 — limo_sensors.py 와 같은 값).
  카메라(컬러 광학 중심) 위치 = LIMO 몸체 기준점에서 (0.09615, -0.015, 0.030) (protos/LimoOmx.proto). 좌우 화각 ±33도, 깊이 0.3~3 m.
- 잡음: 시뮬 깊이는 잡음이 없어서 여기서 넣는다. 거리 비례 σ = NOISE_K · d² (기본 0.005 → 1 m 5 mm, 2 m 2 cm, 3 m 4.5 cm). 실물 값은 확인 필요
  (Orbbec 스테레오 계열은 거리 제곱에 비례해 커짐). 픽셀마다 독립 + 2 % 픽셀은 빠짐(0).
- 판 재기: 판 높이 띠(판 윗면 −2.5 cm ~ +0.5 cm, 판 두께 1 cm + 다리 윗부분)의 점을 바닥 평면에 내려, 가장 많은 점이 올라가는 직선(RANSAC) =
  판 앞면. 직선 방향 -> 방향(yaw), 직선까지 거리 -> 앞뒤, 직선 위 점의 양 끝(판 모서리) -> 옆. 지도에서 아는 판 앞면 모서리 2개와 맞춰 LIMO 월드 자세를 구한다.
- 쓰는 법: correct_goal(목표 자세, 지금 믿는 자세, 깊이) -> 고친 목표 자세 (물체 지도에서 받은 목표를 고치는 함수로 쓰게 입력·출력을 단순하게).
  출발 위치 정하기는 다른 작업(feature/semantic-map-1118)이 맡음."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenario_layout as L  # noqa: E402

FX = FY = 490.8955383300781
CX, CY = 317.5404357910156, 217.3939208984375
W, H = 640, 480
ROWS = (22, 400)                 # 깊이가 있는 줄 (limo_sensors DEPTH_ROWS)
CAM = np.array([0.09615, -0.015, 0.030])
HFOV = math.atan(CX / FX)        # 33도
DMIN, DMAX = 0.3, 3.0
NOISE_K = float(os.environ.get('SCEN_BODYCAM_NOISE', '0.005'))


def add_noise(d, rng):
    """d (H, W) m. 거리 제곱 비례 잡음 + 빠진 픽셀."""
    out = d + rng.normal(0, 1, d.shape) * NOISE_K * d * d
    out[rng.random(d.shape) < 0.02] = 0.0
    out[(d < DMIN) | (d > DMAX)] = 0.0
    return out


def to_points(d, stride=2):
    """깊이 (H, W) m -> 몸체 좌표 점 (N, 3). 광학 좌표 (x 오른쪽, y 아래, z 앞) -> 몸체 (x 앞, y 왼쪽, z 위)."""
    v, u = np.mgrid[ROWS[0]:ROWS[1]:stride, 0:W:stride]
    z = d[ROWS[0]:ROWS[1]:stride, 0:W:stride]
    ok = z > 0
    u, v, z = u[ok], v[ok], z[ok]
    x = (u - CX) / FX * z
    y = (v - CY) / FY * z
    return np.stack([CAM[0] + z, CAM[1] - x, CAM[2] - y], 1)


def board_face(pose_est):
    """지도에서 아는, 지금 자세에서 보이는 판 앞면 (가장 가까운 변) 의 두 모서리 (월드 xy). 판 = x 0..size_x, y ±size_y/2."""
    x0, x1 = L.HOLDER_X
    y0, y1 = L.HOLDER_Y
    edges = [((x0, y0), (x0, y1)), ((x1, y0), (x1, y1)), ((x0, y0), (x1, y0)), ((x0, y1), (x1, y1))]
    p = np.array(pose_est[:2])
    best = None
    for a, b in edges:
        m = (np.array(a) + np.array(b)) / 2
        n = np.array([-(b[1] - a[1]), b[0] - a[0]])
        n /= np.linalg.norm(n)
        if n @ (m - np.array([(x0 + x1) / 2, (y0 + y1) / 2])) < 0:
            n = -n
        facing = n @ (p - m)            # 밖을 향한 면만 보임
        if facing > 0 and (best is None or np.linalg.norm(p - m) < best[0]):
            best = (np.linalg.norm(p - m), np.array(a), np.array(b))
    return best[1], best[2]


def ransac_line(P, rng, iters=200, tol=0.01):
    best = None
    for _ in range(iters):
        i, j = rng.choice(len(P), 2, replace=False)
        d = P[j] - P[i]
        n = np.linalg.norm(d)
        if n < 0.05:
            continue
        d /= n
        nn = np.array([-d[1], d[0]])
        inl = np.abs((P - P[i]) @ nn) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    return best


def measure(depth_m, pose_est, rng, noise=True):
    """깊이 한 장 -> (고친 LIMO 월드 자세 (x, y, yaw deg), 정보 dict) 또는 (None, 이유).
    pose_est = 지금 믿는 자세 (보이는 앞면 고르기·대략 맞추기에만 씀)."""
    d = add_noise(depth_m, rng) if noise else depth_m
    P = to_points(d)
    zt = L.TOP - L.LIMO_Z
    band = P[(P[:, 2] > zt - 0.025) & (P[:, 2] < zt + 0.005)]
    if len(band) < 80:
        return None, '판 높이 점 %d 개 (판이 안 보임)' % len(band)
    xy = band[:, :2]
    # 지도에서 아는 앞면 근처(믿는 자세 기준 25 cm 안)만: 뒤 벽·식탁 같은 다른 직선을 빼려고 (위치 추정 오차 10 cm 까지 견딤)
    A0, B0 = board_face(pose_est)
    inv = inverse(pose_est)
    a_b, b_b = np.array(compose(inv, (A0[0], A0[1], 0))[:2]), np.array(compose(inv, (B0[0], B0[1], 0))[:2])
    seg = b_b - a_b
    tt = np.clip(((xy - a_b) @ seg) / (seg @ seg), -0.2, 1.2)
    near = np.linalg.norm(xy - (a_b + tt[:, None] * seg), axis=1) < 0.25
    xy = xy[near]
    if len(xy) < 60:
        return None, '앞면 근처 점 %d 개' % len(xy)
    inl = ransac_line(xy, rng)
    if inl is None or inl.sum() < 60:
        return None, '앞면 직선 없음'
    Q = xy[inl]
    c = Q.mean(0)
    _, _, vt = np.linalg.svd(Q - c)
    dirb = vt[0]
    t = (Q - c) @ dirb
    ea, eb = c + dirb * np.percentile(t, 1), c + dirb * np.percentile(t, 99)    # 직선 위 양 끝 = 판 모서리 (몸체)
    A, B = board_face(pose_est)                                                  # 지도 모서리 (월드)
    # 몸체 -> 월드 방향 맞추기: 몸체 직선 방향과 지도 앞면 방향 (두 방향 중 지금 자세에 가까운 쪽)
    yaw_e = math.radians(pose_est[2])
    wa = math.atan2(B[1] - A[1], B[0] - A[0])
    ba = math.atan2(eb[1] - ea[1], eb[0] - ea[0])
    yaw = wa - ba
    if abs(math.atan2(math.sin(yaw - yaw_e), math.cos(yaw - yaw_e))) > math.pi / 2:
        yaw += math.pi
        ea, eb = eb, ea
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    length = np.linalg.norm(eb - ea)
    face_len = np.linalg.norm(B - A)
    # 위치: 앞면 직선까지 거리(정확) + 옆은 보인 양 끝의 가운데 (한쪽 끝이 화면 밖이면 그쪽은 못 믿음 -> 안쪽 끝 기준)
    mid_b = (ea + eb) / 2
    mid_w = (A + B) / 2
    if length < face_len - 0.03:     # 한쪽이 잘림: 화면 가운데에 가까운 끝을 모서리로 봄
        ang = [abs(math.atan2(e[1] - CAM[1], e[0] - CAM[0])) for e in (ea, eb)]
        if ang[0] < ang[1]:
            mid_b, mid_w = ea, A
        else:
            mid_b, mid_w = eb, B
    pos = mid_w - R @ mid_b
    info = {'n': int(inl.sum()), 'face_len_seen': round(float(length), 3), 'dist': round(float(np.linalg.norm(mid_b)), 2)}
    return (float(pos[0]), float(pos[1]), math.degrees(yaw)), info


def sees_board(pose, margin_deg=4.0):
    """이 자세에서 판 윗면 네 모서리가 좌우 화각(±33도 - 여유) 안·깊이 범위 안인가 + 앞면을 보는 각."""
    x0, x1 = L.HOLDER_X
    y0, y1 = L.HOLDER_Y
    yaw = math.radians(pose[2])
    cx, cy = pose[0] + math.cos(yaw) * CAM[0] - math.sin(yaw) * CAM[1], pose[1] + math.sin(yaw) * CAM[0] + math.cos(yaw) * CAM[1]
    worst, dmin, dmax = 0.0, 9, 0
    for px, py in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
        b = math.atan2(py - cy, px - cx) - yaw
        b = math.degrees(math.atan2(math.sin(b), math.cos(b)))
        worst = max(worst, abs(b))
        d = math.hypot(px - cx, py - cy)
        dmin, dmax = min(dmin, d), max(dmax, d)
    return worst <= math.degrees(HFOV) - margin_deg and dmin >= DMIN + 0.2 and dmax <= DMAX, worst, dmin


def compose(a, b):
    """2D 자세 합성 a ∘ b (x, y, yaw deg)."""
    t = math.radians(a[2])
    return (a[0] + math.cos(t) * b[0] - math.sin(t) * b[1], a[1] + math.sin(t) * b[0] + math.cos(t) * b[1], a[2] + b[2])


def inverse(a):
    t = math.radians(a[2])
    return (-(math.cos(t) * a[0] + math.sin(t) * a[1]), -(-math.sin(t) * a[0] + math.cos(t) * a[1]), -a[2])


def correct_goal(goal, pose_est, depth_m, rng=None, noise=True):
    """물체 지도·배치에서 받은 주차 목표 goal (월드, 지금 믿는 자세 기준) -> 판을 보고 고친 목표 (같은 기준).
    지금 믿는 자세가 Δ 만큼 틀렸으면(실제 = 잰 자세) 같은 판 기준 자리에 서려면 믿는 좌표로 goal' = est ∘ meas⁻¹ ∘ goal 로 가야 한다.
    반환 (goal', 잰 자세 또는 None, 정보/이유)."""
    rng = rng or np.random.default_rng()
    meas, info = measure(depth_m, pose_est, rng, noise)
    if meas is None:
        return goal, None, info
    g2 = compose(pose_est, compose(inverse(meas), goal))
    return g2, meas, info


if __name__ == '__main__':
    print('HOME %s 에서 판 모서리 최대 각 %.1f도, 가장 가까운 모서리 %.2f m' % (L.HOME, *sees_board(L.HOME)[1:]))
