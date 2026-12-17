#!/usr/bin/env python3
"""인식 + 계산 집기 (SCEN_GRASP=percep): 손목 카메라 한 장 -> 물건 xy -> IK 로 쥐기 자세. Webots·ROS 와 상관없는 계산만 모은 곳.

순서 (pick() 생성기):
  1. 대략 위치(확정 배치 자리) 위 '보는 자세' 로 간다 (손끝이 물건 윗면 위 약 10~15 cm, 물건 전체가 화면 안에 들어오는 자세를 계산).
  2. 손목 화면(postproc.realize 를 거친 실물처럼 보이는 화면)에서 흰 덩어리를 찾고, 모형 윤곽을 화면에 그려 겹치게 맞춰 xy 를 구한다.
     컵 = 엎은 종이컵 원뿔대, 접시 = 테두리 원 (테두리 점을 판 높이 평면으로 되돌려 원 맞추기 -> 원기둥 윤곽으로 다듬기).
  3. 잰 위치가 보던 곳에서 1 cm 넘게 떨어졌으면 그 위로 더 가까이 가서 한 번 더 잰다 (2단계).
  4. scenario_layout.plan_pick 에 잰 xy 를 넣어 쥐기 계획 (컵 = 시범 손 방향, 접시 = SCEN_PLATE_VERTICAL 수직 테두리).
  5. 내려가 쥐고 그리퍼 위치로 잡음 판정. 빈손이면 열고 보는 자세로 올라가 다시 재고, 최대 2번 더.
  검출이 안 되면 '인식 실패' 로 끝낸다 -> FALLBACK 자리 (나중에 ACT 정책으로 넘길 곳).

카메라 값: CAMS['sim'] = 시뮬 손목 카메라와 같은 값 (config real_look.camera = 실물처럼 바꾼 화면을 만든 값, 정답),
          CAMS['real'] = 실물 시범 영상에서 맞춘 추정값 (11/18 분석 calib4: 컵 위치 두 곳에서 따로 맞춘 값의 평균, k1 은 안 맞춤).
좌표: LIMO 몸체 기준점 (x 앞, y 왼쪽, z 위) = omx_ik / cam_model 과 같음. 월드 <-> 몸체는 scenario_layout.to_base/to_world.

생성기 약속: yield ('arm', T, [q..]) | ('grip', g, T) | ('image',) -> (BGR 영상, 그때 관절 5개) | ('gripper',) -> 그리퍼 위치 (rad)
            | ('log', 문자열).  반환값 = 결과 dict (ok, reason, est, tries, looks, t_*).
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'real_look'))
import cam_model as M  # noqa: E402
import env_config  # noqa: E402
import omx_ik  # noqa: E402
import scenario_layout as L  # noqa: E402

_RL = env_config.load()['real_look']['camera']
_EXT = env_config.load()['robot'].get('camera_bracket_extension', 0.05)
CAMS = {
    'sim': dict(fov=_RL['fov'], pitch=_RL['pitch'], yaw=_RL['yaw'], roll=_RL['roll'], k1=_RL['k1'], ext=_EXT),
    # calib4.json (11/18 가능성 분석): fit_pos1 {fov .6998 pitch .8758 yaw -.0962 roll .2343}, fit_pos2 {.7634 .8642 -.0697 .0366}
    'real': dict(fov=0.7316, pitch=0.8700, yaw=-0.0830, roll=0.1355, k1=0.0, ext=0.05),
}

TOP = L.TOP
CUP = (L.I['cup_rim_d'] / 2, L.I['cup_base_d'] / 2, L.I['cup_h'])      # 엎은 컵: 아래(입구) 반지름, 위 반지름, 높이
PLATE_RO = L.PLATE_R if L.PLATE_FLAT else L.PLATE_WALL_R + L.PLATE_WALL_T / 2   # 접시 바깥 반지름 (일회용 7 cm, 오목한 접시 6.8 cm)
PLATE_H = L.PLATE_LIP_Z + L.PLATE_SHEET_T if L.PLATE_FLAT else L.I['plate_h']
Z_OBJ = TOP + 0.0005                                                     # 물건 바닥 높이 (월드)
GRIP_HELD_MARGIN = 0.03         # scenario_runner 와 같음: 닫기 명령보다 이만큼 덜 닫혔으면 잡음
MAX_RETRY = 2                   # 빈손이면 다시 재고 최대 2번 더
RELOOK_CM = 1.0                 # 보던 곳에서 이보다 멀면 가까이 가서 다시 잰다
FOLD = L.FOLD
SW, SH = 320, 240               # 윤곽 맞추기 해상도 (원본 640x480 의 절반)


# ------------------------------------------------------------------ 모양
STICKS = ('spoon', 'chopsticks')
STICK_LEN = {'spoon': L.I['spoon_len'], 'chopsticks': L.I['chop_len']}
HOLDER_RIM = TOP + L.I['cup_h']          # 수저통(세운 종이컵) 윗 테두리 높이 (월드)
STICK_THIN = {'spoon': 0.004, 'chopsticks': L.I['chop_t']}   # 손잡이 얇은 쪽 (숟가락 4 mm, 포장 젓가락 9 mm)


def solid_points(item, xy_base):
    """물건 모양 점 (몸체 좌표). 둘 다 볼록한 입체라 화면 윤곽 = 점들을 비춘 것의 볼록 껍질.
    수저 = 통 위로 나온 부분 (통 테두리 ~ 위 끝, 반지름 1.5 cm 원기둥: 보는 자세 계산용)."""
    z0 = Z_OBJ - L.LIMO_Z
    if item in STICKS:
        zr = HOLDER_RIM - L.LIMO_Z
        return M.cone_points((xy_base[0], xy_base[1], zr), 0.015, 0.015, L.STICK_BOTTOM + STICK_LEN[item] - HOLDER_RIM, n=16)
    if item == 'cup':
        return M.cone_points((xy_base[0], xy_base[1], z0), CUP[0], CUP[1], CUP[2], n=40)
    return M.cone_points((xy_base[0], xy_base[1], z0), PLATE_RO, PLATE_RO, PLATE_H, n=48)


def silhouette(q, P, item, xy_base, Tc=None):
    Tc = M.camera(q, P) if Tc is None else Tc
    uv = M.project(Tc, solid_points(item, xy_base), P)
    m = np.zeros((SH, SW), np.uint8)
    ok = ~np.isnan(uv[:, 0])
    if ok.sum() < 4:
        return m, 0.0
    pts = uv[ok] * (SW / M.W)
    hull = cv2.convexHull(pts.astype(np.float32)).astype(np.int32)
    cv2.fillConvexPoly(m, hull, 1)
    inside = np.mean((uv[ok, 0] >= 0) & (uv[ok, 0] < M.W) & (uv[ok, 1] >= 0) & (uv[ok, 1] < M.H)) * ok.mean()
    return m, float(inside)


# ------------------------------------------------------------------ 화면 -> 흰 덩어리
def white_mask(img):
    """흰 종이컵·흰 접시 (밝고 색이 거의 없음). 판(검정 우드락)·줄무늬 수저통·팔(짙은 회색)은 빠진다. real_mask.py 와 같은 문턱."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lab_b = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[..., 2]
    # + 노란기 없음 (Lab b* < 129): 바닥(베이지, b* 132)이 흰 컵(b* 124~125)과 붙어 한 덩어리가 되는 것을 막음. 실물 바닥 색에서 다시 확인 필요
    m = ((hsv[..., 2] > 160) & (hsv[..., 1] < 60) & (lab_b < 129)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return m


def blobs(mask, min_area=1500):
    n, lab, st, cen = cv2.connectedComponentsWithStats(mask)
    return [(lab == i, cen[i]) for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= min_area]


# ------------------------------------------------------------------ 광선 / 평면
def unproject(Tc, uv, P):
    P = {**M.DEFAULT, **P}
    f = (M.W / 2) / math.tan(P['fov'] / 2)
    x, y = (uv[0] - M.W / 2) / f, (uv[1] - M.H / 2) / f
    xn, yn = x, y
    for _ in range(10):                                   # 왜곡 거꾸로 (cam_model.project 와 같은 식)
        r2 = (xn * xn + yn * yn) * (f / (M.W / 2)) ** 2
        d = 1 + P['k1'] * r2 + P['k2'] * r2 * r2
        xn, yn = x / d, y / d
    dw = Tc[:3, :3] @ np.array([1.0, -xn, -yn])
    return Tc[:3, 3], dw / np.linalg.norm(dw)


def plane_hit(Tc, uv, z_base, P):
    o, d = unproject(Tc, uv, P)
    if d[2] > -1e-3:
        return None
    return o + (z_base - o[2]) / d[2] * d


def circle_fit(p):
    A = np.c_[2 * p[:, 0], 2 * p[:, 1], np.ones(len(p))]
    s = np.linalg.lstsq(A, (p ** 2).sum(1), rcond=None)[0]
    c = s[:2]
    return c, math.sqrt(max(s[2] + c @ c, 0.0))


# ------------------------------------------------------------------ 윤곽 맞추기
def fit_xy(q, P, item, comp_small, xy0, span=0.03):
    """모형 윤곽과 덩어리의 IoU 가 가장 큰 xy (몸체 좌표). 거친 격자 -> 고운 격자 (scipy 없이)."""
    Tc = M.camera(q, P)
    cache = {}

    def iou(xy):
        k = (round(xy[0], 5), round(xy[1], 5))
        if k not in cache:
            s, _ = silhouette(q, P, item, xy, Tc)
            i = np.logical_and(s, comp_small).sum()
            u = np.logical_or(s, comp_small).sum()
            cache[k] = i / u if u else 0.0
        return cache[k]
    best = np.array(xy0, float)
    for step in (span / 3, 0.004, 0.0015, 0.0005):
        cand = [best + [dx * step, dy * step] for dx in range(-3, 4) for dy in range(-3, 4)]
        best = max(cand, key=iou)
    return best, iou(best)


# ------------------------------------------------------------------ 수저 (손잡이 끝 + 통)
HOLDER = (L.I['cup_base_d'] / 2, L.I['cup_rim_d'] / 2, L.I['cup_h'])   # 세운 종이컵 통: 아래 반지름, 위 반지름, 높이
TIP_SEG = {'chopsticks': 0.017, 'spoon': 0.02}   # 손잡이 끝 색 덩어리 가운데 ~ 위 끝 (축 방향 m): 젓가락 = 나무색 끝 3.4 cm 의 가운데,
                                                 # 숟가락 = 위에서 보이는 흰 손잡이 (대부분 윗면) -> 2 cm 로 둠 (추정, 시뮬에서 오차로 확인)
LAST = {}                                        # 마지막으로 잰 수저 축 (쥐기 방향 맞추기에 씀)
HOLDER_AIM = {}                                  # 수저통 대략 위치 (월드 xy, pick 이 넣음)


def tip_mask(img, item):
    """수저 손잡이 끝: 젓가락 = 나무색 끝 (주황·노랑, H 15~30), 숟가락 = 흰 손잡이 (색 거의 없음 S<14, 통 안쪽 베이지 S 23 와 구분).
    실물 색에서 다시 정해야 함 (실물 젓가락 포장지·숟가락 색 확인 필요)."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    if item == 'chopsticks':
        m = ((hsv[..., 0] >= 15) & (hsv[..., 0] <= 32) & (hsv[..., 1] > 55) & (hsv[..., 2] > 130))
    else:
        lab_b = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[..., 2]
        m = ((hsv[..., 2] > 170) & (hsv[..., 1] < 14) & (lab_b < 131))
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return m


def holder_mask(img, item):
    """수저통 안쪽 (위 테두리 원 안에 보이는 색): 젓가락통 = 연어색 (H 0~12, 170~), 숟가락통 = 밝은 베이지 (S 15~40, V>188, 바닥 V 179 보다 밝음).
    안에 꽂힌 수저 자리는 닫기로 메운다. 시뮬 질감 색 기준 - 실물 통 안쪽 색에서 다시 정해야 함."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h, sat, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    if item == 'chopsticks':
        m = ((h <= 12) | (h >= 170)) & (sat > 60) & (v > 150)
    else:
        m = (h >= 8) & (h <= 22) & (sat >= 15) & (sat <= 40) & (v > 188)
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(m, cs, -1, 1, -1)            # 수저가 가린 구멍 메우기
    return m


def holder_points(xy_base):
    """통 위 테두리 원 (안쪽 반지름, 테두리 높이)."""
    return M.cone_points((xy_base[0], xy_base[1], HOLDER_RIM - L.LIMO_Z), HOLDER[1] - 0.002, HOLDER[1] - 0.002, 0.0, n=32)[:32]


def fit_holder(q, P, comp_small, xy0, span=0.04):
    Tc = M.camera(q, P)

    def iou(xy):
        uv = M.project(Tc, holder_points(xy), P)
        ok = ~np.isnan(uv[:, 0])
        m = np.zeros((SH, SW), np.uint8)
        if ok.sum() > 4:
            cv2.fillConvexPoly(m, cv2.convexHull((uv[ok] * (SW / M.W)).astype(np.float32)).astype(np.int32), 1)
        u = np.logical_or(m, comp_small).sum()
        return np.logical_and(m, comp_small).sum() / u if u else 0.0
    best = np.array(xy0, float)
    for step in (span / 3, 0.004, 0.0015, 0.0005):
        best = max([best + [dx * step, dy * step] for dx in range(-3, 4) for dy in range(-3, 4)], key=iou)
    return best, iou(best)


def detect_stick(img, q, P, item, rough_base, holder_base, gate=0.08):
    """1) 통 위치: 통 덩어리에 세운 종이컵 윤곽 맞추기 -> 통 가운데 (= 수저 아래 끝 자리, 바닥 B).
    2) 손잡이 끝 덩어리 가운데로 가는 광선 위에서 B 와의 거리가 (길이 - TIP_SEG) 인 점 = 끝 가운데 T.
    3) 축 = T - B (기울어진 만큼), 쥘 점 G = 축 위 grip_z 높이. 통 안 수저가 여러 개면 G 가 대략 위치에 가장 가까운 것."""
    Tc = M.camera(q, P)
    hm = holder_mask(img, item)
    n, lab, st, _ = cv2.connectedComponentsWithStats(hm)
    hc = None
    h0 = plane_hit(Tc, M.project(Tc, np.array([[holder_base[0], holder_base[1], HOLDER_RIM - L.LIMO_Z]]), P)[0], HOLDER_RIM - L.LIMO_Z, P) \
        if not np.isnan(M.project(Tc, np.array([[holder_base[0], holder_base[1], HOLDER_RIM - L.LIMO_Z]]), P)).any() else None
    best = None
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] < 1500:
            continue
        small = cv2.resize((lab == i).astype(np.uint8), (SW, SH), interpolation=cv2.INTER_NEAREST).astype(bool)
        cen = plane_hit(Tc, (st[i, 0] + st[i, 2] / 2, st[i, 1] + st[i, 3] / 2), HOLDER_RIM - L.LIMO_Z, P)
        if cen is None:
            continue
        xy, sc = fit_holder(q, P, small, cen[:2])
        if np.linalg.norm(xy - holder_base) < gate and sc > 0.5 and (best is None or sc > best[1]):
            best = (xy, sc)
    dbg = {'holder': None if best is None else (best[0].round(4).tolist(), round(best[1], 3))}
    if best is None:
        return None, '통을 못 찾음', dbg
    hc = best[0]
    B = np.array([hc[0], hc[1], L.STICK_BOTTOM - L.LIMO_Z])
    R = STICK_LEN[item] - TIP_SEG[item]
    tm = tip_mask(img, item)
    n, lab, st, cen = cv2.connectedComponentsWithStats(tm)
    cands = []
    cut = []
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] < 120:
            continue
        x0, y0, w0, h0_ = st[i, :4]
        o, d = unproject(Tc, cen[i], P)
        if x0 <= 2 or y0 <= 2 or x0 + w0 >= M.W - 2 or y0 + h0_ >= M.H - 2:     # 끝이 화면 밖으로 나감 (많이 기울어짐): 그쪽을 다시 봄
            g = plane_hit(Tc, cen[i], L.STICK_BOTTOM + STICK_LEN[item] - 0.03 - L.LIMO_Z, P)
            if g is not None and np.linalg.norm(g[:2] - hc) < 0.12:
                cut.append(g[:2])
            continue
        w = o - B
        bq = w @ d
        disc = bq * bq - (w @ w - R * R)
        if disc < 0:
            continue
        ts = [-bq + math.sqrt(disc), -bq - math.sqrt(disc)]
        T = max([o + t * d for t in ts if t > 0], key=lambda X: X[2], default=None)
        if T is None:
            continue
        a = (T - B) / np.linalg.norm(T - B)
        if a[2] < math.cos(math.radians(45)):
            continue
        G = B + a * (L.I['grip_z'] - L.LIMO_Z - B[2]) / a[2]
        cands.append((G, a, float(np.linalg.norm(G[:2] - rough_base)), int(st[i, cv2.CC_STAT_AREA])))
    dbg['tips'] = [(c[0][:2].round(4).tolist(), round(math.degrees(math.acos(c[1][2])), 1), c[3]) for c in cands]
    good = [c for c in cands if c[2] < gate]
    if not good:
        if cut:
            LAST['reaim'] = (np.mean(cut, 0) + hc) / 2       # 통과 화면 밖 끝의 가운데를 다시 본다
            return None, '손잡이 끝이 화면 끝에 걸림', dbg
        return None, '손잡이 끝을 못 찾음' if not cands else '손잡이 끝이 대략 위치 %d cm 밖' % (gate * 100), dbg
    G, a, _, area = min(good, key=lambda c: c[2])
    LAST['axis'] = a
    LAST['holder'] = hc
    return G[:2], best[1], dbg


def detect(img, q, P, item, rough_base, gate=0.08, holder_base=None):
    if item in STICKS:
        return detect_stick(img, q, P, item, rough_base, holder_base if holder_base is not None else rough_base, gate)
    """img = 실물처럼 바꾼 손목 화면 (BGR 640x480), q = 그때 관절. 반환 (xy 몸체, IoU, 디버그) 또는 (None, 이유, 디버그)."""
    mask = white_mask(img)
    Tc = M.camera(q, P)
    zc = Z_OBJ - L.LIMO_Z + (CUP[2] / 2 if item == 'cup' else PLATE_H)
    cands = []
    for comp, cen in blobs(mask):
        small = cv2.resize(comp.astype(np.uint8), (SW, SH), interpolation=cv2.INTER_NEAREST).astype(bool)
        if item == 'plate':     # 원 맞추기로 처음 값: 덩어리 바깥선 중 화면 끝이 아닌 점 -> 접시 윗면 평면 -> 원
            cs, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            c = max(cs, key=cv2.contourArea)[:, 0, :].astype(float)
            c = c[(c[:, 0] > 3) & (c[:, 1] > 3) & (c[:, 0] < M.W - 4) & (c[:, 1] < M.H - 4)][::3]
            X = [plane_hit(Tc, uv, zc, P) for uv in c]
            X = np.array([x[:2] for x in X if x is not None])
            if len(X) < 20:
                continue
            c0, R = circle_fit(X)
            if not 0.04 < R < 0.11:
                c0 = np.mean(X, 0)
        else:
            h = plane_hit(Tc, cen, zc, P)
            if h is None:
                continue
            c0 = h[:2]
        xy, s = fit_xy(q, P, item, small, c0)
        cands.append((xy, s, float(np.linalg.norm(xy - rough_base))))
    good = [c for c in cands if c[1] > 0.6 and c[2] < gate]
    dbg = {'cands': [(c[0].round(4).tolist(), round(c[1], 3), round(c[2], 3)) for c in cands]}
    if not good:
        return None, ('흰 덩어리 없음' if not cands else '모양이 맞는 덩어리 없음 (IoU>0.6, 대략 위치 %d cm 안)' % (gate * 100)), dbg
    xy, s, _ = min(good, key=lambda c: c[2])
    return xy, s, dbg


# ------------------------------------------------------------------ 보는 자세
def look_pose(item, xy_base, P, near=False, q5=0.0):
    """물건 xy (몸체) 를 화면 가운데쯤에 다 담는 팔 자세. 손끝 높이 = 물건 윗면 위 10~15 cm (가까이 = 6~9 cm).
    점수: 모형 점이 모두 화면 안 + 화면 가운데에 가까움 + 손끝이 물건 바로 위에 가까움."""
    top = Z_OBJ - L.LIMO_Z + (CUP[2] if item == 'cup' else PLATE_H)
    if item in STICKS:
        top = L.STICK_BOTTOM + STICK_LEN[item] - L.LIMO_Z
    hs = (0.06, 0.075, 0.09) if near else (0.10, 0.125, 0.15)
    if item == 'plate':
        hs = tuple(h + 0.05 for h in hs)        # 접시는 지름 14 cm: 더 높이서 봐야 다 들어옴
    j1 = np.array([omx_ik.J1[0], omx_ik.J1_Y])
    u = (np.asarray(xy_base) - j1)
    u = u / np.linalg.norm(u)
    pts = solid_points(item, xy_base)
    best = None
    for h in hs:
        for back in np.arange(-0.04, 0.161, 0.02):          # 손끝을 물건보다 joint1 쪽으로 얼마나 (카메라가 앞을 내려다봄)
            p = np.asarray(xy_base) - u * back
            for pd in range(20, 95, 5):
                try:
                    q = omx_ik.ik_q5(p[0], p[1], top + h, q5, math.radians(pd))
                except ValueError:
                    continue
                Tc = M.camera(q, P)
                uv = M.project(Tc, pts, P)
                if np.isnan(uv).any():
                    continue
                m = 25
                ins = (uv[:, 0] > m) & (uv[:, 0] < M.W - m) & (uv[:, 1] > m) & (uv[:, 1] < M.H - m)
                if item != 'plate' and not ins.all():
                    continue
                if item == 'plate':      # 접시: 쥘 쪽(joint1 쪽) 테두리 반 바퀴 + 70 % 이상이 화면 안이면 됨 (원 맞추기는 반원이면 충분)
                    near_half = (pts[:, :2] - xy_base) @ u < 0
                    if ins.mean() < 0.7 or not ins[near_half].all():
                        continue
                c = uv.mean(0)
                cost = np.hypot(c[0] - M.W / 2, c[1] - M.H / 2) / 100 + abs(back) * 5 + (h - hs[0]) * 3
                if best is None or cost < best[0]:
                    best = (cost, q, h, back, pd)
    if best is None:
        raise ValueError('보는 자세 없음 (%s at %s)' % (item, np.round(xy_base, 3)))
    return best[1], dict(h=best[2], back=best[3], pitch_deg=best[4])


# ------------------------------------------------------------------ 쥐기 계획
def align_q5(item, k, pose, xy_world, axis_world, span=0.6):
    """수저: 손가락 닫는 방향(link5 y)이 잰 손잡이 축에 수직이 되는 손목 돌림 q5 (시범 q5 둘레 ±span 안에서, 시범 손 기울기 그대로).
    축이 곧으면(기울기 0) 시범 q5 와 거의 같다."""
    d = L.DEMO[item][k]
    pg, q5d = L.pitch_of(d['grasp']), d['grasp'][4]
    b = L.to_base(xy_world, pose)
    yaw = math.radians(pose[2])
    a = np.array([math.cos(-yaw) * axis_world[0] - math.sin(-yaw) * axis_world[1],
                  math.sin(-yaw) * axis_world[0] + math.cos(-yaw) * axis_world[1], axis_world[2]])
    best = None
    for q5 in np.linspace(q5d - span, q5d + span, 25):
        try:
            q = omx_ik.ik_q5(b[0], b[1], L.I['grip_z'] - L.LIMO_Z, q5, pg)
        except ValueError:
            continue
        y5 = M.link5(q)[:3, 1]
        c = abs(float(y5 @ a)) + 0.02 * abs(q5 - q5d)
        if best is None or c < best[0]:
            best = (c, q5)
    return None if best is None else best[1]


def plan_at(item, k, pose, xy_world, axis_world=None):
    """scenario_layout.plan_pick 을 물건 xy 만 바꿔서 (컵 = 시범 손 방향 IK, 접시 = 수직 테두리 집기). 확정 배치 값은 되돌린다."""
    obj = L.ITEMS[item][k]
    keep = obj['xy']
    obj['xy'] = (float(xy_world[0]), float(xy_world[1]))
    d = L.DEMO[item][k]
    keep_q = (list(d['grasp']), list(d['pre']))
    try:
        if item in STICKS and axis_world is not None:
            q5 = align_q5(item, k, pose, xy_world, axis_world)
            if q5 is not None:
                d['grasp'][4] += q5 - d['grasp'][4]
                d['pre'][4] = d['grasp'][4]
        return L.plan_pick(item, k, pose)
    finally:
        obj['xy'] = keep
        d['grasp'][:], d['pre'][:] = keep_q


def split_steps(steps):
    """plan_pick 단계 -> (쥐기 전, 닫기 단계, 든 뒤). attach 앞의 grip 이 닫기."""
    i = [s[0] for s in steps].index('attach')
    return steps[:i - 1], steps[i - 1], steps[i + 1:]


def run(steps):
    for st in steps:
        if st[0] in ('arm', 'grip'):
            yield st


# ------------------------------------------------------------------ 집기 절차 (생성기)
def measure(item, pose, P, aim_world, rough_world, stage_note, near=False, gate=0.08):
    """aim 위에서 보고 잰다. 반환 (xy 월드 또는 None, 이유/IoU, 보는 자세)."""
    aim_b = np.array(L.to_base(aim_world, pose))
    rough_b = np.array(L.to_base(rough_world, pose))
    try:
        q_look, info = look_pose(item, aim_b, P, near=near)
    except ValueError as e:
        return None, str(e), None
    yield ('log', '  %s: 보는 자세 손끝 %.0f cm 위, 숙임 %d도' % (stage_note, info['h'] * 100, info['pitch_deg']))
    yield ('arm', 2.0 if not near else 1.2, [q_look])
    img, q_meas = yield ('image',)
    hb = np.array(L.to_base(HOLDER_AIM.get('xy', rough_world), pose)) if item in STICKS else None
    xy_b, s, dbg = detect(img, q_meas, P, item, rough_b, gate=gate, holder_base=hb)
    if xy_b is None:
        yield ('log', '  %s: 인식 실패 - %s %s' % (stage_note, s, dbg))
        return None, s, q_look
    xw = L.to_world(xy_b, pose)
    yield ('log', '  %s: 잰 위치 (%.3f, %.3f), IoU %.2f' % (stage_note, xw[0], xw[1], s))
    return np.array(xw), s, q_look


def pick(item, k, pose, P, rough_world=None):
    """인식 + 계산 집기. pose = LIMO (x, y, yaw deg), P = 카메라 값 dict. 마지막 상태: 들어 올림(성공) 또는 접은 자세(실패)."""
    rough = np.array(rough_world if rough_world is not None else L.ITEMS[item][k]['xy'], float)
    res = {'ok': False, 'reason': '', 'est': None, 'est_list': [], 'tries': 0, 'looks': 0}
    aim, est = rough, None
    if item in STICKS:          # 수저: 처음엔 수저통 칸(배치에서 앎)을 본다
        HOLDER_AIM['xy'] = np.array(L.ITEMS[item][k]['holder_xy'], float)
        aim = HOLDER_AIM['xy']
        LAST.clear()
    for attempt in range(1 + MAX_RETRY):
        res['tries'] = attempt + 1
        yield ('phase', 'look1')
        est, s, q_look = yield from measure(item, pose, P, aim, rough, '%d차 1단계' % (attempt + 1))
        res['looks'] += 1
        if est is None and (attempt == 0 or 'reaim' in LAST):
            # 한 번 더: 손잡이 끝이 화면 끝에 걸렸으면 그쪽으로 옮겨서, 아니면 같은 곳을 다시
            aim2 = np.array(L.to_world(LAST.pop('reaim'), pose)) if 'reaim' in LAST else aim
            est, s, q_look = yield from measure(item, pose, P, aim2, rough, '%d차 1단계(다시)' % (attempt + 1))
            res['looks'] += 1
        if est is None:
            res['reason'] = '인식 실패: %s' % s
            return (yield from handoff_to_act(res))
        if item in STICKS and 'holder' in LAST:
            HOLDER_AIM['xy'] = np.array(L.to_world(LAST['holder'], pose))
        if np.linalg.norm(est - aim) * 100 > RELOOK_CM:     # 2단계: 잰 곳 위로 가까이 가서 다시
            yield ('phase', 'look2')
            # 2단계는 1단계에서 잰 곳 4 cm 안만 본다 (다른 물건·통 안 다른 수저로 바뀌지 않게)
            e2, s2, q2 = yield from measure(item, pose, P, est, est, '%d차 2단계(가까이)' % (attempt + 1), near=True, gate=0.04)
            res['looks'] += 1
            if e2 is not None:
                est, q_look = e2, q2
        res['est'] = est.tolist()
        res['est_list'].append(est.tolist())
        axis_w = None
        if item in STICKS and 'axis' in LAST:
            a, yw = LAST['axis'], math.radians(pose[2])
            axis_w = np.array([math.cos(yw) * a[0] - math.sin(yw) * a[1], math.sin(yw) * a[0] + math.cos(yw) * a[1], a[2]])
            res.setdefault('tilt_est_deg', []).append(round(math.degrees(math.acos(min(1.0, a[2]))), 1))
        try:
            plan = plan_at(item, k, pose, est, axis_w)
        except ValueError as e:
            res['reason'] = '팔이 안 닿음: %s' % e
            yield ('log', '  ' + res['reason'])
            return (yield from handoff_to_act(res))
        pre, close, post = split_steps(plan['steps'])
        if item in STICKS:     # 손잡이가 축을 따라 돌아 있을 수 있음 -> 얇은 쪽보다 더 닫는다 (넓은 쪽이면 그 폭에서 멈춰 '잡음')
            close = ('grip', L.cmd_for_gap(STICK_THIN[item] - 0.006), close[2])
        # 보는 자세에서 바로 쥐기 전 자세로 (plan 의 첫 'arm' 3 s 는 접은 자세 기준이라 짧게)
        pre = [(s[0], min(s[1], 1.5), s[2]) if s[0] == 'arm' else s for s in pre]
        yield ('phase', 'grasp')
        yield from run(pre)
        yield close
        yield ('phase', 'check')
        g = yield ('gripper',)
        held = g > close[1] + GRIP_HELD_MARGIN
        yield ('log', '  그리퍼 %.3f (닫기 %.3f) -> %s' % (g, close[1], '잡음' if held else '빈손'))
        if item == 'plate' and L.PLATE_FLAT:
            # 일회용 접시 입술(2 mm)은 빈손과 그리퍼 위치 차이가 0.02 rad 안팎이라 위치로 판정 못 함 -> 들어 보고 손목 화면으로 확인:
            # 든 뒤에도 같은 자리(2 cm 안)에 접시 윤곽이 그대로 보이면 안 들린 것
            yield from run(post[:1])
            img, q_meas = yield ('image',)
            xy_b, sc, _ = detect(img, q_meas, P, item, np.array(L.to_base(est, pose)), gate=0.02)
            still = xy_b is not None and sc > 0.8
            yield ('log', '  든 뒤 화면 확인: %s' % ('접시가 판에 그대로 (안 들림)' if still else '판 위 그 자리에 접시 없음 -> 들림'))
            if not still:
                res['ok'] = True
                res['plan'] = plan
                res['reason'] = '잡음 (화면 확인)'
                return res
            held = False
        elif held:
            yield from run(post[:1])          # 곧게 들기 (운반 자세는 부르는 쪽에서)
            res['ok'] = True
            res['plan'] = plan                # 놓기 계획(plan_place)이 쓰는 값 (손끝-물건 관계, 운반 자세)
            res['reason'] = '잡음'
            return res
        # 빈손: 열고 위로 빠진 뒤 다시 본다 (aim = 마지막 잰 곳)
        yield ('grip', L.GRIP[item][0], 0.4)
        yield ('arm', 1.2, [pre[1][2][-1]] if len(pre) > 1 and pre[1][0] == 'arm' else [q_look])
        aim = est
    res['reason'] = '빈손 %d번' % (1 + MAX_RETRY)
    return (yield from handoff_to_act(res))


def handoff_to_act(res):
    """모든 물건 공통 예비 자리: 인식 실패 / 팔이 안 닿음 / 빈손 3번 -> ACT 정책(손목 영상으로 배운 집기)으로 넘긴다 (11/18 리드: IK 가 주, ACT 가 예비).
    지금은 'ACT 로 넘김' 표시만 남기고 팔을 접는다. 부르는 쪽(scenario_runner, percep_trials)이 res['handoff'] 를 보고 정책을 부르면 된다."""
    res['handoff'] = 'ACT'
    yield ('log', '  -> ACT 로 넘김 (예비, 아직 연결 안 함): %s' % res['reason'])
    yield ('arm', 2.0, [FOLD])
    return res


def pick_fixed(item, k, pose):
    """비교 (a): 정해진 관절값 (확정 배치 자리에 맞춘 시범 쥔 자세 = 지금 시나리오 SCEN_REAL 방식), 빈손이면 같은 자세로 2번 더."""
    res = {'ok': False, 'reason': '', 'est': None, 'tries': 0, 'looks': 0}
    plan = L.plan_pick(item, k, pose)
    pre, close, post = split_steps(plan['steps'])
    for attempt in range(1 + MAX_RETRY):
        res['tries'] = attempt + 1
        yield from run(pre if attempt == 0 else pre[1:])
        yield close
        g = yield ('gripper',)
        held = g > close[1] + GRIP_HELD_MARGIN or (item == 'plate' and L.PLATE_FLAT)   # 일회용 접시는 위치로 판정 못 함 (카메라 없음 -> 잡았다고 보고 진행)
        yield ('log', '  그리퍼 %.3f (닫기 %.3f) -> %s' % (g, close[1], '잡음' if held else '빈손'))
        if held:
            yield from run(post[:1])
            res['ok'] = True
            res['reason'] = '잡음'
            return res
        yield ('grip', L.GRIP[item][0], 0.4)
        yield ('arm', 1.2, pre[1][2][-1:] if pre[1][0] == 'arm' else [FOLD])
    res['reason'] = '빈손 %d번' % (1 + MAX_RETRY)
    return (yield from handoff_to_act(res))
