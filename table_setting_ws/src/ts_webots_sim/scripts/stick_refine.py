#!/usr/bin/env python3
"""접근 도착 직후, 바닥에 놓인 젓가락을 '손가락 사이에 가로로 들어오는 구도' 로 맞추는 보정 (11/27, 김정후). act_try.py 가 --refine 으로 부른다 (obj chopsticks).
cup_refine.py (컵 구도 보정) 와 같은 틀: 사진 → 측정 → 카메라 모델로 새 자세 계산 → 짧은 궤적 → 멈춘 뒤 다시 사진, 최대 2번 (새 자세 계산·이동 기준).

컵과 다른 점: 컵·접시는 위에서 보면 둥글어서 손가락 방향이 상관없지만, 젓가락은 긴 쪽으로는 못 잡는다. 손가락이 닫히는 직선이 막대와 수직이어야 한다.
손목 카메라가 그리퍼에 붙어 있고 손가락이 화면 아래에 좌우로 떨어져 있어서 (visual_align.FINGER_X), 손가락은 화면 가로로 닫힌다 → 막대의 긴 쪽이 화면에서 세로가 되면 맞다.
이 가정은 오프라인에서 카메라 모델로 확인한다 (test_stick_refine.py: 손가락 닫힘 방향이 화면에서 가로로 투영되는지).

한 번의 보정:
  ① 손목 사진 한 장 + 노드의 detect (YOLO) 로 젓가락 상자를 찾는다.
  ② 상자 안에서 막대 픽셀을 골라 (밝기 Otsu + 채도) 긴 축 방향·중심·길이를 잰다 (주성분 분석). 가늘고 긴 정도가 모자라면 (축 비 < 2.5) 측정 실패.
  ③ 화면 각도가 세로에서 허용치 (6°) 안이고, 손끝이 막대 축에서 가로로 벗어난 정도가 허용치 (20 px) 안이면 끝.
     길이 방향 위치는 보지 않는다 (사용자: 길이는 상관 없음). 가까운 사진에서는 막대가 잘려서 길이 방향 가운데를 못 믿기도 한다.
  ④ 아니면 후보 손목 굴림 q5 마다 '그 자세에서 막대가 화면에 어떤 각도로 보일지' 를 카메라 모델로 계산해 세로가 되는 가장 작은 회전을 고르고,
     손끝을 막대 축 위로 가로로만 옮긴다. 손끝 높이·숙임은 그대로. 한 번 손목 회전 최대 1.0 rad, 손끝 4 cm, 합계 8 cm. 데몬 안전 검사는 그대로 거친다.
  ⑤ 멈춘 뒤 다시 ①. 못 찾거나 한계를 넘거나 못 맞추면 False.
카메라·손-눈 보정은 cup_refine 과 같은 파일 (~/limo_cal/) 을 쓴다.
"""
import asyncio, json, math, os, time
import numpy as np, cv2
from cup_refine import load_cal, cam_pose, und_px, project, pixel_to_world, settle   # noqa: F401  (같은 카메라 모델·정착 대기)

STICK_Z = 0.012            # 막대 윗면 높이 (omx_ik 기준 m). 11/27 스캔 목록의 젓가락 z (판 위 1.2 cm)
TOL_DEG = 6.0              # 화면에서 세로와의 차이 허용 (°)
TOL_PX = 20.0              # 손끝이 막대 축에서 가로로 벗어난 허용 (화면 px)
MAX_ITERS = 2              # 새 자세 계산·이동은 최대 2번 (11/28 사용자 지시). 매번 이동할 때마다 손끝이 1.4~1.6 cm 처져서 길게 반복하지 않는다. 사진은 이동 뒤 확인용 한 장이 더 있다
MAX_ROLL_STEP = 1.6        # 한 번에 손목을 돌리는 상한 (rad, 약 92°). 11/28 사용자 순서 '위치 보정 → 손목 보정' 은 손목 이동이 한 번이라 거의 누운 막대 (기운 정도 ~75°) 도 한 번에 돌려야 한다 (이전 1.0)        # 한 번에 손목을 돌리는 상한 (rad)
MAX_STEP_M = 0.04
MAX_TOTAL_M = 0.08
MIN_ELONG = 1.8            # 긴 축 / 짧은 축 (표준편차 비). 이보다 둥글면 막대가 아님. 11/28 실물: 가까이서 막대가 화면 위아래를 꽉 채우면 (잘린 띠) 2.4, 접시 가장자리 1.4 → 2.5 였던 것을 1.8 로
MIN_GOOD_AREA = 2000       # 막대로 고르는 덩어리의 최소 면적 (px). 작은 반사·가장자리 조각 (11/28: 면적 790, 가늘고 긴 정도 3.4) 이 손끝 가까이 있어 뽑히지 않게
MIN_LEN_PX = 60            # 막대로 본 긴 쪽 길이 (px) 하한
SAT_MIN = 90               # 채도가 이 이상이면 전경 (붉은 포장 끝)
GRID_DEG = 0.25            # 손목 굴림 후보 간격
DETECT_TIMEOUT = 2.5       # YOLO 상자를 기다리는 최대 시간 (s). 접근의 hold (8 s) 안에 첫 이동을 보내야 한다
USE_YOLO_BOX = False       # 11/28 실물: 상자 안만 재면 막대 일부만 보여 각도가 틀렸다 (2회차 상자 안 +87° 인데 화면 전체는 +69°, 사진은 +69° 쪽이 맞음). 화면 전체에서 재고 손끝 가까이 있는 가늘고 긴 덩어리를 고른다. 검출 대기 시간도 아낀다.
ROLL_GAIN = 0.8            # 한 번에 계산한 손목 회전의 이만큼 돌린다. 11/28 사용자가 순서를 '위치 보정 → 손목 보정' (이동 2번) 으로 정해 회전을 한 번에 거의 맞춰야 한다.
                           # 실물 기록에서 화면에서 막대가 도는 양은 모델 예측의 약 1.3배였다 (처음 감쇠 0.55 는 처음 2번의 1.6~2.2배 결과였음) → 0.8
SHIFT_GAIN = 0.9           # 손끝 가로 이동 이득. 위치 보정은 손목을 안 돌리고 가로로만 움직이므로 회전과 섞여 크게 보이던 문제가 없다 (0.6 → 0.9, 한 번에 4 cm 상한은 그대로)
# 높이 고정 (11/28 사용자 요청: 보정할 때 아래로 안 내려가게). 실물 이동 14번에서 손끝이 명령한 높이보다 매번 1.3~1.8 cm (평균 1.5) 낮게 도착했고,
# 매번 '지금 잰 높이' 로 다시 풀어서 처짐이 쌓였다 (막대 위 9.2 → 3.4 cm). 그래서 첫 도착 높이를 기준으로 고정하고, 처진 만큼 위로 올려 명령한다.
SAG_COMP = 0.015           # 첫 이동에 미리 더하는 높이 (m)
Z_RAISE_MAX = 0.04         # 첫 도착 높이보다 이만큼 넘게 올려 명령하지 않는다 (m)
Z_MIN_ABOVE = 0.05         # 손끝이 막대 윗면 위 이 높이 (m) 밑이면 더 이동하지 않고 중단


def wrap180(a):
    """각도 (°) 를 (-90, 90] 로 접는다 (막대는 앞뒤가 같다)."""
    a = (a + 90.0) % 180.0 - 90.0
    return 90.0 if a == -90.0 else a


def ang_err(angle_deg):
    """화면에서 긴 축이 세로 (±90°) 에서 얼마나 벗어났나 (°, 부호 있음). 세로 = 0."""
    return (angle_deg % 180.0) - 90.0


def measure_stick(img, box=None, near=None):
    """사진 (BGR) 에서 막대의 긴 축을 잰다. box (x1, y1, x2, y2) 가 있으면 15 % 넓힌 그 안에서만.
    near (x, y px) 를 주면 가늘고 긴 덩어리가 여러 개일 때 그 점에서 축이 가장 가까운 것을 고른다 (손끝 아래 점).
    반환 dict {center (x, y px), axis (단위 벡터, 화면), angle (° 화면 x 축 기준, y 아래, (-90, 90]), length, width, elong, area, bbox} 또는 None."""
    h, w = img.shape[:2]
    x1, y1, x2, y2 = 0, 0, w, h
    if box is not None:
        bw, bh = box[2] - box[0], box[3] - box[1]
        x1, y1 = max(0, int(box[0] - 0.15 * bw)), max(0, int(box[1] - 0.15 * bh))
        x2, y2 = min(w, int(box[2] + 0.15 * bw)), min(h, int(box[3] + 0.15 * bh))
    crop = img[y1:y2, x1:x2]
    if crop.size == 0:
        return None
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    v, s = hsv[:, :, 2], hsv[:, :, 1]
    t, _ = cv2.threshold(v, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    fg = (v > t) | (s > SAT_MIN)
    if fg.mean() > 0.6:                              # 배경이 더 밝은 장면: 반대로
        fg = ~fg
    m = fg.astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    cands = []
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < 300:
            continue
        ys, xs = np.nonzero(lab == k)
        pts = np.stack([xs + x1, ys + y1], 1).astype(np.float64)
        c = pts.mean(0)
        ev, evec = np.linalg.eigh(np.cov((pts - c).T))
        ax = evec[:, 1]
        if ax[0] < 0 or (ax[0] == 0 and ax[1] < 0):
            ax = -ax
        along, perp = (pts - c) @ ax, (pts - c) @ np.array([-ax[1], ax[0]])
        elong = float(math.sqrt(ev[1] / max(ev[0], 1e-6)))
        bx, by, bw_, bh_ = (int(stats[k, cv2.CC_STAT_LEFT]) + x1, int(stats[k, cv2.CC_STAT_TOP]) + y1, int(stats[k, cv2.CC_STAT_WIDTH]), int(stats[k, cv2.CC_STAT_HEIGHT]))
        cands.append({'center': [float(c[0]), float(c[1])], 'axis': [float(ax[0]), float(ax[1])], 'angle': wrap180(math.degrees(math.atan2(ax[1], ax[0]))),
                      'length': float(along.max() - along.min()), 'width': float(perp.max() - perp.min()), 'elong': elong, 'area': int(len(xs)), 'bbox': [bx, by, bw_, bh_]})
    if not cands:
        return None
    # 11/28 실물: 큰 접시 가장자리가 같이 보이면 '가장 큰 덩어리' 는 접시였다 (가늘고 긴 정도 1.4). 가늘고 긴 덩어리 중에서 고른다.
    good = [c for c in cands if c['elong'] >= MIN_ELONG and c['length'] >= MIN_LEN_PX and c['area'] >= MIN_GOOD_AREA]
    if not good:
        return max(cands, key=lambda c: c['area'])         # 막대가 없음: 호출한 쪽이 elong 으로 거부한다
    # 11/28 실물: 손끝에 가까운 것을 우선했더니 화면 아래의 작은 조각 (면적 3535) 이 막대 (86059) 대신 뽑혔다. 가장 큰 것을 막대로 보고,
    # 최대 면적의 절반 이상인 것이 둘 이상일 때만 (젓가락 두 짝) 기준점에서 축이 가장 가까운 것을 고른다.
    biggest = max(c['area'] for c in good)
    top = [c for c in good if c['area'] >= 0.5 * biggest]
    if near is not None and len(top) > 1:
        def dist(c):
            a = np.array(c['axis']); return abs(float((np.array(near) - np.array(c['center'])) @ np.array([-a[1], a[0]])))
        return min(top, key=dist)
    return max(top, key=lambda c: c['area'])


NOBOX_MIN_AREA = 3000      # YOLO 상자 없이 화면 전체에서 잴 때, 막대로 보는 덩어리의 최소 면적 (px)
NOBOX_GATE_PX = 360.0      # 그때 막대 축이 손끝 아래 점에서 이 거리 (화면 px) 안을 지나야 한다 (11/28: 접근이 막대에서 화면 185 px 벗어난 적이 있어 200 → 280, 12/01: 막대가 전체 보기 화면 오른쪽 끝·팔 한계 근처라 286 px 벗어나 280 에 걸려 280 → 360, 사용자 지시)


def nobox_ok(m, cross_px):
    """YOLO 상자 없이 화면 전체에서 잰 측정을 받아도 되나: (ok, 이유). 큰 덩어리이고 막대 축이 손끝 아래 점 근처를 지날 때만."""
    if m['area'] < NOBOX_MIN_AREA:
        return False, '덩어리가 작음 (%d px < %d)' % (m['area'], NOBOX_MIN_AREA)
    if abs(cross_px) > NOBOX_GATE_PX:
        return False, '막대 축이 손끝 아래 점에서 %.0f px 떨어짐 (> %.0f)' % (abs(cross_px), NOBOX_GATE_PX)
    return True, ''


def und_axis(m):
    """측정 (왜곡 있는 화면) → 왜곡 뺀 화면의 중심·양 끝점."""
    c = np.array(m['center']); ax = np.array(m['axis'])
    half = max(30.0, m['length'] / 2 * 0.6)
    return und_px(c), und_px(c - ax * half), und_px(c + ax * half)


def und_angle(p1, p2):
    d = p2 - p1
    return wrap180(math.degrees(math.atan2(d[1], d[0])))


def stick_world(q0, c_und, p1_und, p2_und, z=STICK_Z):
    """왜곡 뺀 화면의 막대 (중심, 양 끝점) → 높이 z 평면의 막대 중심 (x, y)·긴 방향 단위벡터 (x, y)."""
    C = pixel_to_world(q0, c_und, z)[:2]
    W1, W2 = pixel_to_world(q0, p1_und, z)[:2], pixel_to_world(q0, p2_und, z)[:2]
    d = W2 - W1
    return C, d / np.linalg.norm(d)


def predicted_angle(q, C, d, z=STICK_Z, half=0.05):
    """자세 q 에서 바닥의 막대 (중심 C, 방향 d) 가 왜곡 뺀 화면에 보일 각도 (°)."""
    a = project(q, [C[0] + d[0] * half, C[1] + d[1] * half, z])
    b = project(q, [C[0] - d[0] * half, C[1] - d[1] * half, z])
    return und_angle(b, a)


def height_command(z_ref, z_now, z_cmd_prev=None):
    """이번 이동에 명령할 손끝 높이 (m). 첫 이동은 첫 도착 높이 z_ref 에 처짐 보정 SAG_COMP 를 더하고, 그다음은 지난 명령에 (z_ref - 지금 높이) 를 더해
    처진 만큼 올린다. z_ref 보다 낮게는 명령하지 않고, z_ref + Z_RAISE_MAX 를 넘기지 않는다."""
    z = z_ref + SAG_COMP if z_cmd_prev is None else z_cmd_prev + (z_ref - z_now)
    return min(max(z, z_ref), z_ref + Z_RAISE_MAX)


def solve_pose(q0, c_und, p1_und, p2_und, z=STICK_Z, z_cmd=None, position_only=False):
    """지금 자세 q0 와 화면의 막대 → 손끝을 막대 축 위로 (가로로만) 옮기고, 막대가 화면에서 세로가 되는 가장 작은 손목 회전을 구한다.
    position_only 면 손목은 그대로 두고 손끝 가로 이동만 (11/28 위치 보정 단계).
    z_cmd 가 있으면 새 자세의 손끝 높이를 그 값으로 (없으면 지금 높이). 반환 (q_new, info) ; 못 풀면 ValueError.
    info: 가로 어긋남 [m], 손끝 이동 [m], 손목 회전 [rad], 예상 화면 각도 오차 [°], 막대 월드 위치·방향."""
    import omx_ik
    C, d = stick_world(q0, c_und, p1_und, p2_und, z)
    x0, y0, z_meas = omx_ik.fk(q0); pitch = q0[1] + q0[2] + q0[3]
    z_target = z_meas if z_cmd is None else z_cmd     # 명령하고 싶은 높이. 닿지 않으면 아래 루프에서 지금 높이 쪽으로 줄인다
    z0 = z_target
    tip0 = np.array([x0, y0])
    perp = np.array([-d[1], d[0]])
    cross = float((C - tip0) @ perp)                  # 막대 축이 손끝에서 가로로 얼마나 떨어졌나 (길이 방향은 안 봄)
    shift = perp * cross * SHIFT_GAIN
    n = float(np.linalg.norm(shift))
    if n > MAX_STEP_M:
        shift *= MAX_STEP_M / n; n = MAX_STEP_M
    cands = [0.0] if position_only else sorted(np.arange(-180.0, 180.0, GRID_DEG), key=abs)      # 작은 회전부터 (위치 보정은 회전 없음)

    def search(tip, zz):
        for dd in cands:
            q5 = q0[4] + math.radians(dd)
            if abs(q5) > math.pi:
                continue
            try:
                q = omx_ik.ik_q5(tip[0], tip[1], zz, q5, pitch)
            except ValueError:
                continue
            e = ang_err(predicted_angle(q, C, d, z))
            if position_only or abs(e) <= 1.0:
                return q, dd, e
        return None
    # 11/28 실물: 막대가 팔이 닿는 한계 근처에 있으면 (손끝 거리 0.32 m 에서 3.8 cm 더 나가면 안 닿음) 이동을 줄여 가며 닿는 만큼만 옮기고 회전은 한다
    # 11/28 실물: 팔이 닿는 한계 근처 (손끝 거리 0.32 m) 에서는 높이를 +1 cm 만 올려도 안 닿아 모든 손목 후보가 실패했다.
    # 그래서 높이도 명령한 값 → 60 % → 30 % → 지금 높이 순으로 줄여 가며 닿는 첫 조합을 쓴다 (높이 유지를 우선, 그다음 가로 이동량).
    best = None; frac = 1.0; zf = 1.0
    for zf in ((1.0, 0.6, 0.3, 0.0) if z_cmd is not None else (1.0,)):
        z0 = z_meas + (z_target - z_meas) * zf
        for frac in (1.0, 0.7, 0.45, 0.2, 0.0):
            tip1 = tip0 + shift * frac
            best = search(tip1, z0)
            if best is not None:
                break
        if best is not None:
            break
    if best is None:
        raise ValueError('막대를 세로로 만드는 손목 굴림이 관절 한계 안에 없음')
    n *= frac
    q, dd, e = best
    step = max(-math.degrees(MAX_ROLL_STEP), min(math.degrees(MAX_ROLL_STEP), dd * ROLL_GAIN))
    if step != dd:                                      # 계산한 회전의 ROLL_GAIN 배만 (그리고 한 번 상한 안에서) 돌리고 다시 잰다
        q = omx_ik.ik_q5(tip1[0], tip1[1], z0, q0[4] + math.radians(step), pitch)
        e = ang_err(predicted_angle(q, C, d, z))
    return [float(v) for v in q], {'position_only': bool(position_only), 'z_cmd': float(z0), 'z_frac': float(zf), 'cross_m': cross, 'shift_m': n, 'shift_frac': frac, 'roll_rad': math.radians(step), 'roll_full_rad': math.radians(dd), 'pred_err_deg': float(e),
                                   'stick_xy': [float(C[0]), float(C[1])], 'stick_dir': [float(d[0]), float(d[1])]}


def target_cross_px(q0, c_und, p1_und, p2_und, z=STICK_Z):
    """손끝 바로 아래 (막대 높이) 점이 화면 어디에 보이나, 그 점에서 막대 축 직선까지의 화면 거리 (px, 부호 있음)."""
    import omx_ik
    x0, y0, _ = omx_ik.fk(q0)
    t = project(q0, [x0, y0, z])
    v = p2_und - p1_und; v = v / np.linalg.norm(v)
    return float((t - c_und) @ np.array([-v[1], v[0]])), [float(t[0]), float(t[1])]


def best_box(det):
    """detect 응답에서 신뢰도 가장 높은 상자 (x1, y1, x2, y2), 없으면 None."""
    boxes = sorted((det or {}).get('boxes') or [], key=lambda b: -b[4])
    return boxes[0][:4] if boxes else None


async def refine(br, out_dir, run, obj='chopsticks', speed=0.5, log=print, go_anyway=False, **_ignored):
    """접근 도착 직후 호출. 맞으면 (True, info), 아니면 (False, info).
    go_anyway (11/30 사용자 지시): 이동 2번을 다 하고도 허용치 (각도·가로) 밖이면 실패로 끝내지 않고 (True, info) 로 돌려 모델을 시작하게 한다.
    info['ok'] 는 허용치 안일 때만 True 이고 info['go_anyway'] 와 마지막 어긋남 (err_deg, cross_px) 이 남는다. 막대를 못 쟀거나 새 자세를 못 풀었거나 이동이 거부된 경우는
    '결과' 가 아니라 보정을 못 한 것이라 go_anyway 여도 실패로 끝낸다."""
    import omx_ik
    info = {'iters': []}
    total = 0.0
    z_ref = None; z_cmd = None                     # 높이 고정: 첫 도착 높이와 지난 명령 높이
    for it in range(MAX_ITERS + 1):
        q0 = list((br.status or {})['q'])
        img = await br.snap('sref%d_%s' % (it, run))
        cv2.imwrite(os.path.join(out_dir, 'refine_%d.jpg' % it), img)
        # 11/28 실물: YOLO 가 못 찾을 때 detect 가 응답을 10 s 기다렸고, 그동안 접근의 hold (8 s) 가 끝나 데몬이 접는 중이라 첫 보정 이동이 busy 로 거부됐다.
        # 상자는 측정 범위를 좁히는 용도일 뿐이므로 짧게만 기다린다. 사진 → 검출 → 계산 → 이동 요청이 hold 안 (몇 초) 에 끝나야 한다.
        if USE_YOLO_BOX:
            det = await br.detect(obj, timeout=DETECT_TIMEOUT)
            box = best_box(det)
        else:
            box = None
        # 11/27 실물: 접근 높이 7 cm 에서는 막대가 화면을 가득 채워 YOLO 가 못 찾고 (신뢰도 0.25 미만), 10 cm 에서도 손목을 돌린 뒤 사진에서 놓쳤다.
        # 측정은 상자 없이도 되므로, 상자가 없으면 화면 전체에서 재되 막대 축이 손끝 아래 점 근처를 지날 때만 받는다 (엉뚱한 밝은 물체를 막대로 잡지 않게).
        import omx_ik as _ik
        _x0, _y0, z_now = _ik.fk(q0)
        if z_ref is None:
            z_ref = z_now
        near = project(q0, [_x0, _y0, STICK_Z])          # 손끝 아래 점 (왜곡 뺀 화면). 선택용이라 왜곡 차이는 무시한다
        m = measure_stick(img, box, near=near)
        if m is None or m['elong'] < MIN_ELONG or m['length'] < MIN_LEN_PX:
            info['why'] = '막대를 못 쟀음 (%s)%s' % (m and 'elong %.1f, 길이 %.0f px' % (m['elong'], m['length']) or '전경 없음', '' if box is not None else ', YOLO 상자도 없음'); log('보정 중단: ' + info['why']); return False, info
        c_und, p1, p2 = und_axis(m)
        ang = und_angle(p1, p2); err = ang_err(ang)
        cross_px, tgt = target_cross_px(q0, c_und, p1, p2)
        if box is None:
            ok_nb, why_nb = nobox_ok(m, cross_px)
            if not ok_nb:
                info['why'] = 'YOLO 상자가 없고 화면 전체 측정도 믿을 수 없음: %s' % why_nb; log('보정 중단: ' + info['why']); return False, info
            log('   (YOLO 상자 없음 → 화면 전체에서 측정)', flush=True)
        bb = m['bbox']
        clip = bb[0] <= 2 or bb[1] <= 2 or bb[0] + bb[2] >= img.shape[1] - 2 or bb[1] + bb[3] >= img.shape[0] - 2     # 막대가 화면 가장자리에 걸림
        rec = {'it': it, 'angle_deg': round(ang, 1), 'err_deg': round(err, 1), 'cross_px': round(cross_px, 1), 'center_px': [round(v, 1) for v in m['center']], 'length_px': round(m['length']), 'width_px': round(m['width']),
               'elong': round(m['elong'], 1), 'box': box and [round(v, 1) for v in box], 'yolo': box is not None, 'clip': clip, 'target_px': [round(v, 1) for v in tgt], 'q': [round(v, 4) for v in q0], 'z_above_cm': round((z_now - STICK_Z) * 100, 1)}
        info['iters'].append(rec)
        log('보정 %d: 막대 화면 각도 %+.0f° (세로와 차이 %+.1f°), 손끝이 막대 축에서 가로로 %+.0f px, 길이 %.0f px 폭 %.0f px, 손끝 높이 막대 위 %.1f cm%s' % (
            it, ang, err, cross_px, m['length'], m['width'], (z_now - STICK_Z) * 100, ' (막대가 화면 가장자리에 걸림)' if clip else ''), flush=True)
        if abs(err) <= TOL_DEG and abs(cross_px) <= TOL_PX:
            info['ok'] = True; info['total_cm'] = round(total * 100, 1); info['err_deg'] = round(err, 1); return True, info
        if it == MAX_ITERS:
            info['why'] = '%d번 보정해도 허용치 (각도 %.0f°, 가로 %.0f px) 안에 못 들어옴' % (MAX_ITERS, TOL_DEG, TOL_PX)
            if go_anyway:
                info.update(ok=False, go_anyway=True, total_cm=round(total * 100, 1), err_deg=round(err, 1), cross_px=round(cross_px, 1))
                log('보정 끝: ' + info['why'] + ' (마지막 각도 %+.1f°, 가로 %+.0f px) → --go-anyway 라서 그대로 모델을 시작' % (err, cross_px), flush=True)
                return True, info
            log('보정 중단: ' + info['why']); return False, info
        if z_now < STICK_Z + Z_MIN_ABOVE:
            info['why'] = '손끝이 막대 윗면 위 %.1f cm 로 내려와 (한계 %.0f cm) 더 이동하지 않음' % ((z_now - STICK_Z) * 100, Z_MIN_ABOVE * 100); log('보정 중단: ' + info['why']); return False, info
        z_cmd = height_command(z_ref, z_now, z_cmd)
        # 11/28 사용자 요청: 위치 보정 → 손목 보정 순서. 첫 이동은 손끝을 막대 축 위로 가로로만 옮기고 (손목은 그대로), 두 번째 이동은 손끝을 축 위에 둔 채 손목을 돌린다.
        # 손목 굴림은 손끝을 지나는 세로축을 중심으로 돌아서 손끝이 막대 위에 있으면 돌려도 막대가 손가락 사이에 남는다. 처음부터 가로가 허용치 안이면 위치 이동은 건너뛰고 바로 손목.
        pos_only = (it == 0 and abs(cross_px) > TOL_PX)
        try:
            q_new, s = solve_pose(q0, c_und, p1, p2, z_cmd=z_cmd, position_only=pos_only)
        except (ValueError, np.linalg.LinAlgError) as ex:
            info['why'] = '새 자세 계산 실패: %s' % ex; log('보정 중단: ' + info['why']); return False, info
        z_cmd = s['z_cmd']                              # 실제로 쓴 높이 (닿지 않으면 지금 높이 쪽으로 줄었을 수 있음)
        if total + s['shift_m'] > MAX_TOTAL_M:
            info['why'] = '보정 이동 합계가 한계 (%.0f cm) 를 넘음' % (MAX_TOTAL_M * 100); log('보정 중단: ' + info['why']); return False, info
        lim = list(omx_ik.LIMITS.values())
        bad = [j + 1 for j in range(5) if not (lim[j][0] + 1e-3 <= q_new[j] <= lim[j][1] - 1e-3)]
        if bad:
            info['why'] = '새 자세가 관절 한계 밖: joint%s' % bad; log('보정 중단: ' + info['why']); return False, info
        rec.update({'solve': s, 'q_new': [round(v, 4) for v in q_new], 'phase': 'position' if pos_only else 'wrist'})
        log('   [%s] 손목 q5 %.2f → %.2f (%+.0f°), 손끝을 막대 축 쪽으로 %.1f cm, 높이 명령 막대 위 %.1f cm (첫 도착 %.1f cm) (예상 남는 각도 %+.1f°)' % (
            '위치 보정' if pos_only else '손목 보정', q0[4], q_new[4], math.degrees(s['roll_rad']), s['shift_m'] * 100, (z_cmd - STICK_Z) * 100, (z_ref - STICK_Z) * 100, s['pred_err_deg']), flush=True)
        rid = 'act_sref%d_%s' % (it, run)
        await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': [{'q': [round(v, 4) for v in q_new]}], 'speed_scale': speed, 'end': 'hold', 'hold_s': 8, 'chain': True,
                                     'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': obj})
        try:
            await settle(br, q_new, 25.0, rid)
        except RuntimeError as ex:
            if '떨어진 채 멈춤' in str(ex):          # 11/28 실물: 목표에 0.18 rad 못 미쳐 멈춤. 어차피 다음 사진을 실제 자세로 다시 재므로 경고만 하고 계속한다
                last = (br.status or {}).get('q')
                log('   (경고) %s → 실제 자세로 다시 측정 (실제 q %s)' % (ex, last and [round(v, 2) for v in last]), flush=True)
                info.setdefault('warn', []).append({'it': it, 'msg': str(ex), 'q_last': last and [round(v, 4) for v in last]})
            else:
                info['why'] = str(ex); log('보정 중단: ' + info['why']); return False, info
        total += s['shift_m']
        await asyncio.sleep(0.5)
    info['why'] = '보정 끝에 도달 못 함'; return False, info


if __name__ == '__main__':
    import sys
    # 오프라인 측정: stick_refine.py measure 사진.jpg [x1 y1 x2 y2]  → 측정값을 찍고 사진 옆에 표시한 파일 (<사진>_stick.jpg) 을 만든다
    if len(sys.argv) >= 3 and sys.argv[1] == 'measure':
        im = cv2.imread(sys.argv[2])
        bx = [float(v) for v in sys.argv[3:7]] if len(sys.argv) >= 7 else None
        r = measure_stick(im, bx)
        print(json.dumps(r, ensure_ascii=False, indent=1))
        if r:
            c = tuple(int(v) for v in r['center']); a = np.array(r['axis']); L = r['length'] / 2
            cv2.line(im, (int(c[0] - a[0] * L), int(c[1] - a[1] * L)), (int(c[0] + a[0] * L), int(c[1] + a[1] * L)), (0, 255, 0), 2)
            cv2.circle(im, c, 5, (0, 0, 255), -1)
            out = os.path.splitext(sys.argv[2])[0] + '_stick.jpg'; cv2.imwrite(out, im); print('저장', out)
    else:
        print(__doc__)
