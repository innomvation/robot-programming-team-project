#!/usr/bin/env python3
"""접근 도착 직후 컵을 '시범 시작 구도' 로 맞추는 보정 (11/26, 김정후). act_try.py 가 --refine 으로 부른다.

왜: 11/26 컵 모델을 접근 직후에 돌렸더니 3번 모두 빈손으로 닫혔다. 접근 도착 사진에서 컵이 시범 시작 구도보다 화면 오른쪽 (x 약 442, 시범 중앙값 330) 에 보였다.
접근이 믿는 컵 위치는 카메라 모델로 계산하면 x 약 335 에 보여야 하는데 실제 컵은 거기 없었다 → 스캔이 저장한 컵 위치가 약 2 cm 어긋난 것.
어긋남이 컵 자리마다 달라질 수 있어서, 고정값이 아니라 도착 사진을 보고 그 자리에서 맞춘다.

한 번의 보정:
  ① 손목 사진 한 장 + 노드의 detect (YOLO) 로 컵이 있는지 확인 (상자가 충분히 커야 함: 노드 상자는 컵 전체와 아랫부분으로 번갈아 나와 위치에는 못 쓴다)
  ② 컵 위치 = 흰 영역 중심 (시범 시작 프레임과 같은 방법. 같은 컵 5번 반복에서 ±5 px)
  ③ 목표 (시범 52개 시작 프레임 중앙값) 와의 차이가 허용치 안이면 끝
  ④ 아니면 손-눈 보정 + 카메라 보정 + 팔 기구학으로 '컵이 목표 픽셀에 오는 손끝 (x, y)' 를 뉴턴법으로 구해 짧은 궤적 하나로 보낸다 (한 번 최대 4 cm, 합계 6 cm)
     손끝 높이·숙임·손목 굴림은 그대로. 데몬 안전 검사는 그대로 거친다.
  ⑤ 멈춘 뒤 다시 ①. 최대 3번. 컵을 못 찾거나 한계를 넘거나 못 맞추면 False (act_try 는 모델을 시작하지 않는다).
손-눈 보정·카메라 보정 파일 (hand_eye.json, wrist_cam_calib.json) 은 LIMO 에만 있다 → 노트북 ~/limo_cal/ 에 사본 (환경 변수 LIMO_CAL_DIR).
"""
import asyncio, json, math, os, time
import numpy as np, cv2

CAL_DIR = os.path.expanduser(os.environ.get('LIMO_CAL_DIR', '~/limo_cal'))
TARGET_PX = (323.0, 232.0)     # 컵 시범 시작 프레임 (검출된 49개) 의 YOLO 상자 중심 중앙값 (x 10~90% 236~417, y 247~370), 상자 크기 404x464
TOL_PX = 25.0                  # 이 안이면 맞은 것 (시범 분포 폭의 1/3 이하)
MAX_STEP_M = 0.04              # 한 번 이동 상한
MAX_TOTAL_M = 0.08             # 보정 전체 이동 상한
MAX_ITERS = 2                  # 12/02 사용자 지시: 젓가락처럼 보정 이동은 최대 2번 (이전 4)
# 12/02 높이 유지: 새 자세를 지금 (처진) 손끝 높이로 계산하면 이동마다 손끝이 약 1.1~1.5 cm 씩 내려가 (실패한 두 시험: 14.5 → 13.4 → 11.9 → 10.4 → 8.9 cm) 컵이 점점 크게 보여 검출 상자가 잘리고 오차가 커졌다.
# 젓가락 보정 (stick_refine.py) 과 같이 첫 도착 높이를 기억해 두고, 새 자세는 그 높이 + 처진 만큼 + SAG_COMP 로 계산한다 (올림은 Z_RAISE_MAX 까지만).
SAG_COMP = 0.005
Z_RAISE_MAX = 0.04
RAISE_PER_MOVE = 0.0002        # 12/02 사용자 지시: 처짐 보정은 끄고 (HEIGHT_HOLD False) 보정 이동마다 지금 손끝 높이에서 0.2 mm 만 올려 명령한다 (처음 0.1 mm 로 시작해 사용자가 0.2 mm 로 바꿈)
HEIGHT_HOLD = False           # 12/02 사용자 지시: 보정 때 손끝 높이를 올리지 않는다 (새 자세는 지금 손끝 높이 그대로). True 면 위의 높이 유지를 켠다
GAIN = 1.8                     # 계산한 이동량에 곱함: 11/26 실물에서 손끝 2.7 cm 이동에 화면은 약 66 px (모델 예상의 약 절반) 움직였다
CUP_Z = 0.08                   # 컵 몸통 중간 높이 (omx_ik 기준 m). 11/26 오프라인 계산에서 쓴 값 (쥘 자리 높이 5~10 cm)
GATE_W, GATE_H = 330, 380      # detect 상자가 이보다 작으면 컵 전체가 아님 (11/26: 전체 375x480, 아랫부분만 286x170)
# 손목 정렬 (11/26 사용자 제안): 그리퍼 벌림 직선이 테이블 가장자리와 평행하도록 손가락 방향 yaw = q1 - q5 를 시범 값으로 맞춘다.
# 컵 시범 44개 시작 자세에서 q1 - q5 = 1.58 rad (= π/2, 표준편차 0.08, q1 과 q5 상관 0.97): 시범자는 어깨를 돌릴 때 손목을 같이 돌려 방향을 고정했다.
# 우리 접근은 q5 = 0 이라 컵 방향 (q1 0.88~1.67) 에 따라 최대 0.7 rad 어긋났고, 실물 10번에서 쥔 2번은 어긋남 0.02~0.08, 빈손 8번은 중앙 0.25 였다.
ALIGN_C = 1.58
ALIGN_TOL = 0.08               # 이 안이면 맞은 것 (시범 표준편차)

_CAL = None


def load_cal():
    global _CAL
    if _CAL is None:
        he = json.load(open(os.path.join(CAL_DIR, 'hand_eye.json')))
        c = json.load(open(os.path.join(CAL_DIR, 'wrist_cam_calib.json')))
        _CAL = (np.array(he['R_cam2link5'], np.float64), np.array(he['t_cam2link5'], np.float64).reshape(3),
                np.array(c['K'], np.float64), np.array(c['D'], np.float64))
    return _CAL


def cam_pose(q):
    import arm_geom
    Rc, tc, _, _ = load_cal()
    R5, p5 = arm_geom.frames(list(q))['j5']
    R5 = np.array(R5); p5 = np.array(p5)
    return R5 @ Rc, R5 @ tc + p5


def und_px(px):
    """원래 화면 점 → 왜곡 뺀 화면 점 (같은 K 로 되돌린 픽셀)."""
    _, _, K, D = load_cal()
    return cv2.undistortPoints(np.array([[px]], np.float64), K, D, P=K).reshape(2)


def project(q, pw):
    """바닥 기준 점 pw → 관절 q 일 때 왜곡 뺀 화면 점 (픽셀)."""
    _, _, K, _ = load_cal()
    Rw, tw = cam_pose(q)
    pc = Rw.T @ (np.array(pw, np.float64) - tw)
    return np.array([K[0, 0] * pc[0] / pc[2] + K[0, 2], K[1, 1] * pc[1] / pc[2] + K[1, 2]])


def pixel_to_world(q, px_und, z):
    """왜곡 뺀 화면 점 → 높이 z 평면 위의 바닥 기준 점."""
    _, _, K, _ = load_cal()
    Rw, tw = cam_pose(q)
    ray = Rw @ np.array([(px_und[0] - K[0, 2]) / K[0, 0], (px_und[1] - K[1, 2]) / K[1, 1], 1.0])
    return tw + (z - tw[2]) / ray[2] * ray


def _ik(x, y, z, q5, pitch, align):
    """손끝 (x, y, z), 숙임 → 관절 5개. align 이면 손가락 yaw (q1 - q5) 를 ALIGN_C 로 고정 (손목 굴림은 q1 에 따라 정해짐), 아니면 q5 를 그대로."""
    import omx_ik
    if align:
        return omx_ik.check_limits(omx_ik.ik(x, y, z, yaw=ALIGN_C, pitch=pitch))
    return omx_ik.ik_q5(x, y, z, q5, pitch)


def solve_shift(q0, cup_px, target_px=TARGET_PX, z_cup=CUP_Z, align=True):
    """컵이 화면 cup_px 에 보이는 지금 자세 q0 → 컵이 target_px 에 오는 손끝 (x, y) 이동량 [m] (손끝 높이·숙임 고정).
    align 이면 새 자세의 손목 굴림도 q1 - q5 = ALIGN_C 로 맞춘 상태에서 푼다 (카메라가 같이 돌아가므로 화면 위치 계산에 반영).
    반환 (dx, dy, 컵 추정 위치 [x, y], 수렴 오차 px). 못 풀면 ValueError."""
    import omx_ik
    pu, tu = und_px(cup_px), und_px(target_px)
    w = pixel_to_world(q0, pu, z_cup)
    x0, y0, z0 = omx_ik.fk(q0); pitch = q0[1] + q0[2] + q0[3]; q5 = q0[4]
    tip = np.array([x0, y0], np.float64)

    def err_at(t):
        return project(_ik(t[0], t[1], z0, q5, pitch, align), w) - tu
    err = err_at(tip)
    for _ in range(10):
        if np.abs(err).max() < 1.0:
            break
        J = np.zeros((2, 2))
        for k in range(2):
            d = np.zeros(2); d[k] = 0.003
            J[:, k] = (err_at(tip + d) - err) / 0.003
        tip = tip - np.linalg.solve(J, err)
        err = err_at(tip)
    if np.abs(err).max() > 3.0:
        raise ValueError('보정 이동량이 수렴하지 않음 (남은 오차 %.1f px)' % np.abs(err).max())
    return float(tip[0] - x0), float(tip[1] - y0), [float(w[0]), float(w[1])], float(np.abs(err).max())


def mask_centroid(img, box=None):
    """흰 영역 (밝기 상위 20%, 열림 연산) 의 중심 (x, y, 면적 비율). 시범 시작 프레임 목표를 잰 방법과 같다.
    box 가 있으면 그 상자 (10 % 넓힘) 밖은 뺀다 (이웃 접시·컵 제외)."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    m = (g > np.percentile(g, 80)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    if box is not None:
        h, w = m.shape; bw, bh = box[2] - box[0], box[3] - box[1]
        x1, y1 = max(0, int(box[0] - 0.1 * bw)), max(0, int(box[1] - 0.1 * bh)); x2, y2 = min(w, int(box[2] + 0.1 * bw)), min(h, int(box[3] + 0.1 * bh))
        keep = np.zeros_like(m); keep[y1:y2, x1:x2] = 1; m = m * keep
    ys, xs = np.nonzero(m)
    if len(xs) < 500:
        return None
    return float(xs.mean()), float(ys.mean()), float(m.mean())


def best_box(det, gate=True):
    """detect 응답에서 쓸 상자 (신뢰도 높은 순, gate 이면 컵 전체 크기만). 없으면 None.
    컵이 화면 좌우 가장자리에 걸려 잘리면 폭이 줄어드므로 (11/26: 오른쪽 잘린 컵 상자 폭 323, 기준 330 에 못 미쳐 거부됨) 그때는 폭 200 px 이상이면 받는다.
    높이는 항상 GATE_H 이상이어야 한다 (아랫부분만 잡힌 상자는 높이 120~170)."""
    boxes = (det or {}).get('boxes') or []
    boxes = sorted(boxes, key=lambda b: -b[4])
    for b in boxes:
        w, h = b[2] - b[0], b[3] - b[1]
        edge = b[0] <= 2 or b[2] >= 638
        if not gate or (h >= GATE_H and (w >= GATE_W or (edge and w >= 200))):
            return b[:4]
    # 12/02 사용자 지시: 컵이 화면 위·아래에 걸려 일부만 보이는 상자도 받는다 (접근이 컵에서 어긋나 컵이 화면 아래로 잘린 경우, 상자 폭 300·높이 127 처럼 높이가 GATE_H 에 못 미쳐
    # 거부돼 보정이 시작도 못 했다). 위·아래에 걸린 상자는 세로를 못 믿어 refine() 가 세로를 맞은 것으로 보고 가로만 맞추므로 가로 폭 200 px 이상, 신뢰도 0.3 이상만 받는다.
    # 아랫부분만 잡힌 상자는 가로 중심이 치우칠 수 있어 (11/26 에 일부러 거부) 한 번 옮긴 뒤 다시 재서 수렴시키는 것에 기댄다.
    if gate:
        for b in boxes:
            w = b[2] - b[0]
            clip_v = b[1] <= 2 or b[3] >= 477
            if clip_v and w >= 200 and (len(b) < 5 or b[4] >= 0.3):
                return b[:4]
    return None


def _ik_limited(x, y, z, q5, pitch, align=False):
    """손끝 (x, y, z), 손목 굴림, 숙임 → 관절 5개. 관절 한계 밖이면 (q, 이유 문자열). align 이면 q1 - q5 = ALIGN_C."""
    import omx_ik
    q = [float(v) for v in _ik(x, y, z, q5, pitch, align)]
    lim = list(omx_ik.LIMITS.values())
    for j in range(5):
        if not (lim[j][0] + 1e-3 <= q[j] <= lim[j][1] - 1e-3):
            return q, 'joint%d %.3f 가 한계 [%.2f, %.2f] 밖' % (j + 1, q[j], lim[j][0], lim[j][1])
    return q, None


async def settle(br, q_goal, timeout=25.0, rid=None):
    """보낸 이동이 끝나 팔이 멈출 때까지 기다린다: 이 id 의 실행이 시작된 뒤 (데몬 상태 ros_run_id) 연속 3번 (0.2 s 간격) 거의 안 움직일 때.
    목표 도착 여부는 보지 않는다 (11/26 실물: 하중으로 목표에서 0.03~0.05 rad 처져 '0.03 안' 판정이 시간 초과가 났다) — 위치는 다음 사진으로 다시 잰다.
    목표에서 0.15 rad 넘게 멀면 이상으로 본다. 데몬이 거부하면 RuntimeError."""
    t0 = time.time(); calm = 0; prev = None; seen = False
    while time.time() - t0 < timeout:
        r = br.results.get(rid) if rid else None
        if r is not None and not r.get('ok'):
            raise RuntimeError('데몬이 %s 를 못 함: %s' % (rid, r.get('why')))
        s = br.status or {}
        q = s.get('q')
        if s.get('ros_run_id') == rid:
            seen = True
        if q:
            still = prev is not None and max(abs(a - b) for a, b in zip(q, prev)) < 0.004
            calm = calm + 1 if (seen and still and time.time() - t0 > 0.8) else 0
            prev = list(q)
            if calm >= 3:
                gap = max(abs(a - b) for a, b in zip(q, q_goal))
                if gap > 0.15:
                    raise RuntimeError('보정 이동이 목표에서 %.2f rad 떨어진 채 멈춤' % gap)
                return True
        await asyncio.sleep(0.2)
    raise RuntimeError('보정 이동이 끝나지 않음 (%.0f s)' % timeout)


async def refine(br, out_dir, run, obj='cup', speed=0.5, log=print, target_px=TARGET_PX, align=True, go_anyway=False, **_ignored):
    """접근 도착 직후 호출. 맞으면 (True, info), 아니면 (False, info). info 는 기록용 dict.
    align 이면 위치와 함께 손목 정렬 (q1 - q5 = ALIGN_C) 도 허용치 (ALIGN_TOL) 안으로 맞춘다."""
    info = {'iters': [], 'target_px': list(target_px), 'align': align}
    total = 0.0
    z_ref = None                       # 첫 도착 손끝 높이 (높이 유지 기준)
    for it in range(MAX_ITERS + 1):
        s = br.status or {}
        q0 = list(s['q'])
        img = await br.snap('ref%d_%s' % (it, run))
        cv2.imwrite(os.path.join(out_dir, 'refine_%d.jpg' % it), img)
        det = await br.detect(obj)
        box = best_box(det)
        if box is None:
            info['why'] = '컵 상자를 못 찾음 (또는 컵 전체 크기가 아님): %s' % ((det or {}).get('boxes') or (det or {}).get('why'))
            log('보정 중단: ' + info['why']); return False, info
        # 위치는 YOLO 상자 중심 (컵 전체 크기만 통과). 11/26 실물: 흰 영역 중심은 컵이 화면 아래로 잘리거나 배경 (LIMO 부품) 이 밝으면 틀렸다 (기록 425 → 370 → 311 인데 눈으로는 450 → 405 → 400).
        # 상자가 화면 위·아래에 걸리면 (컵이 화면보다 큼) 세로 중심은 못 믿으므로 세로는 맞은 것으로 본다.
        bx, by = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        clip_v = box[1] <= 2 or box[3] >= img.shape[0] - 2
        clip_h = box[0] <= 2 or box[2] >= img.shape[1] - 2
        if clip_v:
            by = target_px[1]
        c = (bx, by, None)
        m = mask_centroid(img, box)       # 기록용 (참고)
        err = (c[0] - target_px[0], c[1] - target_px[1])
        rec = {'it': it, 'cup_px': [round(c[0], 1), round(c[1], 1)], 'err_px': [round(err[0], 1), round(err[1], 1)], 'box': [round(v, 1) for v in box], 'box_size': [round(box[2] - box[0]), round(box[3] - box[1])],
               'clip_v': clip_v, 'clip_h': clip_h, 'mask_centroid': m and [round(m[0], 1), round(m[1], 1)], 'q': [round(v, 4) for v in q0]}
        info['iters'].append(rec)
        log('보정 %d: 컵 상자 중심 (%.0f, %s) 목표 (%.0f, %.0f) 차이 (%+.0f, %s) px%s' % (it, c[0], '--' if clip_v else '%.0f' % c[1], target_px[0], target_px[1], err[0], '--' if clip_v else '%+.0f' % err[1],
                                                                                 ' (상자가 화면 가장자리에 걸림)' if (clip_v or clip_h) else ''), flush=True)
        roll_err = q0[0] - q0[4] - ALIGN_C
        rec['yaw_err'] = round(roll_err, 3)
        if align:
            log('   손가락 방향 q1-q5 = %.2f (시범 %.2f 와 차이 %+.2f rad)' % (q0[0] - q0[4], ALIGN_C, roll_err), flush=True)
        pos_ok = max(abs(err[0]), abs(err[1])) <= TOL_PX
        if pos_ok and (not align or abs(roll_err) <= ALIGN_TOL):
            info['ok'] = True; info['total_cm'] = round(total * 100, 1); info['yaw_err'] = round(roll_err, 3); return True, info
        if it == MAX_ITERS:
            if go_anyway:       # 12/02 사용자 지시: 이동 2번 뒤 허용치 밖이어도 그대로 진행 (젓가락 --go-anyway 와 같음)
                info.update(ok=False, go_anyway=True, total_cm=round(total * 100, 1), yaw_err=round(roll_err, 3), err_px=[round(err[0], 1), round(err[1], 1)])
                log('보정 끝: %d번 보정했지만 허용치 (위치 %d px, 방향 %.2f rad) 밖 (마지막 위치 %+.0f px, 방향 %+.2f rad) → --go-anyway 라서 그대로 진행' % (MAX_ITERS, TOL_PX, ALIGN_TOL, err[0], roll_err), flush=True)
                return True, info
            info['why'] = '%d번 보정해도 허용치 (위치 %d px, 방향 %.2f rad) 안에 못 들어옴' % (MAX_ITERS, TOL_PX, ALIGN_TOL); log('보정 중단: ' + info['why']); return False, info
        try:
            dx, dy, cup_w, e = solve_shift(q0, (c[0], c[1]), target_px, align=align)
        except (ValueError, np.linalg.LinAlgError) as ex:
            info['why'] = '이동량 계산 실패: %s' % ex; log('보정 중단: ' + info['why']); return False, info
        dx, dy = dx * GAIN, dy * GAIN
        n = math.hypot(dx, dy)
        if n > MAX_STEP_M:
            dx, dy = dx * MAX_STEP_M / n, dy * MAX_STEP_M / n; n = MAX_STEP_M
        if total + n > MAX_TOTAL_M:
            info['why'] = '보정 이동 합계가 한계 (%.0f cm) 를 넘음' % (MAX_TOTAL_M * 100); log('보정 중단: ' + info['why']); return False, info
        import omx_ik
        x0, y0, z0 = omx_ik.fk(q0); pitch = q0[1] + q0[2] + q0[3]
        if z_ref is None:
            z_ref = z0
        z_cmd = min(z_ref + max(0.0, z_ref - z0) + SAG_COMP, z_ref + Z_RAISE_MAX) if HEIGHT_HOLD else z0 + RAISE_PER_MOVE     # 높이 유지: 처진 만큼 + 이번 이동에서 처질 만큼 미리 올림 (HEIGHT_HOLD 꺼짐이면 지금 높이 그대로)
        try:
            q_new, bad = _ik_limited(x0 + dx, y0 + dy, z_cmd, q0[4], pitch, align)
        except ValueError as ex:
            info['why'] = '새 자세를 못 만듦 (%s)' % ex; log('보정 중단: ' + info['why']); return False, info
        if bad:
            info['why'] = '새 자세가 관절 한계 밖: %s' % bad; log('보정 중단: ' + info['why']); return False, info
        rec.update({'move_cm': [round(dx * 100, 2), round(dy * 100, 2)], 'cup_world': [round(cup_w[0], 3), round(cup_w[1], 3)], 'q_new': [round(v, 3) for v in q_new]})
        rec['z_tip'] = round(z0, 4); rec['z_cmd'] = round(z_cmd, 4)
        log('   손끝을 (%+.1f, %+.1f) cm 옮김%s; 손끝 높이 %.1f cm (첫 도착 %.1f cm) → 명령 %.1f cm' % (dx * 100, dy * 100, ('; 손목 q5 %.2f → %.2f' % (q0[4], q_new[4])) if align else '', z0 * 100, z_ref * 100, z_cmd * 100), flush=True)
        rid = 'act_ref%d_%s' % (it, run)
        await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': [{'q': [round(v, 4) for v in q_new]}], 'speed_scale': speed, 'end': 'hold', 'hold_s': 8, 'chain': True,
                                     'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': obj})
        try:
            await settle(br, q_new, 25.0, rid)
        except RuntimeError as ex:
            info['why'] = str(ex); log('보정 중단: ' + info['why']); return False, info
        total += n
        await asyncio.sleep(0.5)
    info['why'] = '보정 끝에 도달 못 함'; return False, info
