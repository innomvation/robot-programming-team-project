#!/usr/bin/env python3
"""손목 카메라 사진으로 접시 잡기 위치를 맞추고 (보여주고 가르치기 = teach-by-showing), 잡았는지 사진으로 확인한다.
ROS 없이 OpenCV·numpy 만 쓴다 (LIMO 호스트나 데스크탑에서 사진 파일로 돈다). 팔 명령은 여기서 보내지 않는다 —
계산한 dx·joint1 보정값을 ROS MCP 로 /ts/arm/traj 에 넣는다. 설명·실물 결과: docs/setup/arm_daemon.md 9-10.

생각: 캘리브레이션 없이, "이 사진처럼 보일 때 이 dx 로 잡으면 잡힌다" 를 한 번 기록해 둔다 (teach).
실행 때는 같은 높은 자세(high)에서 사진을 찍어 접시 가장자리가 기준보다 화면에서 얼마나 어긋났는지 보고,
그만큼 dx (팔 축에서 바깥 +) 와 joint1 을 고친다. 화면→팔 관계(Jacobian)는 팔을 조금 움직여 화면이 얼마나 움직였는지로 잰다
(uncalibrated visual servoing: Haviland·Corke 2020 arXiv 2001.05650 의 teach-by-showing, U. Alberta uncalibrated VS).
사진은 높은 자세에서만 쓴다 — 쥐기 직전·쥐는 높이는 접시가 너무 가까워 흐리다 (11/18 실물).

usage:
  visual_align.py feature <사진>                       접시 가장자리 특징 (x, y, 넓이)
  visual_align.py teach <기준 사진> <dx> <out.json> [--j1 사진 Δrad] [--dx 사진 Δm]
        기준 사진 = 잡기에 성공한 배치를 high 자세에서 찍은 것, dx = 그때 성공한 dx.
        --j1 / --dx = 같은 배치에서 joint1 / dx 만 조금 바꿔 찍은 사진과 바꾼 양 (Jacobian 한 열씩)
  visual_align.py correct <teach.json> <사진>           지금 사진 → 보낼 dx, joint1 보정 (rad)
  visual_align.py servo <teach.json> <state.json> <사진> <dx 옮긴 양 m> <joint1 돌린 양 rad>   보고 고치기 한 걸음 (state.json 을 지우면 처음부터)
  visual_align.py held <사진 여러 장 (쥔 채 이동 중)>   손가락 근처는 그대로이고 배경만 바뀌면 잡음
  visual_align.py cleared <잡기 전 사진> <든 뒤 같은 자세 사진>   판 위 접시가 사라졌으면 잡음
"""
import json
import sys

import cv2
import numpy as np

FINGER_X = 342          # 손가락 두 개의 가운데 (화면 x, 640x480). 카메라가 그리퍼에 붙어 있어 항상 같다 (11/18 든 자세 사진)
HELD_ROI = (200, 300, 480, 480)   # 쥔 물건이 보이는 손가락 근처 영역 x0, y0, x1, y1 (11/18 접시 쥔 사진)
WHITE_MIN_AREA = 8000   # 이보다 작은 흰 덩어리는 접시가 아님 (px)


def white_mask(img):
    """흰 접시 영역 (어두운 판·천 위). 밝기는 Otsu 로 나누되 너무 어두운 사진에서는 고정 하한."""
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    thr, _ = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = (g > max(thr, 90)).astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))


def plate_feature(img):
    """접시 덩어리(가장 큰 흰 영역)에서 손가락 쪽(화면 왼쪽) 끝점. 반환 {'x', 'y', 'area'} 또는 None.
    x = 가장 왼쪽 가장자리 (위·아래 5% 를 뺀 행들의 왼쪽 끝 5 백분위), y = 그 근처 행들의 가운데."""
    m = white_mask(img)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    if st[k, cv2.CC_STAT_AREA] < WHITE_MIN_AREA:
        return None
    blob = lab == k
    rows = np.where(blob.any(axis=1))[0]
    left = np.array([np.argmax(blob[r]) for r in rows])
    x = float(np.percentile(left, 5))
    near = rows[left <= x + 6]
    return {'x': round(x, 1), 'y': round(float(np.median(near)), 1), 'area': int(st[k, cv2.CC_STAT_AREA])}


def teach(ref_img, dx_ok, probes):
    """probes: {'j1': (img, Δrad), 'dx': (img, Δm)} → 기준 특징과 Jacobian (px / rad, px / m)."""
    s0 = plate_feature(ref_img)
    if s0 is None:
        raise SystemExit('기준 사진에서 접시를 못 찾음')
    out = {'target': s0, 'dx_ok': dx_ok, 'J': {}}
    for name, (img, d) in probes.items():
        s = plate_feature(img)
        if s is None:
            raise SystemExit('%s 사진에서 접시를 못 찾음' % name)
        out['J'][name] = [round((s['x'] - s0['x']) / d, 1), round((s['y'] - s0['y']) / d, 1)]
    return out


def correct(t, img, max_dx=0.05, max_j1=0.25):
    """지금 사진 → 보낼 dx 와 joint1 보정. 팔을 (Δdx, Δj1) 움직이면 화면이 J·Δ 만큼 움직이므로 J·Δ = 기준 − 지금."""
    s = plate_feature(img)
    if s is None:
        return {'ok': False, 'why': '접시를 못 찾음'}
    e = np.array([t['target']['x'] - s['x'], t['target']['y'] - s['y']])
    cols = [c for c in ('dx', 'j1') if c in t['J']]
    J = np.array([t['J'][c] for c in cols]).T
    d, *_ = np.linalg.lstsq(J, e, rcond=None)
    d = dict(zip(cols, d))
    dx = t['dx_ok'] + float(d.get('dx', 0.0))
    j1 = float(d.get('j1', 0.0))
    ok = abs(dx) <= max_dx and abs(j1) <= max_j1
    return {'ok': ok, 'why': '' if ok else '보정이 한계 밖 (접시를 다시 놓아야 함)', 'feature': s,
            'err_px': [round(float(v), 1) for v in e], 'dx': round(dx, 4), 'dj1': round(j1, 4)}


def servo(t, state, img, u_now, tol_px=15.0, max_dx=0.06, max_j1=0.3, feature=None, adapt=True):
    """보고 → 고치고 → 다시 보기 한 걸음. u_now = 이 사진을 찍은 high 자세의 [기준 high 에서 dx 를 얼마나 옮겼나 (m), joint1 을 얼마나 돌렸나 (rad)].
    state = 앞 걸음의 {'J', 'u', 's'} (없으면 teach 의 J 로 시작). 앞 걸음이 있으면 실제로 움직인 양과 화면 변화로 J 를 고친다 (Broyden).
    처음 잰 J 는 팔 자세가 달라지면 안 맞는다 (11/18 실물: dx 열이 절반 가까이 줄어듦) → 한 번에 맞추지 않고 되풀이한다.
    adapt=False 면 J 를 고치지 않는다: 이 팔은 몇 mm 짜리 걸음을 덜 움직여서 (7.5 mm 에 17 px, 12 mm 에 86 px, 11/18) 걸음마다 고치면
    다음 걸음이 지나친다. 고정 J 는 덜 가기만 하고 지나치지 않으므로 되풀이하면 다가간다.
    반환: done 이면 그 자세 그대로 잡는다 (잡기 dx = dx_ok + u[0], joint1 보정 = u[1]), 아니면 next_u 로 다시 high 에 가서 찍는다."""
    f = feature or plate_feature(img)       # feature = 다른 방법(YOLO 상자)으로 찾은 {'x', 'y'}
    if f is None:
        return {'ok': False, 'why': '접시를 못 찾음'}, state
    s = np.array([f['x'], f['y']]); u = np.array(u_now, float)
    J = np.array(state['J']) if state else np.array([t['J']['dx'], t['J']['j1']]).T
    if state:
        du, ds = u - np.array(state['u']), s - np.array(state['s'])
        if adapt and float(np.hypot(*(J @ du))) >= 30.0:      # 작은 걸음은 상자 가장자리 흔들림(±10 px)이 더 커서 J 를 망친다 (11/18: 6 mm 걸음 뒤 78 px 지나침) → 큰 걸음에서만 고친다
            J = J + np.outer(ds - J @ du, du) / float(du @ du)
    e = np.array([t['target']['x'], t['target']['y']]) - s
    state = {'J': J.tolist(), 'u': u.tolist(), 's': s.tolist()}
    out = {'ok': True, 'feature': f, 'err_px': [round(float(v), 1) for v in e], 'u': [round(float(v), 4) for v in u]}
    if float(np.hypot(*e)) <= tol_px:
        out.update(done=True, grasp_dx=round(t['dx_ok'] + float(u[0]), 4), grasp_dj1=round(float(u[1]), 4))
        return out, state
    nu = u + np.linalg.solve(J, e)
    if abs(nu[0]) > max_dx or abs(nu[1]) > max_j1:
        out.update(ok=False, why='보정이 한계 밖 (dx %.3f, joint1 %.3f) → 접시를 다시 놓아야 함' % (nu[0], nu[1]))
        return out, state
    out.update(done=False, next_u=[round(float(v), 4) for v in nu])
    return out, state


def held(imgs, roi=HELD_ROI, white_frac_min=0.35, ratio_max=0.5):
    """쥔 채 팔을 움직이며 찍은 사진들: 손가락 근처(roi)는 흰 물건이 계속 보이고 거의 안 변하는데 나머지는 크게 변하면 잡음.
    빈손이면 roi 도 배경처럼 변한다. 반환에 판단 근거 숫자를 같이 준다."""
    x0, y0, x1, y1 = roi
    gs = [cv2.GaussianBlur(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY), (9, 9), 0).astype(np.float32) for i in imgs]
    inside, outside, white = [], [], []
    for a, b in zip(gs, gs[1:]):
        d = np.abs(a - b)
        msk = np.zeros(d.shape, bool); msk[y0:y1, x0:x1] = True
        inside.append(float(d[msk].mean())); outside.append(float(d[~msk].mean()))
    for i in imgs:
        white.append(float((white_mask(i)[y0:y1, x0:x1] > 0).mean()))
    din, dout, wf = float(np.mean(inside)), float(np.mean(outside)), float(np.min(white))
    moved = dout >= 6.0                                    # 배경이 안 변했으면 (팔이 안 움직임) 판단 못 함
    ok = moved and wf >= white_frac_min and din <= ratio_max * dout
    return {'held': bool(ok) if moved else None, 'roi_change': round(din, 1), 'bg_change': round(dout, 1),
            'roi_white_min': round(wf, 2), 'why': '' if moved else '배경 변화가 작음 → 팔을 더 움직여 찍을 것'}


def cleared(before, after, thr=40, frac_min=0.5):
    """잡기 전 사진의 접시 영역이 든 뒤 같은 자세 사진에서 어두워졌으면 (접시가 사라짐) 잡음."""
    m = white_mask(before) > 0
    if m.sum() < WHITE_MIN_AREA:
        return {'cleared': None, 'why': '잡기 전 사진에 접시가 없음'}
    d = cv2.cvtColor(before, cv2.COLOR_BGR2GRAY).astype(np.int16) - cv2.cvtColor(after, cv2.COLOR_BGR2GRAY).astype(np.int16)
    frac = float((d[m] > thr).mean())
    return {'cleared': frac >= frac_min, 'gone_frac': round(frac, 2), 'plate_px': int(m.sum())}


def _img(p):
    i = cv2.imread(p)
    if i is None:
        raise SystemExit('사진을 못 읽음: %s' % p)
    return i


def main(a):
    if len(a) < 2:
        print(__doc__); return 2
    cmd = a[0]
    if cmd == 'feature':
        print(json.dumps(plate_feature(_img(a[1]))))
    elif cmd == 'teach':
        probes, rest = {}, a[4:]
        while rest:
            probes[rest[0][2:]] = (_img(rest[1]), float(rest[2])); rest = rest[3:]
        t = teach(_img(a[1]), float(a[2]), probes)
        with open(a[3], 'w') as f:
            json.dump(t, f, indent=1)
        print(json.dumps(t))
    elif cmd == 'correct':
        with open(a[1]) as f:
            print(json.dumps(correct(json.load(f), _img(a[2])), ensure_ascii=False))
    elif cmd == 'servo':      # servo <teach.json> <state.json> <사진> <dx 옮긴 양> <joint1 돌린 양>
        import os
        with open(a[1]) as f:
            t = json.load(f)
        st = json.load(open(a[2])) if os.path.exists(a[2]) else None
        out, st = servo(t, st, _img(a[3]), [float(a[4]), float(a[5])])
        if st:
            json.dump(st, open(a[2], 'w'))
        print(json.dumps(out, ensure_ascii=False))
    elif cmd == 'held':
        print(json.dumps(held([_img(p) for p in a[1:]]), ensure_ascii=False))
    elif cmd == 'cleared':
        print(json.dumps(cleared(_img(a[1]), _img(a[2])), ensure_ascii=False))
    else:
        print(__doc__); return 2
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
