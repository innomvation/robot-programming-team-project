#!/usr/bin/env python3
"""표준 접근 자세로 가는 계획 (ROS 없음, 11/22 정후: 603c4b7 approach 를 approach_pose 정의로 맞춤).

wrist_vision_node.approach 가 부른다. ROS·카메라 없이 계산만 하므로 데스크탑·윈도우에서 바로 시험할 수 있다 (test_approach_plan.py).
  ① 물체 위치 (base_link x, y) → ② 쥘 자리 (손끝 x, y, z) → ③ 표준 접근 자세 IK (approach_pose.approach_q) → ④ 가는 길의 자세 목록
가르친 쥐기 자세(*_taught.json)를 쓰지 않는다 → 컵이 아닌 물체(접시·숟가락·젓가락)도 같은 방법으로 접근 자세를 만든다.
안 닿으면 숙임을 바꾸지 않는다 (ACT 가 본 적 없는 시작 자세가 되므로). 대신 LIMO 가 옆면을 따라 얼마나 가면 닿는지(need_move)를 돌려준다.

usage: approach_plan.py OBJ X Y [BOARD_Z]   -> 계획 JSON (BOARD_Z 기본: 식기함 판 고정값)
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_ik  # noqa: E402
import approach_pose as AP  # noqa: E402

# object_markers.py 와 같은 값 (그 파일은 ROS 를 import 해서 여기서 부르지 않는다). 바꿀 때 같이 바꾼다.
CUP_H = 0.092             # 엎은 종이컵 높이 (environment.yaml cups.E1_height, 실측 11-02)
GRIP_BELOW_TOP = 0.018    # 컵을 쥐는 손끝 높이: 컵 윗면에서 아래로
BOARD_Z_FIXED = -0.145 + 0.16   # 식기함 판 높이 (base_link m), wrist_vision_node.Vision.BOARD_Z_FIXED 와 같음

# 물체 가운데 → 쥘 손끝 자리 (팔 축 기준 앞(+ 팔에서 멀어짐), 왼(+)) m.
# 확인 필요: 지금은 모두 0 (물체 가운데 바로 위). 접시는 테두리를 쥐므로 0 이 아닐 것 (11/18 시험: dx +4 cm).
# 시범의 쥐는 순간 손끝과 물체 위치를 비교해 정한다. 요청의 grasp_offset_rt 로 덮어쓸 수 있다.
GRASP_OFFSET_RT = {'cup': (0.0, 0.0), 'plate': (0.0, 0.0), 'spoon': (0.0, 0.0), 'chopsticks': (0.0, 0.0)}

# 11/23 정후: 젓가락·숟가락은 컵에 꽂혀 컵 밖으로 길게 튀어나와 있다. 납작한 물체 기준 표준 접근 자세 (쥘 자리 위 9 cm = 판 위 약 10 cm) 로 내려오면
# 컵·젓가락 끝에 손이 닿을 수 있어서 쥘 자리 위 18 cm 에서 선다. 요청의 h0 를 주면 그 값이 먼저다.
# 높이를 올리면 닿는 범위가 줄어든다 (팔 축 0.34 → 0.30 m, 가짜 계산). 표준 (시범 자르기 기준) 과 달라서 ACT 시작 자세로는 쓰지 못한다.
# 11/27 정후: 접시는 쥘 자리 위 7 cm (표준 9 cm 보다 2 cm 낮게) 에서 선다. 가까이 간 상태에서 2 cm 더 아래로 가게 해 달라는 요청.
# 실물에서 손끝 높이가 접근 도착 때 0.105 → 0.088 m (약 1.7 cm 낮음). 시범 시작 높이의 가장 낮은 쪽 (약 7.2 cm) 과 비슷한 높이다.
# 실물 시험: 왼쪽 접시는 쥠을 눈으로 확인, 오른쪽 접시 3회는 끝 그리퍼 값 (-0.05 안팎) 만 봤고 쥠은 눈으로 확인 못 함 (접시는 빈손과 값이 비슷).
# 표준과 달라서 plan() 경고에 '표준과 다른 접근 자세' 가 남는다 (의도한 것).
H0_BY_KIND = {'plate': 0.07, 'spoon': 0.18, 'chopsticks': 0.18}
# 11/23 정후: 컵에 꽂힌 젓가락·숟가락은 이웃 (같은 컵의 다른 젓가락) 이 접근 자세 화면에 늘 들어오고, 컵마다 인식 id 가 바뀌어 옛 기록도 섞인다.
# 그래서 이 종류는 '다른 식기가 화면에 들어오면 거부' 점검을 기본으로 끈다 (요청에 only_target 을 주면 그 값). 접시·컵은 켜 둔다.
# 접근만 하므로 충돌 위험이 커지지는 않지만, ACT 로 넘길 때는 시작 화면 정리가 필요해서 다시 켜야 한다 (확인 필요).
NO_OTHERS_CHECK = ('spoon', 'chopsticks')


def h0_of(obj):
    """물체 종류별 접근 높이 (쥘 자리 위 m). 정해 둔 것이 없으면 표준 AP.H0."""
    return H0_BY_KIND.get(obj, AP.H0)


PRE_UP = 0.06             # 접근 자세 바로 위 대기점 (m). 전체 보기 → 대기점 → 수직으로 접근 자세 (11/19 컵 집기의 '14 cm 위 → 수직' 과 같은 생각)
DIP_TOL = 0.02            # 가는 길에서 손끝이 접근 자세보다 이만큼 넘게 낮아지면 거부 (옆 물체 위를 낮게 지나지 않게)
ALONG_MAX = 0.40          # need_move: 옆면을 따라 앞뒤로 찾아볼 거리 (m)
# 12/11 리드: '② 에서 충분히 닿는데 왜 안 집냐'. 표준 숙임 57° (PITCH0 1.0) 로 고정하면 팔 축에서 옆 0.31 m (컵) 까지만 풀림.
# 덜 숙이면 (0.8 → 0.6 → 0.4 rad) 0.37 m 까지 닿는다. 표준으로 안 닿을 때만 차례로 덜 숙여 본다 (경고에 남김).
# 위험: ACT 시범은 57° 근처에서 시작 → 덜 숙인 시작 자세는 모델이 처음 보는 자세 (실물 확인 필요). WV_PITCH_FALLBACK=0 이면 끔
PITCH_FALLBACK = [float(v) for v in os.environ.get('WV_PITCH_FALLBACK', '0.8,0.6,0.4').split(',') if v.strip() and v.strip() != '0']


def joint1_frame(x, y):
    """팔 축에서 본 (거리 r, 방향 각)."""
    return math.hypot(x - omx_ik.J1[0], y - omx_ik.J1_Y), math.atan2(y - omx_ik.J1_Y, x - omx_ik.J1[0])


def grasp_spot(obj, obj_xy, board_z, grasp_z=None, offset_rt=None):
    """물체 가운데 (x, y) + 판 높이 → 쥘 손끝 (x, y, z).
    z: 컵은 판 + 컵 높이 − 윗면에서 쥐는 깊이, 납작한 물체는 approach_pose.grasp_z_of (판 + 1~2 cm). grasp_z 를 주면 그 값."""
    x, y = float(obj_xy[0]), float(obj_xy[1])
    fr, lt = offset_rt if offset_rt is not None else GRASP_OFFSET_RT.get(obj, (0.0, 0.0))
    _, a = joint1_frame(x, y)
    gx = x + fr * math.cos(a) - lt * math.sin(a)
    gy = y + fr * math.sin(a) + lt * math.cos(a)
    if grasp_z is None:
        grasp_z = board_z + CUP_H - GRIP_BELOW_TOP if obj == 'cup' else AP.grasp_z_of(board_z, obj)
    return gx, gy, float(grasp_z)


def _solve(obj, obj_xy, board_z, h0, pitch, yaw, grasp_z, offset_rt):
    g = grasp_spot(obj, obj_xy, board_z, grasp_z, offset_rt)
    return g, AP.approach_q(g[0], g[1], g[2], yaw=yaw, h0=h0, pitch=pitch)


def _solve_any(obj, obj_xy, board_z, h0, pitch, yaw, grasp_z, offset_rt):
    """표준 숙임 pitch 로 먼저, 안 닿으면 PITCH_FALLBACK 차례로 (표준일 때만). → (쥘 자리, 관절값, 쓴 숙임). 다 안 되면 첫 ValueError."""
    tries = [pitch] + ([p for p in PITCH_FALLBACK if p < pitch] if abs(pitch - AP.PITCH0) < 1e-9 else [])
    err = None
    for p in tries:
        try:
            g, q = _solve(obj, obj_xy, board_z, h0, p, yaw, grasp_z, offset_rt)
            return g, q, p
        except ValueError as e:
            err = err or e
    raise err


def need_move(obj, obj_xy, board_z, h0=None, pitch=AP.PITCH0, yaw=None, grasp_z=None, offset_rt=None):
    """안 닿는 물체 → LIMO 가 식기함 옆면을 따라 (base_link x 방향) 얼마나 가면 표준 접근 자세가 닿나.
    LIMO 가 앞으로 s 가면 물체는 팔 기준 x − s 로 보인다 (wrist_vision_node.reach_info 와 같은 약속). 1 cm 씩, 가까운 쪽 먼저."""
    if h0 is None:
        h0 = h0_of(obj)
    x, y = float(obj_xy[0]), float(obj_xy[1])
    gz = grasp_spot(obj, obj_xy, board_z, grasp_z, offset_rt)[2]
    r, _ = joint1_frame(x, y)
    out = {'target_base_xy': [round(x, 3), round(y, 3)], 'from_joint1_m': round(r, 3), 'grasp_z': round(gz, 4), 'along_x_m': None,
           'note': 'along_x_m: 옆면을 따라 앞(+)/뒤(−)로 이만큼 가면 표준 접근 자세가 닿음 (IK 확인, 몸통 충돌은 데몬이 따로 검사)'}
    for k in range(0, int(round(ALONG_MAX * 100)) + 1):
        for sgn in ((1,) if k == 0 else (1, -1)):
            s = sgn * 0.01 * k
            try:
                _solve_any(obj, (x - s, y), board_z, h0, pitch, yaw, grasp_z, offset_rt)
            except ValueError:
                continue
            out['along_x_m'] = round(s, 3)
            return out
    out['why'] = '앞뒤로 %.0f cm 안에서는 안 닿음 (옆으로 %.2f m) → 식기함 옆면에 더 붙거나 다른 옆면에서' % (ALONG_MAX * 100, y)
    return out


def path_min_z(qs, n=20):
    """자세 목록을 관절 공간에서 곧게 이을 때 (데몬 traj 와 같은 꼴) 손끝이 가장 낮아지는 높이."""
    zmin = min(omx_ik.fk(list(q[:5]))[2] for q in qs)
    for a, b in zip(qs, qs[1:]):
        for k in range(1, n):
            t = k / n
            zmin = min(zmin, omx_ik.fk([u + (v - u) * t for u, v in zip(a[:5], b[:5])])[2])
    return zmin


def plan(obj, obj_xy, board_z, q_from=None, h0=None, pitch=AP.PITCH0, yaw=None, grasp_z=None, offset_rt=None, pre_up=PRE_UP):
    """표준 접근 자세 계획. 성공: {'ok': True, 'grasp_xyz', 'start_q', 'pre_q' (없으면 None), 'tip_start_xyz', 'r_from_joint1', 'path_min_z', 'warnings'}
    실패: {'ok': False, 'why', 'need_move'?}. q_from (지금 자세, 보통 전체 보기) 을 주면 가는 길이 접근 자세보다 낮아지는지 본다."""
    warnings = []
    if h0 is None:
        h0 = h0_of(obj)       # 종류별 기본 (접시 0.07, 젓가락·숟가락 0.18, 그 밖에는 표준 0.09)
    if abs(h0 - AP.H0) > 1e-9 or abs(pitch - AP.PITCH0) > 1e-9:
        warnings.append('표준과 다른 접근 자세 (h0 %.3f, 숙임 %.2f; 표준 %.3f, %.2f) → 시범 자르기 기준과 다름' % (h0, pitch, AP.H0, AP.PITCH0))
    try:
        g, sq, used = _solve_any(obj, obj_xy, board_z, h0, pitch, yaw, grasp_z, offset_rt)
    except ValueError as e:
        return {'ok': False, 'why': '표준 접근 자세가 안 닿음: %s' % e,
                'need_move': need_move(obj, obj_xy, board_z, h0, pitch, yaw, grasp_z, offset_rt)}
    if abs(used - pitch) > 1e-9:
        warnings.append('표준 숙임 %.2f 로는 안 닿아 %.2f rad (%.0f°) 로 덜 숙임 → ACT 시범과 다른 시작 자세 (12/11)' % (pitch, used, math.degrees(used)))
        pitch = used
    sq = [round(float(v), 4) for v in sq]
    pre, pre_used = None, 0.0
    # 대기점: pre_up 이 안 닿으면 2/3, 1/3 로 낮춰 본다 (도달 끝에서는 위로 갈수록 안 닿음. 컵은 r 0.27~0.31 m 에서 6 cm 위가 안 닿음)
    for up in ([pre_up, pre_up * 2 / 3, pre_up / 3] if pre_up > 0 else []):
        try:
            pre = [round(float(v), 4) for v in AP.approach_q(g[0], g[1], g[2], yaw=yaw, h0=h0 + up, pitch=pitch)]
            pre_used = round(up, 4)
            break
        except ValueError:
            pass
    if pre_up > 0 and pre is None:
        warnings.append('접근 자세 위 대기점이 %.0f cm 위까지 모두 안 닿음 → 대기점 없이 바로 감' % (pre_up * 100 / 3))
    tip = omx_ik.fk(sq)
    r, _ = joint1_frame(g[0], g[1])
    out = {'ok': True, 'grasp_xyz': [round(v, 4) for v in g], 'start_q': sq, 'pre_q': pre, 'pre_up': pre_used,
           'tip_start_xyz': [round(v, 4) for v in tip], 'r_from_joint1': round(r, 4), 'h0': h0, 'pitch': pitch, 'warnings': warnings}
    if q_from is not None:
        qs = [list(q_from)] + ([pre] if pre else []) + [sq]
        zmin = path_min_z(qs)
        out['path_min_z'] = round(zmin, 4)
        if zmin < tip[2] - DIP_TOL:
            return {'ok': False, 'why': '가는 길에서 손끝이 접근 자세보다 %.1f cm 낮아짐 (옆 물체 위를 낮게 지날 수 있음) → 거부' % ((tip[2] - zmin) * 100),
                    'plan': out}
    return out


def pick_target(tracks, kind, rule='leftmost', want_id=None, now=None, max_age=60.0, min_conf=0.4):
    """scan 직후 목록 (object_markers.tracks: id → {'id','obj','conf','state','where','t','box'}) 에서 접근할 물체를 고른다 (11/23).
    kind: cup | plate | spoon | chopsticks.  rule: leftmost | rightmost (전체 보기 사진 상자의 x 중심) | only (그 종류가 하나일 때만).
    want_id 를 주면 그 id. 최근 max_age s 안에 본 것만 (옛 배치의 기록은 뺀다). 신뢰도 min_conf 이상이 있으면 그 안에서만 고른다.
    (고른 track, 이유) 또는 (None, 이유). 안 닿는 물체를 다른 물체로 바꾸지는 않는다 (그건 부르는 쪽이 정한다)."""
    import time as _time
    now = _time.time() if now is None else now
    seen = [t for t in tracks.values() if t.get('state') == 'seen' and t.get('where') == 'holder' and now - float(t.get('t') or 0.0) <= max_age]
    if want_id:
        for t in seen:
            if t.get('id') == want_id:
                return t, 'id 지정'
        return None, '%s 가 최근 %d s 안에 본 목록에 없음 (있는 것: %s)' % (want_id, max_age, sorted(t['id'] for t in seen))
    cand = [t for t in seen if t.get('obj') == kind]
    if not cand:
        return None, '%s 가 안 보임 (최근 본 것: %s)' % (kind, sorted(t['id'] for t in seen))
    if rule == 'only':
        if len(cand) != 1:
            return None, '%s 가 %d 개라 only 규칙으로 못 고름: %s' % (kind, len(cand), sorted(t['id'] for t in cand))
        return cand[0], 'only'

    def cx(t):
        b = t.get('box')
        return (b[0] + b[2]) / 2.0 if b else None
    boxed = [t for t in cand if cx(t) is not None]
    if not boxed:
        return None, '사진 위 위치 (box) 가 없어 %s 규칙을 못 씀' % rule
    good = [t for t in boxed if float(t.get('conf') or 0.0) >= min_conf] or boxed
    best = min(good, key=cx) if rule == 'leftmost' else max(good, key=cx)
    return best, '%s (사진 x 중심 %.0f, 후보 %s)' % (rule, cx(best), [(t['id'], round(cx(t)), t.get('conf')) for t in boxed])


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) < 3:
        print(__doc__)
        sys.exit(1)
    print(json.dumps(plan(a[0], (float(a[1]), float(a[2])), float(a[3]) if len(a) > 3 else BOARD_Z_FIXED), ensure_ascii=False, indent=1))
