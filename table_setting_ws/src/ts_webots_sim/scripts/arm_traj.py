#!/usr/bin/env python3
"""'관절값 목록 따라가기'(traj) 명령의 검사·계획. ROS 없이 돈다 (팔 데몬 arm_daemon.py 와 시험·시퀀스 생성기가 같이 쓴다).

요청 (JSON):
  {"id": "...", "waypoints": [{"q": [j1..j5], "g": 그리퍼(선택), "t": 초(선택), "tag": "pre"/"grasp"/...(선택),
                               "grip_t": 그리퍼 이동 초(선택), "wait": 초(선택)}, ...],
   "speed_scale": 1.0, "timeout_s": 선택, "end": "fold"|"hold", "hold_s": 0~10, "object": "cup"|"plate"|..., "record": false}
  또는 미리 만든 시퀀스: {"id", "preset": "cup_1", "dx": 0.0, "dz": 0.0, "speed_scale": 0.3, "put_back": true, "until": "lift", ...}
  (put_back false = 되놓지 않고 쥔 채 접기, until = 그 tag 웨이포인트까지만 하고 end 로)
웨이포인트 하나 = 팔을 q 로 (t 초 / speed_scale, t 를 빼면 속도 한계로 계산) → 도착하면 g 가 있으면 그리퍼를 g 로 → wait 초 기다림.
닫는 g (지금 그리퍼 목표보다 작음) 뒤에는 잡음 판정 (holding_object, 그리퍼 위치).

검사 (하나라도 어기면 실행 전에 거부, 이유는 result 의 why):
  관절 한계 (omx_ik.LIMITS = 실물 xacro, 출처는 omx_ik.py), 그리퍼 [gripper_min, gripper_open_max],
  관절 최대 속도·가속 (아래 기본값 출처), 웨이포인트 사이 한 번에 너무 큰 점프, 손끝·손목이 바닥/LIMO 몸통보다 아래 (FK, 구간 사이도 표본),
  끝 접기 구간 (마지막 웨이포인트 → fold_q) 도 같은 검사.
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PRESET_DIR = os.path.join(HERE, '..', 'config', 'grasp_seqs')
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']

# ---- 기본값 (arm_daemon.yaml 의 traj_* 로 덮어씀). 출처·근거:
# 속도: 실물 설정에는 쓸 만한 속도 한계가 없다.
#   - URDF omx_f_arm.urdf.xacro <limit velocity="4.8"> 는 모든 관절 같은 자리 표시 값.
#   - omx_f.ros2_control.xacro 의 Drive Mode 4 = 시간 기반 프로파일이라 Profile Velocity 50 / Acceleration 25 는 rad/s 가 아니라
#     '목표 하나를 50 ms 안에 (가속 25 ms)' 이다. JTC 가 100 Hz 로 목표를 보내므로 모터 쪽에서 속도를 막지 않는다.
#   그래서 사람이 텔레오퍼레이션으로 실물 팔로워를 움직인 시범(11/16 컵 51·접시 58, 11/17 수저 99 에피소드, observation.state 30 Hz,
#   5프레임 평균 뒤 미분)의 관절 속도 99 백분위수 [1.72, 1.63, 1.72, 1.45, 1.17] rad/s, 가속 99 백분위수 [6.4, 8.8, 7.7, 6.4, 4.1] rad/s² 를 넘지 않게
#   잡았다. 어깨 joint2 (ID12) 는 과부하 기록(11/02, 11/16)이 있어 더 낮게.
DEFAULTS = {
    'traj_vmax': [1.5, 1.2, 1.5, 1.5, 1.5],     # rad/s (joint1..5), speed_scale 를 곱한 뒤의 실제 궤적 속도로 검사
    'traj_amax': [6.0, 5.0, 6.0, 6.0, 4.0],     # rad/s², 웨이포인트에서 속도가 바뀌는 양 / 앞뒤 구간 평균 시간 (처음·끝·그리퍼 단계 앞뒤는 정지)
    'traj_grip_vmax': 1.0,                      # rad/s, 시범 그리퍼 속도 99.9 백분위수 1.34
    'traj_max_step': [1.3, 1.3, 1.3, 1.3, 1.3],  # rad, 웨이포인트 한 구간(지금 자세 → 첫 웨이포인트 포함)의 관절별 최대 변화
    'traj_min_seg_s': 0.3,                      # 구간 최소 시간 (s, speed_scale 적용 뒤)
    'traj_auto_speed': 0.6,                     # t 를 안 주면 t = 최대 (|Δq| / (vmax × 이 값)) (speed_scale 1.0 기준)
    'traj_speed_scale_max': 1.0,                # 근거: 위 한계는 사람 시범 속도 수준이다. 그보다 빠른 실물 동작은 시험 안 함
    'traj_speed_scale_min': 0.1,
    'traj_max_waypoints': 60,
    'traj_hold_s_max': 10.0,                    # 리드 규칙: 팔을 뻗은 채로 기다리지 않는다
    'traj_fold_speed': 0.5,                     # 접기 (stop·경보·실패 뒤, 끝 접기) 속도 = vmax × 이 값
    'gripper_min': -0.15,                       # 그리퍼 명령 최소. 리더 그리퍼 offset -0.15 = 텔레오퍼레이션에서 팔로워가 받는 가장 닫힌 명령 (limo_omx_teleop.md),
                                                # 시범 action 최소 -0.142
    # 바닥·몸통 (omx_ik 기준 좌표 = LIMO 몸체 기준점, 바닥 위 0.145 = environment.yaml robot.body_origin_height)
    'traj_floor_z': -0.145,
    'traj_floor_margin': 0.03,                  # 손끝이 바닥 위 3 cm 아래로 가면 거부
    # LIMO 몸통 상자 (x, y 범위, 윗면 z). 크기는 AgileX LIMO 사양 322 × 220 mm 를 기준점 중심으로 둔 값 (실측 아님, 확인 필요),
    # 윗면 = 팔 받침 높이 0.06 (environment.yaml D1 - 몸체 기준점, 추정). 접은 자세 손끝 z 0.076 이 통과해야 한다
    'traj_body_box': [-0.17, 0.17, -0.12, 0.12],
    'traj_body_top_z': 0.06,
    'traj_body_margin': 0.01,
    'traj_path_samples': 8,                     # 구간마다 FK 를 볼 중간 점 수 (관절 공간 직선 = JTC 위치만 궤적의 보간)
    'traj_hold_min': {'cup': 0.30},             # 잡음 판정: 닫은 뒤 그리퍼 ≥ 이 값이면 잡음. 컵 시범 0.38~0.46 / 빈손 약 -0.06
    'traj_empty_g': -0.06,                      # 빈손 그리퍼 (11/16 실물 -0.055, 텔레오퍼레이션 끝까지 쥐면 -0.06~-0.09)
}


class TrajRefused(Exception):
    pass


def settings(d=None):
    c = dict(DEFAULTS)
    for k, v in (d or {}).items():
        if k in DEFAULTS and v is not None:
            c[k] = v
    return c


# ------------------------------------------------------------------ 기하
def _omx():
    import omx_ik
    return omx_ik


def wrist_point(q):
    """손목 (joint4 축) 위치. omx_ik.fk 와 같은 좌표."""
    k = _omx()
    q1, q2, q3 = q[0], q[1], q[2]
    r = k.A[0] * math.cos(q2) + k.A[1] * math.sin(q2) + k.L2 * math.cos(q2 + q3)
    z = -k.A[0] * math.sin(q2) + k.A[1] * math.cos(q2) - k.L2 * math.sin(q2 + q3)
    return k.J1[0] + r * math.cos(q1), k.J1_Y + r * math.sin(q1), k.SHOULDER_Z + z


def point_bad(p, c, what):
    x, y, z = p
    fz = float(c['traj_floor_z']) + float(c['traj_floor_margin'])
    if z < fz:
        return '%s 높이 %.3f < 바닥 + 여유 %.3f (z, LIMO 기준점 기준 m)' % (what, z, fz)
    x0, x1, y0, y1 = [float(v) for v in c['traj_body_box']]
    top = float(c['traj_body_top_z']) + float(c['traj_body_margin'])
    if x0 <= x <= x1 and y0 <= y <= y1 and z < top:
        return '%s (%.3f, %.3f, %.3f) 가 LIMO 몸통 위 %.3f 보다 낮음' % (what, x, y, z, top)
    return None


def pose_bad(q, c):
    k = _omx()
    for p, what in ((k.fk(q), '손끝'), (wrist_point(q), '손목')):
        b = point_bad(p, c, what)
        if b:
            return b
    # 손목 카메라 브래킷 (연장값 = environment.yaml robot.camera_bracket_extension, 모양은 arm_geom.py)
    import arm_geom
    for what, p in arm_geom.bracket_points(q):
        b = point_bad(p, c, '카메라 브래킷 ' + what)
        if b:
            return b
    return None


def check_limits(q):
    try:
        _omx().check_limits(q)
    except ValueError as e:
        return str(e)
    return None


# ------------------------------------------------------------------ 계획
def seg_time_auto(qa, qb, c, frac=None):
    frac = float(c['traj_auto_speed'] if frac is None else frac)
    vm = [float(v) for v in c['traj_vmax']]
    t = max(abs(b - a) / (v * frac) for a, b, v in zip(qa, qb, vm))
    return max(float(c['traj_min_seg_s']), math.ceil(t * 10) / 10.0)


def check_segment(qa, qb, T, c, label, jump=True):
    """한 구간 (qa → qb, 실제 시간 T) 의 점프·속도·경로 FK. 이유 글 또는 None.
    jump=False: 데몬이 스스로 만드는 접기 구간 (관절 공간 직선이라 나눠도 경로가 같다) — 점프 대신 FK 표본을 더 촘촘히."""
    ms = [float(v) for v in c['traj_max_step']]
    vm = [float(v) for v in c['traj_vmax']]
    for j, (a, b) in enumerate(zip(qa, qb)):
        d = abs(b - a)
        if jump and d > ms[j] + 1e-9:
            return '%s: %s 한 번에 %.3f rad > 최대 점프 %.2f (중간 웨이포인트를 넣기)' % (label, ARM[j], d, ms[j])
        if T > 0 and d / T > vm[j] + 1e-9:
            return '%s: %s 속도 %.2f rad/s > 한계 %.2f (%.3f rad / %.2f s, t 를 늘리거나 speed_scale 을 줄이기)' % (
                label, ARM[j], d / T, vm[j], d, T)
    n = int(c['traj_path_samples'])
    if not jump:
        n = max(n, int(math.ceil(max(abs(b - a) for a, b in zip(qa, qb)) / 0.1)))
    for i in range(1, n + 1):
        a = i / float(n + 1)
        q = [x + (y - x) * a for x, y in zip(qa, qb)]
        b = pose_bad(q, c)
        if b:
            return '%s 중간 (%.0f%%): %s' % (label, a * 100, b)
    return None


def check_accel(segs, c):
    """segs = [(qa, qb, T, stop_after)] 연속 구간. 처음은 정지에서, stop_after 이면 그 뒤 정지."""
    am = [float(v) for v in c['traj_amax']]
    prev_v, prev_T = [0.0] * 5, None
    for k, (qa, qb, T, stop_after, label) in enumerate(segs):
        v = [(b - a) / T for a, b in zip(qa, qb)]
        checks = [('시작', prev_v, v, T / 2.0 if prev_T is None else (prev_T + T) / 2.0)]
        if stop_after:
            checks.append(('끝', v, [0.0] * 5, T / 2.0))
        for which, v0, v1, dt in checks:
            for j in range(5):
                a = abs(v1[j] - v0[j]) / dt
                if a > am[j] + 1e-9:
                    return '%s %s: %s 가속 %.2f rad/s² > 한계 %.1f (t 를 늘리거나 중간 웨이포인트를 넣기)' % (label, which, ARM[j], a, am[j])
        prev_v, prev_T = ([0.0] * 5, None) if stop_after else (v, T)
    return None


OFFSET_TAGS = ('pre', 'grasp', 'lift', 'putback')


def apply_offsets(wps, dx=0.0, dz=0.0, tags=OFFSET_TAGS):
    """tag 가 tags 안인 웨이포인트를 손끝 기준으로 옮긴다: dz = 위(+), dx = 팔 joint1 축에서 멀어지는 방향(+, 수평).
    IK (omx_ik.ik, 팔꿈치 위 해) 로 위치만 바꾸고 손 기울기(pitch = q2+q3+q4)와 손가락 방향(yaw = q1-q5)은 그대로
    (안 닿을 때만 기울기를 조금 바꾸고 웨이포인트에 pitch_change 로 남긴다)."""
    if not dx and not dz:
        return wps
    k = _omx()
    out = []
    for w in wps:
        w = dict(w)
        if w.get('tag') in tags and w.get('q') is not None:
            q = [float(v) for v in w['q']]
            x, y, z = k.fk(q)
            r = math.hypot(x - k.J1[0], y - k.J1_Y)
            ux, uy = (x - k.J1[0]) / r, (y - k.J1_Y) / r
            # 손 기울기를 그대로 둔 IK 가 먼저. 시범 쥐기 자세는 팔꿈치가 거의 펴져 있어 (손목까지 0.28 m, 최대 0.281) 바깥·위로는
            # 같은 기울기로 안 닿는 경우가 많다 → 그때만 기울기를 0.05 rad 씩 ±0.3 안에서 바꿔 본다 (바꾼 값은 pitch_change 로 남김)
            p0, qn, err = q[1] + q[2] + q[3], None, None
            for kk in range(13):
                dp = (kk + 1) // 2 * 0.05 * (1 if kk % 2 else -1)
                try:
                    qn = k.ik(x + ux * dx, y + uy * dx, z + dz, yaw=q[0] - q[4], pitch=p0 + dp)
                    if dp:
                        w['pitch_change'] = round(dp, 2)
                    break
                except ValueError as e:
                    err = e
            if qn is None:
                raise TrajRefused('오프셋 dx %.3f dz %.3f 를 %s 에 적용 못 함: %s' % (dx, dz, w.get('tag'), err))
            # ik 는 q5 를 ±pi 로 감는다. 원래 q5 와 가까운 쪽으로
            qn[4] = q[4] + math.atan2(math.sin(qn[4] - q[4]), math.cos(qn[4] - q[4]))
            w['q'] = [round(v, 4) for v in qn]
            w['offset'] = [dx, dz]
        out.append(w)
    return out


def load_preset(name):
    if not name or '/' in name or '..' in name:
        raise TrajRefused('preset 이름이 이상함: %r' % name)
    p = os.path.join(os.environ.get('ARMD_PRESET_DIR') or PRESET_DIR, name + '.json')
    if not os.path.exists(p):
        have = sorted(f[:-5] for f in os.listdir(os.path.dirname(p)) if f.endswith('.json')) if os.path.isdir(os.path.dirname(p)) else []
        raise TrajRefused('preset %r 없음 (있는 것: %s)' % (name, ', '.join(have)))
    with open(p) as f:
        return json.load(f)


def plan(req, q_now, g_now, fold_q, c, gripper_open_max):
    """요청 → 실행 계획. 어기면 TrajRefused. q_now = 지금 관절 (None 이면 첫 구간 검사 생략, 시퀀스 파일 검증용).
    반환: {'segs': [...], 'end', 'hold_s', 'speed_scale', 'object', 'est_s', 'fold': {...}, 'waypoints': [...]}"""
    if not isinstance(req, dict):
        raise TrajRefused('JSON 객체가 아님')
    preset = None
    if req.get('preset'):
        preset = load_preset(req['preset'])
        wps = preset['waypoints']
        base = {k: preset.get(k) for k in ('end', 'hold_s', 'object', 'speed_scale')}
    else:
        wps = req.get('waypoints')
        base = {}
    if not isinstance(wps, list) or not wps:
        raise TrajRefused('waypoints 가 없음 (또는 preset)')
    if len(wps) > int(c['traj_max_waypoints']):
        raise TrajRefused('웨이포인트 %d 개 > 최대 %d' % (len(wps), int(c['traj_max_waypoints'])))
    get = lambda k, d=None: req.get(k) if req.get(k) is not None else (base.get(k) if base.get(k) is not None else d)  # noqa: E731
    try:
        ss = float(get('speed_scale', 1.0))
        dx, dz = float(req.get('dx') or 0.0), float(req.get('dz') or 0.0)
        hold_s = float(get('hold_s', 0.0))
    except (TypeError, ValueError) as e:
        raise TrajRefused('숫자가 아님: %s' % e)
    if not float(c['traj_speed_scale_min']) <= ss <= float(c['traj_speed_scale_max']):
        raise TrajRefused('speed_scale %.2f 는 %.2f ~ %.2f 밖 (상한 근거: 속도 한계 = 사람 시범 속도 수준)' % (
            ss, float(c['traj_speed_scale_min']), float(c['traj_speed_scale_max'])))
    if abs(dx) > 0.05 or abs(dz) > 0.05:
        raise TrajRefused('dx/dz 는 ±0.05 m 안 (dx %.3f, dz %.3f)' % (dx, dz))
    end = get('end', 'fold')
    if end not in ('fold', 'hold'):
        raise TrajRefused('end 는 "fold" 또는 "hold"')
    if end == 'hold' and not 0.0 <= hold_s <= float(c['traj_hold_s_max']):
        raise TrajRefused('hold_s %.1f 는 0 ~ %.0f s 밖 (팔을 뻗은 채로 오래 기다리지 않는다)' % (hold_s, float(c['traj_hold_s_max'])))
    put_back = get('put_back', True)
    if not isinstance(put_back, bool):
        raise TrajRefused('put_back 은 true/false')
    wps = [w for w in wps if not isinstance(w, dict) or w.get('part') not in (('keep',) if put_back else ('putback',))]
    until = req.get('until')
    if until:
        k = next((i for i, w in enumerate(wps) if isinstance(w, dict) and w.get('tag') == until), None)
        if k is None:
            raise TrajRefused('until %r: 그 tag 의 웨이포인트가 없음 (%s)' % (
                until, ', '.join(sorted({w.get('tag') for w in wps if isinstance(w, dict) and w.get('tag')}))))
        wps = wps[:k + 1]
    wps = apply_offsets(wps, dx, dz)
    gmin, gmax = float(c['gripper_min']), float(gripper_open_max)
    g_cur = g_now
    q_prev = [float(v) for v in q_now] if q_now is not None else None
    steps = []     # [{'kind': 'arm', 'qs', 'times', 'labels'} | {'kind': 'grip', 'g', 'T', 'closing'} | {'kind': 'wait', 's'}]
    run = None     # 진행 중인 팔 묶음 (그리퍼·wait 이 없는 연속 웨이포인트 = 궤적 하나)
    acc = []       # 가속 검사용 구간
    out_wps = []
    for i, w in enumerate(wps):
        label = '웨이포인트 %d%s' % (i + 1, (' (%s)' % w['tag']) if w.get('tag') else '')
        if not isinstance(w, dict):
            raise TrajRefused('%s: 객체가 아님' % label)
        q = w.get('q')
        if q is not None:
            try:
                q = [float(v) for v in q]
            except (TypeError, ValueError):
                raise TrajRefused('%s: q 가 숫자 목록이 아님' % label)
            if len(q) != 5 or any(math.isnan(v) or math.isinf(v) for v in q):
                raise TrajRefused('%s: q 는 관절 5개 (joint1..5)' % label)
            bad = check_limits(q) or pose_bad(q, c)
            if bad:
                raise TrajRefused('%s: %s' % (label, bad))
            if q_prev is not None:
                if w.get('t') is not None:
                    try:
                        T = float(w['t']) / ss
                    except (TypeError, ValueError):
                        raise TrajRefused('%s: t 가 숫자가 아님' % label)
                    if T < float(c['traj_min_seg_s']) - 1e-9:
                        raise TrajRefused('%s: 구간 시간 %.2f s < 최소 %.2f s' % (label, T, float(c['traj_min_seg_s'])))
                else:
                    T = seg_time_auto(q_prev, q, c) / ss
                bad = check_segment(q_prev, q, T, c, label)
                if bad:
                    raise TrajRefused(bad)
                if run is None:
                    run = {'kind': 'arm', 'qs': [], 'times': [], 'labels': [], 'q0': list(q_prev)}
                    steps.append(run)
                run['qs'].append(q)
                run['times'].append((run['times'][-1] if run['times'] else 0.0) + T)
                run['labels'].append(label)
                acc.append([q_prev, q, T, False, label])
            q_prev = q
        g = w.get('g')
        stop_here = False
        if g is not None:
            try:
                g = float(g)
            except (TypeError, ValueError):
                raise TrajRefused('%s: g 가 숫자가 아님' % label)
            if not gmin - 1e-9 <= g <= gmax + 1e-9:
                raise TrajRefused('%s: 그리퍼 %.3f 는 [%.2f, %.2f] 밖' % (label, g, gmin, gmax))
            gt = w.get('grip_t')
            dg = abs(g - g_cur) if g_cur is not None else abs(gmax - gmin)
            T = max(float(gt) / ss if gt is not None else 0.0, dg / float(c['traj_grip_vmax']) / ss)
            steps.append({'kind': 'grip', 'g': g, 'T': round(max(T, 0.3), 2), 'closing': g_cur is not None and g < g_cur - 0.02,
                          'label': label})
            g_cur = g
            run = None
            stop_here = True
        if w.get('check'):
            steps.append({'kind': 'check', 'label': label})
            run = None
            stop_here = True
        if w.get('wait'):
            s = float(w['wait'])
            if not 0 <= s <= float(c['traj_hold_s_max']):
                raise TrajRefused('%s: wait %.1f 는 0 ~ %.0f s 밖' % (label, s, float(c['traj_hold_s_max'])))
            steps.append({'kind': 'wait', 's': s, 'label': label})
            run = None
            stop_here = True
        if stop_here and acc:
            acc[-1][3] = True
        out_wps.append(w)
    if not any(s['kind'] == 'arm' for s in steps) and q_now is not None and not any(s['kind'] == 'grip' for s in steps):
        raise TrajRefused('할 동작이 없음')
    # 끝 접기 구간: 마지막 자세 → fold_q
    fq = [float(v) for v in fold_q]
    fold = None
    if q_prev is not None:
        Tf = seg_time_auto(q_prev, fq, c, float(c['traj_fold_speed']))
        if max(abs(a - b) for a, b in zip(q_prev, fq)) > 1e-3:
            bad = check_segment(q_prev, fq, Tf, c, '끝 접기 (마지막 → 접은 자세)', jump=False)
            if bad:
                raise TrajRefused(bad + ' — 접은 자세로 가는 웨이포인트를 끝에 직접 넣기')
            fold = {'q': fq, 'T': Tf}
        if acc:
            acc[-1][3] = True
        bad = check_accel([tuple(a) for a in acc], c)
        if bad:
            raise TrajRefused(bad)
    est = sum(s['times'][-1] if s['kind'] == 'arm' else s.get('T', s.get('s', 0.0)) for s in steps)
    est += (hold_s if end == 'hold' else 0.0) + (fold['T'] if fold else 0.0)
    obj = get('object')
    return {'steps': steps, 'end': end, 'hold_s': hold_s if end == 'hold' else 0.0, 'speed_scale': ss, 'object': obj,
            'est_s': round(est, 2), 'fold': fold, 'waypoints': out_wps, 'preset': req.get('preset'), 'dx': dx, 'dz': dz,
            'n_waypoints': len(out_wps), 'put_back': put_back, 'until': until,
            'pitch_changes': [[w.get('tag'), w['pitch_change']] for w in out_wps if isinstance(w, dict) and w.get('pitch_change')]}


def hold_judge(g, obj, c, override=None):
    """닫은 뒤 그리퍼 값으로 잡음 판정. (holding_object True/False/None, 설명)."""
    if g is None:
        return None, '그리퍼 값 없음'
    th = override if override is not None else (c['traj_hold_min'] or {}).get(obj or '')
    if th is None:
        return None, '%s 의 잡음 기준 없음 → 값만 기록 (확인 필요). 빈손 약 %.2f' % (obj or '물건 이름 없음', float(c['traj_empty_g']))
    return g >= float(th), '그리퍼 %.3f %s 기준 %.2f (%s)' % (g, '>=' if g >= float(th) else '<', float(th), obj)


def reverse_path(passed, q_now, start_q, fold_q, c):
    """멈춘 뒤 접기 경로: 지금 → 지나온 웨이포인트를 거꾸로 → 시작 자세 → 접은 자세. 각 구간은 이미 검사한 구간의 역방향.
    시작 자세 → 접은 자세는 검사해서 통과할 때만 (아니면 시작 자세에서 멈춤, 경고). 반환 ([q...], [T...], 경고 또는 None)."""
    pts = [list(q) for q in reversed(passed)] + [list(start_q)]
    qs, ts, prev = [], [], list(q_now)
    for q in pts:
        if max(abs(a - b) for a, b in zip(prev, q)) < 1e-3:
            continue
        qs.append(q)
        ts.append(seg_time_auto(prev, q, c, float(c['traj_fold_speed'])))
        prev = q
    warn = None
    fq = [float(v) for v in fold_q]
    if max(abs(a - b) for a, b in zip(prev, fq)) > 1e-3:
        T = seg_time_auto(prev, fq, c, float(c['traj_fold_speed']))
        bad = check_segment(prev, fq, T, c, '시작 자세 → 접은 자세', jump=False)
        if bad:
            warn = '접은 자세까지 못 감 (%s) → 시작 자세에서 멈춤' % bad
        else:
            qs.append(fq)
            ts.append(T)
    return qs, ts, warn


def check_all_presets(fold_q, c, gripper_open_max=0.70):
    """config/grasp_seqs/*.json 전부를 접은 자세에서 시작한다고 보고 검사 (시험·생성기용). [(이름, 이유 또는 None, 계획)]"""
    out = []
    d = os.environ.get('ARMD_PRESET_DIR') or PRESET_DIR
    for f in sorted(os.listdir(d)):
        if not f.endswith('.json'):
            continue
        name = f[:-5]
        try:
            p = plan({'preset': name}, fold_q, 0.55, fold_q, c, gripper_open_max)
            out.append((name, None, p))
        except TrajRefused as e:
            out.append((name, str(e), None))
    return out


if __name__ == '__main__':
    import sys
    sys.path.insert(0, HERE)
    FOLD = [0.0, -1.68, 1.67, 1.20, 0.0]
    bad = 0
    for name, why, p in check_all_presets(FOLD, settings()):
        for ss in (1.0, 0.3):
            if why is None:
                try:
                    p = plan({'preset': name, 'speed_scale': ss}, FOLD, 0.55, FOLD, settings(), 0.70)
                except TrajRefused as e:
                    why = str(e)
            print('%-14s speed %.1f %s' % (name, ss, ('OK  예상 %.1f s, 웨이포인트 %d' % (p['est_s'], p['n_waypoints'])) if why is None else 'FAIL ' + why))
        bad += why is not None
    sys.exit(1 if bad else 0)
