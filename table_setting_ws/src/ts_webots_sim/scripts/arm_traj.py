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
  관절 최대 속도·가속 (아래 기본값 출처, 보간된 실제 min-jerk 궤적 기준. 자동 시간 구간은 넘으면 늘림), 웨이포인트 사이 한 번에 너무 큰 점프, 팔 링크·그리퍼·카메라 브래킷이 바닥 또는 LIMO 몸통 보호 상자(limo_body.py)에 닿음
  (FK, 웨이포인트와 그 사이 보간 경로 표본),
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
    'traj_vmax': [1.5, 1.2, 1.5, 1.5, 1.5],     # rad/s (joint1..5), speed_scale 를 곱한 뒤 보간된 실제 궤적(min-jerk)의 최대 속도로 검사
    'traj_amax': [6.0, 5.0, 6.0, 6.0, 4.0],     # rad/s², 보간된 실제 궤적(min-jerk, 처음·끝·그리퍼 단계 앞뒤는 정지)의 최대 가속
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
    'traj_floor_margin': 0.03,                  # 팔 점(링크는 반지름 뺀 겉면)이 바닥 위 3 cm 아래로 가면 거부
    # LIMO 몸통·바퀴·받침·본체 카메라·라이다 보호 상자 여러 개 (limo_body.py BOXES, AgileX 공식 xacro·메시에서 잰 값, 실측 아님).
    # 팔 링크(캡슐)·그리퍼 상자 모서리·손끝·카메라 브래킷 점이 (상자 + 반지름 + 이 여유) 안이면 거부
    'traj_body_margin': 0.015,
    'traj_path_samples': 8,                     # 구간마다 FK 를 볼 중간 점 최소 수 (관절 공간 직선 = JTC 위치만 궤적의 보간)
    'traj_path_step': 0.05,                     # 그리고 중간 점 사이 관절 변화가 이 값(rad) 이하가 되게 더 촘촘히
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


def pose_bad(q, c):
    """바닥·LIMO 몸통 보호 상자 검사 (팔 링크·그리퍼·손끝·카메라 브래킷, limo_body.py). 이유 글 또는 None."""
    import limo_body
    return limo_body.collision(q, float(c['traj_floor_z']), float(c['traj_floor_margin']), float(c['traj_body_margin']))


def check_limits(q):
    try:
        _omx().check_limits(q)
    except ValueError as e:
        return str(e)
    return None


def check_limits_from(q, q0):
    """경로 위의 자세 q 의 한계 검사. 단 출발 자세 q0 가 이미 한계 밖인 관절은 q0 값까지는 봐준다 → 한계 밖에서 안쪽으로 되돌아오는 움직임만 허용.
    (11/18: 리드가 힘을 빼고 손으로 어깨를 -1.99 까지 젖혀 가르친 뒤, 거기서 안쪽으로 굽히는 명령조차 '한계 밖' 으로 거부됐다.
     12번은 뒤로 젖혀 버티면 과부하가 나는 모터라 빨리 빼야 했다.) 목표 웨이포인트 자체는 여전히 한계 안이어야 한다."""
    L = _omx().LIMITS
    for j, (name, (lo, hi)) in enumerate(L.items()):
        lo2, hi2 = min(lo, q0[j]), max(hi, q0[j])
        if not lo2 - 1e-6 <= q[j] <= hi2 + 1e-6:
            return 'joint limit: %s=%.4f outside [%.4f, %.4f]%s' % (name, q[j], lo, hi, ' (출발 자세가 한계 밖이라 %.4f 까지만 봐줌)' % q0[j] if (lo2, hi2) != (lo, hi) else '')
    return None


# ------------------------------------------------------------------ 계획
def seg_time_auto(qa, qb, c, frac=None):
    frac = float(c['traj_auto_speed'] if frac is None else frac)
    vm = [float(v) for v in c['traj_vmax']]
    t = max(abs(b - a) / (v * frac) for a, b, v in zip(qa, qb, vm))
    return max(float(c['traj_min_seg_s']), math.ceil(t * 10) / 10.0)


def check_segment(qa, qb, T, c, label, jump=True):
    """한 구간 (qa → qb, 실제 시간 T) 의 점프·속도·경로 FK. 이유 글 또는 None.
    jump=False: 데몬이 스스로 만드는 접기 구간 (관절 공간 직선이라 나눠도 경로가 같다) — 점프 검사 안 함.
    중간 자세는 관절 변화 traj_path_step 마다 (최소 traj_path_samples 개) 팔 전체를 바닥·몸통 상자와 검사."""
    ms = [float(v) for v in c['traj_max_step']]
    vm = [float(v) for v in c['traj_vmax']]
    for j, (a, b) in enumerate(zip(qa, qb)):
        d = abs(b - a)
        if jump and d > ms[j] + 1e-9:
            return '%s: %s 한 번에 %.3f rad > 최대 점프 %.2f (중간 웨이포인트를 넣기)' % (label, ARM[j], d, ms[j])
        if T > 0 and d / T > vm[j] + 1e-9:
            return '%s: %s 속도 %.2f rad/s > 한계 %.2f (%.3f rad / %.2f s, t 를 늘리거나 speed_scale 을 줄이기)' % (
                label, ARM[j], d / T, vm[j], d, T)
    n = max(int(c['traj_path_samples']), int(math.ceil(max(abs(b - a) for a, b in zip(qa, qb)) / float(c['traj_path_step']))) - 1)
    for i in range(1, n + 1):
        a = i / float(n + 1)
        q = [x + (y - x) * a for x, y in zip(qa, qb)]
        b = pose_bad(q, c)
        if b:
            return '%s 중간 (%.0f%%): %s' % (label, a * 100, b)
    return None


# ------------------------------------------------------------------ 매끄러운 궤적 (min-jerk / 5차 다항식)
# 위치만 넣은 JointTrajectory 는 JTC 가 '선형 보간'을 해서 웨이포인트마다 속도가 꺾인다:
#   "Linear: Used, if only position is specified ... Discouraged because it yields trajectories with discontinuous velocities
#    at the waypoints." / "Quintic: Used, if position, velocity and acceleration are specified ... continuity at the acceleration level."
#   https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html (interpolation_method splines 기본)
# 그래서 팔 묶음(멈춤 없이 이어지는 웨이포인트)마다 시작·끝은 속도·가속 0, 중간 웨이포인트 속도는 앞뒤 기울기가 같은 부호면 조화평균
# (넘침 없음), 다르면 0, 가속은 0 으로 정하고 구간마다 5차 다항식(= 그 경계 조건의 jerk 최소 궤적; 경계가 0 이면 min-jerk)을 쓴다.
# 데몬은 웨이포인트에 positions + velocities + accelerations 를 같이 보내므로 JTC 도 같은 5차 다항식으로 보간한다.
# 속도·가속 한계와 바닥·몸통 검사는 이 실제 궤적을 촘촘히 뽑아서 한다.
SMOOTH_DT = 0.01


def _quintic(p0, v0, p1, v1, T):
    """가속 0 경계의 5차 다항식 계수 [c0..c5] (위치 p(t) = sum c_k t^k)."""
    h = p1 - p0
    return [p0, v0, 0.0, (20 * h - (8 * v1 + 12 * v0) * T) / (2 * T ** 3), (-30 * h + (14 * v1 + 16 * v0) * T) / (2 * T ** 4),
            (12 * h - 6 * (v1 + v0) * T) / (2 * T ** 5)]


class Smooth:
    """q0 (t=0, 정지) → qs[i] (times[i], 누적 s) 의 매끄러운 궤적. eval(t) = (q, v, a)."""

    def __init__(self, q0, qs, times):
        self.pts = [list(q0)] + [list(q) for q in qs]
        self.t = [0.0] + [float(x) for x in times]
        n = len(self.pts)
        self.v = [[0.0] * 5 for _ in range(n)]
        for i in range(1, n - 1):
            for j in range(5):
                s1 = (self.pts[i][j] - self.pts[i - 1][j]) / (self.t[i] - self.t[i - 1])
                s2 = (self.pts[i + 1][j] - self.pts[i][j]) / (self.t[i + 1] - self.t[i])
                self.v[i][j] = 2 * s1 * s2 / (s1 + s2) if s1 * s2 > 0 else 0.0
        self.c = [[_quintic(self.pts[i][j], self.v[i][j], self.pts[i + 1][j], self.v[i + 1][j], self.t[i + 1] - self.t[i])
                   for j in range(5)] for i in range(n - 1)]

    @property
    def T(self):
        return self.t[-1]

    def eval(self, t):
        t = min(max(t, 0.0), self.t[-1])
        i = 0
        while i < len(self.c) - 1 and t > self.t[i + 1]:
            i += 1
        x = t - self.t[i]
        q, v, a = [], [], []
        for c in self.c[i]:
            q.append(c[0] + x * (c[1] + x * (c[2] + x * (c[3] + x * (c[4] + x * c[5])))))
            v.append(c[1] + x * (2 * c[2] + x * (3 * c[3] + x * (4 * c[4] + x * 5 * c[5]))))
            a.append(2 * c[2] + x * (6 * c[3] + x * (12 * c[4] + x * 20 * c[5])))
        return q, v, a

    def points(self):
        """웨이포인트 (times, velocities, accelerations) — JointTrajectoryPoint 에 넣을 값."""
        return self.t[1:], [list(v) for v in self.v[1:]], [[0.0] * 5 for _ in self.v[1:]]

    def peaks(self, dt=SMOOTH_DT):
        """관절별 최대 |속도|, |가속| 과 그 시각."""
        vm, am, tv, ta = [0.0] * 5, [0.0] * 5, [0.0] * 5, [0.0] * 5
        n = max(1, int(math.ceil(self.T / dt)))
        for k in range(n + 1):
            t = self.T * k / n
            _, v, a = self.eval(t)
            for j in range(5):
                if abs(v[j]) > vm[j]:
                    vm[j], tv[j] = abs(v[j]), t
                if abs(a[j]) > am[j]:
                    am[j], ta[j] = abs(a[j]), t
        return vm, am, tv, ta


def blend_corners(q0, qs, blend):
    """꺾인 곳 둥글게: 점 i (blend[i] = a > 0) 를 q_i + a (q_{i-1} - q_i) + a (q_{i+1} - q_i) 로 옮긴다 (관절마다).
    '회전만 → 모양만' 처럼 관절이 차례로 움직이는 꺾인 곳에서는 앞 관절이 (1-a) 만 간 채로 다음 관절이 a 만큼 먼저 출발한 점이 되어,
    Smooth 가 그 점에서 속도를 0 으로 두지 않는다 (앞뒤 기울기 부호가 같아짐) → 멈추지 않고 이어 간다. 순서 규칙 (13번 먼저 등) 은 '먼저 출발' 로 남는다.
    한 방향으로 계속 가는 관절은 그대로 (두 항이 서로 지움). 갔다가 되돌아오는 관절 (앞뒤 부호가 반대) 은 옮기지 않는다
    (꼭짓점이 사람이 정한 높이·여유일 수 있으므로). 마지막 점 (정지 목표) 은 옮기지 않는다."""
    pts = [list(q0)] + [list(q) for q in qs]
    out = [list(q) for q in qs]
    for i in range(1, len(pts) - 1):
        a = blend[i - 1]
        if a <= 0:
            continue
        for j in range(len(pts[i])):
            d1, d2 = pts[i][j] - pts[i - 1][j], pts[i + 1][j] - pts[i][j]
            if d1 * d2 < -1e-9:
                continue
            out[i - 1][j] = pts[i][j] - a * d1 + a * d2
    return out


def smooth_limits_bad(sm, c, labels=None):
    vmax, amax = [float(v) for v in c['traj_vmax']], [float(v) for v in c['traj_amax']]
    vm, am, tv, ta = sm.peaks()

    def where(t):
        if not labels:
            return '%.2f s' % t
        k = next((i for i, x in enumerate(sm.t[1:]) if t <= x + 1e-9), len(labels) - 1)
        return '%s 쪽 %.2f s' % (labels[k], t)
    for j in range(5):
        if vm[j] > vmax[j] + 1e-6:
            return '%s 속도 %.2f rad/s > 한계 %.2f (보간된 실제 궤적 %s, t 를 늘리거나 speed_scale 을 줄이기)' % (ARM[j], vm[j], vmax[j], where(tv[j]))
        if am[j] > amax[j] + 1e-6:
            return '%s 가속 %.2f rad/s² > 한계 %.1f (보간된 실제 궤적 %s, t 를 늘리거나 중간 웨이포인트를 넣기)' % (ARM[j], am[j], amax[j], where(ta[j]))
    return None


def fit_smooth(q0, qs, times, auto, c, labels=None, stretch=1.1, tries=25):
    """매끄러운 궤적을 만들고 속도·가속 한계를 본다. 넘으면 자동 시간 구간(auto[i] True)만 stretch 배씩 늘려 다시
    (사람이 t 를 준 구간은 그대로). 반환 (Smooth, times). 끝까지 넘으면 TrajRefused."""
    seg = [b - a for a, b in zip([0.0] + list(times[:-1]), times)]
    for _ in range(tries):
        tt, acc_t = [], 0.0
        for d in seg:
            acc_t += d
            tt.append(acc_t)
        sm = Smooth(q0, qs, tt)
        bad = smooth_limits_bad(sm, c, labels)
        if not bad:
            return sm, tt
        if not any(auto):
            break
        seg = [d * stretch if a else d for d, a in zip(seg, auto)]
    raise TrajRefused(bad)


def smooth_path_bad(sm, c, label):
    """보간된 실제 궤적 위를 관절 변화 traj_path_step 이하 간격으로 바닥·몸통 검사."""
    step = float(c['traj_path_step'])
    for i in range(len(sm.t) - 1):
        d = max(abs(b - a) for a, b in zip(sm.pts[i], sm.pts[i + 1]))
        n = max(int(c['traj_path_samples']), int(math.ceil(d * 1.3 / step)))   # 5차 다항식은 직선보다 조금 더 돌 수 있어 1.3 배
        for k in range(1, n + 1):
            t = sm.t[i] + (sm.t[i + 1] - sm.t[i]) * k / float(n + 1)
            q, _, _ = sm.eval(t)
            bad = check_limits_from(q, sm.pts[0]) or pose_bad(q, c)
            if bad:
                lab = label[i] if isinstance(label, list) else label
                return '%s 보간 경로 (%.2f s): %s' % (lab, t, bad)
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


def plan(req, q_now, g_now, fold_q, c, gripper_open_max, holding=False):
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
    if req.get('body_margin') is not None:      # 사람이 손으로 잡아 닿지 않는 것을 보여 준 자세 (11/18 리드 옆 잡기): 이 요청만 몸통 여유를 줄인다. 0 (링크 반지름만) 밑으로는 안 됨
        c = dict(c, traj_body_margin=max(0.0, min(float(c['traj_body_margin']), float(req['body_margin']))))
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
    if req.get('arrive') not in (None, 'tol', 'settled'):
        raise TrajRefused('arrive 는 "tol" (기본: 허용 오차 안) 또는 "settled" (멈췄고 오차가 tol × settled_tol_mult 안)')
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
    gripped = bool(holding)  # 쥐고 있을 수 있나 (앞 요청에서 쥔 뒤 아직 안 열었으면 데몬이 holding=True 로 줌, 11/19 검토 #8) → 그 뒤의 열기는 '놓기' 라 움직이며 하지 않는다
    out_wps = []
    for i, w in enumerate(wps):
        label = '웨이포인트 %d%s' % (i + 1, (' (%s)' % w['tag']) if w.get('tag') else '')
        if not isinstance(w, dict):
            raise TrajRefused('%s: 객체가 아님' % label)
        q = w.get('q')
        moved = False   # 이 웨이포인트에서 팔 묶음에 점이 하나 붙었나 (그리퍼를 움직이며 열 수 있는지 판단에 씀)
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
                auto = w.get('t') is None
                same = max(abs(a - b) for a, b in zip(q_prev, q)) < 1e-3
                if same and auto:
                    # 바로 앞과 같은 자세 (preset 의 high_mid = rot, 시작 자세 = 운반 자세 등): 움직일 것이 없는데 점을 넣으면
                    # 매끄러운 궤적이 그 구간 내내 서 있다 (11/19 계산: 0.4~0.75 s 헛멈춤). 점은 빼고 그리퍼·확인·기다리기만 남긴다
                    q = q_prev
                else:
                    bad = check_segment(q_prev, q, T, c, label)
                    if bad:
                        raise TrajRefused(bad)
                    if run is None:
                        run = {'kind': 'arm', 'qs': [], 'times': [], 'labels': [], 'q0': list(q_prev), 'auto': [], 'gs': [], 'blend': []}
                        steps.append(run)
                    run['qs'].append(q)
                    run['times'].append((run['times'][-1] if run['times'] else 0.0) + T)
                    run['labels'].append(label)
                    run['auto'].append(auto)
                    run['gs'].append(None)
                    try:
                        run['blend'].append(min(0.45, max(0.0, float(w.get('blend') or 0.0))))
                    except (TypeError, ValueError):
                        raise TrajRefused('%s: blend 가 숫자가 아님' % label)
                    moved = True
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
            closing = g_cur is not None and g < g_cur - 0.02
            seg_T = (run['times'][-1] - (run['times'][-2] if len(run['times']) > 1 else 0.0)) if moved else 0.0
            # g_move: 팔이 이 점으로 가는 동안 그리퍼를 같이 연다 (11/19 리드 "조금 가다 멈추고": 그리퍼 열기가 별도 단계라 그 앞에서 팔이 섰다).
            # 여는 것만, 그리고 이 요청에서 앞서 쥔 적이 없을 때만 (빈손). 쥐기(닫기)와 놓기(쥔 뒤 열기)는 팔을 세운 채 따로 한다.
            # 그 구간이 그리퍼가 열리는 시간보다 짧으면: 시간을 자동으로 정한 구간은 그리퍼 시간까지 늘리고 (서는 것보다 천천히 가는 게 낫다),
            # 사람이 t 를 준 구간이면 따로 한다.
            Tg = max(T, 0.3)
            if moved and seg_T < Tg and run['auto'][-1]:
                run['times'][-1] += Tg - seg_T
                seg_T = Tg
            if w.get('g_move') and moved and g_cur is not None and not closing and not gripped and seg_T >= Tg - 1e-9:
                run['gs'][-1] = g
                g_cur = g
            else:
                steps.append({'kind': 'grip', 'g': g, 'T': round(max(T, 0.3), 2), 'closing': closing, 'label': label})
                gripped = gripped or closing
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
        out_wps.append(w)
    if not any(s['kind'] == 'arm' for s in steps) and q_now is not None and not any(s['kind'] == 'grip' for s in steps):
        raise TrajRefused('할 동작이 없음')
    # 끝 접기 구간: 마지막 자세 → fold_q
    fq = [float(v) for v in fold_q]
    fold = None
    if q_prev is not None:
        if max(abs(a - b) for a, b in zip(q_prev, fq)) > 1e-3:
            fqs, fts, prev = fold_points(q_prev, fq), [], q_prev     # 올리고 → 돌기 (11/20 사고)
            for q in fqs:
                Tq = seg_time_auto(prev, q, c, float(c['traj_fold_speed']))
                bad = check_segment(prev, q, Tq, c, '끝 접기 (마지막 → 접은 자세)', jump=False)
                if bad:
                    raise TrajRefused(bad + ' — 접은 자세로 가는 웨이포인트를 끝에 직접 넣기')
                fts.append(Tq)
                prev = q
            fold = {'q': fq, 'qs': fqs, 'Ts': fts, 'T': sum(fts)}
    # 매끄러운 궤적 (팔 묶음마다 정지 → 정지): 속도·가속 한계 (자동 시간 구간은 늘려서 맞춤), 보간 경로 바닥·몸통 검사
    for st in steps:
        if st['kind'] != 'arm':
            continue
        sm, bad = None, None
        if any(st['blend']):
            # 모서리 둥글게 (blend 를 준 점만): 꺾인 곳의 점을 앞뒤 점 쪽으로 당겨, 다음 관절이 앞 관절이 끝나기 전에 출발하게 한다.
            # 둥글어진 실제 경로를 그대로 검사하고, 걸리면 둥글게 하지 않은 원래 점들로 되돌린다
            qs_b = blend_corners(st['q0'], st['qs'], st['blend'])
            try:
                sm_b, tt_b = fit_smooth(st['q0'], qs_b, st['times'], st['auto'], c, st['labels'])
                why = smooth_path_bad(sm_b, c, st['labels'])   # 관절 한계·바닥·몸통
            except TrajRefused as e:
                why = str(e)
            if why:
                st['blend_off'] = why
            else:
                sm, st['times'], st['qs'] = sm_b, tt_b, qs_b
        if sm is None:
            sm, st['times'] = fit_smooth(st['q0'], st['qs'], st['times'], st['auto'], c, st['labels'])
            bad = smooth_path_bad(sm, c, st['labels'])
        if bad:
            raise TrajRefused(bad)
        st['smooth'] = sm
        _, st['vels'], st['accs'] = sm.points()
    if fold:
        try:
            acc, cum = 0.0, []
            for x in fold['Ts']:
                acc += x
                cum.append(acc)
            sm, tt = fit_smooth(q_prev, fold['qs'], cum, [True] * len(cum), c, ['끝 접기'] * len(cum))
        except TrajRefused as e:
            raise TrajRefused('끝 접기 (마지막 → 접은 자세): %s' % e)
        bad = smooth_path_bad(sm, c, '끝 접기 (마지막 → 접은 자세)')
        if bad:
            raise TrajRefused(bad + ' — 접은 자세로 가는 웨이포인트를 끝에 직접 넣기')
        fold.update(T=tt[-1], Ts=[b - a for a, b in zip([0.0] + tt[:-1], tt)], smooth=sm, vels=sm.points()[1], accs=sm.points()[2])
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


def fold_points(q_from, fold_q, max_step=1.0, turn_eps=0.1, safe_z=0.32):
    """접은 자세로 돌아가는 점들 (11/20 실물 사고: 낮은 보기 자세에서 접은 자세로 한 번에 가며 joint1 이 팔을 들기 전에 돌아,
    손목 카메라 머리가 컵 높이에서 옆으로 쓸며 컵·수저통을 넘어뜨림). joint1 이 turn_eps 넘게 바뀌면 리드 방식으로:
    ① 지금 joint1·joint5 그대로 접은 모양으로 올리기 → ② 그 높이에서 돌기(접은 자세). 각 이동은 관절 max_step rad 이하로 나눈다."""
    fq = [float(v) for v in fold_q]
    q = [float(v) for v in q_from]
    via = [q[0]] + fq[1:4] + [q[4]]
    turn = abs(q[0] - fq[0]) > turn_eps
    lift = []
    if turn:
        # ⓪ 손끝이 safe_z (바닥에서 m, 식기함 판 0.16 + 컵 0.09 + 여유) 보다 낮으면 먼저 그 자리에서 수직으로 들어 올린다 (숙임·손목 굴림 그대로).
        #    11/20 리드: "충분히 들지 않고 바로 돌려" 카메라 머리가 옆 컵·수저통을 쓸었다
        om = _omx()
        x, y, z = om.fk(q)
        if z + 0.145 < safe_z:
            try:
                lift = [list(om.ik_q5(x, y, safe_z - 0.145, q[4], q[1] + q[2] + q[3]))]
            except ValueError:
                lift = []
    targets = lift + ([via] if turn and max(abs(a - b) for a, b in zip(q, via)) > 1e-3 else []) + [fq]
    out, prev = [], q
    for t in targets:
        n = int(max(abs(a - b) for a, b in zip(prev, t)) / max_step) + 1
        for k in range(1, n + 1):
            out.append([a + (b - a) * k / n for a, b in zip(prev, t)])
        prev = t
    return out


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
        for q in fold_points(prev, fq):                  # 올리고 → 돌기 (낮은 곳에서 돌지 않음)
            T = seg_time_auto(prev, q, c, float(c['traj_fold_speed']))
            bad = check_segment(prev, q, T, c, '시작 자세 → 접은 자세', jump=False)
            if bad:
                warn = '접은 자세까지 못 감 (%s) → 시작 자세에서 멈춤' % bad
                break
            qs.append(q)
            ts.append(T)
            prev = q
    return qs, ts, warn


def smooth_for(q0, qs, ts, c):
    """데몬이 스스로 만드는 길(거꾸로 접기 등, 구간 시간 ts)을 매끄러운 궤적으로: (누적 times, vels, accs, Smooth).
    한계를 넘으면 시간을 늘린다 (모두 자동 시간). 끝까지 안 되면 TrajRefused."""
    tt, acc_t = [], 0.0
    for d in ts:
        acc_t += d
        tt.append(acc_t)
    sm, tt = fit_smooth(q0, qs, tt, [True] * len(qs), c)
    _, v, a = sm.points()
    return tt, v, a, sm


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
