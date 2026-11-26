#!/usr/bin/env python3
"""ts_dock_detector: Nav2 도킹의 '자리 찾기' (external detection) 를 라이다로 (11/25 리드).

Nav2 도킹 서버 (SimpleNonChargingDock, use_external_detection_pose) 는 대기 자리에서 detected_dock_pose 를 받아 (odom 틀, 카메라 마커처럼 상대 측정)
그것을 주차 자리로 쓴다. 이 노드가 그 값을 낸다:

  /ts/dock/expected (도킹을 보내는 쪽) ->  이번 주차 자리 (예상값)
  /scan (원래 라이다, 몸 사각형 안만 뺌) ->  예상 옆면 줄 (주차 자리 왼쪽 gap + 반폭) 에서 band_m 안 점으로 직선 맞춤
  /detected_dock_pose (odom)           <-  맞춘 직선에서 gap + 반폭 떨어진 자리, 방향은 직선과 나란히

옆 간격·방향을 고친다 (앞뒤는 예상값). 옆면이 아직 잘 안 보이면 예상값, 한 번 잰 뒤엔 잰 값 유지. 가구는 LIMO 왼편 (식기함·식탁 모두). 위치 추정이 몇 cm 어긋나도
실제 옆면을 따라 붙는다 (11/24 Webots: 출발 자리에서 먼 식탁에서 2.6 cm 밀려 정지 구역에 걸림).
가구 종류·크기 판정은 하지 않는다: 어느 옆면에 붙을지는 도킹 목표를 정한 쪽이 이미 정했다.

/ts/phase (std_msgs/String, BT 가 냄, transient_local) 가 "arm" 인 동안은 라이다 계산을 하지 않는다 (11/26 리드: 팔이 일할 때 Jetson CPU 를
팔 쪽에 양보). 구독은 그대로 두고 받은 장을 바로 버린다. "drive"·"idle" 이 오면 다음 장부터 바로 다시 계산한다.

스레드·발행 시각 (11/26 실물: 'Lost detection or did not detect: timeout exceeded' 로 도킹 실패):
  도킹 서버는 '지금 - detected_dock_pose 의 시각 > external_detection_timeout (1.0 s)' 이면 끊는다. 시각은 스캔 시각이다.
  예전엔 TF 듣기 (/tf 구독) 가 이 노드의 한 스레드 실행기를 같이 썼다. on_scan 의 lookup_transform(스캔 시각, timeout=0.1) 은
  tf2_ros 파이썬에서 sleep(0.02) 를 도는 막힌 기다림이라, 기다리는 동안 /tf 콜백이 못 돌아 그 시각 TF 는 절대 안 들어왔다 ->
  스캔마다 0.1 s 를 통째로 버리고 '최신' TF 로 물러남. 그동안 /tf (ekf·map->odom·팔 관절) 와 스캔이 큐 (스캔 5 장) 에 쌓여 옛 장부터
  풀었다 (ts_localizer 39999a2·ts_nav_bridge 02a6463 과 같은 꼴). 데스크탑 시험에서도 발행 시각 나이가 0.4~0.6 s 였고, 코어가
  몇 배 느리고 load 17 인 Jetson 에선 1 s 를 넘는다.
  -> TF 듣기는 자기 노드·스레드 (TransformListener spin_thread) 에서 돌고, 스캔은 가장 새 장 1 장만 받는다. 같은 시험에서 0.05 s.
  스캔 계산 자체는 0.1 ms 대 (점 수백 개 numpy) 라 원인이 아니다. '고친 주차 자리' 로그는 일부러 1 초에 한 번만 찍으니
  (발행은 매 장) 로그 간격을 발행 빈도로 읽으면 안 된다. 로그 끝의 '발행 Hz' 가 실제 빈도다.

옆 거리 (11/26 실물: 옆면 점이 0 이 되자 바깥선만 남아 옆 +3.7 -> +13.5 cm 로 튀고 도킹 실패):
  옆면 (옆면 띠 점의 직선, 믿을 만함) 과 바깥선 (가구 점 하위 5 %, 앞면 모서리 덕에 멀리서도 보이나 몇 cm 치우침) 을 LateralFilter 로
  합친다 (1차 칼만, 바꿔 끼우지 않음). 옆 거리는 odom 틀의 예상 옆면 줄에서 잰 값이라 LIMO 가 움직여도 그대로 유효하다.
  옆면을 최근 hold_s 안에 봤으면 그 값을 붙들고, max_jump 넘게 다른 측정은 버린다. 그 뒤로도 옆면이 없으면 바깥선 쪽으로 천천히
  (slew) 만 옮긴다. 옆면이 처음 (또는 오래 만에) 보이면 바로 옆면 값으로 간다.

맞추기 (11/26 밤, 리드 '좀 더 직진해서 도킹을 시작했어야 했다'): 도킹 목표가 오면 자리를 도킹 서버에 내기 전에 제자리 회전 -> 주차 자리 0.6 m 앞까지
  곧게 -> 잰 옆면과 꼭 나란히 (Aligner, /ts/nav2/cmd_vel). 그동안 도킹 서버는 첫 자리 찾기 (initial_perception_timeout 30 s) 에서 기다리고,
  그 뒤 0.6 m 를 곧게 들어간다. 실물 LIMO 는 낮은 속도의 호를 못 따라가 (bag: 명령 곡률의 1/8) 도킹 제어만으로는 옆을 일찍 못 지웠다.
쉬는 동안 (11/26 밤, load 15 에서 CPU 26 %): /ts/dock/expected 를 받고 15 s 안이거나 도킹 목표가 돌 때만 /scan·/tf 를 구독한다.

  python3 ts_dock_detector.py --ros-args -p use_sim_time:=true
  python3 ../scripts/test_dock_detector.py          # 오프라인 시험 (옆면 사라짐·발행 빈도)
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (buf.transform 에 PoseStamped 등록)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fit_line(X, min_pts):
    """옆면 띠 점으로 직선 맞춤. 띠에 끝 모서리 근처 직각 앞면 점도 들어오므로 맞춘 직선에서 2 cm, 1 cm 안 점으로 두 번 더 맞춤
    (안 거르면 늘 -2~-3° 기욺). 돌려줌: 중심 c, 방향 d (단위), 마지막에 쓴 점 수."""
    c = d = None
    for keep in (None, 0.02, 0.01):
        if keep is not None:
            X2 = X[np.abs((X - c) @ np.array([-d[1], d[0]])) < keep]
            if len(X2) < min_pts:
                break
            X = X2
        c = X.mean(axis=0)
        _, _, vt = np.linalg.svd(X - c, full_matrices=False)
        d = vt[0]
    return c, d, len(X)


def find_side(along, lat, min_pts=12, max_dyaw=math.radians(12.0), step=math.radians(1.0), bin_m=0.01, min_len=0.15):
    """예상과 상관없이 점에서 옆면 줄을 찾는다 (11/26 밤: 등록 가구·위치 추정이 10 cm 넘게 틀리면 예상 줄 ±6 cm 띠에 옆면이 안 들어옴).

    방향을 ±max_dyaw 안에서 1° 씩 돌려 보며, 그 방향과 나란한 줄 (1 cm 칸, 3 칸 묶음) 중 '가장 바깥 (로봇 쪽) 에 있으면서
    점 min_pts 개·앞뒤 길이 min_len 이상' 인 줄을 고르고, 방향마다 그 줄의 점 수가 가장 많은 (= 가장 곧은) 방향을 쓴다.
    끝 면 (앞면) 은 옆면과 직각이라 어느 줄에도 몰리지 않고, 의자 다리 같은 작은 것은 길이에서 빠진다.
    돌려줌: (뽑은 점 표시 배열, 방향 dy) 또는 (None, None)."""
    if len(lat) < min_pts:
        return None, None
    best = (0, None, None)
    for dy in np.arange(-max_dyaw, max_dyaw + 1e-9, step):
        q = lat * math.cos(dy) - along * math.sin(dy)       # 방향 dy 줄에 수직인 거리
        k = np.floor((q - q.min()) / bin_m).astype(int)
        cnt = np.bincount(k)
        c3 = cnt + np.r_[cnt[1:], 0] + np.r_[0, cnt[:-1]]
        for b in np.nonzero(c3 >= min_pts)[0]:            # 바깥부터
            m = (k >= b - 1) & (k <= b + 1)
            if along[m].max() - along[m].min() >= min_len:
                if m.sum() > best[0]:
                    best = (int(m.sum()), m, float(dy))
                break
    return best[1], best[2]


def measure(wx, wy, expect, gap_m=0.03, half_w=0.11, band_m=0.06, along_m=0.8, min_pts=12, max_dyaw=math.radians(15.0),
            search_lat=(-0.25, 0.35), side_min_pts=15, side_min_len=0.25):
    """한 장의 가구 점 (odom 틀 wx, wy) 에서 옆 거리 측정 두 개와 옆면 방향을 잰다 (ROS 없음, 시험에서 바로 부름).

    expect = 이번 주차 자리 (x, y, yaw) (odom). 옆 거리 = 예상 옆면 줄 (주차 자리 왼쪽 gap + 반폭) 에서 가구 쪽 + 로 잰 값, 주차 자리 옆 (앞뒤 0) 에서.
    찾는 범위: 예상 옆면 줄에서 로봇 쪽 25 cm ~ 가구 쪽 35 cm, 앞뒤 -1.0 ~ +along_m (11/26 밤: 예전엔 로봇 쪽 band_m 6 cm 에서 잘려,
    실제 옆면이 그보다 로봇 쪽이면 바깥선이 -6 cm 근처로 묶이고, 옆면 띠 ±6 cm 는 등록 오차 10 cm 에서 늘 0 점이었다).
      z_side: 옆면. find_side 로 점에서 찾은 줄을 다시 맞춘 직선이 주차 자리 옆 (앞뒤 0) 을 지나는 옆 거리. 예상 줄과 상관없음.
      z_out : 바깥선. 찾는 범위 가구 점의 하위 5 % (옆면을 못 찾을 때만 쓰는 거친 값, 끝 면 모서리라 몇 cm 치우침).
      dyaw  : 옆면 방향 - 예상 방향 (옆면을 찾았고 max_dyaw 안일 때).
    """
    ex, ey, eh = expect
    ux, uy = math.cos(eh), math.sin(eh)
    nx, ny = -uy, ux                                    # 왼쪽 = 가구 쪽
    off = gap_m + half_w
    sx, sy = ex + nx * off, ey + ny * off
    along = (wx - sx) * ux + (wy - sy) * uy
    lat = (wx - sx) * nx + (wy - sy) * ny
    win = (lat > search_lat[0]) & (lat < search_lat[1]) & (along > -1.0) & (along < along_m)
    r = {'n_out': int(win.sum()), 'n_side': 0, 'z_out': None, 'z_side': None, 'dyaw': None}
    if r['n_out'] < min_pts:
        return r
    r['z_out'] = float(np.percentile(lat[win], 5))
    m, _ = find_side(along[win], lat[win], max(min_pts, side_min_pts), min_len=side_min_len)   # 빛과 거의 나란한 (대기 자리) 옆면 몇 점으로는 방향이 흔들림
    if m is None:
        return r
    X = np.stack([wx[win][m], wy[win][m]], axis=1)
    c, d, n = fit_line(X, min_pts)
    du, dn = d[0] * ux + d[1] * uy, d[0] * nx + d[1] * ny
    if du < 0:
        du, dn = -du, -dn
    dy = math.atan2(dn, du)
    if abs(dy) > max_dyaw:
        return r
    cu, cn = (c[0] - sx) * ux + (c[1] - sy) * uy, (c[0] - sx) * nx + (c[1] - sy) * ny
    r['n_side'], r['dyaw'] = int(n), dy
    r['z_side'] = float(cn - cu * dn / du)              # 맞춘 직선이 앞뒤 0 (주차 자리 옆) 을 지나는 옆 거리
    return r


def points_in_footprint(wx, wy, x, y, h, hx=0.161, hy=0.110):
    """(x, y, h) 에 LIMO 몸 (322 x 220 mm) 을 놓았을 때 그 안에 든 라이다 점 수 (주차 자리가 실제 가구 안인지)."""
    c, s = math.cos(h), math.sin(h)
    lx = c * (wx - x) + s * (wy - y)
    ly = -s * (wx - x) + c * (wy - y)
    return int(((np.abs(lx) < hx) & (np.abs(ly) < hy)).sum())


class LateralFilter:
    """옆 거리 (odom 틀 예상 옆면 줄 기준, 가구 쪽 +) 를 옆면·바깥선 측정으로 합치는 1차 칼만 (11/26).

    가구는 odom 에서 안 움직이므로 상태는 상수 + 작은 흔들림 (q, odom 미끄러짐). 옆면 측정은 믿을 만함 (side_sigma),
    바깥선은 몇 cm 치우침 (out_sigma). 바꿔 끼우지 않고 둘 다 넣되:
      - 옆면이 처음 (또는 hold_s 넘게 안 보이다) 보이면 바로 옆면 값으로 (바깥선 치우침을 끌고 가지 않음)
      - 옆면을 hold_s 안에 봤으면 지금 값에서 max_jump 넘게 다른 측정은 버림 (옆면 측정도 reacq_n 장 잇달아 다르면 그때 옆면으로 다시 잡음)
      - 옆면이 hold_s 넘게 없으면 바깥선을 넣되 한 번에 slew_mps * dt 까지만 옮김
    """

    def __init__(self, side_sigma=0.01, out_sigma=0.03, q=0.01, hold_s=3.0, max_jump=0.04, slew_mps=0.02, reacq_n=5):
        self.Rs, self.Ro, self.q = side_sigma ** 2, out_sigma ** 2, q
        self.hold_s, self.max_jump, self.slew, self.reacq_n = hold_s, max_jump, slew_mps, reacq_n
        self.reset()

    def reset(self):
        self.x = self.P = self.t = self.t_side = None
        self.rej = 0
        self.mode = '없음'

    def _kf(self, z, R):
        k = self.P / (self.P + R)
        self.x += k * (z - self.x)
        self.P *= (1.0 - k)

    def side_recent(self, t):
        return self.t_side is not None and t - self.t_side <= self.hold_s

    def update(self, t, z_side, z_out):
        dt = 0.0 if self.t is None else max(0.0, t - self.t)
        self.t = t
        if self.x is not None:
            self.P += self.q ** 2 * dt
        if z_side is not None:
            if self.x is None or not self.side_recent(t):
                self.x, self.P, self.t_side, self.rej = z_side, self.Rs, t, 0
            elif abs(z_side - self.x) > self.max_jump:
                self.rej += 1
                if self.rej >= self.reacq_n:          # 옆면이 잇달아 다른 곳을 가리킴 = 정말 바뀐 것
                    self.x, self.P, self.t_side, self.rej = z_side, self.Rs, t, 0
            else:
                self._kf(z_side, self.Rs)
                self.t_side, self.rej = t, 0
        if z_out is not None:
            if self.x is None:
                self.x, self.P = z_out, self.Ro
            elif self.side_recent(t):
                if abs(z_out - self.x) <= self.max_jump:
                    self._kf(z_out, self.Ro)
            elif self.t_side is None:                  # 옆면을 아직 못 봄: 바깥선만 (예전과 같음)
                self._kf(z_out, self.Ro)
            else:                                      # 옆면을 잃은 지 hold_s 넘음: 바깥선 쪽으로 천천히
                x0 = self.x
                self._kf(z_out, self.Ro)
                lim = self.slew * max(dt, 0.05)
                self.x = x0 + max(-lim, min(lim, self.x - x0))
        if self.x is None:
            self.mode = '없음'
        elif self.t_side == t:
            self.mode = '옆면'
        elif self.side_recent(t):
            self.mode = '옆면 붙듦'
        elif self.t_side is None:
            self.mode = '바깥선'
        else:
            self.mode = '바깥선 천천히'
        return self.x


def follow_along(dx, dy, h, rx, ry, max_m):
    """주차 자리 (dx, dy, 방향 h) 를 로봇 (rx, ry) 이 앞뒤로 지나쳤으면 그만큼 (max_m 까지) 앞으로 옮긴다 (11/26 저녁).

    Nav2 SimpleNonChargingDock 의 isDocked 는 '로봇 중심이 주차 자리에서 docking_threshold (3 cm) 원 안' 을 10 Hz 로 한 번씩만 본다.
    부하로 도킹 서버 루프·TF 가 0.5~1.5 s 멈추면 그사이 로봇이 원을 건너뛰고, 도킹 서버는 25 cm 앞 (backward_projection) 을 향해
    계속 가다 그 자리에서 서서 'Timed out approaching dock' 로 끝난다. 앞뒤로 지나친 만큼 자리를 따라 옮기면 '원 안' 이
    '줄을 지났고 옆이 3 cm 안' 이 되어 건너뛸 수 없다. max_m 를 넘게 지나치면 예전처럼 둔다 (가구 끝으로 계속 가지 않게).
    돌려줌: (x, y, 옮긴 거리)."""
    ux, uy = math.cos(h), math.sin(h)
    passed = (rx - dx) * ux + (ry - dy) * uy
    if passed <= 0.0:
        return dx, dy, 0.0
    k = min(passed, max_m)
    return dx + ux * k, dy + uy * k, k


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def spin_w(e, w_min=0.25, w_max=0.6, k=1.5):
    """제자리 회전 각속도 (LIMO 는 제자리 회전은 명령대로 돌지만 0.2 rad/s 밑은 잘 안 돎)."""
    return math.copysign(min(w_max, max(w_min, k * abs(e))), e)


def align_cmd(phase, robot, dock, pre_m=0.60, yaw_tol=math.radians(1.0), v=0.10):
    """도킹 전 맞추기 (11/26 밤 리드: '좀 더 직진해서 도킹을 시작했어야 했다'). 한 번 부를 때마다 (다음 단계, v, w).

    주차 자리 dock (x, y, h) 뒤 pre_m 의 '곧은 들어감 시작점' S 를 두고
      turn1: 제자리에서 S 쪽으로 돈다 -> drive: S 까지 곧게 (옆 어긋남은 여기서 다 지움) -> turn2: 제자리에서 잰 옆면과 꼭 나란히 -> done
    그 뒤 도킹 서버가 S 에서 주차 자리까지 pre_m 를 곧게 들어간다. 이미 S 를 지났으면 'skip' (안 맞춤).
    까닭 (실물 bag 20:32): LIMO 는 낮은 속도의 호 (v 0.05, w 0.27) 를 못 따라가 (실제 v 0.085, w 0.07 = 곡률 1/8)
    도킹 제어가 옆을 일찍 못 지우고 판 바로 앞에서 크게 꺾었다. 제자리 회전 (w 0.44 그대로) 과 곧은 주행은 잘 따라간다."""
    rx, ry, rh = robot
    dx, dy, dh = dock
    ux, uy = math.cos(dh), math.sin(dh)
    sx, sy = dx - pre_m * ux, dy - pre_m * uy
    a = (rx - sx) * ux + (ry - sy) * uy                    # S 기준 앞뒤 (+ = S 를 지남)
    lat = -(rx - sx) * uy + (ry - sy) * ux
    if phase == 'start':
        if a > -0.05:                                      # 이미 S 를 지남 (예: 식탁 자리 2 = 자리 1 에서 줄 따라 앞으로): 판 옆이라 돌지 않음
            return 'skip', 0.0, 0.0
        phase = 'turn1'          # 옆이 맞아 보여도 S 까지 가서 가까이서 다시 잼 (멀리서 잰 옆은 몇 cm 치우침, Aligner)
    if phase == 'turn1':
        e = wrap(math.atan2(sy - ry, sx - rx) - rh)
        if abs(e) > 1.5 * yaw_tol:
            return phase, 0.0, spin_w(e)
        phase = 'drive'
    if phase == 'drive':
        ahead = (sx - rx) * math.cos(rh) + (sy - ry) * math.sin(rh)
        if ahead > 0.01:
            e = wrap(math.atan2(sy - ry, sx - rx) - rh) if math.hypot(sx - rx, sy - ry) > 0.05 else 0.0
            return phase, v, max(-0.3, min(0.3, 2.0 * e))
        phase = 'turn2'
    if phase == 'turn2':
        e = wrap(dh - rh)
        if abs(e) > yaw_tol:
            return phase, 0.0, spin_w(e)
        phase = 'done'
    return 'done', 0.0, 0.0


class Aligner:
    """align_cmd 를 한 번 더: 나란히 선 뒤 (가까이서 잰) 옆 어긋남이 recheck_m 넘으면 곧은 들어감 시작점을 retry_m 앞으로 당겨 한 번 더 맞춤.
    까닭 (실물 bag 20:32): 대기 자리 (빛이 옆면과 거의 나란) 에서 잰 옆이 +17 cm, 0.6 m 앞에서 +12 cm 로 5 cm 달랐다
    (네 바퀴 미끄럼으로 odom 이 옆으로 밀림). 멀리서 잰 값으로만 맞추면 5 cm 가 남아, 곧게 들어갈 때 다시 크게 꺾어야 한다.
    두 번째 시작점 (주차 자리 0.5 m 앞) 은 옆이 맞으면 판 끝 모서리에서 hypot(0.2, 0.14) = 0.244 m (제자리 회전 몸 반지름 0.195 + 5 cm). 옆이 판 쪽으로 남았으면 node 의 회전 충돌 검사 (0.215 m) 가 막는다."""

    def __init__(self, pre_m=0.60, retry_m=0.10, recheck_m=0.01):
        self.pre_m, self.retry_m, self.recheck_m = pre_m, retry_m, recheck_m
        self.phase, self.leg = 'start', 0

    def step(self, robot, dock):
        ph, v, w = align_cmd(self.phase, robot, dock, self.pre_m - self.leg * self.retry_m)
        if ph == 'done' and self.leg == 0:
            rx, ry, _ = robot
            dx, dy, dh = dock
            lat = -(rx - dx) * math.sin(dh) + (ry - dy) * math.cos(dh)
            if abs(lat) > self.recheck_m:
                self.leg = 1
                ph, v, w = align_cmd('start', robot, dock, self.pre_m - self.retry_m)
        self.phase = ph
        return ph, v, w


class LazyTF:
    """도킹하는 동안만 /tf 를 푸는 TF 듣기 (11/26 밤: load 15 인 Jetson 에서 쉬는 동안에도 CPU 26 %).

    tf2_ros.TransformListener 는 /tf (ekf 30 Hz·map->odom 20 Hz·팔 관절 등) 를 늘 파이썬으로 풀어 버퍼에 넣는다. 여기선 active() 가 참일 때만
    /tf 를 구독하고 (0.2 s 마다 보고 만들고 없앰, 이 스레드 안에서), 쉬는 동안엔 구독 자체가 없다. /tf_static 은 드물어 늘 넣는다.
    자기 노드·스레드에서 돈다 (on_scan 의 TF 기다림과 따로)."""

    def __init__(self, buf, active):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.serialization import deserialize_message
        from tf2_msgs.msg import TFMessage
        import threading
        self.buf, self.active = buf, active
        self.node = rclpy.create_node('ts_dock_detector_tf', start_parameter_services=False, enable_rosout=False)
        dyn = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
        stat = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def on_tf(data):
            for t in deserialize_message(data, TFMessage).transforms:
                self.buf.set_transform(t, 'ts_dock_detector')

        self.sub = None

        def manage():
            on = self.active()
            if on and self.sub is None:
                self.sub = self.node.create_subscription(TFMessage, '/tf', on_tf, dyn, raw=True)
            elif not on and self.sub is not None:
                self.node.destroy_subscription(self.sub)
                self.sub = None

        def on_static(m):
            for t in m.transforms:
                self.buf.set_transform_static(t, 'ts_dock_detector')
        self.node.create_subscription(TFMessage, '/tf_static', on_static, stat)
        self.node.create_timer(0.2, manage)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)

        def run():
            try:
                self.ex.spin()
            except Exception:
                pass
        threading.Thread(target=run, daemon=True).start()


class DockDetector(Node):
    def __init__(self):
        super().__init__('ts_dock_detector')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.stage_m = P('stage_m', 1.0)          # nav2_params docking_server nonchg.staging_x_offset 의 크기 (launch 가 거기서 읽어 넣음)
        self.gap_m = P('gap_m', 0.03)             # 가구 옆면 ~ LIMO 옆면
        self.half_w = P('half_w_m', 0.11)         # LIMO 반폭
        self.band_m = P('band_m', 0.06)           # 예상 옆면 줄에서 이 안의 점만 (위치 추정 오차보다 크게)
        self.along_m = P('along_m', 0.8)          # 주차 자리 앞뒤 이 안의 점만
        self.max_dyaw = math.radians(P('max_dyaw_deg', 15.0))
        self.min_pts = P('min_points', 12)
        self.active_s = P('active_s', 120.0)      # 대기 자리를 받은 뒤 이만큼만 냄
        self.follow_m = P('along_follow_m', 0.15)  # 로봇이 주차 자리를 앞뒤로 지나치면 이만큼까지 자리를 따라 옮김 (follow_along). 11/26 밤 0.10 -> 0.15: 실물 LIMO 는 0.05 명령에도 0.085 m/s 로 가서 TF 1.5 s 멈춤에 13 cm 지나침
        self.followed = 0.0
        # 11/26 밤: 옆면 확인 없이 바깥선만으로 크게 고친 채 가구 옆까지 들어가지 않음 (등록이 틀리면 바깥선이 몇 cm 치우침)
        self.confirm_m = P('confirm_m', 0.60)     # 로봇이 주차 자리 이만큼 앞 (가구 끝 모서리 전) 에 올 때까지 옆면을 confirm_n 번 봐야 함
        self.confirm_n = P('confirm_n', 3)
        self.trust_out_m = P('trust_outer_m', 0.04)   # 옆면을 못 봤어도 바깥선 고침이 이 안이면 계속 (등록이 맞는 경우)
        self.fp_reject_n = P('footprint_points', 5)   # 주차 자리에 놓은 몸 안에 라이다 점이 이만큼 넘으면 그 자리는 가구 안 -> 안 냄
        self.n_side_seen = 0
        self.n_fp_bad = 0
        self.n_zone = 0
        self.abort = None                         # 이번 자리 도킹을 멈춘 까닭 (새 /ts/dock/expected 가 오면 지움)
        # 11/26 밤: 도킹 서버에 자리를 내기 전에 제자리 회전 -> 곧게 -> 잰 옆면과 나란히 (align_cmd). 그동안 도킹 서버는 첫 자리 찾기에서 기다림
        self.align_on = P('align_before_dock', True)
        self.pre_m = P('straight_m', 0.60)        # 곧게 들어가는 길이 (판 끝 모서리에서 제자리 회전 몸 반지름 0.195 + 5 cm 떨어지게: 판 반길이 0.33 + 0.20 이상)
        self.align_timeout = P('align_timeout_s', 25.0)   # nav2_params initial_perception_timeout (30 s) 보다 짧게
        self.align = None                         # 맞추기 단계 (None = 안 함, 'done' = 끝)
        self.align_t0 = None
        self.align_ok_n = 0
        self.meas = None                          # 마지막으로 잰 주차 자리 (x, y, h, 시각, 옆면 기반?) - 맞추기 동안엔 내지 않고 여기만
        self.base_pts = None                      # 마지막 장의 라이다 점 (base_link 틀, 몸 안 점 뺌) - 맞추기 충돌 검사
        self.dock_active = False
        self.frame = P('frame', 'odom')            # 11/25: odom 으로 낸다 (위치 추정을 안 거침 = LIMO 와 옆면 사이 거리만). map 으로 내니 위치 추정 흔들림 (±2 cm·±2°) 이 섞임
        self.expect = None                        # (x, y, yaw, 받은 시각)
        self.pending = None                       # 아직 odom 으로 못 옮긴 주차 자리
        self.lat = LateralFilter(hold_s=P('side_hold_s', 3.0), max_jump=P('max_jump_m', 0.04), slew_mps=P('slew_mps', 0.02))
        self.yaws = []                            # 이번 자리에서 잰 옆면 방향 - 예상 방향 (점 30 개 넘을 때만, 최근 10 개)
        self.buf = tf2_ros.Buffer()
        # 11/26: TF 듣기는 자기 노드·스레드에서 (위 머리말 '스레드·빈도'). 이 노드의 실행기에 두면 on_scan 의 TF 기다림 동안 /tf 가 멈춤
        self.work_until = 0.0                     # 이 시각까지는 도킹 목표가 아직 안 와도 계산 (자리를 받은 뒤 pre_dock_s)
        self.pre_dock_s = P('pre_dock_s', 15.0)
        self.dock_was_active = False
        self.tfl = LazyTF(self.buf, self.busy)    # 11/26 밤: 도킹하는 동안만 /tf 를 풂 (쉬는 동안 CPU)
        self.laser_base = None                    # 라이다 -> base_link (고정, 한 번만 찾음)
        self.pub = self.create_publisher(PoseStamped, 'detected_dock_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, '/ts/dock/detector_status', latched)   # 멈춘 까닭 (BT·사람이 봄)
        from action_msgs.srv import CancelGoal
        self.cancel_cli = self.create_client(CancelGoal, 'dock_robot/_action/cancel_goal')
        self.CancelGoal = CancelGoal
        from geometry_msgs.msg import Twist
        from action_msgs.msg import GoalStatusArray
        self.Twist = Twist
        self.cmd_pub = self.create_publisher(Twist, P('cmd_topic', '/ts/nav2/cmd_vel'), 10)   # 도킹 서버 명령과 같은 곳 (ts_nav_bridge 문)
        st_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(GoalStatusArray, 'dock_robot/_action/status', self.on_dock_status, st_qos)
        self.create_timer(0.05, self.align_tick)
        self.create_subscription(PoseStamped, '/ts/dock/expected', self.on_expected, latched)   # 늦게 떠도 마지막 값을 받음   # 도킹을 보내는 쪽 (BT·시험) 이 이번 주차 자리를 알림
        # 원래 라이다 (/scan). 11/25: /ts/nav2/scan 은 쥔 물체를 지우려고 라이다 0.24 m 안을 지워, 가구 옆 3 cm (라이다에서 0.14~0.2 m) 의
        # 옆면 점이 사라짐 -> 짧은 면에서 잰 옆 거리가 +5.8 cm 로 틀어짐. 도킹 땐 팔을 접으므로 몸 사각형 안 점만 뺀다
        # 11/26: 가장 새 장 1 장만 (예전 sensor_data 5 장 큐는 늦을 때 옛 장부터 풀어 시각이 밀림 -> 도킹 서버의 시각 검사에 걸림)
        newest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
        self.scan_qos, self.scan_sub = newest, None     # 11/26 밤: 도킹하는 동안만 /scan 구독 (manage_subs)
        self.create_timer(0.2, self.manage_subs)
        # BT 단계 (11/26): "arm" 이면 on_scan 이 바로 돌아간다. 늦게 떠도 마지막 단계를 받는다 (transient_local)
        self.phase = 'idle'
        self.create_subscription(String, '/ts/phase', self.on_phase, latched)
        self.last_warn = 0.0
        self.last_log = 0.0
        self.n_pub = 0                            # 지난 로그 뒤 발행 수 (실제 빈도 확인용)
        self.n_latest = 0                         # 그중 스캔 시각 TF 가 없어 최신 TF 로 물러난 수
        self.get_logger().info('ts_dock_detector: /ts/dock/expected + /scan -> /detected_dock_pose')

    def on_phase(self, m):
        if m.data != self.phase:
            self.get_logger().info('BT 단계 %s -> %s%s' % (self.phase, m.data, ' (라이다 계산 쉼)' if m.data == 'arm' else ''))
        self.phase = m.data

    def on_expected(self, m):
        """도킹을 보내기 직전에 받는 이번 주차 자리. 11/25: 예전엔 도킹 서버의 /staging_pose 를 썼는데, 언도킹 때도 나오고
        대기 자리 주행 없이 도킹할 때는 안 나와 직전 자리를 이번 자리로 알았다 (Webots ②③④ 면 904)."""
        self.pending = m                          # 변환이 아직 없으면 (막 떴을 때) 라이다가 올 때마다 다시 시도
        self.work_until = time.time() + self.pre_dock_s
        self.take_pending()

    def take_pending(self):
        m = self.pending
        if m is None:
            return
        if m.header.frame_id != self.frame:
            try:
                m = self.buf.transform(m, self.frame, timeout=rclpy.duration.Duration(seconds=0.05))
            except Exception as e:
                self.warn('주차 자리 틀 바꾸기 아직 안 됨: %s' % e)
                return
        self.pending = None
        h = yaw_of(m.pose.orientation)
        self.expect = (m.pose.position.x, m.pose.position.y, h, time.time())
        self.lat.reset()
        self.n_side_seen = self.n_fp_bad = self.n_zone = 0
        self.abort = None
        self.align = 'start' if self.align_on else 'done'
        self.aligner = Aligner(self.pre_m)
        self.align_t0, self.align_ok_n, self.meas = None, 0, None
        self.status_pub.publish(String(data='ok'))
        self.yaws = []
        self.get_logger().info('이번 주차 자리 (%s 틀) (%.2f, %.2f, %.0f°)' % (self.frame, m.pose.position.x, m.pose.position.y, math.degrees(h)))

    def on_stage(self, m):
        if m.header.frame_id != self.frame:
            try:
                m = self.buf.transform(m, self.frame, timeout=rclpy.duration.Duration(seconds=0.2))
            except Exception as e:
                self.get_logger().warn('대기 자리 틀 바꾸기 실패: %s' % e)
                return
        h = yaw_of(m.pose.orientation)
        x = m.pose.position.x + self.stage_m * math.cos(h)
        y = m.pose.position.y + self.stage_m * math.sin(h)
        self.expect = (x, y, h, time.time())
        self.get_logger().info('예상 주차 자리 (%.2f, %.2f, %.0f°)' % (x, y, math.degrees(h)))

    def warn(self, s):
        if time.time() - self.last_warn > 2.0:
            self.get_logger().warn(s)
            self.last_warn = time.time()

    def stop_dock(self, why):
        """이번 자리 도킹을 멈춤: 더 안 내고, 도킹 서버의 dock_robot 목표를 모두 취소 (서버가 0 속도를 내고 끝냄), 까닭을 알림."""
        self.abort = why
        if self.align not in (None, 'done'):
            self.cmd_pub.publish(self.Twist())
            self.align = None
        self.get_logger().error('도킹 멈춤: %s' % why)
        self.status_pub.publish(String(data='abort: ' + why))
        if self.cancel_cli.service_is_ready():
            self.cancel_cli.call_async(self.CancelGoal.Request())   # goal_id 0 + 시각 0 = 모든 목표 취소
        return None

    def manage_subs(self):
        on = self.busy()
        if on and self.scan_sub is None:
            self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, self.scan_qos)
        elif not on and self.scan_sub is not None:
            self.destroy_subscription(self.scan_sub)
            self.scan_sub = None

    def busy(self):
        """계산할 때: 이번 자리를 받았고, 도킹 목표가 돌고 있거나 자리를 받은 지 pre_dock_s 안. 아니면 받은 장을 바로 버림 (TF 도 안 풂)."""
        return (self.pending is not None or self.expect is not None) and (self.dock_active or time.time() < self.work_until)

    def on_dock_status(self, m):
        self.dock_active = any(s.status in (1, 2) for s in m.status_list)    # ACCEPTED·EXECUTING
        if self.dock_was_active and not self.dock_active:                     # 도킹 끝 (성공·실패·취소): 이 자리 계산을 멈춤
            self.get_logger().info('도킹 목표 끝 -> 계산 쉼 (다음 /ts/dock/expected 까지)')
            self.expect = self.pending = None
            self.align = None
            self.work_until = 0.0
        self.dock_was_active = self.dock_active

    def align_tick(self):
        """도킹 목표가 돌고 있을 때만 맞추기 명령을 낸다 (BT 가 DockRobot 을 보내면 시작, 취소되면 멈춤)."""
        if self.align in (None, 'done') or self.abort or self.expect is None or not self.busy():
            return
        if not self.dock_active:
            if self.align_t0 is not None and self.align != 'start':
                self.cmd_pub.publish(self.Twist())
                self.get_logger().warn('도킹 목표가 끝남 -> 맞추기 멈춤')
                self.align, self.align_t0 = 'start', None
            return
        now = time.time()
        if self.align_t0 is None:
            self.align_t0 = now
        if now - self.align_t0 > self.align_timeout:
            return self.stop_dock('맞추기 (회전·곧게·나란히) 가 %.0f s 안에 안 끝남 (단계 %s)' % (self.align_timeout, self.align))
        try:
            tr = self.buf.lookup_transform(self.frame, 'base_link', Time()).transform
            robot = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        except Exception:
            return self.cmd_pub.publish(self.Twist())
        if self.meas is None or now - self.meas[3] > 0.5:
            return self.cmd_pub.publish(self.Twist())    # 잰 자리가 없거나 늦음: 서서 기다림
        dock = self.meas[:3]
        phase, v, w = self.aligner.step(robot, dock)
        if phase == 'skip':
            self.get_logger().info('맞추기 안 함: 이미 곧은 들어감 시작점을 지남 (판 옆) -> 바로 도킹 서버에 자리 냄')
            self.align = 'done'
            return
        if phase == 'done' and not self.meas[4]:
            phase, v, w = 'turn2', 0.0, 0.0             # 옆면으로 잰 방향이 아니면 아직 나란하다고 안 봄 (서서 옆면을 기다림)
        if phase == 'done':
            self.align_ok_n += 1                         # 3 번 잇달아 (0.15 s) 나란해야 끝
            if self.align_ok_n < 3:
                phase = 'turn2'
        if phase == 'turn2':
            self.aligner.phase = 'turn2'
        else:
            self.align_ok_n = 0
        bp = self.base_pts
        if bp is not None and (v or w):
            bx, by, _ = bp
            if v and np.any((bx > 0.161) & (bx < 0.161 + 0.12) & (np.abs(by) < 0.13)):
                return self.stop_dock('맞추기 곧게 가는 길 12 cm 안에 장애물')
            if not v and np.any(np.hypot(bx, by) < 0.215):
                return self.stop_dock('제자리 회전하면 몸 모서리 (반지름 0.195 m) 가 닿음')
        if phase != self.align:
            self.get_logger().info('맞추기 %s -> %s' % (self.align, phase))
        self.align = phase
        t = self.Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)
        if phase == 'done':
            rx, ry, rh = robot
            dx, dy, dh = dock
            lat = -(rx - dx) * math.sin(dh) + (ry - dy) * math.cos(dh)
            ahead = (dx - rx) * math.cos(dh) + (dy - ry) * math.sin(dh)
            self.get_logger().info('맞추기 끝 (%.1f s): 주차 자리까지 곧게 %.2f m, 옆 %+.1f cm, 방향 %+.1f° -> 도킹 서버에 자리 냄' % (
                now - self.align_t0, ahead, 100 * lat, math.degrees(wrap(rh - dh))))

    def publish(self, stamp, x, y, h):
        out = PoseStamped()
        out.header.stamp = stamp
        out.header.frame_id = self.frame
        out.pose.position.x, out.pose.position.y = float(x), float(y)
        out.pose.orientation.z, out.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        self.pub.publish(out)
        self.n_pub += 1
        return out

    def on_scan(self, m):
        if not self.busy():                              # 도킹 중이 아님: 받은 장을 바로 버림 (11/26 밤 CPU)
            return
        if self.phase == 'arm':                          # 팔이 일하는 동안: 구독은 두고 계산만 건너뜀
            return
        self.take_pending()
        if self.expect is None or time.time() - self.expect[3] > self.active_s:
            return
        ex, ey, eh, _ = self.expect
        if self.abort:                                   # 멈춘 자리: 안 냄 (도킹 서버는 취소됨, 혹시 남았으면 Lost detection 으로 끝남)
            self.warn('도킹 멈춤: %s' % self.abort)
            return
        try:       # TF 는 다른 스레드가 채우므로 이 기다림이 뜻이 있다 (예전엔 같은 스레드라 늘 0.1 s 를 다 버림)
            tf = self.buf.lookup_transform(self.frame, m.header.frame_id, Time.from_msg(m.header.stamp),
                                           timeout=rclpy.duration.Duration(seconds=0.05))
        except Exception:
            try:
                tf = self.buf.lookup_transform(self.frame, m.header.frame_id, Time())
                self.n_latest += 1
            except Exception as e:
                self.warn('라이다 -> %s 변환 없음: %s' % (self.frame, e))
                return
        r = np.asarray(m.ranges, np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(m.range_min, 0.03)) & (r < min(m.range_max, 3.0))
        px, py = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        t, q = tf.transform.translation, tf.transform.rotation
        ly = yaw_of(q)
        wx = t.x + math.cos(ly) * px - math.sin(ly) * py
        wy = t.y + math.sin(ly) * px + math.cos(ly) * py
        if self.laser_base is None:
            try:
                tb = self.buf.lookup_transform('base_link', m.header.frame_id, Time())
                self.laser_base = (tb.transform.translation.x, tb.transform.translation.y, yaw_of(tb.transform.rotation))
            except Exception:
                pass
        if self.laser_base is not None:                    # 몸 사각형 (LIMO 322 x 220 mm + 1 cm) 안 점은 뺀다
            bx, by, bh = self.laser_base
            bx_, by_ = bx + math.cos(bh) * px - math.sin(bh) * py, by + math.sin(bh) * px + math.cos(bh) * py
            keep = ~((np.abs(bx_) < 0.171) & (np.abs(by_) < 0.12))
            wx, wy = wx[keep], wy[keep]
            self.base_pts = (bx_[keep], by_[keep], time.time())
        z = measure(wx, wy, (ex, ey, eh), self.gap_m, self.half_w, self.band_m, self.along_m, self.min_pts, self.max_dyaw)
        now = time.time()
        shift = self.lat.update(now, z['z_side'], z['z_out'])
        if z['z_side'] is not None:
            self.n_side_seen += 1
        try:                                                # 로봇 자리 = 도킹 서버 isDocked 가 보는 것과 같은 최신 TF
            rb = self.buf.lookup_transform(self.frame, 'base_link', Time()).transform.translation
            robot = (rb.x, rb.y)
        except Exception:
            robot = None
        if robot is not None and (robot[0] - ex) * math.cos(eh) + (robot[1] - ey) * math.sin(eh) > -self.confirm_m:
            self.n_zone += 1                               # 가구 끝 앞 구역에서 본 장 수 (이미 구역 안에서 시작해도 몇 장은 기다림)
        if (shift is not None and self.n_side_seen < self.confirm_n and abs(shift) > self.trust_out_m
                and self.n_zone > self.confirm_n + 2):
            return self.stop_dock('옆면을 못 보고 (%d 번) 가구 끝 앞 %.2f m 까지 옴. 바깥선만의 옆 고침 %+.1f cm 는 믿는 한계 %.0f cm 를 넘음 '
                                  '(등록 가구·위치 추정이 틀렸을 수 있음)' % (self.n_side_seen, self.confirm_m, 100 * shift, 100 * self.trust_out_m))
        if shift is None:
            self.warn('가구 바깥선 점 부족 (%d 개) -> 예상 자리 그대로' % z['n_out'])
            self.publish(m.header.stamp, ex, ey, eh)
            return
        if z['dyaw'] is not None:
            self.yaws = (self.yaws + [z['dyaw']])[-10:]
        h = eh + (float(np.median(self.yaws)) if self.yaws else 0.0)
        nx, ny = -math.sin(eh), math.cos(eh)
        off = self.gap_m + self.half_w
        fx, fy = ex + nx * (off + shift), ey + ny * (off + shift)    # 실제 옆면 위 점 (주차 자리 옆)
        dn = (-math.sin(h), math.cos(h))
        px_, py_ = fx - dn[0] * off, fy - dn[1] * off
        n_in = points_in_footprint(wx, wy, px_, py_, h)     # 주차 자리에 몸을 놓으면 실제 가구 점이 몸 안에 드는가
        if n_in >= self.fp_reject_n:
            self.n_fp_bad += 1
            self.warn('주차 자리가 가구 안 (몸 안 라이다 점 %d 개) -> 이 장은 안 냄' % n_in)
            if self.n_fp_bad >= 5:
                return self.stop_dock('주차 자리에 놓은 몸 안에 가구 점 %d 개 (5 장 잇달아). 고친 자리가 가구 안' % n_in)
            return
        self.n_fp_bad = 0
        self.meas = (px_, py_, h, now, self.lat.mode.startswith('옆면'))
        if self.align not in (None, 'done'):             # 맞추는 중: 도킹 서버에 아직 안 냄 (서버는 첫 자리 찾기에서 기다림)
            return
        self.followed = 0.0
        if robot is not None:
            px_, py_, self.followed = follow_along(px_, py_, h, robot[0], robot[1], self.follow_m)
        out = self.publish(m.header.stamp, px_, py_, h)
        if now - self.last_log > 1.0:      # 예상 대비 얼마나 고쳤는지 (옆 = 가구 쪽 +). 로그만 1 초에 한 번, 발행은 매 장
            dl = (out.pose.position.x - ex) * nx + (out.pose.position.y - ey) * ny
            fmt = lambda v: '-' if v is None else '%+.1f' % (100 * v)
            self.get_logger().info('고친 주차 자리: 옆 %+.1f cm (%s, 옆면 %s·바깥선 %s), 방향 %+.1f°, 바깥선 점 %d 개, 옆면 점 %d 개, 발행 %.1f Hz (최신 TF %d), 지나쳐 따라감 %.1f cm' % (
                100 * dl, self.lat.mode, fmt(z['z_side']), fmt(z['z_out']), math.degrees(h - eh), z['n_out'], z['n_side'],
                self.n_pub / max(now - self.last_log, 1e-3) if self.last_log else 0.0, self.n_latest, 100 * self.followed))
            self.last_log, self.n_pub, self.n_latest = now, 0, 0

def main():
    rclpy.init()
    n = DockDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()                     # TF 듣기 스레드도 멈춤


if __name__ == '__main__':
    main()
