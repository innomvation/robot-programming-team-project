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


def measure(wx, wy, expect, gap_m=0.03, half_w=0.11, band_m=0.06, along_m=0.8, min_pts=12, max_dyaw=math.radians(15.0)):
    """한 장의 가구 점 (odom 틀 wx, wy) 에서 옆 거리 측정 두 개와 옆면 방향을 잰다 (ROS 없음, 시험에서 바로 부름).

    expect = 이번 주차 자리 (x, y, yaw) (odom). 옆 거리 = 예상 옆면 줄 (주차 자리 왼쪽 gap + 반폭) 에서 가구 쪽 + 로 잰 값, 주차 자리 옆 (앞뒤 0) 에서.
      z_out : 바깥선. 예상 옆면 줄 둘레 (바깥 band_m ~ 안쪽 0.30 m, 앞뒤 -1.0 ~ +along_m) 의 가구 점 중 가장 바깥 (하위 5 %).
              다가가는 쪽 앞면 끝점 = 옆면 모서리라 옆면이 빛과 나란해 점이 적은 대기 자리에서도 잴 수 있다 (11/25 새벽). 대신 몇 cm 치우침.
      z_side: 옆면. 예상 옆면 줄 ±band_m, 앞뒤 ±along_m 안 점. 30 개 넘으면 맞춘 직선의 앞뒤 0 자리, 아니면 다듬은 중앙값.
      dyaw  : 옆면 방향 - 예상 방향 (점 30 개 넘고 max_dyaw 안일 때만). 예상값엔 위치 추정 방향 오차 2~4° 가 들어감.
    """
    ex, ey, eh = expect
    ux, uy = math.cos(eh), math.sin(eh)
    nx, ny = -uy, ux                                    # 왼쪽 = 가구 쪽
    off = gap_m + half_w
    sx, sy = ex + nx * off, ey + ny * off
    along = (wx - sx) * ux + (wy - sy) * uy
    lat = (wx - sx) * nx + (wy - sy) * ny
    win = (lat > -band_m) & (lat < 0.30) & (along > -1.0) & (along < along_m)
    sel = (np.abs(lat) < band_m) & (np.abs(along) < along_m)
    r = {'n_out': int(win.sum()), 'n_side': int(sel.sum()), 'z_out': None, 'z_side': None, 'dyaw': None}
    if r['n_out'] >= min_pts:
        r['z_out'] = float(np.percentile(lat[win], 5))
    if r['n_side'] >= 30:
        c, d, _ = fit_line(np.stack([wx[sel], wy[sel]], axis=1), min_pts)
        du, dn = d[0] * ux + d[1] * uy, d[0] * nx + d[1] * ny
        if du < 0:
            du, dn = -du, -dn
        dy = math.atan2(dn, du)
        if abs(dy) <= max_dyaw:
            r['dyaw'] = dy
            cu, cn = (c[0] - sx) * ux + (c[1] - sy) * uy, (c[0] - sx) * nx + (c[1] - sy) * ny
            r['z_side'] = float(cn - cu * dn / du)      # 맞춘 직선이 앞뒤 0 (주차 자리 옆) 을 지나는 옆 거리
    if r['z_side'] is None and r['n_side'] >= min_pts:
        ls = lat[sel]
        k = ls[np.abs(ls - np.median(ls)) < 0.02]       # 끝 모서리 앞면 점 거름
        if len(k) >= min_pts:
            r['z_side'] = float(np.median(k))
    return r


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


class HeadingFilter:
    """옆면 방향 - 예상 방향 의 보정값 (11/28 실물: 옆면 점이 30 개가 된 첫 한 장의 -10.4° 를 바로 써서 주차선이 10° 틀어지고
    LIMO 가 식기함 쪽으로 붙음). limit 넘는 값은 버리고, min_n 장이 모이기 전에는 예상 방향을 그대로 쓴다. 모인 뒤에는 최근 keep 장 중앙값."""

    def __init__(self, limit=math.radians(4.0), min_n=5, keep=10):
        self.limit, self.min_n, self.keep = limit, min_n, keep
        self.reset()

    def reset(self):
        self.ok = []
        self.rejected = 0

    def update(self, dyaw):
        if dyaw is not None:
            if abs(dyaw) <= self.limit:
                self.ok = (self.ok + [dyaw])[-self.keep:]
            else:
                self.rejected += 1
        return float(np.median(self.ok)) if len(self.ok) >= self.min_n else 0.0


def same_spot(old, x, y, h, now, pos_m=0.03, yaw=math.radians(2.0), age_s=90.0):
    """다시 받은 주차 자리가 지금 쓰는 것 (x, y, yaw, 받은 시각) 과 같은가. 같으면 잰 값을 이어 쓴다."""
    return (old is not None and now - old[3] <= age_s and math.hypot(x - old[0], y - old[1]) <= pos_m
            and abs(math.atan2(math.sin(h - old[2]), math.cos(h - old[2]))) <= yaw)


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


class DockDetector(Node):
    def __init__(self):
        super().__init__('ts_dock_detector')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.stage_m = P('stage_m', 1.0)          # nav2_params docking_server nonchg.staging_x_offset 의 크기 (launch 가 거기서 읽어 넣음)
        self.gap_m = P('gap_m', 0.06)             # 가구 옆면 ~ LIMO 옆면
        self.half_w = P('half_w_m', 0.11)         # LIMO 반폭
        self.band_m = P('band_m', 0.06)           # 예상 옆면 줄에서 이 안의 점만 (위치 추정 오차보다 크게)
        self.along_m = P('along_m', 0.8)          # 주차 자리 앞뒤 이 안의 점만
        self.max_dyaw = math.radians(P('max_dyaw_deg', 15.0))
        self.min_pts = P('min_points', 12)
        self.active_s = P('active_s', 120.0)      # 대기 자리를 받은 뒤 이만큼만 냄
        self.follow_m = P('along_follow_m', 0.10)  # 로봇이 주차 자리를 앞뒤로 지나치면 이만큼까지 자리를 따라 옮김 (follow_along)
        self.followed = 0.0
        self.frame = P('frame', 'odom')            # 11/25: odom 으로 낸다 (위치 추정을 안 거침 = LIMO 와 옆면 사이 거리만). map 으로 내니 위치 추정 흔들림 (±2 cm·±2°) 이 섞임
        self.expect = None                        # (x, y, yaw, 받은 시각)
        self.pending = None                       # 아직 odom 으로 못 옮긴 주차 자리
        self.lat = LateralFilter(hold_s=P('side_hold_s', 3.0), max_jump=P('max_jump_m', 0.04), slew_mps=P('slew_mps', 0.02))
        # 11/28: 방향 보정은 ±max_yaw_fix_deg 안의 값이 yaw_min_n 장 모인 뒤에만 (HeadingFilter)
        self.heading = HeadingFilter(limit=math.radians(P('max_yaw_fix_deg', 4.0)), min_n=P('yaw_min_n', 5))
        self.buf = tf2_ros.Buffer()
        # 11/26: TF 듣기는 자기 노드·스레드에서 (위 머리말 '스레드·빈도'). 이 노드의 실행기에 두면 on_scan 의 TF 기다림 동안 /tf 가 멈춤
        self.tfl = tf2_ros.TransformListener(self.buf, None, spin_thread=True)
        self.laser_base = None                    # 라이다 -> base_link (고정, 한 번만 찾음)
        self.pub = self.create_publisher(PoseStamped, 'detected_dock_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, '/ts/dock/expected', self.on_expected, latched)   # 늦게 떠도 마지막 값을 받음   # 도킹을 보내는 쪽 (BT·시험) 이 이번 주차 자리를 알림
        # 원래 라이다 (/scan). 11/25: /ts/nav2/scan 은 쥔 물체를 지우려고 라이다 0.24 m 안을 지워, 가구 옆 3 cm (라이다에서 0.14~0.2 m) 의
        # 옆면 점이 사라짐 -> 짧은 면에서 잰 옆 거리가 +5.8 cm 로 틀어짐. 도킹 땐 팔을 접으므로 몸 사각형 안 점만 뺀다
        # 11/26: 가장 새 장 1 장만 (예전 sensor_data 5 장 큐는 늦을 때 옛 장부터 풀어 시각이 밀림 -> 도킹 서버의 시각 검사에 걸림)
        newest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
        # 12/15 리드: 대기·팔 단계에서는 /scan 구독 자체를 지운다. 예전 (12/14) 에는 받은 장을 바로 버렸는데, 파이썬은 받는 것만으로도
        # CPU 를 써서 대기 중 23~25 % 였다. 주행 (drive 등) 이 오면 바로 다시 만든다. 만들기·지우기는 on_phase (실행기 스레드) 에서만
        self.scan_qos = newest
        self.scan_sub = None
        # BT 단계 (11/26): 늦게 떠도 마지막 단계를 받는다 (transient_local). 처음엔 idle 로 보고 구독 없이 시작
        self.phase = 'idle'
        self.create_subscription(String, '/ts/phase', self.on_phase, latched)
        self.set_tf(False)                        # 처음은 idle 로 보고 TF 도 끊은 채 시작 (단계가 오면 on_phase 가 맞춤)
        self.last_warn = 0.0
        self.last_log = 0.0
        self.n_pub = 0                            # 지난 로그 뒤 발행 수 (실제 빈도 확인용)
        self.n_latest = 0                         # 그중 스캔 시각 TF 가 없어 최신 TF 로 물러난 수
        self.get_logger().info('ts_dock_detector: /ts/dock/expected + /scan -> /detected_dock_pose')

    def on_phase(self, m):
        rest = m.data in ('arm', 'idle')
        if m.data != self.phase:
            self.get_logger().info('BT 단계 %s -> %s%s' % (self.phase, m.data, ' (라이다 구독 끔)' if rest else ' (라이다 구독 켬)'))
        self.phase = m.data
        if rest and self.scan_sub is not None:
            self.destroy_subscription(self.scan_sub); self.scan_sub = None
        elif not rest and self.scan_sub is None:
            self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, self.scan_qos)
        self.set_tf(not rest)

    def set_tf(self, on):
        """12/15 리드: 대기·팔 단계에서는 TF 듣기 (/tf·/tf_static) 도 끊는다. py-spy: /scan 을 끊은 뒤에도 대기 중 23 % 였고
        시간 대부분이 rclpy 가 깨어나 '메시지 왔나' 보는 곳 → /tf (초당 수십~수백 번) 가 깨움. 듣기 노드·스레드는 그대로 두고
        구독만 지웠다 다시 만든다 (tf2_ros unregister 와 같은 구독). 다시 켜면 /tf_static (transient_local) 도 다시 받는다"""
        L = self.tfl
        if not on and getattr(L, 'tf_sub', None) is not None:
            self.tf_qos = (L.tf_sub.qos_profile, L.tf_static_sub.qos_profile)
            L.node.destroy_subscription(L.tf_sub); L.node.destroy_subscription(L.tf_static_sub)
            L.tf_sub = L.tf_static_sub = None
        elif on and getattr(L, 'tf_sub', None) is None and getattr(self, 'tf_qos', None):
            from tf2_msgs.msg import TFMessage
            L.tf_sub = L.node.create_subscription(TFMessage, '/tf', L.callback, self.tf_qos[0], callback_group=L.group)
            L.tf_static_sub = L.node.create_subscription(TFMessage, '/tf_static', L.static_callback, self.tf_qos[1], callback_group=L.group)

    def on_expected(self, m):
        """도킹을 보내기 직전에 받는 이번 주차 자리. 11/25: 예전엔 도킹 서버의 /staging_pose 를 썼는데, 언도킹 때도 나오고
        대기 자리 주행 없이 도킹할 때는 안 나와 직전 자리를 이번 자리로 알았다 (Webots ②③④ 면 904)."""
        self.pending = m                          # 변환이 아직 없으면 (막 떴을 때) 라이다가 올 때마다 다시 시도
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
        x, y, now = m.pose.position.x, m.pose.position.y, time.time()
        if same_spot(self.expect, x, y, h, now):  # 11/28: 도킹 직전에 같은 자리를 다시 받음 -> 접근하며 맞춘 값을 지우지 않음
            self.expect = self.expect[:3] + (now,)
            self.get_logger().info('같은 주차 자리를 다시 받음 -> 맞춘 값 이어 씀')
            return
        self.expect = (x, y, h, now)
        self.lat.reset()
        self.heading.reset()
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
        if self.phase in ('arm', 'idle'):              # 팔이 일하는 동안·주문 없을 때 (12/14 리드: CPU): 구독은 두고 계산만 건너뜀
            return
        self.take_pending()
        if self.expect is None or time.time() - self.expect[3] > self.active_s:
            return
        ex, ey, eh, _ = self.expect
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
        z = measure(wx, wy, (ex, ey, eh), self.gap_m, self.half_w, self.band_m, self.along_m, self.min_pts, self.max_dyaw)
        now = time.time()
        shift = self.lat.update(now, z['z_side'], z['z_out'])
        if shift is None:
            self.warn('가구 바깥선 점 부족 (%d 개) -> 예상 자리 그대로' % z['n_out'])
            self.publish(m.header.stamp, ex, ey, eh)
            return
        h = eh + self.heading.update(z['dyaw'])
        nx, ny = -math.sin(eh), math.cos(eh)
        off = self.gap_m + self.half_w
        fx, fy = ex + nx * (off + shift), ey + ny * (off + shift)    # 실제 옆면 위 점 (주차 자리 옆)
        dn = (-math.sin(h), math.cos(h))
        px_, py_ = fx - dn[0] * off, fy - dn[1] * off
        try:                                                # 로봇 자리 = 도킹 서버 isDocked 가 보는 것과 같은 최신 TF
            rb = self.buf.lookup_transform(self.frame, 'base_link', Time()).transform.translation
            px_, py_, self.followed = follow_along(px_, py_, h, rb.x, rb.y, self.follow_m)
        except Exception:
            self.followed = 0.0
        out = self.publish(m.header.stamp, px_, py_, h)
        if now - self.last_log > 1.0:      # 예상 대비 얼마나 고쳤는지 (옆 = 가구 쪽 +). 로그만 1 초에 한 번, 발행은 매 장
            dl = (out.pose.position.x - ex) * nx + (out.pose.position.y - ey) * ny
            fmt = lambda v: '-' if v is None else '%+.1f' % (100 * v)
            self.get_logger().info('고친 주차 자리: 옆 %+.1f cm (%s, 옆면 %s·바깥선 %s), 방향 %+.1f°, 바깥선 점 %d 개, 옆면 점 %d 개, 발행 %.1f Hz (최신 TF %d), 지나쳐 따라감 %.1f cm, 방향 측정 씀 %d·버림 %d, 이번 장 %s°' % (
                100 * dl, self.lat.mode, fmt(z['z_side']), fmt(z['z_out']), math.degrees(h - eh), z['n_out'], z['n_side'],
                self.n_pub / max(now - self.last_log, 1e-3) if self.last_log else 0.0, self.n_latest, 100 * self.followed,
                len(self.heading.ok), self.heading.rejected, '-' if z['dyaw'] is None else '%+.1f' % math.degrees(z['dyaw'])))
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
