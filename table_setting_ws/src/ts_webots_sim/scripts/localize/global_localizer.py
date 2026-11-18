#!/usr/bin/env python3
"""어디서 출발해도 위치 찾기 ROS 2 노드 (11/18, 시뮬·실물 같은 노드).

시작: /localize/start (std_msgs/String) 에 방법 이름을 보내면 시작한다. 파라미터 autostart 가 있으면 켜자마자.
  - "scan" (기본, 고른 방법): 제자리에서 spin_deg 만큼 돌며 라이다를 모음 -> global_match 로 벽 지도 전체에 맞춤
    -> 벽만으로 구분 안 되는 후보(직사각형 방의 180도 대칭)는 물체 지도(/semantic_map/objects)의 다리 위치로 고름
    -> AMCL 에 /initialpose -> 조금 좌우로 돌려 AMCL 을 다듬고 수렴 확인.
  - "spin": 돌기만 (slam_toolbox 위치 추정 모드 비교용, 벽 맞음 비율만 봄).
  - "amcl": AMCL 전역 초기화(/reinitialize_global_localization: 입자를 지도 빈 곳 전체에 뿌림) -> 제자리에서 돌며
    입자 퍼짐(/particle_cloud 가중 표준편차)이 줄어들 때까지 (비교용).
수렴 판정: AMCL 입자 퍼짐 xy 표준편차 < conv_xy (기본 5 cm), 방향 < conv_yaw (기본 3도), 그리고 지금 스캔 점의 벽 맞음 비율 >= conv_inlier
  (벽에서 5 cm 안에 떨어지는 점 비율, 기본 0.6: 식탁·식기함 다리 점은 뺄 수 없어 1 이 안 됨).
실패하면: 한 번 더 돌기 -> 앞이 비었으면 30 cm 움직인 뒤 다시 (최대 max_attempts 번). 그래도 안 되면 state=failed.
상태: /localize/state (std_msgs/String, JSON, 마지막 값 유지) {state, method, attempt, t_start, t_end, pose, spread, inlier, info}.
움직임 명령: cmd_vel_topic (시뮬 /diffdrive_controller/cmd_vel TwistStamped, 실물 /cmd_vel Twist).
"""
import json
import math
import os
import sys
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
import tf2_ros

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'semantic_map'))
import global_match as G  # noqa: E402
import semmap_core as C
import s2r as S2R  # noqa: E402

LATCH = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], C.wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


class GlobalLocalizer(Node):
    def __init__(self):
        super().__init__('global_localizer')
        P = self.declare_parameter
        P('map_yaml', '')
        P('cmd_vel_topic', '/diffdrive_controller/cmd_vel')
        P('cmd_vel_stamped', True)
        P('spin_speed', 0.6)            # rad/s
        P('spin_deg', 360.0)            # 한 번에 도는 양 (라이다 220도 -> 140도면 360도가 다 보이지만 한 바퀴로 둠)
        P('conv_xy', 0.05)
        P('conv_yaw_deg', 3.0)
        P('conv_inlier', 0.6)          # 11/18 시험: 맞은 자세 0.81 이상, AMCL 이 90도 틀리게 모인 자세 0.49
        P('max_attempts', 3)
        P('autostart', '')
        P('base_frame', 'base_link')
        P('laser_frame', 'laser_link')
        P('lidar_x', 0.103)
        self.p = lambda n: self.get_parameter(n).value
        self.matcher = G.GlobalMatcher(G.load_map(self.p('map_yaml')))
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        if self.p('cmd_vel_stamped'):
            self.pub_cmd = self.create_publisher(TwistStamped, self.p('cmd_vel_topic'), 10)
        else:
            self.pub_cmd = self.create_publisher(Twist, self.p('cmd_vel_topic'), 10)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_state = self.create_publisher(String, '/localize/state', LATCH)
        self.scan = None
        self.scan_seq = 0
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.objects = None
        self.create_subscription(String, '/semantic_map/objects', self._on_objects, LATCH)
        self.amcl_cov = None
        self.amcl_pose = None
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self.particles = None
        self.pc_sub = None      # 입자 구름은 크다 -> 위치 찾는 동안만 구독 (늘 받으면 파이썬 노드가 바빠져 스캔 맞추기가 늦어짐)
        self.reinit = self.create_client(Empty, '/reinitialize_global_localization')
        self.create_subscription(String, '/localize/start', lambda m: self.start(m.data or 'scan'), 10)
        self.state = {'state': 'idle'}
        self.busy = False
        # 지켜보기: 수렴한 뒤 지금 스캔이 벽에 안 맞으면(멈춰 있을 때 3 s 연속 0.5 미만) 움직이지 않고 그 자리 스캔으로 다시 맞춘다.
        # (11/18 시나리오 11번 중 1번, 식탁 옆에서 AMCL 이 44 cm 틀린 자리로 옮겨 감. 돌기는 식탁·식기함 옆에서 위험하므로 안 함)
        P('watch', True)
        P('watch_inlier', 0.5)
        self.watch_low = 0
        self.watch_prev = None   # (odom 자세) 1 s 전 -> 멈춤 판단 (odom 토픽 구독 대신 TF, 메시지 처리 부담 줄임)
        self.create_timer(1.0, self._watch)
        self._publish_state()
        if self.p('autostart'):
            self.create_timer(1.0, self._autostart_once)
        self._auto_done = False

    # ---------------------------------------------------------------- 받기
    def _on_scan(self, m):
        self.scan = m
        self.scan_seq += 1

    def _on_objects(self, m):
        try:
            self.objects = json.loads(m.data)
        except ValueError:
            pass

    def _on_amcl(self, m):
        c = m.pose.covariance
        self.amcl_cov = (c[0], c[7], c[35])
        self.amcl_pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))

    def _on_particles(self, m):
        # 입자 구름은 크다 (최대 수천 개) -> 위치 찾는 중에만, 0.3 s 에 한 번만 계산 (CPU 아끼기)
        import time as _t
        if not m.particles or not self.busy or _t.time() - getattr(self, '_pc_t', 0.0) < 0.3:
            return
        self._pc_t = _t.time()
        xs = np.array([p.pose.position.x for p in m.particles])
        ys = np.array([p.pose.position.y for p in m.particles])
        th = np.array([yaw_of(p.pose.orientation) for p in m.particles])
        w = np.array([p.weight for p in m.particles])
        w = w / w.sum() if w.sum() > 0 else np.full(len(w), 1.0 / len(w))
        mx, my = np.sum(w * xs), np.sum(w * ys)
        sxy = math.sqrt(np.sum(w * ((xs - mx) ** 2 + (ys - my) ** 2)))
        R = math.hypot(np.sum(w * np.cos(th)), np.sum(w * np.sin(th)))
        syaw = math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-9)))))
        self.particles = {'n': len(xs), 'sxy': sxy, 'syaw': syaw, 'mean': (mx, my, math.atan2(np.sum(w * np.sin(th)), np.sum(w * np.cos(th))))}

    def _publish_state(self):
        self.pub_state.publish(String(data=json.dumps(self.state)))

    def _autostart_once(self):
        if not self._auto_done and self.scan is not None:
            self._auto_done = True
            self.start(self.p('autostart'))

    # ---------------------------------------------------------------- 도구
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd(self, v, w):
        v, w = S2R.cmd_model(v, w)     # 실물 느린 회전 반응 (semantic_map/s2r.py)
        if self.p('cmd_vel_stamped'):
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.p('base_frame')
            m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        else:
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
        self.pub_cmd.publish(m)

    def lookup(self, target, source, stamp=None):
        if target == 'map' and stamp is None:
            # map->odom(최근) x odom->source(최근): AMCL 스캔이 잠깐 끊겨도(접시 운반 중) 오래된 시각으로 가지 않게
            a_ = self.lookup('map', 'odom', rclpy.time.Time())
            b_ = self.lookup('odom', source)
            if a_ is None or b_ is None:
                return None
            return compose(a_, b_)
        try:
            t = self.tf.lookup_transform(target, source, stamp if stamp is not None else rclpy.time.Time(),
                                         timeout=rclpy.duration.Duration(seconds=0.2))
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))

    def sleep(self, sec):
        t_end = self.now() + sec
        while self.now() < t_end and rclpy.ok():
            self._wait_tick()

    def _wait_tick(self):
        ev = threading.Event()
        ev.wait(0.01)

    def scan_points_base(self, m):
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.12) & (r < 8.0) & ~((r < 0.25) & (np.abs(a) < math.radians(45)))    # 앞 0.25 m 안 = 쥔 물건 (접시가 라이다 앞을 가림, 11/18 실물)
        return np.stack([self.p('lidar_x') + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)

    def leg_centers_base(self, m):
        legs, _, _ = C.lidar_leg_centers(m.ranges, m.angle_min, m.angle_increment, (self.p('lidar_x'), 0.0, 0.0), 0.031, max_range=2.5)
        return legs

    # ---------------------------------------------------------------- 시작
    def start(self, method):
        if self.busy:
            self.get_logger().warn('이미 위치 찾는 중')
            return
        self.busy = True
        threading.Thread(target=self._run, args=(method,), daemon=True).start()

    def _set(self, **kw):
        if 'state' in kw and kw['state'] != self.state.get('state'):
            self.get_logger().info('상태 -> %s' % kw['state'])
        self.state.update(kw)
        self._publish_state()

    def _run(self, method):
        t0 = self.now()
        self.w0 = __import__('time').time()
        self.particles = None
        try:
            from nav2_msgs.msg import ParticleCloud
            self.pc_sub = self.create_subscription(ParticleCloud, '/particle_cloud', self._on_particles, qos_profile_sensor_data)
        except ImportError:
            pass
        self.state = {'state': 'spinning', 'method': method, 'attempt': 0, 't_start': t0}
        self._publish_state()
        ok = False
        try:
            for attempt in range(int(self.p('max_attempts'))):
                self._set(attempt=attempt + 1)
                if method == 'amcl':
                    ok = self._try_amcl(first=attempt == 0)
                elif method == 'spin':     # 비교용 (slam_toolbox 위치 추정 모드): 돌기만 하고 판정은 하지 않음 (slam_toolbox 가 스스로 맞춤)
                    self._spin_collect(float(self.p('spin_deg')))
                    self._wiggle(10.0)
                    sp, inl, pose = self._quality()
                    self._set(inlier=inl, pose=pose)
                    ok = inl >= self.p('conv_inlier')
                    break
                else:
                    ok = self._try_scan()
                if ok:
                    break
                self._set(state='recovering')
                self._move_a_bit()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('위치 찾기 오류: %r' % e)
        self.cmd(0, 0)
        if self.pc_sub is not None:
            self.destroy_subscription(self.pc_sub)
            self.pc_sub = None
        self._set(state='converged' if ok else 'failed', t_end=self.now(), duration=round(self.now() - t0, 2), wall=round(__import__('time').time() - self.w0, 2))
        self.get_logger().info('위치 찾기 %s (%.1f s): %s' % (self.state['state'], self.now() - t0, self.state.get('pose')))
        self.busy = False

    # ---------------------------------------------------------------- 방법 1: 스캔 맞추기 + 물체 단서 -> AMCL
    def _spin_collect(self, deg):
        """deg 만큼 돌며 스캔 모으기. 반환 (출발 자세 기준 점 (N,2), 다리 후보 (M,2), 출발 odom 자세)."""
        o0 = self.lookup('odom', self.p('base_frame'))
        while o0 is None:
            self.sleep(0.1)
            o0 = self.lookup('odom', self.p('base_frame'))
        pts, legs = [], []
        seq = self.scan_seq
        turned, prev = 0.0, o0[2]
        target = math.radians(deg)
        w = float(self.p('spin_speed'))
        t_lim = self.now() + target / w * 2.5 + 5.0
        while turned < target and self.now() < t_lim:
            self.cmd(0.0, w * min(1.0, max(0.35, (target - turned) / 0.5)))
            self._wait_tick()
            if self.scan_seq == seq:
                continue
            seq = self.scan_seq
            m = self.scan
            st = rclpy.time.Time.from_msg(m.header.stamp)
            o = self.lookup('odom', self.p('base_frame'), st)
            if o is None:
                o = self.lookup('odom', self.p('base_frame'))
                if o is None:
                    continue
            turned += abs(C.wrap(o[2] - prev))
            prev = o[2]
            rel = compose(inverse(o0), o)
            c, s = math.cos(rel[2]), math.sin(rel[2])
            p = self.scan_points_base(m)
            pts.append(np.stack([rel[0] + c * p[:, 0] - s * p[:, 1], rel[1] + s * p[:, 0] + c * p[:, 1]], axis=1))
            lg = self.leg_centers_base(m)
            if len(lg):
                legs.append(np.stack([rel[0] + c * lg[:, 0] - s * lg[:, 1], rel[1] + s * lg[:, 0] + c * lg[:, 1]], axis=1))
        self.cmd(0, 0)
        self.sleep(0.3)
        P = np.concatenate(pts) if pts else np.zeros((0, 2))
        Lg = np.concatenate(legs) if legs else np.zeros((0, 2))
        # 다리 후보 합치기 (여러 장에서 같은 다리)
        merged = []
        for q in Lg:
            for mm in merged:
                if np.linalg.norm(mm[0] / mm[1] - q) < 0.06:
                    mm[0] += q
                    mm[1] += 1
                    break
            else:
                merged.append([q.copy(), 1])
        Lm = np.array([mm[0] / mm[1] for mm in merged if mm[1] >= 2]) if merged else np.zeros((0, 2))
        return P, Lm, o0

    def _try_scan(self):
        self._set(state='spinning')
        P, Lm, o0 = self._spin_collect(float(self.p('spin_deg')))
        if len(P) < 50:
            self._set(info='점 부족 %d' % len(P))
            return False
        self._set(state='matching')
        tw = __import__('time').time()
        cands = self.matcher.search(P)
        objs = (self.objects or {}).get('objects')
        models = (self.objects or {}).get('models')
        ch, info = G.choose(cands, Lm, objs, models, pts_local=P)
        if ch is None:
            self._set(info='후보 없음')
            return False
        # 출발 자세 -> 지금 자세
        o_now = self.lookup('odom', self.p('base_frame'))
        start_map = ch['pose']
        now_map = compose(start_map, compose(inverse(o0), o_now))
        self._set(state='verifying', match={'cands': info.get('pool'), 'ambiguous': info.get('ambiguous'), 'n_pts': int(len(P)),
                                            'n_legs': int(len(Lm)), 'score': round(ch['score'], 3), 't_match_wall': round(__import__('time').time() - tw, 2),
                                            'have_objects': bool(objs)})
        self._initialpose(now_map, 0.03, math.radians(2.0))
        return self._verify()

    def _initialpose(self, pose, sxy, syaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        c = [0.0] * 36
        c[0] = c[7] = sxy ** 2
        c[35] = syaw ** 2
        m.pose.covariance = c
        self.pub_init.publish(m)

    def _wiggle(self, deg=12.0):
        for sgn in (1, -1, -1, 1):
            self._turn(math.radians(deg) * sgn * (1 if abs(sgn) else 0))

    def _turn(self, dth, w=0.5):
        o0 = self.lookup('odom', self.p('base_frame'))
        if o0 is None:
            return
        t_lim = self.now() + abs(dth) / w * 3 + 2
        while self.now() < t_lim:
            o = self.lookup('odom', self.p('base_frame'))
            err = dth - C.wrap(o[2] - o0[2])
            if abs(err) < math.radians(1.0):
                break
            self.cmd(0, math.copysign(max(0.15, min(w, 2 * abs(err))), err))
            self._wait_tick()
        self.cmd(0, 0)
        self.sleep(0.2)

    def _verify(self):
        """AMCL 이 받아들이고 퍼짐이 작아질 때까지 (좌우로 조금 돌려 갱신을 일으킴)."""
        self.sleep(0.5)
        for k in range(3):
            self._wiggle(10.0)
            self.sleep(0.5)
            sp, inl, pose = self._quality()
            self._set(spread=sp, inlier=inl, pose=pose)
            if sp is not None and sp[0] < self.p('conv_xy') and sp[1] < self.p('conv_yaw_deg') and inl >= self.p('conv_inlier'):
                return True
        return False

    def _quality(self):
        """(입자 퍼짐 (xy m, yaw도), 벽 맞음 비율, 지도 자세)."""
        sp = None
        if self.particles:
            sp = (round(self.particles['sxy'], 4), round(self.particles['syaw'], 2))
        pose = self.lookup('map', self.p('base_frame'))
        inl = 0.0
        if pose is not None and self.scan is not None:
            P = self.scan_points_base(self.scan)
            far = np.linalg.norm(P, axis=1) < 6.0
            inl = self.matcher.inlier_ratio(P[far], pose, objects=(self.objects or {}).get('objects'), models=(self.objects or {}).get('models')) if np.any(far) else 0.0
        return sp, round(inl, 3), (None if pose is None else [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 2)])

    # ---------------------------------------------------------------- 방법 2 (비교용): AMCL 전역 초기화
    def _try_amcl(self, first):
        if not self.reinit.wait_for_service(timeout_sec=5.0):
            self._set(info='reinitialize_global_localization 없음')
            return False
        self.reinit.call_async(Empty.Request())
        self.sleep(1.0)
        self._set(state='spinning')
        # 돌면서 입자가 모이는지 본다 (최대 2바퀴)
        o0 = self.lookup('odom', self.p('base_frame'))
        turned, prev = 0.0, o0[2]
        w = float(self.p('spin_speed'))
        t_lim = self.now() + 4 * math.pi / w * 2 + 5
        conv_since = None
        while turned < 4 * math.pi and self.now() < t_lim:
            self.cmd(0, w)
            self._wait_tick()
            o = self.lookup('odom', self.p('base_frame'))
            if o is None:
                continue
            turned += abs(C.wrap(o[2] - prev))
            prev = o[2]
            if self.particles and self.particles['sxy'] < self.p('conv_xy') and self.particles['syaw'] < self.p('conv_yaw_deg'):
                conv_since = conv_since or turned
                if turned - conv_since > math.radians(90):     # 수렴한 뒤 90도 더 돌아도 유지
                    break
            else:
                conv_since = None
            self._set(spread=None if not self.particles else (round(self.particles['sxy'], 3), round(self.particles['syaw'], 1)),
                      turned_deg=round(math.degrees(turned)))
        self.cmd(0, 0)
        self.sleep(0.5)
        sp, inl, pose = self._quality()
        self._set(spread=sp, inlier=inl, pose=pose, state='verifying')
        return sp is not None and sp[0] < self.p('conv_xy') and sp[1] < self.p('conv_yaw_deg') and inl >= self.p('conv_inlier')

    # ---------------------------------------------------------------- 지켜보기 (잃어버림 -> 제자리 다시 맞추기)
    def _watch(self):
        if not self.p('watch') or self.busy or self.state.get('state') != 'converged' or self.scan is None:
            return
        o = self.lookup('odom', self.p('base_frame'))
        prev, self.watch_prev = self.watch_prev, o
        if o is None or prev is None or math.hypot(o[0] - prev[0], o[1] - prev[1]) > 0.01 or abs(C.wrap(o[2] - prev[2])) > 0.02:
            self.watch_low = 0
            return
        pose = self.lookup('map', self.p('base_frame'))
        if pose is None:
            return
        P = self.scan_points_base(self.scan)
        P = P[np.linalg.norm(P, axis=1) < 6.0]
        if len(P) < 30:
            return
        inl = self.matcher.inlier_ratio(P, pose, objects=(self.objects or {}).get('objects'), models=(self.objects or {}).get('models'))
        self.watch_low = self.watch_low + 1 if inl < self.p('watch_inlier') else 0
        if self.watch_low < 3:
            return
        self.watch_low = 0
        cands = self.matcher.search(P, max_cands=12, keep=0.6)
        near = [c for c in cands if math.hypot(c['pose'][0] - pose[0], c['pose'][1] - pose[1]) < 1.0]
        if not near:
            return
        best = max(near, key=lambda c: c['inlier'])
        if best['inlier'] > max(0.75, inl + 0.2):
            self.get_logger().warn('위치 잃음 의심 (벽 맞음 %.2f) -> 그 자리 스캔으로 다시 맞춤 %s (맞음 %.2f)' % (inl, best['pose'], best['inlier']))
            self._initialpose(best['pose'], 0.03, math.radians(2.0))
            self.state['recovered'] = self.state.get('recovered', 0) + 1
            self._publish_state()

    # ---------------------------------------------------------------- 실패하면 조금 움직이기
    def _move_a_bit(self):
        """앞 30 cm (± 15도 폭) 가 0.6 m 넘게 비었으면 30 cm 앞으로, 아니면 90도 돌기."""
        m = self.scan
        if m is None:
            return
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        front = (np.abs(a) < math.radians(20)) & np.isfinite(r) & (r > 0.05)
        clear = float(np.min(r[front])) if np.any(front) else 0.0
        if clear > 0.6:
            o0 = self.lookup('odom', self.p('base_frame'))
            t_lim = self.now() + 4.0
            while self.now() < t_lim:
                o = self.lookup('odom', self.p('base_frame'))
                if math.hypot(o[0] - o0[0], o[1] - o0[1]) >= 0.3:
                    break
                self.cmd(0.12, 0.0)
                self._wait_tick()
            self.cmd(0, 0)
        else:
            self._turn(math.radians(90))
        self.sleep(0.3)


def main():
    rclpy.init()
    n = GlobalLocalizer()
    # 11/18 (3): 다중 스레드 실행기는 /tf·/clock 처리에 CPU 한 개를 다 썼다 (시험 2개 동시 실행 때 100 %). 위치 찾기는 따로 스레드라 단일로 충분
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    n.cmd(0, 0)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
