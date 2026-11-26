#!/usr/bin/env python3
"""ts_localizer: LIMO 위치 추정 노드 (map->odom 을 내는 유일한 노드). 부팅 때부터 늘 켜 둔다.

REP-105: map->odom 은 위치 추정 부품이 낸다 (AMCL 과 같은 자리). 우리는 정적 지도·AMCL 이 없고, 등록한 가구(식기함·식탁)를
라이다 윤곽으로 다시 보고 위치를 고친다 (실행기 Runner.motion_track 과 같은 규칙을 이 노드로 꺼냄).

  python3 ts_localizer.py --config ~/ts_demo/config/demo_runner.yaml [--ros-args -p use_sim_time:=true]

들어오는 것
  /odometry/filtered        EKF (odom->base_link 자세)
  /scan                     가구 윤곽 판별 (geom_detect.detect)
  /initialpose              PoseWithCovarianceStamped (RViz '2D Pose Estimate', frame map). 사람이 위치를 맞춤 -> 바로 그 값
  /ts/localizer/correction  std_msgs/String JSON {x, y, yaw} = 실행기가 가구로 고친 map->odom (실행기가 돌 때)
  /ts/localizer/furniture   std_msgs/String JSON [{key, kind, center, yaw, dims, verified}] 실행기 등록 가구 (transient local)
  /ts/nav2/self_mask        std_msgs/String JSON 실행기 생존·상태 (active: 실행기가 주행 중이면 이 노드는 스스로 고치지 않음)
나가는 것
  /tf map->odom             20 Hz, AMCL 처럼 transform_tolerance 만큼 미래 시각 (Nav2 AMCL 문서 transform_tolerance)
  /ts/localizer/map_to_odom PoseStamped (frame map, pose = odom 원점의 map 좌표), 2 Hz + 바뀌면 바로 (앱용 작은 토픽, /tf 대신)
  /ts/localizer/state       std_msgs/String JSON {x, y, yaw, source, seq, ...} 2 Hz + 바뀌면 바로 (실행기가 사람이 맞춘 값을 따라감)
  /ts/nav2/furniture_map    OccupancyGrid (map 틀, transient local) 등록 가구 윤곽 -> Nav2 costmap furniture_layer
  /ts/localizer/furniture_markers  MarkerArray (map 틀) 1 Hz: 아는 가구(맵 + 실행기 등록) 상판·다리·이름. 실행기가 꺼져도 앱·RViz 에 보임.
                            ns 는 loc_furniture·loc_legs·loc_labels (실행기 /ts/demo/markers 의 furniture·legs·labels 와 안 겹침)

값이 튀지 않게: 내는 값(cur)은 목표값(target)으로 초당 max_rate_m·max_rate_deg 만큼만 다가간다. /initialpose 처럼 크게 바뀌면
(jump_m·jump_deg 넘게) 바로 바꾼다. Nav2 BT 는 1 Hz 로 길을 다시 계산하므로 (navigate_demo.xml RateController) 1 s 안에 새 길.

시작 값: 상태 파일(~/.config/ts_demo/localizer_state.yaml)이 restore_s 안에 저장됐고 odom 이 거의 그대로면 그 값 (이 노드만 다시 켬),
아니면 실행기와 같은 가정 = LIMO 가 출발 자리(poses.yaml 의 start)에 있다. 출발 자리 기록이 없으면 map = odom.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
SCRIPTS = os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(HERE, '..', 'config', 'demo_runner.yaml'))
    args, ros_args = ap.parse_known_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped, PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_ros import TransformBroadcaster
    from rclpy.duration import Duration

    import demo_runner as dr                       # 설정 읽기·가구 판별 규칙을 실행기와 같게 (geo_spec, sym_of, yaw_near, load_cfgs)
    import geom_detect as gd

    cfg, _ = dr.load_cfgs(argparse.Namespace(config=args.config))
    G = cfg.get('geom') or {}
    L = cfg.get('localizer') or {}
    spec = dr.geo_spec(cfg)
    learned = dr.load_yaml(os.path.expanduser(G.get('learned_path', '~/.config/ts_demo/furniture_geom.yaml')))
    for k_, v_ in (learned or {}).items():
        if k_ in spec and isinstance(v_, dict):
            spec[k_].update({kk: v_[kk] for kk in ('legs', 'size', 'board_z') if v_.get(kk)})
    state_path = os.path.expanduser(L.get('state_path', '~/.config/ts_demo/localizer_state.yaml'))

    rclpy.init(args=[sys.argv[0]] + ros_args)

    class Localizer(Node):
        def __init__(self):
            super().__init__('ts_localizer')
            self.rate_hz = float(self.declare_parameter('tf_rate_hz', float(L.get('tf_rate_hz', 20.0))).value)
            self.tol = float(self.declare_parameter('transform_tolerance', float(L.get('transform_tolerance', 0.2))).value)
            self.max_v = float(L.get('max_rate_m', 0.10))
            self.max_w = math.radians(float(L.get('max_rate_deg', 6.0)))
            self.jump_m, self.jump_w = float(L.get('jump_m', 0.30)), math.radians(float(L.get('jump_deg', 15.0)))
            self.lock = threading.Lock()
            self.odom = None                      # (x, y, yaw) odom->base_link
            self.odom_hist = []                   # [(시각, odom, |w|)] 최근 1 s
            self.scan = None
            self.target = self.cur = None         # map->odom (x, y, yaw)
            self.source, self.seq = 'none', 0
            self.runner = {'t': 0.0}
            self.last_corr_t = 0.0
            self.furn, self.furn_src = [], 'none'
            self._fmap_sig = None
            self._track_t = 0.0
            self._saved_t = 0.0
            self._last_pub = None
            self.tfb = TransformBroadcaster(self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.fmap_pub = self.create_publisher(OccupancyGrid, '/ts/nav2/furniture_map', latched)
            self.m2o_pub = self.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
            self.state_pub = self.create_publisher(String, '/ts/localizer/state', 10)
            self.mk_pub = self.create_publisher(MarkerArray, '/ts/localizer/furniture_markers', 10)
            # 가구 목록 (map 틀, JSON). BT 가 식기함 네 면·식탁 자리를 여기서 계산한다 (위치 추정과 같은 가구, 11/25)
            self.flist_pub = self.create_publisher(String, '/ts/localizer/furniture_list', latched)
            self._mk_n = 0
            self.create_timer(1.0, self._pub_markers)
            self.create_subscription(Odometry, cfg['pose_topic'], self._on_odom, 20)
            self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._on_initialpose, 10)
            self.create_subscription(String, '/ts/localizer/correction', self._on_correction, 20)
            self.create_subscription(String, '/ts/localizer/furniture', self._on_furniture, latched)
            self.create_subscription(String, '/ts/nav2/self_mask', self._on_mask, 10)
            # 11/26 실물: 가구로 위치 고치기(_slow -> _track, 파이썬 판별)가 부하에서 1~2 s 걸리면 한 스레드 실행기에서 _tick 이 그동안 못 돌아
            #   map->odom 이 1.8 s 늦어지고 Nav2 가 'extrapolation into the future' 로 목표를 버렸다. map->odom 발행은 따로 묶음(그룹)으로
            #   다른 스레드에서 돌린다 (MultiThreadedExecutor, 아래 main). 상태는 self.lock 으로 지킨다.
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            self.create_timer(1.0 / self.rate_hz, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
            self.create_timer(0.5, self._slow)          # 구독 콜백과 같은 기본 그룹 (odom_hist 등을 동시에 고치지 않게)
            self._load_map_furniture()
            self.get_logger().info('ts_localizer: map->odom %.0f Hz, 미래 시각 %.2f s, 가구 %d 개 (%s)' % (
                self.rate_hz, self.tol, len(self.furn), self.furn_src))

        # ---- 입력
        def _on_odom(self, m):
            p = m.pose.pose
            self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            self.odom_hist.append((t, self.odom, abs(m.twist.twist.angular.z)))   # 라이다 찍은 시각의 odom 을 찾으려고 (1 s)
            while self.odom_hist and t - self.odom_hist[0][0] > 1.0:
                self.odom_hist.pop(0)
            if self.target is None:
                self._init_pose()

        def _init_pose(self):
            o = self.odom
            st = dr.load_yaml(state_path) if os.path.exists(state_path) else {}
            restore_s = float(L.get('restore_s', 60.0))
            if st.get('map_odom') and time.time() - float(st.get('t', 0)) < restore_s and st.get('odom') \
                    and math.hypot(o[0] - st['odom'][0], o[1] - st['odom'][1]) < 0.5:
                self._set(tuple(st['map_odom']), 'restore', jump=True)
                return
            home = (dr.load_yaml(cfg['poses_path']).get('poses') or {}).get(cfg['start'])
            if home is not None:
                self._set(compose(tuple(home), inv(o)), 'start', jump=True)
                self.get_logger().info('시작: LIMO 가 출발 자리 %s 에 있다고 봄 (실행기와 같은 가정). 다르면 RViz 2D Pose Estimate' % cfg['start'])
            else:
                self._set((0.0, 0.0, 0.0), 'start', jump=True)
                self.get_logger().warn('출발 자리 %s 기록 없음 -> map = odom' % cfg['start'])

        def _on_initialpose(self, m):
            if self.odom is None:
                self.get_logger().warn('/initialpose 받음, 아직 odom 없음 -> 무시')
                return
            p = m.pose.pose
            P = (p.position.x, p.position.y, yaw_of(p.orientation))
            fr = (m.header.frame_id or 'map').lstrip('/')
            if fr == 'odom':
                P = compose(self.target or (0.0, 0.0, 0.0), P)
            elif fr != 'map':
                self.get_logger().warn('/initialpose frame %s 는 모름 (map 또는 odom) -> 무시' % fr)
                return
            self._set(compose(P, inv(self.odom)), 'initialpose', jump=True)
            self.get_logger().info('2D Pose Estimate: LIMO = (%.2f, %.2f, %.0f°) map' % (P[0], P[1], math.degrees(P[2])))

        def _on_correction(self, m):
            try:
                d = json.loads(m.data)
                a = (float(d['x']), float(d['y']), float(d['yaw']))
            except (ValueError, KeyError, TypeError):
                return
            self.last_corr_t = time.time()
            if self.target is not None and math.hypot(a[0] - self.target[0], a[1] - self.target[1]) < 1e-4 \
                    and abs(wrap(a[2] - self.target[2])) < 1e-5:
                return
            self._set(a, 'runner')

        def _on_furniture(self, m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            self.furn = [{'kind': f.get('kind'), 'center': [float(f['center'][0]), float(f['center'][1])], 'yaw': float(f['yaw']),
                          'dims': [float(x) for x in f['dims']], 'verified': bool(f.get('verified')), 'key': f.get('key'),
                          'number': f.get('number')}
                         for f in d if f.get('kind') in ('holder', 'table')]
            self.furn_src = 'runner'
            self._pub_fmap()

        def _on_mask(self, m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            d['t'] = time.time()
            self.runner = d

        def runner_active(self):
            """실행기가 주행 중(또는 방금 자세를 고침)이면 이 노드는 스스로 고치지 않는다 (쓰는 쪽을 하나로)."""
            r = self.runner
            alive = time.time() - r.get('t', 0.0) < 1.5
            return (alive and (r.get('active') or r.get('nav2_drive'))) or time.time() - self.last_corr_t < 5.0

        # ---- 맵 파일 가구 (실행기가 안 돌 때 위치 고치기에 씀)
        def _load_map_furniture(self):
            path = os.path.expanduser(G.get('map_path', '~/.config/ts_demo/map.yaml'))
            if not G.get('use_map', True) or not os.path.exists(path):
                self._pub_fmap()
                return
            m = dr.load_yaml(path)
            home = (dr.load_yaml(cfg['poses_path']).get('poses') or {}).get(cfg['start'])
            H = tuple(home) if home is not None else (0.0, 0.0, 0.0)
            out = []
            for f in m.get('furniture') or []:
                w = compose(H, (float(f['x']), float(f['y']), float(f['yaw'])))
                out.append({'kind': f['kind'], 'center': [w[0], w[1]], 'yaw': w[2], 'dims': [float(f['w']), float(f['h'])],
                            'verified': False, 'key': f.get('id'), 'number': f.get('number')})
            self.furn, self.furn_src = out, 'map ' + path
            self._pub_fmap()

        # ---- 값 바꾸기 (목표) / 내기 (지금 값)
        def _set(self, a, source, jump=False):
            with self.lock:
                a = (float(a[0]), float(a[1]), wrap(float(a[2])))
                big = self.cur is None or math.hypot(a[0] - self.cur[0], a[1] - self.cur[1]) > self.jump_m \
                    or abs(wrap(a[2] - self.cur[2])) > self.jump_w
                self.target = a
                if jump or big or self.cur is None:
                    self.cur = a
                self.source = source
                self.seq += 1
            self._pub_small(force=True)

        def _tick(self):
            if self.target is None:
                return
            dt = 1.0 / self.rate_hz
            with self.lock:
                c, t = self.cur, self.target
                dx, dy, dw = t[0] - c[0], t[1] - c[1], wrap(t[2] - c[2])
                d = math.hypot(dx, dy)
                s = min(1.0, self.max_v * dt / d) if d > 1e-9 else 1.0
                w = max(-self.max_w * dt, min(self.max_w * dt, dw))
                self.cur = (c[0] + dx * s, c[1] + dy * s, wrap(c[2] + w))
                cur = self.cur
            ts = TransformStamped()
            ts.header.stamp = (self.get_clock().now() + Duration(seconds=self.tol)).to_msg()
            ts.header.frame_id, ts.child_frame_id = 'map', 'odom'
            ts.transform.translation.x, ts.transform.translation.y = cur[0], cur[1]
            ts.transform.rotation.z, ts.transform.rotation.w = math.sin(cur[2] / 2), math.cos(cur[2] / 2)
            self.tfb.sendTransform(ts)
            if self._last_pub is None or math.hypot(cur[0] - self._last_pub[0], cur[1] - self._last_pub[1]) > 0.005 \
                    or abs(wrap(cur[2] - self._last_pub[2])) > math.radians(0.3):
                self._pub_small(force=True)

        def _pub_small(self, force=False):
            if self.cur is None:
                return
            cur, tgt = self.cur, self.target
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = cur[0], cur[1]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(cur[2] / 2), math.cos(cur[2] / 2)
            self.m2o_pub.publish(ps)
            self._last_pub = cur
            self.state_pub.publish(String(data=json.dumps({
                'x': round(tgt[0], 4), 'y': round(tgt[1], 4), 'yaw': round(tgt[2], 5), 'source': self.source, 'seq': self.seq,
                'cur': [round(cur[0], 4), round(cur[1], 4), round(cur[2], 5)], 'runner_active': bool(self.runner_active()),
                'furniture': len(self.furn), 'furniture_src': self.furn_src, 't': round(time.time(), 2)})))

        def _slow(self):
            self._pub_small()
            if self.target is not None and time.time() - self._saved_t > 5.0 and self.odom is not None:
                self._saved_t = time.time()
                try:
                    dr.save_yaml(state_path, {'map_odom': list(self.target), 'odom': list(self.odom), 't': time.time(),
                                              'source': self.source})
                except OSError as e:
                    self.get_logger().warn('상태 저장 실패: %s' % e, throttle_duration_sec=60.0)
            if not self.runner_active():
                try:
                    self._track()
                except Exception as e:  # noqa: BLE001  (판별 하나 실패는 노드를 안 멈춤)
                    self.get_logger().warn('가구 위치 맞추기 오류: %s' % e, throttle_duration_sec=30.0)

        # ---- 가구로 위치 고치기 (Runner.motion_track 과 같은 규칙: 길이를 그대로 잰 변·모서리·다리, 등록 위치 0.3 m·15° 안)
        def _track(self):
            m = self.scan
            if m is None or self.target is None or not self.furn or not self.odom_hist:
                return
            # 11/25: 라이다를 찍은 시각의 odom 을 쓰고, 도는 중에 찍은 장은 안 쓴다. 예전엔 가장 최근 odom 과 짝지었고 도는 중에도 고쳐,
            # 대기 자리에서 0.8 rad/s 로 돈 뒤 map->odom 방향이 2~3.5° 틀어졌다가 멈춘 뒤 3 s 에 걸쳐 돌아옴 (Webots: odom 방향은 IMU 라
            # 참값과 0.02° 안). 그 사이 시작한 도킹이 끝 방향 -3~-5°, 옆 5 cm 로 밀림
            ts = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            near = min(self.odom_hist, key=lambda h: abs(h[0] - ts))
            if abs(near[0] - ts) > 0.1 or max(h[2] for h in self.odom_hist if abs(h[0] - ts) < 0.15) > 0.3:   # 0.1 이면 MPPI 의 작은 회전에도 다 버려 한 판 내내 못 고침 (EP 61). 0.3 rad/s = 한 장 1.7°, 절반만 반영
                return
            o = near[1]
            r = np.asarray(m.ranges, np.float32)
            det = gd.detect(float(m.angle_min), float(m.angle_increment), r, cfg['lidar_x'], spec)
            P = compose(self.target, o)
            pairs = []
            for f in det['feats']:
                if f['how'] not in ('corner', 'side', 'legs') or not f['kind']:
                    continue
                for cd in f['ok']:
                    w = compose(P, (cd['center'][0], cd['center'][1], cd['yaw']))
                    best = None
                    for i, rg in enumerate(self.furn):
                        if rg['kind'] != cd['kind']:
                            continue
                        dd = math.hypot(w[0] - rg['center'][0], w[1] - rg['center'][1])
                        if best is None or dd < best[1]:
                            best = (i, dd)
                    if best is None or best[1] > 0.3 or any(q[0] == best[0] for q in pairs):
                        continue
                    rg = self.furn[best[0]]
                    yo = dr.yaw_near(w[2], rg['yaw'], dr.sym_of(cd['kind']))
                    if abs(yo - rg['yaw']) > math.radians(15):
                        continue
                    pairs.append((best[0], np.array(w[:2]), yo, rg))
            if not pairs:
                return
            if len(pairs) >= 2:
                import lidar_align as la
                t, th, _ = la.fit_rigid(np.array([q[1] for q in pairs]), np.array([q[3]['center'] for q in pairs], float))
                C = (float(t[0]), float(t[1]), float(th))
            else:
                _, c_, yo, rg = pairs[0]
                C = compose((rg['center'][0], rg['center'][1], rg['yaw']), inv((c_[0], c_[1], yo)))
            P2 = compose(C, P)
            dp, dw = math.hypot(P2[0] - P[0], P2[1] - P[1]), abs(wrap(P2[2] - P[2]))
            if dp > 0.3 or dw > math.radians(15):
                return
            # 가구 하나만 보이면 그 가구가 옮겨졌을 수도 있다: 확인된(실행기가 이번에 본) 가구이거나 고칠 양이 작을 때만
            if len(pairs) == 1 and not (pairs[0][3].get('verified') or (dp < 0.10 and dw < math.radians(5))):
                return
            Ph = (P[0] + 0.5 * (P2[0] - P[0]), P[1] + 0.5 * (P2[1] - P[1]), wrap(P[2] + 0.5 * wrap(P2[2] - P[2])))   # 한 장 잡음: 절반만
            if time.time() - self._track_t > 10.0 or dp > 0.02 or dw > math.radians(1):
                self.get_logger().info('가구 %d 개로 위치 고침: %.3f m, %.1f°' % (len(pairs), dp, math.degrees(dw)))
                self._track_t = time.time()
            self._set(compose(Ph, inv(o)), 'furniture')

        # ---- 아는 가구 -> RViz·앱 마커 (실행기 marker_items 와 같은 모양, map 틀, 1 Hz)
        def _pub_markers(self):
            fz = float(cfg.get('floor_z', -0.105))
            stamp = self.get_clock().now().to_msg()
            arr = MarkerArray()
            dl = Marker()
            dl.action = Marker.DELETEALL                # 가구가 줄면 예전 것이 남지 않게
            dl.header.frame_id = 'map'
            arr.markers.append(dl)

            def mk(ns, i, typ, x, y, z, yaw, sx, sy, sz, rgba, text=''):
                m = Marker()
                m.header.frame_id, m.header.stamp, m.ns, m.id, m.type, m.action = 'map', stamp, ns, i, typ, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
                m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
                m.color.r, m.color.g, m.color.b, m.color.a = [float(c) for c in rgba]
                m.text = text
                arr.markers.append(m)
            for i, f in enumerate(self.furn):
                ks = spec.get(f['kind']) or {}
                zb, zt = [float(x) for x in (ks.get('board_z') or (0.09, 0.162))]
                c, y = f['center'], f['yaw']
                rgb = (0.55, 0.35, 0.2) if f['kind'] == 'holder' else (0.5, 0.5, 0.5)
                mk('loc_furniture', i, Marker.CUBE, c[0], c[1], fz + (zb + zt) / 2, y, f['dims'][0], f['dims'][1], zt - zb,
                   rgb + (0.9 if f.get('verified') else 0.5,))
                legs = ks.get('legs')
                if legs:
                    for j, q in enumerate(dr.rect_corners(c, y, [float(legs[0]), float(legs[1])])):
                        mk('loc_legs', i * 4 + j, Marker.CYLINDER, q[0], q[1], fz + zb / 2, 0.0, 0.058, 0.058, zb, (1.0, 1.0, 1.0, 0.9))
                label = '식기함' if f['kind'] == 'holder' else '식탁%s' % (f.get('number') or '')
                label += '' if f.get('verified') else (' (맵)' if self.furn_src.startswith('map') else ' (확인 전)')
                mk('loc_labels', i, Marker.TEXT_VIEW_FACING, c[0], c[1], fz + zt + 0.12, 0.0, 0.0, 0.0, 0.08, (1.0, 1.0, 1.0, 1.0), label)
            self.mk_pub.publish(arr)

        # ---- 가구 윤곽 -> OccupancyGrid (nav2_client.publish_furniture 에서 옮김)
        def _pub_fmap(self):
            rects = [(np.asarray(f['center'], float), float(f['yaw']), f['dims']) for f in self.furn]
            sig = tuple((round(float(c[0]), 3), round(float(c[1]), 3), round(y, 3), tuple(dm)) for c, y, dm in rects)
            if sig == self._fmap_sig:
                return
            self._fmap_sig = sig
            self.flist_pub.publish(String(data=json.dumps(
                [{'kind': f['kind'], 'center': [float(f['center'][0]), float(f['center'][1])], 'yaw': float(f['yaw']),
                  'dims': [float(x) for x in f['dims']], 'number': f.get('number'), 'key': f.get('key')} for f in self.furn])))
            res = 0.05
            pad = float((cfg.get('nav') or {}).get('furniture_pad_m', 0.0))
            if rects:
                C = np.array([c for c, _, _ in rects], float)
                lo, hi = C.min(axis=0) - 1.5, C.max(axis=0) + 1.5
            else:
                lo, hi = np.array([-1.0, -1.0]), np.array([1.0, 1.0])
            nx, ny = int(math.ceil((hi[0] - lo[0]) / res)), int(math.ceil((hi[1] - lo[1]) / res))
            gx, gy = np.meshgrid(lo[0] + (np.arange(nx) + 0.5) * res, lo[1] + (np.arange(ny) + 0.5) * res)
            occ = np.zeros((ny, nx), bool)
            for c, y, dm in rects:
                dx, dy = gx - c[0], gy - c[1]
                lx, ly = np.cos(y) * dx + np.sin(y) * dy, -np.sin(y) * dx + np.cos(y) * dy
                occ |= (np.abs(lx) <= dm[0] / 2 + pad) & (np.abs(ly) <= dm[1] / 2 + pad)
            g = OccupancyGrid()
            g.header.frame_id = 'map'
            g.header.stamp = self.get_clock().now().to_msg()
            g.info.resolution = res
            g.info.width, g.info.height = nx, ny
            g.info.origin.position.x, g.info.origin.position.y = float(lo[0]), float(lo[1])
            g.info.origin.orientation.w = 1.0
            g.data = np.where(occ, 100, 0).astype(np.int8).ravel().tolist()
            self.fmap_pub.publish(g)

    node = Localizer()
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    ex = MultiThreadedExecutor(num_threads=3)     # map->odom (_tick) 이 가구 판별(_slow) 에 막히지 않게
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):    # Ctrl-C / SIGTERM (limo_jazzy.sh loc-down)
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
