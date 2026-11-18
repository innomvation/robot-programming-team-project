#!/usr/bin/env python3
"""11/18 (5) 가구 기준 위치 찾기 ROS 2 노드 (벽 없는 시연장용, SEMMAP_BACKEND=furniture). AMCL·벽 지도 대신 이 노드가 map->odom 을 낸다.

리드: 실제 시연장(강의실)에는 벽이 없다. 위치는 odom(EKF: 바퀴 + IMU) + 라이다로 본 식기함·식탁 치마 직사각형(변·모서리)을 표지물로 고친다.
가구 배치(/semantic_map/objects) = 지도. 계산은 furniture_loc.py.
  - 시작 (/localize/start): 제자리 한 바퀴 돌며 라이다를 odom 좌표로 모음 -> furniture_loc.localize (찾기 -> 후보 -> 지도 가구마다 다시 맞춰 확인).
    식기함 + 다른 가구 하나 이상이 확인되어야 믿는다 (직사각형·식탁 2개 대칭). 안 되면 가장 트인 쪽으로 0.7 m 가서 다시 (최대 max_attempts).
  - 그 뒤 (추적): 멈춰 있을 때 0.5 s 마다 가까운 가구(2.5 m 안)를 예측 자세 근처에서 다시 맞춰, 지금 map<-odom 과 12 cm·8도 안으로 맞는 것들로
    map<-odom 을 반쯤 당겨 고친다. 안 맞는 가구는 옮겨진 것으로 보고 빼고 (물체 지도 노드가 그 가구 자세를 갱신), 몇 번 안 맞았는지 상태에 적는다.
  - 상태: /localize/state (global_localizer 와 같은 꼴: state, t_start, pose, spread, match ...). 위치를 찾기 전에는 map->odom 을 0 으로 낸다
    (실행기 준비 확인용). 물체 지도 노드는 need_loc 이면 converged 전에는 재지 않는다.
"""
import json
import math
import os
import sys
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
import tf2_ros

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'semantic_map'))
sys.path.insert(0, os.path.join(HERE, '..'))
import furniture_loc as F  # noqa: E402
import track_map as TM  # noqa: E402
import semmap_core as C  # noqa: E402
import s2r as S2R  # noqa: E402

LATCH = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FurnitureLocalizer(Node):
    def __init__(self):
        super().__init__('furniture_localizer')
        P = self.declare_parameter
        P('cmd_vel_topic', '/diffdrive_controller/cmd_vel')
        P('cmd_vel_stamped', True)
        P('spin_speed', 0.6)
        P('max_attempts', 4)
        P('base_frame', 'base_link')
        P('lidar_x', 0.103)
        P('track_range', 2.5)
        P('track_gain', 0.5)
        P('track_aid', os.environ.get('SEMMAP_TRACK_AID', '0') == '1')   # 바닥 트랙 선 보조 (본체 카메라)
        P('discover', os.environ.get('SEMMAP_DISCOVER', '0') == '1')     # 11/19 완전 무작위 배치: 지도 없이 식기함 1 + 식탁 2 찾기
        P('camera_frame', 'camera_color_optical_frame')
        P('base_height', 0.145)        # base_link 바닥 위 높이 (시뮬, semantic_map_node 와 같음)
        self.p = lambda n: self.get_parameter(n).value
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.tfb = tf2_ros.TransformBroadcaster(self)
        Msg = TwistStamped if self.p('cmd_vel_stamped') else Twist
        self.pub_cmd = self.create_publisher(Msg, self.p('cmd_vel_topic'), 10)
        self.pub_state = self.create_publisher(String, '/localize/state', LATCH)
        self.scan = None
        self.scan_seq = 0
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.objects = None
        self.create_subscription(String, '/semantic_map/objects', self._on_objects, LATCH)
        self.create_subscription(String, '/localize/start', lambda m: self.start(m.data or 'furniture'), 10)
        self.T = (0.0, 0.0, 0.0)          # map <- odom
        self.converged = False
        self.provisional = False
        self.lock = threading.Lock()
        self.state = {'state': 'idle', 'method': 'furniture'}
        self.busy = False
        self.track = {'n_fix': 0, 'n_obs': 0, 'disagree': {}, 'last_fix': None}
        self.color, self.K = None, None
        self.track_stat = {'n_try': 0, 'n_fix': 0, 'last': None}
        self.t_furn_fix = -1e9
        if self.p('track_aid'):
            self.create_subscription(Image, '/camera/color/image_raw', lambda m: setattr(self, 'color', m), 2)
            self.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: setattr(self, 'K', np.array(m.k, float).reshape(3, 3)), 2)
            self.create_timer(0.5, self._track_lines)
        self.pub_reset = self.create_publisher(String, '/semantic_map/reset', 10)
        self.depth, self.Kd = None, None
        if self.p('discover'):
            self.create_subscription(Image, '/camera/depth/image_raw', lambda m: setattr(self, 'depth', m), 2)
            self.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: setattr(self, 'Kd', np.array(m.k, float).reshape(3, 3)), 2)
        self.create_timer(0.05, self._publish_tf)
        self.create_timer(0.2, self._track)        # 5 Hz: 움직이는 중에도 따라 고침
        self._publish_state()

    # ---------------------------------------------------------------- 받기·내기
    def _on_scan(self, m):
        self.scan = m
        self.scan_seq += 1

    def _on_objects(self, m):
        try:
            d = json.loads(m.data)
            self.objects = d
        except ValueError:
            pass

    def _publish_state(self):
        self.pub_state.publish(String(data=json.dumps(self.state)))

    def _set(self, **kw):
        if 'state' in kw and kw['state'] != self.state.get('state'):
            self.get_logger().info('상태 -> %s' % kw['state'])
        self.state.update(kw)
        self._publish_state()

    def _publish_tf(self):
        with self.lock:
            T = self.T
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + rclpy.duration.Duration(seconds=0.1)).to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x, t.transform.translation.y = float(T[0]), float(T[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(T[2] / 2), math.cos(T[2] / 2)
        self.tfb.sendTransform(t)

    # ---------------------------------------------------------------- 도구
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd(self, v, w):
        v, w = S2R.cmd_model(v, w)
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
        try:
            t = self.tf.lookup_transform(target, source, stamp if stamp is not None else rclpy.time.Time(),
                                         timeout=rclpy.duration.Duration(seconds=0.2))
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))

    def sleep(self, sec):
        t_end = self.now() + sec
        while self.now() < t_end and rclpy.ok():
            threading.Event().wait(0.01)

    def scan_base(self, m):
        """base_link 기준 점 + (같은 순서) 빔 거리·각. 앞 0.25 m·±45도 = 쥔 물건 (빼기)."""
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.12) & (r < 8.0) & ~((r < 0.25) & (np.abs(a) < math.radians(45)))
        return np.stack([self.p('lidar_x') + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)

    def free_rays_odom(self, m, o, reach=6.0):
        """되돌아오지 않은 빔(벽 없는 곳)의 끝을 reach 거리 점으로 (odom). 판 자리를 '뚫고 지나간' 반대 증거로만 쓴다."""
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        # LIMO 드라이버(시뮬·실물)는 안 돌아온 빔을 0 으로 낸다 (inf·최대 거리도 같이 봄). 0 이 너무 가까운 물체(0.1 m 안) 때문일 수도 있어
        # 양옆 빔도 비었거나 0.5 m 보다 멀 때만 '아무것도 안 맞음' 으로 본다
        r0 = np.where(np.isfinite(r), r, 0.0)
        empty = (r0 <= 0.0) | (r0 >= min(float(m.range_max), 30.0) - 1e-3)
        far = empty | (r0 > 0.5)
        nb = np.roll(far, 1) & np.roll(far, -1)
        no = empty & nb
        if not no.any():
            return np.zeros((0, 2))
        rr = np.full(int(no.sum()), reach)
        Pb = np.stack([self.p('lidar_x') + rr * np.cos(a[no]), rr * np.sin(a[no])], axis=1)
        return F.C.to_world(Pb, o)

    def scan_odom(self, m):
        """(odom 기준 점, odom 기준 라이다 위치) 또는 None (그 시각 TF 없음)."""
        o = self.lookup('odom', self.p('base_frame'), rclpy.time.Time.from_msg(m.header.stamp))
        if o is None:
            return None
        Pb = self.scan_base(m)
        Po = F.C.to_world(Pb, o) if len(Pb) else np.zeros((0, 2))
        s = F.compose(o, (self.p('lidar_x'), 0.0, 0.0))
        return Po, np.array(s[:2]), o

    def objmap(self):
        d = self.objects or {}
        return d.get('objects') or {}, d.get('models') or {}

    # ---------------------------------------------------------------- 시작: 한 바퀴 -> 맞추기
    def start(self, method):
        if self.busy:
            return
        self.busy = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        t0 = self.now()
        self.state = {'state': 'spinning', 'method': 'furniture', 'attempt': 0, 't_start': t0}
        self._publish_state()
        while self.objects is None and self.now() - t0 < 10:
            self.sleep(0.1)
        ok = False
        res = None
        if self.p('discover'):
            try:
                res = self._discover()
                ok = res is not None
            except Exception as e:  # noqa: BLE001
                self.get_logger().error('찾기 오류: %r' % e)
        try:
            for attempt in range(0 if self.p('discover') else int(self.p('max_attempts'))):
                self._set(state='spinning', attempt=attempt + 1)
                P, sensor, last = self._spin_collect()
                self._set(state='matching')
                objs, models = self.objmap()
                if len(P) >= 30 and objs:
                    res = F.localize(P, sensor, objs, models, pts_all=self.spin_all, sensors_all=self.spin_all_sensors)
                if os.environ.get('SEMMAP_FLOC_DUMP'):     # 디버그: 모은 점 저장 (furniture_loc 를 따로 시험)
                    np.savez(os.path.join(os.environ['SEMMAP_FLOC_DUMP'], 'spin_%d.npz' % attempt), P=P, sensor=sensor, sensors=self.spin_sensors,
                             all=self.spin_all, all_sensors=self.spin_all_sensors,
                             objects=json.dumps(objs), models=json.dumps(models))
                dets = F.detect_rects(P, sensor, models, pts_all=self.spin_all, sensors_all=self.spin_all_sensors) if res is None and len(P) >= 30 and models else []
                self.get_logger().info('시도 %d: 점 %d, 찾은 직사각형 %s -> %s' % (attempt + 1, len(P),
                                       [(d[0], [round(v, 2) for v in d[1][:2]]) for d in dets], 'ok' if res else '안 됨'))
                if res is not None:
                    self.provisional = bool(res.get('provisional'))
                    with self.lock:
                        self.T = tuple(res['T'])
                    self.converged = True
                    ok = True
                    break
                self._set(state='recovering', info='식기함 + 가구 하나가 안 보임 -> 보이는 가구 옆으로 돌아가 다시')
                self._move_open(last, dets, sensor)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('위치 찾기 오류: %r' % e)
        self.cmd(0, 0)
        o = self.lookup('odom', self.p('base_frame'))
        pose = None
        if ok and o is not None:
            q = F.compose(self.T, o)
            pose = [round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)]
        match = None if res is None else {k: res.get(k) for k in ('n', 'verified', 'anchor', 'moved', 'relative', 'n_dets', 'n_cands', 'provisional', 'holder_unseen',
                                                                 'discovered', 'holder_side', 'side_counts', 'attempts', 'mode', 'pair')}
        self._set(state='converged' if ok else 'failed', t_end=self.now(), duration=round(self.now() - t0, 2), pose=pose,
                  spread=[0.0, 0.0], match=match)
        self.get_logger().info('가구 기준 위치 찾기 %s (%.1f s): %s %s' % (self.state['state'], self.now() - t0, pose, match))
        self.busy = False

    # ---------------------------------------------------------------- 11/19 지도 없이 찾기
    def _discover(self):
        """제자리 한 바퀴씩 돌며 직사각형을 자리별로 모아 식기함 1 + 식탁 2 가 모이면 끝 (못 모으면 보인 가구 옆으로 옮겨 다시).
        식기함 방향(직사각형이라 180도 모름)은 본체 깊이로 수저통의 수저(바닥 0.28~0.42 m)가 어느 쪽에 있는지 보고 정한다.
        지도 원점 = 식기함 (배치 자세에 둠). 식탁 번호 = 식기함에서 가까운 것이 1번. 물체 지도를 이 값으로 바꿔 넣는다."""
        objs, models = self.objmap()
        found, a = [], None
        n_try = int(self.p('max_attempts')) + 3
        for attempt in range(n_try):
            self._set(state='spinning', attempt=attempt + 1)
            P, sensor, last = self._spin_collect()
            self._set(state='matching')
            dets = F.detect_rects(P, sensor, models, pts_all=self.spin_all, sensors_all=self.spin_all_sensors) if len(P) >= 30 else []
            # 가구는 4 x 5 m 구역 안이고 로봇도 그 안·둘레를 다닌다 -> 5 m 넘게 떨어진 직사각형은 구역 밖 것(책상·사람 자국 등)으로 버림
            dets = [d for d in dets if math.hypot(d[1][0] - sensor[0], d[1][1] - sensor[1]) < 5.0]
            if os.environ.get('SEMMAP_FLOC_DUMP'):
                np.savez(os.path.join(os.environ['SEMMAP_FLOC_DUMP'], 'disc_%d.npz' % attempt), P=P, sensor=sensor, all=self.spin_all,
                         all_sensors=self.spin_all_sensors, models=json.dumps(models))
            if attempt == 0 and objs:
                # 정해진 지도(식기함·식탁 1·2 자리·번호)를 먼저 맞춘다. 맞으면 그대로 (옮겨진 가구는 상대 배치로 가려 물체 지도가 갱신).
                # 안 맞으면(배치가 지도와 많이 다름) 이 스캔부터 지도 없이 찾기로 이어 간다
                r0 = F.localize(P, sensor, objs, models, pts_all=self.spin_all, sensors_all=self.spin_all_sensors)
                if r0 is not None and r0.get('missing'):
                    # 지도 가구 중 그 자리가 비어 보이는 것이 있음 -> 옮겨졌다 (붙인 식탁 등). 지도 없이 찾기로 어디로 갔는지 찾는다
                    self.get_logger().info('정해진 지도 일부만 맞음, 지도 자리에 없음: %s -> 지도 없이 찾기' % r0['missing'])
                    r0 = None
                if r0 is not None:
                    self.provisional = bool(r0.get('provisional'))
                    with self.lock:
                        self.T = tuple(r0['T'])
                    self.converged = True
                    r0['mode'] = 'map'
                    r0['attempts'] = 1
                    self.get_logger().info('정해진 지도와 맞음 -> 지도 그대로 (옮겨진 것 %s)' % r0.get('moved'))
                    return r0
                self.get_logger().info('정해진 지도와 안 맞음 -> 지도 없이 찾기')
            F.merge_found(found, dets)
            a = F.assign(found)
            self.get_logger().info('찾기 %d: 자리 %s -> %s' % (attempt + 1, [(sorted(pl['cands']), [round(v, 2) for v in pl['xy']]) for pl in found],
                                                         '모임' if a else '모자람'))
            if a:
                break
            if attempt + 1 < n_try:
                self._set(state='recovering', info='식기함·식탁이 다 안 보임 -> 찾은 가구 쪽으로 가서 다시')
                self._explore(found, last, attempt)
        if not a:
            return None
        h = a['holder']
        side, cnt = self._holder_side(h)
        if side < 0:
            h = (h[0], h[1], C.wrap(h[2] + math.pi))
        hn = objs['holder']['pose']
        T = F.compose((hn[0], hn[1], math.radians(hn[2])), F.inverse(h))
        tabs = []
        pair_th = None
        if a.get('pair') is not None:      # 붙인 식탁: 두 반쪽은 같은 방향이어야 자리 1 이 같은 긴 변에 온다
            qp = F.compose(T, a['pair'])
            pair_th = min((C.wrap(qp[2] + k * math.pi) for k in (0, 1)), key=abs)
        for tp in a['tables']:
            q = F.compose(T, tp)
            th = pair_th if pair_th is not None else min((C.wrap(q[2] + k * math.pi) for k in (0, 1)), key=abs)     # 식탁은 180도 대칭 -> 0 에 가까운 쪽
            tabs.append((math.hypot(q[0] - hn[0], q[1] - hn[1]), (q[0], q[1], th)))
        tabs.sort()
        new = {}
        for n, o in objs.items():
            new[n] = dict(o)
        new['holder']['pose'] = [round(hn[0], 4), round(hn[1], 4), round(hn[2], 2)]
        for k, (_, q) in enumerate(tabs):
            nm = 'table%d' % (k + 1)
            if nm in new:
                new[nm]['pose'] = [round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)]
        for o in new.values():
            o['confidence'] = 0.9
            o.pop('pair', None)
        if a.get('pair') is not None and 'table1' in new and 'table2' in new:
            new['table1']['pair'], new['table2']['pair'] = 'table2', 'table1'   # 붙인 식탁 (번호는 작은 것 = 식기함에서 가까운 반쪽)
        self.pub_reset.publish(String(data=json.dumps(new)))
        with self.lock:
            self.T = T
        self.converged = True
        self.sleep(1.0)
        # relative: 지도 원점이 바닥(트랙)이 아니라 식기함 -> 트랙 선 보조는 안 씀 (선 자리를 가구 기준으로 먼저 익혀야 함, 아직 안 함)
        return {'T': T, 'n': 1 + len(tabs), 'verified': sorted(new), 'anchor': ['holder'], 'moved': [], 'relative': True, 'mode': 'discover',
                'pair': a.get('pair') is not None,
                'discovered': {n: new[n]['pose'] for n in new}, 'holder_side': side, 'side_counts': cnt, 'attempts': attempt + 1}

    def _explore(self, found, last, attempt):
        """가구는 모두 4 x 5 m 구역 안. 찾은 가구 무리 둘레를 돌며 본다: 무리 가운데에서 (가장 먼 찾은 가구 + 1.0 m) 떨어진 자리를
        지금 방향에서 90도씩 돌려 차례로 (가려진 뒤쪽·먼 가구가 보이게). 아무것도 못 찾았으면 가장 트인 쪽."""
        o = self.lookup('odom', self.p('base_frame'))
        if not found or o is None:
            return self._move_open(last)
        cx = float(np.mean([pl['xy'][0] for pl in found]))
        cy = float(np.mean([pl['xy'][1] for pl in found]))
        rad = max(math.hypot(pl['xy'][0] - cx, pl['xy'][1] - cy) for pl in found) + 1.0
        a0 = math.atan2(o[1] - cy, o[0] - cx)
        ang = a0 + math.radians(90) * (1 if attempt % 2 == 0 else -1) * ((attempt // 2) + 1)
        tx, ty = cx + rad * math.cos(ang), cy + rad * math.sin(ang)
        # 무리를 가로지르지 않게 둘레(지금 자리 -> 중간 자리 -> 목표)로: 중간 = 두 방향 사이 각
        mid = (a0 + ang) / 2
        legs = [(cx + rad * math.cos(mid), cy + rad * math.sin(mid)), (tx, ty)]
        for gx, gy in legs:
            o = self.lookup('odom', self.p('base_frame'))
            d = math.hypot(gx - o[0], gy - o[1])
            self._turn_to(math.atan2(gy - o[1], gx - o[0]))
            self._straight_safe(min(d, 2.5))
        self.get_logger().info('무리 둘레 보는 자리로 (각 %+.0f도, 반지름 %.2f m)' % (math.degrees(C.wrap(ang - a0)), rad))

    def _turn_to(self, want, t_lim=12.0):
        t_end = self.now() + t_lim
        while self.now() < t_end:
            o = self.lookup('odom', self.p('base_frame'))
            e = C.wrap(want - o[2])
            if abs(e) < math.radians(3):
                break
            self.cmd(0.0, math.copysign(max(S2R.W_MIN, min(0.6, abs(e) * 1.5)), e))
            threading.Event().wait(0.02)
        self.cmd(0, 0)

    def _holder_side(self, h):
        """식기함 쪽으로 돌아 본체 깊이를 보고 수저(높은 물건)가 기대 쪽(+1)인지 반대(-1)인지. 멀면(2.3 m 넘게) 다가가서 한 번 더."""
        import scenario_layout as LYT
        hc = (sum(LYT.HOLDER_X) / 2, 0.0)
        expect = [(o['holder_xy'][0] - hc[0], o['holder_xy'][1] - hc[1]) for n in ('chopsticks', 'spoon') for o in LYT.ITEMS[n][:1]]
        cnt = (0, 0)
        for step in range(2):
            o = self.lookup('odom', self.p('base_frame'))
            d = math.hypot(h[0] - o[0], h[1] - o[1])
            self._turn_to(math.atan2(h[1] - o[1], h[0] - o[0]))
            if d > 2.3 and step == 0:
                self._straight_safe(min(d - 1.6, 1.5))
                continue
            self.sleep(1.2)
            pts = self._depth_odom()
            if pts is None or not len(pts):
                self.get_logger().info('식기함 방향: 깊이 점 없음 (영상 %s, 내부값 %s)' % (self.depth is not None, self.Kd is not None))
                continue
            zf = pts[:, 2] + float(self.p('base_height'))          # 바닥 위 높이
            sel = (zf > 0.28) & (zf < 0.42)
            loc = F.C.to_local(pts[sel, :2], h)
            loc = loc[(np.abs(loc[:, 0]) < 0.32) & (np.abs(loc[:, 1]) < 0.22)]
            self.get_logger().info('식기함 방향: 깊이 점 %d, 높이 0.28~0.42 m %d, 식기함 위 %d (거리 %.2f m)' % (len(pts), int(sel.sum()), len(loc), d))
            side, a_, b_ = F.holder_side(loc, expect)
            cnt = (a_, b_)
            self.get_logger().info('식기함 방향: 수저 점 기대 쪽 %d, 반대 쪽 %d -> %s' % (a_, b_, {1: '그대로', -1: '180도 돌림', 0: '모름'}[side]))
            if side != 0:
                return side, cnt
        return 0, cnt

    def _straight_safe(self, dist, v=0.2):
        o1 = self.lookup('odom', self.p('base_frame'))
        t_end = self.now() + 15
        while self.now() < t_end:
            o = self.lookup('odom', self.p('base_frame'))
            if math.hypot(o[0] - o1[0], o[1] - o1[1]) >= dist:
                break
            sc = self.scan
            if sc is not None:
                rr = np.asarray(sc.ranges, float)
                aa = sc.angle_min + sc.angle_increment * np.arange(len(rr))
                fr = np.isfinite(rr) & (np.abs(aa) < math.radians(30)) & (rr > 0.12)
                if fr.any() and np.min(rr[fr]) < 0.45:
                    break
            self.cmd(v, 0.0)
            threading.Event().wait(0.02)
        self.cmd(0, 0)

    def _depth_odom(self):
        m = self.depth
        if m is None or self.Kd is None:
            return None
        try:
            t1 = self.tf.lookup_transform('odom', self.p('base_frame'), rclpy.time.Time.from_msg(m.header.stamp), timeout=rclpy.duration.Duration(seconds=0.2))
            t2 = self.tf.lookup_transform(self.p('base_frame'), self.p('camera_frame'), rclpy.time.Time())
        except Exception:
            return None
        R1, p1 = _quat_mat(t1)
        R2, p2 = _quat_mat(t2)
        M = np.eye(4)
        M[:3, :3] = R1 @ R2
        M[:3, 3] = R1 @ p2 + p1
        if m.encoding in ('16UC1', 'mono16'):
            img = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000.0
        else:
            img = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
        return F.C.depth_points(img, self.Kd, M, step=2, rmin=0.3, rmax=3.0)

    def _spin_collect(self):
        """제자리 한 바퀴 (odom 닫힌 고리). 반환 (odom 점, 가운데 라이다 위치, 마지막 스캔)."""
        o0 = None
        while o0 is None:
            o0 = self.lookup('odom', self.p('base_frame'))
            self.sleep(0.05)
        pts, sens, frees, fsens = [], [], [], []
        seq = self.scan_seq
        turned, prev = 0.0, o0[2]
        target = 2 * math.pi
        w = float(self.p('spin_speed'))
        t_lim = self.now() + target / w * 2.5 + 5.0
        last = None
        while turned < target and self.now() < t_lim:
            self.cmd(0.0, max(S2R.W_MIN, w * min(1.0, max(0.35, (target - turned) / 0.5))))
            threading.Event().wait(0.01)
            if self.scan_seq == seq:
                continue
            seq = self.scan_seq
            m = self.scan
            r = self.scan_odom(m)
            if r is None:
                continue
            Po, s, o = r
            turned += abs(C.wrap(o[2] - prev))
            prev = o[2]
            pts.append(Po)
            sens.append(np.repeat(s.reshape(1, 2), len(Po), axis=0))
            fr = self.free_rays_odom(m, o)
            frees.append(fr)
            fsens.append(np.repeat(s.reshape(1, 2), len(fr), axis=0))
            last = m
        self.cmd(0, 0)
        self.sleep(0.3)
        P = np.concatenate(pts) if pts else np.zeros((0, 2))
        SA = np.concatenate(sens) if sens else np.zeros((0, 2))       # 점마다 라이다 자리
        self.spin_sensors = SA
        # 반대 증거용: 맞은 점 + 안 돌아온 빔 끝, 점마다 라이다 자리
        FR = np.concatenate(frees) if frees else np.zeros((0, 2))
        self.spin_all = np.concatenate([P, FR]) if len(FR) else P
        self.spin_all_sensors = np.concatenate([SA, np.concatenate(fsens)]) if len(FR) else SA
        S = SA.mean(axis=0) if len(SA) else np.zeros(2)
        return P, S, last

    def _move_open(self, m, dets=(), sensor=None):
        """다시 볼 자리로 0.8 m. 가구가 하나라도 보였으면 그 가구 쪽 방향에서 ±70도(더 트인 쪽)로 옆걸음 -> 그 뒤에 가려진 가구가 보이게.
        아무것도 안 보였으면 가장 트인 쪽. 앞 0.4 m 안에 무엇이 있으면 멈춤 (사람·책상)."""
        if m is None:
            return
        o0 = self.lookup('odom', self.p('base_frame'))
        if o0 is None:
            return
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        r = np.where(np.isfinite(r), r, 8.0)

        def free(c_rel):
            sel = np.abs(np.arctan2(np.sin(a - c_rel), np.cos(a - c_rel))) < math.radians(15)
            return float(np.min(r[sel])) if sel.any() else 0.0
        cands = []
        if len(dets):
            near = min(dets, key=lambda d: math.hypot(d[1][0] - o0[0], d[1][1] - o0[1]))
            bear = math.atan2(near[1][1] - o0[1], near[1][0] - o0[0])
            cands = [C.wrap(bear + math.radians(70) - o0[2]), C.wrap(bear - math.radians(70) - o0[2])]
            cands = [c for c in cands if abs(c) < math.radians(105)] or cands
        if not cands:
            cands = list(np.radians(np.arange(-100, 101, 10)))
        ab = max(cands, key=free)
        best = free(ab)
        want = C.wrap(o0[2] + ab)
        t_end = self.now() + 10
        while self.now() < t_end:
            o = self.lookup('odom', self.p('base_frame'))
            e = C.wrap(want - o[2])
            if abs(e) < math.radians(3):
                break
            self.cmd(0.0, math.copysign(max(S2R.W_MIN, min(0.6, abs(e) * 1.5)), e))
            threading.Event().wait(0.02)
        self.cmd(0, 0)
        # 돈 뒤 새 스캔으로 앞(±15도) 빈 거리를 다시 잰다 (돌기 전에는 그 방향이 라이다 시야 밖일 수 있음)
        self.sleep(0.4)
        sc = self.scan
        if sc is not None:
            rr = np.asarray(sc.ranges, float)
            aa = sc.angle_min + sc.angle_increment * np.arange(len(rr))
            fr = np.isfinite(rr) & (np.abs(aa) < math.radians(15)) & (rr > 0.12)
            best = float(np.min(rr[fr])) if fr.any() else 8.0
        dist = min(0.8, max(0.0, best - 0.5))
        self.get_logger().info('다시 볼 자리로: 돌기 %.0f도, 앞 빈 거리 %.2f m -> %.2f m 감' % (math.degrees(ab), best, dist))
        o1 = self.lookup('odom', self.p('base_frame'))
        t_end = self.now() + 10
        while self.now() < t_end:
            o = self.lookup('odom', self.p('base_frame'))
            if math.hypot(o[0] - o1[0], o[1] - o1[1]) >= dist:
                break
            sc = self.scan
            if sc is not None:
                rr = np.asarray(sc.ranges, float)
                aa = sc.angle_min + sc.angle_increment * np.arange(len(rr))
                front = np.isfinite(rr) & (np.abs(aa) < math.radians(30)) & (rr > 0.25)
                if front.any() and np.min(rr[front]) < 0.4:
                    break
            self.cmd(0.2, 0.0)
            threading.Event().wait(0.02)
        self.cmd(0, 0)
        self.sleep(0.5)

    # ---------------------------------------------------------------- 추적
    def _track(self):
        if not self.converged or self.busy or self.scan is None:
            return
        m = self.scan
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        o_now = self.lookup('odom', self.p('base_frame'))
        o_then = self.lookup('odom', self.p('base_frame'), rclpy.time.Time.from_msg(m.header.stamp))
        if o_now is None or o_then is None or self.now() - st > 0.3:
            return
        # 움직이는 중에도 고친다 (점은 스캔 시각의 odom 자세로 옮김). 예전엔 멈췄을 때만 고쳐 긴 주행(0.8 m/s, 바퀴 미끄러짐 2~3 %)에서
        # 25 cm 까지 틀어졌다 (검증 시험). 다만 한 장 스캔(0.1 s) 동안 많이 움직이면 점이 번지므로 느릴 때만
        dt_ = max(1e-3, self.now() - st)
        if math.hypot(o_now[0] - o_then[0], o_now[1] - o_then[1]) / dt_ > 0.35 or abs(C.wrap(o_now[2] - o_then[2])) / dt_ > 0.6:
            return
        r = self.scan_odom(m)
        if r is None:
            return
        Po, s, o = r
        objs, models = self.objmap()
        with self.lock:
            T = self.T
        Ts = []
        for n, ob in objs.items():
            mdl = models.get(ob['model'], {})
            if not mdl.get('skirt'):
                continue
            op = (ob['pose'][0], ob['pose'][1], math.radians(ob['pose'][2]))
            mate = ob.get('pair')
            if mate and mate in objs and 'table_pair' in models:
                # 붙인 식탁: 반쪽은 옆면이 이어져 안 맞으므로 두 반쪽 가운데에 130 x 61 을 맞춘다 (한 번만)
                if n > mate:
                    continue
                om_ = objs[mate]['pose']
                op = ((op[0] + om_[0]) / 2, (op[1] + om_[1]) / 2, op[2])
                mdl = models['table_pair']
            pred = F.compose(F.inverse(T), op)
            if math.hypot(pred[0] - s[0], pred[1] - s[1]) > self.p('track_range'):
                continue
            dp = F.object_correction(mdl, pred, Po, s, pts_all=Po, gate=0.25)
            self.track['n_obs'] += 1
            if dp is None:
                continue
            s_best = min(F.sym_steps(mdl), key=lambda st_: abs(C.wrap(dp[2] + st_ - pred[2])))
            Ti = F.compose(op, F.inverse((dp[0], dp[1], C.wrap(dp[2] + s_best))))
            if self.provisional and ob['model'] == 'holder':
                # 임시 기준(식탁 하나)으로 시작했으면 식기함이 처음 보일 때 식기함 기준으로 다시 정한다 (어느 식탁이 옮겨졌는지 그때 알 수 있음)
                with self.lock:
                    self.T = Ti
                self.provisional = False
                self.get_logger().info('임시 기준 -> 식기함 기준으로 다시 정함: 차 %.1f cm %.1f도' % (
                    100 * math.hypot(Ti[0] - T[0], Ti[1] - T[1]), math.degrees(C.wrap(Ti[2] - T[2]))))
                self._set(reanchor=[round(Ti[0] - T[0], 4), round(Ti[1] - T[1], 4), round(math.degrees(C.wrap(Ti[2] - T[2])), 2)])
                return
            Ts.append((n, Ti))
        if not Ts:
            return
        # 맞춘 가구가 둘 이상이면 서로 맞는(6 cm·3도) 가장 큰 무리만 (옮겨진 가구가 위치를 끌고 가지 않게). 하나면 그것
        # (가구 맞추기 자체가 예측 자리 25 cm 안에서만 찾으므로 그 밖으로 끌려가지 않는다)
        group = []
        for n_, Ti_ in Ts:
            g_ = [(m_, Tj) for m_, Tj in Ts if math.hypot(Tj[0] - Ti_[0], Tj[1] - Ti_[1]) < 0.06 and abs(C.wrap(Tj[2] - Ti_[2])) < math.radians(3)]
            if len(g_) > len(group):
                group = g_
        if len(Ts) >= 2 and len(group) < 2:
            for n_, _ in Ts:
                self.track['disagree'][n_] = self.track['disagree'].get(n_, 0) + 1
            return                        # 서로 안 맞음 -> 어느 것이 옮겨졌는지 모름 -> 이번엔 안 고침
        for n_, _ in Ts:
            self.track['disagree'][n_] = 0 if any(n_ == m_ for m_, _ in group) else self.track['disagree'].get(n_, 0) + 1
        Ts = [Tj for _, Tj in group]
        th = math.atan2(sum(math.sin(t[2]) for t in Ts), sum(math.cos(t[2]) for t in Ts))
        Tm = (float(np.mean([t[0] for t in Ts])), float(np.mean([t[1] for t in Ts])), th)
        g = float(self.p('track_gain'))
        with self.lock:
            self.T = (T[0] + g * (Tm[0] - T[0]), T[1] + g * (Tm[1] - T[1]), C.wrap(T[2] + g * C.wrap(Tm[2] - T[2])))
        self.track['n_fix'] += 1
        self.t_furn_fix = self.now()
        self.track['last_fix'] = [round(Tm[0] - T[0], 4), round(Tm[1] - T[1], 4), round(math.degrees(C.wrap(Tm[2] - T[2])), 2)]
        if self.track['n_fix'] % 10 == 1:
            self._set(track=dict(self.track))


def _quat_mat(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])


def _seg_hits_rect(a, P, pose, hx, hy):
    """점 a 에서 각 점 P 까지 선분이 (pose, hx, hy) 사각형을 지나거나 끝점이 안에 있으면 True (점마다)."""
    A = F.C.to_local(np.asarray(a, float).reshape(1, 2), pose)[0]
    Q = F.C.to_local(P, pose)
    D = Q - A
    t0 = np.zeros(len(Q))
    t1 = np.ones(len(Q))
    for ax, h in ((0, hx), (1, hy)):
        d = D[:, ax]
        with np.errstate(divide='ignore', invalid='ignore'):
            ta = (-h - A[ax]) / d
            tb = (h - A[ax]) / d
        lo, hi = np.minimum(ta, tb), np.maximum(ta, tb)
        par = np.abs(d) < 1e-12
        inside = abs(A[ax]) < h
        lo = np.where(par, -np.inf if inside else np.inf, lo)
        hi = np.where(par, np.inf if inside else -np.inf, hi)
        t0 = np.maximum(t0, lo)
        t1 = np.minimum(t1, hi)
    return t0 <= t1


def _track_lines(self):
    """바닥 트랙 선 보조: 가구로 1.5 s 넘게 못 고쳤을 때, 본체 컬러 화면의 검은 화소를 바닥 평면에 비춰 지도로 옮기고,
    알고 있는 트랙 선(track_map) 옆 10 cm 띠 안 점으로 RANSAC 직선 -> 방향 차(선이 지도 축과 나란)와 옆 차를 구해 map<-odom 을 조금(0.3) 고친다.
    가구가 모두 따로 옮겨져 식기함 기준(상대) 지도일 때는 바닥 트랙과 지도 원점이 달라 쓰지 않는다."""
    if not self.converged or self.busy or self.color is None or self.K is None or (self.state.get('match') or {}).get('relative'):
        return
    if self.now() - self.t_furn_fix < 1.5:
        return
    m = self.color
    stamp = rclpy.time.Time.from_msg(m.header.stamp)
    o = self.lookup('odom', self.p('base_frame'), stamp)
    try:
        tc = self.tf.lookup_transform(self.p('base_frame'), self.p('camera_frame'), rclpy.time.Time())
    except Exception:
        return
    if o is None:
        return
    self.track_stat['n_try'] += 1
    ch = len(m.data) // (m.width * m.height)
    img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, ch)[::4, ::4, :3].astype(np.float32).mean(axis=2)
    vv, uu = np.nonzero(img < 70)
    if len(uu) < 20:
        return
    Kinv = np.linalg.inv(self.K)
    rays = (Kinv @ np.stack([uu * 4.0, vv * 4.0, np.ones(len(uu))])).T
    R, t = _quat_mat(tc)
    d = rays @ R.T
    zf = -float(self.p('base_height'))
    ok = d[:, 2] < -1e-3
    s_ = (zf - t[2]) / d[ok, 2]
    Pb = t[None, :2] + d[ok, :2] * s_[:, None]
    near = np.linalg.norm(Pb, axis=1) < 2.0
    Pb = Pb[near]
    if len(Pb) < 20:
        return
    with self.lock:
        T = self.T
    Pm = F.C.to_world(F.C.to_world(Pb, o), T)
    cx, cy = TM.CENTER
    inmat = (np.abs(Pm[:, 0] - cx) < TM.SIZE[0] / 2 + 0.05) & (np.abs(Pm[:, 1] - cy) < TM.SIZE[1] / 2 + 0.05)
    Pm = Pm[inmat]
    # 가구 그림자 빼기: 카메라에서 그 바닥 점까지 선이 가구 바닥 사각형(+5 cm)을 지나면 바닥이 아니다 (검은 치마 화소가 바닥에 비춰진 것).
    # 이것을 안 빼서 옮겨진 식탁의 치마 아래 끝(트랙 선과 7 cm)이 선으로 잡혀 map<-odom 을 30 cm 끌고 갔다 (11/19 시험 B1)
    cam = F.C.to_world(F.C.to_world(np.array([t[:2]]), o), T)[0]
    objs, models = self.objmap()
    keep = np.ones(len(Pm), bool)
    for ob in objs.values():
        mdl = models.get(ob['model'], {})
        if 'size' not in mdl:
            continue
        pose = (ob['pose'][0], ob['pose'][1], math.radians(ob['pose'][2]))
        keep &= ~_seg_hits_rect(cam, Pm, pose, mdl['size'][0] / 2 + 0.05, mdl['size'][1] / 2 + 0.05)
    Pm = Pm[keep]
    rng = np.random.default_rng(0)
    dyaws, shifts = [], []
    for x0, y0, x1, y1 in TM.lines():
        u = np.array([x1 - x0, y1 - y0], float)
        Ln = np.linalg.norm(u)
        u /= Ln
        n = np.array([-u[1], u[0]])
        rel = Pm - np.array([x0, y0])
        along, perp = rel @ u, rel @ n
        band = (np.abs(perp) < 0.10) & (along > -0.05) & (along < Ln + 0.05)
        Q = Pm[band]
        if len(Q) < 15:
            continue
        best = None
        for _ in range(60):
            i, j = rng.choice(len(Q), 2, replace=False)
            v = Q[j] - Q[i]
            if np.linalg.norm(v) < 0.1:
                continue
            nv = np.array([-v[1], v[0]]) / np.linalg.norm(v)
            inl = np.abs((Q - Q[i]) @ nv) < 0.015
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < 12:
            continue
        R_ = Q[best]
        c = R_.mean(axis=0)
        w, V = np.linalg.eigh(np.cov((R_ - c).T))
        ud = V[:, 1]
        ext = np.ptp((R_ - c) @ ud)
        if ext < 0.25:
            continue
        dyaw = math.atan2(ud[1], ud[0]) - math.atan2(u[1], u[0])
        dyaw = (dyaw + math.pi / 2) % math.pi - math.pi / 2          # 직선은 방향이 없음
        off = float((c - np.array([x0, y0])) @ n)
        if abs(dyaw) > math.radians(6) or abs(off) > 0.08:
            continue
        dyaws.append(dyaw)
        shifts.append(-off * n)
    if not dyaws:
        return
    g = 0.3
    dth = -g * float(np.median(dyaws))
    sh = g * np.mean(shifts, axis=0)
    rob = F.compose(T, o)
    with self.lock:
        # 로봇 자리를 중심으로 dth 돌리고 sh 만큼 옮김: T' = Tr(sh) Rot_rob(dth) T
        c_, s_r = math.cos(dth), math.sin(dth)
        x, y = T[0] - rob[0], T[1] - rob[1]
        self.T = (rob[0] + c_ * x - s_r * y + sh[0], rob[1] + s_r * x + c_ * y + sh[1], C.wrap(T[2] + dth))
    self.track_stat['n_fix'] += 1
    self.track_stat['last'] = [round(math.degrees(dth), 2), round(float(sh[0]), 4), round(float(sh[1]), 4), len(dyaws)]
    if self.track_stat['n_fix'] % 5 == 1:
        self._set(track_lines=dict(self.track_stat))


FurnitureLocalizer._track_lines = _track_lines


def main():
    rclpy.init()
    n = FurnitureLocalizer()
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
