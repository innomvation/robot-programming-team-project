#!/usr/bin/env python3
"""물체 지도 ROS 2 노드 (11/18, 시뮬·실물 같은 노드): 식탁·식기함 자세를 라이다 + 본체 깊이로 재고, 옮겨졌으면 지도를 갱신한다.

받기: /scan (라이다), /camera/depth/image_raw + /camera/depth/camera_info (본체 Orbbec, use_depth), TF map->laser_link,
      map->camera_color_optical_frame (AMCL + EKF), /localize/state (위치 찾기가 끝난 뒤에만 잰다), /odom (빨리 돌 때는 안 잼).
내기: /semantic_map/objects (std_msgs/String JSON, 마지막 값 유지: {models, objects, events}),
      /semantic_map/markers (visualization_msgs/MarkerArray, RViz: 판·다리·이름·확신도. 갱신된 물체는 주황),
      /semantic_map/observations (String JSON, 측정 하나마다: 평가용).
파일: objects_file 에서 불러오고, 갱신될 때마다 save_file 에 저장 (yaml). 다음 실행은 save_file 이 있으면 그것부터.
계산: semmap_core.py (모양 맞추기, 갱신 규칙 5 cm·5도·3번 연속).
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'localize'))
import semmap_core as C  # noqa: E402
import global_match as G  # noqa: E402

LATCH = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def tf_to_mat(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
    return M


class SemanticMap(Node):
    def __init__(self):
        super().__init__('semantic_map')
        P = self.declare_parameter
        P('objects_file', '')
        P('save_file', os.path.expanduser('~/.ros/ts_semmap/objects.yaml'))
        P('load_saved', True)
        P('map_yaml', '')               # 정적 지도 (벽 근처 점 빼기)
        P('use_lidar', True)
        P('use_depth', True)
        P('rate', 2.0)
        P('max_range', 2.5)             # 물체 가운데까지 이보다 멀면 안 잼 (방향 오차 1도 -> 2.5 m 에서 4.4 cm)
        P('wait_localized', True)
        P('max_w', 0.35)                # (still_only=False 일 때) rad/s 넘게 돌면 안 잼
        P('still_only', True)           # 멈춰 있을 때만 잼: AMCL 의 map->odom 이 0.3 s 앞 시각으로 찍혀 움직이는 중에는 측정 시각 자세가 늦게 따라옴
        P('still_s', 0.6)               # 이만큼 멈춰 있은 뒤부터 (|v| < 0.02 m/s, |w| < 0.05 rad/s)
        P('settle_s', 1.5)              # 위치 찾기 수렴 뒤 이만큼 기다렸다가 (AMCL 이 자리 잡을 때까지)
        P('pos_tol', 0.05)
        P('yaw_tol_deg', 5.0)
        P('n_confirm', 3)
        P('discover', True)
        P('obs_log', '')                # 측정 기록 파일 (json 줄, 평가·디버그용). 비우면 안 씀
        P('min_wall_fit', 0.65)         # 지금 스캔 점 중 벽 5 cm 안 비율이 이보다 낮으면 위치 추정이 틀렸다고 보고 안 잼
        P('base_height', 0.145)         # base_link 이 바닥에서 몇 m 위인가 (map 은 base_link 높이 평면). 시뮬 LIMO 몸 기준점 0.145, 실물 확인 필요
        P('laser_frame', 'laser_link')
        P('camera_frame', 'camera_color_optical_frame')
        P('use_color', True)            # 치마 식탁 확인: 라이다로 맞춘 옆면을 본체 컬러 화면에 비춰 어두운지(검은 판) 본다 (rpt-demo 직선 자리 확인과 같은 생각)
        P('dark_max', 90)               # 검은 판 밝기 (회색 0~255). 실물 데모 설정과 같음 (확인 필요)
        P('dark_check_h', 0.08)         # 옆면을 비출 높이 (바닥 위 m)
        P('dark_min_frac', 0.6)         # 화면 안 비춘 점 중 이 비율 이상 어두워야 식탁
        self.p = lambda n: self.get_parameter(n).value
        data = None
        sf = self.p('save_file')
        if self.p('load_saved') and sf and os.path.exists(sf):
            data = yaml.safe_load(open(sf))
            self.get_logger().info('저장된 물체 지도 불러옴: %s' % sf)
        base = yaml.safe_load(open(self.p('objects_file')))
        if data is None:
            data = base
        else:
            data['models'] = base['models']     # 모양(크기·치마)은 늘 설정 파일 값. 저장된 지도에서는 자세만 (11/18: 식기함도 치마로 바뀜)
        self.om = C.ObjectMap(data, pos_tol=self.p('pos_tol'), yaw_tol=self.p('yaw_tol_deg'), n_confirm=self.p('n_confirm'))
        self.wall_dist = None
        if self.p('map_yaml'):
            self.gm = G.GlobalMatcher(G.load_map(self.p('map_yaml')))
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.pub_obj = self.create_publisher(String, '/semantic_map/objects', LATCH)
        self.pub_mk = self.create_publisher(MarkerArray, '/semantic_map/markers', LATCH)
        self.pub_obs = self.create_publisher(String, '/semantic_map/observations', 50)
        self.scan = None
        self.depth = None
        self.K = None
        self.loc_ok = not self.p('wait_localized')
        self.w = 0.0
        self.v = 0.0
        self.t_moving = 0.0
        self.t_odom = 0.0
        self.t_conv = -1e9
        if self.p('use_lidar'):
            self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        if self.p('use_depth'):
            self.create_subscription(Image, '/camera/depth/image_raw', lambda m: setattr(self, 'depth', m), 2)
            self.create_subscription(CameraInfo, '/camera/depth/camera_info', self._on_info, 2)
        self.create_subscription(String, '/localize/state', self._on_loc, LATCH)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(String, '/semantic_map/reset', self._on_reset, 10)
        # 찾기 모드 (11/18 (3)): 기대 자리에 없을 때 실행기가 이름을 보낸다 -> 그 물체는 사전 위치 제한 없이(방 전체) 잰다. 빈 문자열 = 끔
        self.search = set()
        self.create_subscription(String, '/semantic_map/search', self._on_search, 10)
        self.color = None
        if self.p('use_color'):
            self.create_subscription(Image, '/camera/color/image_raw', lambda m: setattr(self, 'color', m), 2)
        self.last_scan_stamp = None
        self.last_depth_stamp = None
        self.create_timer(1.0 / self.p('rate'), self.step)
        self.create_timer(1.0, self.publish)
        self.diag = {'steps': 0, 'skip_loc': 0, 'skip_w': 0, 'no_robot': 0, 'scan_tf': 0, 'depth_tf': 0, 'meas': 0, 'good': 0, 'slow': 0}
        self.create_timer(10.0, lambda: self.get_logger().info('상태 %s' % self.diag))
        self.publish()

    # ---------------------------------------------------------------- 받기
    def _on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def _on_loc(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        ok = s.get('state') == 'converged' or not self.p('wait_localized')
        if ok and not self.loc_ok:
            self.t_conv = self.now()
        if ok != self.loc_ok:
            self.get_logger().info('위치 찾기 상태 %s -> 잼 %s' % (s.get('state'), '켬' if ok else '끔'))
        self.loc_ok = ok

    def _on_odom(self, m):
        # 멈춤 판단은 메시지 시각으로 (콜백이 늦게 돌면 '지금 시각' 으로는 움직인 때가 늦게 찍혀 오래된 영상을 멈춘 뒤 것으로 착각함)
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.w = m.twist.twist.angular.z
        self.v = m.twist.twist.linear.x
        self.t_odom = max(self.t_odom, ts)
        if abs(self.v) > 0.02 or abs(self.w) > 0.05:
            self.t_moving = max(self.t_moving, ts)

    def _on_search(self, m):
        self.search = set(n for n in m.data.split(',') if n) if m.data else set()
        self.get_logger().info('찾기 모드: %s' % (sorted(self.search) or '끔'))

    def _exclude_mask(self, P, name):
        """찾기 모드: 다른 물체(저장 자세)에 속한 점 = 치마 둘레 6 cm 안 또는 다리 8 cm 안 -> True."""
        ex = np.zeros(len(P), bool)
        for n, o in self.om.objects.items():
            if n == name or len(P) == 0:
                continue
            m = self.om.models[o['model']]
            pr = self.om.prior(n)
            if m.get('skirt'):
                ex |= C.rect_boundary_dist(C.to_local(P, pr), m['size'][0] / 2, m['size'][1] / 2) < 0.06
            legs = C.to_world(C.model_legs(m), pr)
            ex |= np.min(np.linalg.norm(P[:, None, :] - legs[None], axis=2), axis=1) < 0.08
        return ex

    def _try_join(self, name, prior, P, robot, all_pts):
        """name 식탁에 다른 식탁을 붙였는지: 붙인 모델을 name 의 긴 축 양쪽(±32.5 cm)에 맞춰 보고, 같은 쪽이 2 번 연속 맞으면
        두 반쪽을 식탁 둘로 등록한다 (식기함에서 가까운 반쪽이 작은 번호, pair 표시). 반환: 지도를 바꿨으면 True."""
        mp = self.om.models['table_pair']
        half = mp['size'][0] / 4
        best = None
        for sx in (-1, 1):
            c = C.to_world(np.array([[sx * half, 0.0]]), prior)[0]
            fp = C.fit_skirt(mp, (c[0], c[1], prior[2]), P, robot[:2], gate=0.25, pts_all=all_pts)
            if fp is not None and C.good_skirt(fp) and max([v[2] - v[1] for k, v in fp['faces'].items() if k[1] == 'y'] or [0.0]) >= 0.9:
                if best is None or fp['score'] > best[1]['score']:
                    best = (sx, fp)
        if best is None:
            self.join_pending = None
            return False
        sx, fp = best
        prev = getattr(self, 'join_pending', None)
        if not prev or prev[0] != name or np.linalg.norm(np.array(prev[1][:2]) - fp['pose'][:2]) > 0.05:
            self.join_pending = (name, tuple(fp['pose']))
            return False
        self.join_pending = None
        halves = [C.to_world(np.array([[s_ * half, 0.0]]), fp['pose'])[0] for s_ in (-1, 1)]
        tables = sorted(n for n, o in self.om.objects.items() if o['model'] == 'table')
        other = [n for n in tables if n != name]
        if not other:
            return False
        hp = self.om.prior('holder') if 'holder' in self.om.objects else (0.0, 0.0, 0.0)
        halves.sort(key=lambda q: math.hypot(q[0] - hp[0], q[1] - hp[1]))     # 식기함에서 가까운 반쪽 = 작은 번호
        names = sorted([name, other[0]])
        th = math.degrees(fp['pose'][2])
        for nm, q in zip(names, halves):
            o = self.om.objects[nm]
            o['pose'] = [round(float(q[0]), 4), round(float(q[1]), 4), round(th, 2)]
            o['updated_at'] = self.now()
            o['confidence'] = 0.8
        self.om.objects[names[0]]['pair'], self.om.objects[names[1]]['pair'] = names[1], names[0]
        self.get_logger().info('붙인 식탁 찾음: %s + %s (130 x 61) -> 지도 갱신 %s' % (names[0], names[1], [self.om.objects[n]['pose'] for n in names]))
        self.pub_obs.publish(String(data=json.dumps({'t': round(self.now(), 3), 'name': names[0], 'good': True, 'pair': True, 'result': 'update',
                                                      'pose': self.om.objects[names[0]]['pose']})))
        return True

    def dark_check(self, pose, model, M_cam):
        """맞춘 식탁 옆면(보이는 쪽)을 컬러 화면에 비춰 어두운 점 비율. 반환 (화면 안 점 수, 어두운 수) 또는 None (영상 없음)."""
        c = self.color
        if c is None or self.K is None or M_cam is None:
            return None
        ch = len(c.data) // (c.width * c.height)
        img = np.frombuffer(bytes(c.data), np.uint8).reshape(c.height, c.width, ch)[..., :3]
        gray = img.astype(np.float32).mean(axis=2)
        hx, hy = model['size'][0] / 2, model['size'][1] / 2
        loc = []
        for t in np.linspace(-0.8, 0.8, 9):
            loc += [(hx, t * hy), (-hx, t * hy), (t * hx, hy), (t * hx, -hy)]
        W = C.to_world(np.array(loc), pose)
        z = self.p('dark_check_h') - self.p('base_height')
        Pw = np.c_[W, np.full(len(W), z), np.ones(len(W))]
        Pc = (np.linalg.inv(M_cam) @ Pw.T).T[:, :3]
        cam = M_cam[:2, 3]
        n_in = n_dark = 0
        for k, q in enumerate(Pc):
            if q[2] < 0.3 or q[2] > 3.0:
                continue
            # 보이는 쪽 변만 (판 가운데보다 카메라에 가까운 점)
            if np.linalg.norm(W[k] - cam) > np.linalg.norm(np.array(pose[:2]) - cam):
                continue
            u = self.K[0, 0] * q[0] / q[2] + self.K[0, 2]
            v = self.K[1, 1] * q[1] / q[2] + self.K[1, 2]
            if 3 <= u < c.width - 3 and 3 <= v < c.height - 3:
                n_in += 1
                n_dark += float(np.median(gray[int(v) - 2:int(v) + 3, int(u) - 2:int(u) + 3])) < self.p('dark_max')
        return n_in, n_dark

    def _on_reset(self, m):
        """시험용: 물체 지도를 objects_file 처음 값으로 되돌림 (또는 JSON 으로 받은 objects)."""
        if m.data:
            data = {'models': self.om.models, 'objects': json.loads(m.data)}
        else:
            data = yaml.safe_load(open(self.p('objects_file')))
        self.om = C.ObjectMap(data, pos_tol=self.p('pos_tol'), yaw_tol=self.p('yaw_tol_deg'), n_confirm=self.p('n_confirm'))
        self.publish()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def lookup_map(self, source, stamp):
        """지도 <- 센서 변환 (4x4) at 측정 시각. map->odom 은 가장 최근 값(AMCL 보정, 천천히 바뀜), odom->base_link 는 측정 시각 값(EKF 50 Hz),
        base_link->센서 는 가장 최근 값(몸에 고정).
        tf2 의 '가장 최근 공통 시각'으로 map->센서 를 한 번에 찾으면, AMCL 이 멈춰 있는 동안 오래된 시각으로 가서
        그때(돌던 중) 자세가 나왔다 (11/18 시험: 깊이 '다리' 가 로봇 둘레로 7~40도 돌아가 잘못 갱신)."""
        try:
            t1 = self.tf.lookup_transform('map', 'odom', rclpy.time.Time())
            t2 = self.tf.lookup_transform('odom', 'base_link', stamp, timeout=rclpy.duration.Duration(seconds=0.1))
            t3 = self.tf.lookup_transform('base_link', source, rclpy.time.Time())   # 몸에 붙은 센서 (카메라 TF 는 10 Hz 라 측정 시각 값이 없을 때가 많음)
        except Exception:
            return None
        return tf_to_mat(t1) @ tf_to_mat(t2) @ tf_to_mat(t3)

    # ---------------------------------------------------------------- 재기
    def _not_wall(self, P):
        if not hasattr(self, 'gm') or len(P) == 0:
            return np.ones(len(P), bool)
        g = self.gm
        H, W = g.dist.shape
        i = np.floor((P[:, 0] - g.ox) / g.res).astype(int)
        j = np.floor((P[:, 1] - g.oy) / g.res).astype(int)
        ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
        d = np.zeros(len(P))
        d[ok] = g.dist[j[ok], i[ok]]
        fr = np.zeros(len(P), bool)
        fr[ok] = g.m['free'][j[ok], i[ok]]          # 방 안 빈 곳만 (방 밖 점 = 시각이 어긋난 깊이 영상 등)
        return ok & fr & (d > 0.06)

    def step(self):
        self.diag['steps'] += 1
        if not self.loc_ok:
            self.diag['skip_loc'] += 1
            return
        now = self.now()
        if now - self.t_conv < self.p('settle_s'):
            self.diag['skip_loc'] += 1
            return
        if abs(self.w) > self.p('max_w') or (self.p('still_only') and self.t_odom - self.t_moving < self.p('still_s')):
            self.diag['skip_w'] += 1
            return
        t0 = time.time()
        legs_l = np.zeros((0, 2))
        legs_d = np.zeros((0, 2))
        edge = np.zeros((0, 2))
        robot = None
        src = []
        scan_pts = np.zeros((0, 2))
        all_pts = None
        m = self.scan
        stamp_s = lambda msg: msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # 멈춘 뒤에 찍혔고, 알고 있는 마지막 odom 보다 새것이 아닌 것만 (그 사이 움직였는지 모르므로)
        fresh = lambda msg: not self.p('still_only') or (self.t_moving + 0.2 < stamp_s(msg) <= self.t_odom + 0.05)
        if m is not None and m.header.stamp != self.last_scan_stamp and fresh(m):
            self.last_scan_stamp = m.header.stamp
            Ml = self.lookup_map(self.p('laser_frame'), rclpy.time.Time.from_msg(m.header.stamp))
            if Ml is None:
                self.diag['scan_tf'] += 1
            if Ml is not None:
                lp = (Ml[0, 3], Ml[1, 3], math.atan2(Ml[1, 0], Ml[0, 0]))
                robot = lp
                legs_l, scan_pts, _ = C.lidar_leg_centers(m.ranges, m.angle_min, m.angle_increment, lp, 0.031, max_range=self.p('max_range') + 0.6)
                # 위치 추정 확인: 벽에 맞는 점 비율 (11/18 시나리오에서 AMCL 이 잠깐 9 cm 틀린 사이에 식탁 2 를 9 cm 틀리게 갱신함)
                if hasattr(self, 'gm') and len(scan_pts):
                    near = np.linalg.norm(scan_pts - np.array(lp[:2]), axis=1) < 6.0
                    fit = self.gm.inlier_ratio(C.to_local(scan_pts[near], (lp[0], lp[1], 0.0)), (lp[0], lp[1], 0.0),
                                              objects=self.om.objects, models=self.om.models) if np.any(near) else 0.0
                    if fit < self.p('min_wall_fit'):
                        self.diag['skip_pose'] = self.diag.get('skip_pose', 0) + 1
                        return
                # 벽까지 포함한 모든 점 (치마 물체 '판을 뚫고 지나간 빔' 반대 증거용, semmap_core.see_through)
                rr_ = np.asarray(m.ranges, float)
                aa_ = m.angle_min + m.angle_increment * np.arange(len(rr_))
                ok_ = np.isfinite(rr_) & (rr_ > 0.05) & (rr_ < 6.0) & ~((rr_ < 0.25) & (np.abs(aa_) < math.radians(45)))
                all_pts = C.to_world(np.stack([rr_[ok_] * np.cos(aa_[ok_]), rr_[ok_] * np.sin(aa_[ok_])], axis=1), lp)
                scan_pts = scan_pts[self._not_wall(scan_pts)] if len(scan_pts) else scan_pts
                legs_l = legs_l[self._not_wall(legs_l)] if len(legs_l) else legs_l
                src.append('lidar')
        M_cam = None
        d = self.depth
        # 깊이는 더 엄격히: 1 s 넘게 멈춰 있고, 멈춘 뒤 0.5 s 지나 찍힌 영상만 (11/18 시험: 늦게 온 영상으로 방 밖 '다리' 가 생겨 잘못 갱신)
        fresh_d = lambda msg: not self.p('still_only') or (self.t_moving + 0.5 < stamp_s(msg) <= self.t_odom + 0.05 and self.t_odom - self.t_moving > 1.0)
        if d is not None and self.K is not None and d.header.stamp != self.last_depth_stamp and fresh_d(d):
            self.last_depth_stamp = d.header.stamp
            M = self.lookup_map(self.p('camera_frame'), rclpy.time.Time.from_msg(d.header.stamp))
            if M is None:
                self.diag['depth_tf'] += 1
            if M is not None:
                M_cam = M
                img = np.frombuffer(bytes(d.data), np.uint16).reshape(d.height, d.width).astype(np.float32) / 1000.0
                Q = C.depth_points(img, self.K, M, step=2)
                if len(Q):
                    Q[:, 2] += self.p('base_height')       # map z (base_link 평면 기준) -> 바닥 기준 높이
                Q = Q[self._not_wall(Q[:, :2])] if len(Q) else Q
                if len(Q):
                    legband = Q[(Q[:, 2] > 0.03) & (Q[:, 2] < 0.14)]
                    edge = Q[(Q[:, 2] > 0.143) & (Q[:, 2] < 0.166)][:, :2]
                    if len(edge) > 1500:
                        edge = edge[np.random.default_rng(0).choice(len(edge), 1500, replace=False)]
                    legs_d = C.depth_leg_centers(legband[:, :2], M[:2, 3], 0.031) if len(legband) else legs_d
                    if robot is None:
                        robot = (M[0, 3], M[1, 3], 0.0)
                src.append('depth')
        if robot is None:
            self.diag['no_robot'] += 1
            return
        legs = legs_l
        if len(legs_d):   # 라이다와 같은 다리(4 cm 안)는 라이다 값만
            keep = [p for p in legs_d if len(legs_l) == 0 or np.min(np.linalg.norm(legs_l - p, axis=1)) > 0.04]
            if keep:
                legs = np.vstack([legs_l, np.array(keep)]) if len(legs_l) else np.array(keep)
        t = self.now()
        changed = False
        if M_cam is None and self.color is not None and self.K is not None and self.p('use_color'):
            M_cam = self.lookup_map(self.p('camera_frame'), rclpy.time.Time.from_msg(self.color.header.stamp)) \
                if self.t_moving + 0.5 < stamp_s(self.color) <= self.t_odom + 0.05 else None
        for name, o in list(self.om.objects.items()):
            model = self.om.models[o['model']]
            prior = self.om.prior(name)
            mate = o.get('pair')
            if mate and mate in self.om.objects and 'table_pair' in self.om.models:
                # 붙인 식탁: 반쪽만 맞추면 옆면이 모서리 너머로 이어져(붙은 반쪽) 버려진다 -> 두 반쪽 가운데에 130 x 61 모델을 맞추고 반쪽 자세를 낸다
                if name > mate:
                    continue                      # 두 반쪽 중 한 번만 (작은 이름에서)
                pm = self.om.prior(mate)
                mid = ((prior[0] + pm[0]) / 2, (prior[1] + pm[1]) / 2, prior[2])
                if not len(scan_pts) or 'lidar' not in src:
                    continue
                near = np.linalg.norm(scan_pts - np.array(robot[:2]), axis=1) < self.p('max_range') + 1.0
                fp = C.fit_skirt(self.om.models['table_pair'], mid, scan_pts[near], robot[:2], pts_all=all_pts)
                if fp is None or not C.good_skirt(fp):
                    continue
                halves = [C.to_world(np.array([[sx * self.om.models['table_pair']['size'][0] / 4, 0.0]]), fp['pose'])[0] for sx in (-1, 1)]
                # 저장된 반쪽 자리와 가까운 쪽을 짝지음
                d0 = math.hypot(halves[0][0] - prior[0], halves[0][1] - prior[1])
                d1 = math.hypot(halves[1][0] - prior[0], halves[1][1] - prior[1])
                mine, other = (halves[0], halves[1]) if d0 <= d1 else (halves[1], halves[0])
                t = self.now()
                for nm, xy in ((name, mine), (mate, other)):
                    r = self.om.observe(nm, np.array([xy[0], xy[1], fp['pose'][2]]), t)
                    obs = {'t': round(t, 3), 'name': nm, 'src': src, 'good': True, 'pair': True, 'result': r,
                           'pose': [round(float(xy[0]), 4), round(float(xy[1]), 4), round(math.degrees(fp['pose'][2]), 2)]}
                    self.pub_obs.publish(String(data=json.dumps(obs)))
                    if r == 'update':
                        changed = True
                continue
            searching = name in self.search
            if not searching and math.hypot(prior[0] - robot[0], prior[1] - robot[1]) > self.p('max_range'):
                continue
            dark = None
            if model.get('skirt'):
                # 치마 식탁: 라이다 곧은 옆면·모서리 (다리는 안 보임, 검은 판이라 깊이도 안 나옴) + 컬러 화면 어두움 확인
                if not len(scan_pts) or 'lidar' not in src:
                    continue
                near = np.linalg.norm(scan_pts - np.array(robot[:2]), axis=1) < self.p('max_range') + 0.6
                P = scan_pts[near]
                f = C.fit_skirt(model, prior, P, robot[:2], global_search=searching,
                                exclude=self._exclude_mask(P, name) if searching else None, pts_all=all_pts)
                good = C.good_skirt(f)
                if (not good and f is not None and o['model'] == 'table' and not o.get('pair') and 'table_pair' in self.om.models
                        and f.get('overrun', 0) > 1):
                    # 식탁 옆면이 모서리 너머로 이어짐 = 옆에 다른 식탁을 붙였을 수 있다 -> 붙인 식탁(130 x 61)을 양쪽으로 맞춰 본다
                    if self._try_join(name, prior, P, robot, all_pts):
                        changed = True
                        continue
                if good and self.p('use_color'):
                    dark = self.dark_check(f['pose'], model, M_cam)
                    if dark is not None and dark[0] >= 3 and dark[1] < self.p('dark_min_frac') * dark[0]:
                        good = False       # 화면에 비춘 옆면이 어둡지 않음 -> 식탁 아님 (벽·다른 물건 직선)
                    if searching and (dark is None or dark[0] < 3):
                        good = False       # 찾기 모드(방 전체)는 컬러 화면으로도 확인될 때만 믿는다 (라이다 직선만으로는 엉뚱한 것이 맞을 수 있음)
            else:
                f = C.fit_object(model, prior, legs, edge if len(edge) else None, None, gate=6.0 if searching else 0.55)
                good = C.good_fit(f, model)
            obs = {'t': round(t, 3), 'name': name, 'src': src, 'good': bool(good), 'n_legs_l': int(len(legs_l)),
                   'n_legs_d': int(len(legs_d)), 'n_edge': int(len(edge)), 'robot': [round(v, 3) for v in robot],
                   'search': searching, 'dark': dark}
            if f is not None:
                obs.update({'pose': [round(float(f['pose'][0]), 4), round(float(f['pose'][1]), 4), round(math.degrees(f['pose'][2]), 2)],
                            'n_legs': f['n_legs'], 'rms': round(f['rms'], 4), 'edge_out': round(f['edge_out'], 3)})
                if f.get('kind') == 'skirt':
                    obs.update({'n_near': f['n_near'], 'inside': f['inside'], 'corner': f['corner'], 'full_face': f['full_face'],
                                'thru': f.get('thru'), 'overrun': f.get('overrun'), 'n_len': f.get('n_len'), 'bad_len': f.get('bad_len')})
            self.diag['meas'] += 1
            if good:
                self.diag['good'] += 1
                r = self.om.observe(name, f['pose'], t)
                obs['result'] = r
                if r == 'update':
                    changed = True
                    self.get_logger().info('물체 지도 갱신: %s -> %s' % (name, o['pose']))
            if self.p('obs_log'):
                obs['legs_l'] = [[round(float(a), 3), round(float(b), 3)] for a, b in legs_l]
                obs['legs_d'] = [[round(float(a), 3), round(float(b), 3)] for a, b in legs_d]
                obs['v'], obs['w'] = round(self.v, 3), round(self.w, 3)
                with open(self.p('obs_log'), 'a') as fo:
                    fo.write(json.dumps(obs) + '\n')
                obs.pop('legs_l')
                obs.pop('legs_d')
            self.pub_obs.publish(String(data=json.dumps(obs)))
        if self.p('discover') and len(legs) >= 3:
            known = [(o['model'], self.om.prior(n)) for n, o in self.om.objects.items()]
            for mname, pose in C.find_new_objects(legs, self.om.models, known):
                nm = self.om.observe_new(mname, pose, t)
                if nm:
                    changed = True
                    self.get_logger().info('새 물체 등록: %s %s' % (nm, self.om.objects[nm]['pose']))
        if changed:
            self.save()
            self.publish()
        dt = time.time() - t0
        if dt > 0.4:
            self.diag['slow'] += 1

    # ---------------------------------------------------------------- 내기·저장
    def save(self):
        sf = self.p('save_file')
        if not sf:
            return
        os.makedirs(os.path.dirname(sf), exist_ok=True)
        tmp = sf + '.tmp'
        with open(tmp, 'w') as f:
            yaml.safe_dump(self.om.data(), f, allow_unicode=True, sort_keys=False)
        os.replace(tmp, sf)

    def publish(self):
        d = self.om.data()
        d = dict(d)
        d['events'] = [list(e) for e in self.om.events]
        d['stamp'] = self.now()
        self.pub_obj.publish(String(data=json.dumps(d)))
        self.pub_mk.publish(self.markers())

    def markers(self):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        k = 0
        for name, o in self.om.objects.items():
            m = self.om.models[o['model']]
            x, y, yd = o['pose']
            th = math.radians(yd)
            q = (0.0, 0.0, math.sin(th / 2), math.cos(th / 2))
            upd = o.get('updated_at') is not None
            col = (1.0, 0.55, 0.0) if upd else (0.2, 0.6, 1.0)
            a = 0.35 + 0.5 * float(o.get('confidence', 0.5))
            top = float(m.get('top', 0.16))
            mk = Marker()
            mk.header.frame_id = 'map'
            mk.header.stamp = stamp
            mk.ns, mk.id, mk.type, mk.action = 'board', k, Marker.CUBE, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, top - 0.005
            mk.pose.orientation.z, mk.pose.orientation.w = q[2], q[3]
            mk.scale.x, mk.scale.y, mk.scale.z = m['size'][0], m['size'][1], 0.01
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = col[0], col[1], col[2], a
            ma.markers.append(mk)
            k += 1
            for lx, ly in m['legs']:
                lg = Marker()
                lg.header = mk.header
                lg.ns, lg.id, lg.type, lg.action = 'legs', k, Marker.CYLINDER, Marker.ADD
                lg.pose.position.x = x + math.cos(th) * lx - math.sin(th) * ly
                lg.pose.position.y = y + math.sin(th) * lx + math.cos(th) * ly
                lg.pose.position.z = (top - 0.01) / 2
                lg.pose.orientation.w = 1.0
                lg.scale.x = lg.scale.y = 2 * float(m.get('leg_r', 0.031))
                lg.scale.z = top - 0.01
                lg.color.r, lg.color.g, lg.color.b, lg.color.a = 0.9, 0.9, 0.9, 0.9
                ma.markers.append(lg)
                k += 1
            tx = Marker()
            tx.header = mk.header
            tx.ns, tx.id, tx.type, tx.action = 'label', k, Marker.TEXT_VIEW_FACING, Marker.ADD
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = x, y, top + 0.12
            tx.pose.orientation.w = 1.0
            tx.scale.z = 0.08
            tx.color.r = tx.color.g = tx.color.b = tx.color.a = 1.0
            tx.text = '%s (%.2f, %.2f, %.0f°) c%.1f%s' % (name, x, y, yd, float(o.get('confidence', 0.5)), ' 갱신' if upd else '')
            ma.markers.append(tx)
            k += 1
        return ma


def main():
    rclpy.init()
    n = SemanticMap()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
