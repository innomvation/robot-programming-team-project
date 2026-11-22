#!/usr/bin/env python3
"""실행기 <-> Nav2 연결 (설정 nav.backend: nav2 일 때만). 실행기는 목표 자세만 정하고, 길·장애물 피하기·막혔을 때 다른 길은 Nav2 가 한다.

표준 Nav2 구조 (11/19 밤, docs/setup/limo_demo_nav2.md 'ts_localizer'): map->odom·센서 다리·바퀴 문은 늘 켜 둔 노드가 맡는다.
  - nav2/ts_localizer.py : map->odom TF 를 내는 유일한 노드 (/initialpose, 가구로 위치 고치기, /ts/nav2/furniture_map).
  - nav2/ts_nav_bridge.py: /ts/nav2/scan·/ts/nav2/depth_points·footprint, /ts/nav2/cmd_vel -> /cmd_vel 문 (실행기가 안 돌 때).
실행기가 이 노드들에 주는 것 (LocLink, 모두 실행기가 이미 아는 것):
  - /ts/localizer/correction: 가구로 고친 anchor (= map->odom). 위치 추정 노드가 이 값을 낸다.
  - /ts/localizer/furniture: 등록 가구 (위치 추정 노드가 costmap 윤곽·위치 고치기에 씀).
  - /ts/nav2/self_mask: 쥔 물체 가림 각도·carry 여부·주행 중인지 (10 Hz, 생존 신호 겸).
  실행기는 /ts/localizer/state 의 사람이 맞춘 값(2D Pose Estimate)·혼자 고친 값을 자기 anchor 로 따라간다.
Nav2 가 실행기에 주는 것:
  - /ts/nav2/cmd_vel (collision_monitor 출력): 실행기 주행 고리(20 Hz)가 멈춤 요청·팔 busy·라이다 0.25 m 정지(가는 호를 따라)를 검사한 뒤
    io.send 로 /cmd_vel. Nav2 는 바퀴에 바로 보내지 않는다. 시간 기준 주행 없음 (명령은 0.3 s 넘게 오래되면 0).
  - NavigateToPose 결과: 성공 / 길 없음(ComputePathToPose 오류 2xx -> NoPath) / 막힘(FollowPath 1xx·복구 다 씀 -> Abort '막힘이 ...').
마지막 방향(final_yaw)과 평행 주차는 지금처럼 실행기가 odom·라이다 닫힌 고리로 한다.
"""
import math
import os
import sys
import threading

import numpy as np


def backend(cfg):
    return str(os.environ.get('TS_NAV_BACKEND') or (cfg.get('nav') or {}).get('backend') or 'legacy').lower()


def make_loc(rn):
    """위치 추정 노드와 실행기 anchor 를 잇는 LocLink (ROS 노드가 있을 때만: 실물 RosIO, 가짜 세상 FakeRosWorld). backend 와 상관없음."""
    node = getattr(rn.io, 'lo', None) or getattr(getattr(rn.io, 'ros', None), 'node', None)
    if node is None:
        return None
    link = getattr(rn.io, '_loc_link', None)
    if link is None:
        link = LocLink(node, rn.c)
        rn.io._loc_link = link
    link.bind(rn)
    return link


class LocLink:
    def __init__(self, node, cfg):
        import json as _json
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from std_msgs.msg import String
        self.J, self.S, self.c = _json, String, cfg
        self.rn = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.corr_pub = node.create_publisher(String, '/ts/localizer/correction', 10)
        self.furn_pub = node.create_publisher(String, '/ts/localizer/furniture', latched)
        self.mask_pub = node.create_publisher(String, '/ts/nav2/self_mask', 10)
        self.state, self.seen_seq, self.sent, self._fsig = None, None, None, None
        import time as _t
        self.T = _t
        node.create_subscription(String, '/ts/localizer/state', self._on_state, 10)
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def bind(self, rn):
        self.T = sys.modules[type(rn).__module__].time
        self._fsig = None
        self.sent = tuple(float(x) for x in rn.anchor)   # 처음 anchor (0,0,0) 를 노드에 밀어 넣지 않게: 실행기가 바꾼 값만 보낸다
        st = self.state
        self.seen_seq = st[1].get('seq') if st else None  # 실행기가 뜨기 전 값은 adopt() 로만 받는다
        self.rn = rn

    def _on_state(self, m):
        try:
            d = self.J.loads(m.data)
        except ValueError:
            return
        self.state = (self.T.time(), d)

    def fresh(self):
        """위치 추정 노드가 살아 있으면 그 map->odom (x, y, yaw), 아니면 None."""
        st = self.state
        if st is None or self.T.time() - st[0] > 2.0:
            return None
        return (float(st[1]['x']), float(st[1]['y']), float(st[1]['yaw']))

    def adopt(self):
        """실행기 시작 때: 위치 추정 노드 값을 실행기 anchor 로 (부팅부터 이어 온 위치)."""
        a = self.fresh()
        if a is None:
            return False
        self.rn.anchor = a
        self.sent = a
        self.seen_seq = self.state[1].get('seq')
        return True

    def _loop(self):
        k = 0
        while self.running:
            try:
                rn = self.rn
                if rn is not None:
                    st = self.state
                    if st is not None and st[1].get('seq') != self.seen_seq:
                        self.seen_seq = st[1].get('seq')
                        if st[1].get('source') in ('initialpose', 'furniture'):     # 사람이 맞춤 / 실행기가 쉴 때 노드가 혼자 고침
                            a = (float(st[1]['x']), float(st[1]['y']), float(st[1]['yaw']))
                            if self.sent is None or max(abs(a[0] - self.sent[0]), abs(a[1] - self.sent[1]), abs(a[2] - self.sent[2])) > 1e-4:
                                rn.anchor = a
                                self.sent = a
                                if st[1].get('source') == 'initialpose':
                                    rn.log('위치 추정 노드: 2D Pose Estimate 로 위치를 맞춤 -> anchor (%.2f, %.2f, %.0f°)' % (a[0], a[1], math.degrees(a[2])))
                    a = tuple(float(x) for x in rn.anchor)
                    if a != self.sent:
                        self.sent = a
                        self.corr_pub.publish(self.S(data=self.J.dumps({'x': a[0], 'y': a[1], 'yaw': a[2]})))
                    if k % 2 == 0:
                        nav = getattr(rn, 'nav2', None)
                        drive = bool(getattr(nav, 'driving', False))
                        self.mask_pub.publish(self.S(data=self.J.dumps({
                            'active': (rn.st or {}).get('state') == 'running' or bool(getattr(rn, 'driving', False)),
                            'nav2_drive': drive, 'carrying': bool(rn.carrying), 'carry_self_r': float(self.c.get('carry_self_r', 0.24)),
                            'carry_extra_m': float(self.c.get('carry_extra_m', 0.08)), 'lidar_mask': [list(map(float, q)) for q in rn.lidar_mask]})))
                    if k % 10 == 0:
                        self.push_furniture()
            except Exception as e:  # noqa: BLE001  (끝낼 때·메시지 하나 실패는 고리를 안 멈춤)
                if self.running and self.rn is not None and k % 100 == 0:
                    self.rn.log('  [위치 추정 연결] 오류: %s' % e)
            k += 1
            self.T.sleep(0.05)

    def push_furniture(self):
        """등록 가구 -> 위치 추정 노드 (바뀔 때만, transient local 이라 늦게 뜬 노드도 받음)."""
        rn = self.rn
        reg = rn.reg if (rn.geo_on() and rn.reg) else {}
        fl = [{'key': k, 'kind': v.get('kind', 'table' if k.startswith('table') else k), 'center': [float(v['center'][0]), float(v['center'][1])],
               'yaw': float(v['yaw']), 'dims': [float(x) for x in v['dims']], 'verified': bool(v.get('verified')),
               'number': v.get('number')} for k, v in sorted(reg.items())]
        sig = self.J.dumps(fl, sort_keys=True)
        if sig == self._fsig:
            return
        self._fsig = sig
        self.furn_pub.publish(self.S(data=sig))

    def close(self):
        self.running = False


def make(rn):
    """Runner 에 붙일 Nav2Link (backend 가 nav2 가 아니면 None). 실행(serve)마다 Runner 가 새로 생겨도 io 하나에 하나만."""
    if backend(rn.c) != 'nav2':
        return None
    link = getattr(rn.io, '_nav2_link', None)
    if link is None:
        node = getattr(rn.io, 'lo', None)
        if node is None:                          # 가짜 세상 (ROS 없는 FakeIO) -> 가짜 센서를 ROS 로 내는 다리
            import fake_ros_world
            rn.io.ros = fake_ros_world.FakeRosWorld(rn.io, rn.c)
            node = rn.io.ros.node
        link = Nav2Link(node, rn.io, rn.c)
        rn.io._nav2_link = link
    link.bind(rn)
    return link


class Nav2Link:
    def __init__(self, node, io, cfg):
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose
        from geometry_msgs.msg import Twist, PoseStamped
        from nav_msgs.msg import Path
        self.M = dict(NavigateToPose=NavigateToPose, PoseStamped=PoseStamped)
        self.node, self.io, self.c = node, io, cfg
        self.n = dict(cfg.get('nav') or {})
        self.rn = None
        import time as _t
        self.T = _t                               # bind() 에서 실행기 모듈의 time 으로 (가짜 세상 배속)
        # map->odom·/ts/nav2/scan·depth_points·furniture_map·footprint 는 늘 켠 노드(ts_localizer, ts_nav_bridge)가 낸다 (LocLink 가 알려 줌)
        self.driving = False                      # drive() 안: ts_nav_bridge 는 문을 닫고 실행기가 안전 검사 뒤 직접 /cmd_vel
        self.cmd = (0.0, 0.0, -1.0)
        node.create_subscription(Twist, '/ts/nav2/cmd_vel', self._on_cmd, 10)
        self.plan = []
        node.create_subscription(Path, '/plan', self._on_plan, 5)
        self.ac = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.running = True

    # ---- 시계·자세 (가짜 세상은 시계 배속: 실행기 모듈의 time 을 같이 쓴다)
    def bind(self, rn):
        self.rn = rn
        self.dr = sys.modules[type(rn).__module__]
        self.T = self.dr.time

    def _stamp(self, t=None):
        from builtin_interfaces.msg import Time
        t = self.T.time() if t is None else t
        s = int(math.floor(t))
        return Time(sec=s, nanosec=int((t - s) * 1e9))

    def _on_cmd(self, m):
        self.cmd = (float(m.linear.x), float(m.angular.z), self.T.time())

    def _on_plan(self, m):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in m.poses[::10]] + \
                    ([(m.poses[-1].pose.position.x, m.poses[-1].pose.position.y)] if m.poses else [])

    def publish_furniture(self, force=False):
        """등록 가구 윤곽은 위치 추정 노드(ts_localizer)가 /ts/nav2/furniture_map 으로 낸다. 실행기는 LocLink 로 등록만 넘긴다."""
        loc = getattr(self.rn, 'loc', None)
        if loc is not None:
            if force:
                loc._fsig = None
            loc.push_furniture()

    # ---- 실행기 안전 검사 (Nav2 와 따로): 라이다(+가구 모델) 점이 지금 명령의 호를 따라 obstacle_m 안에서 몸에 닿으면 정지
    def guard(self, v, w):
        rn, c = self.rn, self.c
        sr = rn.io.scan_raw()
        if sr is None:
            return '스캔이 안 옴'
        ang, r = sr
        ok = np.isfinite(r) & (r > 0.05) & (r < 3.0)
        if rn.carrying:
            ok &= r > float(c.get('carry_self_r', 0.24))
        for a0, a1 in rn.lidar_mask:
            ok &= ~((ang >= math.radians(a0)) & (ang <= math.radians(a1)))
        pts = np.stack([c['lidar_x'] + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], axis=1)
        mp = rn.model_points()
        if len(mp):
            pts = np.vstack([pts, mp])
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < 0.8]
        if not len(pts):
            return None
        ex = float(c.get('carry_extra_m', 0.08)) if rn.carrying else 0.0
        hx, hy = float(c['body_front_m']) + ex, float(c['corridor_half_m']) + ex
        if v > 0.005:
            S = float(c['obstacle_m'])
            poses = []
            for s in np.linspace(0.0, S, 11):
                t = s / v
                th = w * t
                if abs(w) < 1e-3:
                    poses.append((s, 0.0, 0.0))
                else:
                    poses.append((v / w * math.sin(th), v / w * (1 - math.cos(th)), th))
        elif v < -0.005:
            return None          # 후진은 BT BackUp 0.15 m 만 (Nav2 가 costmap 으로 검사). 뒤는 라이다 시야 밖 (예전 규칙과 같음)
        elif abs(w) > 1e-3:
            poses = [(0.0, 0.0, a) for a in np.linspace(0.0, math.copysign(math.radians(20.0), w), 6)]
        else:
            return None
        for x, y, th in poses:
            q = pts - np.array([x, y])
            qx, qy = math.cos(th) * q[:, 0] + math.sin(th) * q[:, 1], -math.sin(th) * q[:, 0] + math.cos(th) * q[:, 1]
            hit = (np.abs(qx) < hx) & (np.abs(qy) < hy)
            if hit.sum() >= 2:
                p = pts[hit][np.argmin(np.hypot(pts[hit][:, 0], pts[hit][:, 1]))]
                return '명령 호(v %.2f, w %+.2f) %.2f m 안 몸에 닿을 점 %d 개 (%.2f, %+.2f)' % (v, w, float(c['obstacle_m']), int(hit.sum()), p[0], p[1])
        return None

    def _escape(self):
        """가구에서 막 빠진 자리처럼 제자리 회전이 몸(+쥔 물체)을 가구에 쓸게 하면, Nav2 전에 실행기의 예전 규칙(escape_to_turn:
        지금 방향으로 돌 수 있는 곳까지 곧게, odom 닫힌 고리)을 쓴다. Nav2 는 처음 자세가 이미 막힌 칸에 걸쳐 있으면 회전만 시도하다
        실행기 안전 정지에 10 s 막힌다 (가짜 세상 씨앗 1: 식기함에서 0.55 m 빠진 뒤 쥔 접시 모서리가 판에서 4 cm)."""
        rn, dr = self.rn, self.dr
        if rn.grid is None or not (self.guard(0.0, 0.3) or self.guard(0.0, -0.3)):
            return
        G = rn.c['geom']
        r_rot = max(float(G.get('clear_rot_m', 0.25)), rn.rot_clear() + rn.grid.res + 0.03)
        occ = rn.grid.occupied() | dr.rect_mask(rn.grid.v.shape, rn.grid.o, rn.grid.res, rn.geo_rects())
        rn.log('  Nav2 전: 제자리 회전이 가구에 쓸림 -> 실행기 규칙으로 돌 곳까지 곧게')
        try:
            rn.escape_to_turn(occ, r_rot)
        except dr.Abort as e:
            if '막힘' not in str(e) or isinstance(e, dr.NoPath):
                raise
            rn.log('  돌 곳으로 가다 막힘 -> 그대로 Nav2')

    def _goal_free(self, g3, lane):
        """도착점에서 제자리 회전 반지름 안이 막혔으면 (라이다 지역 지도 + 등록 가구) 같은 줄로 0.1~0.4 m 뒤 (예전 geo_drive 규칙).
        도착점에서 실행기가 마지막 방향으로 돌기 때문에 회전 반지름을 먼저 본다. 몸도 안 들어가면 NoPath (예전과 같은 처리)."""
        rn, dr = self.rn, self.dr
        if rn.grid is None or not lane:
            return g3
        rn.map_update(force=True)
        g = rn.grid
        occ = g.occupied() | dr.rect_mask(g.v.shape, g.o, g.res, rn.geo_rects())
        dist = dr.free_dist_cells(~occ) * g.res
        n = occ.shape[0]
        need = max(float(rn.c['geom'].get('clear_rot_m', 0.25)), rn.rot_clear() + g.res + 0.03)

        def clear(q):
            c = np.clip(np.floor((np.asarray(q[:2]) - g.o) / g.res).astype(int), 0, n - 1)
            return float(dist[c[0], c[1]])
        r_body = max(float(rn.c['geom'].get('clear_body_m', 0.15)), float(rn.c['corridor_half_m']) + g.res + 0.01)
        cands = [(0.0, tuple(g3))] + [(b_, tuple(dr.compose(g3, (-b_, 0.0, 0.0)))) for b_ in (0.1, 0.2, 0.3, 0.4)]
        for r_need in (need, r_body):          # 먼저 회전할 수 있는 곳, 없으면 몸이 들어가는 곳 (예전 plan_grid 의 r_body)
            for back, g2 in cands:
                if clear(g2) >= r_need:
                    if back > 0.0:
                        rn.log('  도착점 둘레 %.2f m 안이 막힘 (필요 %.2f m) -> 같은 줄 %.1f m 뒤로' % (clear(g3), r_need, back))
                    return g2
        # 예전 geo_drive 와 같이 '길 없음' (부르는 쪽이 자리 실패로 처리하고 다음으로)
        raise dr.NoPath('도착점이 막힘 (Nav2 전 확인): (%.2f, %.2f) 둘레 %.2f m, 같은 줄 0.4 m 뒤까지 몸 %.2f m 가 안 들어감' % (
            g3[0], g3[1], clear(g3), r_body))

    def _send(self, g3):
        """NavigateToPose 보내기 (같은 액션에 새 목표를 보내면 Nav2 가 앞 목표를 바꿈). Nav2 가 아직 활성화 중이면 다시."""
        rn, dr, T = self.rn, self.dr, self.T
        gm = self.M['NavigateToPose'].Goal()
        ps = self.M['PoseStamped']()
        ps.header.frame_id = 'map'             # 시각 0 = 최신 TF (실행기가 가구로 고치면 1 Hz 다시 계산 때 새 map->odom 으로 바뀜)
        ps.pose.position.x, ps.pose.position.y = float(g3[0]), float(g3[1])
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(g3[2] / 2), math.cos(g3[2] / 2)
        gm.pose = ps
        t0 = T.time()
        while True:
            fut = self.ac.send_goal_async(gm)
            t1 = T.time()
            while not fut.done():
                if T.time() - t1 > 5.0:
                    raise dr.Abort('Nav2 가 목표를 5 s 안에 안 받음')
                T.sleep(0.02)
            gh = fut.result()
            if gh.accepted:
                return gh
            if T.time() - t0 > float(self.n.get('server_wait_s', 10.0)):
                raise dr.Abort('Nav2 가 목표를 거절함 (활성화 안 됨?)')
            rn.check_stop()
            T.sleep(1.0)

    # ---- 이동 (Runner.geo_drive 가 부름)
    def drive(self, goal, near_to=None, final_yaw=True):
        rn, dr, T = self.rn, self.dr, self.T
        p = rn.pose()
        g3 = tuple(goal[:3]) if len(goal) > 2 else (goal[0], goal[1], math.atan2(goal[1] - p[1], goal[0] - p[0]))
        rn.log('Nav2 이동: (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°), 거리 %.2f m' % (
            p[0], p[1], math.degrees(p[2]), g3[0], g3[1], math.degrees(g3[2]), math.hypot(g3[0] - p[0], g3[1] - p[1])))
        self.publish_furniture()
        self._escape()
        keep = rn.cur_goal is not None and math.hypot(rn.cur_goal[1][0] - g3[0], rn.cur_goal[1][1] - g3[1]) < 2.0
        rn.cur_goal = (rn.cur_goal[0] if keep else '', rn.cur_goal[1] if keep else g3)
        if not self.ac.wait_for_server(timeout_sec=float(self.n.get('server_wait_s', 10.0))):
            raise dr.Abort('Nav2 (navigate_to_pose) 가 안 떠 있음 -> nav2_demo.launch.py 를 먼저 (또는 nav.backend: legacy)')
        g3 = self._goal_free(g3, len(goal) > 2)
        dg = math.hypot(g3[0] - p[0], g3[1] - p[1])
        if dg < float(self.n.get('short_m', 0.5)):
            # 짧은 이동 (11/22 Webots): 0.3 m 앞 비스듬한 목표에서 MPPI 가 목표 둘레를 맴돌거나 제자리걸음 (목표 허용 6 cm 를 못 맞춤).
            # 길 찾기가 필요 없는 거리라 실행기 닫힌 고리 (돌고 -> 곧게, 라이다·깊이·가구 정지 검사 그대로) 로 감. 막히면 예전처럼 Abort -> 부른 쪽이 처리
            rn.log('  짧은 이동 %.2f m (nav.short_m %.2f 안) -> Nav2 대신 실행기 닫힌 고리로' % (dg, float(self.n.get('short_m', 0.5))))
            rn.drive_to(g3, near_to=near_to, final_yaw=final_yaw and len(goal) > 2)
            return
        gh = self._send(g3)
        t0 = T.time()
        res = gh.get_result_async()
        moved_goal = False
        timeout = float(self.n.get('timeout_s', 180.0))
        wait = float(self.c['blocked_wait_s'])
        blocked_t, said, last_why, last_scene, last_log = None, False, None, 0.0, 0.0
        blk_hist = []
        # 진행 없음 시간 제한 (11/19 19:47 실물: '빈 쪽으로 0.5 m' 목표에서 Nav2 가 v 0, w 0.01~0.02 로 2 분 제자리걸음):
        # no_progress_s (30 s) 동안 목표까지 거리가 5 cm 넘게 줄지도, 방향이 10° 넘게 바뀌지도 않으면 그만두고 막힘으로 넘김
        p_ = rn.pose()
        prog = {'t': T.time(), 'd': math.hypot(g3[0] - p_[0], g3[1] - p_[1]), 'yaw': p_[2]}
        nst = {'loop': 0, 'cmd': 0, 'sent': 0, 'stop': 0}   # 고리 수, Nav2 명령 있던 수, 보낸 수, 실행기 정지 수 (끝날 때 로그)
        done = False
        handover = False
        self.driving = True                    # ts_nav_bridge 문 닫힘 (이 고리가 안전 검사 뒤 직접 보냄)
        try:
            while True:
                rn.check_stop()
                if getattr(rn, 'preempt', None) is not None and rn.preempt():
                    raise dr.Abort('새 목표가 와서 앞 목표 취소')       # 목표 대기 모드 (goto): 새 목표로 바꿈
                if getattr(rn, 'search_kind', None) and rn.bg_found(rn.search_kind) is not None:
                    # 찾는 중 이동하며 본 후보가 생김 (리드 11/19 저녁): Nav2 를 멈추고 그쪽을 보고 확정 (찾기가 그쪽부터 봄)
                    raise getattr(dr, 'BgSeen', dr.Abort)('찾던 %s 후보를 이동 중에 봄 -> 멈추고 확인' % rn.search_kind)
                ok, why = rn.arm_idle()
                if not ok and not rn.pending_arm:
                    raise dr.Abort('주행 안 함: ' + why)
                if res.done():
                    done = True
                    break
                q_ = rn.pose()
                if math.hypot(g3[0] - q_[0], g3[1] - q_[1]) < float(self.n.get('finish_m', 0.45)):
                    # 마지막 finish_m 은 실행기 닫힌 고리로 (11/22 가짜 세상·Webots: MPPI 가 목표 0.17 m 앞에서 넘어가 목표 둘레를 맴돌며
                    # 허용 6 cm 를 못 맞추고 60 s 를 씀. 후진 없는 MPPI 는 지나친 가까운 목표로 못 돌아옴). 아래 finally 가 Nav2 목표를 취소
                    rn.log('  목표 %.2f m 안 -> Nav2 를 멈추고 실행기 닫힌 고리로 마무리' % float(self.n.get('finish_m', 0.45)))
                    handover = True
                    break
                if T.time() - t0 > timeout:
                    raise dr.Abort('막힘이 안 풀림: Nav2 이동이 %.0f s 안에 안 끝남' % timeout)
                p_ = rn.pose()
                d_ = math.hypot(g3[0] - p_[0], g3[1] - p_[1])
                # 진행 = 목표까지 거리가 5 cm 넘게 줄어든 것만 (11/19 20:27 goto: Nav2 회복 동작의 제자리 회전을 '방향 10°' 로 진행으로 쳐서
                # 180 s 를 다 씀). 목표 0.25 m 안 (마지막 방향 맞추기) 에서만 방향 10° 변화도 진행
                turn_prog = d_ < 0.25 and abs(dr.la.wrap(p_[2] - prog['yaw'])) > math.radians(10)
                if d_ < prog['d'] - 0.05 or turn_prog:
                    prog = {'t': T.time(), 'd': min(d_, prog['d']), 'yaw': p_[2]}
                elif T.time() - prog['t'] > float(self.n.get('no_progress_s', 30.0)):
                    raise dr.Abort('막힘이 안 풀림: Nav2 가 %.0f s 동안 진행 없음 (목표까지 %.2f m, 제자리걸음)' % (
                        T.time() - prog['t'], d_))
                rn.motion_track()                       # 보이는 가구로 자세 고치기 -> anchor -> map->odom
                v, w, tc = self.cmd
                if T.time() - tc > 0.3:
                    v = w = 0.0
                # 제자리 회전 최소 각속도 (11/22 Webots: MPPI 가 목표가 40° 옆일 때 v 0, w 0.07 을 냈는데 4 바퀴 스키드 차체는 이 느린 회전에
                # 거의 안 돌아 (2 s 에 1°) 60 s 를 제자리에서 씀. 실물도 느린 회전에 반응이 늦음 = 실행기 min_angular 0.12 의 이유).
                # 거의 서서 도는 명령만 실행기 회전과 같은 최소값으로 올림 (방향은 그대로, 움직이며 도는 명령은 그대로)
                if abs(v) < 0.005 and 0.01 < abs(w) < float(self.c.get('min_angular', 0.12)):
                    w = math.copysign(float(self.c.get('min_angular', 0.12)), w)
                b = self.guard(v, w) if (v or w) else None
                nst['loop'] += 1
                nst['cmd'] += bool(v or w)
                nst['stop'] += bool(b)
                if b:
                    rn.io.send(0.0, 0.0)
                    if blocked_t is None:
                        blocked_t = T.time()
                        rn.log('막힘 (실행기 안전 정지, Nav2 명령 막음): %s' % b)
                        # 같은 막힘이 되풀이 (Nav2 가 막힌 방향으로 계속 명령): 11/19 19:36 실물 '명령 호 v 0 w -0.03 ... (0.16, +0.11)'
                        # 이 7 번 되풀이되고 Nav2 가 180 s 를 다 씀 -> 20 s 안에 4 번이면 Nav2 를 그만두고 실행기에 넘김 (막힘으로)
                        blk_hist.append(T.time())
                        blk_hist[:] = [x for x in blk_hist if T.time() - x < 20.0]
                        if len(blk_hist) >= 4:
                            raise dr.Abort('막힘이 되풀이됨 (20 s 에 %d 번, Nav2 중 실행기 안전 정지): %s' % (len(blk_hist), b))
                        if not said:
                            rn.say('blocked')
                            said = True
                    elif (not moved_goal and len(goal) > 2 and T.time() - blocked_t > 2.0
                          and math.hypot(g3[0] - rn.pose()[0], g3[1] - rn.pose()[1]) < 0.8):
                        # 목표 바로 앞에서 막힘: 다가가며 새로 본 의자·사람이 도착점을 막음 -> 예전 규칙대로 같은 줄 뒤로 옮겨 다시 보냄
                        moved_goal = True
                        g2 = self._goal_free(g3, True)
                        if g2 != g3:
                            g3 = g2
                            gh = self._send(g3)
                            res = gh.get_result_async()
                            blocked_t = None
                    elif blocked_t is not None and T.time() - blocked_t > wait:
                        raise dr.Abort('막힘이 %.0f s 동안 안 풀림 (Nav2 중 실행기 안전 정지): %s' % (wait, b))
                    last_why = b
                else:
                    if blocked_t is not None:
                        rn.wait_total += T.time() - blocked_t
                        rn.log('비었음 -> Nav2 계속')
                        blocked_t = None
                    if rn.live:
                        rn.io.send(v, w)
                        nst['sent'] += bool(v or w)
                if T.time() - last_log > 2.0:
                    last_log = T.time()
                    q = rn.pose()
                    rn.log('  Nav2 중: (%.2f, %.2f, %.0f°), 목표까지 %.2f m, 명령 v %.2f w %+.2f%s' % (
                        q[0], q[1], math.degrees(q[2]), math.hypot(g3[0] - q[0], g3[1] - q[1]), v, w, ' (정지)' if b else ''))
                if T.time() - last_scene > 1.0 and self.plan:
                    last_scene = T.time()
                    rn.cur_path = [tuple(rn.pose()[:2])] + list(self.plan)
                    rn.pub_scene()
                T.sleep(0.05)
        finally:
            self.driving = False
            rn.io.send(0.0, 0.0)
            if not done:
                try:
                    gh.cancel_goal_async()
                except Exception:  # noqa: BLE001
                    pass
                rn.halt()
        if handover:
            rn.drive_to(g3, near_to=near_to, final_yaw=final_yaw and len(goal) > 2)
            return
        from action_msgs.msg import GoalStatus
        r = res.result()
        st, code = r.status, int(getattr(r.result, 'error_code', 0))
        msg = getattr(r.result, 'error_msg', '')
        p = rn.pose()
        rn.log('  Nav2 끝: %s (코드 %d %s), %.0f s, 지금 (%.2f, %.2f, %.0f°), 목표까지 %.2f m, 고리 %d 번 중 Nav2 명령 %d, 보냄 %d, 실행기 정지 %d' % (
            {GoalStatus.STATUS_SUCCEEDED: '도착', GoalStatus.STATUS_ABORTED: '실패', GoalStatus.STATUS_CANCELED: '취소'}.get(st, st),
            code, msg, T.time() - t0, p[0], p[1], math.degrees(p[2]), math.hypot(g3[0] - p[0], g3[1] - p[1]),
            nst['loop'], nst['cmd'], nst['sent'], nst['stop']))
        if st != GoalStatus.STATUS_SUCCEEDED:
            rn.event('nav2_fail', code=code, why=msg)
            if 200 <= code < 300:
                raise dr.NoPath('Nav2: 길이 없음 (코드 %d %s) -> (%.2f, %.2f)' % (code, msg, g3[0], g3[1]))
            raise dr.Abort('막힘이 안 풀림 (Nav2 코드 %d %s%s)' % (code, msg, ', 마지막 정지: ' + last_why if last_why else ''))
        if final_yaw and len(goal) > 2:
            rn._guarded(rn.rotate_to, goal[2], near_to)   # 마지막 방향은 실행기 odom 닫힌 고리 (Nav2 방향 허용 0.25 rad)

    def close(self):
        self.running = False
