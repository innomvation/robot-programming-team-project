#!/usr/bin/env python3
"""가구 찾기 (LIMO 혼자, 11/25 리드: "애매하면 다가가 다시 본다", 클로드·사람 없이) + 가구 자리 다시 찾기 (11/26 리드: 시연 사이에 가구를 옮길 수 있게).

서비스·토픽 (앱 쪽 약속: docs/status/2026-11-26-furniture-relearn.md)
  /ts/find_furniture      std_srvs/Trigger  주문 때 BT 가 부름. 저장 자리 (지도 파일) 가 있으면 그 근처부터 확인, 없거나 옮겨졌으면 넓게 찾기
  /ts/furniture/relearn   std_srvs/Trigger  다시 찾기 시작 (바로 답하고 뒤에서 돎). 제자리에서 돌아보며 찾고 /ts/furniture/proposal 로 제안만 냄
  /ts/furniture/confirm   std_msgs/String   JSON {accept, proposal_id?, corrections?} -> accept 면 지도 파일에 저장 (저장은 여기서만)
  /ts/furniture/proposal  std_msgs/String   JSON 제안 (transient_local)
  /ts/furniture/status    std_msgs/String   JSON 상태 (transient_local): relearning / proposal / saved / cancelled / rejected / error /
                                            checking / checked / stale (주문 때 저장 자리에 없음 -> "가구가 옮겨진 것 같아요, 다시 찾기 해 주세요")
  /ts/phase               std_msgs/String   다시 찾기로 바퀴가 도는 동안만 drive, 끝나면 idle (주문 중에는 BT 가 냄. BT 가 idle 이 아니면 다시 찾기를 거절)

주문 때 순서 (/ts/find_furniture):
  0. 지도 파일 (~/.config/ts_demo/map.yaml) 의 식기함·식탁 자리를 '미리 아는 자리' 로 (scripts/furniture_prior.py).
     그 근처 (0.5 m, 20°, 같은 종류·크기) 만 본다: 옆면 하나로도 길이·반사 색이 맞으면 확인, 창 밖의 비슷한 것은 안 봄.
     안 보이는 쪽이면 그쪽으로 돈다 (Nav2 Spin). prior_looks 번 보고도 없으면 '옮겨진 것 같음' 을 알리고 아래 넓게 찾기로.
  1. 제자리에서 라이다 look_scans 장을 판별 (scripts/geom_detect.py, 크기 = 식기함 60x40 / 식탁 65x61 ± 3 cm).
     크기로 애매하면 (보이는 변 60~61 cm 는 두 가구 모두에 맞음) 그 변 점의 반사 세기로 가른다:
     검은 스커트 식기함 < refl_split < 흰 스커트 식탁 (11/25 실물: 식기함 약 5~10, 식탁 약 40~50).
     같은 가구가 hits_min 장 넘게 같은 자리 (5 cm, 6°) 로 나오면 등록.
  2. 모자라면 제자리에서 돌아 다른 쪽을 본다 (Nav2 Spin 120° 씩, 한 바퀴).
  3. 그래도 모자라면 아직 못 가린 윤곽 (애매·한 끝·식탁 방향 두 가지) 으로 다가가, 그 가운데에서 view_m 떨어진 45° 옆 자리에서 다시 본다
     (Nav2 NavigateToPose, 최대 approach_max 곳). 다른 변·모서리가 보이면 가려진다.
  4. 찾은 가구를 위치 추정 노드에 넘긴다 (/ts/localizer/furniture, map 틀). 지도 파일은 고치지 않는다 (save_on_find 가 true 일 때만,
     11/26: 지도 파일 = 사람이 확인한 자리만).
바퀴는 Nav2 (Spin·NavigateToPose) 로만 움직인다 (정지 구역·costmap 을 그대로 거침). 후진 없음, 시간으로 미는 주행 없음.
  python3 ts_furniture_finder.py [--ros-args -p want_tables:=1]
"""
import json
import math
import os
import sys
import threading
import time
import uuid

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import furniture_prior as fp  # noqa: E402
import geom_detect as gd  # noqa: E402


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


compose, inv = fp.compose, fp.inv


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rect_yaw(y):
    """직사각형 방향은 180° 가 같다 → -90°~90° 로."""
    y = wrap(y)
    if y > math.pi / 2:
        y -= math.pi
    elif y <= -math.pi / 2:
        y += math.pi
    return y


class Finder(Node):
    def __init__(self):
        super().__init__('ts_furniture_finder')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.want_tables = int(P('want_tables', 1))
        self.look_scans = int(P('look_scans', 10))
        self.hits_min = int(P('hits_min', 4))
        self.refl_split = float(P('refl_split', 25.0))
        self.spec = {k: dict(v) for k, v in gd.DEFAULT_SPEC.items()}
        self.spec['table']['refl_split'] = self.refl_split      # geom_detect 가 반사 색으로 가를 때 쓰는 경계
        self.view_m = float(P('view_m', 1.1))
        self.approach_max = int(P('approach_max', 3))
        self.lidar_x = float(P('lidar_x', 0.103))
        self.map_path = os.path.expanduser(P('map_path', '~/.config/ts_demo/map.yaml'))
        self.poses_path = os.path.expanduser(P('poses_path', '~/.config/ts_demo/poses.yaml'))
        # 저장 자리 (prior) 규칙 (furniture_prior.DEFAULTS 와 같은 뜻)
        self.prior = {'radius_m': float(P('prior_radius_m', 0.5)), 'yaw_deg': float(P('prior_yaw_deg', 20.0)),
                      'size_tol_m': float(P('prior_size_tol_m', 0.05)), 'hits_min': int(P('prior_hits_min', 3)),
                      'looks': int(P('prior_looks', 2))}
        self.use_prior = bool(P('use_prior', True))
        self.view_half = math.radians(float(P('view_half_deg', 75.0)))   # 라이다 ±110° 중 이 안에 저장 자리가 있으면 돌지 않고 본다
        # 다시 찾기: 0 = 돌지도 다가가지도 않고 지금 자리에서 보이는 것만 (12/11 리드: "제자리에서 도는 건 의미가 없어. 지금 위치에서").
        # 1 이상이면 예전처럼 360/turns 씩 돌며 보고, 모자라면 윤곽 옆으로 다가가 봄
        self.relearn_turns = int(P('relearn_turns', 0))
        self.proposal_ttl = float(P('proposal_ttl_s', 600.0))
        self.save_on_find = bool(P('save_on_find', False))
        self.cb = ReentrantCallbackGroup()
        self.scan = None
        self._scan_sub = None                 # 12/14 리드 (CPU): 라이다는 찾는 동안만 구독 (_scan_on/_scan_off)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.known_map = []
        self.create_subscription(String, '/ts/localizer/furniture_list', self._on_list, latched, callback_group=self.cb)
        self.furn_pub = self.create_publisher(String, '/ts/localizer/furniture', latched)
        self.state_pub = self.create_publisher(String, '/ts/find_furniture/state', 10)
        self.prop_pub = self.create_publisher(String, '/ts/furniture/proposal', latched)
        self.status_pub = self.create_publisher(String, '/ts/furniture/status', latched)
        self.latched = latched
        self.phase_pub = None                 # 다시 찾기 동안만 만든다 (끝나면 지워, 늦게 뜬 구독자가 BT 값과 섞인 옛 값을 받지 않게)
        self.phase = 'idle'                   # BT 가 내는 /ts/phase (없으면 idle 로 봄)
        self.create_subscription(String, '/ts/phase', lambda m: setattr(self, 'phase', m.data), latched, callback_group=self.cb)
        self.create_subscription(String, '/ts/furniture/confirm', self._on_confirm, 10, callback_group=self.cb)
        # TF 수신기는 쓰지 않는다 (11/25 실물: 파이썬 TF 수신기가 Jetson CPU 를 많이 먹어 Nav2 TF 가 늦어짐).
        # map 자리 = 위치 추정 노드의 map->odom ∘ odom
        self.m2o, self.odom = None, None
        self.create_subscription(PoseStamped, '/ts/localizer/map_to_odom', self._on_m2o, 10, callback_group=self.cb)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'odom', m), 10, callback_group=self.cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.spin = ActionClient(self, Spin, 'spin', callback_group=self.cb)
        self.busy = threading.Lock()
        self.home_pose = None                 # 처음 찾기를 시작한 자리 (map). 다시 불러도 바꾸지 않음
        self.proposal = None                  # 다시 찾기 제안 (확인 전)
        self.create_service(Trigger, '/ts/find_furniture', self._srv, callback_group=self.cb)
        self.create_service(Trigger, '/ts/furniture/relearn', self._srv_relearn, callback_group=self.cb)
        # 12/11: 앱은 rosbridge 허용 목록상 서비스를 못 불러서 같은 일을 토픽으로도 받는다 (내용은 안 봄). 결과는 /ts/furniture/status 로
        self.create_subscription(String, '/ts/furniture/relearn_req',
                                 lambda m: self._srv_relearn(None, Trigger.Response()), 10, callback_group=self.cb)
        self.status('idle', '준비')
        self.get_logger().info('가구 찾기 준비 (/ts/find_furniture, /ts/furniture/relearn): 식기함 1 + 식탁 %d, 반사 경계 %.0f, 저장 자리 %s' % (
            self.want_tables, self.refl_split, '씀 (%.1f m, %.0f°)' % (self.prior['radius_m'], self.prior['yaw_deg']) if self.use_prior else '안 씀'))

    # ---------------------------------------------------------------- 보조
    def _on_list(self, m):
        try:
            self.known_map = json.loads(m.data)
        except ValueError:
            pass

    def say(self, text):
        self.get_logger().info(text)
        self.state_pub.publish(String(data=text))

    def status(self, state, message, **kw):
        d = {'state': state, 'message': message, 't': round(time.time(), 2)}
        d.update(kw)
        self.status_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def set_phase(self, p):
        """/ts/phase 는 BT 가 내는 것. 다시 찾기 (BT 가 idle 일 때만) 동안만 이 노드가 drive 를 내고, 끝나면 idle 을 낸 뒤 발행자를 지운다."""
        if self.phase_pub is None:
            self.phase_pub = self.create_publisher(String, '/ts/phase', self.latched)
            time.sleep(0.3)                   # 구독자와 짝지을 시간
        self.phase_pub.publish(String(data=p))
        if p == 'idle':
            time.sleep(0.5)                   # 받기 전에 지우지 않게
            self.destroy_publisher(self.phase_pub)
            self.phase_pub = None

    def _on_m2o(self, m):
        self.m2o = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))

    def pose(self):
        if self.m2o is None or self.odom is None:
            return None
        p = self.odom.pose.pose
        return compose(self.m2o, (p.position.x, p.position.y, yaw_of(p.orientation)))

    def _wait_action(self, client, goal, timeout):
        if not client.wait_for_server(timeout_sec=5.0):
            return False
        ev = threading.Event()
        box = {}
        client.send_goal_async(goal).add_done_callback(lambda f: (box.__setitem__('h', f.result()), ev.set()))
        if not ev.wait(10.0) or box.get('h') is None or not box['h'].accepted:
            return False
        ev2 = threading.Event()
        box['h'].get_result_async().add_done_callback(lambda f: (box.__setitem__('r', f.result()), ev2.set()))
        if not ev2.wait(timeout):
            box['h'].cancel_goal_async()
            time.sleep(1.0)
            return False
        return box['r'] is not None and box['r'].status == GoalStatus.STATUS_SUCCEEDED

    def turn(self, d):
        g = Spin.Goal()
        g.target_yaw = float(d)
        g.time_allowance.sec = 30
        return self._wait_action(self.spin, g, 40.0)

    def go(self, x, y, yaw):
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return self._wait_action(self.nav, g, 90.0)

    # ---------------------------------------------------------------- 보기
    def look(self, found, pend, vote=None, wide=True):
        """look_scans 장을 판별한다. wide: found[kind] 에 (map 자세, dims) 를 쌓고 못 가린 윤곽의 map 가운데를 pend 에 더한다.
        vote (furniture_prior.PriorVote): 저장 자리 근처에서만 맞춘 값을 모은다 (창 밖은 안 봄)."""
        last = None
        n = 0
        t0 = time.time()
        while n < self.look_scans and time.time() - t0 < 10.0:
            m = self.scan
            if m is None or m is last:
                time.sleep(0.05)
                continue
            last = m
            rp = self.pose()
            if rp is None:
                time.sleep(0.1)
                continue
            n += 1
            ranges = np.asarray(m.ranges, float)
            inten = np.asarray(m.intensities, float) if len(m.intensities) == len(m.ranges) else None
            # 판별은 geom_detect.finder_pick (실물 녹화로 다시 돌려 보는 시험과 같은 코드). 반사 세기로 60 ≈ 61 을 가르고,
            # 끝을 모르는 긴 한 변도 색으로 판별, 61/65 두 후보는 합친다 (11/25 실물: 매번 버려 '다가가 봄' 만 반복)
            det = gd.detect(m.angle_min, m.angle_increment, ranges, self.lidar_x, self.spec, inten=inten)
            if vote is not None:
                vote.frame(rp, fp.match_frame(gd, det, [fp.to_robot(p, rp) for p in vote.priors.values()], self.spec, self.prior))
            if not wide:
                continue
            picks, pq = gd.finder_pick(det, self.spec)
            for kind, c in picks:
                w = compose(rp, (c['center'][0], c['center'][1], c['yaw']))
                found.setdefault(kind, []).append((w[0], w[1], rect_yaw(w[2]), list(c['dims'])))
            for x, y, refl in pq:
                w = compose(rp, (x, y, 0.0))
                pend.append((w[0], w[1], refl))
        return n

    def settle(self, found):
        """쌓인 판별을 가구별로 묶어 hits_min 넘는 것만 (가운데값).
        식탁 (65 x 61, 거의 정사각형) 은 한 변만 보면 그 변이 61 인지 65 인지 길이 1~2 cm 차로 장마다 갈려 방향이 90° 뒤집힌다
        (11/25 실물 두 장: 같은 자리 0.635 -> +83°, 0.598 -> -8°). 그래서 식탁은 방향을 90° 단위로 같게 보고 묶은 뒤
        많은 쪽 방향을 쓴다 (예전: 6° 안만 묶어 표가 둘로 갈림)."""
        out = {}
        for kind, L in found.items():
            per = math.pi / 2 if kind == 'table' else math.pi          # 같은 것으로 볼 방향 주기
            k_ = 2 * math.pi / per
            groups = []
            for p in L:
                for g in groups:
                    q = g[0]
                    if math.hypot(p[0] - q[0], p[1] - q[1]) < 0.05 and abs(wrap(k_ * (p[2] - q[2]))) / k_ < math.radians(6):
                        g.append(p)
                        break
                else:
                    groups.append([p])
            good = sorted([g for g in groups if len(g) >= self.hits_min], key=len, reverse=True)
            res = []
            for g in good:
                y0 = g[0][2]
                flip = [abs(wrap(2 * (p[2] - y0))) / 2 > math.pi / 4 for p in g]     # 첫 것과 90° 다른 방향인가
                major = [p for p, f in zip(g, flip) if f == (sum(flip) * 2 > len(flip))]
                ym = math.atan2(sum(math.sin(2 * p[2]) for p in major), sum(math.cos(2 * p[2]) for p in major)) / 2
                res.append((float(np.median([p[0] for p in g])), float(np.median([p[1] for p in g])),
                            rect_yaw(ym), major[0][3], len(g)))
            out[kind] = res
        return out

    def enough(self, S):
        return len(S.get('holder', [])) >= 1 and len(S.get('table', [])) >= self.want_tables

    # ---------------------------------------------------------------- 서비스: 주문 때 찾기
    def _scan_on(self):
        if self._scan_sub is None:
            self.scan = None
            self._scan_sub = self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data,
                                                      callback_group=self.cb)

    def _scan_off(self):
        if self._scan_sub is not None:
            self.destroy_subscription(self._scan_sub)
            self._scan_sub = None

    def _srv(self, req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, '이미 찾는 중 (BUSY)'
            return res
        try:
            self._scan_on()
            res.success, res.message = self.run()
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, '오류: %s' % e
        finally:
            self._scan_off()
            self.busy.release()
        self.say(('가구 찾기 끝: ' if res.success else '가구 찾기 실패: ') + res.message)
        return res

    def home(self):
        """출발 자리 (map) = 이 노드에서 가구 찾기를 처음 시작한 순간의 LIMO 자리 (기억해 다시 부를 때도 그대로). 주문은 LIMO 를 출발 자리에 두고 한다.
        11/25 실물: poses.yaml home 은 odom 기록이라 위치 추정의 map 과 몇 m·수십 도 어긋나 '앞쪽' 거르기가 반대로 됨.
        11/25 실물 녹화: 다시 부를 때마다 지금 자리 (가구 쪽으로 돌아선 뒤) 를 출발 자리로 잡아 '앞쪽' 이 가구 반대쪽이 됨 -> 처음 것을 기억."""
        if self.home_pose is None:
            self.home_pose = self.pose()
        return self.home_pose

    def front_ok(self, q, H):
        """정해진 배치 (리드 11/25: 식기함 = 출발 자리 정면 왼쪽, 식탁 = 그 뒤 정면 오른쪽) → 출발 자리 앞쪽 0.3~3.5 m, 옆 ±1.8 m 안만."""
        if H is None:
            return True
        dx, dy = q[0] - H[0], q[1] - H[1]
        fwd = dx * math.cos(H[2]) + dy * math.sin(H[2])
        lat = -dx * math.sin(H[2]) + dy * math.cos(H[2])
        return 0.3 < fwd < 3.5 and abs(lat) < 1.8

    def furniture_like(self, q):
        """반사 세기가 가구 색 (검은 식기함 ≤ refl_split/2, 흰 식탁 ≥ refl_split*1.4) 에 가까울수록 작은 값 (먼저 본다)."""
        r = q[2] if len(q) > 2 else None
        if r is None:
            return 1
        return 0 if (r <= self.refl_split * 0.5 or r >= self.refl_split * 1.4) else 2

    def prior_check(self, priors):
        """저장 자리 근처만 본다 (prior_looks 번). 안 보이는 쪽이면 가장 적게 도는 저장 자리 쪽으로 돈다 (Nav2 Spin). 반환 PriorVote."""
        vote = fp.PriorVote(priors, self.prior)
        for i in range(max(1, self.prior['looks'])):
            miss = [vote.priors[k] for k in vote.missing()]
            if not miss:
                break
            rp = self.pose()
            if rp is not None:
                bear = [wrap(math.atan2(p['center'][1] - rp[1], p['center'][0] - rp[0]) - rp[2]) for p in miss]
                if all(abs(b) > self.view_half for b in bear):
                    b = min(bear, key=abs)
                    self.say('저장 자리 확인: %s 쪽으로 %.0f° 돎' % (fp.NAME[miss[bear.index(b)]['kind']], math.degrees(b)))
                    if not self.turn(b):
                        self.say('제자리 회전 실패 → 그 자리에서 봄')
            self.look({}, [], vote=vote, wide=False)
            self.say('저장 자리 확인 %d/%d: %s' % (i + 1, self.prior['looks'], ', '.join(
                '%s %s' % (k, '확인' if r and r['confirmed'] else '없음') for k in vote.priors for r in [vote.result(k)])))
        return vote

    def run(self):
        priors, meta = (fp.load_map(self.map_path, self.poses_path) if self.use_prior else ([], {}))
        conf, stale = {}, []
        if priors:
            self.status('checking', '저장한 가구 자리 확인 중', saved=meta.get('saved'))
            vote = self.prior_check(priors)
            conf, stale = vote.confirmed(), vote.missing()
            items = [dict(r, verified=True) for r in conf.values()]
            if not stale:
                self.furn_pub.publish(String(data=json.dumps(fp.localizer_list(items))))
                msg = '저장 자리에서 확인: ' + ', '.join('%s (옮김 %.2f m, %d 장)' % (r['key'], r['moved_m'], r['frames_agreed']) for r in items)
                self.status('checked', msg, prior='ok', items=[fp.proposal_item(r['key'], r['kind'], r['x'], r['y'], r['yaw'], r['dims'],
                                                                                 r['frames_agreed'], r['frames_looked'], self.look_scans,
                                                                                 r.get('number')) for r in items])
                return True, msg
            self.say('저장 자리에 없음: %s → 넓게 찾기' % ', '.join(stale))
            self.status('stale', fp.STALE_TEXT, prior='stale', stale_items=stale, saved=meta.get('saved'))
        S = self.wide_search(self.home())
        # 저장 자리에서 확인한 것은 그대로 쓰고, 넓게 찾은 것 중 그와 겹치는 것 (0.5 m 안) 은 뺀다
        keep = list(conf.values())
        for kind in ('holder', 'table'):
            S[kind] = [s for s in S.get(kind, []) if all(math.hypot(s[0] - c['x'], s[1] - c['y']) > 0.5 for c in keep if c['kind'] == kind)]
        n_h = sum(1 for c in keep if c['kind'] == 'holder') + len(S.get('holder', []))
        n_t = sum(1 for c in keep if c['kind'] == 'table') + len(S.get('table', []))
        if not n_h and not n_t:
            if stale:
                self.status('stale', fp.STALE_TEXT + ' (넓게 찾아도 못 찾음)', prior='stale', stale_items=stale)
            return False, '식기함·식탁을 못 찾음'
        self.publish(S, keep)
        miss = []
        if not n_h:
            miss.append('식기함')
        if n_t < self.want_tables:
            miss.append('식탁 %d/%d' % (n_t, self.want_tables))
        msg = '식기함 %d, 식탁 %d' % (n_h, n_t) + ((' (모자람: %s)' % ', '.join(miss)) if miss else '')
        if stale:
            msg += ' / 저장 자리에 없던 것: %s (%s)' % (', '.join(stale), fp.STALE_TEXT)
            self.status('stale', fp.STALE_TEXT, prior='stale', stale_items=stale, found=msg)
        else:
            self.status('checked', msg, prior='none')
        return (not miss), msg

    def wide_search(self, H, found=None, pend=None, turns=0, approach=True):
        """넓게 찾기 (11/25 규칙 그대로): 제자리 → 앞쪽 윤곽으로 다가가 봄 → 앞에 볼 것이 없으면 120° 씩 돌아봄. 반환 settle 결과."""
        found = {} if found is None else found
        pend = [] if pend is None else pend
        if not found:
            self.say('가구 찾기: 제자리에서 봄 (출발 자리 %s)' % (('(%.2f, %.2f, %.0f°)' % (H[0], H[1], math.degrees(H[2]))) if H else '모름'))
            self.look(found, pend)
        S = self.settle(found)
        tried = []
        while not self.enough(S):
            rp = self.pose()
            known = [p for k in S for p in S[k]]
            cand = [q for q in pend if self.front_ok(q, H) and all(math.hypot(q[0] - k[0], q[1] - k[1]) > 0.5 for k in known)
                    and all(math.hypot(q[0] - t[0], q[1] - t[1]) > 0.4 for t in tried)]
            if (not cand or len(tried) >= self.approach_max or not approach) and turns < 3:
                # 앞쪽에 볼 것이 없을 때만 돌아본다 (11/25 실물: 돌아본 뒤 선반·벽 조각으로 다가가 반대쪽으로 감)
                turns += 1
                self.say('가구 찾기: 돌아서 봄 (%d/3)' % turns)
                if not self.turn(math.radians(120)):
                    self.say('제자리 회전 실패 → 그 자리에서 계속')
                self.look(found, pend)
                S = self.settle(found)
                continue
            if not approach or not cand or rp is None or len(tried) >= self.approach_max:
                break
            q = min(cand, key=lambda q: (self.furniture_like(q), math.hypot(q[0] - rp[0], q[1] - rp[1])))
            tried.append(q)
            a = math.atan2(rp[1] - q[1], rp[0] - q[0])
            ok = False
            for side in (math.radians(45), math.radians(-45)):      # 45° 옆에서 보면 다른 변·모서리가 보인다
                # q = 가구 가운데 추정 (변 가운데가 아님, geom_detect.finder_pick)
                vx, vy = q[0] + self.view_m * math.cos(a + side), q[1] + self.view_m * math.sin(a + side)
                self.say('가구 찾기: 못 가린 윤곽 (가운데 추정 %.2f, %.2f) 옆 (%.2f, %.2f) 로 다가가 봄' % (q[0], q[1], vx, vy))
                if self.go(vx, vy, math.atan2(q[1] - vy, q[0] - vx)):
                    ok = True
                    break
            if ok:
                self.look(found, pend)
                S = self.settle(found)
        return S

    def numbered(self, S, keep, H):
        """확인한 것 (keep, 저장 이름·번호 그대로) + 새로 찾은 것 (S) -> 항목 목록. 새 식탁 번호 = 출발 자리에서 가까운 순, 빈 번호부터."""
        out = [dict(c) for c in keep]
        used = {int(c['number']) for c in keep if c.get('number')}
        if not any(c['kind'] == 'holder' for c in keep):
            for x, y, yw, dims, hits in S.get('holder', [])[:1]:
                out.append({'key': 'holder', 'kind': 'holder', 'x': x, 'y': y, 'yaw': yw, 'dims': list(dims), 'number': None,
                            'frames_agreed': hits})
        ref = H or (0.0, 0.0, 0.0)
        num = 1
        for x, y, yw, dims, hits in sorted(S.get('table', []), key=lambda t: math.hypot(t[0] - ref[0], t[1] - ref[1])):
            while num in used:
                num += 1
            used.add(num)
            out.append({'key': 'table%d' % num, 'kind': 'table', 'x': x, 'y': y, 'yaw': yw, 'dims': list(dims), 'number': num,
                        'frames_agreed': hits})
        return out

    def publish(self, S, keep=()):
        """위치 추정 노드에 넘김 (map 틀). 지도 파일은 save_on_find 일 때만 (11/26: 사람이 확인한 자리만 저장)."""
        items = self.numbered(S, keep, self.home_pose)
        self.furn_pub.publish(String(data=json.dumps(fp.localizer_list(items))))
        if self.save_on_find:
            fp.save_map(self.map_path, fp.map_doc(items, fp.home_of(self.poses_path), by='ts_furniture_finder find'))
        self.say('가구 등록: ' + ', '.join('%s (%.2f, %.2f, %.0f°)' % (o['key'], o['x'], o['y'], math.degrees(o['yaw'])) for o in items))

    # ---------------------------------------------------------------- 다시 찾기 (relearn) · 확인
    def _srv_relearn(self, req, res):
        if self.phase not in ('idle', ''):
            res.success, res.message = False, 'BT 가 일하는 중 (/ts/phase=%s) → 주문이 끝난 뒤 다시 찾기' % self.phase
            self.status('rejected', res.message)
            return res
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, '이미 찾는 중 (BUSY)'
            self.status('rejected', res.message)
            return res
        threading.Thread(target=self._relearn_thread, daemon=True).start()
        res.success, res.message = True, '다시 찾기 시작 (결과: /ts/furniture/proposal, 상태: /ts/furniture/status)'
        return res

    def _relearn_thread(self):
        self._scan_on()
        try:
            if self.relearn_turns > 0:
                self.set_phase('drive')           # 바퀴가 돌 때만 (지금 자리에서 보기만 하면 BT·팔 데몬 단계를 안 바꿈)
            self.status('relearning', '제자리에서 돌아보며 가구를 찾는 중' if self.relearn_turns > 0 else '지금 자리에서 보이는 가구를 찾는 중')
            self.proposal = None
            prop = self.relearn()
        except Exception as e:  # noqa: BLE001
            prop = None
            self.status('error', '다시 찾기 오류: %s' % e)
            self.say('다시 찾기 오류: %s' % e)
        finally:
            self._scan_off()
            if self.phase_pub is not None:
                self.set_phase('idle')
            self.busy.release()
        if prop:
            # 제안은 바퀴가 멈추고 (idle) 잠금을 푼 뒤에 낸다 (그 전에 온 확인을 '찾는 중' 으로 거절하지 않게)
            self.proposal = prop
            self.prop_pub.publish(String(data=json.dumps(prop, ensure_ascii=False)))
            self.status('proposal', '찾은 가구를 확인해 주세요: ' + ', '.join(
                '%s (%.2f, %.2f, %.0f°, %d 장)' % (o['key'], o['x'], o['y'], o['yaw_deg'], o['frames_agreed']) for o in prop['items']),
                proposal_id=prop['id'], complete=prop['complete'], missing=prop['missing'])

    def relearn(self):
        """지금 선 자리에서 360/relearn_turns 씩 돌며 보고 (Nav2 Spin, 마지막 회전으로 처음 방향), 모자라면 윤곽 옆으로 다가가 본 뒤
        처음 자리로 돌아온다 (Nav2). 반환 = 제안 (못 찾으면 None). 저장은 확인 때."""
        start = self.pose()
        if start is None:
            self.status('error', '위치를 모름 (/ts/localizer/map_to_odom, /odometry/filtered)')
            return None
        found, pend, frames = {}, [], 0
        if self.relearn_turns <= 0:
            frames += self.look(found, pend)
            S = self.settle(found)
            items = self.numbered(S, [], start)
            if not items:
                self.status('error', '지금 자리에서 식기함·식탁이 안 보임 (제안 없음). 가구가 라이다에 보이는 곳에서 다시', proposal_id=None)
                return None
            return self._proposal(items, frames, start)
        step = 2 * math.pi / max(1, self.relearn_turns)
        for i in range(max(1, self.relearn_turns)):
            frames += self.look(found, pend)
            self.say('다시 찾기: 돌아서 봄 (%d/%d)' % (i + 1, self.relearn_turns))
            if not self.turn(step):
                self.say('제자리 회전 실패 → 그 자리에서 계속')
        S = self.settle(found)
        moved = False
        if not self.enough(S):
            # 돌아보기로 모자라면 11/25 규칙 그대로 윤곽 옆으로 다가가 본다 (이미 한 바퀴 돌았으니 돌기는 건너뜀). '앞쪽' 거르기는 안 함
            S = self.wide_search(None, found, pend, turns=3)
            p = self.pose()
            moved = p is not None and math.hypot(p[0] - start[0], p[1] - start[1]) > 0.10
        items = self.numbered(S, [], start)
        if moved:
            self.say('다시 찾기: 처음 자리로 돌아감')
            if not self.go(start[0], start[1], start[2]):
                self.say('처음 자리로 못 돌아감 (Nav2) → 그 자리에서 끝')
        if not items:
            self.status('error', '식기함·식탁을 못 찾음 (제안 없음). LIMO 를 가구가 보이는 곳에 두고 다시 찾기', proposal_id=None)
            return None
        return self._proposal(items, frames, start)

    def _proposal(self, items, frames, start):
        pid = uuid.uuid4().hex[:8]
        prop = {'id': pid, 't': time.time(), 'frame': 'map',
                'items': [fp.proposal_item(o['key'], o['kind'], o['x'], o['y'], o['yaw'], o['dims'], o.get('frames_agreed', 0), frames,
                                           self.look_scans, o.get('number')) for o in items]}
        have_h = any(o['kind'] == 'holder' for o in items)
        n_t = sum(1 for o in items if o['kind'] == 'table')
        prop['complete'] = have_h and n_t >= self.want_tables
        prop['missing'] = ([] if have_h else ['holder']) + (['table'] * max(0, self.want_tables - n_t))
        prop['robot'] = [round(v, 4) for v in start]
        prop['expires_s'] = self.proposal_ttl
        return prop

    def _on_confirm(self, m):
        try:
            req = json.loads(m.data) if m.data.strip() else {}
            if not isinstance(req, dict):
                raise ValueError('JSON 객체가 아님')
        except ValueError as e:
            self.status('rejected', '확인 요청을 못 읽음: %s' % e)
            return
        if self.phase not in ('idle', ''):
            self.status('rejected', 'BT 가 일하는 중 (/ts/phase=%s) → 주문이 끝난 뒤 확인' % self.phase, proposal_id=req.get('proposal_id'))
            return
        if self.busy.locked():
            self.status('rejected', '찾는 중이라 확인을 못 받음 (끝난 뒤 다시)', proposal_id=req.get('proposal_id'))
            return
        prop = self.proposal
        items, why = fp.apply_confirm(prop, req, ttl_s=self.proposal_ttl)
        if items is None:
            if prop and not req.get('accept') and why.startswith('취소'):
                self.proposal = None
                self.status('cancelled', '저장 안 함 (지도 파일 그대로)', proposal_id=prop['id'])
            else:
                self.status('rejected', why, proposal_id=req.get('proposal_id') or (prop or {}).get('id'))
            return
        try:
            doc = fp.map_doc(items, fp.home_of(self.poses_path))
            fp.save_map(self.map_path, doc)
        except OSError as e:
            self.status('error', '지도 파일 저장 실패: %s' % e, proposal_id=prop['id'])
            return
        self.furn_pub.publish(String(data=json.dumps(fp.localizer_list(items))))
        self.proposal = None
        self.prop_pub.publish(String(data=json.dumps({'id': prop['id'], 'saved': True, 'items': []})))
        self.status('saved', '가구 자리를 저장함 (%s): %s' % (doc['saved'], ', '.join(
            '%s (%.2f, %.2f, %.0f°%s)' % (i['key'], i['x'], i['y'], math.degrees(i['yaw']), ', 고침' if i.get('corrected') else '')
            for i in items)), proposal_id=prop['id'], saved=doc['saved'], map_path=self.map_path)
        self.say('가구 자리 저장: %s' % self.map_path)


def main():
    rclpy.init()
    n = Finder()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
