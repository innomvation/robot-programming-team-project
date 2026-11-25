#!/usr/bin/env python3
"""가구 찾기 (LIMO 혼자, 11/25 리드: "애매하면 다가가 다시 본다", 클로드·사람 없이). 서비스 /ts/find_furniture (std_srvs/Trigger).

순서 (식기함 1 개 + 식탁 want_tables 개를 다 알 때까지):
  1. 제자리에서 라이다 look_scans 장을 판별 (scripts/geom_detect.py, 크기 = 식기함 60x40 / 식탁 65x61 ± 3 cm).
     크기로 애매하면 (보이는 변 60~61 cm 는 두 가구 모두에 맞음) 그 변 점의 반사 세기로 가른다:
     검은 스커트 식기함 < refl_split < 흰 스커트 식탁 (11/25 실물: 식기함 약 5~10, 식탁 약 40~50).
     같은 가구가 hits_min 장 넘게 같은 자리 (5 cm, 6°) 로 나오면 등록.
  2. 모자라면 제자리에서 돌아 다른 쪽을 본다 (Nav2 Spin 120° 씩, 한 바퀴).
  3. 그래도 모자라면 아직 못 가린 윤곽 (애매·한 끝·식탁 방향 두 가지) 으로 다가가, 그 가운데에서 view_m 떨어진 45° 옆 자리에서 다시 본다
     (Nav2 NavigateToPose, 최대 approach_max 곳). 다른 변·모서리가 보이면 가려진다.
  4. 찾은 가구를 위치 추정 노드에 넘기고 (/ts/localizer/furniture, map 틀) 지도 파일 (~/.config/ts_demo/map.yaml, 출발 자리 기준) 에 저장.
     다음 부팅부터는 지도에서 바로 시작한다.
바퀴는 Nav2 (Spin·NavigateToPose) 로만 움직인다 (정지 구역·costmap 을 그대로 거침). 후진 없음.
  python3 ts_furniture_finder.py [--ros-args -p want_tables:=1]
"""
import json
import math
import os
import sys
import threading
import time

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
import geom_detect as gd  # noqa: E402


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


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
        self.view_m = float(P('view_m', 1.1))
        self.approach_max = int(P('approach_max', 3))
        self.lidar_x = float(P('lidar_x', 0.103))
        self.map_path = os.path.expanduser(P('map_path', '~/.config/ts_demo/map.yaml'))
        self.poses_path = os.path.expanduser(P('poses_path', '~/.config/ts_demo/poses.yaml'))
        self.cb = ReentrantCallbackGroup()
        self.scan = None
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data, callback_group=self.cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.known_map = []
        self.create_subscription(String, '/ts/localizer/furniture_list', self._on_list, latched, callback_group=self.cb)
        self.furn_pub = self.create_publisher(String, '/ts/localizer/furniture', latched)
        self.state_pub = self.create_publisher(String, '/ts/find_furniture/state', 10)
        # TF 수신기는 쓰지 않는다 (11/25 실물: 파이썬 TF 수신기가 Jetson CPU 를 많이 먹어 Nav2 TF 가 늦어짐).
        # map 자리 = 위치 추정 노드의 map->odom ∘ odom
        self.m2o, self.odom = None, None
        self.create_subscription(PoseStamped, '/ts/localizer/map_to_odom', self._on_m2o, 10, callback_group=self.cb)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'odom', m), 10, callback_group=self.cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.spin = ActionClient(self, Spin, 'spin', callback_group=self.cb)
        self.busy = threading.Lock()
        self.create_service(Trigger, '/ts/find_furniture', self._srv, callback_group=self.cb)
        self.get_logger().info('가구 찾기 준비 (/ts/find_furniture): 식기함 1 + 식탁 %d, 반사 경계 %.0f' % (self.want_tables, self.refl_split))

    # ---------------------------------------------------------------- 보조
    def _on_list(self, m):
        try:
            self.known_map = json.loads(m.data)
        except ValueError:
            pass

    def say(self, text):
        self.get_logger().info(text)
        self.state_pub.publish(String(data=text))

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
    def look(self, found, pend):
        """look_scans 장을 판별해 found[kind] 에 (map 자세, dims) 를 쌓고, 못 가린 윤곽의 map 가운데를 pend 에 더한다."""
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
            det = gd.detect(m.angle_min, m.angle_increment, ranges, self.lidar_x)
            Pts = det['features']['P']
            lines = det['features']['lines']
            for f in det['feats']:
                cands = [c for c in f.get('cands') or [] if not c.get('reject')]
                if not cands:
                    # 끝이 잘린 변 (비스듬함·가려짐·시야 끝): 가구 변 길이 (≤ 65 cm + 허용) 안이고 3 m 안이면 다가가 볼 후보
                    for li in f.get('lines') or ():
                        ln = lines[li]
                        mid = (np.asarray(ln['p0']) + np.asarray(ln['p1'])) / 2
                        if 0.25 <= ln['len'] <= 0.70 and float(np.hypot(*mid)) < 3.0:
                            w = compose(rp, (float(mid[0]), float(mid[1]), 0.0))
                            pend.append((w[0], w[1], self._line_refl(ln, inten)))
                    continue
                kind = f.get('kind')
                if kind not in ('holder', 'table') and inten is not None and len(Pts) == len(inten):
                    kind = self._by_refl(cands, Pts, inten)
                pick = [c for c in cands if c['kind'] == kind] if kind in ('holder', 'table') else []
                if len(pick) > 1:
                    # 변 하나만 보이면 가운데가 그 변 앞·뒤 두 후보가 된다 → 보이는 변 너머 (LIMO 에서 먼 쪽) 가 가구
                    # (11/25 실물 녹화: 식탁 변을 '식탁' 으로 190 번 판별했는데 후보가 둘이라 매번 버렸음)
                    far = max(pick, key=lambda c: math.hypot(c['center'][0], c['center'][1]))
                    near = min(pick, key=lambda c: math.hypot(c['center'][0], c['center'][1]))
                    if math.hypot(far['center'][0] - near['center'][0], far['center'][1] - near['center'][1]) > 0.15:
                        pick = [far]
                if len(pick) == 1:
                    c = pick[0]
                    w = compose(rp, (c['center'][0], c['center'][1], c['yaw']))
                    found.setdefault(kind, []).append((w[0], w[1], rect_yaw(w[2]), list(c['dims'])))
                else:
                    c = cands[0]
                    w = compose(rp, (c['center'][0], c['center'][1], 0.0))
                    lr = [self._line_refl(lines[li], inten) for li in f.get('lines') or ()]
                    pend.append((w[0], w[1], next((x for x in lr if x is not None), None)))
        return n

    def _line_refl(self, ln, inten):
        """직선 조각 점들의 반사 세기 가운데값 (없으면 None)."""
        if inten is None:
            return None
        b0, b1 = ln['beams']
        v = inten[min(b0, b1):max(b0, b1) + 1]
        v = v[np.isfinite(v) & (v > 0)]
        return float(np.median(v)) if len(v) >= 3 else None

    def _by_refl(self, cands, Pts, inten):
        """애매한 윤곽: 후보 직사각형 테두리 4 cm 안 점의 반사 세기 가운데값으로 식기함(검정)·식탁(흰색)을 가른다."""
        c = cands[0]
        cx, cy, yw = c['center'][0], c['center'][1], c['yaw']
        hx, hy = c['dims'][0] / 2, c['dims'][1] / 2
        d = Pts - np.array([cx, cy])
        u = d @ np.array([math.cos(yw), math.sin(yw)])
        v = d @ np.array([-math.sin(yw), math.cos(yw)])
        edge = (np.abs(np.abs(u) - hx) < 0.04) & (np.abs(v) < hy + 0.04) | (np.abs(np.abs(v) - hy) < 0.04) & (np.abs(u) < hx + 0.04)
        ok = edge & np.isfinite(inten) & (inten > 0)
        if ok.sum() < 5:
            return None
        med = float(np.median(inten[ok]))
        return 'table' if med > self.refl_split else 'holder'

    def settle(self, found):
        """쌓인 판별을 가구별로 묶어 hits_min 넘는 것만 (가운데값)."""
        out = {}
        for kind, L in found.items():
            groups = []
            for p in L:
                for g in groups:
                    q = g[0]
                    if math.hypot(p[0] - q[0], p[1] - q[1]) < 0.05 and abs(wrap(2 * (p[2] - q[2]))) / 2 < math.radians(6):
                        g.append(p)
                        break
                else:
                    groups.append([p])
            good = sorted([g for g in groups if len(g) >= self.hits_min], key=len, reverse=True)
            out[kind] = [(float(np.median([p[0] for p in g])), float(np.median([p[1] for p in g])),
                          float(np.median([p[2] for p in g])), g[0][3], len(g)) for g in good]
        return out

    def enough(self, S):
        return len(S.get('holder', [])) >= 1 and len(S.get('table', [])) >= self.want_tables

    # ---------------------------------------------------------------- 서비스
    def _srv(self, req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, '이미 찾는 중'
            return res
        try:
            res.success, res.message = self.run()
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, '오류: %s' % e
        finally:
            self.busy.release()
        self.say(('가구 찾기 끝: ' if res.success else '가구 찾기 실패: ') + res.message)
        return res

    def home(self):
        """출발 자리 (map) = 가구 찾기를 시작한 순간의 LIMO 자리. 주문은 LIMO 를 출발 자리에 두고 한다.
        11/25 실물: poses.yaml home 은 odom 기록이라 위치 추정의 map 과 몇 m·수십 도 어긋나 '앞쪽' 거르기가 반대로 됨."""
        return self.pose()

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

    def run(self):
        found, pend = {}, []
        H = self.home()
        self.say('가구 찾기: 제자리에서 봄 (출발 자리 %s)' % (('(%.2f, %.2f, %.0f°)' % (H[0], H[1], math.degrees(H[2]))) if H else '모름'))
        self.look(found, pend)
        S = self.settle(found)
        tried, turns = [], 0
        while not self.enough(S):
            rp = self.pose()
            known = [p for k in S for p in S[k]]
            cand = [q for q in pend if self.front_ok(q, H) and all(math.hypot(q[0] - k[0], q[1] - k[1]) > 0.5 for k in known)
                    and all(math.hypot(q[0] - t[0], q[1] - t[1]) > 0.4 for t in tried)]
            if (not cand or len(tried) >= self.approach_max) and turns < 3:
                # 앞쪽에 볼 것이 없을 때만 돌아본다 (11/25 실물: 돌아본 뒤 선반·벽 조각으로 다가가 반대쪽으로 감)
                turns += 1
                self.say('가구 찾기: 돌아서 봄 (%d/3)' % turns)
                if not self.turn(math.radians(120)):
                    self.say('제자리 회전 실패 → 그 자리에서 계속')
                self.look(found, pend)
                S = self.settle(found)
                continue
            if not cand or rp is None or len(tried) >= self.approach_max:
                break
            q = min(cand, key=lambda q: (self.furniture_like(q), math.hypot(q[0] - rp[0], q[1] - rp[1])))
            tried.append(q)
            a = math.atan2(rp[1] - q[1], rp[0] - q[0])
            ok = False
            for side in (math.radians(45), math.radians(-45)):      # 45° 옆에서 보면 다른 변·모서리가 보인다
                vx, vy = q[0] + self.view_m * math.cos(a + side), q[1] + self.view_m * math.sin(a + side)
                self.say('가구 찾기: 못 가린 윤곽 (%.2f, %.2f) 옆 (%.2f, %.2f) 로 다가가 봄' % (q[0], q[1], vx, vy))
                if self.go(vx, vy, math.atan2(q[1] - vy, q[0] - vx)):
                    ok = True
                    break
            if ok:
                self.look(found, pend)
                S = self.settle(found)
        if not S.get('holder') and not S.get('table'):
            return False, '식기함·식탁을 못 찾음'
        self.publish(S)
        miss = []
        if not S.get('holder'):
            miss.append('식기함')
        if len(S.get('table', [])) < self.want_tables:
            miss.append('식탁 %d/%d' % (len(S.get('table', [])), self.want_tables))
        msg = ', '.join('%s %d' % ({'holder': '식기함', 'table': '식탁'}[k], len(v)) for k, v in S.items() if v)
        return (not miss), msg + ((' (모자람: %s)' % ', '.join(miss)) if miss else '')

    def publish(self, S):
        """위치 추정 노드에 넘김 + 지도 파일 저장 (출발 자리 기준). 식탁 번호 = 출발 자리에서 가까운 순."""
        poses = (yaml.safe_load(open(self.poses_path)) or {}).get('poses') or {} if os.path.exists(self.poses_path) else {}
        H = tuple(poses.get('home') or (0.0, 0.0, 0.0))
        out, fur = [], []
        tabs = sorted(S.get('table', []), key=lambda t: math.hypot(t[0] - H[0], t[1] - H[1]))
        for kind, items in (('holder', S.get('holder', [])[:1]), ('table', tabs)):
            for i, (x, y, yw, dims, hits) in enumerate(items, 1):
                num = i if kind == 'table' else None
                key = kind if kind == 'holder' else 'table%d' % i
                out.append({'kind': kind, 'center': [x, y], 'yaw': yw, 'dims': dims, 'verified': True, 'key': key, 'number': num})
                f = compose(inv(H), (x, y, yw))
                e = {'id': key, 'kind': kind, 'x': round(f[0], 4), 'y': round(f[1], 4), 'yaw': round(f[2], 5),
                     'w': float(dims[0]), 'h': float(dims[1]), 'hits': int(hits)}
                if num:
                    e['number'] = num
                fur.append(e)
        self.furn_pub.publish(String(data=json.dumps(out)))
        if os.path.exists(self.map_path):
            os.replace(self.map_path, self.map_path + '.bak')
        yaml.safe_dump({'frame': 'home', 'furniture': fur, 'saved': time.strftime('%Y-%m-%dT%H:%M:%S'), 'by': 'ts_furniture_finder'},
                       open(self.map_path, 'w'), allow_unicode=True)
        self.say('가구 등록: ' + ', '.join('%s (%.2f, %.2f, %.0f°)' % (o['key'], o['center'][0], o['center'][1], math.degrees(o['yaw'])) for o in out))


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
