#!/usr/bin/env python3
"""벽 지도로 위치 다시 찾기 (12/04, 간단판).

위치 추정 노드 (ts_localizer) 가 '위치 잃음' (/ts/localizer/state 의 lost) 일 때만, 지금 라이다 스캔을 벽 지도 (room_1204) 에 맞춰
LIMO 자세를 찾고 /initialpose (= RViz 2D Pose Estimate) 로 넘긴다. 위치 추정 노드는 그대로 두고 옆에서 돕기만 한다.

- 먼저 지금 추정 자세 근처에서 찾고 (빠름), 안 맞으면 방 전체 후보 자리 × 8 방향에서 찾는다.
- 넘기는 조건: 스캔 점의 fit_min 이상이 벽 5 cm 안 + 가운데 오차 med_max 아래 + (전역일 때) 다른 후보와 점수 차 margin 이상.
- 넘긴 뒤 cooldown 초 동안은 다시 안 넘긴다. 바퀴는 움직이지 않는다.
- 벽 지도는 식기함·식탁 자리를 뺀 것 (가구는 옮길 수 있으므로). 표는 노트북에서 build_wall_lookup.py 로 만든다.

토픽: 받음 /scan, /odometry/filtered, /ts/localizer/state, /ts/localizer/map_to_odom
      보냄 /initialpose, /ts/wall_reloc/state (JSON, 시도할 때마다)
실행: python3 ts_wall_reloc.py [--lookup 경로] [--poses 경로] [--dry]   (--dry = 계산만, /initialpose 안 보냄)
"""
import argparse
import json
import math
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

LASER_X = 0.103          # base_link -> laser_link (12/04 tf2_echo)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def wrap(t):
    return (t + math.pi) % (2 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Lookup:
    def __init__(self, path):
        z = np.load(path)
        self.nx, self.ny, self.dist = z['nx'], z['ny'], z['dist']
        self.ox, self.oy = map(float, z['origin'])
        self.res = float(z['res'])
        self.H, self.W = map(int, z['shape'])
        self.cands = z['cands']
        self.home_room = tuple(map(float, z['home_room']))

    def nearest(self, Q):
        # 칸 번호: 내림 (int 로 자르면 음수 쪽이 한 칸 밀려 ICP 가 매번 같은 쪽으로 3 cm 씩 끌림)
        u = np.floor((Q[:, 0] - self.ox) / self.res).astype(int)
        v = self.H - 1 - np.floor((Q[:, 1] - self.oy) / self.res).astype(int)
        ok = (u >= 0) & (u < self.W) & (v >= 0) & (v < self.H)
        u, v = np.clip(u, 0, self.W - 1), np.clip(v, 0, self.H - 1)
        d = np.where(ok, self.dist[v, u], 9.0)
        return np.stack([self.nx[v, u], self.ny[v, u]], 1), d


def tf(P, x, y, t):
    c, s = math.cos(t), math.sin(t)
    return np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]], 1)


def icp(L, P, x, y, t, iters=40, gates=(0.5, 0.2, 0.08)):
    n = len(gates)
    for k in range(iters):
        Q = tf(P, x, y, t)
        B, d = L.nearest(Q)
        m = d < gates[min(n - 1, k * n // iters)]
        if m.sum() < 30:
            return x, y, t, 0.0, 9.0
        A, B = Q[m], B[m]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[1] *= -1
            R = Vt.T @ U.T
        dt = math.atan2(R[1, 0], R[0, 0])
        tr = cb - R @ ca
        c, s = math.cos(dt), math.sin(dt)
        x, y, t = c * x - s * y + tr[0], s * x + c * y + tr[1], t + dt
    _, d = L.nearest(tf(P, x, y, t))
    return x, y, wrap(t), float((d < 0.05).mean()), float(np.median(d))


class WallReloc(Node):
    def __init__(self, a):
        super().__init__('ts_wall_reloc')
        self.a = a
        self.L = Lookup(a.lookup)
        hl = (yaml.safe_load(open(a.poses)) or {})['poses']['home']
        # room 틀 -> 위치 추정 map 틀: 출발 자리가 양쪽에서 같은 곳
        self.T = compose(tuple(map(float, hl)), inv(self.L.home_room))
        self.scan = self.odom = self.m2o = self.state = None
        self.last_send = 0.0
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(PoseStamped, '/ts/localizer/map_to_odom', lambda m: setattr(self, 'm2o', m), 10)
        self.create_subscription(String, '/ts/localizer/state', self._on_state, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.spub = self.create_publisher(String, '/ts/wall_reloc/state', 10)
        self.create_timer(a.period, self.tick)
        self.get_logger().info(f'벽 지도 위치 찾기 켜짐: 표 {a.lookup}, 후보 {len(self.L.cands)} 곳, '
                               f'{"계산만 (--dry)" if a.dry else "잃으면 /initialpose 로 넘김"}')

    def _on_state(self, m):
        try:
            self.state = json.loads(m.data)
        except ValueError:
            pass

    def points(self):
        m = self.scan
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.12) & (r < 8.0)
        P = np.stack([LASER_X + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], 1)
        return P[::max(1, len(P) // 400)]

    def guess_room(self):
        if self.m2o is None or self.odom is None:
            return None
        p, o = self.m2o.pose, self.odom.pose.pose
        m2o = (p.position.x, p.position.y, yaw_of(p.orientation))
        robot_map = compose(m2o, (o.position.x, o.position.y, yaw_of(o.orientation)))
        return compose(inv(self.T), robot_map)

    def tick(self):
        st = self.state or {}
        lost = bool(st.get('lost')) or st.get('x') is None
        if not lost or self.scan is None or time.monotonic() - self.last_send < self.a.cooldown:
            return
        P = self.points()
        if len(P) < 100:
            return self.report({'ok': False, 'why': 'scan_few', 'points': len(P)})
        t0 = time.monotonic()
        g = self.guess_room()
        best, how = None, None
        if g is not None:
            for dx, dy, dt in [(0, 0, 0), (0.3, 0, 0), (-0.3, 0, 0), (0, 0.3, 0), (0, -0.3, 0), (0, 0, 0.3), (0, 0, -0.3)]:
                r = icp(self.L, P, g[0] + dx, g[1] + dy, g[2] + dt)
                if best is None or r[3] > best[3]:
                    best, how = r, 'local'
        if best is None or best[3] < self.a.fit_min or best[4] > self.a.med_max:
            res = []
            Pc = P[::2]
            for cx, cy in self.L.cands:
                for k in range(8):
                    r = icp(self.L, Pc, float(cx), float(cy), k * math.pi / 4, iters=10, gates=(0.4, 0.15))
                    res.append(r)
            res.sort(key=lambda r: -r[3])
            refined = [icp(self.L, P, r[0], r[1], r[2]) for r in res[:6]]
            refined.sort(key=lambda r: -r[3])
            best, how = refined[0], 'global'
            other = next((r for r in refined[1:] if math.hypot(r[0] - best[0], r[1] - best[1]) > 0.5
                          or abs(wrap(r[2] - best[2])) > 0.5), None)
            margin = best[3] - (other[3] if other else 0.0)
            if margin < self.a.margin:
                return self.report({'ok': False, 'why': 'ambiguous', 'how': how, 'fit': round(best[3], 3),
                                    'margin': round(margin, 3), 'ms': int((time.monotonic() - t0) * 1000)})
        x, y, t, fit, med = best
        info = {'how': how, 'room': [round(x, 3), round(y, 3), round(t, 3)], 'fit': round(fit, 3), 'med': round(med, 3),
                'points': len(P), 'ms': int((time.monotonic() - t0) * 1000)}
        if fit < self.a.fit_min or med > self.a.med_max:
            return self.report(dict(info, ok=False, why='weak'))
        pm = compose(self.T, (x, y, t))
        info['map'] = [round(pm[0], 3), round(pm[1], 3), round(pm[2], 3)]
        if not self.a.dry:
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.scan.header.stamp
            msg.pose.pose.position.x, msg.pose.pose.position.y = pm[0], pm[1]
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pm[2] / 2), math.cos(pm[2] / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
            msg.pose.covariance[35] = 0.01
            self.pub.publish(msg)
            self.last_send = time.monotonic()
        self.report(dict(info, ok=True, sent=not self.a.dry))

    def report(self, d):
        d['t'] = round(time.time(), 2)
        self.spub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        (self.get_logger().info if d.get('ok') else self.get_logger().warn)('벽 지도 위치: ' + json.dumps(d, ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument('--lookup', default=os.path.join(here, 'maps', 'wall_lookup_1204.npz'))
    ap.add_argument('--poses', default=os.path.expanduser('~/.config/ts_demo/poses.yaml'))
    ap.add_argument('--period', type=float, default=2.0)
    ap.add_argument('--cooldown', type=float, default=10.0)
    ap.add_argument('--fit_min', type=float, default=0.70)
    ap.add_argument('--med_max', type=float, default=0.04)
    ap.add_argument('--margin', type=float, default=0.15)
    ap.add_argument('--dry', action='store_true')
    a, _ = ap.parse_known_args()
    rclpy.init()
    rclpy.spin(WallReloc(a))


if __name__ == '__main__':
    main()
