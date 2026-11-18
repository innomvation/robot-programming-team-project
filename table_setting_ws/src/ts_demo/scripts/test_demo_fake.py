#!/usr/bin/env python3
"""demo_runner 의 가짜 세상 (ROS 없이 전체 흐름 시험): 바퀴 운동학 + 라이다·깊이 카메라 다리 + 팔 응답을 흉내 낸다.

  python3 demo_runner.py run --fake [--steps ...]

- 식기함·식탁 다리 = 종이컵 (반지름 3.5 cm) 직사각형. 라이다는 ±110°, 0.88° 빔, 잡음 3 mm.
- odom 은 일부러 틀리게: 출발 자세 오차 (5 cm, -3 cm, 3°), 직진 3% 길게, 회전 5% 크게 -> 자세 고치기(멀리 찾기·주차 뒤 anchor)를 시험.
- 자리 기록·가르친 다리는 참 위치에서 계산해 임시 파일에 쓴다 (실물에서는 demo.sh pose / teach).
- 결과: 마지막에 각 자리의 참 주차 오차를 출력.
"""
import math
import os
import tempfile
import threading
import time

import numpy as np

import demo_runner as dr

RNG = np.random.default_rng(1)
CUP_R = 0.035


def rect_legs(center_rel, half_x, half_y, station):
    """자리(station 월드 자세) 기준 판 가운데 center_rel 의 다리 4개 (월드)."""
    c = dr.compose(station, (center_rel[0], center_rel[1], 0.0))
    return [dr.compose(c, (sx * half_x, sy * half_y, 0.0))[:2] for sx in (-1, 1) for sy in (-1, 1)]


WORLD = {
    'home': (0.0, 0.0, 0.0),
    'holder_plate': (1.2, 0.6, 0.0),                    # 판이 LIMO 오른쪽
    'table1_seat1': (2.3, -1.4, -math.pi / 2),          # 식탁이 LIMO 오른쪽
    'via_table': (1.9, -0.3, 0.0),                      # 식기함·식탁을 가로지르지 않게 (설정 via)
    'via_out': (2.9, -0.6, 0.0),
}
LEGS = (rect_legs((-0.05, -0.34), 0.235, 0.145, WORLD['holder_plate'])
        + rect_legs((0.0, -0.445), 0.27, 0.25, WORLD['table1_seat1']))


class Scan:
    def __init__(self, ranges):
        self.ranges = ranges
        self.angle_min = -math.radians(110.0)
        self.angle_increment = math.radians(0.8846)


def ray_scan(pose, origin=(0.103, 0.0), fov=110.0, inc=0.8846, rmax=8.0, noise=0.003):
    o = dr.compose(pose, (origin[0], origin[1], 0.0))
    n = int(2 * fov / inc) + 1
    a = pose[2] - math.radians(fov) + math.radians(inc) * np.arange(n)
    r = np.full(n, np.inf)
    d = np.stack([np.cos(a), np.sin(a)], axis=1)
    for L in LEGS:
        oc = np.array(o[:2]) - np.array(L)
        b = d @ oc
        cc = oc @ oc - CUP_R ** 2
        disc = b * b - cc
        hit = disc > 0
        t = -b - np.sqrt(np.where(hit, disc, 0))
        ok = hit & (t > 0)
        r[ok] = np.minimum(r[ok], t[ok])
    r = r + RNG.normal(0, noise, n)
    r[r > rmax] = np.inf
    return list(r)


class FakeFeed(dr.la.LidarFeed):
    def __init__(self, cfg, io):
        from collections import deque
        self.cfg, self.io = cfg, io
        self.lock = threading.Lock()
        self.status = {'ok': False}
        self.history = deque(maxlen=300)
        self.seq, self.station, self.stations, self._mtime, self.prior = 0, None, {}, None, None
        self.running = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        self.wait_ready(3.0)

    def _loop(self):
        while self.running:
            self._on_scan(Scan(ray_scan(self.io.true)))
            time.sleep(0.1)

    def close(self):
        self.running = False


class FakeIO:
    def __init__(self, cfg, lcfg):
        self.cfg, self.lcfg = cfg, lcfg
        tmp = tempfile.mkdtemp(prefix='ts_demo_fake_')
        cfg['via'] = {'table1_seat1': ['via_table'], 'home': ['via_out', 'via_table']}
        cfg['poses_path'] = os.path.join(tmp, 'poses.yaml')
        cfg['log_root'] = os.path.join(tmp, 'logs')
        lcfg['stations_path'] = os.path.join(tmp, 'stations.yaml')
        dr.save_yaml(cfg['poses_path'], {'poses': {k: list(v) for k, v in WORLD.items()}})
        st = {}
        for k in ('holder_plate', 'table1_seat1'):
            rel = [dr.compose(dr.inv(WORLD[k]), (L[0], L[1], 0.0))[:2] for L in LEGS]
            legs = [[round(p[0], 4), round(p[1], 4)] for p in rel if math.hypot(p[0] - 0.103, p[1]) < 1.0]
            st[k] = {'kind': 'lidar_legs', 'legs': legs}
        dr.save_yaml(lcfg['stations_path'], {'stations': st})
        self.true = WORLD['home']
        self.odom = dr.compose(WORLD['home'], (0.05, -0.03, math.radians(3.0)))   # 출발 때 이미 틀린 odom
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.vis, self.arm = None, {'busy': False}
        self.running = True
        threading.Thread(target=self._sim, daemon=True).start()
        print('[fake] 임시 폴더 %s' % tmp)

    def _sim(self):
        dt = 0.02
        while self.running:
            v, w = self.cmd if time.time() - self.cmd_t < 0.3 else (0.0, 0.0)
            self.true = dr.compose(self.true, (v * dt, 0.0, w * dt))
            self.odom = dr.compose(self.odom, (1.03 * v * dt, 0.0, 1.05 * w * dt))
            time.sleep(dt)

    def make_feed(self, lcfg):
        return FakeFeed(lcfg, self)

    def odom_pose(self):
        return self.odom

    def scan_raw(self):
        r = np.asarray(ray_scan(self.true))
        return -math.radians(110.0) + math.radians(0.8846) * np.arange(len(r)), r

    def depth_frame(self):     # 장애물 없는 먼 벽 (깊이 장애물 판단 자체는 실물 사진으로 따로 시험)
        return np.full((480, 640), 3000, np.uint16), [489.76, 0, 324.6, 0, 489.76, 210.8, 0, 0, 1]

    def color(self):
        return None

    def depth_legs(self, lcfg):
        cam = (0.23, 0.02)
        r = ray_scan(self.true, origin=cam, fov=33.0, inc=0.25, rmax=3.2, noise=0.005)
        c = dict(lcfg, lidar_offset_x_m=cam[0], lidar_offset_y_m=cam[1], max_range_m=3.2, leg_min_points=3)
        legs, _ = dr.la.detect_legs(r, -math.radians(33.0), math.radians(0.25), c)
        return legs, -0.10

    def send(self, v, w):
        self.cmd, self.cmd_t = (v, w), time.time()

    def arm_status(self):
        return self.arm

    def vision(self):
        return self.vis

    def arm_req(self, req):
        def done():
            time.sleep(1.0)
            self.vis = {'id': req['id'], 'cmd': req['cmd'], 'ok': True, 'held': True, 'n_looks': 1}
        threading.Thread(target=done, daemon=True).start()

    def arm_stop(self):
        print('[fake] /ts/arm/stop')

    def say(self, text):
        print('[fake] say: %s' % text)

    def stop_requested(self):
        return False

    def snap(self, path):
        return False

    def wrist_files(self, rid, dst):
        return []

    def parked(self, name):
        e = dr.compose(dr.inv(WORLD[name]), self.true)
        print('[fake] %s 참 주차 오차: 앞뒤 %+.1f cm, 좌우 %+.1f cm, 회전 %+.2f°' % (name, e[0] * 100, e[1] * 100, math.degrees(e[2])))

    def close(self):
        self.running = False
        rel = {k: dr.compose(dr.inv(WORLD[k]), self.true) for k in WORLD}
        k = min(rel, key=lambda n: math.hypot(*rel[n][:2]))
        e = rel[k]
        print('[fake] 끝난 참 자세: %s 기준 앞뒤 %+.1f cm, 좌우 %+.1f cm, 회전 %+.1f°' % (k, e[0] * 100, e[1] * 100, math.degrees(e[2])))
