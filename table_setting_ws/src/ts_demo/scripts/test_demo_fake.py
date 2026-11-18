#!/usr/bin/env python3
"""demo_runner 의 가짜 세상 (ROS 없이 1명 4개 전체 흐름 시험): 바퀴 운동학 + 라이다·깊이 + 팔 응답을 흉내 낸다.

  python3 demo_runner.py run --fake [--items plate,cup,spoon,chopsticks] [--steps ...]
  FAKE_SPEED=3 (시계 배속, 기본 3)  FAKE_FAIL=pick:cup,place:spoon (그 물건 첫 시도를 일부러 실패)  FAKE_SEED=1

- 식기함: 종이컵 다리 4개 (반지름 3.5 cm) 위 60 x 40 판. 접시는 판 오른쪽 자리(holder_plate), 컵·수저는 판 왼쪽 자리(holder_cup).
- 1번 식탁: 실물(11/18)처럼 라이다에 다리가 아니라 곧은 옆면으로 보인다 = 65 x 61 직사각형 네 변.
- 라이다 ±110°, 0.88° 빔, 잡음 3 mm. 뒤쪽 ±110° 밖은 안 보인다.
- odom 은 일부러 틀리게: 출발 자세 (5 cm, -3 cm, 3°), 직진 +3 %, 회전 +5 %, 그리고 매 순간 잡음 (직진 2 %, 회전 3 %).
- 자리 기록: 식기함은 참값 + 1 cm 잡음, 식탁은 실물처럼 일부러 틀리게 (간격 10 cm, 앞뒤 6 cm, 3°) -> 옆면 직선으로 고치는지 본다.
- 팔: 놓을 때 (x, y) 를 LIMO 참 자세로 월드에 옮겨 놓인 자리를 기록 (팔 자체 오차 3 mm). 식탁 참 모양으로 배치 오차를 잰다.
"""
import math
import os
import tempfile
import threading
import time as _rt

import numpy as np

import __main__
if hasattr(__main__, 'Runner'):        # demo_runner.py run --fake 로 돌 때: 같은 모듈(__main__)을 써야 시계 배속이 실행기에도 걸린다
    dr = __main__
else:
    import demo_runner as dr


class ScaledTime:
    """시계 배속: time()·sleep() 만 k 배 빠르게 (demo_runner·lidar_align·align_station 이 모두 이 모듈의 time 을 쓰게 바꾼다)."""

    def __init__(self, k):
        self.k, self.r0 = float(k), _rt.time()

    def time(self):
        return self.r0 + (_rt.time() - self.r0) * self.k

    def monotonic(self):
        return self.time()

    def sleep(self, s):
        _rt.sleep(max(0.0, s) / self.k)

    def __getattr__(self, n):
        return getattr(_rt, n)


time = ScaledTime(float(os.environ.get('FAKE_SPEED', '3')))
for _m in (dr, dr.la, dr.als):
    _m.time = time

RNG = np.random.default_rng(int(os.environ.get('FAKE_SEED', '1')))
CUP_R = 0.035
ARM_X = 0.078            # 설정 layout.arm_x 와 같게 (참 자리 = 접시가 팔 앞에 오는 자리)
GAP = 0.03
TABLE_L, TABLE_W = 0.65, 0.61


def rect_legs(center_rel, half_x, half_y, station):
    """자리(station 월드 자세) 기준 판 가운데 center_rel 의 다리 4개 (월드)."""
    c = dr.compose(station, (center_rel[0], center_rel[1], 0.0))
    return [dr.compose(c, (sx * half_x, sy * half_y, 0.0))[:2] for sx in (-1, 1) for sy in (-1, 1)]


SEAT = (2.3, -1.4, -math.pi / 2)                        # 접시를 놓을 참 자리 (식탁이 LIMO 오른쪽, 간격 3 cm, 면 가운데가 LIMO 앞 ARM_X)
WORLD = {
    'home': (0.0, 0.0, 0.0),
    'holder_plate': (1.2, 0.6, 0.0),                    # 판이 LIMO 오른쪽
    'holder_cup': (1.2, -0.08, 0.0),                    # 같은 판의 반대쪽 (판이 LIMO 왼쪽)
    'table1_seat1': SEAT,
    'via_table': (1.9, -0.3, 0.0),                      # 식기함·식탁을 가로지르지 않게 (설정 via)
    'via_out': (2.9, -0.6, 0.0),
    'via_mid': (0.3, -0.45, 0.0),
}
RECORDED_ERR = {'table1_seat1': (0.06, 0.07, math.radians(3.0))}   # 실물처럼 틀린 자리 기록 (간격 10 cm)
LEGS = rect_legs((-0.05, -0.34), 0.235, 0.145, WORLD['holder_plate'])
# 1번 식탁 (월드): 면 가운데 = SEAT 기준 (ARM_X, -(0.11+GAP)). 긴 변(65)이 LIMO 와 나란함
T_MID = dr.compose(SEAT, (ARM_X, -(0.11 + GAP), 0.0))[:2]
T_U = np.array([math.cos(SEAT[2]), math.sin(SEAT[2])])           # 면 방향 (LIMO 앞)
T_N = np.array([math.sin(SEAT[2]), -math.cos(SEAT[2])])          # 식탁 안쪽 (LIMO 오른쪽)
_c = [np.array(T_MID) + su * TABLE_L / 2 * T_U + sn * TABLE_W * T_N for su, sn in ((-1, 0), (1, 0), (1, 1), (-1, 1))]
EDGES = [(_c[i], _c[(i + 1) % 4]) for i in range(4)]
T_R = np.array([T_N[1], -T_N[0]])                                # 손님 오른쪽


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
    for A, B in EDGES:                        # 선분과 빔의 교점
        A, B = np.array(A), np.array(B)
        e = B - A
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        w = A - np.array(o[:2])
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[0] * e[1] - w[1] * e[0]) / den
            sgm = (w[0] * d[:, 1] - w[1] * d[:, 0]) / den
        ok = (np.abs(den) > 1e-9) & (t > 0) & (sgm >= 0) & (sgm <= 1)
        r[ok] = np.minimum(r[ok], t[ok])
    r = r + RNG.normal(0, noise, n)
    r[r > rmax] = np.inf
    return list(r)


class FakeFeed(dr.EdgeFeed):
    def __init__(self, cfg, io):
        from collections import deque
        self.cfg, self.io = cfg, io
        self.lock = threading.RLock()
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
        cfg['via'] = {'table1_seat1': ['via_table'], 'holder_plate': ['via_out', 'via_mid'], 'holder_cup': ['via_out', 'via_mid'],
                      'home': ['via_out', 'via_mid']}
        cfg['depart_at'] = {}
        cfg['poses_path'] = os.path.join(tmp, 'poses.yaml')
        cfg['log_root'] = os.path.join(tmp, 'logs')
        lcfg['stations_path'] = os.path.join(tmp, 'stations.yaml')
        rec = {}
        for k, v in WORLD.items():
            e = RECORDED_ERR.get(k)
            if e is None and k.startswith('holder'):
                e = (RNG.normal(0, 0.01), RNG.normal(0, 0.01), math.radians(RNG.normal(0, 1.0)))
            rec[k] = [round(float(x), 4) for x in (dr.compose(v, e) if e else v)]
        dr.save_yaml(cfg['poses_path'], {'poses': rec})
        st = {}
        for k in ('holder_plate', 'holder_cup'):            # demo.sh teach 와 같은 계산 (참 자리에서 1 m 안 다리)
            rel = [dr.compose(dr.inv(WORLD[k]), (L[0], L[1], 0.0))[:2] for L in LEGS]
            st[k] = {'kind': 'lidar_legs', 'legs': [[round(p[0], 4), round(p[1], 4)] for p in rel if math.hypot(p[0] - 0.103, p[1]) < 1.0]}
        dr.save_yaml(lcfg['stations_path'], {'stations': st})   # 식탁은 가르치지 않음 (설정 edge_geom 으로 계산)
        self.true = WORLD['home']
        self.odom = dr.compose(WORLD['home'], (0.05, -0.03, math.radians(3.0)))   # 출발 때 이미 틀린 odom
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.vis, self.arm = None, {'busy': False}
        self.fail = {tuple(x.split(':')) for x in os.environ.get('FAKE_FAIL', '').split(',') if ':' in x}
        self.holding = None
        self.parks, self.placed_true = [], {}
        self.running = True
        threading.Thread(target=self._sim, daemon=True).start()
        print('[fake] 임시 폴더 %s, 시계 %.0f 배, 일부러 실패 %s' % (tmp, time.k, sorted(self.fail) or '없음'))

    def _sim(self):
        last = time.time()
        while self.running:
            now = time.time()
            dt, last = min(0.1, now - last), now
            v, w = self.cmd if now - self.cmd_t < 0.3 else (0.0, 0.0)
            self.true = dr.compose(self.true, (v * dt, 0.0, w * dt))
            nv, nw = 1.03 + RNG.normal(0, 0.02), 1.05 + RNG.normal(0, 0.03)
            self.odom = dr.compose(self.odom, (nv * v * dt, 0.0, nw * w * dt))
            time.sleep(0.02)

    def make_feed(self, lcfg):
        return FakeFeed(lcfg, self)

    def odom_pose(self):
        return self.odom

    def scan_raw(self):
        r = np.asarray(ray_scan(self.true))
        return -math.radians(110.0) + math.radians(0.8846) * np.arange(len(r)), r

    def depth_frame(self):     # 장애물 없는 먼 벽 (깊이 장애물 판단 자체는 실물 사진으로 따로 시험)
        return np.full((480, 640), 3000, np.uint16), [489.76, 0, 324.6, 0, 489.76, 210.8, 0, 0, 1]

    def color(self):           # 컬러는 흉내 안 냄 (밝기 검사는 건너뜀)
        return None

    def arm_traj(self, req):
        self.arm = {'busy': False, 'ros_run_id': req['id'], 'q': req['waypoints'][-1]['q']}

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
        key = (req['cmd'], req.get('object'))
        fail = key in self.fail
        self.fail.discard(key)
        if req['cmd'] == 'place' and not fail:
            p = dr.compose(self.true, (req['x'] + RNG.normal(0, 0.003), req['y'] + RNG.normal(0, 0.003), 0.0))[:2]
            self.placed_true[req['object']] = np.array(p)

        def done():
            time.sleep(15.0)       # 실물 pick carry 17 s, place 18.6 s (11/18)
            if req['cmd'] == 'pick':
                self.holding = None if fail else req.get('object')
            self.vis = {'id': req['id'], 'cmd': req['cmd'], 'ok': not fail, 'held': not fail, 'n_looks': 1,
                        'why': '일부러 실패 (FAKE_FAIL)' if fail else None, 'boxes': [[100, 100, 300, 300, 0.9]]}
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

    def true_gap(self):
        """지금 LIMO 와 식탁 옆면: (간격 m = 바퀴 바깥 ~ 면, 면 따라 LIMO 위치 (면 가운데 기준, 앞 +), 면과 각도 °)."""
        p = np.array(self.true[:2])
        lat = float((T_MID - p) @ T_N)
        return lat - 0.11, float((p - T_MID) @ T_U), math.degrees(dr.la.wrap(self.true[2] - SEAT[2]))

    def parked(self, name):
        if name.startswith('table'):
            g, a, yaw = self.true_gap()
            it = dr.item_of(name)
            want = -ARM_X - float(self.cfg['items'][it]['uv'][0]) if it else -ARM_X
            self.parks.append({'name': name, 'gap': g, 'along_err': a - want, 'yaw': yaw})
            print('[fake] %s 참 주차: 간격 %.1f cm (목표 3), 면 따라 %+.1f cm, 각도 %+.2f°' % (name, g * 100, (a - want) * 100, yaw))
        else:
            e = dr.compose(dr.inv(WORLD[name]), self.true)
            self.parks.append({'name': name, 'fwd': e[0], 'left': e[1], 'yaw': math.degrees(e[2])})
            print('[fake] %s 참 주차 오차: 앞뒤 %+.1f cm, 좌우 %+.1f cm, 회전 %+.2f°' % (name, e[0] * 100, e[1] * 100, math.degrees(e[2])))

    def placed(self, it, pl):
        p = self.placed_true.get(it)
        if p is None:
            return
        uv = self.cfg['items'][it]['uv']
        ideal = T_MID + uv[0] * T_R + uv[1] * T_N
        e = p - ideal
        inset = float((p - T_MID) @ T_N)
        g, a, yaw = self.true_gap()
        self.placed_true[it] = {'err_u': float(e @ T_R), 'err_v': float(e @ T_N), 'inset': inset, 'gap': g, 'yaw': yaw}
        print('[fake] %s 놓인 자리: 배치 오차 손님 좌우 %+.1f cm, 안쪽 %+.1f cm, 가장자리에서 %.1f cm (간격 %.1f cm)' % (
            it, 100 * e @ T_R, 100 * e @ T_N, 100 * inset, 100 * g))

    def report(self, rn):
        print('\n[fake] ===== 1명 자리 결과 (시계 %.0f 배, 시간은 가짜 세상 초) =====' % time.k)
        print('| 물건 | 결과 | 식기함 주차 s | 집기 s | 식탁 주차 s | 놓기 s | 물건 전체 s | 참 간격 cm | 배치 오차 좌우/안쪽 cm | 가장자리에서 cm |')
        print('|---|---|---|---|---|---|---|---|---|---|')
        for r in getattr(rn, 'items_done', []):
            p = self.placed_true.get(r['item'])
            p = p if isinstance(p, dict) else {}
            print('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
                r['item'], '성공' if r.get('ok') else '실패: %s' % r.get('why'), r.get('holder_s', '-'), r.get('pick_s', '-'),
                r.get('table_s', '-'), r.get('place_s', '-'), r.get('s', '-'),
                '%.1f' % (100 * p['gap']) if p else '-', '%+.1f / %+.1f' % (100 * p['err_u'], 100 * p['err_v']) if p else '-',
                '%.1f' % (100 * p['inset']) if p else '-'))
        print('[fake] 전체 %.0f s' % (time.time() - rn.t0))
        for k in self.parks:
            print('[fake] 주차 %s' % {kk: (round(v * 100, 1) if kk in ('gap', 'along_err', 'fwd', 'left') else (round(v, 2) if isinstance(v, float) else v))
                                     for kk, v in k.items()})

    def close(self):
        self.running = False
        rel = {k: dr.compose(dr.inv(WORLD[k]), self.true) for k in WORLD}
        k = min(rel, key=lambda n: math.hypot(*rel[n][:2]))
        e = rel[k]
        print('[fake] 끝난 참 자세: %s 기준 앞뒤 %+.1f cm, 좌우 %+.1f cm, 회전 %+.1f°' % (k, e[0] * 100, e[1] * 100, math.degrees(e[2])))
