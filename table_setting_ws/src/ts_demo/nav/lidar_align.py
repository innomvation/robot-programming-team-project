#!/usr/bin/env python3
"""라이다로 식기함(식탁) 다리를 보고 가르친 자리에 평행 주차 (가르치고 되돌아가기, teach & repeat).

ArUco 판(aruco_align.py)과 명령·바퀴 제어·안전·BT 액션 서버(align_station.py, align_server.py)는 같고,
측정만 카메라 마커 대신 /scan 의 다리(종이컵) 점 묶음이다 (팀장 결정 11-17: 아루코 안 씀). ROS 2 (rclpy) 필요.

  python3 lidar_align.py legs                       # 지금 보이는 다리 후보 (base_link, m)
  python3 lidar_align.py teach holder_a             # 지금 자리를 기준으로 저장 (보이는 다리 위치)
  python3 lidar_align.py measure holder_a           # 기준과의 오차 (앞뒤·좌우·회전) 를 계속 출력
  python3 lidar_align.py align holder_a [--dry-run] # 바퀴로 맞추기 (실물은 'yes' 확인)
  python3 lidar_align.py serve [--dry-run]          # BT 용 액션 서버 /ts/align_to_station
  python3 lidar_align.py --profile sim ...          # Webots (설정 파일 lidar_align.yaml 의 sim 묶음)

측정: 한 스캔에서 거리가 확 바뀌는 곳으로 점을 나누고, 폭 2~12 cm·점 3개 이상·양옆보다 가까운 묶음을 "다리"로 본다.
다리 중심 = 반지름을 아는 원을 점에 맞춘 중심. 가르친 다리들과 지금 다리들을 짝지어(두 다리 사이 거리가 같은 짝)
2D 강체 정합(회전 + 이동, 최소제곱)으로 "지금 LIMO 가 가르친 자리에서 얼마나 떨어져 있나" (앞 x, 왼쪽 y, 회전) 를 낸다.
다리가 2개만 보여도 된다 (2개면 앞뒤·좌우·회전 3개가 모두 정해진다).

출력 (LIMO 기준, 가르친 자리와의 차이):  앞뒤 + = 기준보다 앞에 있다, 좌우 + = 왼쪽에 있다, 회전 + = 왼쪽(반시계)으로 돌아 있다.
"""
import argparse
import math
import os
import signal
import sys
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import align_station as als  # noqa: E402  (바퀴 제어·안전·액션 서버 공용)

NODE_PREFIX = 'lidar_align'
CONFIG_CANDIDATES = [
    os.path.expanduser('~/.config/ts_lidar/config.yaml'),
    os.path.join(HERE, 'lidar_align.yaml'),
    os.path.join(HERE, '..', 'config', 'lidar_align.yaml'),
]

DEFAULTS = {
    'scan_topic': '/scan',
    # 라이다 위치 (base_link 기준). 실물 11-17: frame laser_link, base_link 앞 0.103 m (시뮬 LimoOmx.proto 도 같음)
    'lidar_offset_x_m': 0.103,
    'lidar_offset_y_m': 0.0,
    'lidar_yaw_deg': 0.0,
    'stations_path': '~/.config/ts_lidar/stations.yaml',
    # ---- 다리 찾기
    'max_range_m': 1.5,          # 이보다 먼 점은 쓰지 않는다
    'teach_range_m': 1.0,        # 가르칠 때 이 거리 안의 다리만 저장
    'jump_m': 0.04,              # 이웃 점과 거리 차이가 이보다 크면 다른 묶음
    'leg_min_width_m': 0.015,    # 다리 묶음 폭 (첫 점~끝 점)
    'leg_max_width_m': 0.12,
    'leg_min_points': 3,
    'leg_radius_m': 0.035,       # 라이다 높이에서 다리(종이컵) 반지름 (가정: 컵 입구 7 cm). 가르친 값과 비교하므로 조금 틀려도 됨
    'match_tol_m': 0.03,         # 가르친 다리와 짝지을 때 허용 거리 차이
    'max_offset_m': 0.30,        # 이보다 멀리/많이 어긋난 해는 버린다 (다리 2개가 서로 바뀐 해 등)
    'max_offset_deg': 35.0,
    'teach_seconds': 2.0,
    # ---- 바퀴로 맞추기 (align / serve, align_station.py 와 같은 이름)
    'cmd_vel_topic': '/cmd_vel',
    'cmd_vel_stamped': False,
    'odom_topic': None,
    'action_name': '/ts/align_to_station',
    'max_linear': 0.03,          # m/s (팀장 지시 11-16)
    'max_angular': 0.15,         # rad/s
    'min_linear': 0.006,
    'min_angular': 0.03,
    'max_fwd_m': 0.08,           # 한 번 맞추기 총량 (명령 적분, 시작 자리 기준)
    'max_side_m': 0.08,
    'max_turn_deg': 15.0,
    'tol_xy_m': 0.01,            # 앞뒤 허용 오차
    'tol_side_m': 0.01,          # 좌우 허용 오차
    'tol_yaw_deg': 1.0,          # 회전 허용 오차 (라이다 2점 정합은 회전도 튼튼해서 ArUco 처럼 2.5° 로 늘리지 않는다)
    'lost_timeout_s': 0.5,
    'time_limit_s': 45.0,        # 옆으로 옮기기(돌기 3번 + 직진 3번)에 약 25 s 걸려 20 s 로는 모자람
    'k_linear': 1.5,             # 직진 P 이득 (1/s)
    'k_angular': 1.5,            # 회전 P 이득 (1/s)
    'k_heading': 2.0,            # 직진 중 방향 유지 이득
    'seg_tol_m': 0.003,          # 한 동작(직진) 끝 판정
    'seg_tol_deg': 0.3,          # 한 동작(회전) 끝 판정
    'control_hz': 20.0,
    'settle_s': 0.6,
    'check_frames': 8,           # 끝 판정에 평균할 스캔 수 (10 Hz)
    'max_rounds': 3,             # 계획-움직이기-판정을 최대 몇 번
    'side_attempts': 1,          # (AlignController 공용 키, 라이다 판은 max_rounds 를 쓴다)
    'side_alpha_deg': 14.0,      # 옆으로 옮길 때 비스듬히 가는 최대 각도
    'turn_margin_deg': 2.5,      # 계획할 때 회전 제한에서 남겨 두는 여유 (회전이 1~2° 넘어감 + 측정 잡음)
    'fwd_margin_m': 0.005,
    'cmd_limit_factor': 2.0,     # 명령 적분(예비 검사) 제한 = 이 배수 x 위 제한. 주 검사는 라이다로 잰 이동량
    'fov_deg': 110.0,            # 라이다 시야 ±(°). 계획한 길에서 다리가 이 안에 2개 이상, 서로 안 가려야 함
    'min_visible_deg': 2.7,      # 다리가 다른 다리에 가려지고 남은 폭이 이 각도(빔 3개 = 3 x 0.89°) 이상이어야 보인다고 봄
    # 판 가장자리 검사 (계획 단계): 가르친 자리에서 LIMO 옆면과 판 가장자리 간격. null 이면 검사 안 함.
    # LIMO 가 비스듬히 서면 앞/뒤 모서리가 판 쪽으로 (반길이 x sin 각도) 만큼 나간다.
    'board_gap_m': None,
    'board_margin_m': 0.005,     # 모서리와 판 가장자리 최소 간격
    'body_half_length_m': 0.161, # LIMO 몸통 반길이·반폭 (LIMO PRO 322 x 220 mm, 가정)
    'body_half_width_m': 0.11,
}


# ---------------------------------------------------------------- 설정·파일

def load_config(args):
    import aruco_align as aa   # load_yaml / save_yaml 공용
    path = getattr(args, 'config', None) or os.environ.get('TS_LIDAR_CONFIG')
    if not path:
        path = next((p for p in CONFIG_CANDIDATES if os.path.exists(p)), None)
    raw = aa.load_yaml(path) if path else {}
    profile = getattr(args, 'profile', None) or os.environ.get('TS_LIDAR_PROFILE') or raw.get('profile', 'real')
    cfg = dict(DEFAULTS)
    cfg.update({k: v for k, v in raw.items() if k in DEFAULTS})
    prof = (raw.get('profiles') or {}).get(profile)
    if raw.get('profiles') and prof is None:
        raise SystemExit('설정 %s 에 profiles.%s 가 없음' % (path, profile))
    cfg.update({k: v for k, v in (prof or {}).items() if k in DEFAULTS})
    for k in DEFAULTS:
        v = getattr(args, k, None)
        if v is not None:
            cfg[k] = v
    cfg['stations_path'] = os.path.expanduser(cfg['stations_path'])
    cfg['_config_path'] = path
    cfg['_profile'] = profile
    return cfg


def load_stations(cfg):
    import aruco_align as aa
    return (aa.load_yaml(cfg['stations_path']) or {}).get('stations', {}) or {}


# ---------------------------------------------------------------- 기하 (순수 계산, ROS 없음)

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_points(ranges, angle_min, angle_inc, cfg, range_min=0.05):
    """LaserScan -> (빔 번호, base_link 점 (N,2), 거리). 유효한 점만."""
    r = np.asarray(ranges, dtype=np.float64)
    idx = np.arange(len(r))
    ok = np.isfinite(r) & (r > range_min) & (r <= float(cfg['max_range_m']) + 0.3)
    a = angle_min + angle_inc * idx + math.radians(cfg['lidar_yaw_deg'])
    pts = np.stack([cfg['lidar_offset_x_m'] + r * np.cos(a), cfg['lidar_offset_y_m'] + r * np.sin(a)], axis=1)
    return idx[ok], pts[ok], r[ok], r


def circle_center(p, radius, sensor):
    """반지름을 아는 원을 점들에 맞춘 중심 (가우스-뉴턴). 점은 원의 라이다 쪽 호."""
    cen = p.mean(axis=0)
    u = cen - sensor
    u /= max(1e-9, np.linalg.norm(u))
    c = cen + u * radius * 0.6
    for _ in range(8):
        d = p - c
        n = np.linalg.norm(d, axis=1)
        n = np.where(n < 1e-9, 1e-9, n)
        res = n - radius
        J = -d / n[:, None]
        step, *_ = np.linalg.lstsq(J, -res, rcond=None)
        c = c + step
        if np.linalg.norm(step) < 1e-5:
            break
    if not np.all(np.isfinite(c)) or np.linalg.norm(c - cen) > 2 * radius or np.dot(c - cen, u) < 0:
        c = cen + u * radius * 0.6     # 점이 너무 적거나 이상하면 가운데에서 바깥쪽으로 조금
    return c


def detect_legs(ranges, angle_min, angle_inc, cfg):
    """다리 후보 중심들 (N,2) base_link 와 각 묶음 정보."""
    bidx, pts, rr, rall = scan_points(ranges, angle_min, angle_inc, cfg)
    if len(bidx) == 0:
        return np.zeros((0, 2)), []
    sensor = np.array([cfg['lidar_offset_x_m'], cfg['lidar_offset_y_m']])
    segs, start = [], 0
    for i in range(1, len(bidx) + 1):
        if i == len(bidx) or bidx[i] - bidx[i - 1] > 2 or abs(rr[i] - rr[i - 1]) > cfg['jump_m']:
            segs.append((start, i))
            start = i
    n_all = len(rall)
    out, info = [], []
    for s, e in segs:
        if e - s < int(cfg['leg_min_points']):
            continue
        p = pts[s:e]
        width = float(np.linalg.norm(p[-1] - p[0]))
        if not (cfg['leg_min_width_m'] <= width <= cfg['leg_max_width_m']):
            continue
        rmean = float(rr[s:e].mean())
        if rmean > cfg['max_range_m']:
            continue
        # 양옆 빔이 둘 다 더 가까우면 다른 물체 사이 틈으로 보이는 뒤쪽(벽 등)이다 -> 버린다.
        # 한쪽만 가까우면 다리 일부가 가려진 것: 남은 호에 반지름을 아는 원을 맞추므로 쓴다.
        closer = 0
        for nb in (bidx[s] - 1, bidx[e - 1] + 1):
            if 0 <= nb < n_all and np.isfinite(rall[nb]) and rall[nb] < rmean - cfg['jump_m']:
                closer += 1
        if closer == 2:
            continue
        c = circle_center(p, float(cfg['leg_radius_m']), sensor)
        out.append(c)
        info.append({'n': int(e - s), 'width_m': round(width, 3), 'range_m': round(rmean, 3)})
    return (np.array(out) if out else np.zeros((0, 2))), info


def fit_rigid(q, p):
    """p ≈ R(th) q + t 인 (t, th). q = 지금 LIMO 기준 다리, p = 가르친 자리 기준 다리
    -> t = 가르친 자리에서 본 지금 LIMO 위치, th = 지금 LIMO 방향."""
    qc, pc = q.mean(axis=0), p.mean(axis=0)
    a, b = q - qc, p - pc
    th = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])), float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])))
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = pc - R @ qc
    return t, th, R


def estimate_pose(taught, cand, cfg, prior=None):
    """가르친 다리(taught, 가르친 자리 기준)와 지금 다리 후보(cand, 지금 LIMO 기준)를 짝지어 자세를 낸다.
    두 다리 사이 거리가 같은 짝(가르친 i,j ↔ 지금 a,b) 마다 강체 정합 -> 나머지 다리도 가까우면 짝에 넣어 다시 정합.
    가장 많은 다리가 맞고, 잔차가 작고, (같으면) 이전 해에 가까운 해를 고른다. 없으면 None."""
    T, C = np.asarray(taught, float), np.asarray(cand, float)
    if len(T) < 2 or len(C) < 2:
        return None
    tol = float(cfg['match_tol_m'])
    best = None
    for i in range(len(T)):
        for j in range(i + 1, len(T)):
            dT = np.linalg.norm(T[i] - T[j])
            for a in range(len(C)):
                for b in range(len(C)):
                    if a == b or abs(np.linalg.norm(C[a] - C[b]) - dT) > 1.5 * tol:
                        continue
                    t, th, R = fit_rigid(C[[a, b]], T[[i, j]])
                    if np.linalg.norm(t) > cfg['max_offset_m'] or abs(math.degrees(th)) > cfg['max_offset_deg']:
                        continue
                    Cw = C @ R.T + t
                    pairs, used = [], set()
                    for ti in range(len(T)):
                        d = np.linalg.norm(Cw - T[ti], axis=1)
                        k = int(np.argmin(d))
                        if d[k] < tol and k not in used:
                            pairs.append((ti, k))
                            used.add(k)
                    if len(pairs) < 2:
                        continue
                    ti_, ci_ = zip(*pairs)
                    t, th, R = fit_rigid(C[list(ci_)], T[list(ti_)])
                    rms = float(np.sqrt(np.mean(np.sum((C[list(ci_)] @ R.T + t - T[list(ti_)]) ** 2, axis=1))))
                    pen = rms
                    if prior is not None:
                        pen += 0.05 * (np.linalg.norm(t - prior[:2]) + 0.2 * abs(wrap(th - prior[2])))
                    key = (-len(pairs), pen)
                    if best is None or key < best[0]:
                        best = (key, np.array([t[0], t[1], th]), pairs, rms)
    if best is None:
        return None
    return {'pose': best[1], 'pairs': best[2], 'rms': best[3]}


# ---------------------------------------------------------------- ROS: 스캔 받아 측정값 내기

class LidarFeed:
    """/scan 을 받아 aruco_align.StatusFeed 와 같은 모양(select/get/close)으로 측정값을 낸다."""

    def __init__(self, cfg, station=None, quiet=False):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        self.cfg = cfg
        self.own = not rclpy.ok()
        if self.own:
            rclpy.init()
        self.node = rclpy.create_node('%s_feed_%d' % (NODE_PREFIX, os.getpid()))
        self.node.create_subscription(LaserScan, cfg['scan_topic'], self._on_scan, qos_profile_sensor_data)
        self.lock = threading.Lock()
        self.status = {'ok': False, 'msg': '스캔 기다리는 중 (%s)' % cfg['scan_topic']}
        self.history = deque(maxlen=300)    # (시각, 다리 (N,2))
        self.seq = 0
        self.station = None
        self.stations = {}
        self._mtime = None
        self.prior = None
        self.select(station)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.running = True
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        self.wait_ready(float(cfg.get('scan_wait_s', 8.0)))   # 처음 연결(발견)에 몇 초 걸릴 수 있다

    def _spin(self):
        while self.running:
            self.ex.spin_once(timeout_sec=0.05)

    def _reload(self):
        try:
            m = os.path.getmtime(self.cfg['stations_path'])
        except OSError:
            self.stations, self._mtime = {}, None
            return
        if m != self._mtime:
            self.stations, self._mtime = load_stations(self.cfg), m

    def _on_scan(self, msg):
        legs, info = detect_legs(msg.ranges, msg.angle_min, msg.angle_increment, self.cfg)
        now = time.time()
        self._reload()
        name = self.station
        st = self.stations.get(name) if name else None
        st_out = None
        if name:
            if st is None or not st.get('legs'):
                st_out = {'name': name, 'taught': False}
            else:
                est = estimate_pose(st['legs'], legs, self.cfg, self.prior)
                st_out = {'name': name, 'taught': True, 'visible': est is not None, 'n_taught': len(st['legs']),
                          'taught_legs': st['legs']}
                if est is not None:
                    x, y, th = est['pose']
                    self.prior = est['pose']
                    st_out.update({'fwd_m': float(x), 'left_m': float(y), 'turn_deg': math.degrees(th),
                                   'matched': len(est['pairs']), 'rms_m': est['rms']})
        self.seq += 1
        status = {'ok': True, 't': now, 'seq': self.seq, 'legs': legs.tolist(), 'legs_info': info,
                  'station': st_out, 'stations': sorted(self.stations.keys()), 'profile': self.cfg['_profile'],
                  'source': self.cfg['scan_topic']}
        with self.lock:
            self.history.append((now, legs))
            self.status = status

    def select(self, station):
        self.station = station
        self.prior = None

    def get(self):
        with self.lock:
            return self.status

    def wait_ready(self, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.get().get('ok'):
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.running = False
        self.th.join(timeout=1.0)
        try:
            self.ex.remove_node(self.node)
            self.node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if self.own:
            import rclpy
            rclpy.try_shutdown()

    def teach(self, name, seconds=2.0):
        """seconds 동안 들어온 스캔의 다리들을 묶어 평균 -> 자리 파일에 저장."""
        import aruco_align as aa
        if not self.wait_ready():
            return {'ok': False, 'msg': '스캔이 안 옴 (%s)' % self.cfg['scan_topic']}
        t0 = time.time()
        time.sleep(seconds)
        with self.lock:
            hist = [h[1] for h in self.history if h[0] >= t0]
        if len(hist) < 5:
            return {'ok': False, 'msg': '스캔이 %d 장뿐 (5장 이상 필요)' % len(hist)}
        groups = []    # [합, 개수, [점들]]
        sensor = np.array([self.cfg['lidar_offset_x_m'], self.cfg['lidar_offset_y_m']])
        for legs in hist:
            for c in legs:
                if np.linalg.norm(c - sensor) > self.cfg['teach_range_m']:
                    continue
                for g in groups:
                    if np.linalg.norm(np.mean(g, axis=0) - c) < 0.03:
                        g.append(c)
                        break
                else:
                    groups.append([c])
        keep = [np.array(g) for g in groups if len(g) >= 0.8 * len(hist)]
        if len(keep) < 2:
            return {'ok': False, 'msg': '%.1f m 안에서 꾸준히 보이는 다리가 %d 개 (2개 이상 필요)' % (
                self.cfg['teach_range_m'], len(keep))}
        keep.sort(key=lambda g: float(np.linalg.norm(g.mean(axis=0) - sensor)))
        legs = [[round(float(v), 4) for v in g.mean(axis=0)] for g in keep]
        stds = [float(np.sqrt(np.mean(np.sum((g - g.mean(axis=0)) ** 2, axis=1)))) for g in keep]
        entry = {'kind': 'lidar_legs', 'taught_at': datetime.now().isoformat(timespec='seconds'),
                 'legs': legs, 'leg_std_m': [round(s, 4) for s in stds], 'scans': len(hist),
                 'frame': 'base_link', 'lidar_offset_x_m': self.cfg['lidar_offset_x_m'],
                 'leg_radius_m': self.cfg['leg_radius_m'], 'source': self.cfg['scan_topic']}
        data = aa.load_yaml(self.cfg['stations_path']) or {}
        data['stations'] = data.get('stations') or {}
        data['stations'][name] = entry
        aa.save_yaml(self.cfg['stations_path'], data)
        msg = '저장함: %s (다리 %d 개, 스캔 %d 장, 흔들림 최대 %.1f mm)' % (name, len(legs), len(hist), 1000 * max(stds))
        if max(stds) > 0.01:
            msg += ' -- 흔들림이 큼. LIMO 가 멈춰 있는지 확인하고 다시 가르치는 것을 권함'
        return {'ok': True, 'msg': msg, 'entry': entry, 'path': self.cfg['stations_path']}


StatusFeed = LidarFeed     # align_station.cmd_align / align_server.cmd_serve 가 aa.StatusFeed 로 부른다


def align_extract(status, station):
    """LidarFeed 상태 -> 제어기 측정값 (align_station.extract 의 라이다판)."""
    st = (status or {}).get('station') or {}
    if not (status or {}).get('ok') or st.get('name') != station:
        return None
    if not st.get('taught'):
        return {'taught': False, 'seq': status.get('seq')}
    out = {'taught': True, 'seq': status.get('seq'), 'visible': bool(st.get('visible'))}
    if out['visible']:
        out.update({'fwd': st['fwd_m'], 'left': st['left_m'], 'turn': math.radians(st['turn_deg']),
                    'matched': st.get('matched'), 'rms': st.get('rms_m')})
    out['taught_legs'] = st.get('taught_legs')
    return out


# ---------------------------------------------------------------- 제어기

class LidarAlignController(als.AlignController):
    """라이다 판 제어기. 안전 검사(속도·총량·놓침·시간)와 명령 적분은 AlignController 그대로 쓴다.

    라이다 정합은 앞뒤(ex)·좌우(ey)·회전(eth) 셋 다 바로 쓸 수 있어서, 계획한 동작 목록을 피드백으로 따라간다:
      ('rot', h)       제자리 회전으로 방향을 h 로 (가르친 자리 기준)
      ('drive', x, h)  방향 h 를 유지하며 직진/후진해 앞뒤 위치를 x 로
    좌우 오차가 있으면 (차동 구동이라 옆으로 못 감) 비스듬히 가서 옮긴다:
      [회전 0 -> 앞뒤 xs 로] -> 회전 h -> (방향 h 로) 앞뒤 xs+dx 로 -> 회전 0 -> 앞뒤 0 으로 -> 회전 0,  dx = -ey / tan h
    h 와 xs 는 시작 자리 기준 회전·앞뒤 제한(15°, 8 cm) 안에 들면서 시간이 가장 짧은 것을 고른다
    (앞 또는 뒤 어느 쪽으로도 비스듬히 갈 수 있다. 시작 방향이 틀어져 있으면 그쪽으로 더 기울일 수 있다).
    끝나면 멈춰서 check_frames 장 평균으로 판정하고, 아직 크면 max_rounds 번까지 다시 계획한다.
    """
    WHAT = '다리'

    def _result(self, success, msg):
        a = self.avg or self.last or {}
        f, l, t = (a.get(k, float('nan')) for k in ('fwd', 'left', 'turn'))
        return {'success': bool(success), 'distance_error_m': float(math.hypot(f, l)) if a else float('nan'),
                'angle_error_deg': float(math.degrees(t)) if a else float('nan'), 'message': msg,
                'odo': self.odo.tolist(), 'errors': {'fwd_m': f, 'left_m': l, 'turn_deg': math.degrees(t) if a else float('nan')}}

    # ---- 계획한 길 검사 (시작 자리 기준 이동 제한, 다리 2개 이상 보임, 판 가장자리와 간격)
    def _rel_start(self, x, y, h):
        X0, Y0, H0 = self.start
        dx, dy = x - X0, y - Y0
        return (math.cos(H0) * dx + math.sin(H0) * dy, -math.sin(H0) * dx + math.cos(H0) * dy, wrap(h - H0))

    def _limits_ok(self, x, y, h, runtime=False):
        """시작 자리 기준 이동량이 제한 안인가. 계획은 여유(fwd/turn_margin)를 두고, 움직이는 중에는 측정 잡음만큼 봐준다."""
        c = self.c
        f, l, t = self._rel_start(x, y, h)
        mf, mt = (-0.01, -1.0) if runtime else (c['fwd_margin_m'], c['turn_margin_deg'])
        return (abs(f) <= c['max_fwd_m'] - mf and abs(l) <= c['max_side_m'] - min(0.0, mf)
                and abs(math.degrees(t)) <= c['max_turn_deg'] - mt)

    def _legs_visible(self, x, y, h):
        """가르친 다리가 이 자세(가르친 자리 기준)에서 몇 개 보이나 (시야 안, 너무 가깝지 않음, 서로 가리지 않음)."""
        c = self.c
        T = self.taught_legs
        if T is None:
            return 99
        R = np.array([[math.cos(h), math.sin(h)], [-math.sin(h), math.cos(h)]])
        q = (T - np.array([x, y])) @ R.T - np.array([c['lidar_offset_x_m'], c['lidar_offset_y_m']])
        rng = np.linalg.norm(q, axis=1)
        ang = np.degrees(np.arctan2(q[:, 1], q[:, 0]))
        half = np.degrees(np.arcsin(np.clip(c['leg_radius_m'] / np.maximum(rng, 1e-3), 0, 1)))
        ok = (np.abs(ang) + half < c['fov_deg'] - 3.0) & (rng - c['leg_radius_m'] > 0.12)
        beam = c['min_visible_deg']
        n = 0
        for i in np.where(ok)[0]:
            cover = sum(max(0.0, half[i] + half[j] - abs(ang[i] - ang[j]))
                        for j in range(len(T)) if j != i and rng[j] < rng[i])
            n += 1 if 2 * half[i] - cover >= beam else 0      # 가려지지 않은 부분이 빔 3개 이상
        return n

    def _clearance(self, x, y, h):
        """판 쪽 LIMO 모서리와 판 가장자리 사이 간격 (m). 판 가장자리 = 가르친 자리에서 LIMO 옆면 + board_gap_m."""
        c = self.c
        Lh, W = c['body_half_length_m'], c['body_half_width_m']
        side = self.board_side
        ys = [y + math.sin(h) * px + math.cos(h) * py for px in (-Lh, Lh) for py in (-W, W)]
        edge = side * (W + c['board_gap_m'])
        return min(side * (edge - v) for v in ys)

    def _path_ok(self, pose, segs):
        """계획한 동작을 1 cm / 1° 간격으로 따라가며 검사. 문제가 있으면 이유 문자열."""
        c = self.c
        x, y, h = pose
        pts = [(x, y, h)]
        for seg in segs:
            if seg[0] == 'rot':
                n = max(1, int(abs(math.degrees(wrap(seg[1] - h)))))
                pts += [(x, y, h + wrap(seg[1] - h) * k / n) for k in range(1, n + 1)]
                h = seg[1]
            else:
                _, xt, hh = seg
                d = (xt - x) / math.cos(hh)
                n = max(1, int(abs(d) / 0.01))
                pts += [(x + d * math.cos(hh) * k / n, y + d * math.sin(hh) * k / n, hh) for k in range(1, n + 1)]
                x, y, h = x + d * math.cos(hh), y + d * math.sin(hh), hh
        clear0 = self._clearance(*pose) if self.check_board else None
        for p in pts:
            if not self._limits_ok(*p):
                return '이동 제한'
            if self._legs_visible(*p) < 2:
                return '다리가 가려짐'
            if clear0 is not None and self._clearance(*p) < min(c['board_margin_m'], clear0):
                return '판 가장자리에 닿음'
        return None

    def _plan(self, m, now):
        c = self.c
        ex, ey, eth = m['fwd'], m['left'], m['turn']
        vl, va = c['max_linear'], c['max_angular']
        if abs(ey) <= 0.5 * c['tol_side_m']:
            segs = [('rot', 0.0), ('drive', 0.0, 0.0), ('rot', 0.0)]
            why = self._path_ok((ex, ey, eth), segs)
            if why is None or why == '판 가장자리에 닿음':    # 곧게 움직이기는 판 쪽으로 더 들어가지 않는다
                self.segs = segs
                self.note = '곧게: 앞뒤 %+.1f cm, 회전 %+.1f°' % (ex * 100, math.degrees(eth))
                self._go('approach', now)
                return None
        L = c['max_fwd_m'] - c['fwd_margin_m'] - 0.002
        X0 = self.start[0]
        best, reasons = None, {}
        for s in (1.0, -1.0):
            for deg in np.arange(float(c['side_alpha_deg']), 2.99, -0.5):
                h = s * math.radians(deg)
                dx = -ey / math.tan(h)
                lo, hi = max(X0 - L, X0 - L - dx), min(X0 + L, X0 + L - dx)
                if lo > hi:
                    reasons['이동 제한'] = reasons.get('이동 제한', 0) + 1
                    continue
                a, b = sorted((ex, -dx))     # xs 가 이 사이면 이동 거리 최소 (ex -> xs -> xs+dx -> 0)
                a2, b2 = max(a, lo), min(b, hi)
                x_best = min(max(ex, a2), b2) if a2 <= b2 else (lo if b < lo else hi)
                for xs in (x_best, 0.5 * (lo + hi), 0.75 * lo + 0.25 * hi, 0.25 * lo + 0.75 * hi):
                    pre = abs(xs - ex) > c['seg_tol_m']
                    segs = [('rot', 0.0), ('drive', xs, 0.0)] if pre else []
                    segs += [('rot', h), ('drive', xs + dx, h), ('rot', 0.0), ('drive', 0.0, 0.0), ('rot', 0.0)]
                    why = self._path_ok((ex, ey, eth), segs)
                    if why:
                        reasons[why] = reasons.get(why, 0) + 1
                        continue
                    lin = abs(xs - ex) + abs(dx) / math.cos(h) + abs(xs + dx)
                    ang = (abs(eth) + abs(h) if pre else abs(h - eth)) + abs(h)
                    cost = lin / vl + ang / va
                    if best is None or cost < best[0]:
                        best = (cost, h, xs, dx, segs)
                    break
        if best is None:
            return ('좌우 %+.1f cm 를 고칠 길이 없음 (%s)' % (
                ey * 100, ', '.join('%s %d' % kv for kv in sorted(reasons.items(), key=lambda kv: -kv[1]))))
        cost, h, xs, dx, segs = best
        self.segs = segs
        self.note = '옆으로: 좌우 %+.1f cm -> %+.1f° 로 앞뒤 %+.1f -> %+.1f cm (예상 %.0f s)' % (
            ey * 100, math.degrees(h), xs * 100, (xs + dx) * 100, cost)
        self._go('side', now)
        return None

    def _within_limits(self, odo):
        """명령 적분 검사는 예비 (바퀴 미끄럼으로 실제보다 크게 나옴, 시뮬 회전 약 1.5배). 주 검사는 라이다로 잰 이동량."""
        f = float(self.c['cmd_limit_factor'])
        c = self.c
        return (abs(odo[0]) <= f * c['max_fwd_m'] + 1e-3 and abs(odo[1]) <= f * c['max_side_m'] + 1e-3
                and abs(math.degrees(odo[2])) <= f * c['max_turn_deg'] + 0.2)

    def _step(self, meas, fresh, now):
        c = self.c
        m = self.last
        v = w = 0.0
        if self.state == 'wait':
            if (abs(m['fwd']) > c['max_fwd_m'] or abs(m['left']) > c['max_side_m']
                    or abs(math.degrees(m['turn'])) > c['max_turn_deg']):
                return self._fail('처음 오차가 너무 큼 (앞뒤 %.1f cm, 좌우 %.1f cm, 회전 %.1f°) — 다시 접근 필요' % (
                    m['fwd'] * 100, m['left'] * 100, math.degrees(m['turn'])))
            self.start = (m['fwd'], m['left'], m['turn'])
            self.recent = deque(maxlen=3)
            self.taught_legs = np.array(meas['taught_legs']) if meas and meas.get('taught_legs') else None
            legs_y = np.mean(self.taught_legs[:, 1]) if self.taught_legs is not None else -1.0
            self.board_side = -1.0 if legs_y < 0 else 1.0       # 다리가 오른쪽(-y)이면 판도 오른쪽
            self.check_board = c.get('board_gap_m') is not None
            why = self._plan(m, now)
            if why:
                return self._fail(why + ' — 다시 접근 필요')

        if fresh and meas.get('visible'):
            self.recent.append((m['fwd'], m['left'], m['turn']))
        mx, my, mt = np.mean(self.recent, axis=0) if self.recent else (m['fwd'], m['left'], m['turn'])
        if self.state != 'wait' and not self._limits_ok(mx, my, mt, runtime=True):   # 최근 3 스캔 평균 (잡음 줄임)
            f, l, t = self._rel_start(mx, my, mt)
            return self._fail('라이다로 잰 이동량이 제한을 넘음 (앞뒤 %.1f cm, 좌우 %.1f cm, 회전 %.1f°)' % (
                f * 100, l * 100, math.degrees(t)))
        if self.state in ('approach', 'side'):
            seg = self.segs[0]
            ex, eth = m['fwd'], m['turn']
            if seg[0] == 'rot':
                err = wrap(seg[1] - eth)
                done = abs(err) < math.radians(c['seg_tol_deg'])
                w = 0.0 if done else self._speed(err, c['k_angular'], c['max_angular'], c['min_angular'], 0.0)
            else:
                _, xt, h = seg
                s = (xt - ex) / math.cos(h)
                done = abs(xt - ex) < c['seg_tol_m']
                v = 0.0 if done else self._speed(s, c['k_linear'], c['max_linear'], c['min_linear'], 0.0)
                w = 0.0 if done else als.clip(c['k_heading'] * wrap(h - eth), c['max_angular'])
            if done and fresh and meas.get('visible'):
                self.ok_count += 1
            elif not done:
                self.ok_count = 0
            if self.ok_count >= 2:          # 새 스캔 2장 연속 끝 -> 다음 동작
                v = w = 0.0
                self.segs.pop(0)
                self.ok_count = 0
                if not self.segs:
                    self._go('settle', now)
        elif self.state == 'settle':
            if now - self.state_t >= c['settle_s']:
                self._go('check', now)
        elif self.state == 'check':
            if fresh and meas.get('visible'):
                self.buf.append(meas)
            if len(self.buf) >= int(c['check_frames']):
                a = {k: float(np.mean([b[k] for b in self.buf])) for k in ('fwd', 'left', 'turn')}
                self.avg = a
                if (abs(a['fwd']) <= c['tol_xy_m'] and abs(a['left']) <= c['tol_side_m']
                        and abs(math.degrees(a['turn'])) <= c['tol_yaw_deg']):
                    self.cmd = (0.0, 0.0)
                    return 0.0, 0.0, self._result(True, '맞춤 (%d번, %s)' % (self.rounds + 1, self.note))
                self.rounds += 1
                if self.rounds >= int(c['max_rounds']):
                    return self._fail('%d번 해도 허용 오차 안에 안 들어옴' % self.rounds)
                why = self._plan(a, now)
                if why:
                    return self._fail(why)
        self.cmd = (v, w)
        return v, w, None


AlignControllerCls = LidarAlignController


# ---------------------------------------------------------------- 명령

def fmt_err(st):
    return '앞뒤 %+5.1f cm  좌우 %+5.1f cm  회전 %+5.2f°  (다리 %d/%d, 잔차 %.1f mm)' % (
        st['fwd_m'] * 100, st['left_m'] * 100, st['turn_deg'], st['matched'], st['n_taught'], st['rms_m'] * 1000)


def cmd_legs(cfg, args):
    feed = LidarFeed(cfg)
    try:
        if not feed.wait_ready():
            print('스캔이 안 옴 (%s)' % cfg['scan_topic'])
            return 1
        time.sleep(0.3)
        s = feed.get()
        print('다리 후보 %d 개 (base_link, m):' % len(s['legs']))
        for p, i in zip(s['legs'], s['legs_info']):
            print('  x %+.3f  y %+.3f   점 %d개, 폭 %.1f cm, 거리 %.2f m' % (p[0], p[1], i['n'], i['width_m'] * 100, i['range_m']))
    finally:
        feed.close()
    return 0


def cmd_teach(cfg, args):
    feed = LidarFeed(cfg)
    try:
        print('가르치는 중 (%.1f 초, LIMO 를 움직이지 말 것)...' % args.seconds)
        res = feed.teach(args.station, args.seconds)
    finally:
        feed.close()
    print(res['msg'])
    if res.get('ok'):
        print('  파일: %s' % res['path'])
        for p in res['entry']['legs']:
            print('  다리 x %+.3f  y %+.3f' % tuple(p))
    return 0 if res.get('ok') else 1


def cmd_measure(cfg, args):
    feed = LidarFeed(cfg, args.station)
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt))
    raw, seen, total, last_seq = [], 0, 0, None
    t_end = time.time() + args.duration if args.duration else None
    try:
        feed.wait_ready()
        while t_end is None or time.time() < t_end:
            s = feed.get()
            if s.get('seq') == last_seq or not s.get('ok'):
                time.sleep(0.02)
                continue
            last_seq = s['seq']
            st = s.get('station') or {}
            total += 1
            stamp = datetime.now().strftime('%H:%M:%S')
            if not st.get('taught'):
                print('%s  %s 아직 안 가르침 (자리 파일 %s)' % (stamp, args.station, cfg['stations_path']))
                break
            if st.get('visible'):
                seen += 1
                raw.append((st['fwd_m'], st['left_m'], st['turn_deg']))
                print('%s  %s  %s' % (stamp, args.station, fmt_err(st)), flush=True)
            else:
                print('%s  %s  가르친 다리를 못 찾음 (보이는 후보 %d 개)' % (stamp, args.station, len(s['legs'])), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        feed.close()
    if raw:
        a = np.array(raw)
        print('요약: %d/%d 스캔에서 찾음 | 앞뒤 %+.2f±%.2f cm, 좌우 %+.2f±%.2f cm, 회전 %+.2f±%.2f° (평균±표준편차)' % (
            seen, total, a[:, 0].mean() * 100, a[:, 0].std() * 100, a[:, 1].mean() * 100, a[:, 1].std() * 100,
            a[:, 2].mean(), a[:, 2].std()))
    return 0


def main():
    ap = argparse.ArgumentParser(description='라이다로 식기함·식탁 다리를 보고 가르친 자리에 평행 주차')
    ap.add_argument('--config', help='설정 파일 (기본: ~/.config/ts_lidar/config.yaml > 스크립트 옆 > ../config/lidar_align.yaml)')
    ap.add_argument('--profile', help='설정 파일의 profiles 묶음 이름 (real | sim)')
    ap.add_argument('--stations', dest='stations_path', help='가르친 자리 파일')
    ap.add_argument('--scan', dest='scan_topic', help='LaserScan 토픽')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('legs', help='지금 보이는 다리 후보')
    t = sub.add_parser('teach', help='지금 자리를 기준으로 저장')
    t.add_argument('station')
    t.add_argument('--seconds', type=float, default=None, help='평균 낼 시간(초, 기본 설정 teach_seconds)')
    m = sub.add_parser('measure', help='기준과의 오차를 계속 출력')
    m.add_argument('station')
    m.add_argument('--duration', type=float, help='이 시간(초) 뒤 요약하고 끝')
    sub.add_parser('config', help='쓰는 설정 출력')
    al = sub.add_parser('align', help='바퀴로 가르친 자리에 맞춘다')
    al.add_argument('station')
    al.add_argument('--dry-run', action='store_true', help='cmd_vel 을 보내지 않고 출력만')
    al.add_argument('--yes', action='store_true', help="실물에서 'yes' 확인을 묻지 않음")
    sv = sub.add_parser('serve', help='AlignToStation 액션 서버 (BT 용)')
    sv.add_argument('--dry-run', action='store_true', help='cmd_vel 을 보내지 않고 출력만')
    args = ap.parse_args()
    cfg = load_config(args)
    if args.cmd == 'teach' and args.seconds is None:
        args.seconds = float(cfg['teach_seconds'])
    if args.cmd == 'config':
        for k, val in sorted(cfg.items()):
            print('%-20s %s' % (k, val))
        return 0
    if args.cmd in ('align', 'serve'):
        return als.main_cli(cfg, args, sys.modules[__name__])
    return {'legs': cmd_legs, 'teach': cmd_teach, 'measure': cmd_measure}[args.cmd](cfg, args)


if __name__ == '__main__':
    sys.exit(main())
