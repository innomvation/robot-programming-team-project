#!/usr/bin/env python3
"""LIMO 혼자 시연 실행기 (얇은 실행기): 있는 조각을 순서대로 잇는다.

  식기함 자리로 이동(odom) -> 라이다 주차(lidar_align 의 제어기 그대로) -> 팔 pick(wrist_vision_node)
  -> 식탁 자리로 이동 -> 라이다 주차 -> 팔 place -> 복귀.  음성은 say_node(/ts/say).

  python3 demo_runner.py run   [--live] [--steps holder,pick,table,place,home] [--start-at home]
  python3 demo_runner.py check                 # 토픽·자리 기록·지금 보이는 다리 확인 (읽기만)
  python3 demo_runner.py pose NAME             # 지금 odom 자세를 자리 NAME 으로 기록 (읽기만)
  python3 demo_runner.py run --fake            # 가짜 세상(라이다·바퀴·팔)으로 전체 흐름 시험 (ROS 없이)

기본은 DRY: 바퀴·팔·음성 명령을 보내지 않고 계획만 로그로 낸다. --live 일 때만 보낸다.
ROS 연결 (11/18 확인): 호스트 Humble 의 센서·바퀴(/scan /odom /cmd_vel)는 ROS_LOCALHOST_ONLY=1 에서만,
컨테이너(Jazzy, Fast DDS 도메인 0)의 /ts/arm/* 와 say_node 의 /ts/say 는 ROS_LOCALHOST_ONLY=0 + UDPv4 에서만 보인다.
그래서 한 프로세스에 rclpy 컨텍스트를 둘 만든다 (lo = 1, net = 0). FASTDDS_BUILTIN_TRANSPORTS=UDPv4 는 demo.sh 가 넣는다.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_DIR = os.path.expanduser(os.environ.get('TS_NAV_DIR', os.path.join(HERE, '..', 'nav')))
sys.path.insert(0, NAV_DIR)          # lidar_align.py, align_station.py, aruco_align.py (feature/aruco-align, deploy_demo.sh 가 복사)
import lidar_align as la            # noqa: E402
import align_station as als         # noqa: E402

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


class Abort(Exception):
    pass


class Blocked(Exception):
    def __init__(self, why, v=0.0, w=0.0):
        super().__init__(why)
        self.v, self.w = v, w


# ---------------------------------------------------------------- 2D 자세 (x, y, yaw)
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], la.wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def load_yaml(p):
    p = os.path.expanduser(p)
    if not os.path.exists(p):
        return {}
    with open(p) as f:
        return yaml.safe_load(f) or {}


def save_yaml(p, d):
    p = os.path.expanduser(p)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p + '.tmp', 'w') as f:
        yaml.safe_dump(d, f, allow_unicode=True, sort_keys=False)
    os.replace(p + '.tmp', p)


def depth_to_legs(z, K, cfg, lcfg, step=2):
    """깊이(mm, uint16 HxW) + 내부 파라미터 K -> (다리 중심 (N,2) base_link, 바닥 높이 m). 카메라 = color optical frame (LIMO 11/18 TF)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    zz = z[::step, ::step].astype(np.float64) / 1000.0
    v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
    ok = (zz > 0.2) & (zz < float(cfg['depth_max_m']))
    zz, u, v = zz[ok], u[ok], v[ok]
    if len(zz) < 100:
        return np.zeros((0, 2)), None
    cx_, cy_, cz_ = cfg['cam_xyz']
    xb = cx_ + zz                                   # optical z -> base x
    yb = cy_ - (u - cx) / fx * zz                   # optical x -> base -y
    hb = cz_ - (v - cy) / fy * zz                   # optical y -> base -z
    near = xb < 1.5                                 # 바닥 높이 = 가까운 점 높이 분포의 아래쪽 무리
    hist, edges = np.histogram(hb[near] if near.sum() > 50 else hb, bins=np.arange(-0.4, 0.3, 0.01))
    floor = float(edges[np.argmax(hist)] + 0.005)
    lo, hi = cfg['depth_band_m']
    m = (hb > floor + lo) & (hb < floor + hi)
    if m.sum() < 10:
        return np.zeros((0, 2)), floor
    dx, dy = xb[m] - cx_, yb[m] - cy_
    ang, rng = np.arctan2(dy, dx), np.hypot(dx, dy)
    inc = math.radians(float(cfg['depth_bin_deg']))
    a0 = -math.radians(40.0)
    idx = np.clip(((ang - a0) / inc).astype(int), 0, int(math.radians(80.0) / inc))
    ranges = np.full(int(math.radians(80.0) / inc) + 1, np.inf)
    np.minimum.at(ranges, idx, rng)                 # 각 방향에서 가장 가까운 점 = 가상 스캔
    c = dict(lcfg, lidar_offset_x_m=cx_, lidar_offset_y_m=cy_, lidar_yaw_deg=0.0,
             max_range_m=float(cfg['depth_max_m']), leg_min_points=3)
    legs, _ = la.detect_legs(ranges, a0, inc, c)
    return legs, floor


def depth_obstacle(z, K, cfg, step=4):
    """본체 깊이로 진행 방향 장애물. 반환 이유 문자열 또는 None.
    (a) 통로(|y| < corridor) 안, 앞면에서 depth_obstacle_m 안, 바닥 위 2~40 cm 점이 많으면 막힘.
    (b) 검은 판은 깊이가 아예 안 나온다 (11/18 실측: 판 앞면·윗면 유효 0 %). 그래서 지평선 근처(카메라 높이 = 판 높이) 가운데 칸이
        대부분 비어 있으면 '검은 물체 또는 너무 가까움' 으로 보고 멈춘다. 바닥은 지평선 아래라 이 칸에 안 들어온다."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    c = cfg
    r0, r1 = int(cy - c['depth_hole_rows'][0]), int(cy + c['depth_hole_rows'][1])
    c0, c1 = int(cx - c['depth_hole_cols']), int(cx + c['depth_hole_cols'])
    win = z[max(0, r0):r1, max(0, c0):c1]
    if win.size and (win == 0).mean() > c['depth_hole_frac']:
        return '깊이 카메라 앞 가운데가 %.0f%% 비어 있음 (검은 물체 또는 너무 가까움)' % (100 * (win == 0).mean())
    zz = z[::step, ::step].astype(np.float64) / 1000.0
    v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
    ok = zz > 0.1
    zz, u, v = zz[ok], u[ok], v[ok]
    x0, y0, h0 = c['cam_xyz']
    xb, yb, hb = x0 + zz, y0 - (u - cx) / fx * zz, h0 - (v - cy) / fy * zz
    fl = float(c['floor_z'])
    m = ((xb > c['body_front_m']) & (xb < c['body_front_m'] + c['depth_obstacle_m']) & (np.abs(yb) < c['corridor_half_m'])
         & (hb > fl + 0.02) & (hb < fl + 0.40))
    if m.sum() >= int(c['depth_obstacle_px']):
        return '깊이: 앞 %.2f m 에 물체 (점 %d)' % (float(np.min(xb[m])) - c['body_front_m'], int(m.sum()))
    return None


def project(K, cfg, x, y, h):
    """base_link 점 -> 본체 카메라 화면 (u, v). 카메라 뒤면 None."""
    x0, y0, h0 = cfg['cam_xyz']
    Z = x - x0
    if Z < 0.1:
        return None
    return K[0] * (-(y - y0)) / Z + K[2], K[4] * (-(h - h0)) / Z + K[5]


# ---------------------------------------------------------------- ROS 입출력
class RosIO:
    def __init__(self, cfg, live):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
        from std_msgs.msg import String, Empty
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, CompressedImage
        from geometry_msgs.msg import Twist
        self.rclpy, self.String, self.Empty, self.Twist = rclpy, String, Empty, Twist
        self.CompressedImage, self.qsens = CompressedImage, qos_profile_sensor_data
        self.cfg, self.live = cfg, live
        env0 = os.environ.get('ROS_LOCALHOST_ONLY')
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init()                                   # 기본 컨텍스트 = 호스트 센서·바퀴 (lidar_align.LidarFeed 도 여기 붙는다)
        os.environ['ROS_LOCALHOST_ONLY'] = '0'
        self.ctx = Context()
        rclpy.init(context=self.ctx)                   # 팔·음성
        if env0 is None:
            os.environ.pop('ROS_LOCALHOST_ONLY')
        else:
            os.environ['ROS_LOCALHOST_ONLY'] = env0
        self.lo = rclpy.create_node('ts_demo_runner')
        self.net = rclpy.create_node('ts_demo_runner_net', context=self.ctx)
        self.d = {'odom': None, 'scan': None, 'arm': None, 'vision': None, 'stop': False}
        self.lo.create_subscription(Odometry, cfg['pose_topic'], lambda m: self.d.__setitem__('odom', (time.time(), m)), 10)
        self.lo.create_subscription(LaserScan, '/scan', lambda m: self.d.__setitem__('scan', (time.time(), m)), qos_profile_sensor_data)
        from sensor_msgs.msg import Image, CameraInfo
        self.d['depth'] = self.d['K'] = None              # 본체 깊이: 주행 중 장애물·목표 찾기에 계속 받는다 (최근 1장만 둠)
        self.lo.create_subscription(Image, cfg['depth_topic'], lambda m: self.d.__setitem__('depth', (time.time(), m)), qos_profile_sensor_data)
        self.lo.create_subscription(CameraInfo, cfg['depth_info_topic'], lambda m: self.d.__setitem__('K', list(m.k)), qos_profile_sensor_data)
        for n in (self.lo, self.net):                  # 멈춤은 어느 쪽에서 보내도 받는다
            n.create_subscription(Empty, '/ts/demo/stop', lambda m: self.d.__setitem__('stop', True), 10)
        self.net.create_subscription(String, '/ts/arm/status', lambda m: self._js('arm', m), 10)
        self.net.create_subscription(String, '/ts/arm/vision', lambda m: self._js('vision', m), 10)
        self.cmd_pub = self.lo.create_publisher(Twist, cfg['cmd_vel_topic'], 10) if live else None
        self.req_pub = self.net.create_publisher(String, '/ts/arm/vision_req', 10) if live else None
        self.stop_pub = self.net.create_publisher(Empty, '/ts/arm/stop', 10) if live else None
        self.say_pub = self.net.create_publisher(String, '/ts/say', 10) if live else None
        self.exs = []
        for node, ctx in ((self.lo, None), (self.net, self.ctx)):
            ex = SingleThreadedExecutor(context=ctx) if ctx else SingleThreadedExecutor()
            ex.add_node(node)
            self.exs.append(ex)
            threading.Thread(target=self._spin, args=(ex,), daemon=True).start()

    def _spin(self, ex):
        while self.rclpy.ok():
            try:
                ex.spin_once(timeout_sec=0.05)
            except Exception:  # noqa: BLE001  (끝낼 때)
                return

    def _js(self, k, m):
        try:
            self.d[k] = (time.time(), json.loads(m.data))
        except ValueError:
            pass

    def make_feed(self, lcfg):
        return la.LidarFeed(lcfg, quiet=True)

    def odom_pose(self):
        o = self.d['odom']
        if o is None or time.time() - o[0] > 0.5:
            return None
        p, q = o[1].pose.pose.position, o[1].pose.pose.orientation
        return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def scan_raw(self):
        """최근 스캔 (각도 rad 배열, 거리 배열). 없거나 오래되면 None."""
        s = self.d['scan']
        if s is None or time.time() - s[0] > 0.5:
            return None
        m = s[1]
        r = np.asarray(m.ranges, float)
        return m.angle_min + m.angle_increment * np.arange(len(r)), r

    def depth_frame(self):
        """최근 깊이 (mm uint16 HxW, K). 없거나 0.5 s 넘게 오래되면 None."""
        d, K = self.d['depth'], self.d['K']
        if d is None or K is None or time.time() - d[0] > 0.5:
            return None
        m = d[1]
        return np.frombuffer(bytes(m.data), dtype=np.uint16).reshape(m.height, m.width), K

    def color(self):
        """본체 컬러 한 장 (BGR) - 목표 확인용 (주행). 없으면 None."""
        got = {}
        sub = self.lo.create_subscription(self.CompressedImage, self.cfg['body_image_topic'],
                                          lambda m: got.setdefault('m', m), self.qsens)
        t0 = time.time()
        while 'm' not in got and time.time() - t0 < 3.0:
            time.sleep(0.05)
        self.lo.destroy_subscription(sub)
        if 'm' not in got:
            return None
        import cv2
        return cv2.imdecode(np.frombuffer(bytes(got['m'].data), np.uint8), cv2.IMREAD_COLOR)

    def depth_legs(self, lcfg):
        """본체 깊이 카메라 한 장 -> 바닥 위 높이 띠(종이컵 다리 높이)의 점을 '가상 스캔'으로 만들어 lidar_align.detect_legs 로 다리 중심 (N,2) base_link.
        라이다는 2 m 넘으면 컵 하나에 빔 2개뿐이라 놓치는데, 깊이 카메라는 0.1°/픽셀이라 3 m 에서도 컵이 5칸 이상 잡힌다."""
        t0 = time.time()
        while self.depth_frame() is None and time.time() - t0 < 3.0:
            time.sleep(0.05)
        f = self.depth_frame()
        return None if f is None else depth_to_legs(f[0], f[1], self.cfg, lcfg)

    def send(self, v, w):
        if self.cmd_pub is not None:
            t = self.Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.cmd_pub.publish(t)

    def arm_status(self):
        a = self.d['arm']
        return None if a is None or time.time() - a[0] > 2.0 else a[1]

    def vision(self):
        v = self.d['vision']
        return None if v is None else v[1]

    def arm_req(self, req):
        if self.req_pub is not None:
            self.req_pub.publish(self.String(data=json.dumps(req, ensure_ascii=False)))

    def arm_stop(self):
        if self.stop_pub is not None:
            for _ in range(3):
                self.stop_pub.publish(self.Empty())
                time.sleep(0.05)

    def say(self, text):
        if self.say_pub is not None:
            self.say_pub.publish(self.String(data=text))

    def stop_requested(self):
        return self.d['stop']

    def snap(self, path):
        """본체 카메라 한 장 (압축 토픽 그대로 jpg). 손목 카메라는 vision node 가 쥐고 있어 열지 않는다."""
        got = {}
        sub = self.lo.create_subscription(self.CompressedImage, self.cfg['body_image_topic'],
                                          lambda m: got.setdefault('m', m), self.qsens)
        t0 = time.time()
        while 'm' not in got and time.time() - t0 < 3.0:
            time.sleep(0.05)
        self.lo.destroy_subscription(sub)
        if 'm' in got:
            with open(path, 'wb') as f:
                f.write(bytes(got['m'].data))
            return True
        return False

    def wrist_files(self, rid, dst):
        """vision node 가 저장한 손목 사진(컨테이너 /tmp/ts_vision/<id>_*.jpg)을 로그로 복사 (읽기만)."""
        try:
            out = subprocess.run(['docker', 'exec', 'physical_ai_server', 'bash', '-c', 'ls /tmp/ts_vision/%s_* 2>/dev/null' % rid],
                                 capture_output=True, text=True, timeout=10).stdout.split()
            for f in out[:10]:
                subprocess.run(['docker', 'cp', 'physical_ai_server:%s' % f, dst], timeout=10)
            return out
        except Exception as e:  # noqa: BLE001
            return ['복사 실패 %r' % e]

    def close(self):
        self.send(0.0, 0.0)
        for ex in self.exs:
            ex.shutdown(timeout_sec=0.5)
        self.rclpy.try_shutdown()
        self.rclpy.try_shutdown(context=self.ctx)


# ---------------------------------------------------------------- 실행기
class Runner:
    def __init__(self, cfg, lcfg, io, live, logdir):
        self.c, self.lcfg, self.io, self.live, self.logdir = cfg, lcfg, io, live, logdir
        self.poses = (load_yaml(cfg['poses_path']).get('poses') or {})
        self.anchor = (0.0, 0.0, 0.0)          # 추정 자세 = anchor ∘ odom  (자리 기록과 같은 틀)
        self.t0 = time.time()
        self.stop = False
        self.results = []
        self.flog = open(os.path.join(logdir, 'run.log'), 'a')
        self.fev = open(os.path.join(logdir, 'events.jsonl'), 'a')
        self.feed = None
        self._last_dry = 0.0
        self.lidar_mask = []                   # [(시작°, 끝°)] 쥔 물체가 가리는 라이다 각도 (pick 뒤 잼)

    # ---- 기록
    def log(self, msg):
        line = '%s [%6.1f s] %s' % (datetime.now().strftime('%H:%M:%S'), time.time() - self.t0, msg)
        print(line, flush=True)
        self.flog.write(line + '\n')
        self.flog.flush()

    def event(self, kind, **kw):
        kw.update(kind=kind, t=round(time.time() - self.t0, 2))
        self.fev.write(json.dumps(kw, ensure_ascii=False, default=float) + '\n')
        self.fev.flush()

    def say(self, key):
        text = self.c['say'].get(key, key)
        self.log('음성: %s%s' % (text, '' if self.live else ' (DRY: 안 보냄)'))
        self.io.say(text)

    def snap(self, tag):
        p = os.path.join(self.logdir, 'body_%s.jpg' % tag)
        ok = self.io.snap(p)
        self.log('본체 사진 %s: %s' % (tag, p if ok else '못 받음'))

    # ---- 안전
    def check_stop(self):
        if self.stop or self.io.stop_requested():
            self.stop = True
            raise Abort('멈춤 요청 (/ts/demo/stop 또는 Ctrl-C)')
        if time.time() - self.t0 > float(self.c['total_time_s']):
            raise Abort('전체 시간 제한 %.0f s 넘음' % self.c['total_time_s'])

    def arm_idle(self):
        a = self.io.arm_status()
        if a is None:
            return False, '팔 상태(/ts/arm/status)가 안 옴'
        if a.get('busy'):
            return False, '팔이 움직이는 중 (busy)'
        v = self.io.vision() or {}
        if v.get('ok') is None and v.get('note') == 'working':
            return False, '손목 노드가 일하는 중'
        return True, ''

    def blocked(self, v, w):
        sr = self.io.scan_raw()
        if sr is None:
            return '스캔이 안 옴'
        ang, r = sr
        ok = np.isfinite(r) & (r > 0.05) & (r < 3.0)
        for a0, a1 in self.lidar_mask:                 # 쥔 물체가 가리는 빔은 빼고 (그 방향은 깊이 카메라가 대신 봄)
            ok &= ~((ang >= math.radians(a0)) & (ang <= math.radians(a1)))
        pts = np.stack([self.c['lidar_x'] + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], axis=1)
        c = self.c
        if v > float(c['depth_check_min_v']) or (v > 0 and self.lidar_mask):
            f = self.io.depth_frame()
            if f is None:
                return '깊이 카메라가 안 옴 (빠른 주행에는 라이다 + 깊이 둘 다 필요)'
            why = depth_obstacle(f[0], f[1], c)
            if why:
                return why
        if abs(v) > 1e-4:
            if v > 0:
                m = (pts[:, 0] > c['body_front_m'] - 0.02) & (pts[:, 0] < c['body_front_m'] + c['obstacle_m'])
            else:
                return None      # 뒤는 라이다 시야(±110°) 밖: 후진은 느린 속도·짧은 거리로만 (설정 depart)
            m &= np.abs(pts[:, 1]) < c['corridor_half_m']
            if m.sum() >= 2:
                p = pts[m][np.argmin(pts[m][:, 0])]
                return '앞 %.2f m 에 점 %d 개 (y %+.2f)' % (p[0] - c['body_front_m'], int(m.sum()), p[1])
        elif abs(w) > 1e-4:
            d = np.hypot(pts[:, 0], pts[:, 1])
            if (d < c['rotate_clear_m']).sum() >= 2:
                return '회전 반지름 %.2f m 안에 점' % c['rotate_clear_m']
        return None

    def send(self, v, w):
        """모든 바퀴 명령은 여기로: 멈춤·시간·팔 busy·장애물 검사 뒤 보낸다. DRY 면 로그만."""
        if v == 0.0 and w == 0.0:
            self.io.send(0.0, 0.0)
            return
        try:
            self.check_stop()
        except Abort:
            self.io.send(0.0, 0.0)
            raise
        ok, why = self.arm_idle()
        if not ok and self.live:
            self.io.send(0.0, 0.0)
            raise Abort('주행 안 함: ' + why)
        b = self.blocked(v, w)
        if b:
            self.io.send(0.0, 0.0)
            raise Blocked(b, v, w)
        if not self.live:
            if time.time() - self._last_dry > 1.0:
                self.log('  [DRY] cmd_vel v=%+.3f w=%+.3f (안 보냄)' % (v, w))
                self._last_dry = time.time()
            return
        self.io.send(v, w)

    def halt(self):
        for _ in range(10):
            self.io.send(0.0, 0.0)
            time.sleep(0.03)

    # ---- 자세
    def pose(self):
        t0 = time.time()
        while True:
            o = self.io.odom_pose()
            if o is not None:
                return compose(self.anchor, o)
            if time.time() - t0 > 2.0:
                raise Abort('자세(%s)가 안 옴' % self.c['pose_topic'])
            time.sleep(0.05)

    def set_anchor(self, name):
        o = self.io.odom_pose()
        if o is None or name not in self.poses:
            return False
        self.anchor = compose(tuple(self.poses[name]), inv(o))
        return True

    def station_pose(self, name):
        if name not in self.poses:
            raise Abort('자리 %s 의 자세가 기록 안 됨 (demo.sh pose %s)' % (name, name))
        return tuple(self.poses[name])

    # ---- 주행 동작 (직진·제자리 회전)
    def _guarded(self, fn, *a):
        """막히면 멈추고 알린 뒤 blocked_wait_s 동안 비기를 기다렸다가 다시. 계속 막히면 실패."""
        said = False
        while True:
            try:
                return fn(*a)
            except Blocked as e:
                self.halt()
                self.log('막힘: %s -> 정지' % e)
                if not said:
                    self.say('blocked')
                    said = True
                t0 = time.time()
                while time.time() - t0 < float(self.c['blocked_wait_s']):
                    self.check_stop()
                    time.sleep(0.2)
                    if not self.blocked(e.v, e.w):     # 같은 동작(직진/회전)으로 다시 검사
                        break
                else:
                    raise Abort('막힘이 %.0f s 동안 안 풀림: %s' % (self.c['blocked_wait_s'], e))
                self.log('비었음 -> 계속')

    def _lims(self, near_to):
        if near_to is not None:
            p = self.pose()
            if math.hypot(p[0] - near_to[0], p[1] - near_to[1]) < self.c['near_m']:
                return self.c['near_linear'], self.c['near_angular']
        return self.c['max_linear'], self.c['max_angular']

    def rotate_to(self, yaw, near_to=None):
        c = self.c
        t0, ok = time.time(), 0
        while True:
            e = la.wrap(yaw - self.pose()[2])
            if abs(e) < math.radians(c['yaw_tol_deg']):
                ok += 1
                self.send(0.0, 0.0)
                if ok >= 3 or not self.live:
                    return
            else:
                ok = 0
                _, wmax = self._lims(near_to)
                w = max(c['min_angular'], min(wmax, c['k_ang'] * abs(e))) * (1 if e > 0 else -1)
                self.send(0.0, w)
                if not self.live:
                    self.log('  [DRY] 회전 %+.1f° 예정' % math.degrees(e))
                    return
            if time.time() - t0 > c['step_time_s']:
                raise Abort('회전 시간 초과')
            time.sleep(0.05)

    def straight_to(self, xy, yaw_hold, near_to=None, reverse=False):
        c = self.c
        t0, ok = time.time(), 0
        while True:
            p = self.pose()
            dx, dy = xy[0] - p[0], xy[1] - p[1]
            along = math.cos(yaw_hold) * dx + math.sin(yaw_hold) * dy
            if abs(along) < c['pos_tol_m']:
                ok += 1
                self.send(0.0, 0.0)
                if ok >= 3 or not self.live:
                    return
            else:
                ok = 0
                vmax, wmax = self._lims(near_to)
                if reverse:
                    vmax = min(vmax, c['near_linear'])
                v = max(-vmax, min(vmax, c['k_lin'] * along))
                if abs(v) < 0.01:
                    v = 0.01 if v > 0 else -0.01
                w = max(-wmax, min(wmax, c['k_head'] * la.wrap(yaw_hold - p[2])))
                self.send(v, w)
                if not self.live:
                    self.log('  [DRY] 직진 %+.2f m 예정 (최대 %.2f m/s)' % (along, vmax))
                    return
            if time.time() - t0 > c['step_time_s']:
                raise Abort('직진 시간 초과')
            time.sleep(0.05)

    def drive_to(self, goal, near_to=None, final_yaw=True):
        """회전 -> 직진 -> 회전. goal = (x, y, yaw) (자리 기록 틀)."""
        p = self.pose()
        d = math.hypot(goal[0] - p[0], goal[1] - p[1])
        self.log('이동: (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°), 거리 %.2f m' % (
            p[0], p[1], math.degrees(p[2]), goal[0], goal[1], math.degrees(goal[2]), d))
        if d > self.c['pos_tol_m']:
            h = math.atan2(goal[1] - p[1], goal[0] - p[0])
            self._guarded(self.rotate_to, h, near_to)
            self._guarded(self.straight_to, goal[:2], h, near_to)
        if final_yaw:
            self._guarded(self.rotate_to, goal[2], near_to)

    # ---- 라이다 주차
    def align(self, station, stage, overrides):
        cfg = dict(self.lcfg)
        cfg.update({k: v for k, v in overrides.items() if k != 'attempts'})
        self.feed.cfg.update({k: cfg[k] for k in ('max_offset_m', 'max_offset_deg')})
        if not self.live:
            st = self.feed.get().get('station') or {}
            self.feed.select(station)
            time.sleep(0.5)
            st = self.feed.get().get('station') or {}
            self.log('  [DRY] %s %s: %s' % (stage, station, la.fmt_err(st) if st.get('visible') else '다리 못 맞춤 %s' % st))
            return {'success': False, 'dry': True, 'message': 'DRY'}

        def send(v, w):
            self.send(v, w)
        r = als.run_align(cfg, self.feed, station, send, lambda: self.stop or self.io.stop_requested(),
                          log=self.log, **als.plugins(la))
        self.halt()
        self.log('  %s %s: %s' % (stage, station, als.fmt_result(r)))
        return r

    def find_legs(self, station):
        """가르친 다리가 보이나. 안 보이면 제자리에서 search_deg 만큼씩 돌며 찾는다."""
        self.feed.cfg.update({k: self.c['coarse'][k] for k in ('max_offset_m', 'max_offset_deg')})
        self.feed.select(station)

        def seen():
            time.sleep(0.6)
            st = self.feed.get().get('station') or {}
            if not st.get('taught'):
                raise Abort('라이다 자리 %s 를 안 가르침 (demo.sh teach %s)' % (station, station))
            return st if st.get('visible') else None
        st = seen()
        if st:
            return st
        for dd in self.c['search_deg']:
            self.log('  다리 못 찾음 -> 제자리 %+d° 돌며 찾기' % dd)
            self._guarded(self.rotate_to, la.wrap(self.pose()[2] + math.radians(dd)), None)
            st = seen()
            if st:
                return st
            if not self.live:
                break
        return None

    def check_carry_occlusion(self, base):
        """운반 자세에서 쥔 물체가 라이다 평면을 가리는지: 집기 전·후 같은 자리 스캔을 비교해 가까워진 빔 = 가림.
        깊이 카메라 시야(±depth_fov_deg) 안이면 그 각도를 빼고 깊이로 대신 보고, 진행 방향 쪽(±carry_block_deg)인데 깊이 밖이면 주행 안 함."""
        now = self.io.scan_raw()
        if base is None or now is None or len(base[1]) != len(now[1]):
            self.log('!! 운반 자세 가림 검사: 스캔 비교 못 함 -> 주행 안 함')
            return False
        ang, r0 = base
        r1 = now[1]
        occ = np.isfinite(r1) & (r1 < float(self.c['carry_occ_m'])) & (~np.isfinite(r0) | (r0 - r1 > 0.1))
        if not occ.any():
            self.log('운반 자세: 라이다 평면 가림 없음')
            return True
        deg = np.degrees(ang[occ])
        self.lidar_mask = [(float(deg.min()) - 2.0, float(deg.max()) + 2.0)]
        fov, crit = float(self.c['depth_fov_deg']), float(self.c['carry_block_deg'])
        bad = deg[(np.abs(deg) > fov) & (np.abs(deg) < crit)]
        self.log('운반 자세: 쥔 물체가 라이다 %.0f~%.0f° 를 가림 (빔 %d) -> 그 각도는 라이다에서 빼고 깊이 카메라로 봄' % (
            deg.min(), deg.max(), int(occ.sum())))
        self.event('carry_occlusion', deg=[float(deg.min()), float(deg.max())], beams=int(occ.sum()), uncovered=len(bad))
        if len(bad):
            self.log('!! 가린 각도 일부(%.0f~%.0f°)가 깊이 카메라 시야 밖 진행 방향 -> 주행 안 함 (운반 자세 바꿔야 함)' % (bad.min(), bad.max()))
            self.say('check')
            return False
        return True

    def confirm_target(self, name, st):
        """라이다 모양만 믿지 않는다 (11/18 사고: L자 모양을 식탁으로 봄): 라이다로 맞춘 다리 자리에 본체 카메라로도
        (1) 깊이 다리가 있고 (2) 컬러가 흰색(종이컵)인지 본다. confirm_min_legs 개 이상이면 확인."""
        legs = np.asarray(st.get('taught_legs') or [])
        if not len(legs):
            return False
        pose = (st['fwd_m'], st['left_m'], math.radians(st['turn_deg']))     # 자리 기준 지금 LIMO
        rel = [compose(inv(pose), (p[0], p[1], 0.0))[:2] for p in legs]     # 지금 LIMO 기준 다리
        dl = self.io.depth_legs(self.lcfg)
        dlegs = dl[0] if dl else np.zeros((0, 2))
        img = self.io.color()
        f = self.io.depth_frame()
        K = f[1] if f else None
        n_in, n_ok, notes = 0, 0, []
        for (x, y) in rel:
            uv = project(K, self.c, x, y, float(self.c['floor_z']) + 0.06) if K else None
            if uv is None or not (0 <= uv[0] < 640 and 0 <= uv[1] < 480):
                continue
            n_in += 1
            dok = len(dlegs) and float(np.min(np.linalg.norm(dlegs - np.array([x, y]), axis=1))) < 0.06
            if img is not None:
                u, v = int(uv[0]), int(uv[1])
                g = float(img[max(0, v - 3):v + 4, max(0, u - 3):u + 4].mean())
                cok = g > float(self.c['white_min'])
            else:
                g, cok = float('nan'), True
            notes.append('(%.2f,%.2f) 깊이 %s 밝기 %.0f' % (x, y, 'O' if dok else 'X', g))
            n_ok += int(bool(dok) and cok)
        need = int(self.c['confirm_min_legs'])
        good = n_ok >= need
        self.log('  본체 카메라 확인 %s: 화면 안 다리 %d, 확인 %d/%d 필요 -> %s  %s' % (name, n_in, n_ok, need, '맞음' if good else '아님', '; '.join(notes)))
        self.event('confirm', name=name, n_in=n_in, n_ok=n_ok, ok=good)
        return good

    def far_locate(self, name):
        """멀리서(0.5~3 m) 자리 찾기: 본체 깊이 카메라 다리 + 라이다 다리를 가르친 다리 모양과 맞춘다 (lidar_align.estimate_pose).
        odom 으로 예상한 자세를 prior 로 줘서 직사각형의 180° 뒤집힌 해를 고르지 않고, 예상과 너무 다르면 버린다.
        찾으면 그 자리 기록으로 자세를 고친다 (anchor). 반환: 고친 양 (m, °) 또는 None."""
        taught = (la.load_stations(self.lcfg).get(name) or {}).get('legs')
        if not taught:
            return None
        sp = self.station_pose(name)
        pred = compose(inv(sp), self.pose())               # 자리 기준 지금 LIMO (예상)
        dl = self.io.depth_legs(self.lcfg)
        dleg = dl[0] if dl else np.zeros((0, 2))
        lleg = np.asarray(self.feed.get().get('legs') or np.zeros((0, 2))).reshape(-1, 2)
        cand = list(dleg)
        for p in lleg:
            if not cand or min(np.linalg.norm(np.asarray(cand) - p, axis=1)) > 0.05:
                cand.append(p)
        cand = np.asarray(cand).reshape(-1, 2)
        lim = self.c['far']
        cfg = dict(self.lcfg, max_offset_m=float(lim['max_offset_m']), max_offset_deg=180.0, match_tol_m=float(lim['match_tol_m']))
        est = la.estimate_pose(taught, cand, cfg, prior=np.array(pred)) if len(cand) >= 2 else None
        info = '깊이 다리 %d, 라이다 다리 %d, 바닥 %s' % (len(dleg), len(lleg), None if not dl or dl[1] is None else round(dl[1], 3))
        if est is None or len(est['pairs']) < int(lim['min_legs']):
            self.log('  멀리 찾기 %s: 못 맞춤 (%s)' % (name, info))
            return None
        x, y, th = est['pose']
        dpos = math.hypot(x - pred[0], y - pred[1])
        dyaw = math.degrees(la.wrap(th - pred[2]))
        if dpos > lim['max_fix_m'] or abs(dyaw) > lim['max_fix_deg']:
            self.log('  멀리 찾기 %s: 예상과 너무 다름 (%.2f m, %.0f°) -> 안 씀 (%s)' % (name, dpos, dyaw, info))
            return None
        o = self.io.odom_pose()
        self.anchor = compose(compose(sp, (x, y, th)), inv(o))
        self.log('  멀리 찾기 %s: 다리 %d 개 맞음 (잔차 %.1f cm) -> 자세 %.2f m, %+.1f° 고침 (%s)' % (
            name, len(est['pairs']), est['rms'] * 100, dpos, dyaw, info))
        self.event('far_locate', name=name, fix_m=dpos, fix_deg=dyaw, legs=len(est['pairs']), rms=est['rms'])
        return dpos, dyaw

    def relocalize(self):
        """보이는 자리(식기함·식탁) 다리로 자세를 고친다 (출발 자리에는 다리가 없어 돌아갈 때 odom 오차가 쌓이므로)."""
        for n in (self.c['holder'], self.c['table']):
            if n in self.poses and self.far_locate(n):
                return True
        return False

    def go_station(self, name):
        sp = self.station_pose(name)
        back = float(self.c['approach'].get(name, 0.55))
        pre = compose(sp, (-back, 0.0, 0.0))
        t = time.time()
        self.log('== %s 로 이동 (자리 뒤 %.2f m 에서 들어감)' % (name, back))
        for v in (self.c.get('via') or {}).get(name) or []:     # 가구를 가로지르지 않게 기록해 둔 경유점 (demo.sh pose <경유점 이름>)
            vp = self.station_pose(v)
            self.log('  경유점 %s' % v)
            self.drive_to(vp, final_yaw=False)
        p = self.pose()
        d = math.hypot(pre[0] - p[0], pre[1] - p[1])
        if d > self.c['far']['check_every_m']:
            # 멀면: 목표 쪽으로 돌고 -> 카메라·라이다로 자리를 찾아 자세를 고친 뒤 -> 일정 거리마다 다시 고치며 다가간다
            self._guarded(self.rotate_to, math.atan2(sp[1] - p[1], sp[0] - p[0]), None)
            self.far_locate(name)
            while True:
                p = self.pose()
                d = math.hypot(pre[0] - p[0], pre[1] - p[1])
                if d <= self.c['far']['check_every_m'] or not self.live:
                    break
                h = math.atan2(pre[1] - p[1], pre[0] - p[0])
                self._guarded(self.rotate_to, h, sp)
                step = d - self.c['far']['check_every_m'] * 0.8
                self._guarded(self.straight_to, (p[0] + step * math.cos(h), p[1] + step * math.sin(h)), h, sp)
                self._guarded(self.rotate_to, math.atan2(sp[1] - self.pose()[1], sp[0] - self.pose()[0]), sp)
                self.far_locate(name)
        self.drive_to(pre, near_to=sp)
        st = self.find_legs(name)
        if st is None:
            return self._fail_park(name, '다리를 못 찾음', t)
        self.log('  다리 찾음: %s' % la.fmt_err(st))
        if not self.confirm_target(name, st):
            return self._fail_park(name, '라이다 다리 모양은 맞지만 본체 카메라로 확인 안 됨', t)
        r = self.align(name, 'coarse', self.c['coarse'])
        if not r.get('success') and not r.get('dry'):
            return self._fail_park(name, 'coarse: ' + r.get('message', ''), t)
        n = int(self.c['fine'].get('attempts', 2))
        for k in range(n):
            r = self.align(name, 'fine%d' % (k + 1), self.c['fine'])
            if r.get('success') or r.get('dry'):
                break
            self.log('  평행 맞추기 %d/%d 실패: %s' % (k + 1, n, r.get('message')))
        if not r.get('success') and not r.get('dry'):
            return self._fail_park(name, 'fine: ' + r.get('message', ''), t)
        getattr(self.io, 'parked', lambda n: None)(name)   # 가짜 세상: 참 오차 출력
        if self.live:
            self.set_anchor(name)            # 라이다로 맞춘 자리 = 기록한 자리 -> odom 누적 오차를 여기서 지운다
        res = {'stage': 'park_' + name, 'ok': True, 'dry': bool(r.get('dry')), 's': round(time.time() - t, 1),
               'err': r.get('errors'), 'dist_cm': round(100 * r.get('distance_error_m', float('nan')), 1),
               'yaw_deg': round(r.get('angle_error_deg', float('nan')), 2)}
        self.results.append(res)
        self.event('park', **res)
        return True

    def _fail_park(self, name, why, t):
        self.halt()
        self.log('!! %s 주차 실패: %s' % (name, why))
        res = {'stage': 'park_' + name, 'ok': False, 'why': why, 's': round(time.time() - t, 1)}
        self.results.append(res)
        self.event('park', **res)
        self.say('check')
        return False

    def depart(self, name):
        """자리를 같은 줄(lane)로 떠난다: 판 옆에서 바로 제자리 회전하면 판 모서리에 닿는다 (판 윗면은 라이다에 안 보임)."""
        d = self.c.get('depart') or {}
        mode, m = d.get('mode', 'forward'), float(d.get('m', 0.55))
        sp = self.pose()
        if mode == 'back':
            m = min(m, float(self.c['max_reverse_m']))
            self.log('== %s 에서 같은 줄로 %.2f m 후진 (뒤는 라이다 안 보임, %.2f m/s)' % (name, m, self.c['near_linear']))
            self._guarded(self.straight_to, compose(sp, (-m, 0.0, 0.0))[:2], sp[2], None, True)
        else:
            self.log('== %s 에서 같은 줄로 %.2f m 앞으로' % (name, m))
            self._guarded(self.straight_to, compose(sp, (m, 0.0, 0.0))[:2], sp[2], sp)

    # ---- 팔
    def arm(self, req, stage):
        rid = 'demo_%s_%s' % (stage, datetime.now().strftime('%H%M%S'))
        req = dict(req, id=rid)
        t = time.time()
        ok, why = self.arm_idle()
        self.log('== 팔 %s: %s' % (stage, json.dumps(req, ensure_ascii=False)))
        if not self.live:
            self.log('  [DRY] /ts/arm/vision_req 안 보냄 (팔 상태: %s)' % ('준비됨' if ok else why))
            self.results.append({'stage': stage, 'ok': None, 'dry': True})
            return True
        if not ok:
            return self._arm_res(stage, False, '보내기 전: ' + why, t, {})
        self.io.arm_req(req)
        out = {}
        while True:
            try:
                self.check_stop()
            except Abort:
                self.io.arm_stop()
                raise
            v = self.io.vision() or {}
            if v.get('id') == rid and v.get('ok') is not None:
                out = v
                break
            if time.time() - t > float(self.c['arm_timeout_s']):
                self.io.arm_stop()
                return self._arm_res(stage, False, '시간 초과 %.0f s' % self.c['arm_timeout_s'], t, out)
            time.sleep(0.2)
        files = self.io.wrist_files(rid, self.logdir)
        self.log('  손목 사진: %s' % files)
        good = bool(out.get('ok')) and (stage != 'pick' or out.get('held') is not False)
        return self._arm_res(stage, good, out.get('why') or ('held=%s' % out.get('held')), t, out)

    def _arm_res(self, stage, ok, why, t, out):
        res = {'stage': stage, 'ok': ok, 'why': why, 's': round(time.time() - t, 1),
               'held': out.get('held'), 'grip_pos': out.get('grip_pos'), 'n_looks': out.get('n_looks')}
        self.results.append(res)
        self.event('arm', **res, raw=out)
        self.log('  팔 %s %s: %s (%.0f s)' % (stage, '성공' if ok else '실패', why, res['s']))
        if not ok:
            self.say('fail_plate')
        return ok

    # ---- 전체
    def run(self, steps, start_at):
        c = self.c
        self.log('시작: %s, 단계 %s, 출발 자리 %s, 로그 %s' % ('LIVE' if self.live else 'DRY (명령 안 보냄)', steps, start_at, self.logdir))
        if not self.set_anchor(start_at):
            self.log('출발 자리 %s 기록이 없거나 자세가 안 옴 -> odom 그대로 씀' % start_at)
        self.feed = self.io.make_feed(self.lcfg)
        self.say('start')
        self.snap('start')
        ok = True
        try:
            if 'holder' in steps:
                ok = self.go_station(c['holder'])
                self.snap('holder_parked')
            if ok and 'pick' in steps:
                req = dict(c['pick'])
                if c.get('pick_mode') == 'carry':
                    req['mode'] = 'carry'
                base = self.io.scan_raw()
                ok = self.arm(req, 'pick')
                if ok and c.get('pick_mode') == 'carry':
                    ok = self.check_carry_occlusion(base)
            if ok and 'table' in steps:
                if 'holder' in steps:
                    self.depart(c['holder'])
                ok = self.go_station(c['table'])
                self.snap('table_parked')
            if ok and 'place' in steps:
                if c.get('pick_mode') != 'carry':
                    self.log('place 건너뜀: pick_mode=put (접시를 식기함에 되놓았음)')
                else:
                    ok = self.arm(dict(c['place']), 'place')
                    self.lidar_mask = []
            if ok and 'home' in steps:
                last = c['table'] if 'table' in steps else (c['holder'] if 'holder' in steps else None)
                if last:
                    self.depart(last)
                t = time.time()
                for v in (c.get('via') or {}).get(c['start']) or []:
                    self.log('  경유점 %s' % v)
                    self.drive_to(self.station_pose(v), final_yaw=False)
                    self.relocalize()
                self.relocalize()
                self.drive_to(self.station_pose(c['start']))
                self.results.append({'stage': 'home', 'ok': True, 's': round(time.time() - t, 1)})
                self.snap('home')
            if ok:
                self.say('done')
        except Abort as e:
            ok = False
            self.halt()
            if self.live:
                self.io.arm_stop()
            self.log('!! 중단: %s (바퀴 0%s)' % (e, ', /ts/arm/stop 보냄' if self.live else ''))
            self.results.append({'stage': 'abort', 'ok': False, 'why': str(e)})
            self.say('check')
        finally:
            self.halt()
            if self.feed is not None:
                self.feed.close()
        self.log('끝 (%.0f s): %s' % (time.time() - self.t0, '성공' if ok else '실패'))
        for r in self.results:
            self.log('  %s' % json.dumps(r, ensure_ascii=False, default=float))
        self.event('summary', ok=ok, results=self.results, total_s=round(time.time() - self.t0, 1))
        return ok


# ---------------------------------------------------------------- 명령
def load_cfgs(args):
    path = args.config or os.path.join(HERE, '..', 'config', 'demo_runner.yaml')
    cfg = load_yaml(path)
    lp = next((q for q in (os.path.join(NAV_DIR, 'lidar_align.yaml'), os.path.join(NAV_DIR, '..', 'config', 'lidar_align.yaml'))
               if os.path.exists(q)), None)
    lcfg = la.load_config(argparse.Namespace(config=lp, profile='real'))
    lcfg['tol_yaw_deg'] = cfg['fine']['tol_yaw_deg']
    lcfg['odom_topic'] = None
    cfg['lidar_x'] = lcfg['lidar_offset_x_m']
    cfg['poses_path'] = os.path.expanduser(cfg['poses_path'])
    return cfg, lcfg


def cmd_pose(cfg, io, name):
    t0 = time.time()
    while io.odom_pose() is None and time.time() - t0 < 8:
        time.sleep(0.1)
    o = io.odom_pose()
    if o is None:
        print('자세가 안 옴 (%s)' % cfg['pose_topic'])
        return 1
    d = load_yaml(cfg['poses_path'])
    d.setdefault('poses', {})[name] = [round(v, 4) for v in o]
    d.setdefault('meta', {})[name] = {'at': datetime.now().isoformat(timespec='seconds'), 'topic': cfg['pose_topic']}
    save_yaml(cfg['poses_path'], d)
    print('저장: %s = x %.3f y %.3f yaw %.1f° (%s, %s)' % (name, o[0], o[1], math.degrees(o[2]), cfg['pose_topic'], cfg['poses_path']))
    return 0


def cmd_check(cfg, lcfg, io):
    time.sleep(3.0)
    print('자세 %s: %s' % (cfg['pose_topic'], io.odom_pose()))
    sr = io.scan_raw()
    print('스캔: %s' % ('없음' if sr is None else '%d 빔' % len(sr[1])))
    f = io.depth_frame()
    print('본체 깊이: %s' % ('없음' if f is None else '%dx%d, 유효 %.0f%%, 앞 장애물 검사: %s' % (
        f[0].shape[1], f[0].shape[0], 100 * (f[0] > 0).mean(), depth_obstacle(f[0], f[1], cfg))))
    a = io.arm_status()
    print('팔 상태: %s' % ('없음' if a is None else 'busy=%s alarm=%s' % (a.get('busy'), (a.get('alarm') or {}).get('state'))))
    v = io.vision()
    print('손목 노드 마지막 결과: %s' % ('없음' if v is None else {k: v.get(k) for k in ('id', 'cmd', 'ok', 'why')}))
    poses = load_yaml(cfg['poses_path']).get('poses') or {}
    print('자리 기록 (%s): %s' % (cfg['poses_path'], poses or '없음'))
    st = la.load_stations(lcfg)
    print('라이다 자리 (%s): %s' % (lcfg['stations_path'], sorted(st) or '없음'))
    dl = io.depth_legs(lcfg)
    print('본체 깊이 다리 후보: %s' % ('사진 없음' if dl is None else '%d 개 %s, 바닥 높이 %s m' % (
        len(dl[0]), [[round(x, 3) for x in p] for p in dl[0]], None if dl[1] is None else round(dl[1], 3))))
    feed = io.make_feed(lcfg)
    try:
        time.sleep(0.5)
        s = feed.get()
        print('지금 다리 후보 %d 개: %s' % (len(s.get('legs', [])), [[round(x, 3) for x in p] for p in s.get('legs', [])]))
        for name in sorted(st):
            feed.cfg.update({k: cfg['coarse'][k] for k in ('max_offset_m', 'max_offset_deg')})
            feed.select(name)
            time.sleep(0.6)
            x = feed.get().get('station') or {}
            print('  %s: %s' % (name, la.fmt_err(x) if x.get('visible') else '안 맞음'))
    finally:
        feed.close()
    return 0


def main():
    ap = argparse.ArgumentParser(description='LIMO 혼자 시연 실행기')
    ap.add_argument('--config')
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--live', action='store_true', help='바퀴·팔·음성 명령을 실제로 보냄 (없으면 DRY)')
    r.add_argument('--steps', default='holder,pick,table,place,home')
    r.add_argument('--start-at', help='출발 자리 이름 (기본 설정 start)')
    r.add_argument('--fake', action='store_true', help='가짜 세상으로 시험 (ROS 없음, test_demo_fake.py)')
    p = sub.add_parser('pose')
    p.add_argument('name')
    sub.add_parser('check')
    args = ap.parse_args()
    cfg, lcfg = load_cfgs(args)
    if args.cmd == 'run' and args.fake:
        import test_demo_fake
        io = test_demo_fake.FakeIO(cfg, lcfg)
        live = True
    else:
        live = args.cmd == 'run' and args.live
        io = RosIO(cfg, live)
    try:
        if args.cmd == 'pose':
            return cmd_pose(cfg, io, args.name)
        if args.cmd == 'check':
            return cmd_check(cfg, lcfg, io)
        logdir = os.path.join(os.path.expanduser(cfg['log_root']), datetime.now().strftime('%Y%m%d_%H%M%S') + ('_live' if live else '_dry'))
        os.makedirs(logdir, exist_ok=True)
        rn = Runner(cfg, lcfg, io, live, logdir)

        def on_sig(*_):
            rn.stop = True
            io.send(0.0, 0.0)
        signal.signal(signal.SIGINT, on_sig)
        signal.signal(signal.SIGTERM, on_sig)
        time.sleep(2.0)                 # 발견·첫 메시지
        steps = [s.strip() for s in args.steps.split(',') if s.strip()]
        return 0 if rn.run(steps, args.start_at or cfg['start']) else 1
    finally:
        io.close()


if __name__ == '__main__':
    sys.exit(main())
