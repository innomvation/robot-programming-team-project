#!/usr/bin/env python3
"""ArUco 마커로 식기함 앞 자리 맞추기 - 1단계 (가르치기 + 오차 재기, 바퀴는 움직이지 않는다).

LIMO 호스트에서 표준 python3 + OpenCV 로 실행한다 (ROS 불필요).
카메라는 한 프로그램만 열 수 있으므로, 카메라를 잡은 프로세스(view 또는 measure)가
디버그 화면(MJPEG)과 상태(JSON)를 HTTP 로 낸다. 이미 view 가 떠 있으면 teach/measure 는
카메라를 새로 열지 않고 그 프로세스에 요청만 보낸다.

  python3 aruco_align.py view                     # 디버그 화면만 (http://<bind>:<port>/)
  python3 aruco_align.py teach holder_a 0         # 지금 자리를 holder_a 기준으로 저장 (마커 ID 0)
  python3 aruco_align.py measure holder_a         # 기준과의 오차를 계속 출력
  python3 aruco_align.py measure                  # 기준 없이 마커 상대 위치만 출력
  python3 aruco_align.py measure --duration 10    # 10초 뒤 평균·표준편차 요약하고 끝
  python3 aruco_align.py compare holder_a holder_a_2   # 가르친 두 값의 차이 (재현성 확인)
  python3 aruco_align.py --profile sim view       # Webots: ROS 토픽에서 영상 (설정 파일의 sim 묶음)

카메라 입력은 --source 로 바꿔 끼운다:
  video:0              OpenCV 장치 번호 (기본, 실물 /dev/video0)
  ros:/camera/color/image_raw   sensor_msgs/Image 또는 CompressedImage 구독 (rclpy 는 이때만 import)
  --camera-info /camera/color/camera_info   있으면 그 내부 파라미터를 쓰고, 없으면 시야각 근사
설정 파일(기본: 이 스크립트 옆 aruco_align.yaml 또는 ../config/aruco_align.yaml)의
profiles.real / profiles.sim 묶음에 마커 크기, 카메라 오프셋, 자리 파일 경로, cmd_vel 토픽을 둔다.

출력 (LIMO 기준, 가르친 자리와의 차이):
  앞뒤 +        = 기준보다 앞으로(벽 쪽으로) 더 나가 있다            <- 튼튼함 (마커 중심 거리)
  마커점좌우 +  = 마커가 기준보다 오른쪽에 보인다
                = (LIMO 가 왼쪽으로 간 양) + (왼쪽으로 돈 각도 x 마커까지 거리)  <- 튼튼함 (마커 중심 방향)
  참고 좌우/회전 = 6자유도 자세(solvePnP)로 둘을 나눈 값. 작은 마커를 정면에서 보면
                  마커 기울기 추정이 약해서 1~2 cm, 1~3° 씩 흔들릴 수 있다 (문서 참고).
  되돌리려면 반대로 움직이면 된다.
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time
import urllib.error
import urllib.request
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

try:
    import yaml
except ImportError:  # PyYAML 이 없으면 JSON 으로 저장한다 (YAML 은 JSON 의 상위 집합)
    yaml = None

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_CANDIDATES = [
    os.path.expanduser('~/.config/ts_aruco/config.yaml'),
    os.path.join(HERE, 'aruco_align.yaml'),
    os.path.join(HERE, '..', 'config', 'aruco_align.yaml'),
]
PID_PATH = '/tmp/ts_aruco.pid'

# 설정 파일이 없을 때의 값 (= 실물 LIMO). 설정 파일의 profiles.<이름> 이 이 위에 덮어쓴다.
DEFAULTS = {
    'source': 'video:0',         # video:<장치번호> 또는 ros:<영상 토픽>
    'camera_info': None,         # ros 입력일 때 CameraInfo 토픽 (없으면 hfov_deg 근사)
    'width': 1632,               # video 입력 요청 해상도 (실제 값은 카메라가 정한다)
    'height': 1224,
    'bind': '100.74.196.60',     # 디버그 화면은 Tailscale 주소에만 연다
    'port': 8091,
    'stations_path': '~/.config/ts_aruco/stations.yaml',
    'dictionary': 'DICT_4X4_50',
    'marker_size_m': 0.078,      # 검은 네모 실측 한 변
    # 내부 파라미터 (ros 입력에 camera_info 가 있으면 그게 최우선). 우선순위: fx > ref_* > hfov_deg.
    # ref_*: 다른 해상도에서 읽은 값을 지금 해상도로 비례 변환한다 (같은 센서 영역이라는 가정).
    #   기본값 = 우리 LIMO 의 Dabai DC1 컬러 camera_info (640x480, OrbbecSDK 가 낸 값,
    #   webots_ros2_limo/limo_sensors.py 에 기록). 1632x1224 도 4:3 이라 같은 영역으로 가정.
    'ref_fx': 490.8955,
    'ref_cx': 317.5404,
    'ref_cy': 217.3939,
    'ref_width': 640,
    'ref_height': 480,
    'hfov_deg': 66.2,            # ref_* 를 비웠을 때만 쓰는 수평 시야각 (= 2*atan(320/490.9))
    'fx': None,
    # 컬러 카메라 렌즈가 LIMO 회전 중심(base_link)에서 떨어진 거리 (가정, 문서 참고).
    'camera_offset_x_m': 0.096,  # 앞(+)
    'camera_offset_y_m': -0.015, # 왼쪽(+)
    'process_hz': 10.0,          # 마커 찾기 최대 횟수/초 (CPU 아끼기)
    'detect_scale': 0.5,         # 이 비율로 줄인 영상에서 찾고, 꼭짓점은 원래 영상에서 subpixel 로 다듬는다
    'stream_width': 960,         # 디버그 화면 폭 (비율 유지)
    'smooth_n': 5,               # measure 출력 이동평균 프레임 수
    # ---- 2단계(바퀴로 맞추기, align_station.py). 1단계 명령은 쓰지 않는다.
    'cmd_vel_topic': '/cmd_vel',
    'cmd_vel_stamped': False,    # 실물 Twist / 시뮬 TwistStamped
    'action_name': '/ts/align_to_station',
    'max_linear': 0.03,          # m/s
    'max_angular': 0.15,         # rad/s
    'min_linear': 0.006,         # 이보다 느린 명령은 바퀴가 안 움직일 수 있어 올려 준다 (가정, 실물 확인 필요)
    'min_angular': 0.03,
    'max_fwd_m': 0.08,           # 한 번 맞추기에서 움직이는 총량 (명령 적분 기준, 시작 자리에서)
    'max_side_m': 0.08,
    'max_turn_deg': 15.0,
    'tol_xy_m': 0.01,            # 허용 오차
    'tol_yaw_deg': 1.0,
    # 마커 하나로 잰 회전(약한 값)의 측정 한계. 이보다 작은 회전 오차는 잡음으로 보고 고치지 않는다
    # (합성 영상 시험: 참 오차 0 인데 ±1~2.5° 로 나옴). 회전 판정은 max(tol_yaw_deg, yaw_noise_deg).
    'yaw_noise_deg': 2.5,
    'lost_timeout_s': 0.5,       # 마커를 이 시간 넘게 놓치면 정지·실패
    'time_limit_s': 20.0,
    'k_linear': 0.6,             # P 이득 (1/s): 속도 = 이득 x 오차
    'k_angular': 0.8,
    'control_hz': 20.0,
    'settle_s': 0.6,             # 멈춘 뒤 이만큼 기다렸다가
    'check_frames': 8,           # 이 프레임 수를 평균해 끝 판정 (회전은 약한 값이라 평균이 필요)
    'side_attempts': 1,          # 좌우 오차를 돌고-가고-돌기로 고치는 최대 횟수
    'side_alpha_deg': 14.0,      # 돌고-가고-돌기에서 비스듬히 가는 최대 각도 (제한에 걸리면 줄인다)
    'odom_topic': None,          # 있으면 취소 뒤 실제로 멈췄는지 이 토픽 속도로 확인 (없으면 0 속도 0.3 s 발행)
}

DIR_TEXT = {
    'fwd': ('앞으로 더 나감', '덜 나감'),
    'left': ('왼쪽', '오른쪽'),
    'turn': ('왼쪽으로 돎', '오른쪽으로 돎'),
}


# ---------------------------------------------------------------- 파일

def load_yaml(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        text = f.read()
    if yaml is not None:
        return yaml.safe_load(text) or {}
    return json.loads(text) if text.strip() else {}


def save_yaml(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        if yaml is not None:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
        else:
            json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def load_config(args):
    path = args.config or os.environ.get('TS_ARUCO_CONFIG')
    if not path:
        path = next((p for p in CONFIG_CANDIDATES if os.path.exists(p)), None)
    raw = load_yaml(path) if path else {}
    profile = args.profile or os.environ.get('TS_ARUCO_PROFILE') or raw.get('profile', 'real')
    cfg = dict(DEFAULTS)
    cfg.update({k: v for k, v in raw.items() if k in DEFAULTS})        # 공통 값
    prof = (raw.get('profiles') or {}).get(profile)
    if raw.get('profiles') and prof is None:
        raise SystemExit('설정 %s 에 profiles.%s 가 없음' % (path, profile))
    cfg.update({k: v for k, v in (prof or {}).items() if k in DEFAULTS})
    for k in DEFAULTS:                                                   # 명령줄이 가장 우선
        v = getattr(args, k, None)
        if v is not None:
            cfg[k] = v
    cfg['stations_path'] = os.path.expanduser(cfg['stations_path'])
    cfg['_config_path'] = path
    cfg['_profile'] = profile
    return cfg


# ---------------------------------------------------------------- 기하

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def camera_matrix(cfg, w, h):
    """(K, 설명). 보정값이 없으므로 근사다."""
    if cfg['fx']:
        fx, cx, cy, how = float(cfg['fx']), w / 2.0, h / 2.0, 'fx %.1f 설정' % cfg['fx']
    elif cfg.get('ref_fx'):
        sx, sy = w / float(cfg['ref_width']), h / float(cfg['ref_height'])
        fx = float(cfg['ref_fx']) * sx
        cx, cy = float(cfg['ref_cx']) * sx, float(cfg['ref_cy']) * sy
        how = '%dx%d camera_info 비례 (fx %.1f)' % (cfg['ref_width'], cfg['ref_height'], fx)
    else:
        fx = (w / 2.0) / math.tan(math.radians(cfg['hfov_deg']) / 2.0)
        cx, cy, how = w / 2.0, h / 2.0, 'hfov %.1f° 근사 (fx %.1f)' % (cfg['hfov_deg'], fx)
    return np.array([[fx, 0, cx], [0, fx, cy], [0, 0, 1]], dtype=np.float64), how


def object_points(size):
    s = size / 2.0  # SOLVEPNP_IPPE_SQUARE 가 요구하는 순서 = ArUco 꼭짓점 순서 (TL, TR, BR, BL)
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)


def solve_pose(corners, K, size, ref_rvec=None, D=None):
    """IPPE_SQUARE 의 두 해 중 하나를 고른다.

    정면에 가까운 작은 마커는 두 해(좌우로 거울처럼 기운 자세)의 재투영 오차가 비슷하다.
    오차가 뚜렷이 작은 해가 있으면 그것을, 비슷하면 이전/기준 자세(ref_rvec)에 가까운 것을 쓴다.
    """
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
        object_points(size), corners.reshape(4, 1, 2).astype(np.float64), K, D,
        flags=cv2.SOLVEPNP_IPPE_SQUARE)
    errs = np.asarray(errs).ravel() if errs is not None else np.zeros(n)
    order = list(np.argsort(errs))
    pick = order[0]
    ambiguous = n > 1 and errs[order[1]] < 1.3 * errs[order[0]] + 0.02
    if ambiguous and ref_rvec is not None:
        def rdist(rv):
            Ra, _ = cv2.Rodrigues(rv)
            Rb, _ = cv2.Rodrigues(np.asarray(ref_rvec, dtype=np.float64).reshape(3, 1))
            return np.linalg.norm(cv2.Rodrigues(Ra.T @ Rb)[0])
        pick = min(order[:2], key=lambda i: rdist(rvecs[i]))
    return rvecs[pick].reshape(3), tvecs[pick].reshape(3), float(errs[pick]), bool(ambiguous)


def robot_pose_2d(rvec, tvec, cfg):
    """마커 기준 바닥 평면에서 LIMO 회전 중심의 (x, y, yaw).

    바닥 좌표계 W: X = 마커 법선(벽에서 로봇 쪽), Y = 마커 x 축, Z = 마커 y 축(위).
    LIMO 앞 방향 = 카메라 광축(z)을 바닥에 투영한 방향 (카메라가 정면을 본다고 가정).
    """
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    t = np.asarray(tvec, dtype=np.float64).reshape(3)
    p = -R.T @ t                  # 카메라 위치 (마커 좌표)
    f = R.T @ np.array([0, 0, 1.0])  # 카메라 광축 (마커 좌표)
    cam = np.array([p[2], p[0]])
    yaw = math.atan2(f[0], f[2])
    off = np.array([cfg['camera_offset_x_m'], cfg['camera_offset_y_m']])
    c = cam - rot2(yaw) @ off
    return np.array([c[0], c[1], yaw])


def relative(cur, ref):
    """cur 자세를 ref 자세 기준으로 본 (앞뒤, 좌우, 회전)."""
    d = rot2(-ref[2]) @ (cur[:2] - ref[:2])
    return np.array([d[0], d[1], wrap(cur[2] - ref[2])])


def marker_in_robot(pose):
    """마커가 LIMO 기준 앞쪽 몇 m, 왼쪽 몇 m 에 있고, LIMO 가 벽 정면에서 몇 도 돌아 있는지."""
    m = rot2(-pose[2]) @ (-pose[:2])
    return np.array([m[0], m[1], wrap(pose[2] - math.pi)])


def marker_point(tvec, cfg):
    """마커 중심이 LIMO 회전 중심 기준 앞 몇 m, 왼쪽 몇 m 인지 (tvec 만 씀 = 마커 기울기 추정과 무관, 튼튼함).

    카메라가 수평으로 정면을 본다고 가정한다 (기울어 있어도 같은 카메라끼리 비교하면 거의 상쇄).
    """
    t = np.asarray(tvec, dtype=np.float64).reshape(3)
    return np.array([t[2] + cfg['camera_offset_x_m'], -t[0] + cfg['camera_offset_y_m']])


def side_px(c):
    c = np.asarray(c).reshape(4, 2)
    return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))


# ---------------------------------------------------------------- 마커 찾기

class Detector:
    def __init__(self, name, scale=1.0):
        self.scale = float(scale)
        aruco = cv2.aruco
        did = getattr(aruco, name)
        if hasattr(aruco, 'ArucoDetector'):  # OpenCV >= 4.7
            d = aruco.getPredefinedDictionary(did)
            p = aruco.DetectorParameters()
            p.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            det = aruco.ArucoDetector(d, p)
            self._fn = lambda g: det.detectMarkers(g)
        else:  # OpenCV 4.5.x (LIMO 호스트 4.5.4)
            d = aruco.Dictionary_get(did)
            p = aruco.DetectorParameters_create()
            p.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self._fn = lambda g: aruco.detectMarkers(g, d, parameters=p)

    def __call__(self, gray):
        if self.scale < 1.0:  # 작은 영상에서 찾기 (빠름) -> 원래 영상에서 꼭짓점 다듬기 (정밀)
            small = cv2.resize(gray, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
            corners, ids, _ = self._fn(small)
            if ids is not None:
                s = self.scale
                corners = [((c.reshape(4, 2) + 0.5) / s - 0.5).astype(np.float32) for c in corners]
                crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
                win = max(3, int(round(2.5 / s)))
                for c in corners:
                    cv2.cornerSubPix(gray, c.reshape(4, 1, 2), (win, win), (-1, -1), crit)
        else:
            corners, ids, _ = self._fn(gray)
        out = {}
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                out[int(i)] = np.asarray(c, dtype=np.float64).reshape(4, 2)
        return out


# ---------------------------------------------------------------- 카메라 입력 (바꿔 끼우기)

class VideoSource:
    """OpenCV 장치 (실물 LIMO /dev/video0). read() 는 새 프레임을 기다려 돌려준다."""
    def __init__(self, dev, width, height):
        self.cap = cv2.VideoCapture(int(dev))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
        if not self.cap.isOpened():
            raise RuntimeError('카메라 %s 를 열 수 없음 (다른 프로그램이 쓰는 중?)' % dev)
        self.intrinsics = None  # (K, D, 출처) - 장치에서는 모름

    def read(self):
        ok, f = self.cap.read()
        return f if ok else None

    def close(self):
        self.cap.release()


def decode_image_msg(msg):
    """sensor_msgs/Image -> BGR (cv_bridge 없이)."""
    enc = msg.encoding.lower()
    ch = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1, '8uc1': 1, '8uc3': 3}.get(enc)
    if ch is None:
        raise ValueError('지원하지 않는 영상 형식 %s' % msg.encoding)
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch) if ch > 1 else a.reshape(msg.height, msg.width)
    if enc in ('rgb8',):
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    if ch == 1:
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    return a.copy()


class RosSource:
    """ROS 2 영상 토픽 (Webots 시뮬 등). rclpy 는 이 입력을 쓸 때만 import 한다."""
    def __init__(self, topic, info_topic=None):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image
        self._own_init = not rclpy.ok()
        if self._own_init:
            rclpy.init()
        self.node = Node('aruco_align')
        self.cv = threading.Condition()
        self.frame = None
        self.seq = 0
        self.intrinsics = None
        # 토픽 종류: 실제로 떠 있는 타입을 먼저 보고, 없으면 이름(/compressed)으로 정한다
        kind = None
        t0 = time.time()
        while kind is None and time.time() - t0 < 3.0:
            for name, types in self.node.get_topic_names_and_types():
                if name == topic:
                    kind = 'compressed' if 'sensor_msgs/msg/CompressedImage' in types else 'raw'
            if kind is None:
                rclpy.spin_once(self.node, timeout_sec=0.2)
        if kind is None:
            kind = 'compressed' if topic.rstrip('/').endswith('compressed') else 'raw'
        qos = self._match_qos(topic, qos_profile_sensor_data)
        if kind == 'compressed':
            self.node.create_subscription(CompressedImage, topic, self._on_compressed, qos)
        else:
            self.node.create_subscription(Image, topic, self._on_raw, qos)
        if info_topic:
            self.node.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        self.kind = kind
        # 전역 실행기를 쓰지 않는다 (같은 프로세스의 align/serve 노드와 겹치지 않게)
        from rclpy.executors import SingleThreadedExecutor
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self._spin = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin.start()

    def _spin_loop(self):
        try:
            self.ex.spin()
        except Exception:  # noqa: BLE001 - 끝낼 때 생기는 예외는 무시
            pass

    def _match_qos(self, topic, default):
        """발행자가 reliable 이면 reliable 로 받는다 (큰 영상을 best effort 로 받으면 조각이 빠져 프레임을 자주 잃는다)."""
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        try:
            infos = self.node.get_publishers_info_by_topic(topic)
        except Exception:  # noqa: BLE001
            infos = []
        if infos and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos):
            return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        return default

    def _put(self, f):
        with self.cv:
            self.frame = f
            self.seq += 1
            self.cv.notify_all()

    def _on_raw(self, msg):
        try:
            self._put(decode_image_msg(msg))
        except ValueError as e:
            print('[경고] %s' % e, file=sys.stderr)

    def _on_compressed(self, msg):
        f = cv2.imdecode(np.frombuffer(bytes(msg.data), dtype=np.uint8), cv2.IMREAD_COLOR)
        if f is not None:
            self._put(f)

    def _on_info(self, msg):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] <= 0:
            return
        D = np.array(msg.d, dtype=np.float64) if len(msg.d) else None
        self.intrinsics = (K, D, 'camera_info', (int(msg.width), int(msg.height)))

    def read(self):
        with self.cv:
            last = self.seq
            self.cv.wait_for(lambda: self.seq != last, timeout=1.0)
            return self.frame if self.seq != last else None

    def close(self):
        try:
            self.ex.shutdown(timeout_sec=1.0)
            self._spin.join(timeout=1.0)
            self.node.destroy_node()
            if self._own_init:
                import rclpy
                rclpy.try_shutdown()
        except Exception:
            pass


def open_source(cfg):
    src = str(cfg['source'])
    if src.startswith('video:'):
        return VideoSource(src[len('video:'):], cfg['width'], cfg['height'])
    if src.startswith('ros:'):
        return RosSource(src[len('ros:'):], cfg.get('camera_info'))
    raise SystemExit('--source 는 video:<번호> 또는 ros:<토픽> 이어야 함: %r' % src)


# ---------------------------------------------------------------- 카메라 프로세스

class Engine:
    def __init__(self, cfg):
        self.cfg = cfg
        self.det = Detector(cfg['dictionary'], cfg['detect_scale'])
        self.lock = threading.Lock()
        self.frame = None
        self.frame_seq = 0
        self.jpg = None
        self.status = {'ok': False, 'msg': '카메라 준비 중'}
        self.history = deque(maxlen=400)   # (시각, {id: corners})
        self.station = None
        self.stations = {}
        self._st_mtime = None
        self.prev_rvec = {}
        self.size = None
        self.K = None
        self.D = None
        self.k_from = None
        self.src = None
        self.stop = False

    # 카메라 읽기 (최신 프레임만 유지)
    def grab_loop(self):
        try:
            self.src = open_source(self.cfg)
        except Exception as e:  # noqa: BLE001 - 어떤 이유든 화면/터미널에 그대로 알린다
            with self.lock:
                self.status = {'ok': False, 'fatal': True, 'msg': str(e)}
            return
        fails = 0
        self.cam_t = deque(maxlen=30)
        while not self.stop:
            f = self.src.read()
            if f is None:
                fails += 1
                if fails > 50:
                    with self.lock:
                        self.status = {'ok': False, 'msg': '카메라 프레임이 안 들어옴 (%s)' % self.cfg['source']}
                time.sleep(0.05)
                continue
            fails = 0
            self.cam_t.append(time.time())
            with self.lock:
                self.frame = f
                self.frame_seq += 1
        self.src.close()

    def update_intrinsics(self, w, h):
        """camera_info 가 있으면 그것을, 없으면 시야각 근사를 쓴다."""
        intr = getattr(self.src, 'intrinsics', None)
        if intr is not None:
            K, D, origin, (iw, ih) = intr
            K = K.copy()
            if (iw, ih) != (w, h) and iw > 0 and ih > 0:  # 영상과 크기가 다르면 비율로 맞춘다
                K[0] *= w / float(iw)
                K[1] *= h / float(ih)
            self.K, self.D, self.k_from = K, D, origin
        elif self.size != (w, h) or self.K is None:
            (self.K, self.k_from), self.D = camera_matrix(self.cfg, w, h), None
        self.size = (w, h)

    def reload_stations(self):
        try:
            m = os.path.getmtime(self.cfg['stations_path'])
        except OSError:
            self.stations, self._st_mtime = {}, None
            return
        if m != self._st_mtime:
            self.stations = (load_yaml(self.cfg['stations_path']) or {}).get('stations', {}) or {}
            self._st_mtime = m

    def taught_pose(self, st):
        """저장된 꼭짓점에서 기준 자세를 '지금 설정'(시야각·오프셋)으로 다시 계산한다."""
        corners = np.array(st['corners_px'], dtype=np.float64)
        w0, h0 = st['image_size']
        if self.size and (w0, h0) != self.size:  # 해상도가 바뀌었으면 비율로 맞춘다
            corners = corners * np.array([self.size[0] / w0, self.size[1] / h0])
        rv, tv, _, _ = solve_pose(corners, self.K, self.cfg['marker_size_m'], st.get('rvec'), self.D)
        return corners, robot_pose_2d(rv, tv, self.cfg), tv, rv

    def process_loop(self):
        period = 1.0 / float(self.cfg['process_hz'])
        last_seq = 0
        t_fps = deque(maxlen=30)
        while not self.stop:
            t0 = time.time()
            with self.lock:
                f, seq = self.frame, self.frame_seq
            if f is None or seq == last_seq:
                time.sleep(0.01)
                continue
            last_seq = seq
            h, w = f.shape[:2]
            self.update_intrinsics(w, h)
            self.reload_stations()
            gray = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            found = self.det(gray)
            now = time.time()
            t_fps.append(now)
            fps = (len(t_fps) - 1) / (t_fps[-1] - t_fps[0]) if len(t_fps) > 1 else 0.0

            # 자리를 고른 상태면 그 자리의 기준을 먼저 계산 (두 해 중 기준에 가까운 쪽을 고르려고)
            name = self.station
            st = self.stations.get(name) if name else None
            taught = self.taught_pose(st) if st else None
            ref_id = int(st['marker_id']) if st else None

            markers = {}
            for mid, c in found.items():
                ref = taught[3] if (taught is not None and mid == ref_id) else self.prev_rvec.get(mid)
                rv, tv, err, amb = solve_pose(c, self.K, self.cfg['marker_size_m'], ref, self.D)
                self.prev_rvec[mid] = rv
                pose = robot_pose_2d(rv, tv, self.cfg)
                mr = marker_in_robot(pose)
                mp = marker_point(tv, self.cfg)
                markers[mid] = {
                    'corners': c.tolist(), 'side_px': side_px(c), 'reproj_px': err, 'ambiguous': amb,
                    'rvec': rv.tolist(), 'tvec': tv.tolist(), 'pose': pose.tolist(),
                    'ahead_m': mp[0], 'left_m': mp[1],          # 튼튼함 (tvec)
                    'yaw_deg': math.degrees(mr[2]),             # 약함 (마커 기울기에서)
                }

            st_out = None
            if name:
                if st is None:
                    st_out = {'name': name, 'taught': False}
                else:
                    tcorners, tpose, ttv, _ = taught
                    mid = ref_id
                    st_out = {'name': name, 'taught': True, 'marker_id': mid,
                              'taught_corners': tcorners.tolist(), 'visible': mid in markers}
                    if mid in markers:
                        cur = np.array(markers[mid]['pose'])
                        e = relative(cur, tpose)
                        g = relative(tpose, cur)  # 기준 자리를 지금 LIMO 기준으로 = 가야 할 양
                        pix = float(np.mean(np.linalg.norm(np.array(markers[mid]['corners']) - tcorners, axis=1)))
                        dm = np.array([markers[mid]['ahead_m'], markers[mid]['left_m']]) - marker_point(ttv, self.cfg)
                        st_out.update({
                            # 튼튼한 값 (마커 중심 위치만 씀)
                            'pt_fwd_m': -dm[0],    # LIMO 가 기준보다 앞으로 나간 양
                            'pt_left_m': -dm[1],   # 마커가 오른쪽으로 보인 양 = 좌우 + 회전 x 거리
                            # 6자유도 자세에서 나눈 값 (좌우·회전은 서로 섞여 흔들림이 큼)
                            'fwd_m': e[0], 'left_m': e[1], 'turn_deg': math.degrees(e[2]),
                            'corner_px': pix,
                            'correction': {'fwd_m': g[0], 'left_m': g[1], 'turn_deg': -math.degrees(e[2])},
                        })

            ct = list(self.cam_t)
            cam_fps = (len(ct) - 1) / (ct[-1] - ct[0]) if len(ct) > 1 and ct[-1] > ct[0] else 0.0
            status = {'ok': True, 't': now, 'seq': seq, 'fps': fps, 'cam_fps': cam_fps, 'size': list(self.size),
                      'fx': float(self.K[0, 0]), 'intrinsics': self.k_from, 'source': str(self.cfg['source']),
                      'profile': self.cfg['_profile'], 'markers': {str(k): v for k, v in markers.items()},
                      'station': st_out, 'stations': sorted(self.stations.keys())}
            jpg = self.draw(f, markers, st_out, fps)
            with self.lock:
                self.history.append((now, found))
                self.status = status
                self.jpg = jpg
            dt = time.time() - t0
            if dt < period:
                time.sleep(period - dt)

    def draw(self, f, markers, st, fps):
        w, h = self.size
        sw = int(self.cfg['stream_width'])
        k = sw / float(w)
        img = cv2.resize(f, (sw, int(round(h * k))), interpolation=cv2.INTER_AREA)
        if st and st.get('taught'):  # 가르친 위치는 옅게
            ov = img.copy()
            pts = (np.array(st['taught_corners']) * k).astype(np.int32)
            cv2.fillPoly(ov, [pts], (255, 200, 0))
            img = cv2.addWeighted(ov, 0.25, img, 0.75, 0)
            cv2.polylines(img, [pts], True, (255, 200, 0), 1, cv2.LINE_AA)
        for mid, m in markers.items():
            pts = (np.array(m['corners']) * k).astype(np.int32)
            cv2.polylines(img, [pts], True, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.circle(img, tuple(pts[0]), 4, (0, 0, 255), -1)
            cv2.putText(img, 'ID%d %.0fpx' % (mid, m['side_px']), tuple(pts[0] + np.array([0, -8])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
        lines = []
        for mid, m in sorted(markers.items()):
            lines.append(('ID%d ahead %.3fm left %+.3fm yaw(weak) %+.1fdeg%s' % (
                mid, m['ahead_m'], m['left_m'], m['yaw_deg'], ' (amb)' if m['ambiguous'] else ''), (0, 255, 0)))
        if not markers:
            lines.append(('NO MARKER VISIBLE', (0, 0, 255)))
        if st:
            if not st.get('taught'):
                lines.append(('%s: not taught' % st['name'], (0, 165, 255)))
            elif not st.get('visible'):
                lines.append(('%s: marker ID%d NOT VISIBLE' % (st['name'], st['marker_id']), (0, 0, 255)))
            else:
                lines.append(('%s: fwd %+.1fcm  side(pt) %+.1fcm  (px %.1f)' % (
                    st['name'], st['pt_fwd_m'] * 100, st['pt_left_m'] * 100, st['corner_px']), (255, 220, 0)))
                lines.append(('  pnp: left %+.1fcm turn %+.1fdeg (weak)' % (st['left_m'] * 100, st['turn_deg']),
                              (200, 180, 120)))
        lines.append(('%.1f fps  %dx%d' % (fps, w, h), (200, 200, 200)))
        y = 26
        for text, col in lines:
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
            cv2.rectangle(img, (6, y - th - 6), (14 + tw, y + 6), (0, 0, 0), -1)
            cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2, cv2.LINE_AA)
            y += th + 14
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        return buf.tobytes() if ok else None

    def start(self):
        self._grab_th = threading.Thread(target=self.grab_loop, daemon=True)
        self._grab_th.start()
        threading.Thread(target=self.process_loop, daemon=True).start()

    def close(self):
        self.stop = True
        th = getattr(self, '_grab_th', None)
        if th is not None:
            th.join(timeout=2.0)

    def wait_ready(self, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.status.get('ok') or self.status.get('fatal'):
                    return self.status.get('ok', False)
            time.sleep(0.1)
        return False

    def get_status(self):
        with self.lock:
            return self.status

    def teach(self, name, marker_id, seconds=3.0):
        """seconds 동안 들어온 프레임들의 꼭짓점 평균으로 기준을 저장한다."""
        t0 = time.time()
        time.sleep(seconds)
        with self.lock:
            hist = [h for h in self.history if h[0] >= t0]
        total = len(hist)
        samples = [h[1][marker_id] for h in hist if marker_id in h[1]]
        if len(samples) < 5:
            return {'ok': False, 'msg': '마커 ID %d 가 %d/%d 프레임에서만 보임 (5장 이상 필요). 안 보임 또는 흔들림.'
                                        % (marker_id, len(samples), total)}
        arr = np.array(samples)                 # (N, 4, 2)
        mean = arr.mean(axis=0)
        std = float(np.sqrt(((arr - mean) ** 2).sum(axis=2)).mean())
        rv, tv, err, amb = solve_pose(mean, self.K, self.cfg['marker_size_m'], self.prev_rvec.get(marker_id), self.D)
        pose = robot_pose_2d(rv, tv, self.cfg)
        mr = marker_in_robot(pose)
        mp = marker_point(tv, self.cfg)
        entry = {
            'marker_id': int(marker_id),
            'taught_at': datetime.now().isoformat(timespec='seconds'),
            'image_size': list(self.size),
            'corners_px': [[round(float(x), 3), round(float(y), 3)] for x, y in mean],
            'corners_std_px': round(std, 3),
            'samples': len(samples), 'frames': total,
            'rvec': [float(x) for x in rv], 'tvec': [float(x) for x in tv],
            # 아래는 참고용 (measure 는 꼭짓점에서 지금 설정으로 다시 계산한다)
            'marker_ahead_m': round(float(mp[0]), 4), 'marker_left_m': round(float(mp[1]), 4),
            'yaw_deg': round(math.degrees(mr[2]), 2), 'side_px': round(side_px(mean), 1),
            'fx_used': round(float(self.K[0, 0]), 1), 'intrinsics': self.k_from,
            'K_used': self.K.tolist(), 'D_used': self.D.tolist() if self.D is not None else None,
            'marker_size_m': self.cfg['marker_size_m'], 'source': str(self.cfg['source']),
        }
        data = load_yaml(self.cfg['stations_path']) or {}
        data.setdefault('stations', {})
        data['stations'] = data['stations'] or {}
        data['stations'][name] = entry
        save_yaml(self.cfg['stations_path'], data)
        self.station = name
        msg = '저장함: %s (마커 ID %d, %d/%d 프레임, 꼭짓점 흔들림 %.2f px)' % (name, marker_id, len(samples), total, std)
        if std > 1.5:
            msg += ' -- 흔들림이 큼. LIMO 가 멈춰 있는지 확인하고 다시 가르치는 것을 권함'
        return {'ok': True, 'msg': msg, 'entry': entry, 'path': self.cfg['stations_path']}


# ---------------------------------------------------------------- HTTP

PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>ArUco align</title>
<body style="margin:0;background:#111;color:#ddd;font-family:sans-serif">
<div id="s" style="padding:8px;font-size:18px;white-space:pre-wrap">...</div>
<img src="/stream" style="width:100%;max-width:1280px;display:block">
<script>
async function tick(){
  try{
    const s = await (await fetch('/status')).json();
    let t = '';
    if(!s.ok){ t = s.msg || '준비 중'; }
    else{
      const ids = Object.keys(s.markers);
      t += ids.length ? '보이는 마커: ' + ids.map(i => 'ID'+i+' ('+s.markers[i].side_px.toFixed(0)+'px, 앞 '
            + s.markers[i].ahead_m.toFixed(3)+' m, 왼쪽 '+s.markers[i].left_m.toFixed(3)+' m)').join(', ')
          : '마커 안 보임';
      const st = s.station;
      if(st){
        t += '\\n자리 ' + st.name + ': ';
        if(!st.taught) t += '아직 안 가르침';
        else if(!st.visible) t += '마커 ID' + st.marker_id + ' 안 보임';
        else t += '앞뒤 ' + (st.pt_fwd_m*100).toFixed(1) + ' cm, 마커점 좌우 ' + (st.pt_left_m*100).toFixed(1)
               + ' cm (꼭짓점 차이 ' + st.corner_px.toFixed(1) + ' px)\n   참고(흔들림 큼): 좌우 '
               + (st.left_m*100).toFixed(1) + ' cm, 회전 ' + st.turn_deg.toFixed(1) + '°';
      }
      t += '\\n' + s.fps.toFixed(1) + ' fps, ' + s.size.join('x') + ', 가르친 자리: ' + (s.stations.join(', ') || '없음');
    }
    document.getElementById('s').textContent = t;
  }catch(e){ document.getElementById('s').textContent = '연결 끊김'; }
  setTimeout(tick, 300);
}
tick();
</script></body></html>"""


def make_handler(engine):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                body = PAGE.encode()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.end_headers()
                self.wfile.write(body)
            elif self.path == '/status':
                self._json(engine.get_status())
            elif self.path == '/snap':
                with engine.lock:
                    j = engine.jpg
                if j is None:
                    self.send_error(503)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.end_headers()
                self.wfile.write(j)
            elif self.path == '/stream':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
                self.end_headers()
                last = None
                try:
                    while True:
                        with engine.lock:
                            j = engine.jpg
                        if j is not None and j is not last:
                            self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(j))
                            self.wfile.write(j + b'\r\n')
                            last = j
                        time.sleep(0.03)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get('Content-Length') or 0)
            try:
                req = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                return self._json({'ok': False, 'msg': 'JSON 아님'}, 400)
            if self.path == '/select':
                engine.station = req.get('station') or None
                self._json({'ok': True, 'station': engine.station})
            elif self.path == '/teach':
                self._json(engine.teach(str(req['station']), int(req['marker_id']), float(req.get('seconds', 3.0))))
            else:
                self.send_error(404)
    return H


def serve_http(engine, cfg):
    try:
        srv = ThreadingHTTPServer((cfg['bind'], int(cfg['port'])), make_handler(engine))
    except OSError as e:
        print('[경고] 디버그 화면을 못 엶 (%s:%s): %s' % (cfg['bind'], cfg['port'], e), file=sys.stderr)
        return None
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


# ---------------------------------------------------------------- 실행 중인 서버 찾기

def server_url(cfg):
    return 'http://%s:%d' % (cfg['bind'], int(cfg['port']))


def running_server(cfg):
    """PID 파일의 프로세스가 살아 있고 /status 가 응답하면 그 주소를 돌려준다."""
    try:
        pid = int(open(PID_PATH).read().strip())
        os.kill(pid, 0)
    except (OSError, ValueError):
        return None
    try:
        with urllib.request.urlopen(server_url(cfg) + '/status', timeout=2) as r:
            json.loads(r.read())
        return server_url(cfg)
    except (urllib.error.URLError, OSError, ValueError):
        return None


def http_get(url, timeout=3):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


def http_post(url, obj, timeout=10):
    req = urllib.request.Request(url, data=json.dumps(obj).encode(), headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def write_pid():
    with open(PID_PATH, 'w') as f:
        f.write(str(os.getpid()))


def remove_pid():
    try:
        if int(open(PID_PATH).read().strip()) == os.getpid():
            os.remove(PID_PATH)
    except (OSError, ValueError):
        pass


def start_local(cfg, with_http=True):
    eng = Engine(cfg)
    eng.start()
    srv = None
    if with_http:
        srv = serve_http(eng, cfg)
        if srv:
            write_pid()
            print('디버그 화면: %s/' % server_url(cfg), flush=True)
    if not eng.wait_ready():
        print('[오류] %s' % eng.get_status().get('msg', '카메라 준비 실패'), file=sys.stderr)
        remove_pid()
        sys.exit(2)
    return eng, srv


# ---------------------------------------------------------------- 명령

def fmt_dir(v, key, unit_scale, unit):
    pos, neg = DIR_TEXT[key]
    return '%+6.1f%s(%s)' % (v * unit_scale, unit, pos if v >= 0 else neg)


def cmd_view(cfg, args):
    eng, srv = start_local(cfg, with_http=True)
    if srv is None:
        sys.exit(2)
    eng.station = args.station
    print('view 실행 중 (PID %d). 끄기: kill $(cat %s)' % (os.getpid(), PID_PATH), flush=True)
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    try:
        while True:
            time.sleep(1)
    finally:
        remove_pid()


def cmd_teach(cfg, args):
    url = running_server(cfg)
    if url:
        print('실행 중인 view(%s)에 가르치기 요청 (%.1f초)...' % (url, args.seconds))
        res = http_post(url + '/teach', {'station': args.station, 'marker_id': args.marker_id,
                                         'seconds': args.seconds}, timeout=args.seconds + 10)
    else:
        print('카메라를 직접 열어 가르침 (%.1f초)...' % args.seconds)
        eng, _ = start_local(cfg, with_http=False)
        time.sleep(0.5)
        res = eng.teach(args.station, args.marker_id, args.seconds)
        eng.close()
    print(res['msg'])
    if res.get('ok'):
        e = res['entry']
        print('  파일: %s  (내부 파라미터: %s)' % (res['path'], e.get('intrinsics')))
        print('  마커: 앞 %.3f m, 왼쪽 %+.3f m, LIMO 회전 %+.1f° (벽 정면 기준), 한 변 %.0f px'
              % (e['marker_ahead_m'], e['marker_left_m'], e['yaw_deg'], e['side_px']))
    sys.exit(0 if res.get('ok') else 1)


class StatusFeed:
    """측정값 얻기: 실행 중인 view 가 있으면 HTTP 로, 없으면 카메라를 직접 열어서 (디버그 화면도 냄)."""
    def __init__(self, cfg, station=None, quiet=False):
        self.url = running_server(cfg)
        self.eng = None
        if self.url:
            if not quiet:
                print('실행 중인 view(%s)의 값을 읽음' % self.url)
        else:
            self.eng, _ = start_local(cfg, with_http=True)
        self.select(station)

    def select(self, station):
        if self.url:
            http_post(self.url + '/select', {'station': station})
        else:
            self.eng.station = station

    def get(self):
        if self.url:
            return http_get(self.url + '/status')
        return self.eng.get_status()

    def close(self):
        if self.eng:
            self.eng.close()
            remove_pid()


def cmd_measure(cfg, args):
    feed = StatusFeed(cfg, args.station)
    eng = feed.eng
    get = feed.get
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt))
    s0 = get()
    print('설정 %s (profile %s) | 입력 %s | 내부 파라미터 %s | 출력은 최근 %d 프레임 이동평균, 요약은 원시값'
          % (cfg['_config_path'], s0.get('profile', cfg['_profile']), s0.get('source', cfg['source']),
             s0.get('intrinsics'), int(cfg['smooth_n'])))

    win = deque(maxlen=max(1, int(cfg['smooth_n'])))
    raw = []           # 요약용 원시값
    seen = total = 0
    last_seq = None
    t_end = time.time() + args.duration if args.duration else None
    t_print = 0
    try:
        while t_end is None or time.time() < t_end:
            s = get()
            if not s.get('ok') or s.get('seq') == last_seq:
                time.sleep(0.03)
                continue
            last_seq = s['seq']
            total += 1
            st = s.get('station')
            if args.station:
                if st and not st.get('taught'):
                    print('[오류] 자리 "%s" 를 아직 안 가르침. 가르친 자리: %s' % (args.station, s.get('stations')))
                    return
                vis = bool(st and st.get('visible'))
                if vis:
                    v = (st['pt_fwd_m'], st['pt_left_m'], st['left_m'], st['turn_deg'], st['corner_px'],
                         s['markers'][str(st['marker_id'])]['side_px'])
            else:
                ms = s.get('markers', {})
                vis = bool(ms)
                if vis:
                    mid = args.marker_id if args.marker_id is not None and str(args.marker_id) in ms else sorted(ms, key=int)[0]
                    if args.marker_id is not None and str(args.marker_id) not in ms:
                        vis = False
                    else:
                        m = ms[mid]
                        v = (m['ahead_m'], m['left_m'], 0.0, m['yaw_deg'], m['reproj_px'], m['side_px'])
            if vis:
                seen += 1
                win.append(v)
                raw.append(v)
            else:
                win.clear()
            now = time.time()
            if now - t_print < 0.2:
                continue
            t_print = now
            if not vis:
                print('%s  안 보임  (마커%s)' % (time.strftime('%H:%M:%S'),
                      ' ID%d' % st['marker_id'] if args.station else ''), flush=True)
                continue
            a = np.mean(np.array(win), axis=0)
            if args.station:
                print('%s  %s  앞뒤 %s  마커점좌우 %s  | 참고 좌우 %+5.1fcm 회전 %+5.1f°  | 꼭짓점차 %4.1fpx  마커 %3.0fpx  보임' % (
                    time.strftime('%H:%M:%S'), args.station,
                    fmt_dir(a[0], 'fwd', 100, 'cm'), fmt_dir(a[1], 'left', 100, 'cm'),
                    a[2] * 100, a[3], a[4], a[5]), flush=True)
            else:
                print('%s  ID%s  마커 중심: 앞 %.3f m  왼쪽 %+.3f m  | 참고 LIMO 회전 %+5.1f°(벽 정면 기준)  | 마커 %3.0fpx  보임' % (
                    time.strftime('%H:%M:%S'), mid, a[0], a[1], a[3], a[5]), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if eng:
            eng.close()
            remove_pid()
    if total:
        print('\n요약: %d 프레임 중 %d 프레임에서 보임 (%.0f%%)' % (total, seen, 100.0 * seen / total))
        if raw:
            r = np.array(raw)
            names = (['앞뒤(cm)', '마커점좌우(cm)', '참고 좌우(cm)', '참고 회전(°)', '꼭짓점차(px)', '마커(px)']
                     if args.station else
                     ['마커 앞(cm)', '마커 왼쪽(cm)', None, '참고 회전(°)', '재투영(px)', '마커(px)'])
            scale = [100, 100, 100, 1, 1, 1]
            for i, n in enumerate(names):
                if n is None:
                    continue
                print('  %-12s 평균 %8.2f  표준편차 %6.2f  최소 %8.2f  최대 %8.2f' % (
                    n, r[:, i].mean() * scale[i], r[:, i].std() * scale[i],
                    r[:, i].min() * scale[i], r[:, i].max() * scale[i]))


def cmd_compare(cfg, args):
    """같은 자리에서 두 번 가르친 값(A, B)이 얼마나 다른지 = 가르치기 재현성."""
    data = (load_yaml(cfg['stations_path']) or {}).get('stations', {}) or {}
    for n in (args.a, args.b):
        if n not in data:
            raise SystemExit('자리 "%s" 없음. 가르친 자리: %s (%s)' % (n, sorted(data), cfg['stations_path']))
    A, B = data[args.a], data[args.b]
    w, h = A['image_size']
    K = np.array(A['K_used']) if 'K_used' in A else camera_matrix(cfg, w, h)[0]
    D = np.array(A['D_used']) if A.get('D_used') else None
    poses, cs, pts = [], [], []
    for e in (A, B):
        c = np.array(e['corners_px'], dtype=np.float64)
        if list(e['image_size']) != [w, h]:
            c = c * np.array([w / float(e['image_size'][0]), h / float(e['image_size'][1])])
        rv, tv, _, _ = solve_pose(c, K, cfg['marker_size_m'], A.get('rvec'), D)
        poses.append(robot_pose_2d(rv, tv, cfg))
        cs.append(c)
        pts.append(marker_point(tv, cfg))
    d = relative(poses[1], poses[0])
    dm = -(pts[1] - pts[0])
    pix = float(np.mean(np.linalg.norm(cs[1] - cs[0], axis=1)))
    print('%s 기준으로 본 %s: 앞뒤 %+.2f cm, 마커점좌우 %+.2f cm, 꼭짓점 차이 %.2f px | 참고 좌우 %+.2f cm, 회전 %+.2f°'
          % (args.a, args.b, dm[0] * 100, dm[1] * 100, pix, d[1] * 100, math.degrees(d[2])))
    print('  (%s: %s, %d장 평균, 흔들림 %.2f px / %s: %s, %d장 평균, 흔들림 %.2f px)' % (
        args.a, A['taught_at'], A['samples'], A['corners_std_px'],
        args.b, B['taught_at'], B['samples'], B['corners_std_px']))


def main():
    ap = argparse.ArgumentParser(description='ArUco 로 식기함 앞 자리 오차 재기 (1단계, 바퀴 안 움직임)')
    ap.add_argument('--config', help='설정 파일 (기본: ~/.config/ts_aruco/config.yaml > 스크립트 옆 aruco_align.yaml)')
    ap.add_argument('--profile', help='설정 파일의 profiles 묶음 이름 (real | sim)')
    ap.add_argument('--source', help='video:0 (OpenCV 장치) 또는 ros:/토픽 (Image/CompressedImage)')
    ap.add_argument('--camera-info', dest='camera_info', help='ros 입력일 때 CameraInfo 토픽')
    ap.add_argument('--stations', dest='stations_path', help='가르친 자리 파일')
    ap.add_argument('--bind')
    ap.add_argument('--port', type=int)
    ap.add_argument('--hfov', dest='hfov_deg', type=float, help='수평 시야각(°), 근사 초점거리 계산용')
    ap.add_argument('--fx', type=float, help='초점거리(px), 주면 hfov 무시')
    ap.add_argument('--marker-size', dest='marker_size_m', type=float, help='마커 검은 네모 한 변(m)')
    ap.add_argument('--camera-offset-x', dest='camera_offset_x_m', type=float)
    ap.add_argument('--camera-offset-y', dest='camera_offset_y_m', type=float)
    sub = ap.add_subparsers(dest='cmd', required=True)
    v = sub.add_parser('view', help='디버그 화면만 (카메라를 잡고 HTTP 로 낸다)')
    v.add_argument('--station', help='화면에 이 자리의 오차도 표시')
    t = sub.add_parser('teach', help='지금 자리를 기준으로 저장')
    t.add_argument('station')
    t.add_argument('marker_id', type=int)
    t.add_argument('--seconds', type=float, default=3.0, help='평균 낼 시간(초). 프레임 수 = 시간 x min(카메라 fps, process_hz)')
    m = sub.add_parser('measure', help='기준과의 오차를 계속 출력')
    m.add_argument('station', nargs='?')
    m.add_argument('--marker-id', dest='marker_id', type=int, help='자리 없이 잴 때 볼 마커 ID')
    m.add_argument('--duration', type=float, help='이 시간(초) 뒤 요약하고 끝')
    c = sub.add_parser('compare', help='가르친 두 자리 값의 차이 (재현성 확인)')
    c.add_argument('a')
    c.add_argument('b')
    sub.add_parser('config', help='쓰는 설정 출력')
    al = sub.add_parser('align', help='2단계: 가르친 자리로 바퀴를 움직여 맞춘다 (rclpy, cmd_vel)')
    al.add_argument('station')
    al.add_argument('--dry-run', action='store_true', help='cmd_vel 을 보내지 않고 출력만')
    al.add_argument('--yes', action='store_true', help="실물에서 'yes' 확인을 묻지 않음")
    sv = sub.add_parser('serve', help='2단계: AlignToStation 액션 서버 (BT 용)')
    sv.add_argument('--dry-run', action='store_true', help='cmd_vel 을 보내지 않고 출력만')
    args = ap.parse_args()
    cfg = load_config(args)
    if args.cmd == 'config':
        for k, val in sorted(cfg.items()):
            print('%-20s %s' % (k, val))
        return
    if args.cmd in ('align', 'serve'):
        import align_station   # 2단계: rclpy 가 필요하다 (같은 폴더)
        return align_station.main_cli(cfg, args, sys.modules[__name__])
    {'view': cmd_view, 'teach': cmd_teach, 'measure': cmd_measure, 'compare': cmd_compare}[args.cmd](cfg, args)


if __name__ == '__main__':
    main()
