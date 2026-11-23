#!/usr/bin/env python3
"""LIMO 몸통 센서 사진 모으기 (읽기 전용). 몸통 컬러 + 컬러에 맞춘 깊이 + 그 순간의 /scan + 자세를 한 장씩 같이 저장한다.
YOLO 실물 학습 사진과 라이다 자동 라벨(autolabel.py)의 입력. 로봇에는 아무것도 보내지 않는다 (구독만).

  # 실물 (rosbridge, 이 PC 시스템 python3 로 됨. 추가 설치 없음)
  python3 capture_real.py                          # 1 초에 1 장, Ctrl+C 로 끝
  python3 capture_real.py --manual                 # Enter 칠 때마다 1 장 (q + Enter 로 끝)
  python3 capture_real.py --rate 2 --max 300 --note "식기함 주변, 형광등"
  # 시뮬 (rclpy, 같은 PC 의 ROS 도메인에서 직접 구독)
  ROS_DOMAIN_ID=78 python3 capture_real.py --backend rclpy --color /camera/color/image_raw --odom /odom --out ~/ts_furniture_data/simrec/l0

저장: <out>/<HHMMSS>/f_000001.jpg (컬러), f_000001_depth.png (16bit mm, 컬러에 맞춤), f_000001.json (시각·K·scan·자세), session.json.
기본 out = ~/ts_furniture_data/real/<YYYYMMDD>/.
안전: rosbridge 로 보내는 것은 subscribe / unsubscribe 두 가지뿐이다 (send() 에서 그 밖의 op 는 막음). ssh 안 씀.
"""
import argparse
import base64
import collections
import json
import os
import socket
import struct
import sys
import threading
import time
from datetime import datetime
from urllib.parse import urlparse

import cv2
import numpy as np

ALLOWED_OPS = ('subscribe', 'unsubscribe')   # 읽기 전용 보증. publish / call_service / advertise 는 절대 안 보냄


# ---------------------------------------------------------------- 아주 작은 웹소켓 클라이언트 (표준 라이브러리만)
class WS:
    def __init__(self, url, timeout=10.0):
        u = urlparse(url)
        self.sock = socket.create_connection((u.hostname, u.port or 80), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        req = (f'GET {u.path or "/"} HTTP/1.1\r\nHost: {u.hostname}:{u.port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
               f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n')
        self.sock.sendall(req.encode())
        buf = b''
        while b'\r\n\r\n' not in buf:
            c = self.sock.recv(4096)
            if not c:
                raise ConnectionError('웹소켓 연결이 끊김 (핸드셰이크)')
            buf += c
        head, self.rest = buf.split(b'\r\n\r\n', 1)
        if b' 101 ' not in head.split(b'\r\n')[0]:
            raise ConnectionError('웹소켓 거절: ' + head.split(b'\r\n')[0].decode(errors='replace'))
        self.lock = threading.Lock()

    def _read(self, n):
        out = self.rest[:n]
        self.rest = self.rest[n:]
        while len(out) < n:
            c = self.sock.recv(max(65536, n - len(out)))
            if not c:
                raise ConnectionError('웹소켓 연결이 끊김')
            out += c
        if len(out) > n:
            self.rest, out = out[n:] + self.rest, out[:n]
        return out

    def send_text(self, s):
        data = s.encode()
        mask = os.urandom(4)
        n = len(data)
        hdr = bytes([0x81])
        if n < 126:
            hdr += bytes([0x80 | n])
        elif n < 65536:
            hdr += bytes([0x80 | 126]) + struct.pack('>H', n)
        else:
            hdr += bytes([0x80 | 127]) + struct.pack('>Q', n)
        arr = np.frombuffer(data, np.uint8) ^ np.resize(np.frombuffer(mask, np.uint8), n)
        with self.lock:
            self.sock.sendall(hdr + mask + arr.tobytes())

    def _send_ctrl(self, op, payload=b''):
        mask = os.urandom(4)
        body = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        with self.lock:
            self.sock.sendall(bytes([0x80 | op, 0x80 | len(payload)]) + mask + body)

    def recv(self):
        """한 메시지 (조각 합침). ping 에는 pong 으로 답함."""
        parts = []
        while True:
            b0, b1 = self._read(2)
            op, n = b0 & 0x0F, b1 & 0x7F
            if n == 126:
                n = struct.unpack('>H', self._read(2))[0]
            elif n == 127:
                n = struct.unpack('>Q', self._read(8))[0]
            if b1 & 0x80:
                m = self._read(4)
                data = (np.frombuffer(self._read(n), np.uint8) ^ np.resize(np.frombuffer(m, np.uint8), n)).tobytes()
            else:
                data = self._read(n)
            if op == 0x9:
                self._send_ctrl(0xA, data[:125])
                continue
            if op == 0x8:
                raise ConnectionError('서버가 웹소켓을 닫음')
            if op == 0xA:
                continue
            parts.append(data)
            if b0 & 0x80:
                return b''.join(parts).decode(errors='replace')

    def close(self):
        try:
            self._send_ctrl(0x8)
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- 메시지 -> numpy (rosbridge JSON 과 rclpy 둘 다)
def stamp_of(h):
    st = h['stamp']
    return st.get('sec', st.get('secs', 0)) + st.get('nanosec', st.get('nsecs', 0)) * 1e-9


def _bytes(d):
    if isinstance(d, str):
        return base64.b64decode(d)
    return bytes(d) if not isinstance(d, (bytes, bytearray)) else bytes(d)


def decode_color(m):
    """CompressedImage 또는 Image -> (jpg/png 바이트, BGR)."""
    if 'format' in m:      # CompressedImage
        raw = _bytes(m['data'])
        bgr = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        return raw, bgr
    h, w, step = m['height'], m['width'], m['step']
    a = np.frombuffer(_bytes(m['data']), np.uint8).reshape(h, step)[:, :w * 3].reshape(h, w, 3)
    bgr = a[:, :, ::-1].copy() if m['encoding'] == 'rgb8' else a.copy()
    ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
    return jpg.tobytes(), bgr


def decode_depth(m):
    """Image 16UC1(mm) / 32FC1(m) -> uint16 mm."""
    h, w, step, enc = m['height'], m['width'], m['step'], m['encoding']
    raw = _bytes(m['data'])
    if enc in ('16UC1', 'mono16'):
        return np.frombuffer(raw, np.uint16).reshape(h, step // 2)[:, :w].copy()
    if enc == '32FC1':
        f = np.frombuffer(raw, np.float32).reshape(h, step // 4)[:, :w]
        return np.where(np.isfinite(f) & (f > 0), np.clip(f * 1000.0, 0, 65535), 0).astype(np.uint16)
    raise ValueError('깊이 형식 모름: ' + enc)


def scan_dict(m):
    r = [(-1.0 if v is None else float(v)) for v in m['ranges']]     # rosbridge 는 inf/nan 을 null 로 줌 -> -1 (못 잼)
    return dict(stamp=stamp_of(m['header']), frame=m['header']['frame_id'], angle_min=m['angle_min'],
                angle_increment=m['angle_increment'], range_min=m['range_min'], range_max=m['range_max'],
                ranges=[round(v, 4) if np.isfinite(v) else -1.0 for v in r])


def odom_dict(m):
    p, q = m['pose']['pose']['position'], m['pose']['pose']['orientation']
    import math
    yaw = math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']), 1 - 2 * (q['y'] ** 2 + q['z'] ** 2))
    return dict(stamp=stamp_of(m['header']), frame=m['header']['frame_id'], x=p['x'], y=p['y'], yaw=yaw)


# ---------------------------------------------------------------- 모으기
class Collector:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.color = collections.deque(maxlen=6)
        self.depth = collections.deque(maxlen=6)
        self.scan = collections.deque(maxlen=20)
        self.odom = collections.deque(maxlen=50)
        self.info = None
        self.dinfo = None
        self.n = 0
        self.last_save = 0.0
        self.counts = collections.Counter()
        day = datetime.now().strftime('%Y%m%d')
        base = os.path.expanduser(a.out or f'~/ts_furniture_data/real/{day}')
        self.dir = os.path.join(base, datetime.now().strftime('%H%M%S'))
        os.makedirs(self.dir, exist_ok=True)
        json.dump(dict(started=datetime.now().isoformat(timespec='seconds'), args=vars(a)),
                  open(os.path.join(self.dir, 'session.json'), 'w'), ensure_ascii=False, indent=1)

    def on(self, kind, m):
        self.counts[kind] += 1
        with self.lock:
            if kind == 'color':
                self.color.append((stamp_of(m['header']), m))
            elif kind == 'depth':
                self.depth.append((stamp_of(m['header']), m))
            elif kind == 'scan':
                self.scan.append(scan_dict(m))
            elif kind == 'odom':
                self.odom.append(odom_dict(m))
            elif kind == 'info':
                self.info = dict(frame=m['header']['frame_id'], w=m['width'], h=m['height'], k=list(m['k']), d=list(m['d']))
            elif kind == 'dinfo':
                self.dinfo = dict(frame=m['header']['frame_id'], w=m['width'], h=m['height'], k=list(m['k']))

    def pair(self):
        """받아 둔 컬러·깊이 중 시각 차이가 가장 작은 짝 (max_dt 안, 아직 안 쓴 컬러)."""
        with self.lock:
            if not self.color or not self.depth:
                return None
            best = None
            for tc_, mc_ in self.color:
                if tc_ <= self.last_save:
                    continue
                td_, md_ = min(self.depth, key=lambda x: abs(x[0] - tc_))
                if best is None or abs(td_ - tc_) < abs(best[2] - best[0]):
                    best = (tc_, mc_, td_, md_)
            if best is None or abs(best[2] - best[0]) > self.a.max_dt:
                return None
            tc, mc, td, md = best
            sc = min(self.scan, key=lambda s: abs(s['stamp'] - tc)) if self.scan else None
            od = min(self.odom, key=lambda o: abs(o['stamp'] - tc)) if self.odom else None
            return tc, mc, td, md, sc, od, self.info, self.dinfo

    def save(self, why='auto'):
        p = self.pair()
        if p is None:
            return False
        tc, mc, td, md, sc, od, info, dinfo = p
        if tc <= self.last_save:
            return False
        try:
            jpg, bgr = decode_color(mc)
            dep = decode_depth(md)
        except Exception as e:  # noqa: BLE001
            print(f'  [건너뜀] 사진 풀기 실패: {e}', file=sys.stderr)
            return False
        self.last_save = tc
        self.n += 1
        stem = os.path.join(self.dir, f'f_{self.n:06d}')
        ext = '.png' if jpg[:4] == b'\x89PNG' else '.jpg'
        open(stem + ext, 'wb').write(jpg)
        cv2.imwrite(stem + '_depth.png', dep)
        meta = dict(i=self.n, why=why, wall=time.time(), color_stamp=tc, depth_stamp=td,
                    color_frame=mc['header']['frame_id'], depth_frame=md['header']['frame_id'],
                    size=[int(bgr.shape[1]), int(bgr.shape[0])], depth_size=[int(dep.shape[1]), int(dep.shape[0])],
                    info=info, depth_info=dinfo, odom=od,
                    scan=sc, scan_dt=None if sc is None else round(sc['stamp'] - tc, 3), note=self.a.note)
        json.dump(meta, open(stem + '.json', 'w'))
        valid = float((dep > 0).mean())
        print(f'  #{self.n:4d} {why:6s} 컬러-깊이 {abs(tc - td) * 1000:4.0f} ms  scan {"-" if sc is None else f"{(sc["stamp"] - tc) * 1000:+.0f} ms"}'
              f'  깊이 유효 {valid * 100:3.0f} %  -> {stem}{ext}', flush=True)
        return True


TOPICS = lambda a: [  # noqa: E731
    ('color', a.color, 'sensor_msgs/msg/CompressedImage' if a.color.endswith('/compressed') else 'sensor_msgs/msg/Image', True),
    ('depth', a.depth, 'sensor_msgs/msg/Image', True),
    ('scan', a.scan, 'sensor_msgs/msg/LaserScan', True),
    ('odom', a.odom, 'nav_msgs/msg/Odometry', False),
    ('info', a.info, 'sensor_msgs/msg/CameraInfo', False),
    ('dinfo', a.depth_info, 'sensor_msgs/msg/CameraInfo', False),
]


def run_rosbridge(a, col):
    ws = WS(a.url)

    def send(msg):
        assert msg['op'] in ALLOWED_OPS, 'capture_real 은 구독만 한다'
        ws.send_text(json.dumps(msg))

    by_topic = {}
    thr = int(1000 / (a.rate * 6)) if a.rate > 0 and not a.manual else 60
    for kind, topic, typ, heavy in TOPICS(a):
        if not topic:
            continue
        by_topic[topic] = kind
        send(dict(op='subscribe', id=f'cap_{kind}', topic=topic, type=typ, queue_length=1,
                  throttle_rate=thr if heavy else (1000 if kind in ('info', 'dinfo') else 50)))
    print(f'rosbridge {a.url} 구독: ' + ', '.join(f'{k}={t}' for t, k in by_topic.items()), flush=True)

    def loop():
        while not col.stop:
            try:
                m = json.loads(ws.recv())
            except Exception as e:  # noqa: BLE001
                if not col.stop:
                    print(f'연결 끊김: {e}', file=sys.stderr)
                col.stop = True
                return
            if m.get('op') == 'publish' and m.get('topic') in by_topic:
                col.on(by_topic[m['topic']], m['msg'])
            elif m.get('op') == 'status':
                print(f"  [rosbridge] {m.get('level')}: {m.get('msg')}", file=sys.stderr)
    th = threading.Thread(target=loop, daemon=True)
    th.start()

    def close():
        for kind, topic, _, _ in TOPICS(a):
            if topic:
                try:
                    send(dict(op='unsubscribe', id=f'cap_{kind}', topic=topic))
                except Exception:  # noqa: BLE001
                    pass
        ws.close()
    return close


def run_rclpy(a, col):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
    from nav_msgs.msg import Odometry
    types = {'sensor_msgs/msg/CompressedImage': CompressedImage, 'sensor_msgs/msg/Image': Image, 'sensor_msgs/msg/LaserScan': LaserScan,
             'nav_msgs/msg/Odometry': Odometry, 'sensor_msgs/msg/CameraInfo': CameraInfo}
    rclpy.init()
    node = rclpy.create_node('ts_capture_readonly')

    def conv(kind, m):
        if kind in ('color', 'depth'):   # 큰 배열은 dict 변환을 피함
            d = {'header': {'stamp': {'sec': m.header.stamp.sec, 'nanosec': m.header.stamp.nanosec}, 'frame_id': m.header.frame_id},
                 'data': bytes(m.data)}
            if hasattr(m, 'format'):
                d['format'] = m.format
            else:
                d.update(height=m.height, width=m.width, step=m.step, encoding=m.encoding)
            return d
        d = message_to_ordereddict(m)
        if kind == 'scan':
            d['ranges'] = [None if not np.isfinite(v) else float(v) for v in m.ranges]
        return d

    for kind, topic, typ, _ in TOPICS(a):
        if topic:
            node.create_subscription(types[typ], topic, lambda m, k=kind: col.on(k, conv(k, m)), qos_profile_sensor_data)
    print('rclpy 구독: ' + ', '.join(t for _, t, _, _ in TOPICS(a) if t), flush=True)
    th = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    th.start()

    def close():
        node.destroy_node()
        rclpy.try_shutdown()
    return close


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--backend', choices=('rosbridge', 'rclpy'), default='rosbridge')
    ap.add_argument('--url', default='ws://100.74.196.60:9091')
    ap.add_argument('--color', default='/camera/color/image_raw/compressed')   # demo_runner.yaml body_image_topic
    ap.add_argument('--depth', default='/camera/depth/image_raw')              # demo_runner.yaml depth_topic (컬러에 맞춘 16UC1 mm)
    ap.add_argument('--info', default='/camera/color/camera_info')
    ap.add_argument('--depth-info', default='/camera/depth/camera_info')       # demo_runner.yaml depth_info_topic
    ap.add_argument('--scan', default='/scan')
    ap.add_argument('--odom', default='/odometry/filtered')                   # demo_runner.yaml pose_topic ('' 이면 안 받음)
    ap.add_argument('--rate', type=float, default=1.0, help='자동 저장 (장/초)')
    ap.add_argument('--manual', action='store_true', help='Enter 칠 때만 저장')
    ap.add_argument('--max', type=int, default=0, help='이만큼 저장하면 끝 (0 = 끝없음)')
    ap.add_argument('--max-dt', type=float, default=0.12, help='컬러·깊이 시각 차이 허용 (s)')
    ap.add_argument('--out', default=None)
    ap.add_argument('--note', default='', help='이 세션 메모 (장소·조명·배치)')
    a = ap.parse_args()
    col = Collector(a)
    col.stop = False
    close = run_rosbridge(a, col) if a.backend == 'rosbridge' else run_rclpy(a, col)
    print(f'저장 폴더: {col.dir}', flush=True)
    print('Enter = 한 장 저장, q + Enter = 끝' if a.manual else f'{a.rate} 장/초 자동 저장, Ctrl+C = 끝', flush=True)
    t0 = time.time()
    try:
        if a.manual:
            while not col.stop:
                s = sys.stdin.readline()
                if not s or s.strip().lower() == 'q':
                    break
                if not col.save('manual'):
                    print(f'  아직 짝 맞는 컬러·깊이 없음 (받은 수 {dict(col.counts)})', flush=True)
                if a.max and col.n >= a.max:
                    break
        else:
            nxt = time.time()
            while not col.stop:
                time.sleep(0.02)
                if time.time() < nxt:
                    continue
                if col.save('auto'):
                    nxt = time.time() + 1.0 / a.rate
                if a.max and col.n >= a.max:
                    break
                if col.n == 0 and time.time() - t0 > 15 and int(time.time() - t0) % 5 == 0:
                    print(f'  아직 저장 못 함. 받은 수 {dict(col.counts)}', flush=True)
                    time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        col.stop = True
        close()
    print(f'끝: {col.n} 장 -> {col.dir}  (받은 수 {dict(col.counts)})')


if __name__ == '__main__':
    main()
