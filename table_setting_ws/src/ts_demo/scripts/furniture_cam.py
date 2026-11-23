#!/usr/bin/env python3
"""몸통 카메라(RGB + 깊이)로 식기함·식탁·헷갈리는 물건을 알아보는 노드. 마커 없음. 라이다 옆 '추가 단서' 로 쓰라고 만든 것.

두 단서를 합친다:
 1. 깊이 기하 (furniture_depth.py): 바닥 위 0.115~0.185 m 띠의 점으로 판을 찾고 변 길이·끝이 진짜 끝인지·다리·위 물건을 잰다.
 2. 학습한 겉모습 (YOLO, 클래스 holder / table / distractor): Webots 자동 촬영 사진으로 학습 (perception/furniture_cam/).
깊이가 잰 변 길이(60x40 / 65x61)가 가장 믿을 만하고, YOLO 는 깊이가 애매할 때(긴 변 60 ≈ 61, 한 변만 보임) 표를 보탠다.

출력: /ts/furniture/camera_detections (std_msgs/String, JSON 한 줄). 형식은 perception/furniture_cam/README.md "출력 형식".
디버그 영상: /ts/furniture/camera_debug (sensor_msgs/Image, 사람이 rqt 로 볼 때만 구독하면 그림).

실행 (시뮬, 데모와 다른 도메인 예):
  ROS_DOMAIN_ID=78 python3 furniture_cam.py --ros-args -p use_sim_time:=true
매개변수: color_topic, depth_topic, info_topic, compressed(bool), base_frame, target_frames, model, conf, rate, floor_z, debug_image,
  scan_topic(/scan, '' = 라이다 안 씀), lidar_x(0.103), gate(true = 크기 증거가 맞을 때만 holder/table, furniture_fusion.py).
모델이 없거나 ultralytics·onnx 를 못 읽으면 깊이 기하만으로 돈다 (yolo: "off").
"""
import json
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import furniture_depth as fd  # noqa: E402
import furniture_fusion as ff  # noqa: E402

NAMES = ['holder', 'table', 'distractor']
LONGEST = max(max(v) for v in fd.SPEC.values())
GEOM_FLOOR = 0.03   # 깊이가 양 끝까지 잰 변이 있을 때 깊이 확률의 바닥값 (낮을수록 YOLO 가 못 뒤집음)
DEFAULT_MODEL = os.path.expanduser('~/ts_furniture_data/models/furniture_v1_y8.pt')  # .pt 를 못 읽으면 같은 이름 .onnx (OpenCV 4.7 이상)


# ---------------------------------------------------------------- YOLO (ultralytics .pt 또는 OpenCV DNN .onnx)
class Yolo:
    def __init__(self, path, conf=0.3, imgsz=640):
        self.conf, self.imgsz, self.backend, self.net = conf, imgsz, 'off', None
        if not path or not os.path.exists(path):
            return
        if path.endswith('.pt'):
            try:
                sys.path.insert(0, os.path.expanduser('~/label_review_1119/pylib'))
                from ultralytics import YOLO
                self.net = YOLO(path)
                self.backend = 'ultralytics'
            except Exception as e:  # noqa: BLE001
                print(f'[furniture_cam] ultralytics 못 읽음 ({e}) -> .onnx 로 시도', file=sys.stderr)
                path = path[:-3] + '.onnx'
        if self.backend == 'off' and path.endswith('.onnx') and os.path.exists(path):
            try:
                self.net = cv2.dnn.readNetFromONNX(path)
                self.backend = 'onnx'
            except Exception as e:  # noqa: BLE001
                print(f'[furniture_cam] onnx 못 읽음 ({e}) -> YOLO 끔', file=sys.stderr)

    def __call__(self, bgr):
        if self.backend == 'ultralytics':
            r = self.net.predict(bgr, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
            b = r.boxes
            return [dict(cls=NAMES[int(c)], score=float(s), bbox=[float(v) for v in xyxy])
                    for c, s, xyxy in zip(b.cls.cpu().numpy(), b.conf.cpu().numpy(), b.xyxy.cpu().numpy())]
        if self.backend == 'onnx':
            h, w = bgr.shape[:2]
            s = self.imgsz / max(h, w)
            nh, nw = int(round(h * s)), int(round(w * s))
            top, left = (self.imgsz - nh) // 2, (self.imgsz - nw) // 2
            canvas = np.full((self.imgsz, self.imgsz, 3), 114, np.uint8)
            canvas[top:top + nh, left:left + nw] = cv2.resize(bgr, (nw, nh))
            blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, swapRB=True)
            self.net.setInput(blob)
            out = self.net.forward()[0].T          # (8400, 4 + nc)
            sc = out[:, 4:]
            cls = sc.argmax(1)
            conf = sc[np.arange(len(sc)), cls]
            keep = conf >= self.conf
            out, cls, conf = out[keep], cls[keep], conf[keep]
            boxes = []
            for cx, cy, bw, bh in out[:, :4]:
                boxes.append([(cx - bw / 2 - left) / s, (cy - bh / 2 - top) / s, bw / s, bh / s])
            res = []
            for c in range(len(NAMES)):
                idx = np.nonzero(cls == c)[0]
                if len(idx) == 0:
                    continue
                k = cv2.dnn.NMSBoxes([boxes[i] for i in idx], [float(conf[i]) for i in idx], self.conf, 0.5)
                for j in np.array(k).reshape(-1):
                    i = idx[j]
                    x, y, bw, bh = boxes[i]
                    res.append(dict(cls=NAMES[c], score=float(conf[i]), bbox=[x, y, x + bw, y + bh]))
            return res
        return []


# ---------------------------------------------------------------- 합치기 (ROS 없음, 시험에서 직접 부름)
def _overlap_u(a, b):
    i = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    return i / max(1.0, min(a[2] - a[0], b[2] - b[0]))


def _v_near(a, b, pad=25):
    return not (a[3] + pad < b[1] or b[3] + pad < a[1])


def _bbox_floor_point(bbox, geom_res, K, T):
    """YOLO 상자 아래 가운데 = 다리가 바닥에 닿는 곳 -> 바닥 평면과 만나는 점 (base x, y). 깊이 없이 대략 위치."""
    fx, fy, cx, cy = K
    u, v = (bbox[0] + bbox[2]) / 2, bbox[3]
    ray_c = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    ray_b = T[:3, :3] @ ray_c
    o = T[:3, 3]
    n = np.array(geom_res['floor']['n'])
    d = geom_res['floor']['d']
    den = n @ ray_b
    if abs(den) < 1e-6:
        return None
    t = -(n @ o + d) / den
    if t <= 0 or t > 6:
        return None
    p = o + t * ray_b
    return [round(float(p[0]), 3), round(float(p[1]), 3)]


def fuse(geom_res, yolo_dets, K=fd.DEFAULT_K, T=fd.DEFAULT_T_BASE_CAM, decide=0.7, lidar=None, gate=True):
    """깊이 기하 결과 + YOLO 상자 (+ 라이다 geom_detect.detect 결과) -> 하나의 검출 목록 (base_link 좌표).
    gate=True 면 furniture_fusion.gate 로 '크기 증거가 클래스와 맞을 때만' holder/table 을 인정한다 (False = 11/22 예전 방식, 비교용)."""
    out, used = [], set()
    geoms = geom_res['objects']
    for y in sorted(yolo_dets, key=lambda d: -d['score']):
        best, bo = None, 0.25
        for gi, g in enumerate(geoms):
            if gi in used or not _v_near(y['bbox'], g['pix']):
                continue
            o = _overlap_u(y['bbox'], g['pix'])
            if o > bo:
                best, bo = gi, o
        g = None
        if best is not None:
            used.add(best)
            g = geoms[best]
        out.append(_merge(g, y, geom_res, K, T, decide))
    for gi, g in enumerate(geoms):
        if gi in used:
            continue
        # 같은 가구의 다른 조각 (YOLO 상자 안에 대부분 들어감) 은 따로 내지 않는다
        if any(_overlap_u(g['pix'], y['bbox']) >= 0.5 and _v_near(y['bbox'], g['pix'], pad=5) for y in yolo_dets):
            continue
        # YOLO 짝이 없는 깊이 후보는 가구 확률이 있을 때만 (배경 선반 밑 같은 잡음이 많음)
        if max(g['probs'].get('holder', 0), g['probs'].get('table', 0)) < 0.3 or g['n_pts'] < 40:
            continue
        out.append(_merge(g, None, geom_res, K, T, decide))
    if gate:
        lfeats = ff.lidar_features(lidar) if lidar is not None else []
        n, dd = geom_res['floor']['n'], geom_res['floor']['d']
        floor_z = -dd / n[2] if abs(n[2]) > 0.5 else fd.DEFAULT_FLOOR_Z
        for d in out:
            apply_gate(d, lfeats, K, T, floor_z, decide, lidar is not None)
    for k, d in enumerate(out):
        d['id'] = k
    return out


def _plain(o):
    """numpy 값·튜플을 JSON 으로 바꿀 수 있게."""
    if isinstance(o, dict):
        return {k: _plain(v) for k, v in o.items()}
    if isinstance(o, (list, tuple, np.ndarray)):
        return [_plain(v) for v in o]
    if isinstance(o, (np.bool_, bool)):
        return bool(o)
    if isinstance(o, (np.floating, float)):
        return round(float(o), 4)
    if isinstance(o, np.integer):
        return int(o)
    return o


def apply_gate(d, lfeats, K, T, floor_z, decide, have_lidar):
    """한 검출에 센서 셋 판정을 붙인다. 새 필드: class, yolo_conf, depth_size, lidar, agree, fused_conf, reason, decided_by."""
    y = d['yolo']
    yconf = y['score'] if y else 0.0
    box = y['bbox'] if y else d['geom']['pix']
    hit = ff.feats_in_box(lfeats, box, T, K, floor_z)
    d['cls_prev'] = d['cls']
    d['yolo_conf'] = round(yconf, 3)
    d['depth_size'] = None if not d['geom'] else dict(sides=d['geom']['sides'], top_h=d['geom']['top_h'])
    d['lidar'] = None if not have_lidar else [dict(kind=f['kind'], how=f['how'], sides=_plain(f['sides'])) for f in hit]
    cand = y['cls'] if y and y['cls'] in ff.SPEC else (d['cls'] if d['cls'] in ff.SPEC else None)
    if cand is None:
        d.update({'class': d['cls'], 'agree': None, 'fused_conf': d['score'], 'reason': [], 'decided_by': ['yolo'] if y else ['depth']})
        return
    r = ff.gate(d, cand, hit, yconf if (y and y['cls'] == cand) else 0.0, decide)
    if not r['agree'] and 'contra' in (r['depth_ev'], r['lidar_ev']):
        # YOLO 클래스와 크기가 어긋남 -> 크기가 다른 가구 클래스를 확실히(strong) 지지하면 그쪽 (YOLO 표 없이)
        other = 'table' if cand == 'holder' else 'holder'
        r2 = ff.gate(d, other, hit, 0.0, decide)
        if r2['agree'] and r2['cls'] == other:
            r2['reason'] = [f'yolo {cand} 와 크기가 어긋남 -> 크기로 {other}'] + r2['reason']
            r = r2
    d.update({'class': r['cls'], 'agree': r['agree'], 'fused_conf': r['fused_conf'], 'reason': r['reason'], 'decided_by': r['decided_by'],
              'evidence': dict(depth=r['depth_ev'], lidar=r['lidar_ev'])})
    d['cls'], d['score'] = r['cls'], r['fused_conf']


def _merge(g, y, geom_res, K, T, decide):
    eps = 0.03
    pg = g['probs'] if g else {'holder': 1 / 3, 'table': 1 / 3, 'other': 1 / 3}
    if y:
        s = min(0.97, y['score'])
        key = 'other' if y['cls'] == 'distractor' else y['cls']
        py = {k: (s if k == key else (1 - s) / 2) for k in ('holder', 'table', 'other')}
    else:
        py = {'holder': 1 / 3, 'table': 1 / 3, 'other': 1 / 3}
    # 깊이가 양 끝까지 잰 변이 있으면 그 판단은 YOLO 가 뒤집지 못하게 바닥값을 아주 낮게 (겉모습보다 크기를 믿음)
    geps = GEOM_FLOOR if g and any(s['length'] is not None and all(e == 'bounded' for e in s['ends']) for s in g['sides']) else eps
    # 양 끝까지 잰 변이 가장 긴 등록 변(0.65)보다 8 cm 넘게 길면 식기함·식탁일 수 없다 (실물 깊이 잡음은 변을 대개 짧게 만든다)
    if g and any(s['length'] is not None and s['length'] > LONGEST + 0.08 and all(e == 'bounded' for e in s['ends']) for s in g['sides']):
        pg = {'holder': 0.0, 'table': 0.0, 'other': 1.0}
        geps = 0.001
    raw = {k: max(geps, pg.get(k, 0)) * max(eps, py[k]) for k in ('holder', 'table', 'other')}
    tot = sum(raw.values())
    probs = {k: round(v / tot, 3) for k, v in raw.items()}
    best = max(probs, key=probs.get)
    cls = (best if best != 'other' else 'distractor') if probs[best] >= decide else 'unknown'
    det = dict(cls=cls, score=probs[best], probs=probs,
               yolo=dict(cls=y['cls'], score=round(y['score'], 3), bbox=[round(v, 1) for v in y['bbox']]) if y else None,
               source='both' if (g and y) else ('depth' if g else 'yolo'))
    if g:
        sides = [dict(length=s['length'], ends=s['ends'], bounded=bool(s['length'] is not None and all(e == 'bounded' for e in s['ends'])))
                 for s in g['sides']]
        # 가운데는 합친 클래스의 치수로 다시 계산 (깊이만으로는 애매해도 YOLO 로 클래스가 정해지면 깊이 방향을 채울 수 있음)
        center, cq = fd.center_for(g['rect']['c'], g['rect']['axes'], cls if cls in fd.SPEC else max(g['probs'], key=g['probs'].get))
        det.update(center=center, center_known=cq == 'both', center_quality=cq, yaw=g['yaw'],
                   size=dict(a=sides[0]['length'], b=sides[1]['length'], a_bounded=sides[0]['bounded'], b_bounded=sides[1]['bounded']),
                   faces=g['faces'],
                   geom=dict(probs=g['probs'], sides=sides, top_h=g['top_h'], legs=g['legs'], solid_low=g['solid_low'],
                             items_above=g['items_above'], items_h=g['items_h'], n_pts=g['n_pts'], range=g['range'], pix=g['pix']))
    else:
        det.update(center=_bbox_floor_point(y['bbox'], geom_res, K, T), center_known=False, center_quality='bbox_floor', yaw=None,
                   size=dict(a=None, b=None, a_bounded=False, b_bounded=False), faces=[], geom=None)
    return det


def draw(bgr, dets):
    vis = bgr.copy()
    col = {'holder': (0, 0, 255), 'table': (0, 200, 0), 'distractor': (255, 0, 0), 'unknown': (0, 200, 255)}
    for d in dets:
        box = d['yolo']['bbox'] if d['yolo'] else d['geom']['pix']
        c = col[d['cls']]
        cv2.rectangle(vis, (int(box[0]), int(box[1])), (int(box[2]), int(box[3])), c, 2)
        sz = d['size']
        txt = f"{d['cls']} {d['score']:.2f} [{d['source']}]"
        if sz['a'] is not None or sz['b'] is not None:
            txt += ' ' + ' x '.join('?' if v is None else f"{v:.2f}{'' if bd else '+'}"
                                    for v, bd in ((sz['a'], sz['a_bounded']), (sz['b'], sz['b_bounded'])))
        cv2.putText(vis, txt, (int(box[0]), max(12, int(box[1]) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
    return vis


# ---------------------------------------------------------------- ROS 노드
def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
    import geom_detect as gd
    from std_msgs.msg import String
    import tf2_ros

    def quat_to_R(q):
        x, y, z, w = q.x, q.y, q.z, q.w
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    def tf_to_T(t):
        T = np.eye(4)
        T[:3, :3] = quat_to_R(t.transform.rotation)
        tr = t.transform.translation
        T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    class FurnitureCam(Node):
        def __init__(self):
            super().__init__('furniture_cam')
            P = self.declare_parameter
            self.color_topic = P('color_topic', '/camera/color/image_raw').value
            self.depth_topic = P('depth_topic', '/camera/depth/image_raw').value
            self.info_topic = P('info_topic', '/camera/color/camera_info').value
            self.compressed = P('compressed', False).value
            self.base_frame = P('base_frame', 'base_link').value
            self.target_frames = list(P('target_frames', ['map', 'odom']).value)
            model = os.path.expanduser(P('model', DEFAULT_MODEL).value)
            self.rate = float(P('rate', 3.0).value)
            self.floor_z = float(P('floor_z', fd.DEFAULT_FLOOR_Z).value)
            self.debug_image = P('debug_image', True).value
            self.max_dt = float(P('max_sync_dt', 0.1).value)
            self.yolo = Yolo(model, conf=float(P('conf', 0.3).value))
            # 라이다 (몸통 /scan): 다리 간격·곧은 옆면 길이로 크기 증거 (furniture_fusion). '' 이면 안 씀
            self.scan_topic = P('scan_topic', '/scan').value
            self.lidar_x = float(P('lidar_x', 0.103).value)
            self.gate = bool(P('gate', True).value)
            self.spec = {k: dict(v) for k, v in gd.DEFAULT_SPEC.items()}
            self.spec['holder'].update(legs=[0.497, 0.312], legs_tol=0.07)      # demo_runner.yaml geom 대략값 (러너 설정은 안 읽음)
            self.spec['table'].update(legs=[0.547, 0.522], legs_tol=0.07)
            self.scan = None
            self.K = fd.DEFAULT_K
            self.color = self.depth = None
            self.tfbuf = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.tfbuf, self)
            if self.compressed:
                self.create_subscription(CompressedImage, self.color_topic + '/compressed', self.on_color_c, qos_profile_sensor_data)
            else:
                self.create_subscription(Image, self.color_topic, self.on_color, qos_profile_sensor_data)
            self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
            if self.scan_topic:
                self.create_subscription(LaserScan, self.scan_topic, lambda m: setattr(self, 'scan', (self.stamp(m), m)), qos_profile_sensor_data)
            self.pub = self.create_publisher(String, '/ts/furniture/camera_detections', 10)
            self.pub_dbg = self.create_publisher(Image, '/ts/furniture/camera_debug', 2)
            self.create_timer(1.0 / self.rate, self.tick)
            self.warned = set()
            self.get_logger().info(f'furniture_cam: yolo={self.yolo.backend} model={model} color={self.color_topic} depth={self.depth_topic}')

        def warn_once(self, key, msg):
            if key not in self.warned:
                self.warned.add(key)
                self.get_logger().warn(msg)

        @staticmethod
        def stamp(msg):
            return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        def on_info(self, m):
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

        def on_color(self, m):
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            bgr = a[:, :, ::-1].copy() if m.encoding == 'rgb8' else a.copy()
            self.color = (self.stamp(m), bgr, m.header)

        def on_color_c(self, m):
            bgr = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
            if bgr is not None:
                self.color = (self.stamp(m), bgr, m.header)

        def on_depth(self, m):
            if m.encoding in ('16UC1', 'mono16'):
                d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].copy()
            elif m.encoding == '32FC1':
                d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].copy()
            else:
                self.warn_once('enc', f'깊이 형식 {m.encoding} 모름')
                return
            self.depth = (self.stamp(m), d, m.header)

        def lookup(self, target, source, stamp_msg, allow_latest=True):
            """사진 시각의 TF. 사진이 TF 보다 조금 앞서면(시뮬에서 10 ms) 가장 최근 TF 가 0.06 s 안일 때만 그것을 쓴다.
            움직이는 프레임(odom/map)은 사진 시각이 아니면 회전 중 수십 cm 틀어지므로 allow_latest=False 로 부르고,
            못 구하면 None (그 장은 target 좌표를 안 냄). 콜백 안에서 기다리면 시뮬 시계가 멈추므로 기다리지 않는다."""
            t_img = stamp_msg.sec + stamp_msg.nanosec * 1e-9
            try:
                return tf_to_T(self.tfbuf.lookup_transform(target, source, Time.from_msg(stamp_msg)))
            except Exception as e:  # noqa: BLE001
                err = e
            try:
                t = self.tfbuf.lookup_transform(target, source, Time())
            except Exception:  # noqa: BLE001
                t = None
            if t is not None:
                age = abs(t.header.stamp.sec + t.header.stamp.nanosec * 1e-9 - t_img)
                if allow_latest or age <= 0.06 or (t.header.stamp.sec == 0 and t.header.stamp.nanosec == 0):
                    return tf_to_T(t)
            if not allow_latest:
                self.warn_once('tf_' + target, f'TF {target} <- {source} 사진 시각에 없음: {err}')
            return None

        def tick(self):
            if self.color is None or self.depth is None:
                return
            tc, bgr, hc = self.color
            td, dep, hd = self.depth
            if abs(tc - td) > self.max_dt:
                self.warn_once('sync', f'컬러·깊이 시각 차이 {abs(tc - td):.2f} s > {self.max_dt}')
                if abs(tc - td) > 1.0:
                    return
            if dep.shape[:2] != bgr.shape[:2]:
                self.warn_once('shape', f'깊이 {dep.shape} 와 컬러 {bgr.shape} 크기가 다름 (컬러에 맞춘 깊이가 필요)')
                return
            t0 = time.time()
            T = self.lookup(self.base_frame, hd.frame_id, hd.stamp)
            if T is None:
                self.warn_once('tf', f'TF {self.base_frame} <- {hd.frame_id} 없음 -> 시뮬 기본 카메라 위치 사용')
                T = fd.DEFAULT_T_BASE_CAM
            geom = fd.analyze(dep, K=self.K, rgb=bgr, T_base_cam=T, floor_z=self.floor_z)
            ydets = self.yolo(bgr)
            lid = None
            if self.scan is not None and abs(self.scan[0] - td) < 0.3:
                m = self.scan[1]
                try:
                    lid = gd.detect(m.angle_min, m.angle_increment, np.array(m.ranges, float), self.lidar_x, self.spec)
                except Exception as e:  # noqa: BLE001
                    self.warn_once('lidar', f'라이다 판별 실패: {e}')
            elif self.scan_topic:
                self.warn_once('scan', f'{self.scan_topic} 없음 또는 시각 차이 큼 -> 라이다 증거 없이')
            dets = fuse(geom, ydets, self.K, T, lidar=lid, gate=self.gate)
            target, Tt = None, None
            for f in self.target_frames:
                Tt = self.lookup(f, self.base_frame, hd.stamp, allow_latest=False)
                if Tt is not None:
                    target = f
                    break
            for d in dets:
                if Tt is not None and d['center'] is not None:
                    d['center_target'] = (Tt[:2, :2] @ np.array(d['center']) + Tt[:2, 3]).round(3).tolist()
                    if d['yaw'] is not None:
                        d['yaw_target'] = round(math.atan2(math.sin(d['yaw'] + math.atan2(Tt[1, 0], Tt[0, 0])),
                                                           math.cos(d['yaw'] + math.atan2(Tt[1, 0], Tt[0, 0]))), 3)
                    d['faces_target'] = [dict(f, p0=(Tt[:2, :2] @ np.array(f['p0']) + Tt[:2, 3]).round(3).tolist(),
                                              p1=(Tt[:2, :2] @ np.array(f['p1']) + Tt[:2, 3]).round(3).tolist()) for f in d['faces']]
            msg = dict(stamp=round(td, 3), frame=self.base_frame, target_frame=target, yolo=self.yolo.backend, lidar=lid is not None,
                       floor=geom['floor'], proc_ms=round((time.time() - t0) * 1000, 1), detections=dets)
            self.pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))
            if self.debug_image and self.pub_dbg.get_subscription_count() > 0:
                vis = draw(bgr, dets)
                im = Image()
                im.header = hc
                im.height, im.width = vis.shape[:2]
                im.encoding, im.step = 'bgr8', vis.shape[1] * 3
                im.data = vis.tobytes()
                self.pub_dbg.publish(im)

    rclpy.init()
    node = FurnitureCam()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
