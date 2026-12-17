"""손목 카메라가 본 식기를 추적해 id 를 붙이고 RViz·앱에 낸다 (11/19 메인·팀장 요청).

토픽 (도메인 53):
- /ts/arm/object_markers  visualization_msgs/MarkerArray. ns = 물체 id ('paper_cup#3'), id 0 = 도형, id 1 = TEXT 라벨 (이름 + conf).
- /ts/arm/objects         std_msgs/String JSON, 2 Hz:
    {"t", "frame", "photo", "objects": [{"id", "kind", "name", "conf", "xyz", "state": "seen|held|placed", "where": "holder|gripper|table", "age_s",
                                         "photo", "box_px": [x1, y1, x2, y2], "reach"}]}
    photo·box_px = 그 물체를 마지막으로 본 전체 보기 사진 이름과 그 사진 안의 상자 (640×480 원래 화면 px) → 앱이 사진 위에 상자를 그리고 목록과 짝짓는다.
- /ts/arm/scan_photo      sensor_msgs/CompressedImage (jpeg), latched (TRANSIENT_LOCAL, 마지막 1장). header.frame_id = 사진 이름 (= objects 의 photo).
    나중에 구독해도 마지막 전체 보기 사진이 온다 (/ts/arm/wrist_photo 는 저장할 때 한 번만 나간다).

프레임: odom (WV_MARKER_FRAME). 휴대폰 앱이 /tf 없이 바로 그리게 노드 안에서 바꿔 낸다.
  계산은 팔 좌표(omx_ik: LIMO 몸체 기준점, x 앞, y 왼쪽, z 위) = base_link 에서 한다 — 센서 컨테이너 arm_tf 가 base_link → world(팔 뿌리)를
  z 0.06 으로 잇고, omx_ik 의 MOUNT_Z 도 0.06 이다. 그래서 팔 TF(world 나무)가 없어도 되고, base_link ↔ odom 만 TF 에서 읽는다.
  그 TF 가 없으면 base_link 그대로 내고 '확인 필요' 경고를 남긴다 (10 s 에 한 번).

본 물체 (state seen, where holder):
  전체 보기 자세(overview_ref.json 의 q 에서 0.08 rad 안)에서 찍은 사진의 YOLO 상자만 쓴다. 상자 가운데(렌즈 왜곡 뺌) →
  overview_ref.json map_u (화면 → 손끝 x, y 복소수 1차식, 두 컵 쥐기 자세로 맞춤) 로 바닥 평면 x, y. 다른 자세의 사진은 이 식이 안 맞아 버린다.
  마커는 lifetime 3 s (WV_MARKER_TTL, 지금 보이는 것만), objects 목록에는 TRACK_KEEP_S (600 s) 동안 남는다 (앱에서 고를 수 있게).

id 붙이기 (같은 물체 = 같은 id):
  ① 같은 종류의 기존 물체가 odom 에서 3 cm (WV_TRACK_SAME) 안 → 같은 물체.
  ② 남은 것끼리 같은 종류에서 가장 가까운 쌍을 10 cm (WV_TRACK_REPARK) 안에서 → 같은 물체 (LIMO 가 다시 주차하면 odom 이 몇 cm 밀림).
  ③ 그래도 남은 검출 → 새 id (종류마다 1 부터).
  전체 보기에서 같은 종류를 찍었는데 안 보인 물체는 2 번 연속이면 목록에서 뺀다 (치워졌다고 봄). 화면 밖(보정 범위 밖) 물체는 빼지 않는다.

쥔 물체 (held, gripper): 쥠 판정(held) 순간에 노드가 집으려던 id (picking) 또는 손끝에 가장 가까운 본 물체를 held 로 바꾸고,
  놓을 때까지 지금 관절값의 FK 손끝을 따라간다. 놓은 물체 (placed): 그리퍼를 연 순간(released)의 손끝 자리 (odom). where = 그 요청이
  식탁 놓기(place)면 table, 아니면 holder. placed 는 계속 남는다 (최근 PLACED_N 개).

크기: config/environment.yaml (컵 높이 9.2 cm, 엎은 컵 지름 7 cm, 접시 지름 14 cm). 숟가락·젓가락은 실측 없음 → 추정 (확인 필요).
높이: 식기함 판 윗면 = cup_1 쥐기 기준 자세의 FK 손끝 z + 쥐는 높이(컵 윗면에서 1.8 cm 아래) − 컵 높이. 다른 물체도 같은 판 위로 본다.
멈춰 있을 때 따로 찍기 (WV_MARKER_SCAN): 'loaded'(기본) = 팔이 전체 보기 자세에 멈춰 있고 노드가 놀 때 2 s 마다 지금 올라와 있는 모델 하나로만.
  'all' = 네 모델을 돌아가며 (모델 바꿀 때마다 몇 초). 'off' = 집기 중 찍은 사진만. 팔을 움직이지는 않는다.
"""
import json
import math
import os
import threading
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

FRAME = os.environ.get('WV_MARKER_FRAME', 'odom')
BASE = 'base_link'
TTL = float(os.environ.get('WV_MARKER_TTL', 3.0))
PLACED_N = int(os.environ.get('WV_MARKER_PLACED_N', 6))
SCAN = os.environ.get('WV_MARKER_SCAN', 'loaded')
SAME = float(os.environ.get('WV_TRACK_SAME', 0.03))
PLATE_CUP = float(os.environ.get('WV_PLATE_CUP', 0.045))     # 이 안의 컵 검출은 접시로 본다
# 12/02: 엎은 컵의 평평한 윗면 (작은 원판) 을 접시 모델이 접시로 본다 (접시 신뢰도 0.59, 기준 0.5 → 같은 사진에서 컵 0.77 과 접시 2장이 나와 목록에서 컵이 빠졌다).
# 접시 상자의 이 비율 이상이 방금 (CUP_PX_WINDOW 초 안) 찍은 컵 상자 안에 들어 있으면 그 접시 상자는 버린다 (진짜 접시는 컵 상자 안에 들어갈 수 없다).
PLATE_IN_CUP = float(os.environ.get('WV_PLATE_IN_CUP', 0.8))
CUP_PX_WINDOW = float(os.environ.get('WV_CUP_PX_WINDOW', 20.0))


def inside_frac(a, b):
    """상자 a (x1, y1, x2, y2) 의 넓이 중 상자 b 안에 들어 있는 비율."""
    w = min(a[2], b[2]) - max(a[0], b[0]); h = min(a[3], b[3]) - max(a[1], b[1])
    area = (a[2] - a[0]) * (a[3] - a[1])
    return 0.0 if w <= 0 or h <= 0 or area <= 0 else (w * h) / area
REPARK = float(os.environ.get('WV_TRACK_REPARK', 0.10))
TRACK_KEEP_S = float(os.environ.get('WV_TRACK_KEEP_S', 600.0))   # 11/19 실물: 120 s 면 집기·놓기 한 번(약 90 s) 뒤 다른 물체가 목록에서 빠짐
CUP_H, CUP_D = 0.092, 0.07          # environment.yaml cups.E1_height (실측 11-02), 엎은 컵 아래(입구) 지름 7 cm (메인 요청 값)
GRIP_BELOW_TOP = 0.018              # 쥐는 높이: 컵 윗면에서 손끝까지 (cups.grip_h_top 0.082 = 윗면 1 cm 아래 + 손끝 여유, 추정)
KIND = {'cup': 'paper_cup', 'plate': 'plate', 'spoon': 'spoon', 'chopsticks': 'chopsticks'}   # 노드 물체 이름 → id 앞부분
OBJ_OF = {v: k for k, v in KIND.items()}
# 물체 → (모양, 크기 x y z, 색 rgba, 이름). 숟가락·젓가락 크기는 실측 없음 (확인 필요)
SHAPE = {
    'cup': (Marker.CYLINDER, (CUP_D, CUP_D, CUP_H), (1.0, 0.85, 0.7, 0.95), '종이컵'),
    'plate': (Marker.CYLINDER, (0.14, 0.14, 0.015), (0.97, 0.97, 0.97, 0.95), '접시'),
    'spoon': (Marker.CUBE, (0.16, 0.03, 0.01), (0.75, 0.75, 0.78, 0.95), '숟가락'),
    'chopsticks': (Marker.CUBE, (0.21, 0.015, 0.01), (0.55, 0.33, 0.15, 0.95), '젓가락'),
}


def zc_from_tool(obj, tool_z):
    """손끝 z → 물체 도형 가운데 z (컵은 윗면 1.8 cm 아래를 쥔다, 나머지는 손끝 바로 아래)."""
    return tool_z + GRIP_BELOW_TOP - CUP_H / 2 if obj == 'cup' else tool_z - SHAPE[obj][1][2] / 2


class ObjectMarkers:
    def __init__(self, node, teach_dir, models, conf_obj):
        self.n = node; self.teach_dir = teach_dir; self.models = list(models); self.conf_obj = dict(conf_obj)
        self.pub = node.create_publisher(MarkerArray, '/ts/arm/object_markers', 10)
        self.obj_pub = node.create_publisher(String, '/ts/arm/objects', 10)
        self.photo_pub = node.create_publisher(CompressedImage, '/ts/arm/scan_photo', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.photo = None             # 지금 검출에 쓰는 전체 보기 사진 이름 (set_photo)
        self.ov = None; self.surface_z = None
        # 11/24 scan side: 판이 오른쪽이면 전체 보기 자세의 joint1 만 돌려서 찍는다. 다른 관절이 같으므로 사진 전체가 joint1 축 둘레로
        # view_rot 만큼 돈 것과 같다 → 가르친 대응식(map_u) 결과를 그 축 둘레로 view_rot 만큼 돌리면 그 자세의 바닥 좌표가 된다
        self.view_rot = 0.0           # 지금 전체 보기 joint1 − 가르친 전체 보기 joint1 (rad)
        self.view_q = None            # 지금 쓰는 전체 보기 자세 (None 이면 가르친 자세 ov['q'])
        self.tracks = {}              # id → {'id','obj','conf','odom':(x,y,z,yaw),'frame','state','where','t','miss','base':(x,y)}
        self.counter = {}             # 종류 → 마지막 번호
        self.picking = None           # 노드가 지금 집으려는 id (get object_id)
        self.recent = {}              # 물체 → [(시각, base x, y, conf)] 마지막 전체 보기 검출 (접시를 컵으로 잡은 것 거르기)
        self.place_where = 'holder'   # 지금 요청이 놓는 곳
        self.lock = threading.Lock(); self.warn_t = 0.0
        # 12/11: 파이썬 TF 수신기 (/tf 42 Hz 를 모두 받아 버퍼에 넣음) 가 손목 노드 메인 스레드 CPU 39 % (py-spy, 주행 중 노드 44 %).
        # 쓰는 변환은 odom <-> base_link 하나라 /odometry/filtered 의 마지막 자세 하나로 계산한다. WV_TF_LISTENER=1 이면 예전 TF 수신기
        self.tf = None; self.odom_pose = None
        if FRAME == 'odom' and os.environ.get('WV_TF_LISTENER', '0') != '1':
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_sensor_data
            node.create_subscription(Odometry, os.environ.get('WV_ODOM_TOPIC', '/odometry/filtered'),
                                     lambda m: setattr(self, 'odom_pose', m.pose.pose), qos_profile_sensor_data)
        else:
            from tf2_ros import Buffer, TransformListener
            self.tf = Buffer(); self.tfl = TransformListener(self.tf, node)
        self._load()
        node.create_timer(0.2, self.tick)
        node.create_timer(0.5, self.pub_objects)
        if SCAN != 'off':
            threading.Thread(target=self.scan_loop, daemon=True).start()

    def _load(self):
        try:
            self.ov = json.load(open(os.path.join(self.teach_dir, 'overview_ref.json')))
        except (OSError, ValueError):
            self.ov = None
        try:
            import omx_ik
            gq = json.load(open(os.path.join(self.teach_dir, 'cup_1_taught.json')))['grasp_ref']['q']
            self.surface_z = float(omx_ik.fk(list(gq))[2]) + GRIP_BELOW_TOP - CUP_H
        except Exception:
            self.surface_z = -0.145 + 0.16       # 바닥(-몸체 높이) + 식기함 판 높이 약 16 cm (table_place holder_top)

    # ---- 좌표 바꾸기
    def _tf(self, target, source):
        if self.tf is None:                   # 12/11: odom <-> base_link 만 (위 __init__)
            p = self.odom_pose
            if p is None or {target, source} != {'odom', BASE}:
                if time.time() - self.warn_t > 10.0:
                    self.warn_t = time.time()
                    self.n.get_logger().warn('확인 필요: %s → %s 자세 없음 (odom 안 옴) → 식기 위치를 base_link 로 다룸' % (source, target))
                return None
            from geometry_msgs.msg import Transform
            t = Transform()
            t.translation.x, t.translation.y, t.translation.z = p.position.x, p.position.y, p.position.z
            t.rotation = p.orientation
            if target == 'odom':
                return t                          # base_link 점 → odom: 로봇 자세 그대로
            q = p.orientation                     # odom 점 → base_link: 거꾸로 (회전 켤레, 이동은 -R^T t)
            qi = type(q)(); qi.x, qi.y, qi.z, qi.w = -q.x, -q.y, -q.z, q.w
            z = Transform(); z.rotation = qi
            x, y, zz, _ = self._apply(z, -p.position.x, -p.position.y, -p.position.z, 0.0)
            z.translation.x, z.translation.y, z.translation.z = x, y, zz
            return z
        try:
            from rclpy.time import Time
            return self.tf.lookup_transform(target, source, Time()).transform
        except Exception as e:
            if time.time() - self.warn_t > 10.0:
                self.warn_t = time.time()
                self.n.get_logger().warn('확인 필요: TF %s → %s 없음 (%s) → 식기 위치를 base_link 로 다룸' % (source, target, type(e).__name__))
            return None

    @staticmethod
    def _apply(t, x, y, z, yaw):
        q = t.rotation; tr = t.translation
        # 쿼터니언 회전 (v' = v + 2 q×(q×v + w v))
        vx, vy, vz = x, y, z
        cx, cy, cz = q.y * vz - q.z * vy + q.w * vx, q.z * vx - q.x * vz + q.w * vy, q.x * vy - q.y * vx + q.w * vz
        x2 = vx + 2 * (q.y * cz - q.z * cy); y2 = vy + 2 * (q.z * cx - q.x * cz); z2 = vz + 2 * (q.x * cy - q.y * cx)
        yaw_t = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return float(x2 + tr.x), float(y2 + tr.y), float(z2 + tr.z), yaw + yaw_t

    def to_frame(self, x, y, z, yaw):
        """base_link 점·방향 → (FRAME, x, y, z, yaw). TF 가 없으면 base_link 그대로."""
        if FRAME == BASE:
            return BASE, x, y, z, yaw
        t = self._tf(FRAME, BASE)
        return (BASE, x, y, z, yaw) if t is None else (FRAME,) + self._apply(t, x, y, z, yaw)

    def to_base(self, frame, x, y, z):
        """저장한 점 (frame 기준) → 지금 base_link. 그 사이 LIMO 가 움직였으면 이것으로 지금 팔 기준 자리가 나온다."""
        if frame == BASE:
            return x, y, z
        t = self._tf(BASE, frame)
        return None if t is None else self._apply(t, x, y, z, 0.0)[:3]

    def set_view(self, q0=None):
        """전체 보기 joint1 을 q0 으로 (None = 가르친 자세 그대로). scan 이 찍기 전에 부른다."""
        if not self.ov:
            return
        ovq = [float(v) for v in self.ov['q']]
        if q0 is None:
            self.view_rot = 0.0; self.view_q = None
        else:
            self.view_rot = float(q0) - ovq[0]
            self.view_q = [float(q0)] + ovq[1:]

    def overview_q(self):
        return list(self.view_q) if self.view_q else ([float(v) for v in self.ov['q']] if self.ov else None)

    def at_overview(self, q):
        ovq = self.overview_q()
        if not ovq or q is None:
            return False
        return max(abs(float(a) - float(b)) for a, b in zip(q, ovq)) < 0.08

    def to_xy(self, u, v):
        """전체 보기 사진의 화면 점 → base_link 바닥 x, y (손끝 높이 기준) 와 map 회전 a."""
        m = (self.ov or {}).get('map_u')
        if not m:
            return None
        pu = self.n.und([[u, v]])[0]
        a = complex(*m['a'])
        w = a * complex(float(pu[0]), -float(pu[1])) + complex(*m['b'])
        if self.view_rot:
            import cmath
            import omx_ik
            c = complex(omx_ik.J1[0], omx_ik.J1_Y); r = cmath.exp(1j * self.view_rot)
            w = c + (w - c) * r; a = a * r
        return w.real, w.imag, a

    def box_world(self, b):
        """YOLO 상자 하나 → (x, y, yaw) base_link. 긴 축: OBB 각도가 있으면 그것, 없으면 상자의 긴 변 (화면 각 → 바닥 각 = map 회전 − 화면 각)."""
        r = self.to_xy((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)
        if r is None:
            return None
        x, y, a = r
        ang_s = b[5] if len(b) > 5 else (0.0 if (b[2] - b[0]) >= (b[3] - b[1]) else math.pi / 2)
        return x, y, math.atan2(a.imag, a.real) - ang_s

    def set_photo(self, name, img):
        """전체 보기 사진 한 장을 '지금 사진' 으로 정하고 /ts/arm/scan_photo 로 낸다 (이어지는 on_detect 의 상자가 이 사진 기준)."""
        import cv2
        self.photo = name
        ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if ok:
            m = CompressedImage(format='jpeg', data=buf.tobytes()); m.header.frame_id = name
            m.header.stamp = self.n.get_clock().now().to_msg()
            self.photo_pub.publish(m)

    # ---- 손목 노드가 YOLO 를 돌릴 때마다 부른다
    def on_detect(self, obj, boxes, q):
        if obj not in SHAPE or not self.at_overview(q):
            return
        good = [b for b in boxes if b[4] >= self.conf_obj.get(obj, 0.4)][:8]
        dets = []; now = time.time()
        rp = self.__dict__.setdefault('recent_px', {})
        if obj == 'cup':
            rp['cup'] = (now, [[float(v) for v in b[:4]] for b in good])
        elif obj == 'plate' and rp.get('cup') and now - rp['cup'][0] < CUP_PX_WINDOW:
            drop = [b for b in good if any(inside_frac(b, c) >= PLATE_IN_CUP for c in rp['cup'][1])]
            if drop:
                self.n.get_logger().info('접시 상자 %d 개를 버림: 컵 상자 안 (%s)' % (len(drop), [[round(float(v)) for v in b[:4]] + [round(float(b[4]), 2)] for b in drop]))
                good = [b for b in good if b not in drop]
        # 접시를 컵으로 잡는 일 (11/19 21:10 실물 scan: 컵 모델이 접시 두 장을 0.71·0.69 로 컵이라 함). 같은 자리(4.5 cm 안)를 접시 모델이
        # 접시로 보면 그 '컵' 은 버린다. 컵이 접시 위에 서 있으면 상자 가운데가 달라 대개 안 걸린다 (확인 필요)
        plates = [(x, y) for (t, x, y, c) in self.recent.get('plate', []) if now - t < 120]
        cups_on_plate = 0
        for b in good:
            w = self.box_world(b)
            if w is None:
                return
            if obj == 'cup' and any(math.dist(w[:2], pxy) < PLATE_CUP for pxy in plates):
                cups_on_plate += 1
                continue
            fr, ox, oy, oz, oyaw = self.to_frame(w[0], w[1], self.surface_z + SHAPE[obj][1][2] / 2, w[2])
            dets.append({'conf': b[4], 'odom': (ox, oy, oz, oyaw), 'frame': fr, 'base': (w[0], w[1]), 'box': [round(float(v), 1) for v in b[:4]]})
        self.recent[obj] = [(now, d['base'][0], d['base'][1], d['conf']) for d in dets]
        with self.lock:
            if obj == 'plate':                       # 먼저 컵으로 올라간 접시 자리 → 컵 목록에서 뺀다
                for t in [t for t in self.tracks.values() if t['obj'] == 'cup' and t.get('state') == 'seen' and t.get('base')]:
                    if any(math.dist(t['base'], d['base']) < PLATE_CUP for d in dets):
                        self.tracks.pop(t['id'], None)
            cand = [t for t in self.tracks.values() if t['obj'] == obj and t['state'] == 'seen']
            # 같은 틀끼리는 odom 거리, 틀이 다르면 (TF 를 받기 전에 base_link 로 저장된 것) 찍을 때의 base_link 거리
            pairs = sorted(((math.dist(d['odom'][:2], t['odom'][:2]) if d['frame'] == t['frame'] else math.dist(d['base'], t['base']), i, t['id'])
                            for i, d in enumerate(dets) for t in cand if 'odom' in t), key=lambda p: p[0])
            used_d, used_t, match = set(), set(), {}
            for lim in (SAME, REPARK):              # ① 3 cm 안 → ② 다시 주차 10 cm 안 (가까운 쌍부터)
                for dist, i, tid in pairs:
                    if dist <= lim and i not in used_d and tid not in used_t:
                        match[i] = tid; used_d.add(i); used_t.add(tid)
            for i, d in enumerate(dets):
                tid = match.get(i)
                if tid is None:                    # ③ 새 물체
                    k = KIND[obj]; self.counter[k] = self.counter.get(k, 0) + 1
                    tid = '%s#%d' % (k, self.counter[k])
                    self.tracks[tid] = {'id': tid, 'obj': obj}
                self.tracks[tid].update(conf=d['conf'], odom=d['odom'], frame=d['frame'], base=d['base'], state='seen', where='holder', t=now, miss=0,
                                        box=d['box'], photo=self.photo)
                if obj == 'cup' and hasattr(self.n, 'reach_info'):     # 찍은 순간 주차 자리 기준 (LIMO 가 움직이면 다시 scan)
                    try:
                        ri = self.n.reach_info(*d['base'])
                        self.tracks[tid]['reach'] = {k: ri.get(k) for k in ('ok', 'along_x_m', 'along_x_to_taught_m')}
                    except Exception:
                        pass
            for t in cand:                          # 이번 사진에 안 보인 같은 종류 → 2 번 연속이면 뺀다
                if t['id'] not in used_t:
                    t['miss'] = t.get('miss', 0) + 1
                    if t['miss'] >= 2:
                        self.tracks.pop(t['id'], None)
            ids = [match.get(i) or None for i in range(len(dets))]
        arr = MarkerArray(); stamp = self.n.get_clock().now().to_msg()
        with self.lock:
            for t in self.tracks.values():
                if t['obj'] == obj and t['state'] == 'seen' and t['t'] == now:
                    arr.markers += self._markers(t, '%s %.2f' % (SHAPE[obj][3], t['conf']), TTL, stamp)
        if arr.markers:
            self.pub.publish(arr)
        return ids

    # ---- 손목 노드 emit() 에서 부른다: held(쥠 판정) / released(놓음)
    def on_phase(self, phase, obj, held=None):
        obj = obj if obj in SHAPE else 'cup'
        with self.lock:
            if phase == 'held' and held:
                tid = self.picking if self.picking in self.tracks else None
                p = self._tool()
                if tid is None and p is not None:   # 집으려던 id 를 모르면 손끝에 가장 가까운 본 물체 (12 cm 안)
                    best = None
                    for t in self.tracks.values():
                        if t['obj'] == obj and t['state'] == 'seen':
                            b = self.to_base(t['frame'], *t['odom'][:3])
                            if b is not None:
                                d = math.dist(b[:2], p[:2])
                                if d < 0.12 and (best is None or d < best[0]):
                                    best = (d, t['id'])
                    tid = best and best[1]
                if tid is None:                     # 본 적 없는 물체를 쥠 → 새 id
                    k = KIND[obj]; self.counter[k] = self.counter.get(k, 0) + 1
                    tid = '%s#%d' % (k, self.counter[k]); self.tracks[tid] = {'id': tid, 'obj': obj, 'conf': None}
                for t in self.tracks.values():      # 앞서 쥔 것이 남아 있으면 (놓음을 못 받음) 정리
                    if t.get('state') == 'held' and t['id'] != tid:
                        t['state'] = 'placed'; t['where'] = 'unknown'
                self.tracks[tid].update(state='held', where='gripper', t=time.time())
            elif phase == 'released':
                p = self._tool()
                for t in list(self.tracks.values()):
                    if t.get('state') == 'held':
                        if p is not None:           # 놓은 순간 FRAME(odom) 으로 저장 → LIMO 가 떠나도 그 자리에 남는다
                            fr, x, y, z, yaw = self.to_frame(p[0], p[1], zc_from_tool(t['obj'], p[2]), 0.0)
                            t.update(odom=(x, y, z, yaw), frame=fr)
                        t.update(state='placed', where=self.place_where, t=time.time())
                placed = sorted((t for t in self.tracks.values() if t.get('state') == 'placed'), key=lambda t: t['t'])
                for t in placed[:-PLACED_N]:
                    self.tracks.pop(t['id'], None)

    def find(self, tid):
        with self.lock:
            t = self.tracks.get(tid)
            return dict(t) if t else None

    def _tool(self):
        a = self.n.arm or {}
        if not a.get('q') or time.time() - self.n.arm_t > 2.0:
            return None
        import arm_geom
        return arm_geom.frames(list(a['q']))['tool']

    def _markers(self, t, text, ttl, stamp, pose=None):
        """물체 하나 → [도형, 라벨]. ns = 물체 id (objects 목록의 id 와 같음)."""
        obj = t['obj']; typ, (sx, sy, sz), rgba, _ = SHAPE[obj]
        frame, x, y, z, yaw = pose or ((t['frame'],) + tuple(t['odom']))
        m = Marker(); m.header.frame_id = frame; m.header.stamp = stamp
        m.ns = t['id']; m.id = 0; m.type = typ; m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.lifetime.sec = int(ttl); m.lifetime.nanosec = int((ttl % 1) * 1e9)
        lb = Marker(); lb.header = m.header; lb.ns = m.ns; lb.id = 1; lb.type = Marker.TEXT_VIEW_FACING; lb.action = Marker.ADD
        lb.pose.position.x, lb.pose.position.y, lb.pose.position.z = float(x), float(y), float(z + sz / 2 + 0.03)
        lb.pose.orientation.w = 1.0; lb.scale.z = 0.025; lb.color.r = lb.color.g = lb.color.b = lb.color.a = 1.0
        lb.text = '%s %s' % (t['id'], text); lb.lifetime = m.lifetime
        return [m, lb]

    def tick(self):
        """쥔 물체(손끝 따라감)와 놓은 물체(제자리)를 5 Hz 로 다시 낸다. 본 물체는 찍을 때만 (lifetime 3 s)."""
        arr = MarkerArray(); stamp = self.n.get_clock().now().to_msg()
        with self.lock:
            ts = [dict(t) for t in self.tracks.values() if t.get('state') in ('held', 'placed')]
        p = None
        for t in ts:
            if t['state'] == 'held':
                p = p or self._tool()
                if p is None:
                    continue
                fr, x, y, z, yaw = self.to_frame(p[0], p[1], zc_from_tool(t['obj'], p[2]), 0.0)
                with self.lock:                     # 목록에도 지금 손끝 자리
                    if t['id'] in self.tracks:
                        self.tracks[t['id']].update(odom=(x, y, z, yaw), frame=fr)
                arr.markers += self._markers(t, '(쥠)', 0.5, stamp, pose=(fr, x, y, z, yaw))
            elif 'odom' in t:
                arr.markers += self._markers(t, '(놓음)', 0.0, stamp)
        if arr.markers:
            self.pub.publish(arr)

    def pub_objects(self):
        now = time.time(); out = []
        with self.lock:
            for tid, t in list(self.tracks.items()):
                if t.get('state') == 'seen' and now - t['t'] > TRACK_KEEP_S:
                    self.tracks.pop(tid); continue
                if 'odom' not in t:
                    continue
                o = {'id': tid, 'kind': KIND[t['obj']], 'name': SHAPE[t['obj']][3], 'conf': t.get('conf'),
                     'xyz': [round(v, 3) for v in t['odom'][:3]], 'yaw': round(t['odom'][3], 3), 'frame': t['frame'],
                     'state': t['state'], 'where': t.get('where'), 'age_s': round(now - t['t'], 1)}
                if t.get('reach') is not None:
                    o['reach'] = t['reach']
                if t.get('state') == 'seen' and t.get('box'):
                    o['photo'], o['box_px'] = t.get('photo'), t['box']
                out.append(o)
        self.obj_pub.publish(String(data=json.dumps({'t': round(now, 3), 'frame': FRAME, 'photo': self.photo, 'objects': out}, ensure_ascii=False)))

    def scan_loop(self):
        """팔이 전체 보기 자세에 멈춰 있고 노드가 놀 때만 찍는다. 팔은 움직이지 않는다."""
        k = 0
        while True:
            time.sleep(2.0)
            n = self.n
            try:
                a = n.arm or {}
                if n.busy or n.model is None or a.get('busy') or getattr(n, 'phase', 'arm') == 'drive' or not self.at_overview(a.get('q')):
                    continue
                with n.qlock:
                    if n.busy:
                        continue
                    n.busy = True
                try:
                    obj = n.model_name
                    if SCAN == 'all':
                        obj = self.models[k % len(self.models)]; k += 1
                    with n.lock:
                        img = None if n.frame is None else n.frame.copy()
                    if img is not None and obj in SHAPE:
                        n.feature(obj, img, 'yolo')        # feature() 가 on_detect 를 부른다
                finally:
                    with n.qlock:
                        nxt, n.queued = n.queued, None
                        if nxt is None:
                            n.busy = False
                    if nxt is not None:
                        threading.Thread(target=n._serve, args=(nxt,), daemon=True).start()
            except Exception as e:
                n.get_logger().warn('식기 찍기 실패: %r' % e)
