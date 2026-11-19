"""손목 카메라가 본 식기를 RViz 도형으로 낸다: /ts/arm/object_markers (visualization_msgs/MarkerArray, 11/19 메인·팀장 요청).

- 프레임: odom (WV_MARKER_FRAME). 휴대폰 앱이 /tf 없이 바로 그리게 노드 안에서 바꿔 낸다 (11/19 메인 요청).
  계산은 팔 좌표(omx_ik: LIMO 몸체 기준점, x 앞, y 왼쪽, z 위) = base_link 에서 한다 — 센서 컨테이너 arm_tf 가 base_link → world(팔 뿌리)를
  z 0.06 으로 잇고, omx_ik 의 MOUNT_Z 도 0.06 이다. 그래서 팔 TF(world 나무)가 없어도 되고, base_link → odom 만 TF 에서 읽는다.
  그 TF 가 없으면 base_link 그대로 내고 '확인 필요' 경고를 남긴다 (10 s 에 한 번).
- 본 물체: 전체 보기 자세(overview_ref.json 의 q 에서 0.08 rad 안)에서 찍은 사진의 YOLO 상자만 쓴다. 상자 가운데(렌즈 왜곡 뺌) →
  overview_ref.json map_u (화면 → 손끝 x, y 복소수 1차식, 두 컵 쥐기 자세로 맞춤) 로 바닥 평면 x, y. 다른 자세의 사진은 이 식이 안 맞아 버린다.
  lifetime 3 s (WV_MARKER_TTL) — 다시 보이면 갱신, 안 보이면 RViz 가 지운다.
- 쥔 물체: 쥠 판정(held) 순간부터 놓을 때까지, 지금 관절값의 FK 손끝에 붙여 base_link 로 계속 낸다 (그리퍼 링크 TF 를 안 기다림).
- 놓은 물체: 그리퍼를 연 순간(released)의 FK 손끝 자리에 남긴다 (lifetime 0 = 계속, 최근 WV_MARKER_PLACED_N 개).
- 크기: config/environment.yaml (컵 높이 9.2 cm, 엎은 컵 지름 7 cm, 접시 지름 14 cm). 숟가락·젓가락은 실측 없음 → 추정 (확인 필요).
- 높이: 식기함 판 윗면 = cup_1 쥐기 기준 자세의 FK 손끝 z + 쥐는 높이(컵 윗면에서 1.8 cm 아래) − 컵 높이. 다른 물체도 같은 판 위로 본다.
- 멈춰 있을 때 따로 찍기 (WV_MARKER_SCAN): 'loaded'(기본) = 팔이 전체 보기 자세에 멈춰 있고 노드가 놀 때 2 s 마다 지금 올라와 있는 모델 하나로만 찍는다
  (모델을 바꾸면 Orin Nano 메모리 때문에 몇 초씩 걸려 실제 요청을 늦춘다). 'all' = 네 모델을 돌아가며. 'off' = 집기 중 찍은 사진만.
  팔을 움직이지는 않는다 (접혀 있으면 아무것도 안 낸다).
"""
import math
import os
import threading
import time

import numpy as np
from visualization_msgs.msg import Marker, MarkerArray

FRAME = os.environ.get('WV_MARKER_FRAME', 'odom')
BASE = 'base_link'
TTL = float(os.environ.get('WV_MARKER_TTL', 3.0))
PLACED_N = int(os.environ.get('WV_MARKER_PLACED_N', 6))
SCAN = os.environ.get('WV_MARKER_SCAN', 'loaded')
CUP_H, CUP_D = 0.092, 0.07          # environment.yaml cups.E1_height (실측 11-02), 엎은 컵 아래(입구) 지름 7 cm (메인 요청 값)
GRIP_BELOW_TOP = 0.018              # 쥐는 높이: 컵 윗면에서 손끝까지 (cups.grip_h_top 0.082 = 윗면 1 cm 아래 + 손끝 여유, 추정)
# 물체 → (모양, 크기 x y z, 색 rgba, 이름). 숟가락·젓가락 크기는 실측 없음 (확인 필요)
SHAPE = {
    'cup': (Marker.CYLINDER, (CUP_D, CUP_D, CUP_H), (1.0, 0.85, 0.7, 0.95), '종이컵'),
    'plate': (Marker.CYLINDER, (0.14, 0.14, 0.015), (0.97, 0.97, 0.97, 0.95), '접시'),
    'spoon': (Marker.CUBE, (0.16, 0.03, 0.01), (0.75, 0.75, 0.78, 0.95), '숟가락'),
    'chopsticks': (Marker.CUBE, (0.21, 0.015, 0.01), (0.55, 0.33, 0.15, 0.95), '젓가락'),
}


class ObjectMarkers:
    def __init__(self, node, teach_dir, models, conf_obj):
        self.n = node; self.teach_dir = teach_dir; self.models = list(models); self.conf_obj = dict(conf_obj)
        self.pub = node.create_publisher(MarkerArray, '/ts/arm/object_markers', 10)
        self.ov = None; self.surface_z = None
        self.held = None              # 쥔 물체 이름
        self.placed = []              # [(물체, x, y, z)]
        self.ids = {}                 # 물체 → 이번에 낸 상자 수 (남는 id 지우기)
        self.lock = threading.Lock(); self.warn_t = 0.0
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer(); self.tfl = TransformListener(self.tf, node)
        self._load()
        node.create_timer(0.2, self.tick)
        if SCAN != 'off':
            threading.Thread(target=self.scan_loop, daemon=True).start()

    def _load(self):
        import json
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

    def to_frame(self, x, y, z, yaw):
        """base_link 점·방향 → FRAME. TF 가 없으면 base_link 그대로 (확인 필요 경고)."""
        if FRAME == BASE:
            return BASE, x, y, z, yaw
        try:
            from rclpy.time import Time
            t = self.tf.lookup_transform(FRAME, BASE, Time()).transform
        except Exception as e:
            if time.time() - self.warn_t > 10.0:
                self.warn_t = time.time()
                self.n.get_logger().warn('확인 필요: TF %s → %s 없음 (%s) → 식기 마커를 base_link 로 냄' % (BASE, FRAME, type(e).__name__))
            return BASE, x, y, z, yaw
        q = t.rotation; tr = t.translation
        # 쿼터니언 회전 적용 (LIMO 는 평면이지만 일반식으로)
        qv = np.array([q.x, q.y, q.z]); v = np.array([x, y, z], float)
        v2 = v + 2.0 * np.cross(qv, np.cross(qv, v) + q.w * v)
        yaw_t = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return FRAME, float(v2[0] + tr.x), float(v2[1] + tr.y), float(v2[2] + tr.z), yaw + yaw_t

    def at_overview(self, q):
        if not self.ov or q is None:
            return False
        return max(abs(float(a) - float(b)) for a, b in zip(q, self.ov['q'])) < 0.08

    def to_xy(self, u, v):
        m = (self.ov or {}).get('map_u')
        if not m:
            return None
        pu = self.n.und([[u, v]])[0]
        w = complex(*m['a']) * complex(float(pu[0]), -float(pu[1])) + complex(*m['b'])
        return w.real, w.imag, complex(*m['a'])

    # ---- 손목 노드가 YOLO 를 돌릴 때마다 부른다
    def on_detect(self, obj, boxes, q):
        if obj not in SHAPE or not self.at_overview(q):
            return
        good = [b for b in boxes if b[4] >= self.conf_obj.get(obj, 0.4)]
        arr = MarkerArray(); now = self.n.get_clock().now().to_msg()
        for i, b in enumerate(good[:6]):
            u, v = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
            r = self.to_xy(u, v)
            if r is None:
                return
            x, y, a = r
            # 긴 축 방향: 방향 상자(OBB) 각도가 있으면 그것, 없으면 상자의 긴 변. 화면 각 → 바닥 각 = map 의 회전 + (-화면 각)
            if len(b) > 5:
                ang_s = b[5]
            else:
                ang_s = 0.0 if (b[2] - b[0]) >= (b[3] - b[1]) else math.pi / 2
            yaw = math.atan2(a.imag, a.real) - ang_s
            arr.markers += self._obj_markers(obj, 'seen', i, x, y, None, yaw, '%s %.2f' % (SHAPE[obj][3], b[4]), TTL, now)
        n_old = self.ids.get(obj, 0); self.ids[obj] = len(good[:6])
        for i in range(len(good[:6]), n_old):              # 이번에 안 보인 옛 id 는 바로 지운다
            for ns in ('seen_%s' % obj, 'seen_%s_label' % obj):
                d = Marker(); d.header.frame_id = FRAME; d.ns = ns; d.id = i; d.action = Marker.DELETE; arr.markers.append(d)
        if arr.markers:
            self.pub.publish(arr)

    # ---- 손목 노드 emit() 에서 부른다: held(쥠 판정) / released(놓음)
    def on_phase(self, phase, obj, held=None):
        with self.lock:
            if phase == 'held' and held:
                self.held = obj if obj in SHAPE else 'cup'
            elif phase == 'released' and self.held:
                p = self._tool()
                if p is not None:      # 놓은 순간 FRAME(odom) 으로 바꿔 저장 → LIMO 가 떠나도 그 자리에 남는다
                    o = self.held
                    zc = p[2] + GRIP_BELOW_TOP - CUP_H / 2 if o == 'cup' else p[2] - SHAPE[o][1][2] / 2
                    self.placed.append((o,) + self.to_frame(p[0], p[1], zc, 0.0))
                    del self.placed[:-PLACED_N]
                self.held = None
            elif phase == 'clear_held':
                self.held = None

    def _tool(self):
        a = self.n.arm or {}
        if not a.get('q') or time.time() - self.n.arm_t > 2.0:
            return None
        import arm_geom
        return arm_geom.frames(list(a['q']))['tool']

    def _obj_markers(self, obj, kind, i, x, y, z_center, yaw, text, ttl, stamp, frame=None):
        typ, (sx, sy, sz), rgba, _ = SHAPE[obj]
        if z_center is None:
            z_center = self.surface_z + sz / 2
        if frame is None:
            frame, x, y, z_center, yaw = self.to_frame(x, y, z_center, yaw)
        m = Marker(); m.header.frame_id = frame; m.header.stamp = stamp
        m.ns = '%s_%s' % (kind, obj); m.id = i; m.type = typ; m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z_center)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.lifetime.sec = int(ttl); m.lifetime.nanosec = int((ttl % 1) * 1e9)
        t = Marker(); t.header = m.header; t.ns = m.ns + '_label'; t.id = i; t.type = Marker.TEXT_VIEW_FACING; t.action = Marker.ADD
        t.pose.position.x, t.pose.position.y, t.pose.position.z = float(x), float(y), float(z_center + sz / 2 + 0.03)
        t.pose.orientation.w = 1.0; t.scale.z = 0.025; t.color.r = t.color.g = t.color.b = t.color.a = 1.0
        t.text = text; t.lifetime = m.lifetime
        return [m, t]

    def tick(self):
        """쥔 물체(손끝 따라감)와 놓은 물체(제자리)를 5 Hz 로 다시 낸다."""
        arr = MarkerArray(); now = self.n.get_clock().now().to_msg()
        with self.lock:
            held, placed = self.held, list(self.placed)
        p = self._tool() if held else None
        if p is not None:
            zc = p[2] + GRIP_BELOW_TOP - CUP_H / 2 if held == 'cup' else p[2] - SHAPE[held][1][2] / 2
            arr.markers += self._obj_markers(held, 'held', 0, p[0], p[1], zc, 0.0, '%s (쥠)' % SHAPE[held][3], 0.5, now)
        else:
            for ns in ('held_%s' % o for o in SHAPE):
                for suf in ('', '_label'):
                    d = Marker(); d.header.frame_id = FRAME; d.ns = ns + suf; d.id = 0; d.action = Marker.DELETE; arr.markers.append(d)
        for i, (o, fr, x, y, zc, yaw) in enumerate(placed):
            arr.markers += self._obj_markers(o, 'placed', i, x, y, zc, yaw, '%s (놓음)' % SHAPE[o][3], 0.0, now, frame=fr)
        self.pub.publish(arr)

    def scan_loop(self):
        """팔이 전체 보기 자세에 멈춰 있고 노드가 놀 때만 찍는다. 팔은 움직이지 않는다."""
        k = 0
        while True:
            time.sleep(2.0)
            n = self.n
            try:
                a = n.arm or {}
                if n.busy or n.model is None or a.get('busy') or not self.at_overview(a.get('q')):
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
                n.get_logger().warn('마커 찍기 실패: %r' % e)
