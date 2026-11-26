#!/usr/bin/env python3
"""ts_dock_detector: Nav2 도킹의 '자리 찾기' (external detection) 를 라이다로 (11/25 리드).

Nav2 도킹 서버 (SimpleNonChargingDock, use_external_detection_pose) 는 대기 자리에서 detected_dock_pose 를 받아 (odom 틀, 카메라 마커처럼 상대 측정)
그것을 주차 자리로 쓴다. 이 노드가 그 값을 낸다:

  /ts/dock/expected (도킹을 보내는 쪽) ->  이번 주차 자리 (예상값)
  /scan (원래 라이다, 몸 사각형 안만 뺌) ->  예상 옆면 줄 (주차 자리 왼쪽 gap + 반폭) 에서 band_m 안 점으로 직선 맞춤
  /detected_dock_pose (odom)           <-  맞춘 직선에서 gap + 반폭 떨어진 자리, 방향은 직선과 나란히

옆 간격·방향을 고친다 (앞뒤는 예상값). 옆면이 아직 잘 안 보이면 예상값, 한 번 잰 뒤엔 잰 값 유지. 가구는 LIMO 왼편 (식기함·식탁 모두). 위치 추정이 몇 cm 어긋나도
실제 옆면을 따라 붙는다 (11/24 Webots: 출발 자리에서 먼 식탁에서 2.6 cm 밀려 정지 구역에 걸림).
가구 종류·크기 판정은 하지 않는다: 어느 옆면에 붙을지는 도킹 목표를 정한 쪽이 이미 정했다.

/ts/phase (std_msgs/String, BT 가 냄, transient_local) 가 "arm" 인 동안은 라이다 계산을 하지 않는다 (11/26 리드: 팔이 일할 때 Jetson CPU 를
팔 쪽에 양보). 구독은 그대로 두고 받은 장을 바로 버린다. "drive"·"idle" 이 오면 다음 장부터 바로 다시 계산한다.

  python3 ts_dock_detector.py --ros-args -p use_sim_time:=true
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (buf.transform 에 PoseStamped 등록)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DockDetector(Node):
    def __init__(self):
        super().__init__('ts_dock_detector')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.stage_m = P('stage_m', 1.0)          # nav2_params docking_server nonchg.staging_x_offset 의 크기 (launch 가 거기서 읽어 넣음)
        self.gap_m = P('gap_m', 0.03)             # 가구 옆면 ~ LIMO 옆면
        self.half_w = P('half_w_m', 0.11)         # LIMO 반폭
        self.band_m = P('band_m', 0.06)           # 예상 옆면 줄에서 이 안의 점만 (위치 추정 오차보다 크게)
        self.along_m = P('along_m', 0.8)          # 주차 자리 앞뒤 이 안의 점만
        self.max_dyaw = math.radians(P('max_dyaw_deg', 15.0))
        self.min_pts = P('min_points', 12)
        self.active_s = P('active_s', 120.0)      # 대기 자리를 받은 뒤 이만큼만 냄
        self.frame = P('frame', 'odom')            # 11/25: odom 으로 낸다 (위치 추정을 안 거침 = LIMO 와 옆면 사이 거리만). map 으로 내니 위치 추정 흔들림 (±2 cm·±2°) 이 섞임
        self.expect = None                        # (x, y, yaw, 받은 시각)
        self.pending = None                       # 아직 odom 으로 못 옮긴 주차 자리
        self.shifts = []                          # 이번 자리에서 잰 옆 거리 (최근 10 개)
        self.yaws = []                            # 이번 자리에서 잰 옆면 방향 - 예상 방향 (점 30 개 넘을 때만, 최근 10 개)
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, 'detected_dock_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, '/ts/dock/expected', self.on_expected, latched)   # 늦게 떠도 마지막 값을 받음   # 도킹을 보내는 쪽 (BT·시험) 이 이번 주차 자리를 알림
        # 원래 라이다 (/scan). 11/25: /ts/nav2/scan 은 쥔 물체를 지우려고 라이다 0.24 m 안을 지워, 가구 옆 3 cm (라이다에서 0.14~0.2 m) 의
        # 옆면 점이 사라짐 -> 짧은 면에서 잰 옆 거리가 +5.8 cm 로 틀어짐. 도킹 땐 팔을 접으므로 몸 사각형 안 점만 뺀다
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        # BT 단계 (11/26): "arm" 이면 on_scan 이 바로 돌아간다. 늦게 떠도 마지막 단계를 받는다 (transient_local)
        self.phase = 'idle'
        self.create_subscription(String, '/ts/phase', self.on_phase, latched)
        self.last_warn = 0.0
        self.get_logger().info('ts_dock_detector: /ts/dock/expected + /scan -> /detected_dock_pose')

    def on_phase(self, m):
        if m.data != self.phase:
            self.get_logger().info('BT 단계 %s -> %s%s' % (self.phase, m.data, ' (라이다 계산 쉼)' if m.data == 'arm' else ''))
        self.phase = m.data

    def on_expected(self, m):
        """도킹을 보내기 직전에 받는 이번 주차 자리. 11/25: 예전엔 도킹 서버의 /staging_pose 를 썼는데, 언도킹 때도 나오고
        대기 자리 주행 없이 도킹할 때는 안 나와 직전 자리를 이번 자리로 알았다 (Webots ②③④ 면 904)."""
        self.pending = m                          # 변환이 아직 없으면 (막 떴을 때) 라이다가 올 때마다 다시 시도
        self.take_pending()

    def take_pending(self):
        m = self.pending
        if m is None:
            return
        if m.header.frame_id != self.frame:
            try:
                m = self.buf.transform(m, self.frame, timeout=rclpy.duration.Duration(seconds=0.05))
            except Exception as e:
                self.warn('주차 자리 틀 바꾸기 아직 안 됨: %s' % e)
                return
        self.pending = None
        h = yaw_of(m.pose.orientation)
        self.expect = (m.pose.position.x, m.pose.position.y, h, time.time())
        self.shifts = []
        self.yaws = []
        self.get_logger().info('이번 주차 자리 (%s 틀) (%.2f, %.2f, %.0f°)' % (self.frame, m.pose.position.x, m.pose.position.y, math.degrees(h)))

    def on_stage(self, m):
        if m.header.frame_id != self.frame:
            try:
                m = self.buf.transform(m, self.frame, timeout=rclpy.duration.Duration(seconds=0.2))
            except Exception as e:
                self.get_logger().warn('대기 자리 틀 바꾸기 실패: %s' % e)
                return
        h = yaw_of(m.pose.orientation)
        x = m.pose.position.x + self.stage_m * math.cos(h)
        y = m.pose.position.y + self.stage_m * math.sin(h)
        self.expect = (x, y, h, time.time())
        self.get_logger().info('예상 주차 자리 (%.2f, %.2f, %.0f°)' % (x, y, math.degrees(h)))

    def warn(self, s):
        if time.time() - self.last_warn > 2.0:
            self.get_logger().warn(s)
            self.last_warn = time.time()

    def publish(self, stamp, x, y, h):
        out = PoseStamped()
        out.header.stamp = stamp
        out.header.frame_id = self.frame
        out.pose.position.x, out.pose.position.y = float(x), float(y)
        out.pose.orientation.z, out.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        self.pub.publish(out)
        return out

    def on_scan(self, m):
        if self.phase == 'arm':                          # 팔이 일하는 동안: 구독은 두고 계산만 건너뜀
            return
        self.take_pending()
        if self.expect is None or time.time() - self.expect[3] > self.active_s:
            return
        ex, ey, eh, _ = self.expect
        try:
            tf = self.buf.lookup_transform(self.frame, m.header.frame_id, Time.from_msg(m.header.stamp),
                                           timeout=rclpy.duration.Duration(seconds=0.1))
        except Exception:
            try:
                tf = self.buf.lookup_transform(self.frame, m.header.frame_id, Time())
            except Exception as e:
                self.warn('라이다 -> %s 변환 없음: %s' % (self.frame, e))
                return
        r = np.asarray(m.ranges, np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(m.range_min, 0.03)) & (r < min(m.range_max, 3.0))
        px, py = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        t, q = tf.transform.translation, tf.transform.rotation
        ly = yaw_of(q)
        wx = t.x + math.cos(ly) * px - math.sin(ly) * py
        wy = t.y + math.sin(ly) * px + math.cos(ly) * py
        try:                                               # 몸 사각형 (LIMO 322 x 220 mm + 1 cm) 안 점은 뺀다
            tb = self.buf.lookup_transform('base_link', m.header.frame_id, Time())
            bt, bq = tb.transform.translation, tb.transform.rotation
            by = yaw_of(bq)
            bx_, by_ = bt.x + math.cos(by) * px - math.sin(by) * py, bt.y + math.sin(by) * px + math.cos(by) * py
            keep = ~((np.abs(bx_) < 0.171) & (np.abs(by_) < 0.12))
            wx, wy = wx[keep], wy[keep]
        except Exception:
            pass
        # 예상 옆면 줄: 주차 자리에서 왼쪽 (gap + 반폭), 주차 방향과 나란
        ux, uy = math.cos(eh), math.sin(eh)
        nx, ny = -uy, ux                                    # 왼쪽 = 가구 쪽
        off = self.gap_m + self.half_w
        sx, sy = ex + nx * off, ey + ny * off
        along = (wx - sx) * ux + (wy - sy) * uy
        lat = (wx - sx) * nx + (wy - sy) * ny
        # 옆 위치 (11/25 새벽): 예상 옆면 줄 둘레 (바깥 band_m ~ 안쪽 0.30 m, 앞뒤 -1.0 ~ +along_m) 의 가구 점 중 가장 바깥 (하위 5 %).
        # 다가가는 쪽 앞면 (끝 면) 의 끝점 = 옆면 모서리라, 옆면이 빛과 나란해 점이 적은 대기 자리에서도 정면으로 보이는 앞면 점으로
        # 옆면 줄을 잰다. 예전엔 옆면 점만 써서 옆면 바로 옆에 와서야 4 cm 를 바로잡았고, 남은 0.5 m 안에 못 붙어 끝 모서리에 멈춤
        win = (lat > -self.band_m) & (lat < 0.30) & (along > -1.0) & (along < self.along_m)
        if win.sum() >= self.min_pts:
            self.shifts = (self.shifts + [float(np.percentile(lat[win], 5))])[-10:]
        sel = (np.abs(lat) < self.band_m) & (np.abs(along) < self.along_m)     # 옆면 점 (방향 재기용)
        if not self.shifts:
            self.warn('가구 바깥선 점 부족 (%d 개) -> 예상 자리 그대로' % int(win.sum()))
            self.publish(m.header.stamp, ex, ey, eh)
            return
        shift = float(np.median(self.shifts))              # 최근 10 장 중앙값 (라이다 1.5 cm 단위 흔들림을 줄임)
        dyaw = 0.0
        if sel.sum() >= 30:
            # 방향: 옆면 점이 30 개 넘으면 잰 옆면 방향 (최근 10 장 중앙값), 아니면 예상값. 예상값엔 위치 추정 방향 오차 2~4° 가 들어감.
            # 띠에는 끝 모서리 근처 직각 앞면 점도 들어오므로 맞춘 직선에서 2 cm, 1 cm 안 점으로 두 번 더 맞춤 (안 거르면 늘 -2~-3° 기욺)
            X = np.stack([wx[sel], wy[sel]], axis=1)
            for keep in (None, 0.02, 0.01):
                if keep is not None:
                    X2 = X[np.abs((X - c) @ np.array([-d[1], d[0]])) < keep]
                    if len(X2) < self.min_pts:
                        break
                    X = X2
                c = X.mean(axis=0)
                _, _, vt = np.linalg.svd(X - c, full_matrices=False)
                d = vt[0]
            if d[0] * ux + d[1] * uy < 0:
                d = -d
            dyaw = math.atan2(d[1] * ux - d[0] * uy, d[0] * ux + d[1] * uy)
            if abs(dyaw) <= self.max_dyaw:
                self.yaws = (self.yaws + [dyaw])[-10:]
        h = eh + (float(np.median(self.yaws)) if self.yaws else 0.0)
        dn = (-math.sin(h), math.cos(h))
        fx, fy = sx + nx * shift, sy + ny * shift          # 실제 옆면 위 점 (주차 자리 옆)
        out = self.publish(m.header.stamp, fx - dn[0] * off, fy - dn[1] * off, h)
        if time.time() - getattr(self, 'last_log', 0.0) > 1.0:      # 예상 대비 얼마나 고쳤는지 (옆 = 가구 쪽 +)
            self.last_log = time.time()
            dl = (out.pose.position.x - ex) * nx + (out.pose.position.y - ey) * ny
            self.get_logger().info('고친 주차 자리: 옆 %+.1f cm, 방향 %+.1f°, 바깥선 점 %d 개, 옆면 점 %d 개' % (100 * dl, math.degrees(h - eh), int(win.sum()), int(sel.sum())))


def main():
    rclpy.init()
    n = DockDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
