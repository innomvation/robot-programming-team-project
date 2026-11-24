#!/usr/bin/env python3
"""ts_dock_detector: Nav2 도킹의 '자리 찾기' (external detection) 를 라이다로 (11/25 리드).

Nav2 도킹 서버 (SimpleNonChargingDock, use_external_detection_pose) 는 대기 자리에서 detected_dock_pose 를 받아 (odom 틀, 카메라 마커처럼 상대 측정)
그것을 주차 자리로 쓴다. 이 노드가 그 값을 낸다:

  /ts/dock/expected (도킹을 보내는 쪽) ->  이번 주차 자리 (예상값)
  /ts/nav2/scan (쥔 물체·몸을 뺀 라이다) ->  예상 옆면 줄 (주차 자리 왼쪽 gap + 반폭) 에서 band_m 안 점으로 직선 맞춤
  /detected_dock_pose (odom)           <-  맞춘 직선에서 gap + 반폭 떨어진 자리, 방향은 직선과 나란히

옆 간격·방향을 고친다 (앞뒤는 예상값). 옆면이 아직 잘 안 보이면 예상값, 한 번 잰 뒤엔 잰 값 유지. 가구는 LIMO 왼편 (식기함·식탁 모두). 위치 추정이 몇 cm 어긋나도
실제 옆면을 따라 붙는다 (11/24 Webots: 출발 자리에서 먼 식탁에서 2.6 cm 밀려 정지 구역에 걸림).
가구 종류·크기 판정은 하지 않는다: 어느 옆면에 붙을지는 도킹 목표를 정한 쪽이 이미 정했다.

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
        self.create_subscription(LaserScan, '/ts/nav2/scan', self.on_scan, qos_profile_sensor_data)
        self.last_warn = 0.0
        self.get_logger().info('ts_dock_detector: /staging_pose + /ts/nav2/scan -> /detected_dock_pose')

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
        # 예상 옆면 줄: 주차 자리에서 왼쪽 (gap + 반폭), 주차 방향과 나란
        ux, uy = math.cos(eh), math.sin(eh)
        nx, ny = -uy, ux                                    # 왼쪽 = 가구 쪽
        off = self.gap_m + self.half_w
        sx, sy = ex + nx * off, ey + ny * off
        along = (wx - sx) * ux + (wy - sy) * uy
        lat = (wx - sx) * nx + (wy - sy) * ny
        sel = (np.abs(lat) < self.band_m) & (np.abs(along) < self.along_m)
        if sel.sum() < self.min_pts:
            # 아직 옆면이 잘 안 보임 (대기 자리 1.0 m 에선 옆면이 빛과 거의 나란해 점 4~6 개): 예상 자리를 그대로 낸다.
            # 가까이 가서 점이 차면 잰 값으로 바뀜 (도킹 서버가 부드럽게 다듬어 씀). 11/25: 안 내니 도킹 서버가 5 s 기다리다 904
            # 11/25: 한 번 잰 뒤엔 그 값을 유지 (예상 자리로 돌아가면 1~5 cm 씩 튀어 도킹이 흔들리다 식기함에 1 cm 까지 다가감)
            k = float(np.median(self.shifts)) if self.shifts else 0.0
            self.warn('옆면 점 부족 (%d 개) -> %s' % (int(sel.sum()), '잰 값 유지' if self.shifts else '예상 자리 그대로'))
            self.publish(m.header.stamp, ex + nx * k, ey + ny * k, eh)
            return
        # 11/25: 띠 (±6 cm, 앞뒤 ±0.8 m) 에는 끝 모서리 근처의 직각 짧은 면 점도 들어와 직선이 늘 -2~-3° 기울었다 (Webots 식기함 ① 면).
        # 맞춘 직선에서 2 cm, 1 cm 안 점으로 두 번 더 맞춰 그 점들을 뺀다
        X = np.stack([wx[sel], wy[sel]], axis=1)
        for keep in (None, 0.02, 0.01):
            if keep is not None:
                X = X[np.abs((X - c) @ np.array([-d[1], d[0]])) < keep]
                if len(X) < self.min_pts:
                    break
            c = X.mean(axis=0)
            _, _, vt = np.linalg.svd(X - c, full_matrices=False)
            d = vt[0]
        if d[0] * ux + d[1] * uy < 0:
            d = -d
        dyaw = math.atan2(d[1] * ux - d[0] * uy, d[0] * ux + d[1] * uy)
        if abs(dyaw) > self.max_dyaw:
            self.warn('옆면 방향이 예상과 %.0f° 다름 -> 안 냄' % math.degrees(dyaw))
            return
        # 방향: 점이 30 개 넘으면 잰 옆면 방향 (최근 10 장 중앙값), 아니면 예상값. 11/25: 예상값 (위치 추정이 odom 으로 옮긴 값) 은
        # 그 순간 위치 추정 방향 오차 2~4° 가 들어가 옆면 쪽으로 틀어짐 (식기함 ① 면 -4.4°). odom 틀로 재면 위치 추정 흔들림이 안 섞임
        if sel.sum() >= 30:
            self.yaws = (self.yaws + [dyaw])[-10:]
        h = eh + (float(np.median(self.yaws)) if self.yaws else 0.0)
        dn = (-math.sin(h), math.cos(h))
        foot = c + ((np.array([sx, sy]) - c) @ d) * d       # 거른 직선 위, 예상 옆면 점 옆
        self.shifts = (self.shifts + [float((foot - np.array([sx, sy])) @ np.array([nx, ny]))])[-10:]   # 예상 옆면 줄에서 실제 옆면까지 (가구 쪽 +)
        shift = float(np.median(self.shifts))              # 최근 10 장 중앙값: 한 장씩 ±1.5 cm 흔들림 (라이다 1.5 cm 단위) 을 줄임
        fx, fy = sx + nx * shift, sy + ny * shift          # 실제 옆면 위 점 (주차 자리 옆, 방향 차이 몇 ° 는 옆 거리에 1 mm 안)
        out = self.publish(m.header.stamp, fx - dn[0] * off, fy - dn[1] * off, h)
        if time.time() - getattr(self, 'last_log', 0.0) > 1.0:      # 예상 대비 얼마나 고쳤는지 (옆 = 가구 쪽 +)
            self.last_log = time.time()
            dl = (out.pose.position.x - ex) * nx + (out.pose.position.y - ey) * ny
            self.get_logger().info('고친 주차 자리: 옆 %+.1f cm, 방향 %+.1f°, 점 %d 개' % (100 * dl, math.degrees(dyaw), int(sel.sum())))


def main():
    rclpy.init()
    n = DockDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
