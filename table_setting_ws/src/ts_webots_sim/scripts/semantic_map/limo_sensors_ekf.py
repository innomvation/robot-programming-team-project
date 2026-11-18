"""Webots 플러그인: webots_ros2_limo limo_sensors 와 같고, odom -> base_link TF 만 내지 않는다 (11/18 물체 지도 모드).

실물 LIMO 는 limo_base 가 /odom 토픽을 내고, odom -> base_link TF 는 robot_localization EKF 가 낸다 (limo_sensors.py 머리 주석).
시뮬도 같은 구조로 하려고 TF 만 끄고 EKF(config/semmap/ekf.yaml) 가 /odom(바퀴) + /imu 를 합쳐 TF 를 내게 한다.
limo_ws 의 원본 파일은 고치지 않는다 (상속해서 TF 보내는 객체만 바꿈).

11/18 (3) 실물과의 차이 넣기 (SEMMAP_S2R=1, 기본 켬. 값은 11/18 실물 측정 / rpt-demo demo_runner.yaml 주석):
  - 본체 깊이: 검은 판(식탁·식기함 윗면·옆면)은 깊이가 아예 안 나온다 (실측: 판 앞면·윗면 유효 0 %). 같은 자리의 컬러 화면이
    어두운(회색 < S2R_DARK, 기본 90 = rpt-demo dark_max) 화소의 깊이를 0 으로. 0.3 m 안은 원래도 0. 거리 잡음 σ = 3 mm + 6 mm·z².
  - 라이다: 쥔 접시가 앞을 가림 (/ts/sim/held 가 plate 인 동안 앞 ±S2R_OCC_DEG(35)도 빔이 0.17~0.20 m). 시야 ±110도·위치 +0.103 m 는 원래 같음.
  - 바퀴 오도메트리: 미끄러짐으로 거리가 S2R 씨앗마다 -2 ~ +3 % 틀림. IMU 방향: 표류 σ 0.3 도/분.
  - 영상 주기 66 ms (시뮬 부담 줄이기, 실물 30 ms).
"""
import math
import os

import numpy as np
from std_msgs.msg import String

import webots_ros2_limo.limo_sensors as LS
from webots_ros2_limo.limo_sensors import LimoSensors

S2R = os.environ.get('SEMMAP_S2R', '1') == '1'
_RNG = np.random.default_rng(int(os.environ.get('SEMMAP_SEED', '0') or 0) + 7919)
ODOM_SCALE = 1.0 + (_RNG.uniform(-0.02, 0.03) if S2R else 0.0)
YAW_DRIFT = (math.radians(_RNG.normal(0.0, 0.3)) / 60.0) if S2R else 0.0      # rad/s
DARK = float(os.environ.get('S2R_DARK', '90'))       # 시뮬 검은 판 회색 45~90 (조명), 바닥·벽 190 이상
OCC_DEG = float(os.environ.get('S2R_OCC_DEG', '35'))
AMCL_GATE = os.environ.get('SEMMAP_AMCL_GATE', '1') == '1'
if S2R:
    LS.CAMERA_PERIOD_MS = 66


class _NoTF:
    def sendTransform(self, *args, **kwargs):
        pass


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


class LimoSensorsEkf(LimoSensors):
    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        self._LimoSensors__odom_tf = _NoTF()
        self._held = ''
        self._noise = np.random.default_rng(int(os.environ.get('SEMMAP_SEED', '0') or 0) + 31)
        self._t0 = None
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        # AMCL 용 스캔 (/scan_amcl): /scan 과 같고, AMCL_GATE 이면 접시를 쥔 동안(라이다 앞이 가려짐)은 내지 않는다
        # -> 그동안 AMCL 은 바퀴·IMU(EKF) 로만 따라감 (11/18 (4): 가려진 스캔으로 AMCL 이 39 cm 틀린 곳으로 감, 시험 26번)
        self._amcl_pub = self._LimoSensors__lidar_node.create_publisher(LaserScan, '/scan_amcl', qos_profile_sensor_data)
        self._LimoSensors__lidar_node.create_subscription(String, '/ts/sim/held', lambda m: setattr(self, '_held', m.data), 10)
        orig_pub = self._LimoSensors__scan_pub

        class _Both:
            def publish(_s, msg):
                orig_pub.publish(msg)
                if not (AMCL_GATE and self._held == 'plate'):
                    self._amcl_pub.publish(msg)
        self._LimoSensors__scan_pub = _Both()
        if S2R:
            self._LimoSensors__base_node.get_logger().info('S2R: 오도메트리 거리 배율 %.3f, IMU 표류 %.2f 도/분, 검은색 깊이 없음 (< %.0f), 접시 가림 ±%.0f 도' % (
                ODOM_SCALE, math.degrees(YAW_DRIFT) * 60, DARK, OCC_DEG))

    # ---------------------------------------------------------------- IMU 표류
    def _drift(self, t):
        if self._t0 is None:
            self._t0 = t
        return YAW_DRIFT * (t - self._t0)

    def _LimoSensors__publish_imu(self, t):
        if not S2R:
            return LimoSensors._LimoSensors__publish_imu(self, t)
        from sensor_msgs.msg import Imu
        msg = LS._stamp(Imu(), t, 'imu_link')
        q = self._LimoSensors__inertial.getQuaternion()
        d = self._drift(t)
        q = _qmul((0.0, 0.0, math.sin(d / 2), math.cos(d / 2)), tuple(q))
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
        g = list(self._LimoSensors__gyro.getValues())
        g[2] += YAW_DRIFT
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
        a = self._LimoSensors__accel.getValues()
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = a
        msg.orientation_covariance = LS.IMU_ORIENTATION_COV
        msg.angular_velocity_covariance = LS.IMU_GYRO_COV
        msg.linear_acceleration_covariance = LS.IMU_ACCEL_COV
        self._LimoSensors__imu_pub.publish(msg)

    # ---------------------------------------------------------------- 바퀴 미끄러짐 + IMU 표류 (원본 __publish_odom 과 같고 거리 배율·방향 표류만 더함)
    def _LimoSensors__publish_odom(self, t):
        if not S2R:
            return LimoSensors._LimoSensors__publish_odom(self, t)
        from nav_msgs.msg import Odometry
        wheels = self._LimoSensors__wheels
        positions = [w.getValue() for w in wheels]
        yaw = LS._yaw(self._LimoSensors__inertial.getQuaternion()) + self._drift(t)
        if not all(math.isfinite(v) for v in positions + [yaw]):
            return
        if self._LimoSensors__odom_prev is None:
            self._LimoSensors__odom_prev = (t, positions, yaw)
            self._LimoSensors__yaw0 = yaw
            return
        t0, positions0, yaw0 = self._LimoSensors__odom_prev
        self._LimoSensors__odom_prev = (t, positions, yaw)
        fl, rl, fr, rr = ((p - p0) * LS.WHEEL_RADIUS for p, p0 in zip(positions, positions0))
        dx = (fl + fr + rl + rr) / 4.0 * ODOM_SCALE
        prev_heading = LS._wrap(yaw0 - self._LimoSensors__yaw0)
        heading = LS._wrap(yaw - self._LimoSensors__yaw0)
        mid = prev_heading + 0.5 * LS._wrap(heading - prev_heading)
        self._LimoSensors__x += dx * math.cos(mid)
        self._LimoSensors__y += dx * math.sin(mid)
        odom = LS._stamp(Odometry(), t, 'odom')
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self._LimoSensors__x
        odom.pose.pose.position.y = self._LimoSensors__y
        q = odom.pose.pose.orientation
        q.z, q.w = math.sin(0.5 * heading), math.cos(0.5 * heading)
        odom.twist.twist.linear.x = dx / (t - t0)
        odom.twist.twist.angular.z = self._LimoSensors__gyro.getValues()[2] + YAW_DRIFT
        for i, v in ((0, 1e-3), (7, 1e-3), (14, 1e6), (21, 1e6), (28, 1e6), (35, 1e-3)):
            odom.pose.covariance[i] = v
            odom.twist.covariance[i] = v
        self._LimoSensors__odom_pub.publish(odom)

    # ---------------------------------------------------------------- 쥔 접시가 라이다 앞을 가림
    def _LimoSensors__publish_scan(self, t):
        if not S2R or self._held != 'plate':
            return LimoSensors._LimoSensors__publish_scan(self, t)
        lidar = self._LimoSensors__lidar
        ranges = np.array(lidar.getRangeImage(), dtype=np.float32)[::-1]
        valid = np.isfinite(ranges) & (ranges >= self._LimoSensors__lidar_min) & (ranges < self._LimoSensors__lidar_max)
        ang = LS.SCAN_ANGLE_MIN + LS.SCAN_ANGLE_INCREMENT * np.arange(len(ranges))
        occ = np.abs(ang) < math.radians(OCC_DEG)
        ranges = np.where(occ, 0.185 + 0.01 * np.cos(ang * 3) + self._noise.normal(0, 0.003, len(ranges)), ranges)
        valid |= occ
        ranges = np.where(valid, ranges, 0.0).astype(np.float32)
        sc = self._LimoSensors__scan
        LS._stamp(sc, t, 'laser_link')
        import array
        sc.ranges = array.array('f', ranges.tobytes())
        sc.intensities = array.array('f', np.where(valid, LS.SCAN_INTENSITY, 0.0).astype(np.float32).tobytes())
        self._LimoSensors__scan_pub.publish(sc)

    # ---------------------------------------------------------------- 깊이: 검은색 안 보임 + 잡음 (컬러를 같이 켬)
    def _LimoSensors__update_subscribers(self, t):
        LimoSensors._LimoSensors__update_subscribers(self, t)
        en = self._LimoSensors__enabled
        if S2R and en['depth'] and not en['color']:
            self._LimoSensors__color_cam.enable(LS.CAMERA_PERIOD_MS)
            self._LimoSensors__ready['color'] = t + LS.CAMERA_PERIOD_MS / 1000.0
            en['color'] = True

    def _LimoSensors__publish_camera(self, t):
        if not S2R:
            return LimoSensors._LimoSensors__publish_camera(self, t)
        en, ready, w, p = self._LimoSensors__enabled, self._LimoSensors__ready, self._LimoSensors__wanted, self._LimoSensors__pubs
        live = {k: on and t + 1e-6 >= ready[k] for k, on in en.items()}
        rgb = None
        if live['color']:
            rgb = np.ascontiguousarray(LS._bgra(self._LimoSensors__color_cam, LS.COLOR_CROP, LS.COLOR_W, LS.COLOR_H)[:, :, 2::-1])
            if w.get('color'):
                p['color'].publish(self._LimoSensors__image(t, rgb, 'rgb8', LS.COLOR_W * 3))
            if w.get('color_info'):
                p['color_info'].publish(LS._stamp(self._LimoSensors__color_info, t, LS.CAMERA_FRAME))
        if live['depth']:
            dc = self._LimoSensors__depth_cam
            ptr = dc.getRangeImage(data_type='buffer')
            full = np.ctypeslib.as_array(ptr, (dc.getHeight(), dc.getWidth()))
            top, left = LS.COLOR_CROP
            m = np.array(full[top:top + LS.COLOR_H, left:left + LS.COLOR_W], dtype=np.float32)
            valid = np.isfinite(m) & (m >= LS.DEPTH_MIN) & (m <= LS.DEPTH_MAX)
            valid &= self._LimoSensors__depth_area
            if rgb is not None:
                valid &= rgb.astype(np.float32).mean(axis=2) >= DARK      # 검은 판: 깊이 없음
            m = np.nan_to_num(m, nan=0.0, posinf=0.0, neginf=0.0)
            m = m + self._noise.normal(0.0, 1.0, m.shape).astype(np.float32) * (0.003 + 0.006 * m * m)
            mm = np.where(valid, np.round(m * 1000.0), 0).astype(np.uint16)
            if w.get('depth'):
                p['depth'].publish(self._LimoSensors__image(t, mm, '16UC1', LS.COLOR_W * 2))
            if w.get('depth_info'):
                p['depth_info'].publish(LS._stamp(self._LimoSensors__depth_info, t, LS.CAMERA_FRAME))
