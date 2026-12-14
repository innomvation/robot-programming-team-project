#!/usr/bin/env python3
"""시험 전용: 가짜 세상(test_demo_fake.FakeIO)을 ROS 로 내보내 Nav2 가 실물처럼 돌게 한다 (nav.backend: nav2 + --fake 일 때 nav2_client 가 띄움).

  /clock (가짜 세상 시계 = 배속, Nav2 는 use_sim_time:=true), /odometry/filtered + odom->base_link TF (일부러 틀린 가짜 odom),
  base_link->laser_link·camera_color_optical_frame 정적 TF, /scan (참 자세에서 ray_scan, laser_link), 본체 깊이 영상(io.depth_frame, 실물과 같은 depth_topic·depth_info_topic).
  바퀴: Nav2 명령은 실행기(nav2_client)가 안전 검사 뒤 io.send 로 FakeIO 에 준다 (실물과 같은 길).
실행기 RosIO 처럼 io.d = {'scan': (t, LaserScan), 'depth': (t, Image), 'K': K} 를 채운다 (nav2_client 가 같은 방식으로 읽음).
"""
import math
import threading

import numpy as np


class FakeRosWorld:
    def __init__(self, io, cfg):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from tf2_msgs.msg import TFMessage
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, Image, CameraInfo
        from geometry_msgs.msg import TransformStamped
        import test_demo_fake as tdf
        self.rclpy, self.tdf, self.io, self.c = rclpy, tdf, io, cfg
        self.Clock, self.TFMessage, self.Odometry, self.LaserScan, self.Image, self.TS = Clock, TFMessage, Odometry, LaserScan, Image, TransformStamped
        self.T = tdf.dr.time
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('ts_fake_world')
        self.clock_pub = self.node.create_publisher(Clock, '/clock', 10)
        self.tf_pub = self.node.create_publisher(TFMessage, '/tf', 50)
        self.tfs_pub = self.node.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom_pub = self.node.create_publisher(Odometry, cfg['pose_topic'], 10)
        self.scan_pub = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        # 깊이 영상도 ROS 로 (ts_nav_bridge 가 /ts/nav2/depth_points 로 바꿈. 실물 limo_jazzy 카메라와 같은 토픽)
        self.CameraInfo = CameraInfo
        self.depth_pub = self.node.create_publisher(Image, cfg['depth_topic'], qos_profile_sensor_data)
        self.info_pub = self.node.create_publisher(CameraInfo, cfg['depth_info_topic'], qos_profile_sensor_data)
        io.d = {'scan': None, 'depth': None, 'K': None}
        self._static()
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.running = True
        threading.Thread(target=self._spin, daemon=True).start()
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        import atexit
        atexit.register(self.close)            # 끝낼 때 spin 스레드가 도는 채로 끝나면 Jazzy rclpy 가 SIGABRT (RosIO.close 와 같은 이유)

    def _stamp(self, t=None):
        from builtin_interfaces.msg import Time
        t = self.T.time() if t is None else t
        s = int(math.floor(t))
        return Time(sec=s, nanosec=int((t - s) * 1e9))

    def _tf(self, parent, child, x, y, z, q, t=None):
        m = self.TS()
        m.header.stamp = self._stamp(t)
        m.header.frame_id, m.child_frame_id = parent, child
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = float(x), float(y), float(z)
        m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
        return m

    def _static(self):
        cx, cy, cz = self.c['cam_xyz']
        self.tfs_pub.publish(self.TFMessage(transforms=[
            self._tf('base_link', 'laser_link', float(self.c.get('lidar_x', 0.103)), 0.0, 0.08, (0.0, 0.0, 0.0, 1.0)),
            self._tf('base_link', 'camera_color_optical_frame', cx, cy, cz, (-0.5, 0.5, -0.5, 0.5))]))   # 표준 optical (z 앞, x 오른쪽, y 아래)

    def _spin(self):
        while self.running and self.rclpy.ok():
            try:
                self.ex.spin_once(timeout_sec=0.02)
            except Exception:  # noqa: BLE001  (끝낼 때)
                return

    def _loop(self):
        tdf, io = self.tdf, self.io
        k = 0
        while self.running and self.rclpy.ok():
            t = self.T.time()
            st = self._stamp(t)
            self.clock_pub.publish(self.Clock(clock=st))
            if k % 3 == 0:
                o = io.odom
                v, w = io.cmd if t - io.cmd_t < 0.3 else (0.0, 0.0)
                q = (0.0, 0.0, math.sin(o[2] / 2), math.cos(o[2] / 2))
                self.tf_pub.publish(self.TFMessage(transforms=[self._tf('odom', 'base_link', o[0], o[1], 0.0, q, t)]))
                m = self.Odometry()
                m.header.stamp, m.header.frame_id, m.child_frame_id = st, 'odom', 'base_link'
                m.pose.pose.position.x, m.pose.pose.position.y = float(o[0]), float(o[1])
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = q[2], q[3]
                m.twist.twist.linear.x, m.twist.twist.angular.z = float(v), float(w)
                self.odom_pub.publish(m)
            if k % 10 == 0:
                r = np.asarray(tdf.ray_scan(io.W, io.true, t=t), np.float32)
                s = self.LaserScan()
                s.header.stamp, s.header.frame_id = st, 'laser_link'
                s.angle_min = -math.radians(tdf.FOV)
                s.angle_increment = math.radians(tdf.INC)
                s.angle_max = s.angle_min + s.angle_increment * (len(r) - 1)
                s.scan_time, s.range_min, s.range_max = 0.1, 0.03, 8.0
                s.ranges = r.tolist()
                self.scan_pub.publish(s)
                io.d['scan'] = (t, s)
            if k % 10 == 5:
                f = io.depth_frame()
                if f is not None:
                    z, K = f
                    im = self.Image()
                    im.header.stamp, im.header.frame_id = st, 'camera_color_optical_frame'
                    im.height, im.width, im.encoding, im.step = z.shape[0], z.shape[1], '16UC1', 2 * z.shape[1]
                    im.data = np.ascontiguousarray(z, np.uint16).tobytes()
                    io.d['depth'], io.d['K'] = (t, im), list(K)
                    ci = self.CameraInfo()
                    ci.header = im.header
                    ci.height, ci.width, ci.k = im.height, im.width, [float(x) for x in K]
                    self.depth_pub.publish(im)
                    self.info_pub.publish(ci)
            k += 1
            self.T.sleep(0.01)

    def close(self):
        if not self.running:
            return
        self.running = False
        link = getattr(self.io, '_nav2_link', None)
        if link is not None:
            link.close()
        loc = getattr(self.io, '_loc_link', None)
        if loc is not None:
            loc.close()
        self.th.join(timeout=1.0)
        self.rclpy.try_shutdown()
