#!/usr/bin/env python3
"""ts_nav_bridge: Nav2 와 LIMO 사이 다리 (늘 켜 둔다). 실행기가 안 돌아도 표준 Nav2 (RViz Nav2 Goal·2D Goal Pose·waypoint) 가 되게 한다.

  python3 ts_nav_bridge.py --config ~/ts_demo/config/demo_runner.yaml

1) 센서 -> Nav2 (실행기 nav2_client 에서 옮김. 내는 노드는 이것 하나)
   /scan -> /ts/nav2/scan            쥔 물체가 가린 각도(lidar_mask)·carry_self_r 안은 뺀다 (실행기가 /ts/nav2/self_mask 로 알려 줌)
   본체 깊이 -> /ts/nav2/depth_points  8 칸마다 뽑은 점구름 (라이다 높이 아래 의자 다리), 5 Hz
   footprint -> /local_costmap/footprint, /global_costmap/footprint  쥐고 있으면 carry_extra_m 만큼 크게
2) Nav2 -> 바퀴 (cmd 문)
   controller -> cmd_vel_nav -> collision_monitor -> /ts/nav2/cmd_vel -> [이 문] -> /cmd_vel
   - 실행기가 주행 중(self_mask active 또는 nav2_drive)이면 문을 닫는다: 그때는 실행기가 자기 안전 검사 뒤 직접 /cmd_vel 로 보낸다.
   - 문이 열려 있어도 막는 것: 팔 busy·팔 상태 안 옴 (실행기 arm_idle 과 같은 규칙), 명령이 0.3 s 넘게 오래됨 -> 0 한 번.
   - 장애물은 Nav2 (costmap·collision_monitor 정지 구역) 가 맡는다. 11/24 리드: 예전에는 여기서도 '명령 호 0.25 m 안 몸 + 2 cm 에 닿을 점'
     으로 한 번 더 막았는데, 가구 옆 3 cm 로 붙는 도킹 마지막 붙기를 매번 막아 (Webots 식기함 ②③④ 면 905) 뺐다.
   - /ts/demo/stop (앱 멈춤) -> 0 + Nav2 의 모든 목표 취소 (navigate_to_pose, navigate_through_poses, follow_waypoints, dock_robot, undock_robot).
   - 문은 Nav2 명령이 올 때만 /cmd_vel 을 낸다 (가만히 있을 때 0 을 계속 내서 다른 명령(safe_move 등)과 다투지 않음).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(HERE, '..', 'config', 'demo_runner.yaml'))
    args, ros_args = ap.parse_known_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, Polygon, Point32
    from sensor_msgs.msg import LaserScan, PointCloud2, PointField, Image, CameraInfo
    from std_msgs.msg import String, Empty
    from action_msgs.srv import CancelGoal

    import demo_runner as dr
    cfg, _ = dr.load_cfgs(argparse.Namespace(config=args.config))
    N = dict(cfg.get('nav') or {})
    B = dict(cfg.get('nav_bridge') or {})

    rclpy.init(args=[sys.argv[0]] + ros_args)

    class Bridge(Node):
        def __init__(self):
            super().__init__('ts_nav_bridge')
            self.mask = {'t': 0.0}
            self.arm = None
            self.vision = None
            self.K = None
            self.scan, self.scan_rx = None, 0.0
            self.depth_t = 0.0
            self.fp_carry = None
            self.open_was = False      # 지난 명령을 바퀴로 보냈나
            self.last_fwd = 0.0
            self.last_why = None
            self.scan_pub = self.create_publisher(LaserScan, '/ts/nav2/scan', qos_profile_sensor_data)
            self.cloud_pub = self.create_publisher(PointCloud2, '/ts/nav2/depth_points', qos_profile_sensor_data)
            self.fp_pubs = [self.create_publisher(Polygon, t, 10) for t in ('/local_costmap/footprint', '/global_costmap/footprint')]
            self.cmd_pub = self.create_publisher(Twist, cfg['cmd_vel_topic'], 10)
            # 11/26 실물: 한 스레드 실행기에서 깊이 점구름(_on_depth, 파이썬)이 부하에서 1~2 s 걸리면 /scan 중계가 밀려
            #   collision_monitor 가 '타임스탬프 2 s 차이 -> invalid source' 로 멈췄다. scan 중계·깊이·속도 문을 따로 묶음으로 나눠
            #   MultiThreadedExecutor 로 돌린다 (아래 main). 공유 값은 통째로 바꾸는 대입만 쓴다.
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup as _G
            self.g_scan, self.g_depth, self.g_cmd = _G(), _G(), _G()
            self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data, callback_group=self.g_scan)
            if cfg.get('depth_enabled', True):          # 12/14 리드: 깊이 카메라 안 씀 → demo_runner.yaml depth_enabled: false 면 구독 안 함 (CPU)
                self.create_subscription(Image, cfg['depth_topic'], self._on_depth, qos_profile_sensor_data, callback_group=self.g_depth)
                self.create_subscription(CameraInfo, cfg['depth_info_topic'], lambda m: setattr(self, 'K', list(m.k)), qos_profile_sensor_data,
                                         callback_group=self.g_depth)
            self.create_subscription(String, '/ts/nav2/self_mask', self._on_mask, 10)
            self.create_subscription(String, '/ts/arm/status', lambda m: setattr(self, 'arm', (time.time(), self._js(m))), 10)
            self.create_subscription(String, '/ts/arm/vision', lambda m: setattr(self, 'vision', (time.time(), self._js(m))), 10)
            self.create_subscription(Twist, '/ts/nav2/cmd_vel', self._on_cmd, 10, callback_group=self.g_cmd)
            self.create_subscription(Empty, '/ts/demo/stop', self._on_stop, 10, callback_group=self.g_cmd)
            self.cancels = [self.create_client(CancelGoal, '/%s/_action/cancel_goal' % a)
                            for a in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
                                      'dock_robot', 'undock_robot')]   # 11/25: 도킹·언도킹도 (멈춤 뒤에도 도킹이 계속 몰았음)
            self.create_timer(0.1, self._watchdog, callback_group=self.g_cmd)
            self.create_timer(1.0, self._pub_footprint)
            self.get_logger().info('ts_nav_bridge: /scan·깊이 -> /ts/nav2/*, /ts/nav2/cmd_vel -> %s (실행기 주행 중이면 닫음)' % cfg['cmd_vel_topic'])

        @staticmethod
        def _js(m):
            try:
                return json.loads(m.data)
            except ValueError:
                return {}

        def _on_mask(self, m):
            d = self._js(m)
            d['t'] = time.time()
            self.mask = d

        def runner_alive(self):
            return time.time() - self.mask.get('t', 0.0) < 1.0

        def carrying(self):
            return bool(self.runner_alive() and self.mask.get('carrying'))

        def lidar_mask(self):
            return list(self.mask.get('lidar_mask') or []) if self.runner_alive() else []

        # ---- 센서 -> Nav2
        def _masked(self, m):
            r = np.asarray(m.ranges, np.float32).copy()
            a = m.angle_min + m.angle_increment * np.arange(len(r))
            if self.carrying():
                r[r <= float(self.mask.get('carry_self_r', cfg.get('carry_self_r', 0.24)))] = np.inf
            for a0, a1 in self.lidar_mask():
                r[(a >= math.radians(a0)) & (a <= math.radians(a1))] = np.inf
            return a, r

        def _on_scan(self, m):
            self.scan, self.scan_rx = m, time.time()
            _, r = self._masked(m)
            o = LaserScan()
            o.header = m.header
            o.angle_min, o.angle_max, o.angle_increment = m.angle_min, m.angle_max, m.angle_increment
            o.time_increment, o.scan_time, o.range_min, o.range_max = m.time_increment, m.scan_time, m.range_min, m.range_max
            o.ranges = r.tolist()
            o.intensities = list(m.intensities)
            self.scan_pub.publish(o)

        def _on_depth(self, m):
            K = self.K
            if K is None or time.time() - self.depth_t < 1.0 / float(B.get('depth_hz', 5.0)) or m.encoding not in ('16UC1', 'mono16'):
                return
            self.depth_t = time.time()
            z = np.frombuffer(bytes(m.data), dtype=np.uint16).reshape(m.height, m.width)
            st = int(N.get('depth_step', 8))
            zz = z[::st, ::st].astype(np.float32) / 1000.0
            v, u = np.mgrid[0:m.height:st, 0:m.width:st]
            ok = (zz > 0.15) & (zz < float(N.get('depth_max_m', 2.5)))
            zz, u, v = zz[ok], u[ok].astype(np.float32), v[ok].astype(np.float32)
            P = np.stack([(u - K[2]) / K[0] * zz, (v - K[5]) / K[4] * zz, zz], axis=1).astype(np.float32)
            c = PointCloud2()
            c.header = m.header
            c.height, c.width = 1, len(P)
            c.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
            c.is_bigendian, c.point_step, c.row_step, c.is_dense = False, 12, 12 * len(P), True
            c.data = P.tobytes()
            self.cloud_pub.publish(c)

        def _pub_footprint(self):
            car = self.carrying()
            if car == self.fp_carry:
                return
            self.fp_carry = car
            ex = float(self.mask.get('carry_extra_m', cfg.get('carry_extra_m', 0.08))) if car else 0.0
            hx, hy = float(cfg['body_front_m']) + ex, 0.11 + ex
            P = Polygon(points=[Point32(x=sx * hx, y=sy * hy, z=0.0) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
            for p in self.fp_pubs:
                p.publish(P)

        # ---- Nav2 -> 바퀴
        def closed_why(self):
            if self.runner_alive() and (self.mask.get('active') or self.mask.get('nav2_drive')):
                return 'runner'            # 실행기가 주행 중: 실행기가 직접 보냄 (조용히 닫음)
            a = self.arm
            if B.get('require_arm_idle', True):
                if a is None or time.time() - a[0] > 3.0:
                    return '팔 상태(/ts/arm/status)가 안 옴'
                if a[1].get('busy'):
                    return '팔이 움직이는 중 (busy)'
                v = self.vision[1] if self.vision else {}
                if v.get('ok') is None and v.get('note') == 'working':
                    return '손목 노드가 일하는 중'
            return None

        def _send(self, v, w):
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.cmd_pub.publish(t)

        def _on_cmd(self, m):
            v, w = float(m.linear.x), float(m.angular.z)
            why = self.closed_why()
            if why is not None:
                if self.open_was:
                    self._send(0.0, 0.0)   # 열려 있다가 닫힘: 0 한 번
                    self.open_was = False
                if why != 'runner' and why != self.last_why:
                    self.get_logger().warn('Nav2 명령 막음: %s' % why)
                self.last_why = why
                return
            if self.last_why is not None and self.last_why != 'runner':
                self.get_logger().info('Nav2 명령 다시 보냄')
            self.last_why = None
            self._send(v, w)
            self.open_was = bool(v or w)
            self.last_fwd = time.time()

        def _watchdog(self):
            if self.open_was and time.time() - self.last_fwd > 0.3:
                self._send(0.0, 0.0)
                self.open_was = False

        def _on_stop(self, _m):
            if self.open_was:
                self._send(0.0, 0.0)
                self.open_was = False
            for c in self.cancels:
                if c.service_is_ready():
                    c.call_async(CancelGoal.Request())      # goal_id 0 + 시각 0 = 모든 목표 취소 (action_msgs/srv/CancelGoal)
            self.get_logger().info('/ts/demo/stop -> 바퀴 0, Nav2 목표 모두 취소')

    node = Bridge()
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    ex = MultiThreadedExecutor(num_threads=4)     # scan 중계·속도 문이 깊이 점구름에 막히지 않게 (11/26)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):    # Ctrl-C / SIGTERM (limo_jazzy.sh loc-down)
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
