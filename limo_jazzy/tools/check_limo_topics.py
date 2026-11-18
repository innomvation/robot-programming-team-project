#!/usr/bin/env python3
"""LIMO 센서·바퀴 토픽 점검 (읽기만, 아무것도 보내지 않음).

정해진 시간 동안 토픽을 받아서 주기(Hz)·frame_id·/scan 각도 범위를 재고, /tf·/tf_static 으로
프레임이 한 나무(odom 아래)로 이어지는지 본다. 기대값은 호스트 Humble wego teleop_launch.py 에서 잰 값
(limo_ws webots_ros2_limo/limo_sensors.py 머리 주석, 2026-10-06 실측)이고, 벗어나면 FAIL 로 찍는다.

사용 (컨테이너 안이든 호스트든, 보고 싶은 쪽의 RMW·ROS_DOMAIN_ID 로):
  python3 check_limo_topics.py            # 10 s
  python3 check_limo_topics.py 20 --arm   # 20 s, 팔(/joint_states 의 joint1..) 프레임도 같은 나무인지
                                          #   + 팔 데몬 /ts/arm/status 가 보이는지 (2 Hz 넘게), /joint_states 에 바퀴가 안 섞였는지
  python3 check_limo_topics.py 8 --no-camera   # 카메라 없는 시험 (데스크탑 가짜 하판)
끝 코드: 0 = 모두 PASS, 1 = FAIL 있음.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

# (토픽, 종류, 최소 Hz, 최대 Hz, 기대 frame_id 또는 None)
EXPECT = [
    ('/scan', LaserScan, 8.0, 12.0, 'laser_link'),
    ('/odom', Odometry, 40.0, 60.0, 'odom'),
    ('/imu', Imu, 80.0, 120.0, 'imu_link'),
    ('/odometry/filtered', Odometry, 25.0, 35.0, 'odom'),
    ('/camera/color/image_raw', Image, 20.0, 35.0, 'camera_color_optical_frame'),
    ('/camera/depth/image_raw', Image, 20.0, 35.0, 'camera_color_optical_frame'),
    ('/camera/color/camera_info', CameraInfo, 20.0, 35.0, None),
    ('/camera/depth_registered/points', PointCloud2, 5.0, 35.0, None),
]
SCAN_ANGLE = math.radians(110.0)   # ±110°
SCAN_BEAMS = 248
WHEELS = {'front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel'}


class Checker(Node):
    def __init__(self):
        super().__init__('limo_topic_checker')
        self.count = {}
        self.first = {}
        self.last = {}
        self.frame = {}
        self.scan = None
        self.edges = {}   # child -> parent
        self.static_children = set()
        reliable = QoSProfile(depth=10)
        for topic, typ, *_ in EXPECT:
            qos = qos_profile_sensor_data if typ in (LaserScan, Image, PointCloud2) else reliable
            self.create_subscription(typ, topic, lambda m, t=topic: self.cb(t, m), qos)
        self.create_subscription(TFMessage, '/tf', lambda m: self.tf(m, False), QoSProfile(depth=100))
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self.tf(m, True), static_qos)
        self.joint_names = set()
        self.create_subscription(JointState, '/joint_states', self.js, QoSProfile(depth=10))
        # LIMO 바퀴 관절은 /limo/joint_states (팔의 /joint_states 와 안 겹치게, launch namespace limo)
        self.limo_joints = set()
        self.create_subscription(JointState, '/limo/joint_states', lambda m: self.limo_joints.update(m.name), QoSProfile(depth=10))
        self.arm_status = []
        self.create_subscription(String, '/ts/arm/status', lambda m: self.arm_status.append(time.monotonic()), QoSProfile(depth=10))

    def cb(self, topic, msg):
        now = time.monotonic()
        self.count[topic] = self.count.get(topic, 0) + 1
        self.first.setdefault(topic, now)
        self.last[topic] = now
        self.frame[topic] = msg.header.frame_id
        if topic == '/scan':
            self.scan = msg

    def tf(self, msg, static):
        for t in msg.transforms:
            self.edges[t.child_frame_id.lstrip('/')] = t.header.frame_id.lstrip('/')
            if static:
                self.static_children.add(t.child_frame_id.lstrip('/'))

    def js(self, msg):
        self.joint_names.update(msg.name)

    def root_of(self, f):
        seen = set()
        while f in self.edges and f not in seen:
            seen.add(f)
            f = self.edges[f]
        return f


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    dur = float(args[0]) if args else 10.0
    rclpy.init()
    n = Checker()
    end = time.monotonic() + dur
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    fails = 0
    print(f'== 토픽 ({dur:.0f} s)')
    no_cam = '--no-camera' in sys.argv
    for topic, _typ, lo, hi, frame in EXPECT:
        if no_cam and topic.startswith('/camera'):
            continue
        c = n.count.get(topic, 0)
        hz = (c - 1) / (n.last[topic] - n.first[topic]) if c > 1 and n.last[topic] > n.first[topic] else 0.0
        ok = lo <= hz <= hi and (frame is None or n.frame.get(topic) == frame)
        fails += not ok
        print(f'{"PASS" if ok else "FAIL"} {topic:34s} {hz:6.1f} Hz (기대 {lo:g}~{hi:g})  frame={n.frame.get(topic)!r}'
              + ('' if frame is None else f' (기대 {frame!r})'))
    s = n.scan
    if s is not None:
        beams = len(s.ranges)
        ok = abs(s.angle_min + SCAN_ANGLE) < 0.02 and abs(s.angle_max - SCAN_ANGLE) < 0.02 and abs(beams - SCAN_BEAMS) <= 3
        fails += not ok
        zeros = sum(1 for r in s.ranges if r == 0.0)
        infs = sum(1 for r in s.ranges if math.isinf(r))
        print(f'{"PASS" if ok else "FAIL"} /scan 각도 {math.degrees(s.angle_min):.1f}~{math.degrees(s.angle_max):.1f}° '
              f'빔 {beams} (기대 ±110°, {SCAN_BEAMS}) range {s.range_min:g}~{s.range_max:g}, 0.0 빔 {zeros}, inf 빔 {infs}')
    else:
        fails += 1
        print('FAIL /scan 못 받음')
    print('== TF 나무')
    need = ['base_link', 'laser_link', 'imu_link', 'camera_link'] + ([] if no_cam else ['camera_color_optical_frame'])
    if '--arm' in sys.argv:
        need += ['link1', 'end_effector_link']
    for f in need:
        r = n.root_of(f) if f in n.edges or f == 'odom' else None
        ok = r == 'odom'
        fails += not ok
        print(f'{"PASS" if ok else "FAIL"} {f:28s} 뿌리 = {r}')
    roots = sorted({n.root_of(f) for f in n.edges})
    print(f'뿌리 프레임 {len(roots)}개: {roots}  (1개 = odom 이어야 한 나무)')
    ok = WHEELS <= n.limo_joints
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"} /limo/joint_states 바퀴 관절 {sorted(n.limo_joints & WHEELS)}')
    ok = not (WHEELS & n.joint_names)
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"} /joint_states 에 바퀴 관절 없음 (팔 것과 안 섞임){"" if ok else ": " + str(sorted(WHEELS & n.joint_names))}')
    if '--arm' in sys.argv:
        print(f'/joint_states 관절: {sorted(n.joint_names)}')
        ok = {'joint1', 'joint5'} <= n.joint_names
        fails += not ok
        print(f'{"PASS" if ok else "FAIL"} 팔 /joint_states 보임 (joint1..5)')
        t = n.arm_status
        hz = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
        ok = hz >= 2.0
        fails += not ok
        print(f'{"PASS" if ok else "FAIL"} 팔 데몬 /ts/arm/status {hz:.1f} Hz (기대 약 5, 2 넘게) — 같은 도메인·발견 범위로 팔이 보이는지')
    print('결과:', 'PASS' if fails == 0 else f'FAIL {fails}개')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
