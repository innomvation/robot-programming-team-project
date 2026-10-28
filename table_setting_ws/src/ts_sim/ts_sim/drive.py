"""받침대를 정해진 거리만큼 직진하거나 정해진 각도만큼 제자리 회전시키는 간단한 노드.

Sprint 01 데모용: SLAM/Nav2 없이 /odom을 보면서 /cmd_vel을 보낸다. 끝나면 스스로 종료한다.

  ros2 run ts_sim drive --ros-args -p mode:=forward -p value:=1.0    # 1m 앞으로 (음수면 뒤로)
  ros2 run ts_sim drive --ros-args -p mode:=turn -p value:=1.5708    # 왼쪽으로 90도 (음수면 오른쪽)
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Drive(Node):
    def __init__(self):
        super().__init__('ts_drive')
        self.mode = self.declare_parameter('mode', 'forward').value
        self.value = float(self.declare_parameter('value', 0.5).value)
        self.speed = float(self.declare_parameter('speed', 0.15).value)       # m/s
        self.turn_speed = float(self.declare_parameter('turn_speed', 0.3).value)  # rad/s (튜닝 10-28: 0.6→0.3, 제자리 회전 미끄럼 줄이기)
        self.timeout = float(self.declare_parameter('timeout', 30.0).value)    # s
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.start = None
        self.done = False
        # 시간 제한은 벽시계로 잰다 (시뮬 시간은 /clock을 받기 전 0이라 경과 시간이 틀어진다)
        self.t0 = time.monotonic()
        self.create_timer(0.05, self.step)
        self.last = None

    def on_odom(self, msg):
        p = msg.pose.pose
        self.last = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.start is None:
            self.start = self.last

    def progress(self):
        if self.mode == 'forward':
            return math.hypot(self.last[0] - self.start[0], self.last[1] - self.start[1])
        d = self.last[2] - self.start[2]
        return abs(math.atan2(math.sin(d), math.cos(d)))

    def step(self):
        if self.done:
            return
        elapsed = time.monotonic() - self.t0
        if self.start is None:
            if elapsed > 5.0:
                self.finish('no /odom received')
            return
        cmd = Twist()
        remaining = abs(self.value) - self.progress()
        if remaining <= (0.005 if self.mode == 'forward' else 0.01):
            self.finish('reached')
            return
        if elapsed > self.timeout:
            self.finish('timeout')
            return
        sign = 1.0 if self.value >= 0 else -1.0
        if self.mode == 'forward':
            cmd.linear.x = sign * max(0.03, min(self.speed, remaining))       # 끝에서 감속
        else:
            cmd.angular.z = sign * max(0.1, min(self.turn_speed, remaining * 2.0))
        self.pub.publish(cmd)

    def finish(self, why):
        self.pub.publish(Twist())
        self.done = True
        self.get_logger().info(f'{self.mode} {self.value}: {why}')
        raise SystemExit


def main():
    rclpy.init()
    node = Drive()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()
