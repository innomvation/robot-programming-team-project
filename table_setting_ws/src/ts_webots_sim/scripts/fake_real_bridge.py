#!/usr/bin/env python3
"""TEST ONLY: make the Webots sim answer like the real robot, so ROBOT_MODE=real code runs end-to-end in the sim.

  /cmd_vel (Twist)                          -> /diffdrive_controller/cmd_vel (TwistStamped)
  GripperCommand action /gripper_controller/gripper_cmd -> /gripper_controller/commands [p, -p]  (omx_f variant)
  /fake_arm/joint_trajectory (6-joint arm_controller of omx_f_follower_ai, RIO_ARM_TOPIC=/fake_arm/joint_trajectory)
      joint1..5 -> /arm_controller/joint_trajectory, gripper_joint_1 -> /gripper_controller/commands [p, -p]
Odom: the sim already publishes /odom (limo_sensors.py: wheel encoders + IMU heading), used as the real /odom.
Started by check_two_seats.sh when FAKE_REAL=1. Logs every forwarded command.
"""
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


class Bridge:
    def __init__(self):
        self.n = rclpy.create_node('fake_real_bridge')
        self.vel = self.n.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
        self.grip = self.n.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.arm = self.n.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.n.create_subscription(Twist, '/cmd_vel', self.on_vel, 10)
        self.n.create_subscription(JointTrajectory, '/fake_arm/joint_trajectory', self.on_arm6, 10)
        ActionServer(self.n, GripperCommand, '/gripper_controller/gripper_cmd', self.on_grip)
        self.nvel = 0
        self.last = 0.0

    def on_vel(self, m):
        s = TwistStamped()
        s.twist = m
        self.vel.publish(s)
        self.nvel += 1
        if time.time() - self.last > 2.0:
            self.n.get_logger().info('cmd_vel -> TwistStamped (%d msgs so far) vx=%.3f wz=%.3f' % (self.nvel, m.linear.x, m.angular.z))
            self.last = time.time()

    def send_grip(self, p):
        for _ in range(3):
            self.grip.publish(Float64MultiArray(data=[p, -p]))
            time.sleep(0.1)

    def on_grip(self, gh):
        p = gh.request.command.position
        self.n.get_logger().info('GripperCommand position=%.3f max_effort=%.1f -> [%.3f, %.3f]' % (
            p, gh.request.command.max_effort, p, -p))
        self.send_grip(p)
        time.sleep(1.0)
        gh.succeed()
        r = GripperCommand.Result()
        r.position, r.reached_goal = p, True
        return r

    def on_arm6(self, m):
        idx = {n: i for i, n in enumerate(m.joint_names)}
        pt = m.points[-1]
        if all(j in idx for j in ARM):
            out = JointTrajectory()
            out.joint_names = ARM
            p = type(pt)()
            p.positions = [pt.positions[idx[j]] for j in ARM]
            p.time_from_start = pt.time_from_start
            out.points = [p]
            self.arm.publish(out)
            self.n.get_logger().info('arm6 -> arm [%s]' % ', '.join('%.3f' % v for v in p.positions))
        if 'gripper_joint_1' in idx:
            g = pt.positions[idx['gripper_joint_1']]
            self.n.get_logger().info('arm6 gripper_joint_1=%.3f -> [%.3f, %.3f]' % (g, g, -g))
            self.send_grip(g)


def main():
    rclpy.init()
    b = Bridge()
    ex = MultiThreadedExecutor()
    ex.add_node(b.n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
