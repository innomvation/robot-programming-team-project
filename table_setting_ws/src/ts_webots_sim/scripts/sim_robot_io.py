#!/usr/bin/env python3
"""[시뮬 전용] Webots LIMO 를 실물 LIMO 토픽처럼 보이게 하는 작은 다리 (실행기 demo_runner 는 실물 토픽 그대로 씀).

  /cmd_vel (Twist, 실물 limo_base 입력)      -> /diffdrive_controller/cmd_vel (TwistStamped, Webots ros2_control)
  /odom (limo_sensors.py: 바퀴 + IMU 방향)    -> /odometry/filtered (실물은 robot_localization EKF 출력, 같은 내용으로 다시 냄)
odom->base_link TF 는 limo_sensors.py 가 이미 낸다 (실물 EKF 가 내는 것과 같은 틀). EKF 를 시뮬에서 따로 돌리지 않는 이유:
/odom 이 이미 바퀴 거리 + IMU 방향을 합친 값이라 EKF 가 하는 일(같은 두 입력 합치기)과 같다.
"""
import os
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    n = rclpy.create_node('ts_sim_robot_io', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    vel = n.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
    odo = n.create_publisher(Odometry, '/odometry/filtered', 10)
    last = {'t': None}

    def on_vel(m):
        s = TwistStamped()
        s.header.stamp = n.get_clock().now().to_msg()
        s.header.frame_id = 'base_link'
        s.twist = m
        vel.publish(s)
        last['t'] = n.get_clock().now()

    n.create_subscription(Twist, '/cmd_vel', on_vel, 10)
    dly = float(os.environ.get('SIM_ODOM_DELAY', 0.065))      # 12/12 실물: odom 이 지금보다 0.065 s 늦음 (stamp 는 그대로). 0 이면 끔

    def on_odom(m):
        if dly <= 0:
            odo.publish(m); return
        box = {}

        def fire():
            n.destroy_timer(box['t']); odo.publish(m)      # 12/15 하민: cancel 만 하면 타이머가 쌓여 갈수록 느려짐 (5 분에 CPU 98 %, 위치·바퀴 명령이 늦음)
        box['t'] = n.create_timer(dly, fire)
    n.create_subscription(Odometry, '/odom', on_odom, 10)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
