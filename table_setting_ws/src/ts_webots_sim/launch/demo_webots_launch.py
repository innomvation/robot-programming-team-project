"""[시뮬 전용] Webots 실행기 시연: Webots + Ros2Supervisor(/clock) + robot_state_publisher. LIMO 드라이버는 demo_driver_launch.py 로 따로
(에피소드마다 다시 켜서 odom 을 0 에서 시작: 실물에서 출발 자리에 둔 뒤 베이스 드라이버를 다시 켜는 것과 같음)."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
S = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))


def generate_launch_description():
    webots = WebotsLauncher(world=os.path.join(S, 'worlds', 'generated', 'limo_demo_runner.wbt'), mode='realtime', ros2_supervisor=True)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': '<robot name=""><link name=""/></robot>', 'use_sim_time': True}])
    return LaunchDescription([webots, webots._supervisor, rsp])
