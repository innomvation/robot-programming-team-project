"""[시뮬 전용] Webots LIMO 드라이버 (webots_ros2_driver + limo_sensors + ros2_control) 와 컨트롤러. demo_webots_launch.py 뒤에 띄움.
에피소드마다 끄고 다시 켜면 limo_sensors 의 /odom 이 (0, 0, 0°) 에서 다시 시작한다."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
S = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))


def generate_launch_description():
    driver = WebotsController(robot_name='LIMO', port=os.environ.get('TS_WEBOTS_PORT', '1234'), parameters=[{'robot_description': os.path.join(S, 'resource', 'limo_omx.urdf'), 'use_sim_time': True,
                                                              'set_robot_state_publisher': True}, os.path.join(S, 'resource', 'ros2control.yaml')])
    sp = [Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', 'diffdrive_controller', 'arm_controller', 'gripper_controller', '--controller-manager-timeout', '50'])]
    return LaunchDescription([driver, WaitForControllerConnection(target_driver=driver, nodes_to_start=sp)])
