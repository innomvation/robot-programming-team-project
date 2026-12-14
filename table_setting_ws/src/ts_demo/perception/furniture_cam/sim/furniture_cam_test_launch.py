"""[시뮬 시험 전용] furniture_cam 시험 월드 + LIMO 드라이버 (같은 카메라 플러그인 limo_sensors) 를 시연과 다른 Webots 포트로 띄운다.
ROS_DOMAIN_ID 는 부르는 쪽에서 정한다 (시연 77 과 다르게, 예 78). 인자: layout:=0|1 port:=1271 gui:=false"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection

D = os.path.dirname(os.path.realpath(__file__))
SIM = os.path.abspath(os.path.join(D, '..', '..', '..', '..', 'ts_webots_sim'))


def setup(ctx):
    layout = ctx.launch_configurations['layout']
    port = ctx.launch_configurations['port']
    gui = ctx.launch_configurations['gui'].lower() == 'true'
    webots = WebotsLauncher(world=os.path.join(D, 'worlds', f'furniture_cam_test_{layout}.wbt'), mode='realtime',
                            ros2_supervisor=True, port=port, gui=gui)
    driver = WebotsController(robot_name='LIMO', port=port,
                              parameters=[{'robot_description': os.path.join(SIM, 'resource', 'limo_omx.urdf'), 'use_sim_time': True,
                                           'set_robot_state_publisher': True}, os.path.join(SIM, 'resource', 'ros2control.yaml')])
    sp = [Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', 'diffdrive_controller', '--controller-manager-timeout', '50'])]
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': '<robot name=""><link name=""/></robot>', 'use_sim_time': True}])
    return [webots, webots._supervisor, rsp, driver, WaitForControllerConnection(target_driver=driver, nodes_to_start=sp)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('layout', default_value='0'), DeclareLaunchArgument('port', default_value='1271'),
                              DeclareLaunchArgument('gui', default_value='false'), OpaqueFunction(function=setup)])
