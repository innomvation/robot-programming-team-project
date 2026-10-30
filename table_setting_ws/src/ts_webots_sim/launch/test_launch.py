import os
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
# Paths are relative to this package folder (table_setting_ws/src/ts_webots_sim)
S = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
def generate_launch_description():
    webots = WebotsLauncher(world=os.path.join(S, 'worlds', os.environ.get('WEBOTS_WORLD', 'limo_omx_test.wbt')), mode=os.environ.get('WEBOTS_MODE', 'realtime'), ros2_supervisor=True,
                           gui=os.environ.get('WEBOTS_GUI', '1') == '1')
    driver = WebotsController(robot_name='LIMO', parameters=[{'robot_description': os.path.join(S, 'resource', 'limo_omx.urdf'), 'use_sim_time': True, 'set_robot_state_publisher': True}, os.path.join(S, 'resource', 'ros2control.yaml')])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[{'robot_description': '<robot name=""><link name=""/></robot>'}])
    sp = [Node(package='controller_manager', executable='spawner', output='screen', arguments=['joint_state_broadcaster', 'diffdrive_controller', 'arm_controller', 'gripper_controller', '--controller-manager-timeout', '50'])]
    return LaunchDescription([webots, webots._supervisor, rsp, driver, WaitForControllerConnection(target_driver=driver, nodes_to_start=sp)])
