import os
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
S = "/tmp/claude-1000/-home-hyeokshin-kwon/e70d5e1d-2d31-4ed0-889a-b2eeaaf4c76f/scratchpad/webots_omx_spike"
def generate_launch_description():
    webots = WebotsLauncher(world=os.path.join(S, 'worlds', 'limo_omx_test.wbt'), mode='fast', ros2_supervisor=True, gui=False)
    driver = WebotsController(robot_name='LIMO', parameters=[{'robot_description': os.path.join(S, 'cfg', 'limo_omx.urdf'), 'use_sim_time': True, 'set_robot_state_publisher': True}, os.path.join(S, 'cfg', 'ros2control.yaml')])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[{'robot_description': '<robot name=""><link name=""/></robot>'}])
    sp = [Node(package='controller_manager', executable='spawner', output='screen', arguments=['joint_state_broadcaster', 'diffdrive_controller', 'arm_controller', 'gripper_controller', '--controller-manager-timeout', '50'])]
    return LaunchDescription([webots, webots._supervisor, rsp, driver, WaitForControllerConnection(target_driver=driver, nodes_to_start=sp)])
