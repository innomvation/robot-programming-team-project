"""Gazebo: LIMO 크기 받침대 + OMX-F 팔 (Sprint 01 "집기 → 이동 → 놓기" 데모용).

  ros2 launch ts_sim mobile_omx_gazebo.launch.py
  ros2 run ts_sim drive --ros-args -p mode:=turn -p value:=1.5708   # 제자리 90도 회전
  ros2 run ts_sim drive --ros-args -p mode:=forward -p value:=1.0   # 1m 직진

팔 컨트롤러 이름(arm_controller, gripper_controller)은 OMX 공식 launch와 같아서
MoveIt(omx_f_moveit.launch.py use_sim:=true)을 그대로 붙일 수 있다.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    ts_sim = get_package_share_directory('ts_sim')
    omx_desc = get_package_share_directory('open_manipulator_description')

    robot_desc = xacro.process_file(
        os.path.join(ts_sim, 'urdf', 'ts_mobile_omx.urdf.xacro'),
        mappings={'use_sim': 'true'}).toprettyxml(indent='  ')

    # 메시(package://open_manipulator_description/...)를 Gazebo가 찾을 수 있게
    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.join(ts_sim, 'worlds'), ':' + str(Path(omx_desc).parent.resolve())])

    world = LaunchConfiguration('world')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments=[('gz_args', [world, ' -v 1 -r ', LaunchConfiguration('gz_extra')])])

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', parameters=[{'robot_description': robot_desc, 'use_sim_time': True}])

    # 모델 뿌리(link0)가 받침대 윗면 높이에 오도록 띄운다 (0.045 + 0.12)
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-string', robot_desc, '-name', 'ts_mobile_omx',
                            '-x', '0', '-y', '0', '-z', '0.167', '-allow_renaming', 'true'])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf_mobile_base@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[('/tf_mobile_base', '/tf')])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager'], output='screen')

    jsb = spawner('joint_state_broadcaster')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(ts_sim, 'worlds', 'ts_demo_world.sdf'),
                              description='Gazebo 월드 파일 (절대 경로)'),
        DeclareLaunchArgument('gz_extra', default_value='',
                              description="gz sim 추가 옵션. 창 없이 서버만: gz_extra:=-s"),
        resource_path, gazebo, rsp, spawn, bridge,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb,
                                           on_exit=[spawner('arm_controller'), spawner('gripper_controller')])),
    ])
