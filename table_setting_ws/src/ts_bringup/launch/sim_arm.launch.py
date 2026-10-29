"""팔 쪽 시뮬: Gazebo OMX-F + MoveIt 2 + (있으면) 집기 노드.

설치는 docs/setup/omx_sim.md. 예:
  ros2 launch ts_bringup sim_arm.launch.py
  ros2 launch ts_bringup sim_arm.launch.py moveit:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from ts_bringup.launch_utils import include_if_exists


def generate_launch_description():
    moveit = LaunchConfiguration('moveit')
    rviz = LaunchConfiguration('rviz')
    manipulation = LaunchConfiguration('manipulation')

    return LaunchDescription([
        DeclareLaunchArgument('moveit', default_value='true', description='MoveIt 2 같이 실행'),
        DeclareLaunchArgument('rviz', default_value='true', description='MoveIt RViz 창'),
        DeclareLaunchArgument('manipulation', default_value='true',
                              description='ts_manipulation이 있으면 같이 실행'),

        # 팔 (Gazebo)
        # world는 이름을 직접 준다: 위에서 넘어온 다른 'world' 값이 섞이지 않게
        include_if_exists('open_manipulator_bringup', 'omx_f_gazebo.launch.py',
                          {'world': 'empty_world'}),

        # 경로 계획 (MoveIt 2). use_sim=true: Gazebo 시간을 쓴다
        include_if_exists('open_manipulator_moveit_config', 'omx_f_moveit.launch.py',
                          {'use_sim': 'true', 'start_rviz': rviz},
                          condition=IfCondition(moveit)),

        # 집기 (송우주): ts_manipulation/launch/ts_manipulation.launch.py 가 생기면 자동 포함
        include_if_exists('ts_manipulation', 'ts_manipulation.launch.py',
                          condition=IfCondition(manipulation)),
    ])
