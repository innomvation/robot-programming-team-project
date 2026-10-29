"""월드 쪽 시뮬: Webots LIMO + (있으면) 인식 노드.

예:
  ros2 launch ts_bringup sim_world.launch.py
  ros2 launch ts_bringup sim_world.launch.py webots_world:=/절대/경로/restaurant1.wbt slam:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from ts_bringup.launch_utils import include_if_exists


def generate_launch_description():
    world = LaunchConfiguration('webots_world')
    drive = LaunchConfiguration('drive')
    slam = LaunchConfiguration('slam')
    nav = LaunchConfiguration('nav')
    perception = LaunchConfiguration('perception')

    return LaunchDescription([
        DeclareLaunchArgument(
            'webots_world', default_value='',
            description='Webots 월드 파일. 비우면 webots_ros2_limo 기본 월드. 식당 맵은 절대 경로로 준다'),
        DeclareLaunchArgument('drive', default_value='diff', description='diff 또는 mecanum'),
        DeclareLaunchArgument('slam', default_value='false', description='지도 만들기(cartographer)'),
        DeclareLaunchArgument('nav', default_value='false', description='저장된 지도로 Nav2'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='ts_perception이 있으면 같이 실행'),

        # 월드 (유하민): 교수님 webots_ros2_limo
        include_if_exists('webots_ros2_limo', 'robot_launch.py', {
            'world': world, 'drive': drive, 'slam': slam, 'nav': nav,
        }),

        # 인식 (김정후): ts_perception/launch/ts_perception.launch.py 가 생기면 자동 포함
        include_if_exists('ts_perception', 'ts_perception.launch.py',
                          condition=IfCondition(perception)),
    ])
