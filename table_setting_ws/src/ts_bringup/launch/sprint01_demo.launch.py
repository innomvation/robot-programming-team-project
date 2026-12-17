"""Sprint 01 데모 (11/2) 진입점.

Webots(LIMO)와 Gazebo(OMX 팔)는 각자 /clock을 내보내서 한 번에 켜지 않는다.
part 인자로 둘 중 하나를 고른다.

  ros2 launch ts_bringup sprint01_demo.launch.py part:=world   # 식당 맵 + SLAM + 의자·식탁 인식
  ros2 launch ts_bringup sprint01_demo.launch.py part:=arm     # 젓가락 집어 식탁에 놓기
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration

from ts_bringup.launch_utils import include_if_exists


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('part', default_value='world', choices=['world', 'arm'],
                              description='world: LIMO 월드 쪽, arm: OMX 팔 쪽'),
        DeclareLaunchArgument('webots_world', default_value='', description='part:=world 일 때 Webots 월드 파일 (절대 경로)'),

        include_if_exists('ts_bringup', 'sim_world.launch.py', {'slam': 'true'},
                          condition=IfCondition(EqualsSubstitution(LaunchConfiguration('part'), 'world'))),
        include_if_exists('ts_bringup', 'sim_arm.launch.py',
                          condition=IfCondition(EqualsSubstitution(LaunchConfiguration('part'), 'arm'))),
    ])
