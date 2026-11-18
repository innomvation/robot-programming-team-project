"""앱 전용 rosbridge (LIMO 에서 실행). 허용 목록에 있는 토픽만 열고, 서비스·액션은 모두 막는다.

  ros2 launch rosbridge_app.launch.py            # 포트 9093
  ros2 launch rosbridge_app.launch.py port:=9094

Jazzy 포팅 뒤에는 센서와 같은 통신 설정(ROS_DOMAIN_ID=0, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST,
FASTDDS_BUILTIN_TRANSPORTS=UDPv4, rmw_fastrtps_cpp)의 컨테이너 안에서 띄운다 (어느 컨테이너인지는 포팅 쪽과 정함).
웹소켓은 TCP 라 DDS 발견 범위(LOCALHOST)와 상관없이 휴대폰에서 붙을 수 있다.

- 앱이 보낼 수 있는 것(pub): /ts/order, /ts/demo/stop
- 앱이 받을 수 있는 것(sub): /ts/demo/status, /ts/say, /ts/demo/scene, /odometry/filtered, /scan
- rosbridge 는 비밀번호가 없다. 그래서 같은 와이파이에 있는 누구나 이 포트로 위 토픽은 보낼 수 있다.
  대신 바퀴·팔 토픽(/cmd_vel, /ts/arm/* 등)은 이 포트로는 절대 열리지 않는다.
- Jazzy rosbridge 는 보내기(topics_pub_glob)·받기(topics_sub_glob)를 따로 막을 수 있다. 이때 옛 설정 topics_glob 을
  같이 주면 두 목록에 합쳐져 버리므로(앱이 /ts/order 를 엿듣게 됨) 비워 둔다.
  Humble rosbridge 는 topics_glob 만 알므로, ROS_DISTRO=humble 이면 네 토픽을 topics_glob 하나로 연다
  (보내기·받기 구분은 없지만 네 개 밖은 막힘).
- 서비스·액션은 아무것과도 맞지 않는 이름 하나만 허용해 전부 막는다. 빈 목록 '[]' 은 판에 따라 "검사 안 함"으로
  취급될 수 있어 쓰지 않는다 (데스크탑 Jazzy 에서 '[]' 로 두었더니 서비스 호출이 통과했다).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PUB = ['/ts/order', '/ts/demo/stop']
SUB = ['/ts/demo/status', '/ts/say', '/ts/demo/scene', '/odometry/filtered', '/scan']   # 뒤 셋은 지도 화면용 (앱이 0.2~0.5 초 간격으로만 받음)


def glob(lst):
    return '[' + ', '.join("'%s'" % t for t in lst) + ']'


NOTHING = "['/ts/app_denied_all']"   # 어떤 서비스·액션과도 안 맞는 이름


def generate_launch_description():
    port = LaunchConfiguration('port')
    if os.environ.get('ROS_DISTRO') == 'humble':
        topics = {'topics_glob': glob(PUB + SUB)}
    else:
        topics = {'topics_glob': '', 'topics_pub_glob': glob(PUB), 'topics_sub_glob': glob(SUB)}
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='9093'),
        Node(
            package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_app',
            parameters=[{
                'port': port,
                **topics,
                'services_glob': NOTHING,
                'actions_glob': NOTHING,
            }],
            output='screen',
        ),
    ])
