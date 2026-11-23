"""앱 전용 rosbridge 9093 (ts_apps 컨테이너에서 실행). 허용 목록에 있는 토픽만 열고, 서비스·액션은 모두 막는다.

  bash limo_jazzy/docker/limo_jazzy.sh app-bridge-up      # 보통은 이것으로 (boot 에도 들어 있음)
  ros2 launch /opt/ts_apps/rosbridge_app.launch.py port:=9093

휴대폰 리모컨 앱(feature/limo-remote-app, app/limo_remote/)이 붙는 곳. 토픽·JSON 형식은 앱 README 가 기준.
9091(센서 컨테이너, 모든 토픽)은 개발용(RViz·데스크탑 디버그)으로만 쓰고, 앱은 여기만 쓴다.

ts_apps 는 센서와 같은 통신 설정(ROS_DOMAIN_ID=TS_ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET(임시, 문서 9-5),
FASTDDS_BUILTIN_TRANSPORTS=UDPv4, rmw_fastrtps_cpp)이라 /odometry/filtered·/scan 이 그대로 보인다.
웹소켓은 TCP 라 DDS 발견 범위와 상관없이 휴대폰에서 붙을 수 있다.

- 허용 목록은 rosbridge_app.yaml 하나가 기준 (보내기 /ts/order·/ts/demo/stop·/ts/demo/assign·/ts/nav/goal·/ts/fetch 등, 받기 상태·말·지도·
  자세·라이다·RViz 마커·/plan·팔 물건 마커·/ts/localizer/map_to_odom·/ts/nav/goal/status·/ts/fetch/status 등). limo_jazzy.sh app-bridge-up 은
  이 yaml 을 --params-file 로 직접 쓴다.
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

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
YAML = os.path.join(HERE, 'rosbridge_app.yaml')   # 허용 목록은 이 yaml 하나가 기준 (limo_jazzy.sh app-bridge-up 도 같은 파일)


def generate_launch_description():
    port = LaunchConfiguration('port')
    with open(YAML) as f:
        p = dict(yaml.safe_load(f)['/**']['ros__parameters'])
    p.pop('port', None)
    if os.environ.get('ROS_DISTRO') == 'humble':     # Humble rosbridge 는 topics_glob 만 안다 (보내기·받기 구분 없음)
        lst = lambda s_: [t.strip(" '") for t in s_.strip('[]').split(',') if t.strip()]   # noqa: E731
        p = {'topics_glob': '[' + ', '.join("'%s'" % t for t in lst(p['topics_pub_glob']) + lst(p['topics_sub_glob'])) + ']',
             'services_glob': p['services_glob'], 'actions_glob': p['actions_glob']}
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='9093'),
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_app',
             parameters=[{'port': port, **p}], output='screen'),
    ])
