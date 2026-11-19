# 사용법: source env.sh [LIMO_IP]  -> 이 터미널에서 LIMO(도메인 53)와 ROS 2 명령 (start.sh 와 같은 설정)
_D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-53}                 # LIMO 와 같은 도메인
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp                # LIMO 와 같은 통신 방식
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET               # 같은 와이파이(서브넷) 안에서 자동으로 찾음
unset ROS_LOCALHOST_ONLY FASTDDS_BUILTIN_TRANSPORTS ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE
_IP=${1:-$LIMO_IP}
if [ -n "$_IP" ]; then                                    # IP 를 주면 멀티캐스트 없이 직접 연결
  export ROS_STATIC_PEERS="$_IP"
  export FASTRTPS_DEFAULT_PROFILES_FILE="$_D/fastdds_peers.xml"
fi
export AMENT_PREFIX_PATH="$_D/prefix:$AMENT_PREFIX_PATH"  # 로봇 3D 모델(메시) 위치
ros2 daemon stop >/dev/null 2>&1                          # 예전 설정의 데몬 정리
