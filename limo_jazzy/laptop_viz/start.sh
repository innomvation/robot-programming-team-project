#!/usr/bin/env bash
# Docker 컨테이너 안의 Jazzy RViz 로 LIMO 를 보고 Goal Pose 보내기. 호스트(Humble)는 건드리지 않는다.
#   bash start.sh              # 자동 발견 (같은 와이파이)
#   bash start.sh <LIMO_IP>    # 토픽이 안 보일 때: LIMO 와이파이 IP 로 직접 연결
#   SOFTWARE_GL=1 bash start.sh   # GPU 없이/그래픽 오류 시 소프트웨어 렌더링
D=$(cd "$(dirname "$0")" && pwd)
DOMAIN=${ROS_DOMAIN_ID:-53}
ARGS=(-e ROS_DOMAIN_ID=$DOMAIN -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET)
if [ -n "$1" ]; then   # IP 를 주면 멀티캐스트 없이 직접 연결 + maxInitialPeersRange 64 XML
  ARGS+=(-e ROS_STATIC_PEERS="$1" -e FASTRTPS_DEFAULT_PROFILES_FILE=/viz/fastdds_peers.xml)
fi
[ -n "$SOFTWARE_GL" ] && ARGS+=(-e LIBGL_ALWAYS_SOFTWARE=1)
[ -e /dev/dri ] && ARGS+=(--device /dev/dri)           # Intel/AMD GPU 가속 (없으면 생략)
xhost +local: >/dev/null 2>&1 || echo "화면 권한: 'xhost +local:' 가 안 되면 sudo apt install x11-xserver-utils"   # 컨테이너가 내 화면에 창을 띄우게 허용
echo "도메인 $DOMAIN, fastrtps, SUBNET, 고정 피어: ${1:-없음}"
exec docker run --rm --net=host --ipc=host -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$D":/viz:ro "${ARGS[@]}" limo-viz-jazzy \
  bash -c 'source /opt/ros/jazzy/setup.bash; export AMENT_PREFIX_PATH=/viz/prefix:$AMENT_PREFIX_PATH; rviz2 -d /viz/limo_nav2.rviz'
