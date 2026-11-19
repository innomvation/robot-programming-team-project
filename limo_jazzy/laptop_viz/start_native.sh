#!/usr/bin/env bash
# 같은 와이파이의 노트북에서 LIMO 를 RViz 로 보고 Goal Pose 보내기.
#   bash start_native.sh              # 자동 발견 (같은 와이파이)
#   bash start_native.sh <LIMO_IP>    # 토픽이 안 보일 때: LIMO 와이파이 IP 로 직접 연결
D=$(cd "$(dirname "$0")" && pwd)
source "$D/env.sh" "$1"
cd "$D"
echo "도메인 $ROS_DOMAIN_ID, RMW $RMW_IMPLEMENTATION, 발견 범위 $ROS_AUTOMATIC_DISCOVERY_RANGE, 고정 피어: ${ROS_STATIC_PEERS:-없음}"
echo "같은 설정으로 터미널 명령:  source $D/env.sh ${1:-} && ros2 topic list"
exec rviz2 -d "$D/limo_nav2.rviz"
