#!/usr/bin/env bash
# BT + 진짜 팔 다리 + 가짜 팔 (진짜 팔 JSON 약속) 시험 (test_bridge.py). 다른 시험과 섞이지 않게 도메인 78. 약 2분.
# 사용: test_bridge.sh [one_item alarm_pick busy_wait pick_skip arm_off]
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/test_bridge.py" "$@"
