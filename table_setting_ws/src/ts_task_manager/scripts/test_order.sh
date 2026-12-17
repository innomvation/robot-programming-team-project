#!/usr/bin/env bash
# 주문 글의 물건 이름 시험 (test_order.py). 다른 시험과 섞이지 않게 도메인 79. 약 30초.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79} MOCK_TIME=${MOCK_TIME:-0.15}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/test_order.py"
