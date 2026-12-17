#!/usr/bin/env bash
# 집기·놓기 서버 규칙 시험 (test_contract.py). 다른 ROS 와 섞이지 않게 도메인 77 (ROS_DOMAIN_ID 로 바꿈). 약 15초.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/test_contract.py"
