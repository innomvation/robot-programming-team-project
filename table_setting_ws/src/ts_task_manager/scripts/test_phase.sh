#!/usr/bin/env bash
# /ts/phase 단계 순서 + 실물 실행 스크립트가 흉내 서버를 안 켜는지 시험 (test_phase.py). 다른 ROS 와 섞이지 않게 도메인 77. 약 40초.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} MOCK_TIME=${MOCK_TIME:-0.15}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/test_phase.py"
