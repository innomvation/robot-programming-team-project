#!/usr/bin/env bash
# 가까운 목표 시험 (test_stage.py): 대기 자리 위에서 반대 방향이면 Nav2 없이 제자리 회전, 멀면 예전대로. 도메인 80. 약 1분.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-80} MOCK_TIME=${MOCK_TIME:-0.15}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/test_stage.py"
