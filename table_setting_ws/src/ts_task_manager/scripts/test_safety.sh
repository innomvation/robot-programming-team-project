#!/usr/bin/env bash
# 정지 보장 시험 (PR #45 송우주 리뷰 1·2번). 가짜 서버로 9개 시나리오를 차례로 돌리고 로그로 판정한다. 약 6분.
# 사용: test_safety.sh [시나리오 이름 ...]   예: test_safety.sh 3_ignore_cancel 4_arm_missing
# 로그: $TS_TEST_DIR/safety/<시나리오>/ (기본 /tmp/ts_bt_tests). 다른 ROS 와 섞이지 않게 도메인 77.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} MOCK_TIME=${MOCK_TIME:-0.15}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/bt_test_cases.py" safety "$@"
