#!/usr/bin/env bash
# PPA 재설계 시험 (11/19). 가짜 서버로 새 트리의 Fallback·Reactive 가지를 차례로 돌리고 로그로 판정한다. 약 5분.
# 사용: test_ppa.sh [시나리오 이름 ...]   예: test_ppa.sh p1_nav_stall p4_drop
# 로그: $TS_TEST_DIR/ppa/<시나리오>/ (기본 /tmp/ts_bt_tests). 어느 가지가 실행됐는지는 각 시나리오 아래 "· 가지[…]" 줄로 보인다.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} MOCK_TIME=${MOCK_TIME:-0.15}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
exec python3 -u "$HERE/bt_test_cases.py" ppa "$@"
