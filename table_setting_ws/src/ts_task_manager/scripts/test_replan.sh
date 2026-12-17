#!/usr/bin/env bash
# 리플랜 시험. 가짜 서버로 시나리오를 차례로 돌리고 로그로 판정한다 (리플랜 묶음 약 10분 + 정지 보장 묶음 약 6분).
# 사용: test_replan.sh [시나리오 이름 ...]   예: test_replan.sh 2_bad_pose 4_empty
#       이름을 주지 않으면 마지막에 test_safety.sh 전체도 돌린다 (리플랜 뒤에도 정지 보장이 그대로인지). 건너뛰려면 SKIP_SAFETY=1
# 로그: $TS_TEST_DIR/replan/<시나리오>/ (기본 /tmp/ts_bt_tests). 다른 ROS 와 섞이지 않게 도메인 77.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} MOCK_TIME=${MOCK_TIME:-0.15}
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
python3 -u "$HERE/bt_test_cases.py" replan "$@"; rc=$?
if [ $# -eq 0 ] && [ -z "$SKIP_SAFETY" ]; then
  echo; echo "== 9c 정지 보장 시험 (test_safety.sh) =="
  python3 -u "$HERE/bt_test_cases.py" safety || rc=1
fi
exit $rc
