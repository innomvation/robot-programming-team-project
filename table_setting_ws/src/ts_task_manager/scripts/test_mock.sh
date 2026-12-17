#!/usr/bin/env bash
# 가짜 서버로 BT 전체 흐름 시험. 사용: test_mock.sh [TABLE SEATS]   (MOCK_* 환경 변수는 mock_servers.py 참고)
# 결과: MISSION_DONE 줄을 출력하고, 로그는 $LOG_DIR (기본 /tmp/ts_bt_test) 에 남긴다. 다른 ROS 와 섞이지 않게 도메인 77.
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
LOG_DIR=${LOG_DIR:-/tmp/ts_bt_test}; mkdir -p "$LOG_DIR"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} MOCK_TIME=${MOCK_TIME:-0.15} TS_LOG_DIR=${TS_LOG_DIR:-$LOG_DIR/runs}   # 결과 기록도 시험 폴더에
export TS_FURNITURE=places   # 가구 지도·가구 찾기 서버 없이 places.yaml 서는 자리 (흉내 서버 시험)
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"
python3 -u "$HERE/mock_servers.py" > "$LOG_DIR/mock.log" 2>&1 & MOCK=$!
bash "$HERE/run_bt.sh" > "$LOG_DIR/bt.log" 2>&1 & BT=$!
trap 'kill $MOCK $BT 2>/dev/null; wait 2>/dev/null' EXIT
sleep 3
python3 "$HERE/order.py" ${1:-1} ${2:-2} || exit 1
for _ in $(seq 1 ${TEST_TIMEOUT:-120}); do
  grep -q MISSION_DONE "$LOG_DIR/bt.log" && break
  kill -0 $BT 2>/dev/null || { echo "BT가 죽었습니다:"; tail -20 "$LOG_DIR/bt.log"; exit 1; }
  sleep 1
done
grep -E "주문|작업|찾음|집음|맞추기 완료|실패|포기|완료 확인|팔 |이동: home|MISSION_DONE" "$LOG_DIR/bt.log" | sed -E 's/^\[[A-Z]+\] \[[0-9.]+\] \[[a-z_]+\]: //'
grep -q MISSION_DONE "$LOG_DIR/bt.log" || { echo "시간 안에 안 끝남"; exit 1; }
# 스피커 안내: 가짜 서버가 받아 적은 /ts/say 문장 (주문 확인·시작은 한 번씩이어야 한다)
sleep 0.5; echo "-- /ts/say --"; sed -nE 's/.*SAY t=[0-9.]+ //p' "$LOG_DIR/mock.log"
for k in "주문을 확인했습니다" "세팅을 시작합니다"; do
  n=$(grep -c "SAY t=.*$k" "$LOG_DIR/mock.log"); [ "$n" = 1 ] || { echo "안내 \"$k\" 가 ${n}번 (1번이어야 함)"; exit 1; }
done
