#!/usr/bin/env bash
# 11/18 새 시나리오 (자리 세팅: 접시·컵·숟가락·젓가락 x 1~2자리, 식탁 2개 중 하나) 를 Webots 창으로 실행한다.
#   월드: scripts/gen_scenario_world.py (config/environment.yaml `scenario:`), 실행: controllers/scenario_runner.
# usage: bash scripts/run_scenario.sh                      기본 = 1번 식탁, 2명, seat_first (설정 파일)
#   SCEN_ORDER_TEXT="1번 테이블 1명"  주문 문장 (식탁 번호, 인원). SCEN_TABLE=2 SCEN_PEOPLE=1 로 따로 줘도 됨
#   SCEN_ORDER=item_first        순서 (seat_first = 한 사람씩 / item_first = 같은 물건 먼저)
#   SCEN_WAIT_ORDER=1            /ts/order 를 기다렸다 시작 (BT 쪽 order.py 1 2 로 주문)
#   SCEN_TASKS="cup:1"           그중 일부만 (물건:자리)
#   SCEN_TOPSHOT=out.png         시작 때 위에서 본 캡처, SCEN_SHOT_ONLY=1 이면 캡처만
#   SCEN_MOVIE=out.mp4           1280x720 녹화 (SCEN_MOVIE_ACCEL 배속)
#   SCEN_RESULT=result.txt       판정 결과
#   WEBOTS_PORT (기본 1240), ROS_DOMAIN_ID (기본 90), DISPLAY (기본 :1)
# Webots 창과 실행기는 끝나도 그대로 둔다 (닫으려면 출력된 PID 로 kill).
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
OUT=${SCEN_OUT:-/tmp/scenario_$$}; mkdir -p "$OUT"
for setup in /opt/ros/jazzy/setup.bash "$HOME/webots_ros2_ws/install/setup.bash" "$HOME/limo_ws/install/setup.bash"; do
  source "$setup" || { echo "FAIL: $setup"; exit 1; }
done
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90} WEBOTS_PORT=${WEBOTS_PORT:-1240} DISPLAY=${DISPLAY:-:1}
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_GUI=1 WEBOTS_MODE=realtime
python3 "$PKG/scripts/scenario_layout.py" check > "$OUT/plan.txt" || { cat "$OUT/plan.txt"; echo "FAIL: plan"; exit 1; }
export WEBOTS_WORLD=$(python3 "$PKG/scripts/gen_scenario_world.py") || exit 1
echo "world: $WEBOTS_WORLD  logs: $OUT  port: $WEBOTS_PORT  domain: $ROS_DOMAIN_ID"
setsid ros2 launch "$PKG/launch/scenario_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 8
setsid "$WEBOTS_HOME/webots-controller" --port=$WEBOTS_PORT --robot-name=scenario_sup \
  "$PKG/controllers/scenario_runner/scenario_runner.py" > "$OUT/runner.log" 2>&1 & RPID=$!
echo "launch PID $LPID (process group), runner PID $RPID"
echo "$LPID $RPID" > "$OUT/pids"
