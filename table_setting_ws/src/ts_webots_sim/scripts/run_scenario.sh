#!/usr/bin/env bash
# 11/18 새 시나리오 (자리 세팅: 접시·컵·숟가락·젓가락 x 1~2자리, 식탁 2개 중 하나) 를 Webots 창으로 실행한다.
#   월드: scripts/gen_scenario_world.py (config/environment.yaml `scenario:`), 실행: controllers/scenario_runner.
# usage: bash scripts/run_scenario.sh                      기본 = 1번 식탁, 1명 (자리 1 에 접시->컵->숟가락->젓가락), seat_first
#   SCEN_ORDER_TEXT="1번 테이블 2명"  주문 문장 (식탁 번호, 인원). SCEN_TABLE=2 SCEN_PEOPLE=2 로 따로 줘도 됨 (2명 = 자리 1 다 차린 뒤 자리 2)
#   SCEN_ORDER=item_first        순서 (seat_first = 한 사람씩 / item_first = 같은 물건 먼저)
#   SCEN_WAIT_ORDER=1            /ts/order 를 기다렸다 시작 (BT 쪽 order.py 1 2 로 주문)
#   SCEN_TASKS="cup:1"           그중 일부만 (물건:자리)
#   SCEN_TOPSHOT=out.png         시작 때 위에서 본 캡처, SCEN_SHOT_ONLY=1 이면 캡처만
#   SCEN_MOVIE=out.mp4           1280x720 녹화 (SCEN_MOVIE_ACCEL 배속)
#   SCEN_RESULT=result.txt       판정 결과 + 시간 표 (TIME 줄)
#   SCEN_VIEW="-2.7,-0.55,3.0,-0.45,-0.55,0"  고정 화면 (눈 x,y,z, 보는 점 x,y,z). 비우면 LIMO 를 따라감
#   SCEN_BRACKET_COLLIDE=0       손목 카메라 브래킷 충돌 모양 끄기 (11/18 추가, 기본 켬. 젓가락 놓기 때 카메라 머리가 식탁에 닿음 → docs/status)
#   SCEN_PLATE_VERTICAL=1        (실물형과 같이) 접시를 테두리 위에서 수직으로 내려가 끼워 집기 + 오목한 접시 모양 (11/18 ④)
#   SCEN_PLATE_DISH=1            오목한 접시 모양만 (비교 시험용)
#   SCEN_LOOK=real               실물 겉모습 월드 (같은 배치, 사진 질감·맞춘 손목 카메라, worlds/generated/scenario_2seat_real.wbt). 손목 원본은 넓게 찍힘 → scripts/real_look/postproc.py 로 바꿔 씀 (docs/status/2026-11-18-real-look.md)
#   SCEN_GRASP=percep            (SCEN_REAL=1 SCEN_LOOK=real 와 같이) 컵·접시·수저를 손목 카메라로 재서 IK 로 집기 (scripts/percep/, SCEN_PERCEP_CAM=sim|real, docs/status/2026-11-18-percep-grasp.md)
#   SCEN_REAL=1                  실물형: 라이다 AMCL 위치, 라이다 다리 맞추기 주차, 마찰 집기, 팔 시범 속도 (docs/status/2026-11-18-sim-scenario.md)
#   WEBOTS_PORT (기본 1240), ROS_DOMAIN_ID (기본 90), DISPLAY (기본 :1)
# Webots 창과 실행기는 끝나도 그대로 둔다. 닫기: kill <runner PID>; kill -TERM -- -<launch PID>  (launch 프로세스 그룹 전체)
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
[ "$SCEN_REAL" = 1 ] && { export SCEN_MAP=$(python3 "$PKG/scripts/gen_scenario_map.py") || exit 1; }
echo "world: $WEBOTS_WORLD  logs: $OUT  port: $WEBOTS_PORT  domain: $ROS_DOMAIN_ID"
setsid ros2 launch "$PKG/launch/scenario_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 8
setsid "$WEBOTS_HOME/webots-controller" --port=$WEBOTS_PORT --robot-name=scenario_sup \
  "$PKG/controllers/scenario_runner/scenario_runner.py" > "$OUT/runner.log" 2>&1 & RPID=$!
echo "launch PID $LPID (process group), runner PID $RPID"
echo "$LPID $RPID" > "$OUT/pids"
