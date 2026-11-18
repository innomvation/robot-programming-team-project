#!/usr/bin/env bash
# 11/18 물체 지도 모드(SCEN_SEMMAP=1) 실행: Webots + EKF + AMCL(벽 지도) + 위치 찾기 + 물체 지도 노드 + (시험 controller | 시나리오 실행기).
# usage:
#   bash scripts/semantic_map/run_semmap.sh trial            시험 (TRIAL=loc|obj, TRIAL_N, TRIAL_METHOD, TRIAL_CONDS ... trial_runner.py 머리 주석)
#   bash scripts/semantic_map/run_semmap.sh scenario         시나리오 (SCEN_SEMMAP=1: 시작 -> 위치 찾기 -> 식기함 찾기 -> 기존 흐름)
#     SEMMAP_START="x,y,yaw도" 출발 자세 (비우면 무작위 SEMMAP_SEED), SEMMAP_MOVES="table1:0.2,0,0" 식탁·식기함 옮기기
# 공통: WEBOTS_PORT (기본 1371), ROS_DOMAIN_ID (기본 171, 다른 시험과 겹치지 않게), SCEN_MINIMIZE (기본 1), WEBOTS_MODE (기본 realtime), SEMMAP_DEPTH=0 (본체 카메라 끔),
#   SEMMAP_RVIZ=1 (RViz), SCEN_OUT (로그 폴더). 끝나면 launch 프로세스 그룹을 닫는다 (SEMMAP_KEEP=1 이면 둠).
set +u
MODE=${1:-trial}
PKG=$(cd "$(dirname "$0")/../.." && pwd)
for setup in /opt/ros/jazzy/setup.bash "$HOME/webots_ros2_ws/install/setup.bash" "$HOME/limo_ws/install/setup.bash"; do
  source "$setup" || { echo "FAIL: $setup"; exit 1; }
done
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-171} WEBOTS_PORT=${WEBOTS_PORT:-1371} DISPLAY=${DISPLAY:-:1}
# 기본 realtime: fast 에서는 (1) 무거울 때 ROS 명령이 시뮬 시간으로 늦게 닿아 주행 시간 초과·충돌, (2) 가벼울 때 시뮬이 수십 배 빨라
# 파이썬 노드가 메시지를 못 따라가고 스캔 맞추기 계산(벽시계 1 s)이 시뮬 수백 s 로 잡힘. 그래서 시험·시나리오 모두 realtime
DEFMODE=realtime
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_GUI=1 WEBOTS_MODE=${WEBOTS_MODE:-$DEFMODE}
export SCEN_SEMMAP=1 SCEN_REAL=1 SCEN_MINIMIZE=${SCEN_MINIMIZE:-1}
# 11/18 (3): 식탁 옆면 가림(치마, 실물처럼 라이다에 곧은 면) + 실물과의 차이 (SEMMAP_S2R: 바퀴·IMU·깊이·접시 가림·어깨 처짐) 기본 켬
export SCEN_SKIRT=${SCEN_SKIRT:-1} SEMMAP_S2R=${SEMMAP_S2R:-1}
# 11/19 기본: 벽 없는 강의실 + 가구 기준 위치 (정해진 가구 지도를 먼저 맞추고, 안 맞으면 지도 없이 찾기). 예전 벽+AMCL 은 SEMMAP_BACKEND=amcl SCEN_NOWALLS=0
export SCEN_NOWALLS=${SCEN_NOWALLS:-1} SEMMAP_BACKEND=${SEMMAP_BACKEND:-furniture} SEMMAP_DISCOVER=${SEMMAP_DISCOVER:-1}
# SEMMAP_PERSIST=1: 물체 지도를 ~/.ros/ts_semmap/objects.yaml 에 저장하고 다음 실행의 기본 지도로 (없으면 config/semmap/objects.yaml)
if [ "$SEMMAP_PERSIST" = 1 ]; then export SEMMAP_SAVE=${SEMMAP_SAVE:-$HOME/.ros/ts_semmap/objects.yaml} SEMMAP_KEEP_SAVE=1; mkdir -p "$(dirname "$SEMMAP_SAVE")"; fi
# 이 ROS_DOMAIN_ID 로 내가 띄운 프로세스만 정리 (launch 프로세스 그룹을 닫아도 남는 것이 있었음 -> 다음 실행과 TF·/clock 이 섞임).
# 이 스크립트와 그 부모(배치 스크립트 등)는 빼고, 환경 변수 ROS_DOMAIN_ID 가 같은 내 프로세스만.
cleanup_domain() {
  local anc=" $$ " p=$$
  while [ "$p" -gt 1 ] 2>/dev/null; do p=$(ps -o ppid= -p "$p" | tr -d ' '); [ -z "$p" ] && break; anc="$anc$p "; done
  for p in $(pgrep -u "$USER" -f 'webots|ros2|_node|static_transform|robot_state|amcl|map_server|lifecycle|python3'); do
    case "$anc" in *" $p "*) continue;; esac
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" && kill "$p" 2>/dev/null
  done
  sleep 1
}
cleanup_domain
OUT=${SCEN_OUT:-/tmp/semmap_${ROS_DOMAIN_ID}_$$}; mkdir -p "$OUT"
export SCEN_WORLD_COPY=/tmp/ts_semmap_${ROS_DOMAIN_ID}.wbt
export SEMMAP_SAVE=${SEMMAP_SAVE:-$OUT/objects.yaml} SEMMAP_OBS_LOG=${SEMMAP_OBS_LOG:-$OUT/obs.jsonl}
# 월드는 worlds/generated 안에 둔다 (EXTERNPROTO 가 상대 경로). 실행마다 이름을 달리 (같이 여러 개 돌릴 때)
export WEBOTS_WORLD=$(python3 "$PKG/scripts/gen_scenario_world.py" --out "$PKG/worlds/generated/_semmap_${ROS_DOMAIN_ID}.wbt") || exit 1
echo "logs: $OUT  port: $WEBOTS_PORT  domain: $ROS_DOMAIN_ID  mode: $MODE"
for TRY in 1 2 3; do
setsid ros2 launch "$PKG/launch/scenario_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 10
if [ "$MODE" = trial ]; then
  export TRIAL_OUT=${TRIAL_OUT:-$OUT/trials.jsonl}
  "$WEBOTS_HOME/webots-controller" --port=$WEBOTS_PORT --robot-name=scenario_sup "$PKG/scripts/semantic_map/trial_runner.py" > "$OUT/runner.log" 2>&1 & RPID=$!
else
  export SCEN_RESULT=${SCEN_RESULT:-$OUT/result.txt} SCEN_EXIT_AT_END=${SCEN_EXIT_AT_END:-1}
  "$WEBOTS_HOME/webots-controller" --port=$WEBOTS_PORT --robot-name=scenario_sup "$PKG/controllers/scenario_runner/scenario_runner.py" > "$OUT/runner.log" 2>&1 & RPID=$!
fi
echo "$LPID $RPID" > "$OUT/pids"
# 시험 controller 가 '준비 안 됨'(종료 코드 3, 무거울 때 컨트롤러 켜기 실패)으로 끝나면 통째로 다시 띄운다
if [ "$MODE" = trial ] && [ "$SEMMAP_KEEP" != 1 ]; then
  wait $RPID; RC=$?
  if [ $RC = 3 ]; then echo "not ready -> restart ($TRY)"; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$LPID 2>/dev/null; cleanup_domain; continue; fi
  kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$LPID 2>/dev/null; cleanup_domain
  echo "done: $OUT"; exit 0
fi
break
done
echo "launch PID $LPID (process group), runner PID $RPID"
echo "$LPID $RPID" > "$OUT/pids"
if [ "$SEMMAP_KEEP" = 1 ]; then exit 0; fi
wait $RPID
kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$LPID 2>/dev/null
cleanup_domain
echo "done: $OUT"
