#!/usr/bin/env bash
# [시뮬 전용] Webots + RViz 에서 진짜 실행기(demo_runner.py)를 배치를 바꿔 가며 끝없이 돌린다 (원격 데스크탑 DISPLAY=:1).
#   bash run_webots_demo.sh            시작 (이미 돌고 있으면 거부)
#   bash stop_webots_demo.sh           멈춤 (PID 로 끔)
# 결과: ~/webots_demo.log (에피소드마다 RESULT 한 줄), 프로세스 로그·실행기 로그: ~/.ts_webots_demo/
# 실물 LIMO 와 섞이지 않게: ROS_DOMAIN_ID 77 + 이 PC 안에서만 찾기 (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST). 실물에는 아무것도 안 보냄.
# 바꿀 수 있는 것: DEMO_TYPES=a,b,c,d,e  DEMO_ITEMS=plate,cup,spoon,chopsticks  DEMO_SEED=n  SIM_NAV_BACKEND=nav2|legacy  DISPLAY=:1
set -u
SCR=$(cd "$(dirname "$0")" && pwd); PKG=$(cd "$SCR/.." && pwd); DEMO=$(cd "$PKG/../ts_demo" && pwd)
# 여러 개 함께 (리드 11/23 벤치마크): TS_SIM_INST=n (기본 0) 마다 도메인 77+n, Webots 포트 1234+10n, 상태·로그·PID 파일 따로.
# 0 번만 화면 (Webots 창 + RViz), 나머지는 그리기 없이 최소화 (TS_WEBOTS_GUI=0/1 로 바꿈). 벤치마크: TS_BENCH="r:101,b:102,..."
INST=${TS_SIM_INST:-0}
if [ "$INST" = 0 ]; then SUF=""; else SUF="_i$INST"; fi
STATE=${STATE:-$HOME/.ts_webots_demo$SUF}; PIDS=$HOME/webots_demo$SUF.pids; LOG=${TS_SIM_LOG:-$HOME/webots_demo$SUF.log}
export TS_WEBOTS_PORT=${TS_WEBOTS_PORT:-$((1234 + 10 * INST))}
if [ "$INST" = 0 ]; then export TS_WEBOTS_GUI=${TS_WEBOTS_GUI:-1}; else export TS_WEBOTS_GUI=${TS_WEBOTS_GUI:-0}; fi
mkdir -p "$STATE/proc"
if [ -f "$PIDS" ]; then
  for p in $(cut -d' ' -f2 "$PIDS"); do kill -0 "$p" 2>/dev/null && { echo "이미 돌고 있음 (PID $p). 먼저: bash $SCR/stop_webots_demo.sh"; exit 1; }; done
fi
set +u
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((77 + INST))} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} DISPLAY=${DISPLAY_SIM:-:1}
export TS_NAV_DIR=$STATE/nav   # lidar_align.py 등 (feature/aruco-align 사본 연결 + 시뮬 자리 파일, webots_demo_episodes.py --prepare 가 만듦)
export WEBOTS_WORLD=generated/limo_demo_runner.wbt WEBOTS_MODE=realtime WEBOTS_GUI=1
# 시작 전 검사: 이 도메인에 이미 다른 ROS 프로세스·노드가 있으면 시작 안 함 (11/23 18:xx: ~/limo_viz/limo_relay.py 가 도메인 77 에
# 실물 LIMO 의 /scan·/odometry/filtered·/tf·카메라를 내서 시뮬 실행기가 실물 라이다 점을 몸 옆 점으로 보고 6 분 막힘.
# 그 중계는 도메인 77 의 /ts/nav/goal 을 실물 LIMO 로도 보냄 -> 시뮬 RViz 목표가 실물을 움직일 수 있음).
# 1) 이 사용자 프로세스 중 ROS_DOMAIN_ID 가 같은 것 (환경값)  2) DDS 로 보이는 노드 (ros2 node list, 데몬 없이)
bad=()
for p in $(pgrep -u "$USER" -f 'python|ros2|rviz2|_node' 2>/dev/null); do
  [ "$p" = "$$" ] && continue
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" || continue
  c=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)
  case "$c" in *ros2cli.daemon*|*ros2-daemon*|*_ros2_daemon*) continue;; esac   # ros2 명령 데몬 (노드 아님)
  bad+=("PID $p: ${c:0:160}")
done
nodes=$(timeout 15 ros2 node list --no-daemon --spin-time 3 2>/dev/null | grep '^/')   # 노드 이름 (/로 시작) 만: FastDDS 공유메모리 오류 문구를 노드로 잘못 셈 (11/23)
if [ ${#bad[@]} -gt 0 ] || [ -n "$nodes" ]; then
  echo "도메인 $ROS_DOMAIN_ID 에 이미 ROS 프로세스·노드가 있음 -> 시작 안 함 (실물 데이터가 섞이거나 시뮬 목표가 실물로 갈 수 있음):"
  for x in "${bad[@]}"; do echo "  $x"; done
  [ -n "$nodes" ] && echo "$nodes" | sed 's/^/  노드 /'
  echo "  그것을 끄거나 (실물 중계면 다른 도메인으로), 시뮬을 다른 도메인으로: ROS_DOMAIN_ID=78 bash $0"
  exit 1
fi
: > "$PIDS"
say(){ echo "$(date '+%m-%d %H:%M:%S') [run] $*" | tee -a "$LOG"; }
bg(){ # 이름 명령... : 새 세션(프로세스 묶음)으로 띄우고 PID 기록
  local name=$1; shift
  setsid "$@" > "$STATE/proc/$name.log" 2>&1 < /dev/null &
  echo "$name $!" >> "$PIDS"; say "$name 시작 (PID $!, 로그 $STATE/proc/$name.log)"
}
say "== Webots 실행기 시연 시작 (인스턴스 $INST, 도메인 $ROS_DOMAIN_ID, Webots 포트 $TS_WEBOTS_PORT, 그리기 $TS_WEBOTS_GUI, 상태 $STATE, 이 PC 안에서만, 화면 $DISPLAY)"
python3 "$SCR/gen_demo_world.py" >/dev/null || { say "월드 만들기 실패"; exit 1; }
CFG=$(SIM_NAV_BACKEND=${SIM_NAV_BACKEND:-} python3 "$SCR/webots_demo_episodes.py" --state "$STATE" --prepare) || { say "시뮬 설정 만들기 실패"; exit 1; }
# Webots 창을 화면 왼쪽 반에 (Webots 설정 파일의 창 자리; RViz 는 오른쪽 반)
# 사용자 전역 Webots 설정을 바꾸므로 처음 한 번 백업 (…conf.bak_before_ts_webots_demo). stop_webots_demo.sh 가 창 자리만 되돌림
WC=$HOME/.config/Cyberbotics/Webots-R2025a.conf
[ -f "$WC" ] && [ ! -f "$WC.bak_before_ts_webots_demo" ] && cp "$WC" "$WC.bak_before_ts_webots_demo"
if [ -f "$WC" ] && [ "$TS_WEBOTS_GUI" = 1 ]; then
  python3 - "$WC" <<'PY'
import re, sys
p = sys.argv[1]; s = open(p).read()
s = re.sub(r'\[MainWindow\][^\[]*', '[MainWindow]\nmaximized=false\nposition=@Point(0 30)\nsize=@Size(955 1040)\n\n', s)
open(p, 'w').write(s)
PY
fi
# 지난 실행이 남긴 Webots extern 연결 파일 (/tmp/webots/$USER/<port>) 은 다른 Webots 가 안 돌 때만 지움 (남으면 extern 컨트롤러가 '목록에 없음' 으로 재시도만 함)
if ! pgrep -u "$USER" -f "webots-bin.*--port=$TS_WEBOTS_PORT" >/dev/null; then rm -rf "/tmp/webots/$USER/$TS_WEBOTS_PORT" 2>/dev/null; fi
bg webots ros2 launch "$PKG/launch/demo_webots_launch.py"
sleep 6
bg sim_supervisor "$WEBOTS_HOME/webots-controller" --port=$TS_WEBOTS_PORT --robot-name=ts_demo_sup "$SCR/demo_sim_supervisor.py"
# 첫 LIMO 드라이버 (Webots 는 extern 컨트롤러가 다 붙을 때까지 시뮬을 안 돌림). 에피소드마다 관리자가 이 PID 파일로 끄고 다시 켬
setsid ros2 launch "$PKG/launch/demo_driver_launch.py" > "$STATE/proc/driver_first.log" 2>&1 < /dev/null &
echo $! > "$STATE/driver.pid"; say "LIMO 드라이버 시작 (PID $!)"
ok=0
for i in $(seq 1 40); do timeout 5 ros2 topic echo --once /clock >/dev/null 2>&1 && { ok=1; break; }; sleep 2; done
[ $ok = 1 ] || { say "Webots /clock 이 안 옴 -> 멈춤 (로그 $STATE/proc/webots.log)"; bash "$SCR/stop_webots_demo.sh"; exit 1; }
say "Webots 준비됨 (LIMO 드라이버는 에피소드마다 에피소드 관리자가 다시 켬: odom 0 에서 시작)"
bg sim_robot_io python3 -u "$SCR/sim_robot_io.py"
# base_link -> camera_link: 실물은 LIMO 설명(URDF)이 내는 고정 TF. Webots 가 만든 URDF 에는 camera_link 가 없어서 같은 값으로 냄
# (protos/LimoOmx.proto: camera_link = (0.096, 0.015, 0.03), webots_ros2_limo robot_launch.py 와 같음). camera_link 아래는 limo_sensors.py
bg camera_tf ros2 run tf2_ros static_transform_publisher --x 0.096 --y 0.015 --z 0.03 --frame-id base_link --child-frame-id camera_link
bg sim_arm_standin python3 -u "$SCR/sim_arm_standin.py"
bg ts_nav_bridge python3 -u "$DEMO/nav2/ts_nav_bridge.py" --config "$CFG" --ros-args -p use_sim_time:=true
BACKEND=$(python3 -c "import yaml,sys; print((yaml.safe_load(open(sys.argv[1])).get('nav') or {}).get('backend','legacy'))" "$CFG")
say "실행기 주행 방식 nav.backend = $BACKEND (실물 설정 demo_runner.yaml 그대로, 바꾸려면 SIM_NAV_BACKEND=nav2)"
[ "$BACKEND" = nav2 ] && bg nav2 ros2 launch "$DEMO/nav2/nav2_demo.launch.py" use_sim_time:=true
[ "$TS_WEBOTS_GUI" = 1 ] && bg rviz rviz2 -d "$PKG/rviz/webots_demo.rviz" --ros-args -p use_sim_time:=true
sleep 8
bg episodes python3 -u "$SCR/webots_demo_episodes.py" --state "$STATE" --log "$LOG" \
   --types "${DEMO_TYPES:-a,b,c,d,e,f,g}" --items "${DEMO_ITEMS:-plate,cup,spoon,chopsticks}" ${DEMO_SEED:+--seed $DEMO_SEED} ${TS_BENCH:+--bench $TS_BENCH}
say "모두 시작. 결과: tail -f $LOG | grep -E 'RESULT|TALLY'   멈춤: TS_SIM_INST=$INST bash $SCR/stop_webots_demo.sh"
