#!/usr/bin/env bash
# [시뮬 전용] BT 도킹 (식기함 ① 옆면) 을 Webots 화면으로 보이기 위한 바탕을 띄운다 (11/27 리드). 시험은 따로: sim_bt_dock_test.py --mode new|old
#   bash run_sim_bt_dock.sh          시작 (이미 돌고 있거나 도메인 77 에 다른 ROS 가 있으면 거부)
#   bash <SIM>/table_setting_ws/src/ts_webots_sim/scripts/stop_webots_demo.sh   멈춤 (같은 PID 파일 ~/webots_demo.pids)
# 띄우는 것: Webots (화면 :1) + 감독 + LIMO 드라이버 + sim_robot_io (바퀴 입력을 바꾼 명령으로) + 바퀴 명령 바꿈 (실물 bag 맞춤) +
#   팔 대역 (ts_nav_bridge 팔 상태용) + ts_nav_bridge + Nav2 (도킹 서버·자리 찾기, 실물과 같은 nav2_params 759733a·launch 5d4ac31) +
#   참값 위치 (ts_localizer 대신) + RViz.
# Webots·Nav2·자리 찾기 코드는 실물에 배포한 rpt-demo rollback/nav2-2015-good 사본 (SIM, 기본 ~/rpt-dock-iter-sim) 에서 쓴다.
# 실물 LIMO 와 섞이지 않게: ROS_DOMAIN_ID 77 + 이 PC 안에서만 (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST). 실물에는 아무것도 안 보냄.
set -u
ME=$(cd "$(dirname "$0")" && pwd)
SIM=${SIM:-$HOME/rpt-dock-iter-sim}
SCR=$SIM/table_setting_ws/src/ts_webots_sim/scripts; PKG=$(cd "$SCR/.." && pwd); DEMO=$SIM/table_setting_ws/src/ts_demo
STATE=$HOME/.ts_webots_demo; PIDS=$HOME/webots_demo.pids; LOG=${TS_SIM_LOG:-$HOME/limo_run_analysis/sim_dock_iter_1127/bringup.log}
mkdir -p "$STATE/proc" "$(dirname "$LOG")"
export TS_WEBOTS_PORT=1234 TS_WEBOTS_GUI=1
if [ -f "$PIDS" ]; then
  for p in $(cut -d' ' -f2 "$PIDS"); do kill -0 "$p" 2>/dev/null && { echo "이미 돌고 있음 (PID $p). 먼저: bash $SCR/stop_webots_demo.sh"; exit 1; }; done
fi
if pgrep -u "$USER" -f webots-bin >/dev/null; then echo "Webots 가 이미 떠 있음 -> 시작 안 함"; exit 1; fi
set +u
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
source ~/rpt-bt-ppa/table_setting_ws/install/setup.bash     # ts_interfaces (BT 가 씀)
set -u
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} DISPLAY=${DISPLAY_SIM:-:1}
# 시작 전 검사 (run_webots_demo.sh 와 같음): 이 도메인에 이미 다른 ROS 프로세스·노드가 있으면 시작 안 함
bad=()
for p in $(pgrep -u "$USER" -f 'python|ros2|rviz2|_node' 2>/dev/null); do
  [ "$p" = "$$" ] && continue
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" || continue
  c=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)
  case "$c" in *ros2cli.daemon*|*ros2-daemon*|*_ros2_daemon*) continue;; esac
  bad+=("PID $p: ${c:0:160}")
done
nodes=$(timeout 15 ros2 node list --no-daemon --spin-time 3 2>/dev/null | grep '^/')
if [ ${#bad[@]} -gt 0 ] || [ -n "$nodes" ]; then
  echo "도메인 $ROS_DOMAIN_ID 에 이미 ROS 프로세스·노드가 있음 -> 시작 안 함:"; for x in "${bad[@]}"; do echo "  $x"; done
  [ -n "$nodes" ] && echo "$nodes" | sed 's/^/  노드 /'; exit 1
fi
: > "$PIDS"
say(){ echo "$(date '+%m-%d %H:%M:%S') [run] $*" | tee -a "$LOG"; }
bg(){ local name=$1; shift; setsid "$@" > "$STATE/proc/$name.log" 2>&1 < /dev/null & echo "$name $!" >> "$PIDS"; say "$name 시작 (PID $!, 로그 $STATE/proc/$name.log)"; }
say "== BT 도킹 시뮬 바탕 시작 (도메인 $ROS_DOMAIN_ID, 화면 $DISPLAY, SIM $SIM @ $(git -C "$SIM" rev-parse --short HEAD), BT $(git -C "$ME" rev-parse --short HEAD))"
python3 "$SCR/gen_demo_world.py" >/dev/null || { say "월드 만들기 실패"; exit 1; }
CFG=$(python3 "$SCR/webots_demo_episodes.py" --state "$STATE" --prepare) || { say "시뮬 설정 만들기 실패"; exit 1; }
export TS_NAV_DIR=$STATE/nav
WC=$HOME/.config/Cyberbotics/Webots-R2025a.conf
[ -f "$WC" ] && [ ! -f "$WC.bak_before_ts_webots_demo" ] && cp "$WC" "$WC.bak_before_ts_webots_demo"
if [ -f "$WC" ]; then
  python3 - "$WC" <<'PY'
import re, sys
p = sys.argv[1]; s = open(p).read()
s = re.sub(r'\[MainWindow\][^\[]*', '[MainWindow]\nmaximized=false\nposition=@Point(0 30)\nsize=@Size(955 1040)\n\n', s)
open(p, 'w').write(s)
PY
fi
rm -rf "/tmp/webots/$USER/$TS_WEBOTS_PORT" 2>/dev/null
bg webots ros2 launch "$PKG/launch/demo_webots_launch.py"
sleep 6
bg sim_supervisor "$WEBOTS_HOME/webots-controller" --port=$TS_WEBOTS_PORT --robot-name=ts_demo_sup "$SCR/demo_sim_supervisor.py"
bg driver ros2 launch "$PKG/launch/demo_driver_launch.py"
ok=0
for i in $(seq 1 40); do timeout 5 ros2 topic echo --once /clock >/dev/null 2>&1 && { ok=1; break; }; sleep 2; done
[ $ok = 1 ] || { say "Webots /clock 이 안 옴 -> 멈춤"; bash "$SCR/stop_webots_demo.sh"; exit 1; }
say "Webots 준비됨"
# 바퀴 입력: /cmd_vel -> [시뮬 전용 바퀴 명령 바꿈] -> /ts/sim/cmd_vel_shaped -> sim_robot_io -> Webots. SIM_SHAPE=0 이면 그대로 통과
bg sim_robot_io python3 -u "$SCR/sim_robot_io.py" --ros-args -r /cmd_vel:=/ts/sim/cmd_vel_shaped
bg cmd_shaper python3 -u "$ME/sim_cmd_vel_shaper.py"
bg camera_tf ros2 run tf2_ros static_transform_publisher --x 0.096 --y 0.015 --z 0.03 --frame-id base_link --child-frame-id camera_link
bg sim_arm_standin python3 -u "$SCR/sim_arm_standin.py"
bg truth_localizer python3 -u "$ME/sim_truth_localizer.py"
bg ts_nav_bridge python3 -u "$DEMO/nav2/ts_nav_bridge.py" --config "$CFG" --ros-args -p use_sim_time:=true
bg nav2 ros2 launch "$DEMO/nav2/nav2_demo.launch.py" use_sim_time:=true with_docking:=true
bg rviz rviz2 -d "$PKG/rviz/webots_demo.rviz" --ros-args -p use_sim_time:=true
for i in $(seq 1 60); do grep -q 'Managed nodes are active' "$STATE/proc/nav2.log" 2>/dev/null && break; sleep 2; done
grep -q 'Managed nodes are active' "$STATE/proc/nav2.log" && say "Nav2 (도킹 서버 포함) 활성" || say "경고: Nav2 가 아직 활성 아님 ($STATE/proc/nav2.log)"
say "바탕 준비 끝. 시험: ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 $ME/sim_bt_dock_test.py --mode new|old"
