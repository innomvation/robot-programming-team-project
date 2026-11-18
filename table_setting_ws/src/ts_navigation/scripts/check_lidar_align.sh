#!/usr/bin/env bash
# 라이다 평행 주차 시뮬 시험 한 번에: Webots(화면 없이, 실시간) + align_probe 띄우기 -> 가르치기 -> 흐트러진 출발점마다 align -> 표.
# usage: bash check_lidar_align.sh                    (결과: $OUT/result.md, 기본 OUT=/tmp/check_lidar_align_<pid>)
#   TRIALS_HOLDER="앞,왼쪽,회전° ..." TRIALS_SEAT1=... TRIALS_SEAT2=...  로 출발점을 바꾼다 (m, m, °)
#   ROS_DOMAIN_ID 기본 88. 실물 로봇은 쓰지 않는다.
set -u
NAV=$(cd "$(dirname "$0")" && pwd)
SIM=$(cd "$NAV/../../ts_webots_sim" && pwd)
OUT=${OUT:-/tmp/check_lidar_align_$$}; mkdir -p "$OUT"
for setup in /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash "$HOME/webots_ros2_ws/install/setup.bash" "$HOME/limo_ws/install/setup.bash"; do
  [ -f "$setup" ] || { echo "FAIL: ROS setup 없음: $setup"; exit 1; }
  set +u; source "$setup"; set -u
done
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime WEBOTS_WORLD=limo_lidar_align.wbt
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots}
# align 은 벽시계로 제어하므로 시뮬은 실시간(realtime)이어야 한다. 화면 없이(--batch, 렌더링 창 없음).
setsid ros2 launch "$SIM/launch/test_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 6
setsid "$WEBOTS_HOME/webots-controller" --robot-name=align_probe "$SIM/controllers/align_probe/align_probe.py" > "$OUT/probe.log" 2>&1 & PPID_PROBE=$!
cleanup(){ kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 40); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 2 ] && break; sleep 3; done
[ "${c:-0}" -ge 2 ] || { echo "FAIL: 컨트롤러가 안 켜짐"; tail -5 "$OUT/launch.log"; exit 1; }
sleep 3
H=${TRIALS_HOLDER:-"0.05,0,0 -0.05,0,0 0,0.03,0 0,-0.03,0 0,0,10 0,0,-10 0.03,0.02,5 -0.03,-0.02,-5 0.05,0.03,10 -0.05,-0.03,-10 0.02,-0.01,-3 -0.04,0.01,7 0,0.015,0 -0.02,0.02,-8"}
S1=${TRIALS_SEAT1:-"0.03,0.02,5 -0.04,-0.01,-5"}
S2=${TRIALS_SEAT2:-"-0.03,0.02,-5"}
python3 "$NAV/check_lidar_align.py" --stations "$OUT/stations_sim.yaml" --out "$OUT/result.md" \
  --station holder_a@0,0,0 --trials="$H" \
  --station table1_seat1@1.25,0,0 --trials="$S1" \
  --station table1_seat2@1.65,0,0 --trials="$S2"
