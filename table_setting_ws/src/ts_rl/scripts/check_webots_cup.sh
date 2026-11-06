#!/usr/bin/env bash
# Cup-lift policy in the Webots paper-cup demo world (headless). One Webots start per trial.
# usage: MODES="lower2 lower3 top" bash scripts/check_webots_cup.sh CKPT_DIR     (CKPT_DIR has policy_np.npz)
#   lower2 / lower3 = one bottom cup left on the holder (training height), top = top cup of the pyramid (demo task)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd); SIM=$(cd "$PKG/../ts_webots_sim" && pwd)
CK=$(cd "$1" && pwd); OUT=${CUP_OUT:-$CK/webots_cup}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-113} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=${WEBOTS_MODE:-realtime}
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD="$PKG/worlds/limo_omx_cup_demo.wbt"
python3 "$PKG/scripts/make_cup_world.py" > /dev/null
n=0; pass=0
# REPEAT=forever: run the MODES list again and again (a fresh Webots each trial, so nothing drifts)
while :; do
for M in ${MODES:-lower2 lower3 top}; do
  n=$((n+1)); D="$OUT/trial${n}_$M"; mkdir -p "$D"
  setsid ros2 launch "$SIM/launch/test_launch.py" > "$D/launch.log" 2>&1 & LPID=$!
  sleep 6
  CUP_MODE=$M CUP_LOG="$D/probe.csv" setsid "$WEBOTS_HOME/webots-controller" --robot-name=cup_probe "$PKG/controllers/cup_probe/cup_probe.py" > "$D/probe.log" 2>&1 & PPID_PROBE=$!
  for i in $(seq 1 60); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 4 ] && break; sleep 3; done
  if [ "$c" -lt 4 ]; then echo "trial $n $M: controllers not active -> FAIL"; tail -5 "$D/launch.log"
  else
    r=$(timeout ${RUN_TIMEOUT:-240} python3 "$PKG/scripts/webots_cup.py" "$CK/policy_np.npz" "$D/run.csv" 2>&1 | tee "$D/runner.log" | grep -E "RESULT|PLACE|drive:|place:|rror|refused" | tail -5)
    echo "trial $n $M: $r"; case "$r" in *PASS*) pass=$((pass+1));; esac
    echo "trial $n $M: $r" >> "$OUT/summary.txt"
  fi
  sleep ${KEEP_S:-0}   # WEBOTS_GUI=1 로 볼 때 창을 잠시 남겨 둠
  kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; sleep 2
done
[ "${REPEAT:-once}" = forever ] || break
done
echo "SUMMARY: $pass / $n PASS (>= 3 cm for 1 s)   logs: $OUT"
