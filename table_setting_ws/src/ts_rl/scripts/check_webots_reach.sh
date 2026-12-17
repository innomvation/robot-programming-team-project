#!/usr/bin/env bash
# Sim-to-sim check: run the exported Reach policy in the Webots LIMO + OMX-F sim (headless) on the first N eval goals.
# usage: bash scripts/check_webots_reach.sh RUN_DIR [N] [ik]   (RUN_DIR has policy_np.npz and eval_goals.csv)
#        ik = run the IK baseline instead of the policy (logs in RUN_DIR/webots_ik)
# needs: /opt/ros/jazzy, ~/webots_ros2_ws/install, ~/limo_ws/install (same as ts_webots_sim)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd); SIM=$(cd "$PKG/../ts_webots_sim" && pwd)
RUN=$(cd "$1" && pwd); N=${2:-10}; MODE=${3:-rl}; OUT="$RUN/webots"; [ "$MODE" = ik ] && OUT="$RUN/webots_ik"; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-113} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=${WEBOTS_MODE:-realtime}
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD="$PKG/worlds/limo_omx_reach.wbt"
setsid ros2 launch "$SIM/launch/test_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 6
REACH_LOG="$OUT/probe.csv" setsid "$WEBOTS_HOME/webots-controller" --robot-name=reach_probe "$PKG/controllers/reach_probe/reach_probe.py" > "$OUT/probe.log" 2>&1 & PPID_PROBE=$!
for i in $(seq 1 60); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 4 ] && break; sleep 3; done
if [ "$c" -lt 4 ]; then echo "controllers not active -> FAIL"; tail -5 "$OUT/launch.log"
else
  python3 "$PKG/scripts/webots_reach.py" "$RUN/policy_np.npz" "$RUN/eval_goals.csv" "$OUT/runner.csv" "$N" "$MODE" 2>&1 | tee "$OUT/runner.log" | grep -E "goal|REFUSED|rror"
fi
kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null
echo "warnings: requested-position=$(grep -a -c 'requested position' $OUT/launch.log) contact-points=$(grep -a -c 'deepest contact points' $OUT/launch.log)"
echo "logs: $OUT"
