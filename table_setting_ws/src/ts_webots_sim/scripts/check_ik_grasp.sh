#!/usr/bin/env bash
# IK grasp check for the Webots LIMO + OMX-F sim (headless): the chopstick is placed at several
# positions, the grasp poses are computed with scripts/omx_ik.py (no hard-coded joints), then
# above -> open -> descend -> close -> lift -> hold 3 s. Prints raw per-trial numbers and a pass count.
#
# usage: bash scripts/check_ik_grasp.sh                     (5 default positions)
#        TRIALS="0.23,-0.0017 0.26,0.04" bash scripts/check_ik_grasp.sh
# needs: /opt/ros/jazzy, ~/webots_ros2_ws/install, ~/limo_ws/install (Jazzy-patched webots_ros2_limo)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
OUT=${IK_OUT:-/tmp/check_ik_grasp_$$}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-87} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD=limo_omx_ik_grasp.wbt
TRIALS=${TRIALS:-"0.230,-0.0017 0.240,0.050 0.210,-0.050 0.250,-0.060 0.200,0.060"}   # (0.26,0.04) is out of reach for the vertical above pose (x<=0.262 at y=0)
LIMO_Z=0.145                  # LIMO base origin height in the world (limo_omx_ik_grasp.wbt)
GRASP_ZW=0.1617               # tool point height for grasping (world), same as the hand-tuned pose
ABOVE_DZ=${ABOVE_DZ:-0.09}; LIFT_DZ=${LIFT_DZ:-0.07}   # above must clear the chopstick top (z 0.215): +5 cm hit it (run 1)
IK="python3 -I $PKG/scripts/omx_ik.py"
python3 -I "$PKG/scripts/omx_ik.py" --selftest || { echo "FAIL: IK self-test"; exit 1; }
pass=0; n_trials=0
for T in $TRIALS; do
  n_trials=$((n_trials+1)); X=${T%,*}; Y=${T#*,}; D="$OUT/trial$n_trials"; mkdir -p "$D"
  zb=$(python3 -I -c "print($GRASP_ZW-$LIMO_Z)")
  Q_ABOVE=$($IK $X $Y $(python3 -I -c "print($zb+$ABOVE_DZ)") 2>&1) ; Q_GRASP=$($IK $X $Y $zb 2>&1); Q_LIFT=$($IK $X $Y $(python3 -I -c "print($zb+$LIFT_DZ)") 2>&1)
  echo "=== trial $n_trials target(world) x=$X y=$Y z=$GRASP_ZW   ik grasp=$Q_GRASP"
  case "$Q_GRASP$Q_ABOVE$Q_LIFT" in *rror*|*reach*) echo "trial $n_trials: IK failed -> FAIL"; continue;; esac
  setsid ros2 launch "$PKG/launch/test_launch.py" > "$D/launch.log" 2>&1 & LPID=$!
  sleep 6
  TRIAL_XY="$X,$Y" GRASP_LOG="$D/probe.csv" setsid "${WEBOTS_HOME}/webots-controller" --robot-name=grasp_probe "$PKG/controllers/grasp_probe/grasp_probe.py" > "$D/probe.log" 2>&1 & PPID_PROBE=$!
  for i in $(seq 1 60); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 4 ] && break; sleep 3; done
  if [ "$c" -lt 4 ]; then echo "trial $n_trials: controllers not active -> FAIL"; tail -5 "$D/launch.log"
  else
    clk(){ timeout 8 ros2 topic echo /clock --once --qos-reliability best_effort --field clock 2>/dev/null | awk '$1=="sec:"{s=$2} $1=="nanosec:"{n=$2} END{printf "%.3f", s+n/1e9}'; }
    arm(){ timeout 10 ros2 topic pub -r 2 -t 3 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: $1, time_from_start: {sec: 2}}]}" >/dev/null 2>&1; sleep 2; }
    grip(){ timeout 8 ros2 topic pub -r 5 -t 5 /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [$1, $2]}" >/dev/null 2>&1; sleep 1; }
    sleep 3
    arm "$Q_ABOVE"; grip 0.5 -0.5
    arm "$Q_GRASP"; sleep 1; T_down=$(clk)
    grip -0.05 0.05; sleep 1; T_closed=$(clk)
    arm "$Q_LIFT"; sleep 1; T_lift=$(clk)
    sleep 3; T_hold=$(clk)
    python3 -I - "$D/probe.csv" "$T_down" "$T_closed" "$T_lift" "$T_hold" "$X" "$Y" "$GRASP_ZW" <<'PY' > "$D/result.txt"
import csv, math, sys
rows = list(csv.DictReader(open(sys.argv[1])))
at = lambda t: min(rows, key=lambda r: abs(float(r['t']) - float(t)))
down, closed, lift, hold = (at(t) for t in sys.argv[2:6])
tx, ty, tz = map(float, sys.argv[6:9])
# target is the chopstick's initial axis position (world); tool point measured by the probe (link5 pose)
cx0, cy0 = float(down['chop_x']), float(down['chop_y'])
ex = float(down['tool_x']) - tx; ey = float(down['tool_y']) - ty; ez = float(down['tool_z']) - tz
z0, z1, z2 = float(closed['chop_z']), float(lift['chop_z']), float(hold['chop_z'])
ok = (z1 - z0) > 0.03 and (z2 - z0) > 0.03
print(f"tool@down (sim) x={float(down['tool_x']):.4f} y={float(down['tool_y']):.4f} z={float(down['tool_z']):.4f}  "
      f"err_vs_target dx={ex*1000:+.1f} dy={ey*1000:+.1f} dz={ez*1000:+.1f} mm |e|={math.sqrt(ex*ex+ey*ey+ez*ez)*1000:.1f} mm")
print(f"chopstick@down x={cx0:.4f} y={cy0:.4f}  z closed={z0:.4f} lift={z1:.4f} hold={z2:.4f}  tilt hold={hold['chop_tilt_deg']}deg")
print(f"RESULT lift_dz={z1-z0:+.4f} m hold_dz={z2-z0:+.4f} m -> {'PASS' if ok else 'FAIL'}")
PY
    cat "$D/result.txt"; grep -q "PASS" "$D/result.txt" && pass=$((pass+1))
    python3 -I "$PKG/scripts/contact_summary.py" "$D/probe.csv"
    echo "warnings: requested-position=$(grep -a -c 'requested position' $D/launch.log) contact-points=$(grep -a -c 'deepest contact points' $D/launch.log) errors=$(grep -a -c -i 'error' $D/launch.log)"
  fi
  kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; sleep 2
done
echo "PASS COUNT: $pass / $n_trials   (pass = chopstick up > 3 cm at lift and after 3 s hold)"
echo "logs: $OUT"
