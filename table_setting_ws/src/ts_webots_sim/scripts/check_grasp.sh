#!/usr/bin/env bash
# Reproducible grasp check for the Webots LIMO + OMX-F sim (headless).
# Runs a fixed sequence: above -> open -> descend -> close -> lift -> hold 3 s,
# then prints raw numbers (chopstick z from a supervisor probe, gripper joints, warning counts).
#
# usage: bash scripts/check_grasp.sh            (from table_setting_ws/src/ts_webots_sim or anywhere)
# needs: /opt/ros/jazzy, ~/webots_ros2_ws/install, ~/limo_ws/install (Jazzy-patched webots_ros2_limo)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
OUT=${GRASP_OUT:-/tmp/check_grasp_$$}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-83} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD=limo_omx_grasp.wbt GRASP_LOG="$OUT/probe.csv"
setsid ros2 launch "$PKG/launch/test_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 6   # let Webots open the world before attaching the probe
setsid "${WEBOTS_HOME}/webots-controller" --robot-name=grasp_probe "$PKG/controllers/grasp_probe/grasp_probe.py" > "$OUT/probe.log" 2>&1 & PPID_PROBE=$!
cleanup(){ kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 60); do n=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$n" -ge 4 ] && break; sleep 3; done
echo "controllers active: $n"
[ "$n" -ge 4 ] || { echo "FAIL: controllers not active"; tail -20 "$OUT/launch.log"; exit 1; }
clk(){ timeout 8 ros2 topic echo /clock --once --qos-reliability best_effort --field clock 2>/dev/null | awk '$1=="sec:"{s=$2} $1=="nanosec:"{n=$2} END{printf "%.3f", s+n/1e9}'; }
arm(){ timeout 10 ros2 topic pub -r 2 -t 3 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: $1, time_from_start: {sec: 2}}]}" >/dev/null 2>&1; sleep 2; }
grip(){ timeout 8 ros2 topic pub -r 5 -t 5 /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [$1, $2]}" >/dev/null 2>&1; sleep 1; }
gj(){ timeout 6 ros2 topic echo /joint_states --once --qos-reliability best_effort 2>/dev/null | python3 -I -c "
import sys,re,yaml
d=yaml.safe_load(sys.stdin.read().split('---')[0]); m=dict(zip(d['name'],d['position']))
print(' '.join('%s=%.4f'%(k,m[k]) for k in ['gripper_joint_1','gripper_joint_2','joint1','joint2','joint3','joint4','joint5'] if k in m))"; }
ABOVE="[0.0, 0.38, -0.256, 1.447, 0.0]"; GRASP="[0.0, 0.665, -0.123, 1.028, 0.0]"; LIFT="[0.0, 0.414, -0.183, 1.339, 0.0]"
OPEN_G1=${OPEN_G1:-0.5}; CLOSE_G1=${CLOSE_G1:--0.05}
sleep 3; T_start=$(clk)
arm "$ABOVE"; grip $OPEN_G1 -$OPEN_G1; T_above=$(clk)
arm "$GRASP"; T_down=$(clk)
grip $CLOSE_G1 $(python3 -I -c "print(-($CLOSE_G1))"); sleep 1; T_closed=$(clk); echo "joints after close: $(gj)"
arm "$LIFT"; sleep 1; T_lift=$(clk); echo "joints after lift:  $(gj)"
sleep 3; T_hold=$(clk); echo "joints after hold:  $(gj)"
echo "sim time: start=$T_start above=$T_above down=$T_down closed=$T_closed lift=$T_lift hold=$T_hold"
python3 -I - "$OUT/probe.csv" "$T_closed" "$T_lift" "$T_hold" <<'PY'
import csv,sys
rows=[r for r in csv.DictReader(open(sys.argv[1]))]
def at(t):
    t=float(t); r=min(rows,key=lambda r:abs(float(r['t'])-t)); return r
for name,t in (('closed',sys.argv[2]),('lift',sys.argv[3]),('hold',sys.argv[4])):
    r=at(t); print(f"chopstick @{name:6s} t={float(r['t']):7.2f}  x={float(r['chop_x']):.4f} y={float(r['chop_y']):.4f} z={float(r['chop_z']):.4f} tilt={r['chop_tilt_deg']}deg  limo_z={float(r['limo_z']):.4f}")
z0=float(at(sys.argv[2])['chop_z']); z1=float(at(sys.argv[3])['chop_z']); z2=float(at(sys.argv[4])['chop_z'])
print(f"RESULT lift_dz={z1-z0:+.4f} m  hold_dz={z2-z0:+.4f} m  ->", 'PASS' if (z1-z0)>0.03 and (z2-z0)>0.03 else 'FAIL', '(pass = chopstick up > 3 cm at lift and after 3 s hold)')
PY
L="$OUT/launch.log"
python3 -I "$PKG/scripts/contact_summary.py" "$OUT/probe.csv"
echo "warnings: total=$(grep -a -c 'WARNING' $L) requested-position=$(grep -a -c 'requested position' $L) contact-points=$(grep -a -c 'deepest contact points' $L) triangles=$(grep -a -c 'Too many triangles' $L) vertices=$(grep -a -c 'vertices' $L) errors=$(grep -a -c -i 'error' $L)"
echo "logs: $OUT"
