#!/usr/bin/env bash
# Reproducible pick -> drive forward -> place check for the Webots LIMO + OMX-F sim (headless).
# Sequence: (arm to the left, holder) above -> open -> descend -> close -> lift high -> turn arm forward
#           -> drive forward DRIVE_M (odom, no Nav2)
#           -> lower over the table -> open -> back off -> raise -> wait 3 s
# Prints raw numbers (chopstick pose from the supervisor probe, odom distance, joints, warnings).
#
# usage: bash scripts/check_pick_place.sh
# needs: /opt/ros/jazzy, ~/webots_ros2_ws/install, ~/limo_ws/install (Jazzy-patched webots_ros2_limo)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
OUT=${PLACE_OUT:-/tmp/check_pick_place_$$}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-85} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD=limo_omx_pick_place.wbt GRASP_LOG="$OUT/probe.csv"
DRIVE_M=${DRIVE_M:-0.50}; DRIVE_V=${DRIVE_V:-0.05}
# table in worlds/limo_omx_pick_place.wbt: top surface z=0.09, x in [0.67, 1.27], y in [-0.40, 0.40]
TABLE_TOP=0.09; TX0=0.67; TX1=1.27; TY=0.40
setsid ros2 launch "$PKG/launch/test_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 6
setsid "${WEBOTS_HOME}/webots-controller" --robot-name=grasp_probe "$PKG/controllers/grasp_probe/grasp_probe.py" > "$OUT/probe.log" 2>&1 & PPID_PROBE=$!
cleanup(){ kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 60); do n=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$n" -ge 4 ] && break; sleep 3; done
echo "controllers active: $n"
[ "$n" -ge 4 ] || { echo "FAIL: controllers not active"; tail -20 "$OUT/launch.log"; exit 1; }
clk(){ timeout 8 ros2 topic echo /clock --once --qos-reliability best_effort --field clock 2>/dev/null | awk '$1=="sec:"{s=$2} $1=="nanosec:"{n=$2} END{printf "%.3f", s+n/1e9}'; }
arm(){ timeout 10 ros2 topic pub -r 2 -t 3 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: $1, time_from_start: {sec: ${2:-2}}}]}" >/dev/null 2>&1; sleep ${2:-2}; }
grip(){ timeout 8 ros2 topic pub -r 5 -t 5 /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [$1, $2]}" >/dev/null 2>&1; sleep 1; }
# same grasp poses as check_grasp.sh; HIGH/PLACE keep the gripper vertical (joint2+joint3+joint4 = 1.57)
# the holder is on the LIMO's left (joint1 = +90 deg), the table straight ahead (joint1 = 0)
S=1.5708
ABOVE="[$S, 0.38, -0.256, 1.447, 0.0]"; GRASP="[$S, 0.665, -0.123, 1.028, 0.0]"; LIFT="[$S, 0.414, -0.183, 1.339, 0.0]"
HIGH_SIDE="[$S, 0.163, -0.243, 1.650, 0.0]"
HIGH=${HIGH:-"[0.0, 0.163, -0.243, 1.650, 0.0]"}; PLACE=${PLACE:-"[0.0, 0.324, -0.204, 1.450, 0.0]"}
PLACE_UP="[0.0, 0.163, -0.243, 1.650, 0.0]"
PLACE_TILT=${PLACE_TILT:-$PLACE}   # optional wrist pitch before release; default = no pitch (upright)
OPEN_G1=${OPEN_G1:-0.5}; CLOSE_G1=${CLOSE_G1:--0.05}
sleep 3; T0=$(clk)
arm "$ABOVE"; grip $OPEN_G1 -$OPEN_G1
arm "$GRASP"
grip $CLOSE_G1 $(python3 -I -c "print(-($CLOSE_G1))"); sleep 1; T_closed=$(clk)
arm "$LIFT"; arm "$HIGH_SIDE" 3; arm "$HIGH" 4; sleep 1; T_high=$(clk)
python3 "$PKG/scripts/drive_distance.py" "$DRIVE_M" "$DRIVE_V"; sleep 2; T_drive=$(clk)
arm "$PLACE" 3
# optional wrist pitch before letting go (PLACE_TILT). Tried joint4 +0.5 (stick moves back toward the robot)
# and -0.5 (8 cm deeper, but opening the fingers around the tilted stick blew up the physics) -> default upright
[ "$PLACE_TILT" != "$PLACE" ] && arm "$PLACE_TILT" 3
sleep 1; T_lower=$(clk)
RELEASE_G1=${RELEASE_G1:-0.9}   # open wider than for the approach so the finger pads clear the stick
grip $RELEASE_G1 -$RELEASE_G1; sleep 1; T_open=$(clk)
# release: open wide, lift the open gripper slowly a few cm (PLACE_UP), back off, then raise.
# (raising fast with a narrow opening dragged the pads up the stick and flung it; backing off with the pads
#  still beside the stick pulled it off the table)
arm "$PLACE_UP" 4; python3 "$PKG/scripts/drive_distance.py" -0.12 0.03 >/dev/null; arm "$HIGH" 3; sleep 1; T_retreat=$(clk)
sleep 3; T_end=$(clk)
echo "sim time: start=$T0 closed=$T_closed high=$T_high drive=$T_drive lower=$T_lower open=$T_open retreat=$T_retreat end=$T_end"
python3 -I - "$OUT/probe.csv" $T_closed $T_high $T_drive $T_lower $T_open $T_retreat $T_end $TABLE_TOP $TX0 $TX1 $TY "$DRIVE_M" <<'PY'
import csv,sys
rows=[r for r in csv.DictReader(open(sys.argv[1]))]
def at(t):
    t=float(t); return min(rows,key=lambda r:abs(float(r['t'])-t))
names=['closed','high','drive','lower','open','retreat','end']
pts={}
for name,t in zip(names,sys.argv[2:9]):
    r=at(t); pts[name]=r
    print(f"chopstick @{name:7s} t={float(r['t']):7.2f}  x={float(r['chop_x']):.4f} y={float(r['chop_y']):.4f} z={float(r['chop_z']):.4f} tilt={r['chop_tilt_deg']}deg  limo_x={float(r['limo_x']):.4f}")
top,tx0,tx1,ty,dm=map(float,sys.argv[9:14])
g=lambda n,k: float(pts[n][k])
carried = g('drive','chop_z')-g('closed','chop_z') > 0.03 and abs((g('drive','chop_x')-g('high','chop_x'))-(g('drive','limo_x')-g('high','limo_x'))) < 0.02
x,y,z=g('end','chop_x'),g('end','chop_y'),g('end','chop_z')
on_table = tx0 <= x <= tx1 and abs(y) <= ty and top <= z <= top+0.11
still = abs(z-g('retreat','chop_z')) < 0.003 and abs(x-g('retreat','chop_x')) < 0.005 and abs(y-g('retreat','chop_y')) < 0.005
lying = z < top+0.01
print(f"limo moved (probe): {g('drive','limo_x')-g('high','limo_x'):+.4f} m  (target {dm:+.2f} m)")
print(f"carried while driving: {carried}   on table top: {on_table} (z={z:.4f}, top={top:.3f}, {'lying' if lying else 'standing/leaning'})   still for 3 s: {still}")
print('RESULT ->', 'PASS' if (carried and on_table and still) else 'FAIL', '(pass = carried while driving, ends on the table top inside its area, still for 3 s)')
PY
L="$OUT/launch.log"
python3 -I "$PKG/scripts/contact_summary.py" "$OUT/probe.csv"
echo "warnings: total=$(grep -a -c 'WARNING' $L) requested-position=$(grep -a -c 'requested position' $L) contact-points=$(grep -a -c 'deepest contact points' $L) vertices=$(grep -a -c 'vertices' $L) errors=$(grep -a -c -i 'error' $L)"
echo "logs: $OUT"
