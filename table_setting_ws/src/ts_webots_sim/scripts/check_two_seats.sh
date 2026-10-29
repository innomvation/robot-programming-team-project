#!/usr/bin/env bash
# Two-seat setting check for the Webots LIMO + OMX-F sim (headless) — the Sprint demo task in simulation.
# One Webots run, two trips (no restart in between, so odom drift accumulates like on the real robot):
#   seat geometry from the table pose (scripts/seats.py, ADR-3: 80x60 table, seats 40x30, robot-side seats 1 and 2)
#   trip k: pick chopstick k from its side holder (holder position -> base frame with the ODOM pose)
#           -> approach lane (sideways to the seat's y when it is far off the start line, scripts/go_to_pose.py)
#           -> base pose (scripts/base_pose.py plan, ADR-4) -> standing release (gripper <= 0.70)
#           -> back off -> return home (0, 0, 0) by odom
# Prints raw numbers per seat (target, final chopstick xyz, error, inside-seat, still 3 s), odom-vs-actual drift
# at home after each trip, arm-contact flags, warnings, and an overall PASS (both chopsticks inside their seats,
# error <= 3 cm, still).
# usage: bash scripts/check_two_seats.sh      (needs /opt/ros/jazzy, ~/webots_ros2_ws/install, ~/limo_ws/install)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
OUT=${SEATS_OUT:-/tmp/check_two_seats_$$}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-99} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD=limo_omx_two_seats.wbt
HOLDERS=${HOLDERS:-"-0.040,0.225 0.030,0.230"}       # worlds/limo_omx_two_seats.wbt DEF HOLDER / HOLDER2 (world)
LIMO_Z=0.145; GRASP_ZW=0.1617; ABOVE_DZ=0.09; LIFT_DZ=0.07; HIGH_ZB=0.1547   # as check_ik_pick_place.sh
GRIP_OPEN_MAX=${GRIP_OPEN_MAX:-0.70}; NUDGE_DY=${NUDGE_DY:-0.05}
IKPY="import sys,math; sys.path.insert(0,'$PKG/scripts'); import omx_ik as k"
ikq(){ python3 -I -c "$IKPY
x,y,z=$1,$2,$3; q1=math.atan2(y,x-k.J1[0]); yaw=round(q1/(math.pi/2))*(math.pi/2)
print('['+', '.join('%.4f'%v for v in k.ik(x,y,z,yaw=yaw))+']')" 2>&1; }
odom(){ python3 "$PKG/scripts/odom_pose.py" 2>/dev/null; }
clk(){ timeout 8 ros2 topic echo /clock --once --qos-reliability best_effort --field clock 2>/dev/null | awk '$1=="sec:"{s=$2} $1=="nanosec:"{n=$2} END{printf "%.3f", s+n/1e9}'; }
arm(){ timeout 10 ros2 topic pub -r 2 -t 3 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: $1, time_from_start: {sec: ${2:-2}}}]}" >/dev/null 2>&1; sleep ${2:-2}; }
grip(){ timeout 8 ros2 topic pub -r 5 -t 5 /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [$1, $2]}" >/dev/null 2>&1; sleep 1; }
python3 -I "$PKG/scripts/omx_ik.py" --selftest >/dev/null || { echo "FAIL: IK self-test"; exit 1; }

setsid ros2 launch "$PKG/launch/test_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 6
GRASP_LOG="$OUT/probe.csv" setsid "${WEBOTS_HOME}/webots-controller" --robot-name=grasp_probe "$PKG/controllers/grasp_probe/grasp_probe.py" > "$OUT/probe.log" 2>&1 & PPID_PROBE=$!
cleanup(){ kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 60); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 4 ] && break; sleep 3; done
echo "controllers active: $c"; [ "$c" -ge 4 ] || { echo "FAIL: controllers not active"; tail -5 "$OUT/launch.log"; exit 1; }
sleep 3
# table pose from the probe (on the real robot: from the camera)
read TX TY TYAW <<< "$(python3 -I -c "
import csv; r=[x for x in csv.DictReader(open('$OUT/probe.csv')) if x.get('table_x') not in (None,'','nan')][-1]
print(r['table_x'], r['table_y'], r['table_yaw_deg'])")"
echo "table pose (probe): x=$TX y=$TY yaw=$TYAW deg"
SEATS=$(python3 -I "$PKG/scripts/seats.py" $TX $TY $TYAW); eval "$SEATS"
echo "$SEATS" | sed 's/^/seat geometry: /'
Q_HIGH_FRONT=$(ikq 0.2096 -0.0016 $HIGH_ZB)
k=0; TIMES=""
for H in $HOLDERS; do
  k=$((k+1)); IFS=, read HX HY <<< "$H"
  eval "PX=\$SEAT${k}_PX; PY=\$SEAT${k}_PY; LANE=\$SEAT${k}_LANE; SOK=\$SEAT${k}_OK"
  echo "=== trip $k: chopstick $k from holder ($HX,$HY) -> seat $k point ($PX,$PY)  lane y=$LANE"
  if [ "$SOK" != 1 ]; then echo "trip $k: seat $k has no reachable point -> REFUSED"; TIMES="$TIMES 0 0 0 0 0"; continue; fi
  read OX OY OYAW <<< "$(odom)"; echo "odom at pick: x=$OX y=$OY yaw=$OYAW"
  read BHX BHY <<< "$(python3 -I -c "import math; c,s=math.cos(math.radians($OYAW)),math.sin(math.radians($OYAW)); dx,dy=$HX-$OX,$HY-$OY; print('%.4f %.4f'%(c*dx+s*dy,-s*dx+c*dy))")"
  zg=$(python3 -I -c "print($GRASP_ZW-$LIMO_Z)")
  Q_ABOVE=$(ikq $BHX $BHY $(python3 -I -c "print($zg+$ABOVE_DZ)")); Q_GRASP=$(ikq $BHX $BHY $zg)
  Q_LIFT=$(ikq $BHX $BHY $(python3 -I -c "print($zg+$LIFT_DZ)")); Q_HIGH_SIDE=$(ikq $BHX $BHY $HIGH_ZB)
  echo "holder in base (from odom)=($BHX,$BHY)  ik grasp=$Q_GRASP"
  case "$Q_ABOVE$Q_GRASP$Q_LIFT$Q_HIGH_SIDE" in *rror*|*reach*) echo "trip $k: IK failed (pick)"; TIMES="$TIMES 0 0 0 0 0"; continue;; esac
  arm "$Q_ABOVE"; grip 0.5 -0.5; arm "$Q_GRASP"; sleep 1
  grip -0.05 0.05; sleep 1; T_closed=$(clk)
  arm "$Q_LIFT"; arm "$Q_HIGH_SIDE" 3; arm "$Q_HIGH_FRONT" 4; sleep 1
  if python3 -I -c "import sys; sys.exit(0 if abs($LANE)>1e-6 else 1)"; then
    python3 "$PKG/scripts/go_to_pose.py" 0 $LANE 0; sleep 2
  fi
  eval "D=\$SEAT${k}_D; YAW_DEG=\$SEAT${k}_YAW; S=\$SEAT${k}_S"
  read LX LY LYAW <<< "$(odom)"
  RP=$(python3 -I "$PKG/scripts/seats.py" plan $PX $PY $LX $LY $TX $TY $TYAW); OK=0; eval "$RP"
  [ "$OK" = 1 ] || { echo "trip $k: re-plan from the lane pose ($LX,$LY) failed: $REASON -> keep the first plan"; eval "D=\$SEAT${k}_D; YAW_DEG=\$SEAT${k}_YAW; S=\$SEAT${k}_S"; }
  echo "base plan (seats.py, re-planned from the lane pose x=$LX y=$LY yaw=$LYAW): drive D=$D m, turn yaw=$YAW_DEG deg, nudge side S=$S (release point on the table)"
  python3 "$PKG/scripts/drive_distance.py" "$D" 0.05; sleep 2
  python3 -I -c "import sys; sys.exit(0 if abs($YAW_DEG)>0.05 else 1)" && { python3 "$PKG/scripts/turn_angle.py" "$YAW_DEG" 0.3; sleep 2; }
  read OX OY OYAW <<< "$(odom)"; S_PLAN=$S
  EV=$(python3 -I "$PKG/scripts/base_pose.py" eval $PX $PY $OX $OY $OYAW $S_PLAN); OK=0; eval "$EV"
  [ "$OK" = 1 ] && [ "$S" != "$S_PLAN" ] && { OK=0; REASON="release side $S_PLAN out of reach from the odom pose (the other side would put the release point off the table)"; }
  echo "odom at place: x=$OX y=$OY yaw=$OYAW  release(base)=($BX,$BY) side=$S"
  if [ "$OK" != 1 ]; then echo "trip $k: IK failed (place): $REASON"; T_place=$(clk); T_ret=$T_place
    python3 "$PKG/scripts/drive_distance.py" -0.12 0.03 >/dev/null   # back off before turning (the front wheels are ~0 cm from the table)
  else
    arm "$Q_PRE" 3; arm "$Q_PLACE" 3; sleep 1; T_place=$(clk)
    grip $GRIP_OPEN_MAX -$GRIP_OPEN_MAX; sleep 1
    arm "$Q_NUDGE" 3; arm "$Q_UP" 4
    python3 "$PKG/scripts/drive_distance.py" -0.12 0.03 >/dev/null; arm "$Q_HIGH_FRONT" 3; sleep 1; T_ret=$(clk)
  fi
  sleep 3; T_still=$(clk)
  python3 "$PKG/scripts/go_to_pose.py" 0 0 0; sleep 2; T_home=$(clk)
  read OX OY OYAW <<< "$(odom)"; echo "odom at home after trip $k: x=$OX y=$OY yaw=$OYAW"
  TIMES="$TIMES $T_closed $T_place $T_ret $T_still $T_home"
  eval "ODOM_HOME_$k=\"$OX $OY $OYAW\""
done
sleep 2; T_end=$(clk)
python3 -I - "$OUT/probe.csv" "$PKG/scripts" "$TX" "$TY" "$TYAW" "$SEAT1_PX" "$SEAT1_PY" "$SEAT2_PX" "$SEAT2_PY" "$T_end" "$ODOM_HOME_1" "$ODOM_HOME_2" $TIMES <<'PY' | tee "$OUT/result.txt"
import csv, math, sys
sys.path.insert(0, sys.argv[2]); import seats as st
rows = list(csv.DictReader(open(sys.argv[1])))
at = lambda t: min(rows, key=lambda r: abs(float(r['t']) - float(t)))
tx, ty, tyaw = map(float, sys.argv[3:6]); g = st.geometry(tx, ty, tyaw)
tgt = {1: (float(sys.argv[6]), float(sys.argv[7])), 2: (float(sys.argv[8]), float(sys.argv[9]))}
t_end = float(sys.argv[10]); home = {1: sys.argv[11].split(), 2: sys.argv[12].split()}
T = [float(v) for v in sys.argv[13:]]
pre = {1: 'chop_', 2: 'chop2_'}
f = lambda r, k: float(r[k])
allok = True
for k in (1, 2):
    tc, tp, tr, ts, th = T[5 * (k - 1): 5 * k]
    c = pre[k]
    if tc == 0:
        print(f"seat {k}: not run"); allok = False; continue
    closed, ret, still, end = at(tc), at(tr), at(ts), at(t_end)
    x, y, z = f(still, c + 'x'), f(still, c + 'y'), f(still, c + 'z')
    xe, ye, ze = f(end, c + 'x'), f(end, c + 'y'), f(end, c + 'z')
    px, py = tgt[k]
    err = math.hypot(x - px, y - py); err_end = math.hypot(xe - px, ye - py)
    ins, ins_end = st.inside(g, k, x, y), st.inside(g, k, xe, ye)
    on_top = 0.09 <= z <= 0.20
    stl = math.hypot(x - f(ret, c + 'x'), y - f(ret, c + 'y')) < 0.005 and abs(z - f(ret, c + 'z')) < 0.003
    moved_later = math.hypot(xe - x, ye - y)
    ok = ins and ins_end and on_top and stl and err <= 0.03 and err_end <= 0.03
    allok &= ok
    print(f"seat {k}: target=({px:.3f},{py:.3f})  chopstick after release x={x:.4f} y={y:.4f} z={z:.4f} tilt={still[c+'tilt_deg']}deg"
          f"  error={err*100:.1f} cm (dx={(x-px)*100:+.1f} dy={(y-py)*100:+.1f})  inside_seat={ins}  still_3s={stl}")
    print(f"seat {k}: at the end of the run x={xe:.4f} y={ye:.4f} z={ze:.4f}  error={err_end*100:.1f} cm  inside_seat={ins_end}  moved_after_release={moved_later*100:.1f} cm  -> {'OK' if ok else 'NOT OK'}")
for k in (1, 2):
    tc, tp, tr, ts, th = T[5 * (k - 1): 5 * k]
    if th == 0 or len(home[k]) < 3:
        continue
    r = at(th); ox, oy, oyaw = map(float, home[k])
    ax, ay, ayaw = f(r, 'limo_x'), f(r, 'limo_y'), f(r, 'limo_yaw_deg')
    print(f"drift at home after trip {k}: odom x={ox:+.4f} y={oy:+.4f} yaw={oyaw:+.2f}deg | actual x={ax:+.4f} y={ay:+.4f} yaw={ayaw:+.2f}deg"
          f" | error {math.hypot(ax-ox, ay-oy)*100:.1f} cm, {((ayaw-oyaw+180)%360)-180:+.2f} deg")
print('RESULT ->', 'PASS' if allok else 'FAIL', '(pass = both chopsticks inside their seats, error <= 3 cm, still after release and at the end)')
PY
python3 -I "$PKG/scripts/contact_summary.py" "$OUT/probe.csv"
L="$OUT/launch.log"
echo "warnings: requested-position=$(grep -a -c 'requested position' $L) contact-points=$(grep -a -c 'deepest contact points' $L) errors=$(grep -a -c -i 'error' $L)"
echo "logs: $OUT"
