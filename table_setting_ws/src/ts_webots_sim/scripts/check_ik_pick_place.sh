#!/usr/bin/env bash
# Position-driven pick -> drive -> place check for the Webots LIMO + OMX-F sim (headless).
# Every arm pose comes from scripts/omx_ik.py (no hard-coded joints):
#   chopstick (cx,cy) on the side holder  -> IK above / grasp / lift / high
#   drive forward D m (odom, no Nav2)
#   place target (px,py) on the table (world) -> converted to the base frame with the ODOM pose
#   (what the robot believes) -> IK pre-place / place -> open wide -> lift open gripper -> back off.
# Prints raw per-trial numbers and a pass count.
#
# usage: bash scripts/check_ik_pick_place.sh
#        TRIALS="cx,cy,px,py,D ..." bash scripts/check_ik_pick_place.sh     (world frame, LIMO starts at 0,0)
#        FALL_DX / FALL_DY: release-point offset (see README "놓기 보정"), default from measured runs
#        MODE=stand|auto|lay  (default stand = safe standing release only. auto/lay use the lay-down release,
#                             which collides the wrist with the LIMO body (2026-10-30, arm collision checks) -> UNSAFE)
#        BASE=plan|fixed      (default plan: scripts/base_pose.py chooses drive D + turn-in-place yaw + nudge side so the
#                             standing release is in reach (ADR-4). fixed: frontal approach, yaw 0, drive D from TRIALS)
#        GRIP_OPEN_MAX        gripper opening cap at release (default 0.70 = real teleop range 0.02..0.70, Notion 트러블슈팅)
# Lay-down mode: the held stick is turned horizontal (gripper pitch 0, scripts/lay_place.py) at the carry height,
# lowered in small Cartesian steps until its axis is LAY_AXIS_CLEAR above the table top, then released lying
# (no fall). The drive distance is chosen so the stick centre ends LAY_CX ahead of the base (in reach).
# needs: /opt/ros/jazzy, ~/webots_ros2_ws/install, ~/limo_ws/install (Jazzy-patched webots_ros2_limo)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
OUT=${IKPP_OUT:-/tmp/check_ik_pick_place_$$}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} WEBOTS_WORLD=limo_omx_ik_pick_place.wbt
TRIALS=${TRIALS:-"-0.0096,0.2413,0.720,0.000,0.50 0.030,0.230,0.740,0.060,0.50 -0.050,0.220,0.700,0.030,0.50 0.000,0.200,0.760,0.080,0.55"}
LIMO_Z=0.145                         # LIMO base origin height (world)
GRASP_ZW=0.1617                      # tool point height for grasping (world), as in check_ik_grasp.sh
ABOVE_DZ=0.09; LIFT_DZ=0.07          # same as check_ik_grasp.sh
HIGH_ZB=0.1547                       # carry height (base frame) = the hand-tuned HIGH pose
TABLE_TOP=0.09; TX0=0.67; TX1=1.27; TY=0.40       # worlds/limo_omx_pick_place.wbt
GRIP_TO_BOTTOM=0.1567                # tool point -> chopstick bottom while held (grasp: tool 0.1617, bottom 0.005)
PLACE_MARGIN=${PLACE_MARGIN:-0.005}  # stick bottom this far above the table top at release
FALL_DX=${FALL_DX:-0.0}; NUDGE_DY=${NUDGE_DY:-0.05}
FALL_DY=${FALL_DY:-0.115}            # +y nudge: stick falls to +y by this much (measured, README "놓기 보정")
FALL_DY_NEG=${FALL_DY_NEG:-0.122}    # -y nudge: stick falls to -y by this much (measured 0.121, 0.124 m, README)
KX_NEG=${KX_NEG:-0.086}              # -y nudge also drifts -x by about KX_NEG * joint1 [m/rad] (measured 8.9, 8.4 cm/rad)
MODE=${MODE:-stand}; BASE=${BASE:-plan}; GRIP_OPEN_MAX=${GRIP_OPEN_MAX:-0.70}
LAY_AXIS_CLEAR=${LAY_AXIS_CLEAR:-0.024}  # lay-down: stick axis above the table top at release. The real finger meshes
                                     # reach 21.3 mm below the axis (follower_07 STL z +-21.3 mm), the sim pads only 9 mm,
                                     # so 24 mm keeps a real gripper off the table; the stick then drops ~21 mm lying flat.
LAY_CX=${LAY_CX:-0.235}              # lay-down: stick centre x in the base frame that the drive aims for
LAY_DMIN=0.30
SIDE=${SIDE:-auto}                   # auto | +1 | -1 : which way to nudge (auto = the side whose release point is nearer the base x-axis, fallback to the other if IK fails)
# safe drive limit: front of the LIMO = front wheel centre x 0.100 + radius 0.045 (protos/LimoOmx.proto);
# the wheel top (z 0.09) is above the table box bottom (z 0.05), so the wheel hits the near edge TX0.
LIMO_FRONT=0.145; DRIVE_CLEAR=${DRIVE_CLEAR:-0.005}; DRIVE_OVERSHOOT=0.015   # drive_distance.py stops ~1.4 cm late (measured)
MAX_D=$(python3 -I -c "print(round($TX0-$LIMO_FRONT-$DRIVE_CLEAR-$DRIVE_OVERSHOOT,3))")
IKPY="import sys,math; sys.path.insert(0,'$PKG/scripts'); import omx_ik as k"
ikq(){ python3 -I -c "$IKPY
x,y,z=$1,$2,$3; q1=math.atan2(y,x-k.J1[0]); yaw=round(q1/(math.pi/2))*(math.pi/2)
print('['+', '.join('%.4f'%v for v in k.ik(x,y,z,yaw=yaw))+']')" 2>&1; }
choose_side(){   # uses PX PY OX OY; sets S_USED BX BY ZP Q_PRE Q_PLACE Q_UP Q_NUDGE ORDER
ZP=$(python3 -I -c "print($TABLE_TOP+$GRIP_TO_BOTTOM+$PLACE_MARGIN-$LIMO_Z)"); ZPRE=$(python3 -I -c "print($ZP+0.05)"); ZUP=$(python3 -I -c "print($ZP+0.043)")
  rel_y(){ python3 -I -c "print($PY-$FALL_DY-${OY:-0} if $1>0 else $PY+$FALL_DY_NEG-${OY:-0})"; }
  BX0=$(python3 -I -c "print($PX-$FALL_DX-${OX:-0})")
  rel_x(){ if [ "$1" -gt 0 ]; then echo $BX0; else python3 -I -c "$IKPY
by=$2; q1=math.atan2(by,$BX0-k.J1[0]); print($BX0+$KX_NEG*q1)"; fi; }
  if [ "$SIDE" = auto ]; then
    A=$(python3 -I -c "print(1 if abs($(rel_y 1)) <= abs($(rel_y -1)) else -1)"); ORDER="$A $((-A))"
  else ORDER="$SIDE"; fi
  S_USED=""
  for S in $ORDER; do
    BY=$(rel_y $S); BX=$(rel_x $S $BY); NY=$(python3 -I -c "print($BY+($S)*$NUDGE_DY)")
    Q_PRE=$(ikq $BX $BY $ZPRE); Q_PLACE=$(ikq $BX $BY $ZP); Q_UP=$(ikq $BX $BY $ZUP); Q_NUDGE=$(ikq $BX $NY $ZP)
    case "$Q_PRE$Q_PLACE$Q_UP$Q_NUDGE" in *rror*|*reach*) echo "side $S: release ($BX,$BY) out of reach";; *) S_USED=$S; break;; esac
  done
}
lay_plan(){   # uses PX PY OX OY; sets L_OK (1/0), L_INFO, and L_<NAME> poses from scripts/lay_place.py
  ZL=$(python3 -I -c "print($TABLE_TOP+$LAY_AXIS_CLEAR-$LIMO_Z)")
  local out; out=$(python3 -I "$PKG/scripts/lay_place.py" $(python3 -I -c "print($PX-${OX:-0})") $(python3 -I -c "print($PY-${OY:-0})") $ZL 0.2096 -0.0016 $HIGH_ZB 2>&1)
  if grep -q '^ERROR' <<< "$out"; then L_OK=0; L_INFO=$(head -1 <<< "$out"); return; fi
  L_OK=1; L_INFO=$(head -1 <<< "$out"); L_SEQ_DOWN=""; L_SEQ_UP=""
  while read -r NAME Q; do
    case "$NAME" in Q1_DEG) ;; *) eval "L_$NAME=\"$Q\"";;
    esac
    case "$NAME" in TILT*|DOWN*|PRE|PLACE) L_SEQ_DOWN="$L_SEQ_DOWN $NAME";; UP|RAISE*) L_SEQ_UP="$L_SEQ_UP $NAME";; esac
  done <<< "$out"
}
python3 -I "$PKG/scripts/omx_ik.py" --selftest >/dev/null || { echo "FAIL: IK self-test"; exit 1; }
pass=0; n=0
for T in $TRIALS; do
  n=$((n+1)); IFS=, read CX CY PX PY D <<< "$T"; D=${D:-0.50}; DIR="$OUT/trial$n"; mkdir -p "$DIR"
  D_REQ=$D; D=$(python3 -I -c "print(min($D,$MAX_D))")
  python3 -I -c "import sys; sys.exit(0 if $D_REQ>$MAX_D else 1)" && echo "trial $n: drive clipped $D_REQ -> $D m (max $MAX_D: table near edge $TX0 - LIMO front $LIMO_FRONT - clearance $DRIVE_CLEAR - overshoot $DRIVE_OVERSHOOT)"
  zg=$(python3 -I -c "print($GRASP_ZW-$LIMO_Z)")
  Q_ABOVE=$(ikq $CX $CY $(python3 -I -c "print($zg+$ABOVE_DZ)")); Q_GRASP=$(ikq $CX $CY $zg)
  Q_LIFT=$(ikq $CX $CY $(python3 -I -c "print($zg+$LIFT_DZ)")); Q_HIGH_SIDE=$(ikq $CX $CY $HIGH_ZB)
  Q_HIGH_FRONT=$(ikq 0.2096 -0.0016 $HIGH_ZB)
  echo "=== trial $n  chopstick(world)=($CX,$CY)  place target(world)=($PX,$PY)  drive=$D m"
  echo "ik grasp=$Q_GRASP  high_side=$Q_HIGH_SIDE"
  case "$Q_ABOVE$Q_GRASP$Q_LIFT$Q_HIGH_SIDE" in *rror*|*reach*) echo "trial $n: IK failed (pick) -> FAIL"; continue;; esac
  OX=$(python3 -I -c "print($D+$DRIVE_OVERSHOOT)"); OY=0; S_USED=""; MODE_USED=""; L_INFO=""; YAW_PLAN=0
  if [ "$MODE" != lay ]; then
    if [ "$BASE" = plan ]; then PLAN=$(python3 -I "$PKG/scripts/base_pose.py" plan $PX $PY); else PLAN=$(python3 -I "$PKG/scripts/base_pose.py" fixed $PX $PY $D); fi
    eval "$PLAN"
    if [ "$OK" = 1 ]; then MODE_USED=stand; S_USED=$S; YAW_PLAN=$YAW_DEG; D=$(python3 -I -c "print(round($D,3))")
      echo "base plan ($BASE): drive D=$D m, turn yaw=$YAW_DEG deg, nudge side S=$S, release(base)=($BX,$BY), reach margin=$MARGIN m"
    else echo "base plan ($BASE): $REASON"; fi; REASON=""
  fi
  [ "$MODE" != stand ] && echo "WARNING: MODE=$MODE allows the lay-down release, which collides the wrist with the LIMO body (UNSAFE for the real robot)"
  if [ -z "$MODE_USED" ] && [ "$MODE" != stand ]; then
    D_LAY=$(python3 -I -c "print(round(min($MAX_D, max($LAY_DMIN, $PX-$LAY_CX-$DRIVE_OVERSHOOT)),3))")
    OX=$(python3 -I -c "print($D_LAY+$DRIVE_OVERSHOOT)"); lay_plan
    if [ "$L_OK" = 1 ]; then MODE_USED=lay; [ "$D_LAY" != "$D" ] && echo "trial $n: lay-down mode, drive set $D -> $D_LAY m (stick centre aimed at base x $LAY_CX)"; D=$D_LAY
    else echo "trial $n: lay-down also out of reach ($L_INFO)"; fi
  fi
  if [ -z "$MODE_USED" ]; then echo "trial $n: place target ($PX,$PY) unreachable (standing release on both sides${MODE:+, mode=$MODE}; lay-down: ${L_INFO:-not tried}) -> REFUSED (not run, counted as FAIL)"; continue; fi
  echo "pre-check: place reachable, mode=$MODE_USED${S_USED:+ side=$S_USED} drive=$D"
  setsid ros2 launch "$PKG/launch/test_launch.py" > "$DIR/launch.log" 2>&1 & LPID=$!
  sleep 6
  TRIAL_XY="$CX,$CY" GRASP_LOG="$DIR/probe.csv" setsid "${WEBOTS_HOME}/webots-controller" --robot-name=grasp_probe "$PKG/controllers/grasp_probe/grasp_probe.py" > "$DIR/probe.log" 2>&1 & PPID_PROBE=$!
  for i in $(seq 1 60); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 4 ] && break; sleep 3; done
  if [ "$c" -lt 4 ]; then echo "trial $n: controllers not active -> FAIL"; tail -5 "$DIR/launch.log"
  else
    clk(){ timeout 8 ros2 topic echo /clock --once --qos-reliability best_effort --field clock 2>/dev/null | awk '$1=="sec:"{s=$2} $1=="nanosec:"{n=$2} END{printf "%.3f", s+n/1e9}'; }
    arm(){ timeout 10 ros2 topic pub -r 2 -t 3 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: $1, time_from_start: {sec: ${2:-2}}}]}" >/dev/null 2>&1; sleep ${2:-2}; }
    grip(){ timeout 8 ros2 topic pub -r 5 -t 5 /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [$1, $2]}" >/dev/null 2>&1; sleep 1; }
    sleep 3
    arm "$Q_ABOVE"; grip 0.5 -0.5
    arm "$Q_GRASP"; sleep 1
    grip -0.05 0.05; sleep 1; T_closed=$(clk)
    arm "$Q_LIFT"; arm "$Q_HIGH_SIDE" 3; arm "$Q_HIGH_FRONT" 4; sleep 1; T_high=$(clk)
    DRV=$(python3 "$PKG/scripts/drive_distance.py" "$D" 0.05); echo "$DRV"; sleep 2
    OX=$(sed -n 's/.*odom_end x=\([-0-9.]*\) y=\([-0-9.]*\).*/\1/p' <<< "$DRV"); OY=$(sed -n 's/.*odom_end x=\([-0-9.]*\) y=\([-0-9.]*\).*/\2/p' <<< "$DRV"); OYAW=0
    if [ "$MODE_USED" = stand ] && python3 -I -c "import sys; sys.exit(0 if abs($YAW_PLAN)>0.05 else 1)"; then
      TRN=$(python3 "$PKG/scripts/turn_angle.py" "$YAW_PLAN" 0.3); echo "$TRN"; sleep 2
      OX=$(sed -n 's/.*odom_end x=\([-0-9.]*\) y=\([-0-9.]*\) yaw=\([-0-9.]*\).*/\1/p' <<< "$TRN")
      OY=$(sed -n 's/.*odom_end x=\([-0-9.]*\) y=\([-0-9.]*\) yaw=\([-0-9.]*\).*/\2/p' <<< "$TRN")
      OYAW=$(sed -n 's/.*odom_end x=\([-0-9.]*\) y=\([-0-9.]*\) yaw=\([-0-9.]*\).*/\3/p' <<< "$TRN")
    fi
    T_drive=$(clk)
    # place target -> base frame using the odom pose (no rotation: straight drive), shifted against the fall:
    #   side +1: nudge +y, stick falls +FALL_DY   -> release y = target - FALL_DY
    #   side -1: nudge -y, stick falls -FALL_DY_NEG -> release y = target + FALL_DY_NEG
    EXP_YAW=""
    if [ "$MODE_USED" = stand ]; then
      ZP=$(python3 -I -c "print($TABLE_TOP+$GRIP_TO_BOTTOM+$PLACE_MARGIN-$LIMO_Z)")
      D_RUN=$D; EV=$(python3 -I "$PKG/scripts/base_pose.py" eval $PX $PY $OX $OY $OYAW $S_USED); OK=0; eval "$EV"; D=$D_RUN
      [ "$OK" = 1 ] || { Q_PRE=error; echo "eval: $REASON"; }
      [ "$OK" = 1 ] && [ "$S" != "$S_USED" ] && echo "side switched $S_USED -> $S after the motion (odom pose)"; S_USED=${S:-$S_USED}
      echo "side=${S_USED:-none}  odom pose x=$OX y=$OY yaw=$OYAW deg"
      echo "place(base, from odom)=($BX,$BY,z=$ZP)  ik place=$Q_PLACE"
      REL_W=$(python3 -I -c "import math; c,s=math.cos(math.radians($OYAW)),math.sin(math.radians($OYAW)); print('%.4f %.4f'%($OX+c*$BX-s*$BY,$OY+s*$BX+c*$BY))" 2>/dev/null || echo "nan nan")
      case "$Q_PRE$Q_PLACE$Q_UP$Q_NUDGE" in
        *rror*|*reach*) echo "trial $n: IK failed (place) -> FAIL"; T_place=$(clk); T_open=$T_place; T_retreat=$T_place; sleep 3; T_end=$(clk);;
        *)
          arm "$Q_PRE" 3; arm "$Q_PLACE" 3; sleep 1; T_place=$(clk)
          grip $GRIP_OPEN_MAX -$GRIP_OPEN_MAX; sleep 1; T_open=$(clk)
          [ "$NUDGE_DY" != "0" ] && arm "$Q_NUDGE" 3
          arm "$Q_UP" 4; python3 "$PKG/scripts/drive_distance.py" -0.12 0.03 >/dev/null; arm "$Q_HIGH_FRONT" 3; sleep 1; T_retreat=$(clk)
          sleep 3; T_end=$(clk);;
      esac
      ZREL=$ZP
    else
      lay_plan; ZREL=$ZL; EXP_YAW=$(sed -n 's/^Q1_DEG \([-0-9.]*\).*/\1/p' <<< "$L_INFO")
      echo "mode=lay  stick centre(base, from odom x=$OX y=$OY)=($(python3 -I -c "print(round($PX-$OX,4))"),$(python3 -I -c "print(round($PY-$OY,4))"))  axis z=$ZL  $L_INFO"
      echo "lay poses: tilt0=$L_TILT0 pre=$L_PRE place=$L_PLACE"
      if [ "$L_OK" != 1 ]; then echo "trial $n: IK failed (lay place: $L_INFO) -> FAIL"; T_place=$(clk); T_open=$T_place; T_retreat=$T_place; sleep 3; T_end=$(clk)
      else
        for N in $L_SEQ_DOWN; do eval "Q=\$L_$N"; case $N in TILT*) arm "$Q" 3;; PLACE) arm "$Q" 3;; *) arm "$Q" 2;; esac; done
        sleep 1; T_place=$(clk)
        grip $GRIP_OPEN_MAX -$GRIP_OPEN_MAX; sleep 1; T_open=$(clk)
        for N in $L_SEQ_UP; do eval "Q=\$L_$N"; arm "$Q" 2; done
        python3 "$PKG/scripts/drive_distance.py" -0.12 0.03 >/dev/null; arm "$Q_HIGH_FRONT" 4; sleep 1; T_retreat=$(clk)
        sleep 3; T_end=$(clk)
      fi
    fi
    python3 -I - "$DIR/probe.csv" $T_closed $T_high $T_drive $T_place $T_open $T_retreat $T_end $PX $PY $TABLE_TOP $TX0 $TX1 $TY $D "$ZREL" "$LIMO_Z" "$MODE_USED" "$EXP_YAW" "${REL_W:-nan nan}" "$OX" "$OY" "${OYAW:-0}" <<'PY' > "$DIR/result.txt"
import csv, math, sys
rows = list(csv.DictReader(open(sys.argv[1])))
at = lambda t: min(rows, key=lambda r: abs(float(r['t']) - float(t)))
closed, high, drive, place, opn, retreat, end = (at(t) for t in sys.argv[2:9])
px, py, top, tx0, tx1, ty, dm, zp, limo_z = map(float, sys.argv[9:18])
mode = sys.argv[18]
exp_yaw = float(sys.argv[19]) if len(sys.argv) > 19 and sys.argv[19] else float('nan')
g = lambda r, k: float(r[k])
carried = g(drive, 'chop_z') - g(closed, 'chop_z') > 0.03
moved = g(drive, 'limo_x') - g(high, 'limo_x')
# intended tool point at release in the world = place target (minus fall offset) at height zp
tool_e = (g(place, 'tool_z') - (zp + limo_z)) * 1000
x, y, z = g(end, 'chop_x'), g(end, 'chop_y'), g(end, 'chop_z')
err = math.hypot(x - px, y - py)
on_table = tx0 <= x <= tx1 and abs(y) <= ty and top <= z <= top + 0.11
still = abs(z - g(retreat, 'chop_z')) < 0.003 and math.hypot(x - g(retreat, 'chop_x'), y - g(retreat, 'chop_y')) < 0.005
print(f"limo moved (probe) {moved:+.4f} m (target {dm:+.2f})   tool@place (sim) x={g(place,'tool_x'):.4f} y={g(place,'tool_y'):.4f} z={g(place,'tool_z'):.4f} (dz vs ik {tool_e:+.1f} mm)")
print(f"chopstick @place x={g(place,'chop_x'):.4f} y={g(place,'chop_y'):.4f} z={g(place,'chop_z'):.4f} tilt={place['chop_tilt_deg']}deg")
print(f"chopstick @end   x={x:.4f} y={y:.4f} z={z:.4f} tilt={end['chop_tilt_deg']}deg   target=({px:.3f},{py:.3f})  error={err*100:.1f} cm (dx={(x-px)*100:+.1f} dy={(y-py)*100:+.1f})")
rw = sys.argv[20].split() if len(sys.argv) > 20 else ['nan', 'nan']
ox, oy, oyaw = (float(v) for v in sys.argv[21:24]) if len(sys.argv) > 23 else (float('nan'),) * 3
ay = float(drive.get('limo_yaw_deg', 'nan'))
print(f"base pose after motion: odom x={ox:.4f} y={oy:.4f} yaw={oyaw:.2f}deg | actual (probe) x={g(drive,'limo_x'):.4f} y={g(drive,'limo_y'):.4f} yaw={ay:.2f}deg | diff {math.hypot(g(drive,'limo_x')-ox, g(drive,'limo_y')-oy)*100:.1f} cm, {ay-oyaw:+.2f} deg")
try:
    rwx, rwy = float(rw[0]), float(rw[1])
    c, s_ = math.cos(math.radians(oyaw)), math.sin(math.radians(oyaw))
    fx, fy = x - rwx, y - rwy
    print(f"fall (end - release point, base frame from odom): dx={(c*fx+s_*fy)*100:+.1f} dy={(-s_*fx+c*fy)*100:+.1f} cm")
except (ValueError, IndexError):
    pass
yaw = float(end.get('chop_yaw_deg', 'nan'))
yaw_err = abs(((yaw - exp_yaw) + 90) % 180 - 90)          # a stick has no head: compare headings mod 180
print(f"mode={mode}  chopstick yaw @end={yaw:.1f}deg  intended={exp_yaw:.1f}deg (along the arm)  yaw_err={yaw_err:.1f}deg")
print(f"carried={carried} on_table={on_table} still_3s={still}")
print('RESULT ->', 'PASS' if (carried and on_table and still and err <= 0.03) else 'FAIL')
PY
    cat "$DIR/result.txt"; grep -q "RESULT -> PASS" "$DIR/result.txt" && pass=$((pass+1))
    python3 -I "$PKG/scripts/contact_summary.py" "$DIR/probe.csv"
    echo "warnings: requested-position=$(grep -a -c 'requested position' $DIR/launch.log) contact-points=$(grep -a -c 'deepest contact points' $DIR/launch.log) errors=$(grep -a -c -i 'error' $DIR/launch.log)"
  fi
  kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; sleep 2
done
echo "PASS COUNT: $pass / $n   (pass = carried, ends on the table top within 3 cm of the place target, still for 3 s)"
echo "logs: $OUT"
