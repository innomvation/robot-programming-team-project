# Shared pick -> side-on approach -> lay-down -> home sequence (PLACE=lay, 10-31 2nd). Sourced, not run:
#   scripts/check_two_seats.sh   (sim, judged by the supervisor probe)
#   scripts/run_one_chopstick.sh (real robot or DRY_RUN, no Webots)
# Every robot command goes through scripts/robot_io.py (ROBOT_MODE=sim|real, DRY_RUN=1).
# Needs: PKG, TX TY TYAW (table pose, world), LIMO_Z, GRASP_ZW, ABOVE_DZ, LIFT_DZ, HIGH_ZB, GRIP_OPEN_MAX, GRIP_CLOSE,
#        GRIP_PRE_OPEN; optional OUT (probe.csv for the contact summary, sim only).
# 2026-11-02: side grasp (gripper 10 deg below horizontal, open above the target, straight down, close, straight up
#   until the stick bottom clears the cup rim, scripts/side_place.py pick) and the roll-over lay-down (side_place.py lay).
#   GRASP_PITCH_DEG=90 = the 10-31 top-down grasp (refused by the 11-02 real joint limits at the lift / lay-down).
# lay_trip K HX HY PX PY: chopstick K from the holder at world (HX, HY) to the seat point (PX, PY).
#   sets T_start T_closed T_place T_ret T_still T_home (clk), appends them to TIMES, sets ODOM_HOME_K.

IKPY="import sys,math; sys.path.insert(0,'$PKG/scripts'); import omx_ik as k"
ikq(){ python3 -I -c "$IKPY
x,y,z=$1,$2,$3; q1=k.q1_of(x,y); yaw=round(q1/(math.pi/2))*(math.pi/2)
print('['+', '.join('%.4f'%v for v in k.ik(x,y,z,yaw=yaw))+']')" 2>&1; }
is_real(){ [ "${ROBOT_MODE:-sim}" = real ]; }
# clk = sim time from /clock when TS_CLOCK=sim (check scripts, also with FAKE_REAL=1), else wall time on the real robot / DRY_RUN
no_clock(){ [ "${TS_CLOCK:-}" = sim ] && return 1; is_real || [ "${DRY_RUN:-0}" = 1 ]; }
# real mode: a failed step stops the robot and ends the run (sim keeps the old behaviour: report and go on)
abort(){ echo "ABORT: $*"; python3 "$PKG/scripts/robot_io.py" stop >/dev/null 2>&1; exit 1; }
must(){ "$@"; local rc=$?; [ $rc -ne 0 ] && is_real && abort "'$*' failed (rc=$rc)"; return $rc; }
odom(){ python3 "$PKG/scripts/odom_pose.py" 2>/dev/null; }
odom_read(){ read OX OY OYAW <<< "$(odom)"; if [ -z "$OX" ] || [ "$OX" = nan ]; then is_real && abort "no odom"; fi; }
clk(){ if no_clock; then date +%s.%N; return; fi
  timeout 8 ros2 topic echo /clock --once --qos-reliability best_effort --field clock 2>/dev/null | awk '$1=="sec:"{s=$2} $1=="nanosec:"{n=$2} END{printf "%.3f", s+n/1e9}'; }
arm(){ must python3 "$PKG/scripts/arm_move.py" "$1" "${2:-2}"; }
grip(){ must python3 "$PKG/scripts/gripper_cmd.py" "$1" "$2"; }
pause(){ [ "${DRY_RUN:-0}" = 1 ] && return; sleep "$1"; }   # DRY_RUN: no waiting
front_carry(){ python3 -I -c "import sys; sys.path.insert(0,'$PKG/scripts'); import side_place as s; print('%.4f %.4f' % s.FRONT_CARRY)"; }
side_grasp(){ python3 -I -c "import sys; sys.path.insert(0,'$PKG/scripts'); import side_place as s; sys.exit(0 if s.SIDE_GRASP else 1)"; }

lay_trip(){
  local k=$1 HX=$2 HY=$3 PX=$4 PY=$5
  local FCX FCY; read FCX FCY <<< "$(front_carry)"
  Q_HIGH_FRONT=$(ikq $FCX $FCY $HIGH_ZB)
  T_start=$(clk)
  odom_read; echo "odom at pick: x=$OX y=$OY yaw=$OYAW"
  read BHX BHY <<< "$(python3 -I -c "import math; c,s=math.cos(math.radians($OYAW)),math.sin(math.radians($OYAW)); dx,dy=$HX-$OX,$HY-$OY; print('%.4f %.4f'%(c*dx+s*dy,-s*dx+c*dy))")"
  if side_grasp; then
    PK=$(GRASP_ZW=$GRASP_ZW python3 -I "$PKG/scripts/side_place.py" pick $BHX $BHY $OX $OY $OYAW); OK=0; REASON=""; eval "$PK"
    echo "stick in base (from odom)=($BHX,$BHY)  side grasp: pitch $PK_PITCH_DEG deg, tool ($PK_TOOL), grasp z $PK_GRASP_ZW, lift z $PK_LIFT_ZW (world)  grasp=$PK_GRASP"
    if [ "$OK" != 1 ]; then
      echo "trip $k: pick refused: $REASON"; is_real && abort "pick refused: $REASON"; TIMES="$TIMES 0 0 0 0 0 0"; return 1; fi
    for N in $PK_SEQ; do
      eval "Q=\$$N"
      case $N in
        PK_HIGH) arm "$Q" 4; grip $GRIP_PRE_OPEN -$GRIP_PRE_OPEN;;
        PK_GRASP) arm "$Q" 2; pause 1; grip $GRIP_CLOSE $(python3 -I -c "print(-($GRIP_CLOSE))"); pause 1; T_closed=$(clk);;
        PK_FRONT) arm "$Q" 4; Q_HIGH_FRONT=$Q;;
        *) arm "$Q" 2;;
      esac
    done
    pause 1; T_carry=$(clk)
  else
  zg=$(python3 -I -c "print($GRASP_ZW-$LIMO_Z)")
  Q_ABOVE=$(ikq $BHX $BHY $(python3 -I -c "print($zg+$ABOVE_DZ)")); Q_GRASP=$(ikq $BHX $BHY $zg)
  Q_LIFT=$(ikq $BHX $BHY $(python3 -I -c "print($zg+$LIFT_DZ)")); Q_HIGH_SIDE=$(ikq $BHX $BHY $HIGH_ZB)
  echo "holder in base (from odom)=($BHX,$BHY)  ik grasp=$Q_GRASP"
  case "$Q_ABOVE$Q_GRASP$Q_LIFT$Q_HIGH_SIDE" in *rror*|*reach*)
    echo "trip $k: IK failed (pick)"; is_real && abort "IK failed (pick)"; TIMES="$TIMES 0 0 0 0 0 0"; return 1;; esac
  arm "$Q_ABOVE"; grip $GRIP_PRE_OPEN -$GRIP_PRE_OPEN; arm "$Q_GRASP"; pause 1
  grip $GRIP_CLOSE $(python3 -I -c "print(-($GRIP_CLOSE))"); pause 1; T_closed=$(clk)
  arm "$Q_LIFT"; arm "$Q_HIGH_SIDE" 3; arm "$Q_HIGH_FRONT" 4; pause 1; T_carry=$(clk)
  fi
  AP=$(python3 -I "$PKG/scripts/side_place.py" approach $PX $PY $TX $TY $TYAW); OK=0; eval "$AP"
  echo "side-on plan: sigma=$SIGMA waypoint S=($S_X,$S_Y) heading $S_YAW deg, leg L=$L m, final F=($F_X,$F_Y) heading $F_YAW deg"
  T_place=0; T_ret=0
  if [ "$OK" = 1 ]; then
    must python3 "$PKG/scripts/go_to_pose.py" $S_X $S_Y $S_YAW; pause 2
    odom_read; LEG=$(python3 -I "$PKG/scripts/side_place.py" leg $OX $OY $OYAW $PX $PY $TX $TY $TYAW $SIGMA); eval "$LEG"
    echo "odom at S: x=$OX y=$OY yaw=$OYAW -> leg L=$L (command $L_CMD, overshoot), edge distance now $V_CUR -> $V_O"
    echo "leg aimed at F: turn $AIM deg (tilt towards the table $TILT deg)"
    AIM_DONE=$AIM; python3 -I -c "import sys; sys.exit(0 if abs($AIM)>0.3 else 1)" && { must python3 "$PKG/scripts/turn_angle.py" $AIM 0.3; pause 1; }
    LEG_CMD=$L_CMD; must python3 "$PKG/scripts/drive_distance.py" $LEG_CMD 0.05; pause 2
    odom_read; LEG=$(python3 -I "$PKG/scripts/side_place.py" leg $OX $OY $OYAW $PX $PY $TX $TY $TYAW $SIGMA); eval "$LEG"
    TURN_DONE=$TURN; must python3 "$PKG/scripts/turn_angle.py" $TURN 0.3; pause 2
    odom_read; LAY=$(python3 -I "$PKG/scripts/side_place.py" lay $PX $PY $OX $OY $OYAW $TX $TY $TYAW); OK=0; eval "$LAY"
    echo "odom at place: x=$OX y=$OY yaw=$OYAW  lay-down from this pose: OK=$OK q1=$Q1_DEG deg, expected stick yaw $EXP_YAW deg ${REASON:+($REASON)}"
    if [ "$OK" = 1 ]; then
      for N in $L_SEQ; do
        [ "$N" = HIGH_FRONT ] && continue
        eval "Q=\$LQ_$N"
        case $N in SIDE_HIGH|SH2|HF2) arm "$Q" 4;; TILT*|ROLL*|PLACE) arm "$Q" 3;; *) arm "$Q" 2;; esac
        if [ "$N" = PLACE ]; then pause 1; T_place=$(clk); grip $GRIP_OPEN_MAX -$GRIP_OPEN_MAX; pause 1; fi
      done
      pause 1; T_ret=$(clk)
    else echo "trip $k: lay-down refused from the odom pose: $REASON"; T_place=$(clk); T_ret=$T_place; fi
    # leave: turn back onto the leg heading, reverse the leg, then home
    must python3 "$PKG/scripts/turn_angle.py" $(python3 -I -c "print(-($TURN_DONE))") 0.3; pause 1
    must python3 "$PKG/scripts/drive_distance.py" -$LEG_CMD 0.05 >/dev/null; pause 1
  else echo "trip $k: no side-on plan: $REASON"; T_place=$(clk); T_ret=$T_place; fi
  pause 3; T_still=$(clk)
  must python3 "$PKG/scripts/go_to_pose.py" 0 0 0; pause 2; T_home=$(clk)
  odom_read; echo "odom at home after trip $k: x=$OX y=$OY yaw=$OYAW"
  if [ -n "$OUT" ] && [ -f "$OUT/probe.csv" ]; then
    echo "trip $k grasp+carry window: $(python3 -I "$PKG/scripts/contact_summary.py" "$OUT/probe.csv" $T_start $T_carry)"
    echo "trip $k whole trip window:  $(python3 -I "$PKG/scripts/contact_summary.py" "$OUT/probe.csv" $T_start $T_home)"
  fi
  TIMES="$TIMES $T_start $T_closed $T_place $T_ret $T_still $T_home"
  eval "ODOM_HOME_$k=\"$OX $OY $OYAW\""
}
