# Paper-cup demo sequence (2026-11-02). Sourced, not run, AFTER scripts/lay_trip.sh (its helpers: odom_read, clk,
# must, abort, is_real) by:
#   scripts/check_cups.sh (sim, judged by the supervisor probe)
#   scripts/run_cups.sh   (real robot or DRY_RUN, no Webots)
# Needs: PKG, TX TY TYAW (table pose, world). Plans come from scripts/cups.py (real joint limits + collision model).
# cup_task (layout STAND - LIMO - TABLE, config cups.park_x / place_dx):
#   drive straight in from the start (config origin) to the pick spot (stand on the left), pick the top cup from above,
#   GRASP CHECK (gripper position after closing + 2 cm lift; on failure open, go back up, retry once), swing the arm
#   through the front to above where the cup spot will be, drive place_dx forward HOLDING the cup, place it mouth down
#   at the cup spot (table on the right), back out to the start. CUPS_N=3: the same for each cup (back to the pick spot
#   between cups).
# 11-02 speed: every phase is ONE scripts/arm_seq.py process (multi-point trajectories, no re-publishing, no pauses);
#   sim-time marks (MARK lines) give the phase times. Sets CUP_TIMES="T_start T_lifted T_released T_up" per cup, CUP_DONE,
#   CUP_MARKS ("name=time ...").

# Real robot (11-03 floor test, wheels on the floor): 60 cm -> 62 cm, 50 cm -> 52 cm (straight, odom said 60.5 / 50.5),
# and the odom y/yaw drifted (+14 cm "sideways" in 50 cm while the robot went straight). So in real mode:
# each straight drive is shortened by REAL_DRIVE_TRIM, odom x is scaled by REAL_ODOM_SCALE (actual/odom), and the
# plan assumes the robot stayed on the start line (y 0, yaw 0) unless REAL_STRAIGHT=0.
REAL_DRIVE_TRIM=${REAL_DRIVE_TRIM:-0.02}; REAL_ODOM_SCALE=${REAL_ODOM_SCALE:-1.025}; REAL_STRAIGHT=${REAL_STRAIGHT:-1}
trim(){ if is_real; then python3 -I -c "d=$1; t=$REAL_DRIVE_TRIM; print('%.4f' % ((d-t) if d>t else (d+t) if d<-t else 0.0))"; else echo "$1"; fi; }
plan_pose(){ odom_read; if is_real && [ "$REAL_STRAIGHT" = 1 ]; then OX=$(python3 -I -c "print('%.4f' % ($OX*$REAL_ODOM_SCALE))"); OY=0.0000; OYAW=0.000; fi; }

# run one arm_seq spec, echo its output, keep the MARK times; returns arm_seq's exit code (3 = grasp check failed)
seq_run(){
  local out rc
  out=$(python3 "$PKG/scripts/arm_seq.py" "$1"); rc=$?
  echo "$out"
  while read -r _ name t; do [ -n "$name" ] && [ -n "$t" ] || continue; CUP_MARKS="$CUP_MARKS $name=$t"; eval "MARK_$name=$t"; done <<< "$(echo "$out" | grep '^MARK ')"
  return $rc
}
# "A T" step through the named poses (Q vars) in T seconds total (one trajectory)
poses(){ local t=$1; shift; local qs="" N Q; for N in "$@"; do eval "Q=\$$N"; qs="$qs${qs:+;}$Q"; done
  echo "A $t $qs"; }
# names in $1 (space list) matching a prefix pattern
pick_names(){ local pat=$1 list=$2 out="" N; for N in $list; do case $N in $pat) out="$out $N";; esac; done; echo $out; }

cup_task(){
  local PLAN; PLAN=$(python3 -I "$PKG/scripts/cups.py" plan $TX $TY $TYAW) || { echo "FAIL: cups.py plan"; is_real && abort "cups.py plan"; return 1; }
  eval "$PLAN"
  eval "$(python3 -I -c "
import sys; sys.path.insert(0, '$PKG/scripts'); import cups as c; u = c.CU
print('SEG=%s SWING=%s CLOSE_T=%s V_DRIVE=%s V_CARRY=%s A_DRIVE=%s A_CARRY=%s' % (u['seg_time'], u['swing_time'],
      u['close_time'], u['drive_speed'], u['carry_speed'], u['drive_acc'], u['carry_acc']))")"
  echo "cups: moving $CUP_N, stand ($TRAY_X, $TRAY_Y), pyramid ($PYR_X, $PYR_Y), pick spot x $PARK_X, place spot +$PLACE_DX m, edges to wheels: table $TABLE_WHEEL_CLEAR stand $TRAY_WHEEL_CLEAR m, cup spot offset ($CUP_SPOT_DX, $CUP_SPOT_DY)"
  for kk in $(seq 1 $CUP_N); do eval "echo \"cup $kk: start (\$CUP${kk}_X, \$CUP${kk}_Y, rim z \$CUP${kk}_Z) -> target (\$TGT${kk}_X, \$TGT${kk}_Y)\""; done
  CUP_TIMES=""; CUP_DONE=0; CUP_MARKS=""; local Q_LAST="" D
  T_TASK0=$(clk); CUP_MARKS="start=$T_TASK0"
  for kk in $(seq 1 $CUP_N); do
    plan_pose
    D=$(python3 -I -c "print('%.4f' % ($PARK_X - $OX))")
    echo "=== cup $kk: drive straight $D m to the pick spot (base x $PARK_X), stand on the left"
    DRIVE_ACC=$A_DRIVE must python3 "$PKG/scripts/drive_distance.py" $(trim $D) $V_DRIVE
    plan_pose; echo "cup $kk: odom at pick x=$OX y=$OY yaw=$OYAW"
    local try ok=0 PK
    for try in 1 2; do
      OK=0; REASON=""; PK=$(python3 -I "$PKG/scripts/cups.py" pick $kk $OX $OY $OYAW "$Q_LAST"); eval "$PK"
      if [ "$OK" != 1 ]; then echo "cup $kk: pick REFUSED: $REASON"; is_real && abort "pick refused"; break; fi
      echo "cup $kk: pick pitch $PITCH deg (joint margin $MARGIN rad), grasp z $GRASP_ZW, lift z $LIFT_ZW, carry z $CARRY_ZW, close $GRIP_CLOSE_K, check >= $GRASP_MIN (try $try)"
      local S_HIGH S_DOWN S_UP
      local HA; HA=$(pick_names 'PK_A*' "$PK_SEQ")
      if [ -n "$HA" ]; then S_HIGH=$(poses $SWING $HA PK_HIGH); else S_HIGH=$(poses $(python3 -I -c "print(2*$SEG)") PK_HIGH); fi
      S_DOWN=$(poses $SEG $(pick_names 'PK_D*' "$PK_SEQ") PK_GRASP)
      S_UP=$(poses $SEG $(pick_names 'PK_L*' "$PK_SEQ") $(pick_names 'PK_U*' "$PK_SEQ") PK_LIFT PK_CARRY)
      local GMIN=$GRASP_MIN
      [ "${GRASP_TEST_FAIL_ONCE:-0}" = 1 ] && [ $try = 1 ] && GMIN=9.9   # test switch: force the first check to fail
      seq_run "M pick$kk | $S_HIGH | G $GRIP_OPEN_CUP 0 | $S_DOWN | G $GRIP_CLOSE_K $CLOSE_T $GRIP_OPEN_CUP | A $(python3 -I -c "print('%.2f' % ($SEG/2))") $PK_CHECK | C $GMIN | M lifted$kk | $S_UP | M carry$kk"
      local rc=$?
      if [ $rc = 0 ]; then ok=1; break; fi
      if [ $rc = 3 ]; then
        echo "cup $kk: GRASP CHECK FAILED (try $try) -> open, back up$([ $try = 1 ] && echo ', retry once')"
        seq_run "G $GRIP_OPEN_CUP 0 | A $SEG $PK_HIGH"
        Q_LAST=$PK_HIGH; odom_read
      else
        is_real && abort "arm step failed (rc=$rc)"; break
      fi
    done
    if [ $ok != 1 ]; then is_real && abort "cup $kk not grasped"; CUP_TIMES="$CUP_TIMES ${MARK_pick1:-0} 0 0 0"; break; fi
    eval "TL=\$MARK_lifted$kk; T0=\$MARK_pick$kk"
    # swing to above the cup spot as it will be after the drive (still at the pick spot)
    OK=0; REASON=""; eval "$(python3 -I "$PKG/scripts/cups.py" carry $kk $OX $OY $OYAW $TX $TY $TYAW "$PK_CARRY" $PITCH)"
    if [ "$OK" != 1 ]; then echo "cup $kk: carry REFUSED: $REASON"; is_real && abort "carry refused"; CUP_TIMES="$CUP_TIMES $T0 $TL 0 0"; break; fi
    seq_run "A $SWING $(for N in $CA_SEQ; do eval "printf '%s;' \"\$$N\""; done) | M swung$kk"
    local PICK_PITCH=$PITCH Q_CARRY
    eval "Q_CARRY=\$$(echo $CA_SEQ | awk '{print $NF}')"
    echo "cup $kk: drive $PLACE_DX m holding the cup (max $V_CARRY m/s)"
    DRIVE_ACC=$A_CARRY must python3 "$PKG/scripts/drive_distance.py" $(trim $PLACE_DX) $V_CARRY
    plan_pose; echo "cup $kk: odom at place x=$OX y=$OY yaw=$OYAW"
    OK=0; REASON=""; eval "$(python3 -I "$PKG/scripts/cups.py" place $kk $OX $OY $OYAW $TX $TY $TYAW "$Q_CARRY" $PICK_PITCH)"
    local TR=0 TU=0
    if [ "$OK" = 1 ]; then
      echo "cup $kk: place pitch $PITCH deg, target ($TGT_X, $TGT_Y), place z $PLACE_ZW  place=$PL_PLACE"
      seq_run "M place$kk | $(poses $(python3 -I -c "print(1.5*$SEG)") $(pick_names 'PL_M*' "$PL_SEQ") $(pick_names 'PL_D*' "$PL_SEQ") PL_PLACE) | G $GRIP_RELEASE_CUP 0 | M released$kk | $(poses $SEG $(pick_names 'PL_U*' "$PL_SEQ") PL_UP) | M up$kk" \
        || { is_real && abort "place failed"; }
      eval "TR=\$MARK_released$kk; TU=\$MARK_up$kk"
      Q_LAST=$PL_UP; CUP_DONE=$((CUP_DONE+1))
    else
      echo "cup $kk: place REFUSED from the odom pose: $REASON"; is_real && abort "place refused"; Q_LAST=$Q_CARRY
    fi
    CUP_TIMES="$CUP_TIMES $T0 $TL $TR $TU"
  done
  if [ "${CUP_RETURN:-1}" = 1 ]; then   # back out to the start (straight reverse)
    plan_pose
    D=$(python3 -I -c "print('%.4f' % (-$OX))")
    echo "back out $D m to the start"
    DRIVE_ACC=$A_DRIVE must python3 "$PKG/scripts/drive_distance.py" $(trim $D) $V_DRIVE
  fi
  T_TASK1=$(clk); CUP_MARKS="$CUP_MARKS end=$T_TASK1"
  odom_read; echo "odom at the end x=$OX y=$OY yaw=$OYAW"
  echo "MARKS:$CUP_MARKS"
}
