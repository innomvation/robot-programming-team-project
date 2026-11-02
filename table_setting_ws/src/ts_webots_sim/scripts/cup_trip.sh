# Paper-cup demo sequence (2026-11-02). Sourced, not run, AFTER scripts/lay_trip.sh (its helpers: odom_read, clk,
# arm, grip, pause, must, abort, is_real) by:
#   scripts/check_cups.sh (sim, judged by the supervisor probe)
#   scripts/run_cups.sh   (real robot or DRY_RUN, no Webots)
# Needs: PKG, TX TY TYAW (table pose, world). Plans come from scripts/cups.py (real joint limits + collision model).
# cup_task (11-02 layout TRAY - LIMO - TABLE): drive STRAIGHT in from the start (config origin) to the parking pose
#   (PARK_X) between the tray (left) and the table (right); for each cup to move (CUPS_N / cups.count: 1 = only the top
#   cup to the setting's cup spot, 3 = all to cups.targets): pick from the tray (arm left), swing through the front,
#   place mouth down (arm right) - no driving while holding; then back out to the start (CUP_RETURN=0: stay).
#   Sets CUP_TIMES="T_start T_lifted T_released T_home" per cup (clk) and CUP_DONE (cups placed).

cup_task(){
  local PLAN; PLAN=$(python3 -I "$PKG/scripts/cups.py" plan $TX $TY $TYAW) || { echo "FAIL: cups.py plan"; is_real && abort "cups.py plan"; return 1; }
  eval "$PLAN"
  echo "cups: moving $CUP_N, tray ($TRAY_X, $TRAY_Y) long side ${TRAY_YAW_DEG} deg, park base x $PARK_X, table edge to wheels $TABLE_WHEEL_CLEAR m, cup spot offset ($CUP_SPOT_DX, $CUP_SPOT_DY)"
  for kk in $(seq 1 $CUP_N); do eval "echo \"cup $kk: start (\$CUP${kk}_X, \$CUP${kk}_Y, rim z \$CUP${kk}_Z) -> target (\$TGT${kk}_X, \$TGT${kk}_Y)\""; done
  CUP_TIMES=""; CUP_DONE=0; local Q_LAST=""
  GRIP_RAMP=${GRIP_RAMP:-3.0}   # close slowly (s): a fast close kicked the light cup out of the fingers (11-02 sim)
  # drive in once: start (config origin) -> parking pose between the tray (left) and the table (right)
  odom_read
  local D; D=$(python3 -I -c "print('%.4f' % ($PARK_X - $OX))")
  echo "drive in straight $D m to the parking pose (base x $PARK_X): tray on the left, table on the right"
  must python3 "$PKG/scripts/drive_distance.py" $D 0.05; pause 2
  for kk in $(seq 1 $CUP_N); do
    local T0 TL TR TH
    T0=$(clk); TL=0; TR=0; TH=0
    odom_read; echo "=== cup $kk: odom at pick x=$OX y=$OY yaw=$OYAW"
    OK=0; REASON=""; eval "$(python3 -I "$PKG/scripts/cups.py" pick $kk $OX $OY $OYAW "$Q_LAST")"
    if [ "$OK" != 1 ]; then echo "cup $kk: pick REFUSED: $REASON"; is_real && abort "pick refused"; CUP_TIMES="$CUP_TIMES $T0 0 0 0"; return 1; fi
    echo "cup $kk: pick pitch $PITCH deg (joint margin $MARGIN rad), grasp z $GRASP_ZW, lift z $LIFT_ZW, carry z $CARRY_ZW (world), close $GRIP_CLOSE_K  grasp=$PK_GRASP"
    for N in $PK_SEQ; do
      eval "Q=\$$N"
      case $N in
        PK_HIGH) arm "$Q" 4; grip $GRIP_OPEN_CUP -$GRIP_OPEN_CUP;;
        PK_GRASP) arm "$Q" 2; pause 1
                  must python3 "$PKG/scripts/gripper_cmd.py" $GRIP_CLOSE_K -$GRIP_CLOSE_K $GRIP_RAMP $GRIP_OPEN_CUP; pause 1;;
        PK_LIFT) arm "$Q" 2; pause 1; TL=$(clk);;
        *) arm "$Q" 2;;
      esac
    done
    local Q_CARRY=$PK_CARRY PICK_PITCH=$PITCH
    odom_read; echo "cup $kk: odom at place x=$OX y=$OY yaw=$OYAW (no driving while holding the cup)"
    OK=0; REASON=""; eval "$(python3 -I "$PKG/scripts/cups.py" place $kk $OX $OY $OYAW $TX $TY $TYAW "$Q_CARRY" $PICK_PITCH)"
    if [ "$OK" = 1 ]; then
      echo "cup $kk: place pitch $PITCH deg, target ($TGT_X, $TGT_Y), place z $PLACE_ZW  place=$PL_PLACE"
      for N in $PL_SEQ; do
        eval "Q=\$$N"
        case $N in
          PL_M*) arm "$Q" 3;;
          PL_PLACE) arm "$Q" 3; pause 1; grip $GRIP_RELEASE_CUP -$GRIP_RELEASE_CUP; pause 1; TR=$(clk);;
          *) arm "$Q" 2;;
        esac
      done
      Q_LAST=$PL_UP; CUP_DONE=$((CUP_DONE+1))
    else
      echo "cup $kk: place REFUSED from the odom pose: $REASON"; is_real && abort "place refused"; Q_LAST=$Q_CARRY
    fi
    TH=$(clk)
    CUP_TIMES="$CUP_TIMES $T0 $TL $TR $TH"
  done
  if [ "${CUP_RETURN:-1}" = 1 ]; then   # back out to the start (straight reverse)
    odom_read
    D=$(python3 -I -c "print('%.4f' % (-$OX))")
    echo "back out $D m to the start"
    must python3 "$PKG/scripts/drive_distance.py" $D 0.05; pause 2
    odom_read; echo "odom at the start x=$OX y=$OY yaw=$OYAW"
  fi
}
