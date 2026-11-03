#!/usr/bin/env bash
# Paper-cup demo on the REAL robot (or DRY_RUN=1: print every command, send nothing). No Webots. (2026-11-02)
# Same sequence as the sim check (scripts/cup_trip.sh, plans from scripts/cups.py), numbers from config/environment.yaml:
#   tray = holder B1 (B3_type tray), 3 cups mouth down in a 2-tier pyramid, table A1..A5 (later: camera).
#   Default (cups.count 1 / CUPS_N=1): only the top cup -> the cup spot of the one-person setting (config setting:);
#   CUPS_N=3: all three. Each cup: pick from the tray (from above), drive straight forward beside the table, place
#   mouth down, reverse home.
# Robot I/O = scripts/robot_io.py, config/robot_io.yaml `real` (ROBOT_MODE=real by default here).
# Safety (as run_one_chopstick.sh): asks 'yes' once before the first motion, Ctrl+C sends zero velocity and stops, any
# failed or refused step stops the run, slow speed limits, arm targets outside the joint limits and gripper openings
# above gripper_open_max are refused. Odom must start at (0, 0, 0) (restart the base driver or ALLOW_ODOM_OFFSET=1).
# usage: DRY_RUN=1 bash scripts/run_cups.sh                       first, always
#        RIO_GRIPPER=arm_joint bash scripts/run_cups.sh           OMX started with omx_f_follower_ai.launch.py
#          (then the arm topic defaults to /leader/joint_trajectory, the follower's remapped input)
# Real mode on the LIMO: Fast DDS is forced to UDP (config/fastdds_udp.xml) so the Humble scripts reach the Jazzy arm.
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
export ROBOT_MODE=${ROBOT_MODE:-real}
if [ "$ROBOT_MODE" = real ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-$PKG/config/fastdds_udp.xml}
  [ "${RIO_GRIPPER:-}" = arm_joint ] && export RIO_ARM_TOPIC=${RIO_ARM_TOPIC:-/leader/joint_trajectory}
fi
if ! command -v ros2 >/dev/null; then
  for d in /opt/ros/humble /opt/ros/jazzy; do [ -f $d/setup.bash ] && { source $d/setup.bash; break; }; done
fi
[ "${DRY_RUN:-0}" = 1 ] && python3 "$PKG/scripts/robot_io.py" reset-dry
eval "$(python3 -I "$PKG/scripts/env_config.py" shell)" || { echo "FAIL: config"; exit 1; }
case "$HOLDER_TYPE" in stand|tray) ;; *) echo "FAIL: config holder.B3_type is $HOLDER_TYPE, not stand/tray (paper-cup demo)"; exit 1;; esac
echo "mode: $ROBOT_MODE  dry_run: ${DRY_RUN:-0}  config: $ENV_CONFIG"
python3 "$PKG/scripts/robot_io.py" info | sed 's/^/robot_io: /'
LIMO_Z=$LIMO_Z; OUT=""
source "$PKG/scripts/lay_trip.sh"     # helpers: odom_read, clk, arm, grip, pause, must, abort, is_real
source "$PKG/scripts/cup_trip.sh"
TX=$TABLE_X; TY=$TABLE_Y; TYAW=$TABLE_YAW
echo "table (config): x=$TX y=$TY yaw=$TYAW deg, top $TABLE_TOP m"
python3 -I "$PKG/scripts/cups.py" check > /tmp/run_cups_check_$$.txt 2>&1 || { cat /tmp/run_cups_check_$$.txt; echo "FAIL: the cup task is not feasible with this config"; exit 1; }
grep -E "pick|place|margin" /tmp/run_cups_check_$$.txt | sed 's/^/plan (nominal poses): /'

on_int(){ trap - INT TERM; echo; echo "INTERRUPTED -> zero velocity"; python3 "$PKG/scripts/robot_io.py" stop; exit 130; }
trap on_int INT TERM
odom_read
echo "odom at start: x=$OX y=$OY yaw=$OYAW"
python3 -I -c "import sys; sys.exit(0 if abs($OX)<0.02 and abs($OY)<0.02 and abs($OYAW)<2 else 1)" || {
  [ "${ALLOW_ODOM_OFFSET:-0}" = 1 ] || { echo "FAIL: odom does not start at (0,0,0). Restart the base driver at the start mark (or ALLOW_ODOM_OFFSET=1)"; exit 1; }; }
if is_real && [ "${DRY_RUN:-0}" != 1 ]; then
  python3 "$PKG/scripts/robot_io.py" confirm || exit 1
  export REAL_CONFIRMED=1
fi
cup_task || { echo "STOPPED (cups placed: $CUP_DONE)"; exit 1; }
echo "DONE: $CUP_DONE cup(s) placed (check by eye: mouth down, on the table at the cup spot)"
