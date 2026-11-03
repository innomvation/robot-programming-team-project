#!/usr/bin/env bash
# One chopstick -> seat 1 on the REAL robot (or DRY_RUN=1: print every command, send nothing). No Webots.
# Same sequence as the sim check (scripts/lay_trip.sh), numbers from config/environment.yaml:
#   table pose = config A1..A5 (later: camera), target stick = config B1 + B7 (round cup, 11-02),
#   grasp height = config B5 - grip_from_top, side grasp (gripper 10 deg below horizontal, config grasp:).
#   The target stick must stand upright by hand with its WIDE side (1 cm) pointing at the arm (fingers press the
#   wide faces): the gripper cannot sense its orientation.
# Robot I/O = scripts/robot_io.py, config/robot_io.yaml `real` (ROBOT_MODE=real by default here).
# Safety: asks 'yes' once before the first motion, Ctrl+C sends zero velocity and stops, any failed step stops the
# run, slower speed limits, arm targets outside the joint limits are refused. Odom must start at (0, 0, 0)
# (the robot's start = the config origin): restart the base driver or set ALLOW_ODOM_OFFSET=1.
# usage: DRY_RUN=1 bash scripts/run_one_chopstick.sh        first, always
#        bash scripts/run_one_chopstick.sh                  real (ROS 2 sourced, LIMO + OMX controllers running)
#        RIO_GRIPPER=arm_joint bash scripts/run_one_chopstick.sh   OMX started with omx_f_follower_ai.launch.py
#          (then the arm topic defaults to /leader/joint_trajectory, the follower's remapped input)
# Real mode on the LIMO: Fast DDS is forced to UDP (config/fastdds_udp.xml) so the Humble scripts reach the Jazzy
# arm container (shared memory between the two Fast DDS versions passes no data).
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
echo "mode: $ROBOT_MODE  dry_run: ${DRY_RUN:-0}  config: $ENV_CONFIG"
python3 "$PKG/scripts/robot_io.py" info | sed 's/^/robot_io: /'
LIMO_Z=$LIMO_Z; GRASP_ZW=${GRASP_ZW:-$GRASP_ZW_CFG}; ABOVE_DZ=0.07; LIFT_DZ=0.07; HIGH_ZB=0.18
GRIP_OPEN_MAX=${GRIP_OPEN_MAX:-$GRIP_OPEN_CFG}; GRIP_CLOSE=${GRIP_CLOSE:-$GRIP_CLOSE_CFG}; GRIP_PRE_OPEN=${GRIP_PRE_OPEN:-0.5}
OUT=""
source "$PKG/scripts/lay_trip.sh"
TX=$TABLE_X; TY=$TABLE_Y; TYAW=$TABLE_YAW
echo "table (config): x=$TX y=$TY yaw=$TYAW deg, top $TABLE_TOP m   holder (config): $HOLDER_TYPE at ($CUP_X, $CUP_Y), target stick ($HOLDER1_X, $HOLDER1_Y)   grasp z $GRASP_ZW, lift z $LIFT_ZW_CFG, pitch $GRASP_PITCH_CFG deg"
SEATS=$(python3 -I "$PKG/scripts/side_place.py" points $TX $TY $TYAW); eval "$SEATS"
echo "seat 1 point: ($SEAT1_PX, $SEAT1_PY) ok=$SEAT1_OK"
[ "$SEAT1_OK" = 1 ] || { echo "FAIL: seat 1 has no reachable point with this config"; exit 1; }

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
TIMES=""
lay_trip 1 $HOLDER1_X $HOLDER1_Y $SEAT1_PX $SEAT1_PY
echo "DONE (check the chopstick by eye: target ($SEAT1_PX, $SEAT1_PY), along the seat depth direction)"
