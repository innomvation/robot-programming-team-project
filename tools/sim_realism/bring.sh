#!/usr/bin/env bash
# [시뮬 전용] 12/04 시연장 월드 + sync/limo-1211 의 Nav2·BT. 도메인 83, 이 PC 안에서만. 실물에는 아무것도 안 보냄.
#   bring.sh up | order | down
D=$(cd "$(dirname "$0")" && pwd); S=$D/src/table_setting_ws/src; W=$S/ts_webots_sim; SCR=$W/scripts; DEMO=$S/ts_demo; B=$DEMO/bt
STATE=$HOME/.ts_webots_demo; PIDS=$HOME/webots_demo.pids; LOGS=$D/results/proc
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash; source ~/rpt-bt-ppa/table_setting_ws/install/setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TS_WEBOTS_PORT=1234 TS_WEBOTS_GUI=${GUI:-0} WEBOTS_HOME=/usr/local/webots DISPLAY=${DISPLAY_SIM:-:1}
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
mkdir -p $LOGS $STATE/proc
bg(){ local name=$1; shift; setsid "$@" > $LOGS/$name.log 2>&1 < /dev/null & echo "$name $!" >> $PIDS; echo "$name PID $!"; }
case "$1" in
 up)
  pgrep -u $USER -x "webots-bi""n" >/dev/null && { echo "Webots 가 이미 떠 있음"; exit 1; }
  [ -n "$(timeout 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null | grep '^/')" ] && { echo "도메인 83 에 노드가 있음"; exit 1; }
  : > $PIDS; rm -rf /tmp/webots/$USER/$TS_WEBOTS_PORT /tmp/ts_room_snap
  CFG=$(python3 $SCR/webots_demo_episodes.py --state $STATE --prepare) || exit 1; echo "$CFG" > $D/results/cfg.txt
  # 매번 높이 원본 틀 (감독 로봇·위 카메라 포함) 에서 새로 만든다. 가구 높이는 아래 FURN_H 에서 바꿈
  cp $D/ab/limo_demo_runner.before_h167.wbt $W/worlds/generated/limo_demo_runner.wbt
  [ "${GUI:-0}" = 1 ] && python3 - $W/worlds/generated/limo_demo_runner.wbt <<'PY'
import sys,re
p=sys.argv[1]; s=open(p).read()
s=re.sub(r'Viewpoint \{.*?\n\}', 'Viewpoint {\n  orientation 0 1 0 1.0\n  position -1.0 -0.96 2.7\n  follow "LIMO"\n  followType "Tracking Shot"\n  followSmoothness 0.2\n}', s, count=1, flags=re.S)
open(p,'w').write(s)
PY
  if [ "${FURN_H:-1}" = 1 ]; then python3 $D/raise_furniture.py $W/worlds/generated/limo_demo_runner.wbt $W/worlds/generated/limo_demo_runner.wbt || exit 1; echo "가구 높이 16.7/16.2 cm"; fi
  if [ -n "$TABLE_DX" ]; then python3 - $W/worlds/generated/limo_demo_runner.wbt $TABLE_DX <<'PY'
import sys,re
p,dx=sys.argv[1],float(sys.argv[2]); s=open(p).read()
s,n=re.subn(r'(DEF TABLE Solid \{\s*translation )([-0-9.]+)', lambda m: m.group(1)+('%.3f'%(float(m.group(2))+dx)), s, count=1)
assert n==1; open(p,'w').write(s); print('월드 식탁 x 이동', dx)
PY
  fi
  bg webots ros2 launch $W/launch/demo_webots_launch.py; sleep 8
  bg supervisor $WEBOTS_HOME/webots-controller --port=$TS_WEBOTS_PORT --robot-name=ts_demo_sup $D/${SUP:-room_supervisor.py}
  if [ "${SIM_SCAN_DEGRADE:-1}" != 0 ]; then export SIM_SCAN_TOPIC=/scan_raw; fi; export PYTHONPATH=$D/shadow:$PYTHONPATH
  export SIM_TRACK_DIR=$SCR SIM_SEED=${SIM_SEED:-12}   # 끄는 스위치(기본 켬): SIM_SCAN_DEGRADE SIM_MAPNOISE SIM_LOC_DRIFT SIM_ODOM_CMD SIM_SHAPE SIM_SCAN_DELAY=0 SIM_ODOM_DELAY=0   # Webots 라이다 -> /scan_raw, sim_scan_degrade.py 가 /scan 으로
  bg driver ros2 launch $W/launch/demo_driver_launch.py
  ok=0; for i in $(seq 40); do timeout 5 ros2 topic echo --once /clock >/dev/null 2>&1 && { ok=1; break; }; sleep 2; done
  [ $ok = 1 ] || { echo "clock 없음"; exit 1; }
  # 실물처럼 팔을 접고 달린다 (접은 자세 = 실물 데몬 fold_q). 안 하면 팔이 앞으로 뻗은 채라 가구에 걸린다
  for i in $(seq 30); do ros2 control list_controllers 2>/dev/null | grep -q "arm_controller.*active" && break; sleep 2; done
  for i in 1 2 3; do ros2 topic pub --once -w 1 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [0.0, -0.7823, 0.9971, 0.9618, 0.0015], time_from_start: {sec: 3}}]}" >/dev/null 2>&1; sleep 5; done
  echo "팔 관절: $(timeout 8 ros2 topic echo --once /joint_states --field position 2>/dev/null | head -1)"
  bg sim_robot_io env RIO_MAX_LINEAR=1.0 python3 -u $SCR/sim_robot_io.py --ros-args -r /cmd_vel:=/ts/sim/cmd_vel_shaped
  bg cmd_shaper python3 -u $SCR/sim_cmd_vel_shaper.py
  bg camera_tf ros2 run tf2_ros static_transform_publisher --x 0.096 --y 0.015 --z 0.03 --frame-id base_link --child-frame-id camera_link
  bg arm_standin python3 -u $SCR/sim_arm_standin.py
  bg truth_loc python3 -u $SCR/sim_truth_localizer.py
  [ "${SIM_SCAN_DEGRADE:-1}" != 0 ] && bg scan_degrade python3 -u $D/sim_scan_degrade.py
  bg nav_bridge python3 -u $DEMO/nav2/ts_nav_bridge.py --config "$CFG" --ros-args -p use_sim_time:=true
  bg nav2 ros2 launch $DEMO/nav2/nav2_demo.launch.py use_sim_time:=true with_docking:=true
  for i in $(seq 90); do grep -q 'Managed nodes are active' $LOGS/nav2.log && break; sleep 2; done
  grep -q 'Managed nodes are active' $LOGS/nav2.log && echo "Nav2 활성" || echo "Nav2 활성 안 됨"
  # BT: LIMO 의 run_bt_limo.sh 와 같은 환경, 팔만 흉내 (MOCK)
  export PYTHONPATH=$S/ts_task_manager/limo/pylib:$PYTHONPATH SDL_VIDEODRIVER=dummy TS_PLACES=$D/places_room.yaml TS_STAGE_BT=$DEMO/nav2/bt/navigate_staging.xml TS_LOG_DIR=$D/results/runs TS_POSES=$D/poses_sim.yaml TS_ROOM_MAP_DIR=$DEMO/nav2/maps
  export ARM_OFF=0 SKIP_PICK=0 PLACE_MODE=arm MOCK=1
  export TS_CFG="{\"stage_stuck_s\": ${STAGE_STUCK:-3.0}, \"dock\": {\"start_xy\": [0.494, -0.959]}, \"timeouts_s\": {\"find\": 70.0, \"pick\": 150.0, \"place\": 120.0, \"fold\": 35.0, \"carry\": 35.0}}"
  echo "TS_CFG=$TS_CFG"
  bg mock_arm env MOCK_NEED_MOVE=${NEED_MOVE:-0} MOCK_OBJ_REL=${OBJ_REL:-} MOCK_REACH=${REACH:-} MOCK_ONLY=find,pick,place,fold,check MOCK_TIME=2.0 python3 -u $S/ts_task_manager/scripts/mock_servers.py --ros-args -p use_sim_time:=true
  cd $B/py_bt_ros && bg bt python3 -u main.py --config=scenarios/table_setting/${BT_CFG:-config.yaml}
  sleep 12; tail -n 3 $LOGS/bt.log ;;
 order) python3 $S/ts_task_manager/scripts/order.py 1 1 ;;
 down) for p in $(tac $PIDS | cut -d' ' -f2); do kill -INT -- -$p 2>/dev/null; done; sleep 6; for p in $(cut -d' ' -f2 $PIDS); do kill -KILL -- -$p 2>/dev/null; done; : > $PIDS; echo down ;;
esac
