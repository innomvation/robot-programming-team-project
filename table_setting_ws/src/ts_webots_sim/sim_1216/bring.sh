#!/usr/bin/env bash
# [시뮬 전용] 12/16 실물 3/3 성공 코드 (fix/limo-1216-success) 그대로를 Webots 에서: bring.sh up | order | down
#   ROS 도메인 83, 이 PC 안에서만 (LOCALHOST). 실물 LIMO 에는 아무것도 안 보냄.
#   월드 = furniture_map_1216 배치 (make_world.py), BT·Nav2·팔 다리는 저장소 파일 그대로 (설정 파일·값 안 바꿈).
#   실물과 같게 켜는 것: Nav2 (nav2_demo.launch.py, 도킹), ts_nav_bridge, ts_arm_bt_bridge (진짜 팔 다리), BT config_plate_flow.yaml,
#     run_bt_plate_flow.sh 와 같은 TS_CFG·TS_ARM_BRIDGE_CFG·places (home 을 poses 에서).
#   위치 추정 = 진짜 ts_localizer (실물과 같은 demo_runner.yaml 값, 맵 = furniture_map_1216, 출발 자리 = home_in_map). 참값은 기록만 (loc_err_rec).
#   월드 벽 = room_1214b 지도 벽 칸 (make_world.py 설명).
#   시뮬로 바꾼 것: 팔 = sim_act_runner (fake_arm_daemon + ACT HTTP 흉내),
#     라이다 = sim_scan_degrade (실물처럼 빠짐·튐), 베이스 = sim_robot_io·sim_cmd_vel_shaper.
#   환경 변수: GUI=1 (화면), SIM_MOVIE=경로.mp4 (Webots 녹화), FAKE_ARM_TIME (팔 시간 배율, 기본 1.0 = 실물 시간)
G=$(cd "$(dirname "$0")" && pwd); S=$(cd "$G/../.." && pwd); W=$S/ts_webots_sim; SCR=$W/scripts; DEMO=$S/ts_demo; B=$DEMO/bt; TM=$S/ts_task_manager
D=${SIM_DIR:-$HOME/limo_sim_1216}; STATE=$HOME/.ts_webots_demo; PIDS=$D/pids; LOGS=$D/results/proc
FMAP=$DEMO/nav2/maps/furniture_map_1216.yaml
source /opt/ros/jazzy/setup.bash; source ~/webots_ros2_ws/install/setup.bash; source ~/limo_ws/install/setup.bash; source ~/rpt-bt-ppa/table_setting_ws/install/setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TS_WEBOTS_PORT=1234 TS_WEBOTS_GUI=${GUI:-0} WEBOTS_HOME=/usr/local/webots DISPLAY=${DISPLAY_SIM:-:1}
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
mkdir -p $LOGS $STATE/proc $D/results/runs
bg(){ local name=$1; shift; setsid "$@" > $LOGS/$name.log 2>&1 < /dev/null & echo "$name $!" >> $PIDS; echo "$name PID $!"; }
case "$1" in
 up)
  pgrep -u $USER -x "webots-bi""n" >/dev/null && { echo "Webots 가 이미 떠 있음"; exit 1; }
  [ -n "$(timeout 12 ros2 node list --no-daemon --spin-time 3 2>/dev/null | grep '^/')" ] && { echo "도메인 83 에 노드가 있음"; exit 1; }
  : > $PIDS; rm -rf /tmp/webots/$USER/$TS_WEBOTS_PORT; rm -f /tmp/ts_sim1216_movie_stop
  CFG=$(SIM_MAP=both python3 $SCR/webots_demo_episodes.py --state $STATE --prepare) || exit 1; echo "$CFG" > $D/results/cfg.txt
  # 실물 LIMO ~/ts_demo/config/demo_runner.yaml 끝의 'localizer: follow: {enabled: false}' (12/11 부터, limo_snapshot_1212_2030 에 있음,
  #   저장소 demo_runner.yaml 에는 없음) 를 시뮬 설정에도 넣는다. LOC_FOLLOW=1 이면 저장소 값 그대로 (벽 맞춤 켬, wall_lookup_1204)
  [ "${LOC_FOLLOW:-0}" = 1 ] || python3 -c "import yaml,sys;p=sys.argv[1];c=yaml.safe_load(open(p));c.setdefault('localizer',{})['follow']={'enabled':False};yaml.safe_dump(c,open(p,'w'),allow_unicode=True,sort_keys=False)" "$CFG" || exit 1
  echo "위치 추정 벽 맞춤 (follow): $([ "${LOC_FOLLOW:-0}" = 1 ] && echo 켬 || echo '끔 (실물과 같게)')" 
  WBT=$W/worlds/generated/limo_demo_runner.wbt
  python3 $G/make_world.py $G/limo_demo_runner.before_h167.wbt $WBT $FMAP $([ "${GUI:-0}" = 1 ] && echo --gui) || exit 1
  python3 $G/raise_furniture.py $WBT $WBT || exit 1; echo "가구 높이 16.7/16.2 cm"
  # 실물 run_bt_plate_flow.sh 처럼 home (poses) 을 places 에 넣는다. home = furniture_map_1216 home_in_map
  python3 - $FMAP $TM/config/places.yaml $D <<'PY'
import sys, yaml, math
m = yaml.safe_load(open(sys.argv[1])); h = m['home_in_map']
yaml.safe_dump({'poses': {'home': [float(v) for v in h]}}, open(sys.argv[3] + '/poses_sim.yaml', 'w'))
p = yaml.safe_load(open(sys.argv[2])); p['home'] = {'x': float(h[0]), 'y': float(h[1]), 'yaw_deg': math.degrees(float(h[2]))}
yaml.safe_dump(p, open(sys.argv[3] + '/places_sim.yaml', 'w'), allow_unicode=True)
print('홈 (map): %.4f, %.4f, %.1f°' % (h[0], h[1], math.degrees(h[2])))
PY
  # 위치 추정 노드가 읽는 자리·맵 (실물 ~/.config/ts_demo/poses.yaml·map.yaml 자리): 출발 자리 = home_in_map, 맵 = furniture_map_1216 그대로
  cp $D/poses_sim.yaml $STATE/poses.yaml; cp $FMAP $STATE/map.yaml; rm -f $STATE/localizer_state.yaml
  bg webots ros2 launch $W/launch/demo_webots_launch.py; sleep 8
  bg supervisor env SIM_MOVIE=${SIM_MOVIE:-} $WEBOTS_HOME/webots-controller --port=$TS_WEBOTS_PORT --robot-name=ts_demo_sup $G/room_supervisor_1216.py
  export SIM_SCAN_TOPIC=/scan_raw PYTHONPATH=$G/shadow:$PYTHONPATH SIM_TRACK_DIR=$SCR SIM_SEED=${SIM_SEED:-12}
  bg driver ros2 launch $W/launch/demo_driver_launch.py
  ok=0; for i in $(seq 40); do timeout 5 ros2 topic echo --once /clock >/dev/null 2>&1 && { ok=1; break; }; sleep 2; done
  [ $ok = 1 ] || { echo "clock 없음"; exit 1; }
  # Webots 팔을 실물 접은 자세 (fold_q) 로 (안 하면 팔이 뻗은 채라 가구에 걸림)
  for i in $(seq 30); do ros2 control list_controllers 2>/dev/null | grep -q "arm_controller.*active" && break; sleep 2; done
  for i in 1 2 3; do ros2 topic pub --once -w 1 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [0.0, -0.7823, 0.9971, 0.9618, 0.0015], time_from_start: {sec: 3}}]}" >/dev/null 2>&1; sleep 5; done
  bg sim_robot_io env RIO_MAX_LINEAR=1.0 python3 -u $SCR/sim_robot_io.py --ros-args -r /cmd_vel:=/ts/sim/cmd_vel_shaped
  bg cmd_shaper python3 -u $SCR/sim_cmd_vel_shaper.py
  bg camera_tf ros2 run tf2_ros static_transform_publisher --x 0.096 --y 0.015 --z 0.03 --frame-id base_link --child-frame-id camera_link
  bg scan_degrade env SIM_REFL_SCALE=${SIM_REFL_SCALE:-0.6} python3 -u $G/sim_scan_degrade.py
  # 위치 추정: 실물 limo_jazzy.sh loc-up 과 같은 명령 (설정만 시뮬 경로)
  bg localizer env TS_NAV_DIR=$STATE/nav python3 -u $DEMO/nav2/ts_localizer.py --config "$CFG" --ros-args -p use_sim_time:=true
  bg loc_err python3 -u $G/loc_err_rec.py $D/results/proc/loc_err.jsonl
  bg nav_bridge python3 -u $DEMO/nav2/ts_nav_bridge.py --config "$CFG" --ros-args -p use_sim_time:=true
  bg nav2 ros2 launch $DEMO/nav2/nav2_demo.launch.py use_sim_time:=true with_docking:=true
  for i in $(seq 90); do grep -q 'Managed nodes are active' $LOGS/nav2.log && break; sleep 2; done
  grep -q 'Managed nodes are active' $LOGS/nav2.log && echo "Nav2 활성" || { echo "Nav2 활성 안 됨"; exit 1; }
  # 팔: 흉내 데몬 + ACT HTTP (sim_act_runner), 그 위에 실물과 같은 진짜 팔 다리 ts_arm_bt_bridge
  bg sim_arm env FAKE_ARM_TIME=${FAKE_ARM_TIME:-1.0} python3 -u $G/sim_act_runner.py
  sleep 3
  export TS_ARM_BRIDGE_CFG='{"ik_place_objects": ["plate", "cup", "chopsticks"]}'      # run_bt_plate_flow.sh 와 같은 값
  bg arm_bridge python3 -u $TM/scripts/ts_arm_bt_bridge.py
  # BT: run_bt_plate_flow.sh 와 같은 환경 (MOCK 아님, 진짜 팔 다리)
  ln -sfn $TM/scenarios/table_setting $B/py_bt_ros/scenarios/table_setting
  H=$(python3 -c "import yaml;h=yaml.safe_load(open('$D/poses_sim.yaml'))['poses']['home'];print('[%f, %f]'%(h[0],h[1]))")
  export PYTHONPATH=$TM/limo/pylib:$PYTHONPATH SDL_VIDEODRIVER=dummy TS_PLACES=$D/places_sim.yaml TS_STAGE_BT=$DEMO/nav2/bt/navigate_staging.xml TS_LOG_DIR=$D/results/runs TS_POSES=$D/poses_sim.yaml TS_ROOM_MAP_DIR=$DEMO/nav2/maps
  unset TS_FURNITURE; export ARM_OFF=0 SKIP_PICK=0 PLACE_MODE=arm
  export TS_CFG="{\"dock\": {\"start_xy\": $H}, \"timeouts_s\": {\"find\": 70.0, \"pick\": 150.0, \"place\": 120.0, \"fold\": 35.0, \"carry\": 35.0}}"
  echo "TS_CFG=$TS_CFG"
  cd $B/py_bt_ros && bg bt python3 -u main.py --config=scenarios/table_setting/config_plate_flow.yaml
  sleep 12; tail -n 3 $LOGS/bt.log; echo "준비 끝" ;;
 order) ros2 topic pub --once -w 1 /ts/order std_msgs/msg/String "{data: '${2:-1 1}'}" ;;
 down) for p in $(tac $PIDS | cut -d' ' -f2); do kill -INT -- -$p 2>/dev/null; done; sleep 6; for p in $(cut -d' ' -f2 $PIDS); do kill -KILL -- -$p 2>/dev/null; done; : > $PIDS; echo down ;;
esac
