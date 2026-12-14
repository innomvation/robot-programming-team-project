#!/usr/bin/env bash
# [시뮬 전용] 식기함 도킹까지 1판: run_degrade.sh 이름 (SIM_SCAN_DEGRADE=0|1 환경변수). 로그 results/<이름>/ 에
D=$HOME/limo_sim_find; N=$1; R=$D/results/$N; mkdir -p $R
rm -f $HOME/.config/ts_demo/item_memo.json; systemctl --user stop ts-simfind.scope 2>/dev/null; sleep 3
: > $HOME/webots_demo.pids; : > $D/results/bring.out; : > $D/results/proc/bt.log
systemd-run --user --scope --unit=ts-simfind --collect bash -c "SIM_SCAN_DEGRADE=${SIM_SCAN_DEGRADE:-1} SIM_SEED=${SIM_SEED:-12} TS_CHECK_LOG=$R/check.jsonl TS_CHECK_ROBUST=${TS_CHECK_ROBUST:-1} NEED_MOVE=${NEED_MOVE:-0} OBJ_REL=${OBJ_REL:-} REACH=${REACH:-} SIM_REFL_SCALE=${SIM_REFL_SCALE:-1} GRAZE_P=${GRAZE_P:-0.8} SPIKE_P=${SPIKE_P:-0.1} __GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1 SUP=room_supervisor.py GUI=${GUI:-0} DISPLAY_SIM=:1 BT_CFG=config_plate_flow.yaml STAGE_STUCK=12 $D/bring.sh up > $D/results/bring.out 2>&1; sleep infinity" > $D/results/scope.log 2>&1 &
for i in $(seq 120); do grep -q -E "Nav2 활성|clock 없음|이미 떠|노드가 있음" $D/results/bring.out 2>/dev/null && break; sleep 3; done
grep -q "Nav2 활성" $D/results/bring.out || { echo "시뮬이 안 뜸"; tail -5 $D/results/bring.out; exit 1; }
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
sleep 5; ros2 topic pub --once -w 1 /ts/order std_msgs/msg/String "{data: '1번 테이블 1명 cup'}" >/dev/null 2>&1
for i in $(seq 120); do sleep 2; grep -q -E "빠짐 완료|MISSION_DONE|작업 포기" $D/results/proc/bt.log && break; done; sleep 2
for l in bt nav2 scan_degrade mock_arm truth_loc; do cp $D/results/proc/$l.log $R/$l.log 2>/dev/null; done
[ "$KEEP" = 1 ] || systemctl --user stop ts-simfind.scope
echo done $R
