#!/usr/bin/env bash
# [시뮬 시험 전용] 시험 월드 + LIMO 드라이버 + furniture_cam.py + 한 바퀴 돌며 채점. 시연(ROS_DOMAIN_ID 77, Webots 포트 1234)과 따로 돈다.
# 사용: LAYOUT=0 [MODEL=~/ts_furniture_data/models/furniture_v1_y8.pt] bash run_sim_test.sh   (MODEL=none 이면 깊이 기하만)
#       REC=1 이면 같은 시간 동안 컬러·깊이·/scan·odom 원본을 capture_real.py (rclpy) 로 $OUT/rec 에 2 장/초 저장
#       -> train/eval_fusion_frames.py 로 같은 장면을 예전/새 합치기로 다시 채점
set -e
D=$(cd "$(dirname "$0")" && pwd)
SCR=$(cd "$D/../../../scripts" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}
[ "$ROS_DOMAIN_ID" = 77 ] && { echo "도메인 77 은 시연용. 다른 값으로"; exit 1; }
export DISPLAY=${DISPLAY:-:1}
LAYOUT=${LAYOUT:-0}; PORT=${PORT:-1271}
MODEL=${MODEL:-$HOME/ts_furniture_data/models/furniture_v1_y8.pt}
# .pt 는 torch + ultralytics 가 있는 파이썬이 필요 (이 PC: ~/lerobot-venv). .onnx 는 시스템 python3 의 OpenCV DNN.
case "$MODEL" in *.pt) PY=${PY:-$HOME/lerobot-venv/bin/python};; *) PY=${PY:-python3};; esac
OUT=${OUT:-$HOME/ts_furniture_data/simtest/l$LAYOUT}
mkdir -p "$OUT"; rm -f "$OUT"/dbg_*.jpg
set +u
source /opt/ros/jazzy/setup.bash
source ~/webots_ros2_ws/install/setup.bash
source ~/limo_ws/install/setup.bash
python3 "$D/gen_test_world.py" --layout "$LAYOUT" >/dev/null
setsid ros2 launch "$D/furniture_cam_test_launch.py" layout:=$LAYOUT port:=$PORT > "$OUT/launch.log" 2>&1 &
LP=$!
setsid "$PY" "$SCR/furniture_cam.py" --ros-args -p use_sim_time:=true -p model:="$MODEL" -p target_frames:="['odom']" > "$OUT/cam.log" 2>&1 &
CP=$!
RP=
if [ -n "$REC" ]; then
  rm -rf "$OUT/rec"
  setsid python3 "$D/../capture_real.py" --backend rclpy --color /camera/color/image_raw --odom /odom --depth-info '' \
    --rate 2 --out "$OUT/rec" --note "sim layout $LAYOUT" > "$OUT/rec.log" 2>&1 &
  RP=$!
fi
trap 'kill -INT -$CP -$LP ${RP:+-$RP} 2>/dev/null; sleep 3; kill -9 -$CP -$LP ${RP:+-$RP} 2>/dev/null; true' EXIT
python3 "$D/test_furniture_cam_sim.py" --layout "$LAYOUT" --out "$OUT" | tee "$OUT/result.txt"
