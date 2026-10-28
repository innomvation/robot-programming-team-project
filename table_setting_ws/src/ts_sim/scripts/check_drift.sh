#!/bin/bash
# 바퀴 미끄럼(odom 오차) 측정: 회전 90° → 1m 직진 → 회전 -90° 후
#   odom 이 생각하는 위치 vs Gazebo 의 실제 위치를 비교한다.
# 사용: (시뮬을 띄운 상태에서) bash scripts/check_drift.sh
# 기준: 이전 값 (2026-10-28 튜닝 전) odom (0.01, 1.00) / 실제 (-0.27, 0.96) → 오차 약 27cm
set -e
run() { ros2 run ts_sim drive --ros-args -p mode:=$1 -p value:=$2 -p use_sim_time:=true; }
run turn 1.5708
run forward 1.0
run turn -1.5708
sleep 1
echo "=== odom (로봇이 생각하는 위치) ==="
ros2 topic echo --once /odom --field pose.pose.position
echo "=== Gazebo 실제 위치 ==="
gz model -m ts_mobile_omx -p 2>/dev/null | sed -n '1,12p' || echo "gz model 명령 실패 — Gazebo GUI 의 Entity Tree 에서 ts_mobile_omx 위치 확인"
echo "→ 두 위치의 x, y 차이가 오차. 목표: 5cm 이하"
