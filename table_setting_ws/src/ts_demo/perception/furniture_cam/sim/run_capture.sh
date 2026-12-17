#!/usr/bin/env bash
# [학습 데이터 전용] 몸통 카메라 학습 사진을 Webots 로 자동 생성 (창을 최소화한 채 빠르게, ROS 안 씀 -> 시연 중인 Webots·ROS 와 안 섞인다).
# 사용: CAPTURE_N=2000 CAPTURE_SEED=1 CAPTURE_OUT=~/ts_furniture_data/capture/s1 bash run_capture.sh
# 화면: DISPLAY 가 없으면 :1 (원격 데스크탑). 여러 개를 씨앗만 바꿔 동시에 돌려도 된다 (각자 다른 폴더).
set -e
D=$(cd "$(dirname "$0")" && pwd)
export DISPLAY=${DISPLAY:-:1}
export CAPTURE_N=${CAPTURE_N:-2000} CAPTURE_SEED=${CAPTURE_SEED:-0}
export CAPTURE_OUT=${CAPTURE_OUT:-$HOME/ts_furniture_data/capture/s$CAPTURE_SEED}
mkdir -p "$CAPTURE_OUT"
exec webots --port=${CAPTURE_PORT:-$((1290 + CAPTURE_SEED % 50))} --batch --mode=fast --minimize --no-rendering --stdout --stderr "$D/worlds/furniture_capture.wbt" > "$CAPTURE_OUT/webots.log" 2>&1
