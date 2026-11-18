#!/bin/bash
# LIMO 에서 limo_jazzy 이미지 빌드 (호스트에는 아무것도 설치하지 않음, 모두 docker build 안에서).
#   cd ~/limo_jazzy && bash docker/build_image.sh            # 기본 ros:jazzy-ros-base (arm64 받기 약 250 MB)
#   BASE=robotis/open-manipulator:5.1.4 bash docker/build_image.sh   # 이미 LIMO 에 있는 팔 이미지(Jazzy)를 바탕으로 (받기 없음, 확인 필요)
# 로그: ~/limo_jazzy/build_image.log
set -euo pipefail
cd "$(dirname "$0")/.."
TAG=${TAG:-limo-jazzy:0.2}
BASE=${BASE:-ros:jazzy-ros-base}
echo "$(date '+%F %T') build $TAG from $BASE" | tee build_image.log
time docker build --build-arg BASE="$BASE" -t "$TAG" -f docker/Dockerfile . 2>&1 | tee -a build_image.log
docker image ls "$TAG"
