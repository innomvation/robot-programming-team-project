#!/bin/bash
# LIMO 에서 limo_jazzy 이미지 빌드 (호스트에는 아무것도 설치하지 않음, 모두 docker build 안에서).
#   cd ~/limo_jazzy && bash docker/build_image.sh            # 기본 ros:jazzy-ros-base (arm64 받기 약 250 MB)
#   LOW=1 bash docker/build_image.sh                          # 팔 시험 중: 병렬 2 + nice 19 + ionice (아래)
#   BASE=robotis/open-manipulator:5.1.4 bash docker/build_image.sh   # 이미 LIMO 에 있는 팔 이미지(Jazzy)를 바탕으로 (받기 없음, 확인 필요)
# LOW=1: 컴파일 병렬(make -j, colcon 일꾼)을 2 로 줄이고 docker 클라이언트를 nice -n 19 / ionice -c3 로 돌린다.
#   주의: 실제 컴파일은 dockerd(root) 아래 컨테이너에서 도니 nice 는 클라이언트(tee·전송)에만 걸린다. 부하를 줄이는 것은 JOBS=2 쪽이다 (JOBS=1 로 더 줄일 수 있음).
#   시간은 더 걸린다 (4 -> 2 병렬이면 컴파일 약 1.5~2 배, 추정).
# CLEAN=1: 빌드 전후로 안 쓰는 빌드 캐시·매달린 이미지를 지운다 (디스크 22 GB 여유, 이미지 약 3 GB + 빌드 중 캐시). 팔 이미지·컨테이너는 건드리지 않는다.
# PLATFORM=linux/arm64: 데스크탑(amd64)에서 qemu 로 미리 빌드 (LIMO 네이티브 빌드 시간 절약). 비우면 기본 동작(네이티브)과 같다.
# LOGFILE=경로: 로그 위치 바꾸기 (기본 build_image.log)
# 로그: ~/limo_jazzy/build_image.log
set -euo pipefail
cd "$(dirname "$0")/.."
TAG=${TAG:-limo-jazzy:0.2}
BASE=${BASE:-ros:jazzy-ros-base}
JOBS=${JOBS:-4}
LOGFILE=${LOGFILE:-build_image.log}
PLAT=()
[ -n "${PLATFORM:-}" ] && PLAT=(--platform "$PLATFORM")
PRE=()
if [ "${LOW:-0}" = 1 ]; then JOBS=${JOBS_LOW:-2}; PRE=(nice -n 19); command -v ionice >/dev/null && PRE+=(ionice -c3); fi
echo "$(date '+%F %T') build $TAG from $BASE (jobs $JOBS${PRE:+, ${PRE[*]}})" | tee "$LOGFILE"
echo "디스크: $(df -h / | awk 'NR==2{print $4" 여유 ("$5" 사용)"}')" | tee -a "$LOGFILE"
clean() { docker builder prune -f --filter 'until=1h' >/dev/null 2>&1 || true; docker image prune -f >/dev/null 2>&1 || true; }
[ "${CLEAN:-0}" = 1 ] && clean
time "${PRE[@]}" docker build "${PLAT[@]}" --build-arg BASE="$BASE" --build-arg JOBS="$JOBS" -t "$TAG" -f docker/Dockerfile . 2>&1 | tee -a "$LOGFILE"
[ "${CLEAN:-0}" = 1 ] && clean
echo "디스크: $(df -h / | awk 'NR==2{print $4" 여유 ("$5" 사용)"}')" | tee -a "$LOGFILE"
docker image ls "$TAG"
