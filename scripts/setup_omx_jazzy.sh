#!/usr/bin/env bash
# OMX-F 시뮬(Gazebo) 환경 설치 스크립트 — Ubuntu 24.04 + ROS 2 Jazzy
#
# 출처: ROBOTIS-GIT/open_manipulator 의 docker/Dockerfile (jazzy 브랜치 5개 저장소 + rosdep + colcon)
# 에서 시뮬에 필요한 부분만 뽑았다. 실물 팔 / 카메라(realsense) / Docker / zenoh 는 뺐다.
#
# 사용법:  bash setup_omx_jazzy.sh          (설치만 한다, 실행은 아래 안내 참고)
# 설치 위치: ~/omx_ws  (기존 작업 폴더와 분리)
# 여러 번 실행해도 되게 만들었다 (이미 받은 저장소는 건너뜀).

set -euo pipefail

WS="${OMX_WS:-$HOME/omx_ws}"
DISTRO=jazzy

echo "[1/6] ROS 2 $DISTRO 확인"
if [ ! -f "/opt/ros/$DISTRO/setup.bash" ]; then
  echo "ERROR: /opt/ros/$DISTRO 가 없습니다. 먼저 ROS 2 $DISTRO 를 설치하세요." >&2
  exit 1
fi
# ROS의 setup.bash는 정의 안 된 변수를 참조하므로 source 하는 동안만 set -u 를 끈다
set +u
# shellcheck disable=SC1091
source "/opt/ros/$DISTRO/setup.bash"
set -u

echo "[2/6] 필요한 apt 패키지 설치 (sudo 필요)"
sudo apt-get update
sudo apt-get install -y \
  git python3-colcon-common-extensions python3-rosdep python3-vcstool \
  ros-$DISTRO-ros-gz \
  ros-$DISTRO-gz-ros2-control \
  ros-$DISTRO-ros2-control ros-$DISTRO-ros2-controllers \
  ros-$DISTRO-xacro ros-$DISTRO-robot-state-publisher ros-$DISTRO-rviz2 \
  ros-$DISTRO-moveit

echo "[3/6] 소스 받기 → $WS/src  (모두 jazzy 브랜치)"
mkdir -p "$WS/src"
cd "$WS/src"
clone() {  # clone <repo-name>
  if [ -d "$1" ]; then
    echo "  - $1 이미 있음, 건너뜀"
  else
    git clone -b "$DISTRO" "https://github.com/ROBOTIS-GIT/$1.git"
  fi
}
clone dynamixel_hardware_interface
clone dynamixel_interfaces
clone DynamixelSDK
clone open_manipulator
clone robotis_interfaces

echo "[4/6] rosdep 의존성 설치"
cd "$WS"
if [ ! -d /etc/ros/rosdep/sources.list.d ]; then
  sudo rosdep init
fi
rosdep update
# Dockerfile 과 같은 옵션: librealsense2(카메라)는 시뮬에 불필요, robotis_interfaces 는 소스로 받음
rosdep install -i --from-path src --rosdistro "$DISTRO" \
  --skip-keys="librealsense2 robotis_interfaces" -y

echo "[5/6] 빌드 (시뮬에 필요한 패키지까지만)"
colcon build --symlink-install \
  --packages-up-to open_manipulator_bringup open_manipulator_moveit_config \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "[6/6] 완료"
cat <<EOF

설치가 끝났습니다. 시뮬 실행:
  source /opt/ros/$DISTRO/setup.bash
  source $WS/install/setup.bash
  ros2 launch open_manipulator_bringup omx_f_gazebo.launch.py

(터미널을 새로 열 때마다 위 source 두 줄이 필요합니다.)
EOF
