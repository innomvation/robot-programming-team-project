#!/usr/bin/env bash
# (24.04 / WSL2 전용) 노트북에 ROS 2 Jazzy 설치. 공식 문서 Ubuntu-Install-Debs (ros2-apt-source 방식) 순서.
# [sudo] 표시가 있는 줄은 관리자 암호를 물어본다. 여러 번 돌려도 안전하다(이미 있으면 건너뜀).
set -e
[ "$(. /etc/os-release && echo $VERSION_CODENAME)" = noble ] || { echo "Ubuntu 24.04(noble) 가 아닙니다"; exit 1; }

if dpkg -s ros-jazzy-desktop >/dev/null 2>&1 && dpkg -s ros-jazzy-nav2-rviz-plugins >/dev/null 2>&1 \
   && dpkg -s ros-jazzy-rmw-fastrtps-cpp >/dev/null 2>&1 && dpkg -s ros-jazzy-image-transport-plugins >/dev/null 2>&1; then
  echo "이미 모두 설치되어 있음. 건너뜀."; exit 0
fi

sudo apt install -y software-properties-common   # [sudo] add-apt-repository 명령 도구 설치
sudo add-apt-repository -y universe              # [sudo] Ubuntu universe 저장소 켜기 (ROS 의존 패키지가 여기 있음)
sudo apt update && sudo apt install -y curl      # [sudo] 패키지 목록 갱신 + 다운로드 도구 curl 설치

if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  # ROS 저장소의 최신 ros2-apt-source 버전 번호를 GitHub 에서 알아냄
  ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
  # 그 버전의 .deb 를 내려받음 (우분투 코드명 noble 이 파일 이름에 들어감)
  curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb          # [sudo] ROS 저장소 열쇠와 주소를 시스템에 등록
fi

sudo apt update                                  # [sudo] 새로 등록한 ROS 저장소 목록 읽기
# [sudo] 설치: desktop(ROS+RViz), Nav2 RViz 패널, Fast DDS 통신, 압축 카메라 영상 해제 플러그인
sudo apt install -y ros-jazzy-desktop ros-jazzy-nav2-rviz-plugins ros-jazzy-rmw-fastrtps-cpp ros-jazzy-image-transport-plugins
echo "설치 끝. 다음: bash start_native.sh"
