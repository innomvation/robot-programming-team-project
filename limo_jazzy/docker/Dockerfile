# limo-jazzy-port: LIMO PRO 바퀴·센서 스택 + 우리 프로그램 실행 환경 (ROS 2 Jazzy, Ubuntu 24.04, arm64 = Jetson Orin Nano 에서 빌드)
# 컨테이너 두 개가 이 이미지 하나를 쓴다: limo_jazzy (센서, root) / ts_apps (실행기·safe_move·음성, 호스트 사용자 번호). limo_jazzy.sh
# 빌드: limo_jazzy/docker/build_image.sh (LIMO 에서). 호스트에는 아무것도 설치하지 않는다.
ARG BASE=ros:jazzy-ros-base
FROM ${BASE}
ARG JOBS=4
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# apt 로 있는 것은 apt 로 (robot_localization 3.8.x, rosbridge_server 2.7.x 등 Jazzy 공식 빌드)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-robot-localization ros-jazzy-rosbridge-server \
      ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro ros-jazzy-tf2-ros \
      ros-jazzy-camera-info-manager ros-jazzy-image-publisher ros-jazzy-image-transport \
      ros-jazzy-image-transport-plugins ros-jazzy-cv-bridge ros-jazzy-diagnostic-updater \
      ros-jazzy-tf2-sensor-msgs ros-jazzy-tf2-eigen ros-jazzy-backward-ros ros-jazzy-rmw-zenoh-cpp ros-jazzy-turtlesim \
      libgflags-dev libgoogle-glog-dev nlohmann-json3-dev libdw-dev libusb-1.0-0-dev libudev-dev \
      libegl1 libgl-dev usbutils python3-yaml git \
    && rm -rf /var/lib/apt/lists/*

# ts_apps 가 쓰는 것: 실행기(numpy·OpenCV(aruco 포함)·yaml), 음성(aplay = alsa-utils, 목록 밖 문장 합성 = espeak-ng — 호스트에는 없어서 못 쓰던 것)
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-numpy python3-opencv python3-yaml alsa-utils espeak-ng \
    && rm -rf /var/lib/apt/lists/*

# 소스 (커밋 고정) + 우리 패치
WORKDIR /root/limo_jazzy_ws
COPY docker/limo_jazzy.repos docker/fetch_sources.py docker/patches/ /tmp/limo_jazzy/
RUN mkdir -p src && python3 /tmp/limo_jazzy/fetch_sources.py /tmp/limo_jazzy/limo_jazzy.repos src
RUN cd src/limo_ros2 && git apply /tmp/limo_jazzy/limo_ros2.patch && rm -rf limo_car \
 && cd ../ydlidar_ros2_driver && git apply /tmp/limo_jazzy/ydlidar_ros2_driver.patch
COPY limo_jazzy_bringup src/limo_jazzy_bringup
COPY tools /root/limo_jazzy_tools
# safe_move 등 (ts_apps 는 호스트 사용자로 돌므로 /root 가 아닌 /opt 에). 실행기·음성 코드는 호스트 폴더를 연결해서 쓴다 (자주 바뀜 -> 이미지 다시 안 만듦)
COPY apps /opt/ts_apps

# 빌드 (Orbbec 노드는 RPATH 로 src/OrbbecSDK_ROS2/orbbec_camera/SDK/lib/arm64 를 본다 -> src 를 지우지 않는다)
RUN source /opt/ros/jazzy/setup.bash \
 && MAKEFLAGS=-j${JOBS} colcon build --parallel-workers ${JOBS} --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

RUN echo 'source /opt/ros/jazzy/setup.bash && source /root/limo_jazzy_ws/install/setup.bash' >> /root/.bashrc
# 실행기 주행용 Nav2 (MPPI·DWB 컨트롤러, 플래너, costmap 포함). 캐시를 살리려고 맨 끝 레이어로 둔다
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    && rm -rf /var/lib/apt/lists/*
# 통신 기본값 (limo_jazzy.sh 가 docker run/exec 때 같은 값을 다시 넣는다): 팔 컨테이너와 같은 도메인 0·Fast DDS·UDPv4,
# 통신 기본값 = 팔 rb9092·손목 노드와 같은 SUBNET + UDPv4 (**임시**, 11-19). LOCALHOST 는 컨테이너끼리 /dev/shm 이 달라 데이터가 0 개였다.
# 위험: 같은 와이파이의 다른 LIMO(도메인 0)와 섞임 -> 근본 해결은 팀 전용 ROS_DOMAIN_ID + lo 제한 (문서 9-5). limo_jazzy.sh 가 실행 때 -e 로 덮어쓴다.
# ROS_LOCALHOST_ONLY 는 Jazzy 에서 폐기 예정이라 안 씀
ENV ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
CMD ["sleep", "infinity"]
