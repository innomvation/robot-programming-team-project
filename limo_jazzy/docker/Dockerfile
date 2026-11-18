# limo-jazzy-port: LIMO PRO 바퀴·센서 스택 (ROS 2 Jazzy, Ubuntu 24.04, arm64 = Jetson Orin Nano 에서 빌드)
# 빌드: limo_jazzy/docker/build_image.sh (LIMO 에서). 호스트에는 아무것도 설치하지 않는다.
ARG BASE=ros:jazzy-ros-base
FROM ${BASE}
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# apt 로 있는 것은 apt 로 (robot_localization 3.8.x, rosbridge_server 2.7.x 등 Jazzy 공식 빌드)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-robot-localization ros-jazzy-rosbridge-server \
      ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro ros-jazzy-tf2-ros \
      ros-jazzy-camera-info-manager ros-jazzy-image-publisher ros-jazzy-image-transport \
      ros-jazzy-image-transport-plugins ros-jazzy-cv-bridge ros-jazzy-diagnostic-updater \
      ros-jazzy-tf2-sensor-msgs ros-jazzy-tf2-eigen ros-jazzy-backward-ros ros-jazzy-rmw-zenoh-cpp \
      libgflags-dev libgoogle-glog-dev nlohmann-json3-dev libdw-dev libusb-1.0-0-dev libudev-dev \
      libegl1 libgl-dev usbutils python3-yaml git \
    && rm -rf /var/lib/apt/lists/*

# 소스 (커밋 고정) + 우리 패치
WORKDIR /root/limo_jazzy_ws
COPY docker/limo_jazzy.repos docker/fetch_sources.py docker/patches/ /tmp/limo_jazzy/
RUN mkdir -p src && python3 /tmp/limo_jazzy/fetch_sources.py /tmp/limo_jazzy/limo_jazzy.repos src
RUN cd src/limo_ros2 && git apply /tmp/limo_jazzy/limo_ros2.patch && rm -rf limo_car \
 && cd ../ydlidar_ros2_driver && git apply /tmp/limo_jazzy/ydlidar_ros2_driver.patch
COPY limo_jazzy_bringup src/limo_jazzy_bringup
COPY tools /root/limo_jazzy_tools

# 빌드 (Orbbec 노드는 RPATH 로 src/OrbbecSDK_ROS2/orbbec_camera/SDK/lib/arm64 를 본다 -> src 를 지우지 않는다)
RUN source /opt/ros/jazzy/setup.bash \
 && MAKEFLAGS=-j4 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

RUN echo 'source /opt/ros/jazzy/setup.bash && source /root/limo_jazzy_ws/install/setup.bash' >> /root/.bashrc
CMD ["sleep", "infinity"]
