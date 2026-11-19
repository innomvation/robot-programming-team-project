# 공식 ROS 2 Jazzy 데스크탑 이미지(RViz 포함) + Nav2 RViz 패널 + Fast DDS + 압축 카메라 플러그인
FROM osrf/ros:jazzy-desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-nav2-rviz-plugins ros-jazzy-rmw-fastrtps-cpp ros-jazzy-image-transport-plugins \
    && rm -rf /var/lib/apt/lists/*
