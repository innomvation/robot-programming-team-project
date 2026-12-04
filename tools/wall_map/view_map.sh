#!/bin/bash
# 노트북에서 room_1204 지도 + 식기함·식탁·장애물 마커를 RViz 로 본다 (LIMO 연결 없이).
# 끄기: 이 터미널에서 Ctrl+C
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1   # LIMO·다른 ROS 와 섞이지 않게
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$PWD/${MAP:-room_1204_clean}.yaml &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p node_names:="['map_server']" -p autostart:=true &
python3 markers.py &
rviz2 -d $PWD/room_1204.rviz
kill $(jobs -p) 2>/dev/null
