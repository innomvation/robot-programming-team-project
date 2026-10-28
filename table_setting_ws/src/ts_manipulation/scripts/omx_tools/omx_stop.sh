#!/bin/bash
# stop OMX teleop inside container without matching this script itself
for pat in "ros2 launch open_manipulator_bringup" "ros2_control_node" "joint_trajectory_executor" "trigger_position"; do
  for p in $(pgrep -f "$pat"); do [ "$p" != "$$" ] && kill -INT "$p" 2>/dev/null; done
done
sleep 4
for pat in "ros2_control_node" "ros2 launch open_manipulator_bringup"; do pkill -9 -f "$pat" 2>/dev/null; done
sleep 1
pgrep -fa "ros2_control_node|launch open_manipulator" | cut -c1-80 || echo "all stopped"
