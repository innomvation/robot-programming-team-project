cmake_minimum_required(VERSION 3.8)
project(ts_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/FindObject.action"
  "action/PickObject.action"
  "action/PlaceObject.action"
  "action/AlignToStation.action"
  "action/ParkAlongSide.action"
  "srv/CheckSetting.srv"
  DEPENDENCIES geometry_msgs action_msgs
)

ament_package()
