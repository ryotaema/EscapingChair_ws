cmake_minimum_required(VERSION 3.8)
project(chair_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PersonState.msg"
  "msg/SafetyStatus.msg"
  "msg/RobotState.msg"
  "msg/TauntEvent.msg"
  "msg/PersonDetection.msg"
  "msg/PersonDetections.msg"
  DEPENDENCIES std_msgs
)

ament_package()
