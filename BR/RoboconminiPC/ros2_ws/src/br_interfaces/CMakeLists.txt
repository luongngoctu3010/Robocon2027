cmake_minimum_required(VERSION 3.10)
project(br_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BlockDetection.msg"
  "msg/BlockDetectionArray.msg"
  "msg/RobotTelemetry.msg"
  "msg/RobotFault.msg"
  "msg/LidarHealth.msg"
  "msg/MissionEvent.msg"
  "msg/MissionAction.msg"
  "msg/MissionState.msg"
  "msg/PneumaticCommand.msg"
  "msg/TaskControl.msg"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime std_msgs)
ament_package()
