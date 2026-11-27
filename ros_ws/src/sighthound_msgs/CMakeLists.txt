cmake_minimum_required(VERSION 3.16)
project(sighthound_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/CaptureEvidence.action"
  "action/ObserveLadder.action"
  "action/SetPosture.action"
  "msg/CodeSighting.msg"
  "msg/InspectionEvent.msg"
  "msg/Ladder.msg"
  "msg/LadderCrop.msg"
  "msg/LadderArray.msg"
  "msg/ViewGap.msg"
  "msg/Viewpoint.msg"
  "srv/LadderApproach.srv"
  "srv/LadderViewpoints.srv"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs sensor_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
