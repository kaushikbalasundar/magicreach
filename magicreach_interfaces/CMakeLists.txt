cmake_minimum_required(VERSION 3.20)
project(magicreach_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotInfo.msg"
  "msg/MountConfig.msg"
  "msg/ObstacleBox.msg"
  "msg/TaskConstraints.msg"
  "msg/JointUtilization.msg"
  "msg/SolvedBubble.msg"
  "msg/WorkspaceMetrics.msg"
  "msg/ConfigCandidate.msg"
  "msg/VolumeTourInfo.msg"
  "msg/SolveProgress.msg"
  "msg/ReplayStatus.msg"
  "msg/WorkspaceState.msg"
  "srv/ListRobots.srv"
  "srv/SelectRobot.srv"
  "srv/AnalyzeWorkspace.srv"
  "srv/SolveIK.srv"
  "srv/OptimizeConfig.srv"
  "srv/SetJointState.srv"
  "srv/ControlReplay.srv"
  "srv/SetSlice.srv"
  "srv/AnalyzeWorkpiece.srv"
  "srv/ComputeBasePlacement.srv"
  "srv/ExportMap.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
