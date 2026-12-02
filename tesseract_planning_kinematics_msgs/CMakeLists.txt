cmake_minimum_required(VERSION 3.16)
project(tesseract_planning_kinematics_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tesseract_planning_profile_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Contact.msg"
  "msg/NamedJointState.msg"
  "msg/KinematicGroupInfo.msg"
  "msg/IKSolution.msg"
  "msg/LinkVisual.msg"
  "msg/TrajectoryContact.msg"
  "srv/GetKinematicsInfo.srv"
  "srv/ComputeFK.srv"
  "srv/ComputeIK.srv"
  "srv/GetLinkVisuals.srv"
  "srv/ResolveProfiles.srv"
  "srv/CheckTrajectory.srv"
  DEPENDENCIES geometry_msgs tesseract_planning_profile_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
