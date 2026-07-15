cmake_minimum_required(VERSION 3.0.2)
project(assoc_tracker_dual)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  cv_bridge
  detection_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs cv_bridge detection_msgs
)

catkin_install_python(PROGRAMS
  scripts/assoc_tracker_node.py
  scripts/fused_assoc_tracker_node.py
  scripts/camera_manager.py
  scripts/roi_crop_node.py
  scripts/two_stage_detector_node.py
  scripts/integrated_two_stage_detector_node.py
  scripts/embedded_yolo_detector_node.py
  scripts/fused_two_stage_tracker_node.py
  scripts/bench_assoc_tracker_video.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/assoc_topics.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY scripts/yolo_runtime/
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}/yolo_runtime
  FILES_MATCHING PATTERN "*.py"
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
