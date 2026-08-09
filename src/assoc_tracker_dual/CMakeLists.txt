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
  scripts/fused_assoc_tracker_node.py
  scripts/fused_multi_assoc_tracker_node.py
  scripts/multi_assoc_tracker_node.py
  scripts/camera_manager.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/assoc_topics.py
  scripts/assoc_tracker_core.py
  scripts/classifier_filter.py
  scripts/embedded_yolo.py
  scripts/multi_assoc_tracker_core.py
  scripts/bytetrack_tracker.py
  scripts/bytetrack_assoc_adapter.py
  scripts/background_context.py
  scripts/target_error_frame_lock.py
  scripts/tools.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY scripts/yolo_runtime/
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}/yolo_runtime
  FILES_MATCHING PATTERN "*.py"
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY docs/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/docs
)
