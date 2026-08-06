cmake_minimum_required(VERSION 3.0.2)
project(mul_track)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  cv_bridge
  detection_msgs
  assoc_tracker_dual
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs cv_bridge detection_msgs assoc_tracker_dual
)

set(ASSOC_TRACKER_DUAL_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../assoc_tracker_dual")

# Keep the legacy rosrun entry points, but generate them from the canonical
# assoc_tracker_dual sources so devel and install spaces contain no broken
# source-tree symlinks.
catkin_install_python(PROGRAMS
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/multi_assoc_tracker_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/assoc_topics.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/assoc_tracker_core.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/classifier_filter.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/multi_assoc_tracker_core.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/target_error_frame_lock.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/tools.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/launch/multi_assoc_tracker.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(FILES ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/docs/multi_assoc_tracker.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  RENAME README.md
)
