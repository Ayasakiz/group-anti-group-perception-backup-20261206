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
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/multi_assoc_tracker_two_stage_node.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/multi_target_short_long_recovery_node.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/render_multi_assoc_tracker_video.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/render_multi_assoc_tracker_video_small_target.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/classifier_filter.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/multi_assoc_tracker_core.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/multi_assoc_tracker_core_small_target.py
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/scripts/short_long_recovery_core.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/launch/multi_assoc_tracker.launch
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/launch/multi_assoc_tracker_short_long_recovery.launch
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/launch/multi_assoc_tracker_two_stage.launch
  ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/launch/short_long_recovery.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(FILES ${ASSOC_TRACKER_DUAL_SOURCE_DIR}/docs/multi_assoc_tracker.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  RENAME README.md
)
