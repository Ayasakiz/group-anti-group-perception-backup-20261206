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
  scripts/multi_assoc_tracker_node.py
  scripts/multi_assoc_tracker_two_stage_node.py
  scripts/multi_target_short_long_recovery_node.py
  scripts/render_multi_assoc_tracker_video.py
  scripts/render_multi_assoc_tracker_video_small_target.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/assoc_topics.py
  scripts/classifier_filter.py
  scripts/multi_assoc_tracker_core.py
  scripts/multi_assoc_tracker_core_small_target.py
  scripts/short_long_recovery_core.py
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
