cmake_minimum_required(VERSION 3.0.2)
project(rtp_gimbal_bridge)

find_package(catkin REQUIRED COMPONENTS
  assoc_tracker_dual
  cv_bridge
  geometry_msgs
  rospy
  sensor_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS assoc_tracker_dual cv_bridge geometry_msgs rospy sensor_msgs std_msgs
)

catkin_install_python(PROGRAMS
  scripts/gimbal_udp_bridge.py
  scripts/ground_station_dual_viewer.py
  scripts/raw_image_relay_recorder.py
  scripts/result_udp_streamer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/rtp_topics.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
