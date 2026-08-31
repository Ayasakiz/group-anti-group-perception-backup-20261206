cmake_minimum_required(VERSION 3.0.2)
project(gimbal_control)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  std_msgs
  uav_interfaces
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp geometry_msgs std_msgs uav_interfaces
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# Gimbal Tracking Node
add_executable(gimbal_tracking_node src/gimbal_tracking_node.cpp)
add_dependencies(gimbal_tracking_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(gimbal_tracking_node ${catkin_LIBRARIES})


install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(PROGRAMS
  scripts/comprehensive_test.py
  scripts/verify_tracking_pid.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
