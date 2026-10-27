cmake_minimum_required(VERSION 3.0.2)
project(dual_camera_driver)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  roscpp
  sensor_msgs
  std_msgs
  image_transport
)

find_package(OpenCV REQUIRED)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dual_camera_driver
  CATKIN_DEPENDS cv_bridge image_transport roscpp sensor_msgs std_msgs
#  DEPENDS system_lib
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  include
)

add_executable(dual_camera_node src/dual_camera_node.cpp)
target_link_libraries(dual_camera_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} rt)

add_executable(video_publisher src/video_publisher.cpp)
target_link_libraries(video_publisher ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} rt)
