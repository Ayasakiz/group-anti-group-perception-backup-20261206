# Install script for directory: /home/ubuntu/catkin_ws/src/assoc_tracker_dual

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/ubuntu/catkin_ws/install")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/pkgconfig" TYPE FILE FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/assoc_tracker_dual.pc")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/assoc_tracker_dual/cmake" TYPE FILE FILES
    "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/assoc_tracker_dualConfig.cmake"
    "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/assoc_tracker_dualConfig-version.cmake"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/assoc_tracker_dual" TYPE FILE FILES "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/package.xml")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/assoc_tracker_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/fused_assoc_tracker_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/camera_manager.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/roi_crop_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/two_stage_detector_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/integrated_two_stage_detector_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/embedded_yolo_detector_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/fused_two_stage_tracker_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/bench_assoc_tracker_video.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/multi_assoc_tracker_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/multi_assoc_tracker_two_stage_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/multi_target_short_long_recovery_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/render_multi_assoc_tracker_video.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/assoc_tracker_dual/catkin_generated/installspace/render_multi_assoc_tracker_video_small_target.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual" TYPE PROGRAM FILES
    "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/assoc_topics.py"
    "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/classifier_filter.py"
    "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/multi_assoc_tracker_core.py"
    "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/multi_assoc_tracker_core_small_target.py"
    "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/short_long_recovery_core.py"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/assoc_tracker_dual/yolo_runtime" TYPE DIRECTORY FILES "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/yolo_runtime/" FILES_MATCHING REGEX "/[^/]*\\.py$")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/assoc_tracker_dual/launch" TYPE DIRECTORY FILES "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/launch/")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/assoc_tracker_dual/docs" TYPE DIRECTORY FILES "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/docs/")
endif()

