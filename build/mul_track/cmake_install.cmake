# Install script for directory: /home/ubuntu/catkin_ws/src/mul_track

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
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/pkgconfig" TYPE FILE FILES "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/mul_track.pc")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/mul_track/cmake" TYPE FILE FILES
    "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/mul_trackConfig.cmake"
    "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/mul_trackConfig-version.cmake"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/mul_track" TYPE FILE FILES "/home/ubuntu/catkin_ws/src/mul_track/package.xml")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/mul_track" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/multi_assoc_tracker_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/mul_track" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/multi_assoc_tracker_two_stage_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/mul_track" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/multi_target_short_long_recovery_node.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/mul_track" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/render_multi_assoc_tracker_video.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/mul_track" TYPE PROGRAM FILES "/home/ubuntu/catkin_ws/build/mul_track/catkin_generated/installspace/render_multi_assoc_tracker_video_small_target.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/mul_track" TYPE PROGRAM FILES
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/scripts/classifier_filter.py"
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/scripts/multi_assoc_tracker_core.py"
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/scripts/multi_assoc_tracker_core_small_target.py"
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/scripts/short_long_recovery_core.py"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/mul_track/launch" TYPE FILE FILES
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/launch/multi_assoc_tracker.launch"
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/launch/multi_assoc_tracker_short_long_recovery.launch"
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/launch/multi_assoc_tracker_two_stage.launch"
    "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/launch/short_long_recovery.launch"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/mul_track" TYPE FILE RENAME "README.md" FILES "/home/ubuntu/catkin_ws/src/mul_track/../assoc_tracker_dual/docs/multi_assoc_tracker.md")
endif()

