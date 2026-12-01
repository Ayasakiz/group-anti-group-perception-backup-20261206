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

# The Python implementation remains the portable fallback.  When pybind11,
# Python development headers, OpenCV and the native tracker implementation are
# available, build the drop-in ``assoc_tracker_cpp`` extension beside the
# installed Python scripts.
find_package(OpenCV QUIET COMPONENTS core imgproc)
find_package(Python3 QUIET COMPONENTS Interpreter Development.Module)
find_package(pybind11 CONFIG QUIET)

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
  scripts/offline_tracker_benchmark.py
  scripts/offline_yolo_pt_detect.py
  scripts/bytetrack_tracker.py
  scripts/bytetrack_assoc_adapter.py
  scripts/background_context.py
  scripts/target_error_frame_lock.py
  scripts/tools.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(pybind11_FOUND AND OpenCV_FOUND AND Python3_Development.Module_FOUND
   AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/assoc_tracker.cpp")
  pybind11_add_module(assoc_tracker_cpp MODULE
    src/assoc_tracker.cpp
    src/assoc_tracker_py.cpp
  )
  target_compile_features(assoc_tracker_cpp PRIVATE cxx_std_14)
  target_include_directories(assoc_tracker_cpp PRIVATE
    include
    ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(assoc_tracker_cpp PRIVATE ${OpenCV_LIBRARIES})
  set_target_properties(assoc_tracker_cpp PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY
      "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}"
    RUNTIME_OUTPUT_DIRECTORY
      "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}"
  )
  install(TARGETS assoc_tracker_cpp
    LIBRARY DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
  )
else()
  message(STATUS
    "assoc_tracker_cpp disabled: install pybind11, Python development headers, "
    "OpenCV and src/assoc_tracker.cpp to enable the native backend")
endif()

# Multi-target association tracker: same optional build contract as the
# single-target module. The ROS node keeps the Python implementation as its
# fallback, so a machine without the extension still launches unchanged.
if(pybind11_FOUND AND OpenCV_FOUND AND Python3_Development.Module_FOUND
   AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/multi_assoc_tracker.cpp")
  pybind11_add_module(multi_assoc_tracker_cpp MODULE
    src/assoc_tracker.cpp
    src/multi_assoc_tracker.cpp
    src/multi_assoc_tracker_py.cpp
  )
  target_compile_features(multi_assoc_tracker_cpp PRIVATE cxx_std_14)
  target_include_directories(multi_assoc_tracker_cpp PRIVATE
    include
    ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(multi_assoc_tracker_cpp PRIVATE ${OpenCV_LIBRARIES})
  set_target_properties(multi_assoc_tracker_cpp PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY
      "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}"
    RUNTIME_OUTPUT_DIRECTORY
      "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}"
  )
  install(TARGETS multi_assoc_tracker_cpp
    LIBRARY DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
  )
else()
  message(STATUS
    "multi_assoc_tracker_cpp disabled: install pybind11, Python development "
    "headers, OpenCV and src/multi_assoc_tracker.cpp to enable the native backend")
endif()

# AutoTrack can also be linked directly from C++ ROS nodes. The standalone
# native/CMakeLists.txt builds the offline video runner without catkin.
if(OpenCV_FOUND)
  add_library(autotrack_core
    src/autotrack.cpp
    third_party/fhog/gradient.cpp
  )
  target_compile_features(autotrack_core PUBLIC cxx_std_14)
  target_include_directories(autotrack_core PUBLIC include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(autotrack_core PUBLIC ${OpenCV_LIBRARIES})
  install(TARGETS autotrack_core
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
  install(DIRECTORY assets/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/assets)
endif()

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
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
