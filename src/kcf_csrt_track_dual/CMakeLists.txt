cmake_minimum_required(VERSION 3.10)
project(kcf_csrt_track_dual)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=native -fopenmp")

find_package(catkin REQUIRED COMPONENTS
  rospy
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  detection_msgs
  message_generation # 必须有
)

# 直接使用本地修改版 OpenCV（确保 CSRT/Tracking 走本地 4.5.4）
set(OpenCV_DIR "/home/ubuntu/opencv-4.5.4/build" CACHE PATH "Path to local patched OpenCV config" FORCE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc highgui videoio tracking)
message(STATUS "kcf_csrt_track_dual OpenCV version    : ${OpenCV_VERSION}")
message(STATUS "kcf_csrt_track_dual OpenCV config dir : ${OpenCV_DIR}")
find_package(OpenMP REQUIRED)

# 嵌入式 CSRT：可选 GPU batch ADMM（与 opencv_contrib tracking/src/csrt_admm_cuda.cu 同源）
option(KCF_CSRT_EMBEDDED_CUDA_ADMM "embedded CSRT: GPU batch ADMM (cuFFT)" ON)
set(KCF_CSRT_ADMM_CUDA_TARGET "")
set(HAVE_KCF_CUDA_ADMM 0)
if(KCF_CSRT_EMBEDDED_CUDA_ADMM)
  find_package(CUDA QUIET)
  if(CUDA_FOUND)
    include(CheckLanguage)
    check_language(CUDA)
    if(CMAKE_CUDA_COMPILER)
      enable_language(CUDA)
      add_library(kcf_csrt_admm_cuda STATIC src/embedded_csrt/csrt_admm_cuda.cu)
      target_include_directories(kcf_csrt_admm_cuda PRIVATE ${CUDA_INCLUDE_DIRS})
      set_target_properties(kcf_csrt_admm_cuda PROPERTIES POSITION_INDEPENDENT_CODE ON)
      if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.18")
        set_target_properties(kcf_csrt_admm_cuda PROPERTIES CUDA_ARCHITECTURES "72;87")
      else()
        target_compile_options(kcf_csrt_admm_cuda PRIVATE
          $<$<COMPILE_LANGUAGE:CUDA>:-gencode=arch=compute_72,code=sm_72 -gencode=arch=compute_87,code=sm_87>)
      endif()
      target_link_libraries(kcf_csrt_admm_cuda PUBLIC ${CUDA_CUFFT_LIBRARIES} ${CUDA_LIBRARIES})
      set(KCF_CSRT_ADMM_CUDA_TARGET kcf_csrt_admm_cuda)
      set(HAVE_KCF_CUDA_ADMM 1)
      message(STATUS "kcf_csrt_track_dual: embedded CSRT CUDA ADMM ON (nvcc: ${CMAKE_CUDA_COMPILER})")
    else()
      message(STATUS "kcf_csrt_track_dual: no nvcc (check_language CUDA failed), ADMM on CPU")
    endif()
  else()
    message(STATUS "kcf_csrt_track_dual: find_package(CUDA) not found, ADMM on CPU")
  endif()
endif()

# 1. 添加服务文件
add_service_files(
  FILES
  YoloDetect.srv
)

# 2. 添加消息文件
add_message_files(
  FILES
  YoloDetection.msg
  YoloResult.msg
)

# 3. 生成消息和服务
generate_messages(
  DEPENDENCIES
  std_msgs
  sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy roscpp std_msgs sensor_msgs geometry_msgs detection_msgs message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# 包内嵌入式 CSRT（源码在 include/.../embedded_csrt 与 src/embedded_csrt，与 DSST 一样随包维护）
set(EMBEDDED_CSRT_SRCS
  src/embedded_csrt/csrt_color_names_data.cpp
  src/embedded_csrt/trackerCSRTUtils.cpp
  src/embedded_csrt/trackerCSRTScaleEstimation.cpp
  src/embedded_csrt/trackerCSRTSegmentation.cpp
  src/embedded_csrt/tracker_csrt_engine.cpp
)

# 4. 编译 C++ 节点（含跟踪算法框架）
add_executable(cpp_tracker_node_dual
  src/cpp_tracker_node.cpp
  src/tracker_kcf.cpp
  src/tracker_csrt.cpp
  src/tracker_csrt_faster.cpp
  src/tracker_dsst.cpp
  src/dsst_tracker.cpp
  src/fhog.cpp
  src/tracker_factory.cpp
  ${EMBEDDED_CSRT_SRCS}
)
add_dependencies(cpp_tracker_node_dual ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(cpp_tracker_node_dual PUBLIC ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

if(OpenMP_CXX_FOUND)
    target_link_libraries(cpp_tracker_node_dual PUBLIC OpenMP::OpenMP_CXX)
endif()

if(HAVE_KCF_CUDA_ADMM)
  target_compile_definitions(cpp_tracker_node_dual PRIVATE KCF_CSRT_EMBEDDED_CUDA_ADMM=1)
  target_link_libraries(cpp_tracker_node_dual PUBLIC
    -Wl,--whole-archive ${KCF_CSRT_ADMM_CUDA_TARGET} -Wl,--no-whole-archive
    ${CUDA_CUFFT_LIBRARIES}
    ${CUDA_LIBRARIES})
endif()

# 5. DSST + YOLO 基准测试（不依赖 ROS，嵌入 Python 加载 YOLOv5）
find_package(PythonLibs 3 REQUIRED)
add_executable(bench_dsst_dual
  src/bench_dsst_dual.cpp
  src/dsst_tracker.cpp
  src/fhog.cpp
)
target_include_directories(bench_dsst_dual PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
  ${PYTHON_INCLUDE_DIRS}
)
target_link_libraries(bench_dsst_dual PRIVATE
  ${OpenCV_LIBRARIES}
  ${PYTHON_LIBRARIES}
  stdc++fs
)
if(OpenMP_CXX_FOUND)
    target_link_libraries(bench_dsst_dual PRIVATE OpenMP::OpenMP_CXX)
endif()

# 6. 视频 + 手动框选跟踪（Python，无YOLO）- 见 scripts/video_manual_track.py
catkin_install_python(PROGRAMS
  scripts/camera_manager.py
  scripts/video_manual_track.py
  scripts/yolo_service_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
