# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "kcf_csrt_track_dual: 2 messages, 1 services")

set(MSG_I_FLAGS "-Ikcf_csrt_track_dual:/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg;-Istd_msgs:/opt/ros/noetic/share/std_msgs/cmake/../msg;-Isensor_msgs:/opt/ros/noetic/share/sensor_msgs/cmake/../msg;-Igeometry_msgs:/opt/ros/noetic/share/geometry_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(geneus REQUIRED)
find_package(genlisp REQUIRED)
find_package(gennodejs REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(kcf_csrt_track_dual_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" NAME_WE)
add_custom_target(_kcf_csrt_track_dual_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "kcf_csrt_track_dual" "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" ""
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" NAME_WE)
add_custom_target(_kcf_csrt_track_dual_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "kcf_csrt_track_dual" "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" "kcf_csrt_track_dual/YoloDetection:std_msgs/Header"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" NAME_WE)
add_custom_target(_kcf_csrt_track_dual_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "kcf_csrt_track_dual" "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" "std_msgs/Header:kcf_csrt_track_dual/YoloDetection:sensor_msgs/Image:kcf_csrt_track_dual/YoloResult"
)

#
#  langs = gencpp;geneus;genlisp;gennodejs;genpy
#

### Section generating for lang: gencpp
### Generating Messages
_generate_msg_cpp(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/kcf_csrt_track_dual
)
_generate_msg_cpp(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Services
_generate_srv_cpp(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Module File
_generate_module_cpp(kcf_csrt_track_dual
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/kcf_csrt_track_dual
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(kcf_csrt_track_dual_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(kcf_csrt_track_dual_generate_messages kcf_csrt_track_dual_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_cpp _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_cpp _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_cpp _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(kcf_csrt_track_dual_gencpp)
add_dependencies(kcf_csrt_track_dual_gencpp kcf_csrt_track_dual_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS kcf_csrt_track_dual_generate_messages_cpp)

### Section generating for lang: geneus
### Generating Messages
_generate_msg_eus(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/kcf_csrt_track_dual
)
_generate_msg_eus(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Services
_generate_srv_eus(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Module File
_generate_module_eus(kcf_csrt_track_dual
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/kcf_csrt_track_dual
  "${ALL_GEN_OUTPUT_FILES_eus}"
)

add_custom_target(kcf_csrt_track_dual_generate_messages_eus
  DEPENDS ${ALL_GEN_OUTPUT_FILES_eus}
)
add_dependencies(kcf_csrt_track_dual_generate_messages kcf_csrt_track_dual_generate_messages_eus)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_eus _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_eus _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_eus _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(kcf_csrt_track_dual_geneus)
add_dependencies(kcf_csrt_track_dual_geneus kcf_csrt_track_dual_generate_messages_eus)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS kcf_csrt_track_dual_generate_messages_eus)

### Section generating for lang: genlisp
### Generating Messages
_generate_msg_lisp(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/kcf_csrt_track_dual
)
_generate_msg_lisp(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Services
_generate_srv_lisp(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Module File
_generate_module_lisp(kcf_csrt_track_dual
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/kcf_csrt_track_dual
  "${ALL_GEN_OUTPUT_FILES_lisp}"
)

add_custom_target(kcf_csrt_track_dual_generate_messages_lisp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_lisp}
)
add_dependencies(kcf_csrt_track_dual_generate_messages kcf_csrt_track_dual_generate_messages_lisp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_lisp _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_lisp _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_lisp _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(kcf_csrt_track_dual_genlisp)
add_dependencies(kcf_csrt_track_dual_genlisp kcf_csrt_track_dual_generate_messages_lisp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS kcf_csrt_track_dual_generate_messages_lisp)

### Section generating for lang: gennodejs
### Generating Messages
_generate_msg_nodejs(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/kcf_csrt_track_dual
)
_generate_msg_nodejs(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Services
_generate_srv_nodejs(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Module File
_generate_module_nodejs(kcf_csrt_track_dual
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/kcf_csrt_track_dual
  "${ALL_GEN_OUTPUT_FILES_nodejs}"
)

add_custom_target(kcf_csrt_track_dual_generate_messages_nodejs
  DEPENDS ${ALL_GEN_OUTPUT_FILES_nodejs}
)
add_dependencies(kcf_csrt_track_dual_generate_messages kcf_csrt_track_dual_generate_messages_nodejs)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_nodejs _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_nodejs _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_nodejs _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(kcf_csrt_track_dual_gennodejs)
add_dependencies(kcf_csrt_track_dual_gennodejs kcf_csrt_track_dual_generate_messages_nodejs)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS kcf_csrt_track_dual_generate_messages_nodejs)

### Section generating for lang: genpy
### Generating Messages
_generate_msg_py(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual
)
_generate_msg_py(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Services
_generate_srv_py(kcf_csrt_track_dual
  "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual
)

### Generating Module File
_generate_module_py(kcf_csrt_track_dual
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(kcf_csrt_track_dual_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(kcf_csrt_track_dual_generate_messages kcf_csrt_track_dual_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloDetection.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_py _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/msg/YoloResult.msg" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_py _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/srv/YoloDetect.srv" NAME_WE)
add_dependencies(kcf_csrt_track_dual_generate_messages_py _kcf_csrt_track_dual_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(kcf_csrt_track_dual_genpy)
add_dependencies(kcf_csrt_track_dual_genpy kcf_csrt_track_dual_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS kcf_csrt_track_dual_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/kcf_csrt_track_dual)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/kcf_csrt_track_dual
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(kcf_csrt_track_dual_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()
if(TARGET sensor_msgs_generate_messages_cpp)
  add_dependencies(kcf_csrt_track_dual_generate_messages_cpp sensor_msgs_generate_messages_cpp)
endif()

if(geneus_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/kcf_csrt_track_dual)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/kcf_csrt_track_dual
    DESTINATION ${geneus_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_eus)
  add_dependencies(kcf_csrt_track_dual_generate_messages_eus std_msgs_generate_messages_eus)
endif()
if(TARGET sensor_msgs_generate_messages_eus)
  add_dependencies(kcf_csrt_track_dual_generate_messages_eus sensor_msgs_generate_messages_eus)
endif()

if(genlisp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/kcf_csrt_track_dual)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/kcf_csrt_track_dual
    DESTINATION ${genlisp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_lisp)
  add_dependencies(kcf_csrt_track_dual_generate_messages_lisp std_msgs_generate_messages_lisp)
endif()
if(TARGET sensor_msgs_generate_messages_lisp)
  add_dependencies(kcf_csrt_track_dual_generate_messages_lisp sensor_msgs_generate_messages_lisp)
endif()

if(gennodejs_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/kcf_csrt_track_dual)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/kcf_csrt_track_dual
    DESTINATION ${gennodejs_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_nodejs)
  add_dependencies(kcf_csrt_track_dual_generate_messages_nodejs std_msgs_generate_messages_nodejs)
endif()
if(TARGET sensor_msgs_generate_messages_nodejs)
  add_dependencies(kcf_csrt_track_dual_generate_messages_nodejs sensor_msgs_generate_messages_nodejs)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual)
  install(CODE "execute_process(COMMAND \"/usr/bin/python3\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/kcf_csrt_track_dual
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(kcf_csrt_track_dual_generate_messages_py std_msgs_generate_messages_py)
endif()
if(TARGET sensor_msgs_generate_messages_py)
  add_dependencies(kcf_csrt_track_dual_generate_messages_py sensor_msgs_generate_messages_py)
endif()
