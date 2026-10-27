# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "uav_interfaces: 7 messages, 1 services")

set(MSG_I_FLAGS "-Iuav_interfaces:/home/ubuntu/catkin_ws/src/uav_interfaces/msg;-Igeometry_msgs:/opt/ros/noetic/share/geometry_msgs/cmake/../msg;-Istd_msgs:/opt/ros/noetic/share/std_msgs/cmake/../msg;-Isensor_msgs:/opt/ros/noetic/share/sensor_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(geneus REQUIRED)
find_package(genlisp REQUIRED)
find_package(gennodejs REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(uav_interfaces_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" ""
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" "std_msgs/Header:uav_interfaces/YoloDetection"
)

get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" NAME_WE)
add_custom_target(_uav_interfaces_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "uav_interfaces" "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" "std_msgs/Header:sensor_msgs/Image:uav_interfaces/YoloResult:uav_interfaces/YoloDetection"
)

#
#  langs = gencpp;geneus;genlisp;gennodejs;genpy
#

### Section generating for lang: gencpp
### Generating Messages
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)

### Generating Services
_generate_srv_cpp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
)

### Generating Module File
_generate_module_cpp(uav_interfaces
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(uav_interfaces_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(uav_interfaces_generate_messages uav_interfaces_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_cpp _uav_interfaces_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(uav_interfaces_gencpp)
add_dependencies(uav_interfaces_gencpp uav_interfaces_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS uav_interfaces_generate_messages_cpp)

### Section generating for lang: geneus
### Generating Messages
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)
_generate_msg_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)

### Generating Services
_generate_srv_eus(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
)

### Generating Module File
_generate_module_eus(uav_interfaces
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
  "${ALL_GEN_OUTPUT_FILES_eus}"
)

add_custom_target(uav_interfaces_generate_messages_eus
  DEPENDS ${ALL_GEN_OUTPUT_FILES_eus}
)
add_dependencies(uav_interfaces_generate_messages uav_interfaces_generate_messages_eus)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_eus _uav_interfaces_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(uav_interfaces_geneus)
add_dependencies(uav_interfaces_geneus uav_interfaces_generate_messages_eus)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS uav_interfaces_generate_messages_eus)

### Section generating for lang: genlisp
### Generating Messages
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)
_generate_msg_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)

### Generating Services
_generate_srv_lisp(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
)

### Generating Module File
_generate_module_lisp(uav_interfaces
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
  "${ALL_GEN_OUTPUT_FILES_lisp}"
)

add_custom_target(uav_interfaces_generate_messages_lisp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_lisp}
)
add_dependencies(uav_interfaces_generate_messages uav_interfaces_generate_messages_lisp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_lisp _uav_interfaces_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(uav_interfaces_genlisp)
add_dependencies(uav_interfaces_genlisp uav_interfaces_generate_messages_lisp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS uav_interfaces_generate_messages_lisp)

### Section generating for lang: gennodejs
### Generating Messages
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)
_generate_msg_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)

### Generating Services
_generate_srv_nodejs(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
)

### Generating Module File
_generate_module_nodejs(uav_interfaces
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
  "${ALL_GEN_OUTPUT_FILES_nodejs}"
)

add_custom_target(uav_interfaces_generate_messages_nodejs
  DEPENDS ${ALL_GEN_OUTPUT_FILES_nodejs}
)
add_dependencies(uav_interfaces_generate_messages uav_interfaces_generate_messages_nodejs)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_nodejs _uav_interfaces_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(uav_interfaces_gennodejs)
add_dependencies(uav_interfaces_gennodejs uav_interfaces_generate_messages_nodejs)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS uav_interfaces_generate_messages_nodejs)

### Section generating for lang: genpy
### Generating Messages
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)
_generate_msg_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)

### Generating Services
_generate_srv_py(uav_interfaces
  "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg;/opt/ros/noetic/share/sensor_msgs/cmake/../msg/Image.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg;/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
)

### Generating Module File
_generate_module_py(uav_interfaces
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(uav_interfaces_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(uav_interfaces_generate_messages uav_interfaces_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/CtrlCommand.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/EgoState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/MissionMode.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/Setpoint.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/TargetState.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloDetection.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/msg/YoloResult.msg" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/ubuntu/catkin_ws/src/uav_interfaces/srv/YoloDetect.srv" NAME_WE)
add_dependencies(uav_interfaces_generate_messages_py _uav_interfaces_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(uav_interfaces_genpy)
add_dependencies(uav_interfaces_genpy uav_interfaces_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS uav_interfaces_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/uav_interfaces
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_cpp)
  add_dependencies(uav_interfaces_generate_messages_cpp geometry_msgs_generate_messages_cpp)
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(uav_interfaces_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()
if(TARGET sensor_msgs_generate_messages_cpp)
  add_dependencies(uav_interfaces_generate_messages_cpp sensor_msgs_generate_messages_cpp)
endif()

if(geneus_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/uav_interfaces
    DESTINATION ${geneus_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_eus)
  add_dependencies(uav_interfaces_generate_messages_eus geometry_msgs_generate_messages_eus)
endif()
if(TARGET std_msgs_generate_messages_eus)
  add_dependencies(uav_interfaces_generate_messages_eus std_msgs_generate_messages_eus)
endif()
if(TARGET sensor_msgs_generate_messages_eus)
  add_dependencies(uav_interfaces_generate_messages_eus sensor_msgs_generate_messages_eus)
endif()

if(genlisp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/uav_interfaces
    DESTINATION ${genlisp_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_lisp)
  add_dependencies(uav_interfaces_generate_messages_lisp geometry_msgs_generate_messages_lisp)
endif()
if(TARGET std_msgs_generate_messages_lisp)
  add_dependencies(uav_interfaces_generate_messages_lisp std_msgs_generate_messages_lisp)
endif()
if(TARGET sensor_msgs_generate_messages_lisp)
  add_dependencies(uav_interfaces_generate_messages_lisp sensor_msgs_generate_messages_lisp)
endif()

if(gennodejs_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/uav_interfaces
    DESTINATION ${gennodejs_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_nodejs)
  add_dependencies(uav_interfaces_generate_messages_nodejs geometry_msgs_generate_messages_nodejs)
endif()
if(TARGET std_msgs_generate_messages_nodejs)
  add_dependencies(uav_interfaces_generate_messages_nodejs std_msgs_generate_messages_nodejs)
endif()
if(TARGET sensor_msgs_generate_messages_nodejs)
  add_dependencies(uav_interfaces_generate_messages_nodejs sensor_msgs_generate_messages_nodejs)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces)
  install(CODE "execute_process(COMMAND \"/usr/bin/python3\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/uav_interfaces
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET geometry_msgs_generate_messages_py)
  add_dependencies(uav_interfaces_generate_messages_py geometry_msgs_generate_messages_py)
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(uav_interfaces_generate_messages_py std_msgs_generate_messages_py)
endif()
if(TARGET sensor_msgs_generate_messages_py)
  add_dependencies(uav_interfaces_generate_messages_py sensor_msgs_generate_messages_py)
endif()
