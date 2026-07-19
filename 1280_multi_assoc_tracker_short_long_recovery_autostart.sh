#!/bin/bash
set -e

# This is an opt-in startup script for the new short-search/long-track flow.
# It deliberately uses a different tmux session from 1280_detect_autostart.sh.
SESSION="detect1280_short_long_recovery"
LEGACY_SESSION="detect1280"
WORKSPACE="/home/ubuntu/catkin_ws"
ENV_SETUP="source /opt/ros/noetic/setup.bash; source ${WORKSPACE}/devel/setup.bash; cd ${WORKSPACE}"

SHORT_WEIGHTS="${WORKSPACE}/src/yolov5_ros/xiaobaji_yolov5s_best_2k_1280_int8.engine"
LONG_WEIGHTS="${WORKSPACE}/src/yolov5_ros/xiaobaji_yolov5s_best_2k_1280_int8.engine"
RESULT_HOST="192.168.1.82"

if ! command -v tmux >/dev/null 2>&1; then
    echo "tmux is not installed. Run: sudo apt install tmux"
    exit 1
fi

if tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "tmux session '${SESSION}' already exists."
    exit 0
fi

# Both stacks use global ROS topics and node names. Do not start this opt-in
# stack beside the legacy 1280 stack, otherwise the two launch graphs compete.
if tmux has-session -t "${LEGACY_SESSION}" 2>/dev/null; then
    echo "tmux session '${LEGACY_SESSION}' is running. Stop it before starting this stack."
    exit 1
fi

run_window() {
    local name="$1"
    local command="$2"

    tmux new-window -t "${SESSION}" -n "${name}" \
        "bash -lc '${ENV_SETUP}; echo [${name}] starting; ${command}; rc=\$?; echo; echo [${name}] exited with code \$rc; exec bash'"
}

tmux new-session -d -s "${SESSION}" -n camera \
    "bash -lc '${ENV_SETUP}; echo [camera] starting; roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1280 height:=704; rc=\$?; echo; echo [camera] exited with code \$rc; exec bash'"

# Let the camera nodes advertise both image topics before loading the detector
# and tracker models.
sleep 4

run_window "tracker" "roslaunch mul_track multi_assoc_tracker_short_long_recovery.launch \
short_yolo_weights:=${SHORT_WEIGHTS} \
long_yolo_weights:=${LONG_WEIGHTS} \
yolo_device:=0 \
publish_result_image:=true \
stream_result_h264:=true \
result_stream_host:=${RESULT_HOST}"

run_window "video" "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=${RESULT_HOST}"

run_window "gimbal_control" "roslaunch gimbal_control 1280_gimbal_tracking.launch"

tmux list-windows -t "${SESSION}"
