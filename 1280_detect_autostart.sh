#!/bin/bash
set -e

SESSION="detect1280"
WORKSPACE="/home/ubuntu/catkin_ws"
ENV_SETUP="source /opt/ros/noetic/setup.bash; source ${WORKSPACE}/devel/setup.bash; cd ${WORKSPACE}"
BRIDGE_CONFIG="${HOME}/antiswarm/config/bridge.yaml"

if [ -f "${BRIDGE_CONFIG}" ]; then
    GROUND_IP=$(grep 'ground:' "${BRIDGE_CONFIG}" | awk '{print $2}')
else
    GROUND_IP="192.168.1.213"
fi

if [ -z "${GROUND_IP}" ]; then
    echo "Could not determine ground station IP from ${BRIDGE_CONFIG}."
    exit 1
fi
echo "Using ground station IP: ${GROUND_IP}"

if ! command -v tmux >/dev/null 2>&1; then
    echo "tmux is not installed. Run: sudo apt install tmux"
    exit 1
fi

if tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "tmux session '${SESSION}' already exists."
    exit 0
fi

run_window() {
    local name="$1"
    local command="$2"

    tmux new-window -t "${SESSION}" -n "${name}" \
        "bash -lc '${ENV_SETUP}; echo [${name}] starting; ${command}; rc=\$?; echo; echo [${name}] exited with code \$rc; exec bash'"
}

tmux new-session -d -s "${SESSION}" -n camera \
    "bash -lc '${ENV_SETUP}; echo [camera] starting; roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1280 height:=704; rc=\$?; echo; echo [camera] exited with code \$rc; exec bash'"

sleep 4

run_window "tracker" "roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch \
yolo_pkg:=yolov5_ros \
yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_nwd24_1280_5.9w_without_fixed_int8.engine \
yolo_infer_w:=1280 \
yolo_infer_h:=704 \
publish_result_image:=false \
iff_enable:=true \
stream_result_h264:=false \
result_stream_host:=${GROUND_IP}"

run_window "video" "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch \
enable_gimbal_udp_bridge:=false target_host:=${GROUND_IP}"

run_window "gimbal_control" "roslaunch gimbal_control 1280_gimbal_tracking.launch"

tmux list-windows -t "${SESSION}"
