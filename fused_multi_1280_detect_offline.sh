#!/bin/bash
# 线下测试：基于 fused_multi_1280_detect.sh，用 C++ video_publisher 替代相机节点，
# 同时启动 tracker + rtp_gimbal_bridge + gimbal_control，
# 测试同时运行所有节点对 wall_fps 的影响。
#
# 用法:
#   ./fused_multi_1280_detect_test.sh 9.mp4 shm
#   ./fused_multi_1280_detect_test.sh 9.mp4 no_shm
#   ./fused_multi_1280_detect_test.sh              # 默认 9.mp4 + SHM

DATASET="/home/ubuntu/IFF/dataset/比测现场录制数据"

# 解析参数
VIDEO=""
USE_SHM="shm"
for arg in "$@"; do
    case "$arg" in
        no_shm) USE_SHM="no_shm" ;;
        shm)    USE_SHM="shm" ;;
        *)      VIDEO="$arg" ;;
    esac
done

# 默认视频
INPUT="${VIDEO:-9.mp4}"
if [[ "$INPUT" != */* ]]; then
    VIDEO_PATH="${DATASET}/${INPUT}"
else
    VIDEO_PATH="$INPUT"
fi

# 地面站IP
BRIDGE_CONFIG="${HOME}/antiswarm/config/bridge.yaml"
if [ -f "$BRIDGE_CONFIG" ]; then
    GROUND_IP=$(grep 'ground:' "$BRIDGE_CONFIG" | awk '{print $2}')
else
    GROUND_IP="192.168.1.213"
fi

# C++ publisher 的 SHM 值用的是 true/false
SHM_VAL="true"
TRACKER_SHM_ARG=""
if [ "$USE_SHM" = "shm" ]; then
    TRACKER_SHM_ARG="use_shm:=true"
    echo "=== SHM 共享内存模式 ==="
else
    SHM_VAL="false"
    echo "=== ROS Image 模式 ==="
fi
echo "视频: $VIDEO_PATH"
echo "地面站IP: $GROUND_IP"
echo ""

# 1. roscore + C++ video_publisher 替代相机节点
gnome-terminal --tab --title="publisher" -- bash -c "roscore & sleep 2 && rosrun dual_camera_driver video_publisher '$VIDEO_PATH' \
_topic:=/camera1/camera_node/image_raw \
_fps:=60 \
_start_delay:=12 \
_use_shm:=$SHM_VAL \
_shm_name:=tracker_img_shm; exec bash"
sleep 4

# 2. tracker：未锁定时全图 1280 检测；单目标锁定后切换 640×640 crop 检测
gnome-terminal --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_nwd24_1280_5.99w.engine \
yolo_infer_w:=1280 yolo_infer_h:=704 crop_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_nwd24_640_5.9w_int8.engine \
publish_result_image:=true single_tracker_crop_detection_enable:=false iff_enable:=true \
stream_result_h264:=true result_stream_host:=${GROUND_IP} ${TRACKER_SHM_ARG}; exec bash"

# 3. video to ground (rtp_gimbal_bridge)
gnome-terminal --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=${GROUND_IP}; exec bash"

# 4. gimbal_control
#gnome-terminal --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 1280_gimbal_tracking.launch; exec bash"
