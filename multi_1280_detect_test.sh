#!/bin/bash
# 线下测试：用本地 video_publisher 替代相机节点，
# 同时启动 tracker + gimbal_control + rtp_gimbal_bridge，
# 测试同时运行所有节点对 wall_fps 的影响。
#
# 用法:
#   ./multi_1280_detect_test.sh 9.mp4 shm       # SHM 模式
#   ./multi_1280_detect_test.sh 9.mp4 no_shm     # ROS Image 模式
#   ./multi_1280_detect_test.sh                  # 默认 9.mp4 + SHM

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

SHM_ARG=""
if [ "$USE_SHM" = "shm" ]; then
    SHM_ARG="use_shm:=true"
    echo "=== 使用 SHM 共享内存模式 ==="
else
    echo "=== 使用 ROS Image 模式 ==="
fi
echo "视频: $VIDEO_PATH"
echo ""

source /opt/ros/noetic/setup.bash
source /home/ubuntu/catkin_ws/devel/setup.bash

# 1. video_publisher 替代相机节点（gimbal terminal tab）
gnome-terminal --tab --title="publisher" -- bash -c "source /opt/ros/noetic/setup.bash && source /home/ubuntu/catkin_ws/devel/setup.bash && rosrun assoc_tracker_dual video_publisher.py '$VIDEO_PATH' --topic /camera1/camera_node/image_raw --fps 60 --max-frames 0 --start-delay 5 --ack-topic /tracker_long/tracking_rect ${SHM_ARG:+--use-shm --shm-name tracker_img_shm}; exec bash"

# 2. tracker（与 multi_1280_detect.sh 完全一致）
gnome-terminal --tab --title="tracker" -- bash -c "source /opt/ros/noetic/setup.bash && source /home/ubuntu/catkin_ws/devel/setup.bash && roslaunch mul_track multi_assoc_tracker.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_nwd24_1280_5.9w_without_fixed_int8.engine \
yolo_infer_w:=1280 yolo_infer_h:=704 publish_result_image:=false classifier_enable:=false \
stream_result_h264:=true result_stream_host:=192.168.1.211 target_selection_enabled:=false; exec bash"

# 3. video to ground (rtp_gimbal_bridge)
gnome-terminal --tab --title="video to ground" -- bash -c "source /opt/ros/noetic/setup.bash && source /home/ubuntu/catkin_ws/devel/setup.bash && roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=192.168.1.211; exec bash"

# 4. gimbal_control
gnome-terminal --tab --title="gimbal_control" -- bash -c "source /opt/ros/noetic/setup.bash && source /home/ubuntu/catkin_ws/devel/setup.bash && roslaunch gimbal_control 1280_gimbal_tracking.launch; exec bash"
