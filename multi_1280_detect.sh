#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1280 height:=704; exec bash" 
sleep 4

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch mul_track multi_assoc_tracker.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/xiaobaji_yolov5s_best_2k_1280_int8.engine \
yolo_infer_w:=1280 yolo_infer_h:=704 publish_result_image:=true \
stream_result_h264:=true result_stream_host:=192.168.1.83 target_selection_enabled:=true; exec bash"

#yolov5s_best_5.8w_704_1280.engine
#yolov5s_best_1280_6.2w_int8.engine
#xiaobaji_yolov5s_best_2k_1280_int8.engine

gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=192.168.1.82; exec bash"

gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 1280_gimbal_tracking.launch; exec bash"
