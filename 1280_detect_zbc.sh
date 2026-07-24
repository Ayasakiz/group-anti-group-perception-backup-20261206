#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1280 height:=704; exec bash" 
sleep 4

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov10_ros yolo_weights:=/home/ubuntu/catkin_ws/src/assoc_tracker_dual/infra/UAV_models/M4_woattn_wnorm_Antiuav_INT8_bs1_crcali.engine \
yolo_infer_w:=1280 yolo_infer_h:=704 area_thresh_to_long:=10 area_thresh_to_short:=50 publish_result_image:=false \
stream_result_h264:=true result_stream_host:=192.168.50.83; exec bash"

#yolov5s_best_5.8w_704_1280.engine
#yolov5s_best_1280_6.2w_int8.engine
#

gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=192.168.50.83; exec bash"

gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 1280_gimbal_tracking.launch; exec bash"
