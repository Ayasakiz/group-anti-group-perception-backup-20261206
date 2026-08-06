#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1280 height:=704; exec bash" 
sleep 4

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_nwd24_1280_5.9w_without_fixed_int8.engine \
yolo_infer_w:=1280 yolo_infer_h:=704 publish_result_image:=false \
stream_result_h264:=true result_stream_host:=192.168.1.211 classifier_enable:=false; exec bash"


#yolo_pkg:=yolov10_ros yolo_weights:=/home/ubuntu/catkin_ws/src/assoc_tracker_dual/infra/UAV_models/M0_woattn_Antiuav_INT8_bs1_ecali.engine yolo_infer_w:=1280 yolo_infer_h:=704 area_thresh_to_long:=10 area_thresh_to_short:=50 publish_result_image:=true \
#yolov5s_nwd_best_1280_6w.engine
#yolov5s_nwd_best_1280_5.8w.engine
#yolov5s_best_1280_nwd_6.2w_int8.engine
#yolov5s_nwd24_best_1280_6.2w_int8.engine
#yolov5s_nwd24_best_recall_1280_6.2w_int8.engine
#yolov5s_best_nwd24_1280_5.9w_without_fixed_int8.engine

gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=192.168.1.211; exec bash"

gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 1280_gimbal_tracking.launch; exec bash"
