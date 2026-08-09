#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/infrared_camera.launch; exec bash" 
sleep 4

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_nwd24_ir_3.3w_640_int8.engine \
yolo_infer_w:=640 yolo_infer_h:=640 publish_result_image:=false target_error_width:=640 target_error_height:=512 \
stream_result_h264:=true result_stream_host:=192.168.1.212; exec bash"


#yolov5s_nwd_best_ir_640_3.3w.engine
#yolov5s_best_nwd24_ir_3.3w_640_int8.engine

gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=192.168.1.212; exec bash"

gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 640_ir_gimbal_tracking.launch; exec bash"
