#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera_compressed.launch width:=640 height:=640 jpeg_quality:=80 use_nvjpeg:=true; exec bash" 
sleep 2

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.5w_int8_640.engine \
yolo_infer_w:=640 yolo_infer_h:=640 area_thresh_to_long:=10 area_thresh_to_short:=50 \
compressed_decode_backend:=auto \
stream_result_h264:=true publish_result_image:=false result_stream_host:=192.168.2.2 \
yolo_log_detection_every_n:=60 yolo_log_detection_max_boxes:=5 \
; exec bash"

gnome-terminal  --tab --title="dimianzhan" -- bash -c "python3 dimianzhan_gimbal_control.py; exec bash"
gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch enable_short_stream:=false enable_long_stream:=false; exec bash"
gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 640_gimbal_tracking.launch; exec bash"
#gnome-terminal  --tab --title="target_error_record" -- bash -c "rosbag record /gimbal/target_error /flight/dframe_angles; exec bash"
