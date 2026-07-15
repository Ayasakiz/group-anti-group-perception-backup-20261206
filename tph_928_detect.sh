#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=928 height:=512; exec bash" 
#source_backend:=nvv4l2
sleep 4

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov5_tph_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_tph_ros/src/yolov5/yolov5n-hecheng2w-300-512928-ft-supermixed-hard_top40-noaccu.best_int8.engine \
yolo_infer_w:=928 yolo_infer_h:=512 area_thresh_to_long:=10 area_thresh_to_short:=50 publish_result_image:=true \
stream_result_h264:=false result_stream_host:=192.168.2.2; exec bash"

#yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
gnome-terminal  --tab --title="dimianzhan" -- bash -c "python3 dimianzhan_gimbal_control.py; exec bash"
gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch; exec bash"
gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 1280_gimbal_tracking.launch; exec bash"
#gnome-terminal  --tab --title="target_error_record" -- bash -c "rosbag record /gimbal/target_error /flight/dframe_angles; exec bash"
