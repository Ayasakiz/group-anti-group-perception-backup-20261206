#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=640 height:=640; exec bash" 
sleep 2
gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov5_tph_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_tph_ros/src/yolov5/best_640.engine \
yolo_infer_w:=640 yolo_infer_h:=640 area_thresh_to_long:=30 area_thresh_to_short:=100 \
; exec bash"

gnome-terminal  --tab --title="dimianzhan" -- bash -c "python3 dimianzhan_gimbal_control.py; exec bash"
#gnome-terminal  --tab --title="gimbal_control" -- bash -c "python3 gimbal_control.py; exec bash"
gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch; exec bash"
#gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control gimbal_tracking.launch; exec bash"
#gnome-terminal  --tab --title="target_error_record" -- bash -c "rosbag record /gimbal/target_error /flight/dframe_angles; exec bash"
