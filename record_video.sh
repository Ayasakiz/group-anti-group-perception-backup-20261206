#!/bin/bash
gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1920 height:=1080; exec bash" 
sleep 2
gnome-terminal  --tab --title="video record" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch \
enable_raw_relay_recorder:=true; exec bash"
#gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_dual_tracker_integrated.launch \
#yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine \
#yolo_infer_w:=1280 yolo_infer_h:=704; exec bash"
# legacy:
#gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch kcf_csrt_track_dual dual_tracker_640.launch \
#  use_manager:=true \
#  initial_camera:=short \
#  area_thresh_to_long:=0; exec bash"
gnome-terminal  --tab --title="dimianzhan" -- bash -c "python3 dimianzhan_gimbal_control.py; exec bash"
#gnome-terminal  --tab --title="gimbal_control" -- bash -c "python3 gimbal_control.py; exec bash"
#gnome-terminal  --tab --title="send video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch; exec bash"
#gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control gimbal_tracking_dsst.launch; exec bash"