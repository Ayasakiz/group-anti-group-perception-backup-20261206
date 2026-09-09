#!/bin/bash

BRIDGE_CONFIG="${HOME}/antiswarm/config/bridge.yaml"
if [ -f "$BRIDGE_CONFIG" ]; then
    GROUND_IP=$(grep 'ground:' "$BRIDGE_CONFIG" | awk '{print $2}')
else
    GROUND_IP="192.168.1.211"
fi
echo "使用地面站IP: $GROUND_IP"

gnome-terminal --tab --title="gimbal" -- bash -c "roslaunch src/PLD80A-mipi/launch/infrared_camera.launch; exec bash"
sleep 4

gnome-terminal  --tab --title="tracker" -- bash -c "roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_p2_nwd24_ir_640_3.55w.engine \
yolo_infer_w:=640 yolo_infer_h:=512 publish_result_image:=false target_error_width:=640 target_error_height:=512 \
stream_result_h264:=true result_stream_host:=${GROUND_IP}; exec bash"
#yolov5s_nwd_best_ir_640_3.3w.engine
#yolov5s_best_nwd24_ir_3.3w_640_int8.engine
#yolov5s_best_nwd24_ir_640_3.5w.engine
#yolov5s_best_p2_nwd24_ir_640_3.5w.engine
#yolov5s_best_p2_nwd24_ir_640_3.55w.engine

gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=${GROUND_IP} initial_camera_mode:=short; exec bash"

gnome-terminal  --tab --title="gimbal_control" -- bash -c "roslaunch gimbal_control 640_ir_gimbal_tracking.launch send_ir_shutter_hold_closed_on_start:=true enable_ir_manual_shutter_topic:=true; exec bash"

#rostopic pub -1 /control/ir_manual_shutter std_msgs/Bool "data: true"
