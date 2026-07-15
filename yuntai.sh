#!/bin/bash

gnome-terminal  --tab --title="dimianzhan" -- bash -c "python3 dimianzhan_gimbal_control.py; exec bash"
#gnome-terminal  --tab --title="gimbal_control" -- bash -c "python3 gimbal_control.py; exec bash"
gnome-terminal  --tab --title="video to ground" -- bash -c "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch; exec bash"

