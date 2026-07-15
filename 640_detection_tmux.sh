#!/bin/bash
set -e

SESSION="detect640"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v tmux >/dev/null 2>&1; then
    echo "tmux is not installed. Install it first: sudo apt install tmux"
    exit 1
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "tmux session '$SESSION' already exists. Attaching..."
    exec tmux attach -t "$SESSION"
fi

run_pane() {
    local name="$1"
    local command="$2"

    tmux split-window -v -t "$SESSION:detect" -c "$SCRIPT_DIR" \
        "bash -lc 'printf \"\\033]2;%s\\033\\\\\" \"$name\"; echo \"[$name] $command\"; $command; exec bash'"
    tmux select-layout -t "$SESSION:detect" even-vertical
}

tmux new-session -d -s "$SESSION" -n "detect" -c "$SCRIPT_DIR" \
    "bash -lc 'printf \"\\033]2;%s\\033\\\\\" \"gimbal\"; echo \"[gimbal] roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=640 height:=640\"; roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=640 height:=640; exec bash'"

sleep 2

run_pane "tracker" "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov5_ros yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5n_best_6w_640_int8.engine \
yolo_infer_w:=640 yolo_infer_h:=640 area_thresh_to_long:=20 area_thresh_to_short:=50"

run_pane "dimianzhan" "python3 dimianzhan_gimbal_control.py"
run_pane "video" "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch"
run_pane "gimbal_control" "roslaunch gimbal_control 640_gimbal_tracking.launch"

tmux select-layout -t "$SESSION:detect" even-vertical
tmux select-pane -t "$SESSION:detect.0"
exec tmux attach -t "$SESSION"
