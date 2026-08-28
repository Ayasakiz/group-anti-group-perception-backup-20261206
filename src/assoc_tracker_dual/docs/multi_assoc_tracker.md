# assoc_tracker_dual 多目标关联跟踪

多目标实现现已与单目标实现统一放在 `assoc_tracker_dual`。`mul_track` 仅保留兼容包和符号链接，原来的 `roslaunch mul_track ...` 仍可运行，但新部署应使用 `roslaunch assoc_tracker_dual ...`。单/多目标共享参数装载、候选连续性、直方图、IoU 和控制量有效性逻辑。

当前默认流程：

```text
camera image -> yolov5_ros/detect.py -> multi_assoc_tracker_node.py -> camera_manager.py -> /gimbal/target_error
```

多目标部分会在相机侧维护所有目标 ID；云台控制、`tracking_rect`、`target_error_internal` 等旧单目标兼容输出只使用当前选中的一个目标。

## 文件说明

- `MULTI_TRACK_TUTORIAL.md`：现场操作教程，包含多目标实时启动、H264 地面站接收、查看目标 ID、切换 ID、AutoPick 开关和常见排查命令。
- `scripts/multi_assoc_tracker_core.py`：不依赖 ROS 的多目标跟踪核心，负责目标 ID 维护、匈牙利匹配、候选目标晋升、丢失保持等逻辑。
- `scripts/multi_assoc_tracker_node.py`：ROS 节点封装，订阅图像和检测框，发布旧流程兼容话题、完整多目标话题、调试图和 H264/RTP 推流。
- `scripts/render_multi_assoc_tracker_video.py`：离线视频测试脚本，可用同一套多目标逻辑处理 mp4 并保存带框结果视频。
- `launch/multi_assoc_tracker.launch`：按旧单目标 assoc 流程组织的 launch，默认启动 YOLO 检测、多目标 tracker 和 `camera_manager.py`。

## 跟踪逻辑

- 每个目标都有稳定的数字 ID。
- 单目标 assoc 里的 HSV 直方图、IoU、中心距离、面积比例、速度预测、状态机等思路会被复用。
- 多目标匹配使用 Hungarian assignment；如果当前环境没有 SciPy，会走一个小矩阵精确 fallback。
- 未匹配检测框不会立刻变成正式目标，会先进入 candidate pool，满足滑窗命中条件后才分配新 ID。
- 相机侧持续维护所有目标，但对下游云台控制只输出一个选中的目标。
- 外部可以通过 `selected_target_id` 指定目标 ID；tracker 默认只接管该 ID，不直接改变云台模式。地面站手动选择 ID 时由 UDP bridge 明确切到 `target`；AutoPick 模式下则由 `camera_manager.py` 根据目标状态在 `heading`/`target` 间切换。没有外部指定时，是否自动选择最高置信度目标由 `auto_select_target` 开关决定。
- 收到外部 `selected_target_id>0` 后，默认会把该 ID 作为种子切到 `assoc_tracker_dual` 的单目标 `AssocTracker`；`auto_select_single_tracker=true` 时，自动选中的最高置信度目标也会走同一条单目标接管路径。第一次选中后会锁定在单目标模式，后续丢失/重捕获都按单目标 `AssocTracker` 逻辑处理，不再回到多目标自动选择，直到收到 `reset_multi_select`。

## 与旧 assoc 单目标流程的关系

默认 `use_manager:=true` 时，多目标 launch 和旧 `assoc_single_tracker.launch` 一样让 `camera_manager.py` 参与控制链路：

```text
/tracker_short 或 /tracker_long
  detector              YOLO 检测节点
  node                  多目标跟踪节点

/camera_manager         旧 camera_manager.py
```

此时 tracker 发布 route-local 的：

```text
/tracker_long/target_error_internal
/tracker_short/target_error_internal
```

`camera_manager.py` 再根据当前 route 转发到：

```text
/gimbal/target_error
```

如果设置 `use_manager:=false`，则不启动 `camera_manager.py`，tracker 会直接发布到 `/gimbal/target_error`。这个模式只适合不需要 manager 状态机时使用。

## 启动方式

长焦相机：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=long \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

短焦相机：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=short \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

如果省略 `single_camera`，默认是短焦 `short`。

默认启动状态：

- `auto_select_target=true`，允许无外部 ID 时自动选择最高置信度目标。
- `initial_gimbal_control_mode=heading`，启动后先保持航向/搜索模式。
- `initial_gimbal_auto_switch=true`，由 `camera_manager.py` 根据 `target_state` 自动在 `heading` 和 `target` 间切换；找到并确认目标后才进入 `target`。

不启动 manager，直接输出到云台：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=long \
  use_manager:=false \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

## 目标选择

选择话题沿用旧接口：

```text
/tracker_short/selected_target_id
/tracker_long/selected_target_id
```

消息类型：

```text
std_msgs/Int32
```

选择长焦中的 3 号目标：

```bash
rostopic pub -1 /tracker_long/selected_target_id std_msgs/Int32 "data: 3"
```

目标 ID 有效并被 tracker 接受后，默认不改变云台模式。若是不经过 UDP bridge、
并且确实需要由 ROS ID 命令直接切到 `target`，可设置
`switch_gimbal_to_target_on_external_selection:=true`。

重置回多目标选择状态：

```bash
rostopic pub -1 /tracker_long/reset_multi_select std_msgs/Bool "data: true"
```

自动选择开关话题：

```text
/tracker_short/auto_select_target
/tracker_long/auto_select_target
```

消息类型：

```text
std_msgs/Bool
```

开启自动选择：无外部 ID 时，自动选择当前最高置信度的 `TRACKING` 目标。

```bash
rostopic pub -1 /tracker_long/auto_select_target std_msgs/Bool "data: true"
```

关闭自动选择：无外部 ID 时不选任何目标，等待地面站或其他节点下发 `selected_target_id`。

```bash
rostopic pub -1 /tracker_long/auto_select_target std_msgs/Bool "data: false"
```

选择策略：

- 收到 `>0` 的 ID 后，进入严格外部选择模式。
- 严格外部选择模式下，如果该 ID 当前不存在，兼容单目标输出会报告无活动目标，不会自动切到其他目标。
- 收到 `reset_multi_select=true` 后清空单目标锁定并回到多目标选择；如果 `auto_select_target=true`，下一帧会重新从多目标列表选一次。
- `auto_select_target=true` 时，第一次会选择当前最高置信度的 `TRACKING` 目标；默认 `auto_select_single_tracker=true`，自动选中后会把该 ID 种到内部单目标 `AssocTracker`，并锁定单目标模式。
- `auto_select_target=false` 时，tracker 仍维护所有目标 ID，但不会把最高置信度目标自动送给云台；只有收到 `selected_target_id>0` 后才切到该单目标跟踪。
- 默认 `selected_target_single_tracker=true`、`lock_single_after_selection=true`：外部指定 ID 或 AutoPick 自动选中 ID 后，该 ID 只用于给内部单目标 `AssocTracker` 种初始框；后续跟踪、丢失重捕获、云台误差、结果图和对外目标列表都退回单目标发布面，效果和 `assoc_tracker_dual` 的单目标跟踪一致。
- 自动选中一个目标后，会保持这个 ID；目标短暂进入 `LOST` 时也会继续保持，保持帧数由 `auto_select_hold_lost_frames` 控制。

当前选中目标 ID 状态：

```text
/tracker_short/selected_target_id_state
/tracker_long/selected_target_id_state
```

`0` 表示当前没有可输出的选中目标。

自动选择开关状态：

```text
/tracker_short/auto_select_target_state
/tracker_long/auto_select_target_state
```

地面站 `rtp_gimbal_bridge/scripts/ground_station_dual_viewer.py` 里已经加了 `AutoPick ON/OFF` 按钮：

- `AutoPick ON`：通过 UDP bridge 打开 `auto_select_target`，清空旧外部 ID，并启用 `gimbal_auto_switch`。系统允许在没有外部指定 ID 时自动选择最高置信度目标，并默认把该目标切入内部单目标 `AssocTracker`；云台是否切到 `target` 仍由 `camera_manager.py` 根据 `target_state` 在 `heading`/`target` 间切换。
- `AutoPick OFF`：通过 UDP bridge 关闭 `auto_select_target`，清空旧外部 ID，关闭 `gimbal_auto_switch`，并把云台控制模式切到 `heading`；系统只维护多目标列表，不向云台输出自动选中的目标。
- 在 `AutoPick OFF` 状态下，只要 bridge 收到目标选择命令，例如 `selected_target_id=3`，就会发布到对应 tracker，关闭自动切换，并把云台控制模式切到 `target`，进入该 ID 的单目标跟踪。
- `Reset Multi`：通过 UDP bridge 向 tracker 发布 `reset_multi_select`，清空单目标锁定并回到多目标选择状态；如果 AutoPick 仍为 ON，下一帧会重新从多目标列表自动选择。

现有 UI 的其它模式按钮保持原语义：

- `Short / Long / Auto` 通过 `/control/camera_mode` 控制 `camera_manager.py` 的路由选择；`mul_track` 默认 launch 已接到这个话题。
- `Target / Keyboard / Heading / Auto` 是云台控制模式，只影响 `camera_manager.py` 和云台控制，不会强行改变 tracker 是多目标搜索还是单目标接管。
- 明确收到 `selected_target_id>0` 或 AutoPick 自动选出目标时，`mul_track` 会用该 ID 退回单目标 `AssocTracker` 输出；仅点击 `Target` 不会触发这个切换。

UDP bridge 也支持直接发命令，便于地面站或其他程序接入：

```json
{"cmd":"auto_select_target","enable":false}
{"cmd":"auto_select_target","enable":true}
{"cmd":"selected_target_id","id":3,"route":"long"}
{"cmd":"reset_multi_select","route":"both"}
```

其中 `route` 可取 `short`、`long`、`active`、`both`。`active` 会根据 `/control/active_camera_type` 选择当前路由；如果当前路由未知，会同时发给短焦和长焦。

如果你绕过 UDP bridge，直接用 `rostopic pub /tracker_long/auto_select_target` 关闭自动选择，它只会影响 tracker 是否自动选目标，不会自动切云台 heading；这种情况下需要另发：

```bash
rostopic pub -1 /control/gimbal_control_mode std_msgs/String "data: 'heading'"
```

## 主要 ROS 话题

以下话题位于对应 route namespace 下，例如长焦为 `/tracker_long/...`，短焦为 `/tracker_short/...`。

订阅：

```text
image input                  sensor_msgs/Image
detections                   detection_msgs/BoundingBoxes
enable                       std_msgs/Bool
selected_target_id           std_msgs/Int32
auto_select_target           std_msgs/Bool
reset_multi_select           std_msgs/Bool
detection_enabled_state      std_msgs/Bool
```

发布：

```text
tracking_rect                std_msgs/Float32MultiArray
target_error_internal        geometry_msgs/Quaternion
targets                      std_msgs/Float32MultiArray
target_count                 std_msgs/Float32MultiArray
tracks                       std_msgs/Float32MultiArray
track_count                  std_msgs/Float32MultiArray
selected_target_id_state     std_msgs/Int32
auto_select_target_state     std_msgs/Bool
result_image                 sensor_msgs/Image，按参数可选
result_fps                   std_msgs/Float32
```

## tracking_rect 格式

`tracking_rect` 保持旧订阅者兼容，前 6 项仍然是旧格式：

```text
[x, y, w, h, conf, state, image_width, image_height, target_id, measurement_valid]
```

字段含义：

```text
x, y, w, h       当前选中目标框，xywh
conf             当前选中目标置信度
state            跟踪状态，0=INITIALIZING，1=TRACKING，2=LOST
measurement_valid 当前框是否可用于云台控制，1=有效，0=滑行或候选确认中
image_width      当前 tracker 处理图像宽度
image_height     当前 tracker 处理图像高度
target_id        当前输出的目标 ID
```

旧节点如果只读前 6 项或者前 8 项，不受新增 `target_id` 影响。

## targets 与 tracks

为了兼容旧 assoc 流程，`mul_track` 同时发布旧格式 `targets` 和新的完整 `tracks`。

`targets` 每个目标 9 项：

```text
[id, x, y, w, h, confidence, state, error_x, error_y]
```

`target_count`：

```text
[total, tracking, initializing, lost]
```

`tracks` 每个目标 13 项，包含更多调试字段：

```text
[id, x, y, w, h, confidence, state, age, hits, missed, selected, error_x, error_y]
```

字段含义：

```text
id          目标 ID
x,y,w,h     当前框
confidence  当前目标置信度
state       0=INITIALIZING，1=TRACKING，2=LOST
age         track 存活帧数
hits        成功匹配次数
missed      连续未匹配或 lost 帧数
selected    是否为当前选中目标，1 表示选中
error_x     目标中心相对画面中心的横向脱靶量，映射到 target_error_width
error_y     目标中心相对画面中心的纵向脱靶量，映射到 target_error_height
```

`tracks`、`track_count`、`targets` 和 `target_count` 共用发布门控：当前
跟踪链中至少有一个目标满足 `age >= multi_target_publish_min_age_frames`，
并且该目标在当前帧成功匹配、没有 miss，才发布整组多目标信息。默认门限为
5 帧；设为 `0` 可关闭门控并恢复逐帧发布。

## target_error_internal 格式

`target_error_internal` 类型为 `geometry_msgs/Quaternion`，沿用旧约定：

```text
x   目标中心相对画面中心的横向误差
y   目标中心相对画面中心的纵向误差
z   tracker 状态，0=TRACKING，1=LOST/无候选框，2=INITIALIZING/有候选框
w   camera_type，0=short，1=long
```

状态值与旧单目标 fused assoc 保持一致：`z=0` 表示 `TRACKING`，
`z=1` 表示 `LOST` 或当前无候选框，`z=2` 表示 `INITIALIZING` 且已有候选框。
云台控制处于 `target` 模式时会在 `z=2` 继续按候选框脱靶量跟随，
在 `z=1` 时停止跟随。

当 `use_manager:=true` 时，tracker 发的是 route-local `target_error_internal`，由
`camera_manager.py` 再转发到 `/gimbal/target_error`。`mul_track` 默认开启
`forward_nontracking_target_error`，因此初始化和丢失状态消息也会连续到达云台控制端。

## H264/RTP 结果推流

`mul_track` 已内置旧 fused assoc 的 H264/RTP 推流逻辑，不需要额外启动 `result_udp_streamer` 节点。默认 launch 已开启：

```text
stream_result_h264=true
result_stream_host=192.168.2.2
result_stream_port=5600  # short
result_stream_port=5601  # long
result_stream_fps=15.0
result_stream_bitrate_kbps=4000
result_stream_keyframe_interval=30
result_stream_use_hw_encoder=true
result_stream_auto_fallback_software=true
```

关闭 H264 推流：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch stream_result_h264:=false
```

同时发布 ROS 调试图：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch publish_result_image:=true
```

推流图像尺寸使用：

```text
result_image_width
result_image_height
```

默认是 `640x640`。如果硬件编码 `nvv4l2h264enc` 打不开，会按参数尝试 fallback 到 `x264enc`。

地面站或另一台机器可按 RTP/H264 方式接收。示例：

```bash
gst-launch-1.0 -v tcpserversrc host=0.0.0.0 port=5601 \
  ! application/x-rtp-stream ! rtpstreamdepay \
  ! "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000" \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false
```

## 常用 launch 参数

相机和流程：

```text
single_camera                 short 或 long
use_manager                   是否启动 camera_manager.py，默认 true
start_detector                是否启动 YOLO detector，默认 true
start_tracker                 是否启动 multi tracker，默认 true
initial_tracking_enable       tracker 初始使能
initial_detection_enable      detector 初始使能
camera_mode_topic             UI Short/Long/Auto 模式话题，默认 /control/camera_mode
```

YOLO：

```text
yolo_pkg                      默认 yolov5_ros
yolo_weights                  模型路径
yolo_data                     data.yaml 路径
yolo_conf                     置信度阈值
yolo_iou                      NMS IoU 阈值
yolo_max_det                  最大检测数
yolo_infer_w                  推理宽度
yolo_infer_h                  推理高度
```

目标选择：

```text
enable_selected_target_topic  是否订阅 selected_target_id
switch_gimbal_to_target_on_external_selection 外部 ID 被接受后是否请求云台 target 模式
auto_select_target            无外部 ID 时是否自动选择
auto_select_target_topic      运行时自动选择开关输入话题
auto_select_target_state_topic 自动选择开关状态输出话题
enable_auto_select_target_topic 是否订阅运行时自动选择开关
reset_multi_select_topic      重置回多目标选择状态的话题
enable_reset_multi_select_topic 是否订阅多目标选择重置话题
auto_select_hold_lost_frames  自动选中目标进入 LOST 后保持多少帧
initial_selected_target_id    启动时指定初始目标 ID，0 表示不指定
selected_target_single_tracker 外部指定 ID 后是否切到单目标 AssocTracker
auto_select_single_tracker    AutoPick 自动选中 ID 后是否切到单目标 AssocTracker
lock_single_after_selection   首次选中后是否锁定为单目标模式
selected_target_single_tracker_detection_mode selected/all/all_after_lock，默认 all
```

多目标维护：

```text
max_tracks                    最大正式目标数
multi_target_publish_min_age_frames 多目标信息发布所需的最小目标存活帧数，默认 5，0 表示关闭
max_candidates                最大候选目标数
new_track_iou_thresh          抑制重复建新 ID 的 IoU 阈值
candidate_max_idle            候选目标未命中后保留帧数
candidate_assoc_inflate       候选目标关联门限放大系数
```

关联代价：

```text
gate_dist_ratio
gate_dist_abs_min
gate_area_ratio_min
gate_area_ratio_max
gate_iou_min
gate_hist_dist
w_dist
w_area
w_hist
w_iou
```

状态和丢失：

```text
init_confirm_frames
init_window_size
init_required_hits
max_missed_tracking
max_lost_frames
lost_gate_inflate
lost_gate_iou_min
miss_retry_inflate
publish_lost_box
lost_box_keep_frames
```

结果图和推流：

```text
publish_result_image
result_image_topic
result_image_width
result_image_height
result_label_mode             compact/full/none
stream_result_h264
result_stream_host
result_stream_port
result_stream_fps
result_stream_bitrate_kbps
```

## 离线视频测试

使用保存的视频跑完整检测和多目标跟踪：

```bash
python3 /home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/render_multi_assoc_tracker_video.py \
  --video /home/ubuntu/catkin_ws/src/assoc_tracker_dual/video_long_20260616_123307.mp4 \
  --output /home/ubuntu/catkin_ws/src/mul_track/video_long_20260616_123307_mul_track.mp4 \
  --yolo-pkg yolov5_ros \
  --weights /home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine \
  --infer-width 1280 \
  --infer-height 704
```

模拟外部指定目标 ID：

```bash
python3 /home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/render_multi_assoc_tracker_video.py \
  --video /home/ubuntu/catkin_ws/src/assoc_tracker_dual/video_long_20260616_123307.mp4 \
  --selected-target-id 3
```

标签显示模式：

```text
--label-mode compact   只显示小号 #id，默认
--label-mode full      显示 ID、状态、置信度
--label-mode none      只画框
```

快速烟测，不跑 YOLO：

```bash
python3 /home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts/render_multi_assoc_tracker_video.py \
  --video /home/ubuntu/catkin_ws/src/assoc_tracker_dual/video_long_20260616_123307.mp4 \
  --detector none \
  --max-frames 2 \
  --output /tmp/mul_track_smoke.mp4
```

## 调试建议

查看当前维护的所有目标：

```bash
rostopic echo /tracker_long/tracks
```

查看旧格式目标列表：

```bash
rostopic echo /tracker_long/targets
```

查看当前选中目标：

```bash
rostopic echo /tracker_long/selected_target_id_state
```

查看单目标兼容输出：

```bash
rostopic echo /tracker_long/tracking_rect
rostopic echo /tracker_long/target_error_internal
```

查看 manager 最终输出：

```bash
rostopic echo /gimbal/target_error
```

如果有检测框但没有跟踪输出，优先检查：

```text
/tracker_long/detection_enabled_state
/tracker_long/enable
/tracker_long/detections
/tracker_long/tracks
```

如果 H264 无画面，优先检查：

```text
stream_result_h264 是否为 true
result_stream_host 是否是地面站 IP
result_stream_port 是否和接收端一致
GStreamer 是否支持 nvv4l2h264enc 或 x264enc
```
