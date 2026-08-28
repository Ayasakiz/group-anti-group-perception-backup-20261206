# mul_track 多目标跟踪简易操作教程

这份教程按现场使用顺序写：先启动 NX 上的多目标跟踪，再启动地面站，然后查看目标 ID、切换 ID、确认云台是否进入跟踪。

默认逻辑先记住一句话：

```text
启动后默认是 heading 模式 + 自动选择目标开启 + 云台自动切换开启。
系统先搜索；只有检测并确认到目标后，camera_manager 才会把云台从 heading 切到 target。
```

如果关闭自动选择，系统会一直保持 heading，只维护多目标列表，不会把最高置信度目标送给云台；直到地面站或其它程序发来明确的目标 ID，才切到 target 做单目标跟踪。

## 1. 启动前准备

每个终端都先 source 工作空间：

```bash
cd ~/catkin_ws
source devel/setup.bash
```

确认模型文件存在：

```bash
ls /home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

确认相机话题存在。长焦默认用 `/camera1/camera_node/image_raw`，短焦默认用 `/camera0/camera_node/image_raw`：

```bash
rostopic list | grep camera_node/image_raw
```

如果看不到相机话题，先启动相机驱动；否则 YOLO 和 tracker 没有图像输入。

## 2. 启动长焦多目标跟踪

长焦实时跟踪推荐命令：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=long \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

这条命令会启动：

```text
/tracker_long/detector          YOLO 检测
/tracker_long/node              多目标跟踪
/camera_manager                 旧流程 camera_manager，用来输出 /gimbal/target_error
```

长焦相关主要话题：

```text
/tracker_long/tracks
/tracker_long/track_count
/tracker_long/targets
/tracker_long/target_count
/tracker_long/selected_target_id
/tracker_long/selected_target_id_state
/tracker_long/auto_select_target
/tracker_long/auto_select_target_state
/tracker_long/tracking_rect
/tracker_long/target_error_internal
```

最终给云台控制用的脱靶量：

```text
/gimbal/target_error
```

## 3. 启动短焦多目标跟踪

短焦实时跟踪命令：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=short \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

短焦对应话题把 `tracker_long` 换成 `tracker_short` 即可：

```text
/tracker_short/tracks
/tracker_short/selected_target_id
/tracker_short/selected_target_id_state
/tracker_short/auto_select_target
/tracker_short/auto_select_target_state
```

如果 `single_camera` 不写，launch 默认是短焦 `short`。

## 4. H264 结果视频怎么接收

`mul_track` 的 launch 默认打开了内置 H264 结果图推流：

```text
stream_result_h264=true
```

默认端口：

```text
短焦: 5600
长焦: 5601
```

默认推流目标 IP：

```text
result_stream_host=192.168.2.2
```

这里的 `result_stream_host` 必须填“接收视频的地面站电脑 IP”，不是 NX 自己的 IP。如果地面站 IP 不是 `192.168.2.2`，启动跟踪时要改成实际 IP，例如：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=long \
  result_stream_host:=192.168.50.83 \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

地面站 viewer 默认接收：

```text
短焦 5600
长焦 5601
```

所以只要 NX 的 `result_stream_host` 指向地面站 IP，地面站 viewer 就能看到带框视频。

如果想在 RViz 或 `rqt_image_view` 里看 ROS 图像，需要额外打开 ROS 结果图发布。默认为了省带宽，`publish_result_image=false`：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=long \
  publish_result_image:=true \
  result_image_width:=1280 \
  result_image_height:=704 \
  yolo_pkg:=yolov5_ros \
  yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
```

然后查看：

```bash
rqt_image_view /tracker_long/result_image
```

或在 RViz 里添加 `Image`，topic 选：

```text
/tracker_long/result_image
```

## 5. 启动 UDP bridge

UDP bridge 负责把地面站发来的 UDP 控制命令转成 ROS 话题，例如切目标 ID、开关自动选择、切云台模式等。

在 NX 上启动：

```bash
roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch
```

这个 launch 默认会启动：

```text
/gimbal_udp_bridge
```

UDP bridge 默认监听：

```text
0.0.0.0:6000
```

含义：

```text
0.0.0.0 表示 NX 的所有网卡都接收
6000 是地面站往 NX 发控制命令的 UDP 端口
```

如果只想启动 UDP bridge，不想启动额外的 result stream 节点，默认参数已经是这样：

```text
enable_short_stream=false
enable_long_stream=false
enable_gimbal_udp_bridge=true
```

## 6. 启动地面站 viewer

在地面站电脑上直接用 `python3` 运行 viewer 即可。这个 viewer 主要做两件事：接收 H264 视频、通过 UDP 给 NX 发控制命令；它本身不是必须通过 ROS 启动的节点。

```bash
python3 ~/catkin_ws/src/rtp_gimbal_bridge/scripts/ground_station_dual_viewer.py \
  --gimbal-host <NX_IP> \
  --gimbal-port 6000 \
  --short-port 5600 \
  --long-port 5601
```

把 `<NX_IP>` 换成 NX 在当前网络里的 IP。例如 NX 是 `192.168.2.125`：

```bash
python3 ~/catkin_ws/src/rtp_gimbal_bridge/scripts/ground_station_dual_viewer.py \
  --gimbal-host 192.168.2.125 \
  --gimbal-port 6000 \
  --short-port 5600 \
  --long-port 5601
```

如果你已经在地面站机器上编译并 source 过 catkin 工作空间，也可以用 `rosrun rtp_gimbal_bridge ground_station_dual_viewer.py ...`，但现场最直接的方式就是上面的 `python3`。

注意两个方向的 IP 不一样：

```text
NX 跟踪 launch 里的 result_stream_host = 地面站 IP，用来把视频推到地面站。
地面站 viewer 里的 --gimbal-host = NX IP，用来把控制命令发回 NX。
```

如果地面站和 NX 是同一台机器，可以用：

```bash
python3 ~/catkin_ws/src/rtp_gimbal_bridge/scripts/ground_station_dual_viewer.py \
  --gimbal-host 127.0.0.1 \
  --gimbal-port 6000
```

## 7. 怎么看当前有哪些目标 ID

最直观的方法是在地面站视频画面上看框。每个框上会显示：

```text
#目标ID
```

例如看到 `#3`，说明当前有一个 ID 为 3 的目标。

也可以用 ROS 话题看完整多目标列表：

```bash
rostopic echo /tracker_long/tracks
```

短焦则是：

```bash
rostopic echo /tracker_short/tracks
```

`tracks` 是 `std_msgs/Float32MultiArray`，每个目标 13 个数：

```text
[id, x, y, w, h, confidence, state, age, hits, missed, selected, error_x, error_y]
```

字段含义：

```text
id          目标 ID
x, y        目标框左上角像素坐标
w, h        目标框宽高
confidence  置信度
state       目标状态，0=INIT，1=TRACKING，2=LOST
age         目标存在帧数
hits        命中次数
missed      连续丢失帧数
selected    1 表示当前被选中输出给云台，0 表示没有被选中
error_x     横向脱靶量，和 target_error_internal.x 使用同一映射
error_y     纵向脱靶量，和 target_error_internal.y 使用同一映射
```

看当前选中的目标 ID：

```bash
rostopic echo /tracker_long/selected_target_id_state
```

短焦：

```bash
rostopic echo /tracker_short/selected_target_id_state
```

返回值含义：

```text
0    当前没有可输出的选中目标
3    当前选中并输出 3 号目标
其它  正在输出对应 ID 的目标
```

注意：如果你发了 `selected_target_id=3`，但画面里暂时没有 3 号目标，状态可能仍然回到 `0`。这表示“外部请求是 3，但当前没有可用的 3 号目标输出给云台”。

## 8. 默认自动选择逻辑

默认参数是：

```text
auto_select_target=true
initial_gimbal_control_mode=heading
initial_gimbal_auto_switch=true
```

所以启动后的行为是：

```text
1. 云台先在 heading 模式。
2. tracker 持续维护画面里的所有目标 ID。
3. 如果没有外部指定 ID，tracker 会从 TRACKING 状态目标里选置信度最高的目标作为主目标。
4. camera_manager 看到目标状态确认后，才把云台从 heading 切到 target。
5. 如果目标丢失，camera_manager 会按原来的状态机切回 heading 或停控。
```

也就是说，打开自动选择不等于立刻强制 target。它只是允许 tracker 在无外部 ID 时自动挑一个目标；是否真正进入 target，由 `camera_manager.py` 根据目标状态决定。

现有地面站 UI 里的 `Short / Long / Auto` 只控制 `/control/camera_mode`，用于切换或锁定 camera_manager 的路由；`Target / Keyboard / Heading / Auto` 只控制云台模式。它们不会直接让 `mul_track` 从多目标切到单目标。只有收到 `selected_target_id>0` 时，tracker 才会以该 ID 为种子退回单目标 `AssocTracker` 输出，结果图和目标列表也只对外维护这一条单目标状态。

## 9. 关闭自动选择，保持 heading 等待人工选择

推荐通过 UDP bridge 控制，因为 bridge 会同时处理 tracker 开关和云台模式。

地面站或同网络电脑发：

```bash
echo '{"cmd":"auto_select_target","enable":false}' | nc -u -w1 <NX_IP> 6000
```

例如 NX IP 是 `192.168.2.125`：

```bash
echo '{"cmd":"auto_select_target","enable":false}' | nc -u -w1 192.168.2.125 6000
```

效果：

```text
1. /tracker_short/auto_select_target=false
2. /tracker_long/auto_select_target=false
3. 清空 selected_target_id
4. 关闭 /control/gimbal_auto_switch
5. 把 /control/gimbal_control_mode 切到 heading
```

此时系统仍然会检测和维护所有目标 ID，但不会自动把最高置信度目标输出给云台。

确认开关状态：

```bash
rostopic echo /tracker_long/auto_select_target_state
rostopic echo /control/gimbal_control_mode_state
rostopic echo /control/gimbal_auto_switch_state
```

期望看到：

```text
/tracker_long/auto_select_target_state: false
/control/gimbal_control_mode_state: heading
/control/gimbal_auto_switch_state: false
```

## 10. 重新打开自动选择

通过 UDP bridge：

```bash
echo '{"cmd":"auto_select_target","enable":true}' | nc -u -w1 <NX_IP> 6000
```

效果：

```text
1. /tracker_short/auto_select_target=true
2. /tracker_long/auto_select_target=true
3. 清空 selected_target_id
4. 打开 /control/gimbal_auto_switch
5. 不强制 target，由 camera_manager 根据 target_state 自动判断 heading/target
```

确认：

```bash
rostopic echo /tracker_long/auto_select_target_state
rostopic echo /control/gimbal_auto_switch_state
```

期望看到：

```text
/tracker_long/auto_select_target_state: true
/control/gimbal_auto_switch_state: true
```

## 11. 手动切换到指定 ID 跟踪

### 11.1 通过 ROS 话题切 ID

选择长焦 3 号目标：

```bash
rostopic pub -1 /tracker_long/selected_target_id std_msgs/Int32 "data: 3"
```

选择短焦 3 号目标：

```bash
rostopic pub -1 /tracker_short/selected_target_id std_msgs/Int32 "data: 3"
```

清空外部 ID：

```bash
rostopic pub -1 /tracker_long/selected_target_id std_msgs/Int32 "data: 0"
```

`data: 0` 的含义不是选择 0 号目标，而是：

```text
清空外部指定 ID
```

清空之后：

```text
如果 auto_select_target=true，tracker 回到自动选择最高置信度目标。
如果 auto_select_target=false，tracker 不输出任何主目标，继续 heading 等待下一次 ID 指令。
```

默认配置下，直接发布有效 ID 只切换 tracker 的选中 ID，不改变云台模式。
地面站手动选择 ID 时，UDP bridge 会明确请求 `target`；AutoPick 模式下则由
`camera_manager.py` 根据目标状态在 `heading`/`target` 间自动切换。若需要让原始
ROS ID 命令直接请求 `target`，可设置
`switch_gimbal_to_target_on_external_selection:=true`。

### 11.2 通过 UDP bridge 切 ID

选择长焦 3 号目标：

```bash
echo '{"cmd":"selected_target_id","id":3,"route":"long"}' | nc -u -w1 <NX_IP> 6000
```

选择短焦 3 号目标：

```bash
echo '{"cmd":"selected_target_id","id":3,"route":"short"}' | nc -u -w1 <NX_IP> 6000
```

给当前 active 相机选择 3 号目标：

```bash
echo '{"cmd":"selected_target_id","id":3,"route":"active"}' | nc -u -w1 <NX_IP> 6000
```

同时给短焦和长焦都发 3 号目标：

```bash
echo '{"cmd":"selected_target_id","id":3,"route":"both"}' | nc -u -w1 <NX_IP> 6000
```

清空当前 active 相机外部 ID：

```bash
echo '{"cmd":"selected_target_id","id":0,"route":"active"}' | nc -u -w1 <NX_IP> 6000
```

字段解释：

```text
cmd    命令类型，selected_target_id 表示选择目标 ID
id     要选择的目标 ID，必须是画面里已经出现过的 ID；0 表示清空外部选择
route  发给哪一路相机，可选 long、short、active、both
```

UDP bridge 收到 `id>0` 后会做三件事：

```text
1. 发布 /tracker_long/selected_target_id 或 /tracker_short/selected_target_id
2. 关闭 /control/gimbal_auto_switch
3. 把 /control/gimbal_control_mode 切到 target
```

直接 ROS 选择和 UDP bridge 选择都会请求 `target`。UDP bridge 还会显式关闭
`/control/gimbal_auto_switch`，并向控制端返回完整确认状态。

## 12. 运行中能不能切目标

可以。跟踪过程中随时可以发新的 ID。

例如当前正在跟 3 号目标，想切到 5 号目标：

```bash
echo '{"cmd":"selected_target_id","id":5,"route":"long"}' | nc -u -w1 <NX_IP> 6000
```

切换后逻辑：

```text
1. tracker 进入严格外部选择模式。
2. 以 5 号目标为种子切到单目标 AssocTracker，只有 5 号目标会被输出到 tracking_rect 和 target_error_internal。
3. 其它目标仍然继续在 tracks 里维护，但不会控制云台。
4. 如果 5 号目标暂时丢失，不会自动切到 3 号或其它目标。
5. 只有再次发送新 ID，或者发送 id=0 清空外部选择，才会改变选择策略。
```

## 13. 地面站 UI 怎么操作

地面站 viewer 右侧有 `AutoPick ON/OFF` 按钮。

UI 上方的 `Short / Long / Auto` 与 `Target / Keyboard / Heading / Auto` 保持原来的模式语义，不需要为这次多目标改动调整 UI。

`AutoPick ON`：

```text
允许无外部 ID 时自动选择最高置信度目标。
清空旧 selected_target_id。
打开 gimbal_auto_switch。
不立刻强制 target，仍由 camera_manager 根据 target_state 自动切换。
```

`AutoPick OFF`：

```text
关闭自动选择。
清空旧 selected_target_id。
关闭 gimbal_auto_switch。
把云台模式切到 heading。
系统等待人工或地面站下发目标 ID。
```

如果 UI 后续增加“点击目标框选择 ID”，最终应该发送的 UDP 命令就是：

```json
{"cmd":"selected_target_id","id":3,"route":"long"}
```

## 14. 如何确认已经开始给云台发脱靶量

看 tracker 内部脱靶量：

```bash
rostopic echo /tracker_long/target_error_internal
```

看最终给云台的脱靶量：

```bash
rostopic echo /gimbal/target_error
```

看频率：

```bash
rostopic hz /gimbal/target_error
```

正常进入跟踪时，你应该能看到 `/gimbal/target_error` 持续刷新。

如果 `/tracker_long/target_error_internal` 有数据，但 `/gimbal/target_error` 没数据，重点检查：

```bash
rostopic echo /control/gimbal_control_mode_state
rostopic echo /control/target_state
rostopic echo /control/tracking_enabled_state
```

常见原因：

```text
camera_manager 还在 heading。
target_state 还没有确认到 target。
tracking_enable 被关了。
route 选错了，当前 active 相机不是你发 ID 的那一路。
```

## 15. 常用检查命令

看多目标节点有没有起来：

```bash
rosnode list | grep tracker_long
```

看长焦相关话题：

```bash
rostopic list | grep tracker_long
```

看检测框是否有输出：

```bash
rostopic hz /tracker_long/detections
```

看多目标列表：

```bash
rostopic echo /tracker_long/tracks
```

看当前自动选择状态：

```bash
rostopic echo /tracker_long/auto_select_target_state
```

看当前选中 ID：

```bash
rostopic echo /tracker_long/selected_target_id_state
```

看云台模式：

```bash
rostopic echo /control/gimbal_control_mode_state
```

看云台自动切换：

```bash
rostopic echo /control/gimbal_auto_switch_state
```

看最终脱靶量：

```bash
rostopic echo /gimbal/target_error
```

## 16. 常见问题

### 16.1 rostopic list 里没有 /tracker_long

一般是 launch 没起来，或者当前终端没 source：

```bash
cd ~/catkin_ws
source devel/setup.bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch single_camera:=long
```

### 16.2 有 /tracker_long，但是没有 tracks

先检查图像和检测：

```bash
rostopic hz /camera1/camera_node/image_raw
rostopic hz /tracker_long/detections
```

如果图像没有，查相机驱动。如果检测没有，查 YOLO 节点、模型路径、GPU/TensorRT 初始化。

### 16.3 发了 ID，但是 selected_target_id_state 还是 0

说明当前没有可输出的这个 ID。检查：

```bash
rostopic echo /tracker_long/tracks
```

确认目标 ID 是否存在，并且 `state` 是否为 `1`。`state=1` 表示 TRACKING。

### 16.4 AutoPick ON 后为什么没有立刻 target

这是正常的。AutoPick ON 只是允许 tracker 自动选目标，真正切到 target 需要 `camera_manager.py` 根据目标状态确认。

可以看：

```bash
rostopic echo /control/target_state
rostopic echo /control/gimbal_auto_switch_state
rostopic echo /control/gimbal_control_mode_state
```

### 16.5 AutoPick OFF 后为什么还看到很多框

这是正常的。关闭 AutoPick 只是不把最高置信度目标自动输出给云台；多目标检测和 ID 维护仍然继续运行，所以画面上仍会有多个框。

### 16.6 UDP 命令发了没反应

先确认 UDP bridge 在 NX 上运行：

```bash
rosnode list | grep gimbal_udp_bridge
```

确认端口：

```bash
rosparam get /gimbal_udp_bridge/bind_port
```

默认应该是：

```text
6000
```

确认你发命令的 IP 是 NX IP，不是地面站 IP。例如：

```bash
echo '{"cmd":"status"}' | nc -u -w1 192.168.2.125 6000
```

如果同一台机器测试，可以用：

```bash
echo '{"cmd":"status"}' | nc -u -w1 127.0.0.1 6000
```

### 16.7 地面站看不到视频

检查三个点：

```text
1. NX launch 里的 result_stream_host 是否等于地面站 IP。
2. 地面站 viewer 的 --short-port/--long-port 是否是 5600/5601。
3. 地面站防火墙或网络是否允许 TCP 5600/5601。
```

可以在启动 tracker 时显式写：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker.launch \
  single_camera:=long \
  result_stream_host:=<地面站IP> \
  stream_result_h264:=true
```

## 17. 推荐操作流程

### 自动模式

适合不人工点选目标，直接让系统找最高置信度目标：

```text
1. NX 启动 mul_track。
2. NX 启动 rtp_gimbal_bridge。
3. 地面站启动 viewer。
4. 保持 AutoPick ON。
5. 系统检测到目标后，自动选择最高置信度目标。
6. camera_manager 确认目标后，自动从 heading 切到 target。
```

### 人工选 ID 模式

适合地面站先观察多个目标，再决定跟哪个：

```text
1. NX 启动 mul_track。
2. NX 启动 rtp_gimbal_bridge。
3. 地面站启动 viewer。
4. 点击 AutoPick OFF，让云台保持 heading。
5. 观察画面上的目标 ID，例如 #3。
6. 发 selected_target_id=3。
7. bridge 把云台切到 target，tracker 以 3 号目标为种子退回单目标跟踪，后续只按 `assoc_tracker_dual` 单目标版本输出。
8. 需要换目标时，再发新的 selected_target_id。
```

### 手动清空后回到自动模式

```bash
echo '{"cmd":"selected_target_id","id":0,"route":"active"}' | nc -u -w1 <NX_IP> 6000
echo '{"cmd":"auto_select_target","enable":true}' | nc -u -w1 <NX_IP> 6000
```

执行后系统回到：

```text
heading + 自动选择目标开启 + 云台自动切换开启
```
