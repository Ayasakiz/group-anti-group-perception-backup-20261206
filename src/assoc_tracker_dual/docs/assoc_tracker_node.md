# AssocTracker ROS 节点

> 本文档讲 `scripts/assoc_tracker_node.py` 这一层 ROS 封装：话题、参数、时序。算法内核见 [`assoc_tracker_core.md`](./assoc_tracker_core.md)。

---

## 1. 为什么要这层封装

核心算法 `AssocTracker` 是纯 Python、不依赖 ROS。本节点的职责只有三件：

1. **接 ROS 话题**：从 `sensor_msgs/Image` 取原图，从 `detection_msgs/BoundingBoxes` 取 YOLO 检测；
2. **时间对齐**：图像和检测跑在两条独立的回调链上，速度不一样，必须按时间戳匹配；
3. **发 ROS 话题**：把 `TrackerState` / `box` / `confidence` 展成下游 (camera_manager / 云台 PID) 认识的格式。

**接口完全对齐**老的 `kcf_csrt_track_dual::cpp_tracker_node_dual`，本包内的 `camera_manager.py` 可以直接驱动它。

---

## 2. 话题接口

### 订阅

| 私有话题 | 类型 | 说明 |
|---|---|---|
| `~input_image_topic` | `sensor_msgs/Image` | 原始相机 BGR 图；实际话题由 launch 的 `image_topic_short/long` 提供 |
| `~detections_topic`  | `detection_msgs/BoundingBoxes` | YOLO 检测结果；实际话题由 launch 的 `detections_topic_short/long` 提供 |
| `~enable`            | `std_msgs/Bool` | 上层开关。`False` 时立即 `reset()` 清空 tracker 状态 |

### 发布

| 私有话题 | 类型 | 说明 |
|---|---|---|
| `~tracking_rect` | `std_msgs/Float32MultiArray` | `[x, y, w, h, conf, state]` 共 6 个 float。`state` 是 `int(TrackerState)`：0=INIT, 1=TRACKING, 2=LOST |
| `~target_error_internal` | `geometry_msgs/Quaternion` | 目标中心相对画面中心的像素误差，按 `target_error_width/height` 映射到虚拟分辨率（默认 1920×1080）。`w=1.0` 表示"本帧误差有效"，INIT / LOST 时不发 |
| `~assoc_tracker/result` | `sensor_msgs/Image` | 调试图（仅在 `publish_result_image=true` 且有订阅者时编码）|

**`tracking_rect` 的格式约定**：

- INIT 状态 / 无 box 时：`[0, 0, 0, 0, 0, state]` —— 前 5 位清零，避免下游把它当成真实框 (0,0,0,0)；
- TRACKING / LOST：`[x, y, w, h, conf, state]` 正常填。

---

## 3. 时序：图像和检测是怎么对齐的

YOLO 和相机**不在同一条回调链**上。典型时序：

```
time ->
  camera:   I1   I2   I3   I4   I5   I6   I7   I8   I9
  yolo :              D2              D4              D7
```

对应的处理：

1. 相机图到了 `_cb_image()` 里，只做 `cv_bridge` 解码，**塞进 ringbuffer 后立刻返回**，不碰 tracker；
2. YOLO 检测到了 `_cb_detections()` 里，用 `msg.image_header.stamp` 去 buffer 里找最接近的那一帧；
3. 对那一帧调用一次 `tracker.step()`。

tracker 因此以**检测帧率**推进（通常 10~30 Hz），不会被相机的 60 Hz 空转拖累。

### 时间戳匹配容差

- `image_buffer_frames` (default 10)：ringbuffer 容量。相机 60 Hz、YOLO 15 Hz 时，buffer 里大概能覆盖 160 ms ≈ 10 帧。
- `match_stamp_tol_sec` (default 0.2)：容差。超过这个值说明 buffer 被挤掉了对应的图像帧，会 fallback 到"最新图像"确保 tracker 不停摆。

---

## 4. 参数映射表

所有参数都是 `rosparam`（私有空间）。完整列表见 `launch/assoc_single_tracker.launch` 和 `assoc_tracker_node.py::__init__()`。

### 节点专属参数（ROS 接口类）

| 参数 | 默认 | 说明 |
|---|---|---|
| `~input_image_topic` | `/camera0/camera_node/image_raw` | 订阅的相机话题 |
| `~detections_topic`  | `/yolov5/detections0` | 订阅的 YOLO 话题 |
| `~error_topic`       | `target_error_internal` | 发布误差的话题（私有） |
| `~enable_topic`      | `enable` | 开关话题（私有） |
| `~initial_enable`    | `True` | 开机是否默认启用 |
| `~publish_result_image` | `True` | 是否发布调试图话题 |
| `~result_image_topic`   | `assoc_tracker/result` | 调试图话题名 |
| `~target_error_width`   | `1920.0` | 误差映射目标宽（保持和 CSRT 节点对齐） |
| `~target_error_height`  | `1080.0` | 误差映射目标高 |
| `~image_buffer_frames`  | `10`  | 图像 ringbuffer 容量 |
| `~match_stamp_tol_sec`  | `0.2` | 图像-检测时间戳匹配容差 |

### 算法参数（直通 `AssocParams`）

算法参数字段名与 `AssocParams` 的 dataclass 完全对齐，全部说明见 [`assoc_tracker_core.md` 第 5 节](./assoc_tracker_core.md#5-完整参数表)。举几个最常改的：

| rosparam 字段 | 对应 `AssocParams` 字段 | launch 当前默认 | core 默认（dataclass） |
|---|---|---|---|
| `~gate_hist_dist` | `gate_hist_dist` | 0.85 | 0.85 |
| `~miss_retry_inflate` | `miss_retry_inflate` | _(未暴露)_ | 1.6 |
| `~init_confirm_frames` | `init_confirm_frames` | **2** | **4** |
| `~max_missed_tracking` | `max_missed_tracking` | 5 | 5 |
| `~init_strategy` | `init_strategy` | `"confidence"` | `"confidence"` |

> ⚠️ **注意**：`init_confirm_frames` 在 launch 里是 2（锁得快，允许偶发短帧误锁），在代码 dataclass 里是 4（更稳）。改默认值时请同时检查这两处。

---

## 5. 单路 launch 模式

当前包里 `assoc_tracker_node.py` 由 `assoc_single_tracker.launch` 启动。它仍然使用外部 YOLO 检测话题，拓扑如下：

```
camera{0 or 1} -> yolov5_single -> /yolov5/detections{0 or 1} -> tracker_short/tracker_long
                                                                       |
                                                                       +-> camera_manager -> /gimbal/target_error
```

命名空间由 `single_camera` 决定。`single_camera:=short` 使用 `/tracker_short`，`single_camera:=long` 使用 `/tracker_long`。私有话题自动带上 ns 前缀：

- `/tracker_short/tracking_rect`
- `/tracker_short/assoc_tracker/result_short`
- `/tracker_long/tracking_rect`
- ……

`camera_manager.py` 已放在 `assoc_tracker_dual/scripts`，因为话题格式兼容，可以直接驱动这个单路 tracker，并保持统一的输出/控制话题。

---

## 6. 启动方式

### 默认短焦单路

```bash
roslaunch assoc_tracker_dual assoc_single_tracker.launch
```

### 长焦单路

```bash
roslaunch assoc_tracker_dual assoc_single_tracker.launch single_camera:=long
```

### 不挂 camera_manager

```bash
roslaunch assoc_tracker_dual assoc_single_tracker.launch use_manager:=false
```

---

## 7. 调试速查

### 看 tracker 在干什么

```bash
# 状态机 / FPS 日志（每 2 秒一条）
rosnode info /tracker_short/node
# 看调试图
rqt_image_view /tracker_short/assoc_tracker/result_short
# 看原始发布值
rostopic echo /tracker_short/tracking_rect
rostopic echo /tracker_short/target_error_internal
```

### 节点没动？

排查顺序：

1. `rostopic hz /camera0/camera_node/image_raw` —— 图像上来了吗？
2. `rostopic hz /yolov5/detections_short` —— YOLO 出检测了吗？
3. `rostopic echo /tracker_short/enable` —— 有订阅到 enable，状态是 True 吗？
4. `rostopic echo /tracker_short/tracking_rect` —— state 一直是 0（INIT）吗？如果是，看 [`assoc_tracker_core.md` 第 7 节调优工作流](./assoc_tracker_core.md#7-参数调优工作流)。

### 调试图不出

`~publish_result_image=true` 的情况下，还需要**有订阅者才会实际编码**（优化）。确保 `rqt_image_view` 或某个 `image_transport` 消费者已经连上。
