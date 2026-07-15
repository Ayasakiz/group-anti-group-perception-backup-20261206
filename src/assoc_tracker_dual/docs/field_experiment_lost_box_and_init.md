# Assoc 外场实验：误初始化与旧框不消失排查

本文用于下次外场实验时快速处理两类现象：

- 初始化时偶发选到错误目标（例如灯）。
- 纯 YOLO 检测没有框，但跟踪显示框一直不消失。

## 先确认启动入口

如果跑当前双相机 assoc 外场入口，请改这一层：

- `/home/ubuntu/catkin_ws/src/assoc_tracker_dual/launch/assoc_dual_tracker_fused.launch`

如果只跑外部 YOLO detection 话题驱动的单路入口，请改：

- `/home/ubuntu/catkin_ws/src/assoc_tracker_dual/launch/assoc_single_tracker.launch`

注意：`/home/ubuntu/catkin_ws/src/kcf_csrt_track_dual/launch/dual_tracker_640.launch` 是原 CSRT/KCF 链路，不是 assoc 链路；本文参数只对 assoc 链路有效。

## 推荐先改的参数

### 1. 让 LOST 后旧框消失

将：

```xml
<arg name="publish_lost_box" default="true" />
```

改为：

```xml
<arg name="publish_lost_box" default="false" />
```

效果：

- `TRACKING` 时仍正常发布框。
- `LOST` 时不再显示/发布旧框坐标，避免看起来“框一直锁在原地”。
- 状态值仍然是 `LOST`，下游仍可按 state 判断目标丢失。

建议外场先把这个参数改成 `false`，这样现象更容易判断：如果目标丢了，画面上应当尽快不再有旧框。

### 2. 让无检测时也累计 miss

仅适用于外部 YOLO detection 话题驱动的单路 assoc 管线：

- `assoc_tracker_dual/launch/assoc_single_tracker.launch`

将：

```xml
<arg name="no_detection_step_timeout_sec" default="0.0" />
```

改为：

```xml
<arg name="no_detection_step_timeout_sec" default="0.3" />
```

原因：

该单路管线由外部 YOLO detection 话题驱动。如果 YOLO 在“无检测”时不发布空 `BoundingBoxes` 消息，`assoc_tracker_node.py` 就不会收到检测回调，tracker 没机会累计 miss，旧框可能一直停在上一次位置。

`0.3` 表示：超过约 0.3 秒没有检测消息时，用当前图像和空检测推进一次 tracker，让状态机能从 `TRACKING` 进入 `LOST`，再按 `publish_lost_box=false` 隐藏旧框。

### 3. 降低误初始化概率

将：

```xml
<arg name="init_conf_threshold" default="0.5" />
```

视情况改为：

```xml
<arg name="init_conf_threshold" default="0.6" />
```

如果外场灯、云、背景误检很多，可以试：

```xml
<arg name="init_conf_threshold" default="0.7" />
```

效果：

- 只影响 `INITIALIZING` 阶段选初始目标。
- 不改变 YOLO 本身输出，也不改变 `TRACKING` 阶段关联逻辑。
- 值越高，越不容易锁到低置信度假目标；但目标很远、很小、很模糊时也可能更难初始化。

## 推荐外场配置组合

### assoc 管线

修改文件：

`/home/ubuntu/catkin_ws/src/assoc_tracker_dual/launch/assoc_dual_tracker_fused.launch`

建议先用：

```xml
<arg name="publish_lost_box" default="false" />
<arg name="init_conf_threshold" default="0.6" />
```

如果仍然误锁灯，再把 `init_conf_threshold` 提到 `0.7`。

如果使用 `assoc_single_tracker.launch`，还可以同时设置：

```xml
<arg name="no_detection_step_timeout_sec" default="0.3" />
```

## 现场判断方法

### 情况 A：纯 YOLO 没框，assoc 旧框还在

优先检查：

- `no_detection_step_timeout_sec` 是否仍为 `0.0`。
- `publish_lost_box` 是否仍为 `true`。

推荐处理：

```xml
<arg name="publish_lost_box" default="false" />
<arg name="no_detection_step_timeout_sec" default="0.3" />
```

### 情况 B：一开始就锁到灯

优先检查：

- `init_strategy` 是否为 `confidence`。
- `init_conf_threshold` 是否太低。
- YOLO debug 画面里灯是否也被检测出来。

推荐处理：

```xml
<arg name="init_conf_threshold" default="0.6" />
```

如果目标通常在画面中心，也可以临时试：

```xml
<arg name="init_strategy" default="center" />
```

但 `center` 只适合“初始化时目标一定在中心附近”的流程，不建议盲目长期使用。

### 情况 C：框消失太快，短暂遮挡后难以回钩

说明状态机太快进入 LOST 或 LOST 显示被隐藏后肉眼感觉“消失快”。可以适当增大：

```xml
<arg name="max_missed_tracking" default="7" />
<arg name="max_lost_frames" default="60" />
```

不要一开始就大幅增大。`max_lost_frames` 太大时，旧模板会保留更久，错误目标也会更晚放弃。

## 建议记录的现场信息

每次复现时记录：

- 使用的 launch 入口和参数覆盖。
- 修改后的 `publish_lost_box`、`no_detection_step_timeout_sec`、`init_conf_threshold`。
- 错误发生时 tracker 状态是 `TRACKING` 还是 `LOST`。
- 纯 YOLO debug 图是否有检测框。
- 是否有检测话题持续发布空消息：非 integrated 可用 `rostopic hz /yolov5/detections0` 或对应 detection topic 看频率。

这些信息可以区分：

- 初始化误选：主要调 `init_conf_threshold` / `init_strategy`。
- 无检测但状态机不推进：主要调 `no_detection_step_timeout_sec`。
- 状态已 LOST 但画面还显示旧框：主要调 `publish_lost_box`。
