# 小目标自适应关联实验记录

日期：2026-07-04

本次实验按“保留原跟踪不动，复制一版新文件测试”的方式进行。原始 `multi_assoc_tracker_core.py` 和 `render_multi_assoc_tracker_video.py` 未改动；新增实验文件：

- `scripts/multi_assoc_tracker_core_small_target.py`
- `scripts/render_multi_assoc_tracker_video_small_target.py`

## 实验版改动

实验版只改多目标关联代价，不改检测器、不改 ROS 节点、不改原离线脚本。

核心思路：

- 当目标框较小时，HSV H-S 直方图和 IoU 都不稳定。
- 按目标面积计算外观可靠度。
- 面积越小，`w_hist` 和 `w_iou` 越低。
- 被降低的权重转移给中心距离和面积比例，保持总权重量级基本一致。
- 直方图门控对极小目标放宽，避免小 ROI 噪声把真实检测直接拒掉。

默认实验阈值：

```text
small_target_adaptive = true
small_target_area_low = 256     # <= 16x16 px 基本只靠几何
small_target_area_high = 1600   # >= 40x40 px 恢复原始权重
```

## 测试数据

视频目录：

```text
/home/ubuntu/catkin_ws/src/mul_track/videos
```

测试视频：

- `video_long_20260616_123157.mp4`
- `video_long_20260616_123307.mp4`

输出目录：

```text
/home/ubuntu/catkin_ws/src/mul_track/videos/outputs
```

## 检测器参数

先用 launch 默认的 `xiaobaji_yolov5s_best_2k_1280_int8.engine` 在 `video_long_20260616_123157.mp4` 上做过测试，`conf=0.30` 时整段没有检测框，无法评估跟踪。

因此正式 A/B 使用离线脚本原默认附近的长焦检测引擎，并降低置信度：

```text
weights = /home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine
infer = 1280x704
conf_thres = 0.15
iou_thres = 0.45
```

## 输出文件

原版：

- `videos/outputs/video_long_20260616_123157_baseline.mp4`
- `videos/outputs/video_long_20260616_123157_baseline.log`
- `videos/outputs/video_long_20260616_123307_baseline.mp4`
- `videos/outputs/video_long_20260616_123307_baseline.log`

实验版：

- `videos/outputs/video_long_20260616_123157_small_target.mp4`
- `videos/outputs/video_long_20260616_123157_small_target.log`
- `videos/outputs/video_long_20260616_123307_small_target.mp4`
- `videos/outputs/video_long_20260616_123307_small_target.log`

## 汇总结果

### video_long_20260616_123157.mp4

| 指标 | 原版 | 小目标实验版 |
|---|---:|---:|
| frames | 3337 | 3337 |
| wall seconds | 76.157 | 75.702 |
| avg wall FPS | 43.82 | 44.08 |
| TRACKING state count | 5221 | 5197 |
| LOST state count | 422 | 424 |
| tracks=3 frames | 1434 | 1456 |
| tracks=4 frames | 76 | 54 |

检测分布完全一致：

```text
0 det: 1575 frames
3 det: 1083 frames
2 det: 402 frames
1 det: 276 frames
4 det: 1 frame
```

初步观察：这一段实验版对整体状态影响很小，但 `tracks=4` 的帧数从 76 降到 54，说明多余轨迹略少。LOST 数基本不变。

### video_long_20260616_123307.mp4

| 指标 | 原版 | 小目标实验版 |
|---|---:|---:|
| frames | 2327 | 2327 |
| wall seconds | 55.222 | 55.367 |
| avg wall FPS | 42.14 | 42.03 |
| TRACKING state count | 8261 | 7203 |
| LOST state count | 207 | 59 |
| tracks=3 frames | 820 | 2026 |
| tracks=4 frames | 1502 | 296 |

检测分布完全一致：

```text
3 det: 1680 frames
2 det: 423 frames
1 det: 190 frames
0 det: 34 frames
```

初步观察：这一段实验版变化明显。原版大部分时间维护 4 条轨迹，实验版大部分时间维护 3 条轨迹；LOST 计数也从 207 降到 59。由于检测分布完全一致，这个变化来自关联逻辑本身。

## 性能影响

本次 wall FPS 包含视频解码、YOLO TensorRT 推理、跟踪和视频写入，不是纯 tracker step。

在这个整体链路里，实验版耗时和原版基本一致：

- `123157`：原版 76.157s，实验版 75.702s。
- `123307`：原版 55.222s，实验版 55.367s。

可以认为这个实验版改动没有可见的帧率损失。

## 当前结论

这次结果支持“小目标时降低直方图和 IoU 影响”的方向，尤其在 `123307` 上，实验版明显减少了疑似多余轨迹和 LOST 状态。

但当前指标不是带真值的 MOT 指标，没有自动判断 ID switch、漏跟和误跟。因此结论还需要人工看输出视频确认：

- 轨迹 ID 是否更稳定。
- 是否把相邻无人机错绑在一起。
- 主目标选择是否更稳。
- 多余轨迹减少是否真的是好事，而不是漏掉了真实目标。

## 下一步建议

1. 人工对比两个输出视频，重点看 `123307` 原版出现 4 条轨迹的时段。
2. 如果视觉效果确实更稳，把实验参数继续做成 rosparam，而不是直接替换原逻辑。
3. 再试几组面积阈值，例如：

```text
area_low=100, area_high=900
area_low=256, area_high=900
area_low=400, area_high=1600
```

4. 后续再考虑加入低维亮度/局部对比度特征，但不要在确认这版收益前继续叠复杂度。
