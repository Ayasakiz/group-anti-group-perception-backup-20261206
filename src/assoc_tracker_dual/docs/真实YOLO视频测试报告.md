# 真实 YOLO 视频测试报告

## 1. 测试结论

使用仓库中的 YOLOv5 `.pt` 模型和现场视频 `比测现场录制数据/9.mp4` 完成了真实检测序列测试。Python tracker 和 C++ tracker 接收完全相同的 YOLO 检测框：1241 帧中状态差异为 0 帧，两个实现同时输出跟踪框的帧，其框坐标平均绝对误差为 `7.81e-6 px`，最大误差为 `0.000610 px`。

在 tracker 核心计时中，Python 版本为 `3285.1 FPS`，C++ 版本为 `11824.3 FPS`，C++ 约为 Python 的 `3.60 倍`。这项提升只统计关联跟踪核心，不把 YOLO 推理时间重复计算进去。

## 2. 测试输入和 launch 参数

| 项目 | 值 |
|---|---|
| 视频 | `比测现场录制数据/9.mp4` |
| 视频规格 | 1280×704，30 FPS，1241 帧，约 41.37 秒 |
| 模型 | `src/yolov5s_best_nwd24_1280_5.9w_without_fixed.pt` |
| 模型大小 | 14,696,047 bytes |
| 模型类别 | `UAV`，单类别 |
| YOLO 输入 | 1280×704 |
| confidence | 0.30 |
| IoU NMS | 0.45 |
| 最大检测数 | 30 |
| agnostic NMS | true |
| device | GPU 0 |
| half | false |
| dnn | false |
| letterbox auto | false |
| tracker backend | Python 或 C++，其余参数相同 |

tracker 参数从 `launch/assoc_dual_tracker_fused.launch` 的默认值读取，包括 `gate_dist_abs_min=100`、`box_blend_alpha=0.80`、`init_window_size=6`、`init_required_hits=3`、`max_missed_tracking=15`、`max_lost_frames=20`、`tracking_far_candidate_enable=true` 和 `use_velocity=true`。

本次 YOLO 推理共得到 5936 个检测框，1151 帧至少有一个检测框，平均每帧 4.78 个检测框。

真实检测序列可用新增脚本复现：

```bash
python3 src/assoc_tracker_dual/scripts/offline_yolo_pt_detect.py \
  --video "比测现场录制数据/9.mp4" \
  --weights src/yolov5s_best_nwd24_1280_5.9w_without_fixed.pt \
  --data src/assoc_tracker_dual/infra/UAV_models/anti_uav.yaml \
  --yolov5-root src/yolov5_ros/src/yolov5 \
  --device 0 --infer-w 1280 --infer-h 704 \
  --conf 0.3 --iou 0.45 --max-det 30 \
  --output detections.json
```

## 3. 速度结果

### YOLO 推理

在 Windows CUDA 环境中，使用 NVIDIA GeForce RTX 5060 Ti、PyTorch 2.8.0+cu129 执行 YOLO 推理：

- ? YOLO forward?NMS ??????? 10.08 ??`123.07 FPS`?
- ?????????YOLO ?????????? 17.47 ??`71.05 FPS`???????? `115.87 FPS`??? GPU/?????????

### Tracker 对比

| 指标 | Python | C++ | 变化 |
|---|---:|---:|---:|
| tracker step 平均耗时 | 0.3044 ms | 0.0846 ms | 降低 72.2% |
| tracker step P50 | 0.2722 ms | 0.0847 ms |  |
| tracker step P95 | 0.4367 ms | 0.1183 ms |  |
| tracker step FPS | 3285.1 | 11824.3 | C++ 约 3.60× |
| 含视频解码和绘制的 loop FPS | 147.5 | 152.9 | 受 I/O 影响，不作为核心加速结论 |

?????? YOLO ??? tracker ?????????Python ?????????? `118.6 FPS`?C++ ? `121.8 FPS`?????? GPU ???????? FPS ??? YOLO ??? I/O ???tracker ????????????? FPS?

## 4. 一致性和画面检查

- Python/C++ 状态差异：`0/1241` 帧。
- 两者同时有跟踪框的帧数：1222 帧。
- 跟踪框平均绝对误差：`7.81e-6 px`。
- 跟踪框最大绝对误差：`0.000610 px`。
- 对输出视频第 0、600、1200 帧抽检，Python 和 C++ 的检测框、绿色跟踪框和状态一致；第 600、1200 帧均可看到目标跟踪框。

测试输出保存在本地临时目录 `.tmp_actual_yolo_9/track_compare/`，包括 `python_overlay.mp4`、`cpp_overlay.mp4`、`per_frame_comparison.csv` 和 `summary.json`。这些大文件不提交到 Git。

## 5. 关于“严格 roslaunch”

当前 Windows 和 WSL2 Ubuntu 22.04 环境都没有 ROS1 的 `roscore`、`roslaunch`、`rosrun`，也没有目标机上的 TensorRT ROS 节点，因此无法在本机真正启动 `assoc_dual_tracker_fused.launch`。本报告执行的是同一 launch 参数的真实 `.pt` YOLO 推理，加上同一视频、同一检测序列和同一 tracker 参数的 Python/C++ 对拍。

目标 ROS1 Ubuntu 机器上的严格启动命令应为：

```bash
roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
  yolo_weights:=/path/to/yolov5s_best_nwd24_1280_5.9w_without_fixed.pt \
  tracker_backend:=cpp
```

视频应发布到 launch 默认的长焦输入 `/camera1/camera_node/image_raw`，因为默认 `initial_camera=long`。
