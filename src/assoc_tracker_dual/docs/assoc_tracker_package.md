# `assoc_tracker_dual` 包总览

一个**轻量级、单目标、由 YOLO 检测驱动**的跟踪 ROS 包。它包含单路外部检测入口、双路 fused 启动入口和 `camera_manager.py`。

---

## 1. 我在哪？从这里开始

| 我想要…… | 请看 |
|---|---|
| 理解 tracker 本身怎么工作、怎么调参 | [`assoc_tracker_core.md`](./assoc_tracker_core.md) |
| 知道 ROS 节点订阅/发布了什么、怎么 launch | [`assoc_tracker_node.md`](./assoc_tracker_node.md) |
| 离线用视频验证 / 自动扫参找好配置 | [`test_and_sweep.md`](./test_and_sweep.md) |
| 快速上手跑起来 | 下面第 3 节 |
| 一页纸设计摘要 | 下面第 4 节 |

---

## 2. 目录结构

```
assoc_tracker_dual/
├── docs/                               # 你正在看的这个
│   ├── assoc_tracker_package.md        # 本文档（入口）
│   ├── assoc_tracker_core.md           # 算法内核 + 完整参数表
│   ├── assoc_tracker_node.md           # ROS 节点接口
│   └── test_and_sweep.md               # 离线工具与扫参
│
├── scripts/                            # 可执行 Python
│   ├── assoc_tracker_core.py           # ★ 算法内核（AssocParams / AssocTracker）
│   ├── assoc_tracker_node.py           # ★ ROS 节点封装
│   ├── camera_manager.py               # ★ 双相机路由切换
│   ├── test_video.py                   # 离线视频驱动（1920×1056 YOLO）
│   ├── test_video_640.py               # 离线视频驱动（640×640 + AssocParams CLI）
│   └── sweep_params.py                 # 多切片批量扫参
│
├── tools/                              # 辅助工具（不是跑时依赖）
│   ├── offline_benchmark.py            # FPS 基准
│   └── scan_detections.py              # 视频段落扫描
│
├── launch/
│   ├── assoc_dual_tracker_fused.launch # 当前双相机 fused launch
│   ├── assoc_single_tracker.launch     # 单相机外部检测 launch
│   └── assoc_single_tracker_two_stage.launch
│
├── video/                              # 测试切片 + 生成的标注 mp4
├── CMakeLists.txt
└── package.xml
```

打星号（★）的是在线链路的核心文件。其它文件都是围绕这几个文件的工具链。

---

## 3. 快速上手

### 3.1 编译

```bash
cd ~/catkin_ws
catkin build assoc_tracker_dual
source devel/setup.bash
```

### 3.2 在线（ROS）跑起来

```bash
roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch
```

期望：

```
rostopic echo /tracker_short/tracking_rect    # 会输出 [x,y,w,h,conf,state]
rqt_image_view /tracker_short/result_image    # 看调试图
```

详情见 [`assoc_tracker_node.md`](./assoc_tracker_node.md)。

### 3.3 离线（无 ROS）验证视频

```bash
python3 scripts/test_video_640.py \
    --video video/your_clip.mp4 --log-miss
```

输出 `video/*__assoc_tracked_yolo640_*.mp4`，带标注：

- 灰色细框 = YOLO 所有候选
- 橙色粗框 = tracker 当前选中的候选
- 绿/黄/红 = tracker 目标框（TRACKING/INIT/LOST）

详情见 [`test_and_sweep.md`](./test_and_sweep.md)。

---

## 4. 一页纸设计摘要

### 4.1 核心思路

跟踪 = **数据关联**，不是**图像搜索**。

```
每帧:  YOLO 候选 + 上一帧目标模板 ──> 过硬门 ──> 加权成本最小的那个 ──> EMA 更新
                                   距离/面积/直方图     距离+面积+直方图
```

三条**硬门**先剔掉明显不对的候选（便宜）；剩下的再算**加权成本**（贵一点，带直方图）。

### 4.2 状态机

```
INITIALIZING   连续 N 次可信关联 ─────> TRACKING
     ^                                      │
     │ 超时 reset            连续 M 帧 miss │
     │                                      v
     └───────────────────────────────────  LOST
                  宽门下任意一次命中 ──> TRACKING
```

### 4.3 关键参数（默认值，2026-04-21 扫参后）

| 环节 | 参数 | 默认 | 作用 |
|---|---|---|---|
| INIT | `init_conf_threshold` | 0.5 | INIT 阶段单独的置信度阈值 |
| INIT | `init_confirm_frames` | 4 | 几次连续关联后才锁定 |
| 硬门 | `gate_hist_dist` | **0.85** | Bhattacharyya 距离上限 |
| 软门 | `miss_retry_inflate` | **1.6** | 严格门被拒时的软重试倍率 |
| 丢失 | `max_missed_tracking` | 5 | 连续几帧 miss 后进 LOST |
| 丢失 | `max_lost_frames` | 40 | LOST 后多久放弃回 INIT |

粗体（**0.85** / **1.6**）是扫参后从 0.7 / 1.4 调整来的新默认值，具体过程见 [`assoc_tracker_core.md` 第 5 节](./assoc_tracker_core.md#5-完整参数表)。

### 4.4 与 `kcf_csrt_track_dual` 的关系

| 对比项 | kcf_csrt_track_dual | assoc_tracker_dual |
|---|---|---|
| 跟踪方式 | KCF / CSRT 在图上搜索 | 在 YOLO 候选里关联 |
| 每帧开销 | 10~30 ms | < 1 ms |
| 需要 YOLO？ | 初始化时要一个框 | **每帧都要** |
| 状态机 | 自己的状态 | 对齐 CSRT 的 `TrackerState` enum |
| 话题接口 | 定了一套 | **完全兼容** CSRT 节点 |
| `camera_manager` | 在本包内启动 | 在本包内启动 |

assoc 链路现在从 `assoc_tracker_dual` 包启动，不再依赖 `kcf_csrt_track_dual` 的 assoc launch。

---

## 5. 调参工作流（一页版）

详见 [`assoc_tracker_core.md` 第 7 节](./assoc_tracker_core.md#7-参数调优工作流)。速记：

```
1. 默认跑一遍       python3 scripts/test_video_640.py --video X --log-miss
2. 看 [SWEEP] 末行:
     first_tracking 大 ─> 调 A 组（INIT）
     miss_frames 多    ─> 调 B 组（miss 容忍）
     目标明显被门拒  ─> 调 C 组（关联门）
3. 批量扫参          python3 scripts/sweep_params.py
4. 确认赢家后，同步更新三处默认值：
     - scripts/assoc_tracker_core.py  (AssocParams 字段)
     - launch/assoc_dual_tracker_fused.launch / launch/assoc_single_tracker.launch  (<arg default>)
     - docs/assoc_tracker_core.md  (参数表)
```

---

## 6. 包依赖

- **ROS**: rospy, cv_bridge, sensor_msgs, std_msgs, geometry_msgs, `detection_msgs` (来自 yolov5_ros)
- **Python**: numpy, opencv-python, torch (仅离线测试脚本要)
- **兄弟包**（运行时 / launch 依赖）：
  - `yolov5_ros`（提供 YOLO 检测和 `detection_msgs/BoundingBoxes`）
