# 离线测试 & 自动扫参工具

> 本文档讲 `scripts/test_video.py` / `scripts/test_video_640.py` / `scripts/sweep_params.py` 以及 `tools/` 下两个工具的用法与关键设计。算法内核见 [`assoc_tracker_core.md`](./assoc_tracker_core.md)。

---

## 1. 工具一览

| 脚本 | 作用 | 依赖 ROS？ | 主要输出 |
|---|---|---|---|
| `scripts/test_video.py`     | 跑 1920×1056 YOLO + tracker，看调试视频 | ❌ | 标注 mp4 + FPS 统计 |
| `scripts/test_video_640.py` | 同上，但 YOLO 切 640×640；**同时暴露 AssocParams CLI** | ❌ | 标注 mp4 + 一行机读 `[SWEEP]` 摘要 |
| `scripts/sweep_params.py`   | 多切片批量扫参（缓存 YOLO 检测、重放 tracker） | ❌ | ASCII 表 + 跨视频综合排名 |
| `tools/offline_benchmark.py`| FPS 基准，**分档计时**、异步写盘 | ❌ | 三档耗时 + 平均 FPS |
| `tools/scan_detections.py`  | 扫视频找"有 YOLO 检测"的连续段落 | ❌ | 片段列表（起止帧号 + 最大检测数） |

所有脚本都要 `yolov5_ros` 在同一个 catkin workspace 里，**不需要 source `setup.bash`**（脚本自己拼 `sys.path`）。

---

## 2. `test_video.py` / `test_video_640.py`

两个脚本逻辑一致，区别只有：

- **`test_video.py`**：默认 1920×1056 INT8 engine，对应 ROS 节点的线上配置；
- **`test_video_640.py`**：默认 640×640 INT8 engine（**可 A/B 比较检测分辨率**），并额外暴露 `AssocParams` 的 CLI 覆盖 + 一行 `[SWEEP]` 机读摘要。

### 最常用

```bash
# 用默认 YOLO 权重 + 默认 AssocParams 跑一段视频，看效果
python3 scripts/test_video_640.py --video /path/clip.mp4

# 看 miss 事件诊断日志（状态边沿触发）
python3 scripts/test_video_640.py --video /path/clip.mp4 --log-miss

# 手动覆盖 AssocParams 任意字段
python3 scripts/test_video_640.py --video /path/clip.mp4 \
    --init-conf 0.3 --init-confirm 2 \
    --miss-retry-inflate 1.6 --gate-hist 0.85
```

### 关键 CLI

- **YOLO 相关**：`--weights`, `--data`, `--device`, `--infer-h/--infer-w`, `--conf`, `--iou`
- **输出相关**：`--out-dir`, `--out-name`, `--out-fps`, `--no-write`（扫参用，跳过写盘）
- **AssocParams 覆盖**（`test_video_640.py` 独有）：
  - `--init-conf` / `--init-confirm`
  - `--max-missed` / `--miss-retry-inflate`
  - `--gate-hist` / `--w-hist`（改 `w_hist` 时自动把差值吸到 `w_dist`，保持三项和 ≈ 1.0）
  - `--max-lost-frames` / `--lost-gate-inflate`
- **诊断**：`--log-miss`（打印 HIT↔MISS 边沿）, `--show`（弹窗），`--max-frames`（截断调试）
- **扫参用**：`--no-write`, `--quiet`, `--tag`（在 `[SWEEP]` 行里标记运行）

### 输出末尾的 `[SWEEP]` 行

`test_video_640.py` 运行结束后最后会打一行：

```
[SWEEP] tag=A:conf0.3 video=xxx frames=180 first_tracking=12 first_lost=-1 \
        init_frames=12 tracking_frames=168 tracking_hit_frames=168 \
        lost_frames=0 miss_runs=0 miss_frames=0 \
        avg_trk_fps=... avg_det_fps=... avg_e2e_fps=... \
        init_conf=0.30 init_confirm=2 max_missed=5 miss_retry_inflate=1.60 \
        gate_hist=0.85 w_hist=0.30 w_dist=0.50 max_lost_frames=40 lost_gate_inflate=1.80
```

**格式固定**：`k=v` 空格分隔，每个 value 内部不含空格。这是为了 `sweep_params.py` 能正则 parse；如果你要写别的自动化也能直接用。

---

## 3. `sweep_params.py`

### 核心思路

逐帧跑 YOLO 太慢（640 下 ≈11 ms/帧），扫 30 组参数 × 3 段视频 × 180 帧 ≈ 30 分钟。本脚本的把戏是：

> **YOLO 每段视频只跑一次**，把每帧的 `List[Detection]` 缓存下来；然后用不同的 `AssocParams` **重放**这串缓存好的检测（每次新建一个全新 `AssocTracker`）。重放本身 <1 ms/帧，所以 N 组参数 ≈ 线性开销。

之所以能这么做：AssocTracker 的状态完全由"检测集合 + 图像"决定，相同输入序列下结果严格可复现。

### 三个参数组（组间正交）

| 组 | 主调字段 | 负责的 KPI |
|---|---|---|
| **A** | `init_conf_threshold` × `init_confirm_frames` | 初始锁速度（`first_tracking_frame`）|
| **B** | `max_missed_tracking` × `miss_retry_inflate` | miss 容忍（`miss_runs`, `miss_frames`）|
| **C** | `gate_hist_dist` × `w_hist` | 关联严格程度（同时影响锁速 & miss）|
| **D** | 各组赢家叠起来 | 组合验证是否互相拆台 |

每组独立扫，其余两组保持默认，**不做全笛卡尔积**（组间耦合弱，笛卡尔积太多配置看不过来）。

### 用法

```bash
# 默认视频列表 + 三组全扫 + D 组验证
python3 scripts/sweep_params.py

# 只扫 INIT 组
python3 scripts/sweep_params.py --group A

# 自定义视频（路径或相对 video/ 的文件名）
python3 scripts/sweep_params.py --videos clip1.mp4 clip2.mp4
```

### 输出格式（示例）

逐视频详表（每组一次）：

```
-- video: xxx_clip_00-00-35_00-00-44
  config                          init   trk    hit%  lost  1st_trk  miss_runs  miss_fr
  --------------------------------------------------------------------------------------
  baseline                           4   175  100.0%     0        4          0        0
  A: conf0.3 confirm2                2   177  100.0%     0        2          0        0
  ...
```

跨视频综合排名（每组一次）：

```
-- combined ranking (lower score = better; 50% init speed, 50% miss ratio)
  rank  config                          score  avg_first_trk  avg_miss_fr
  ------------------------------------------------------------------------
     1  A: conf0.3 confirm2             0.013            2.3          0.0
     2  baseline                        0.421            4.3          4.0
  ...
```

综合分的定义：

```
score = 0.5 * normalized_first_tracking + 0.5 * normalized_miss_ratio
```

两项都**按每段视频 min-max 归一化再取平均**，避免某一段切片本来就锁得慢把排名带偏。分数越低越好。

要改打分权重，改 `print_combined_best()` 里的 `0.5` 两个系数即可。

### 何时需要自己加 grid 项

现成的 `GRID_A/B/C/D` 已经覆盖主要组合。如果你要扫一个**新参数**，在对应组的 list 里加一行：

```python
GRID_A: List[Tuple[str, Dict]] = [
    BASELINE,
    ...
    ("A: conf0.2 confirm3", {"init_conf_threshold": 0.2, "init_confirm_frames": 3}),
]
```

只要字典 key 是 `AssocParams` 的合法字段名即可；`apply_overrides()` 通过 `dataclasses.replace()` 直接塞进去。

---

## 4. `tools/offline_benchmark.py`

**和 `test_video.py` 的区别**：这个脚本更偏"纯基准测试"：

- 分档计时：YOLO / tracker / 画图+写盘 / 总 wall；
- 支持 `--async-write`：后台线程写 mp4，不让 VideoWriter 拖慢主循环；
- 支持 `--no-write`：完全不写盘，纯测 YOLO + tracker 能跑多快；
- 支持 `--out-scale`：降低输出分辨率榨时间；
- **扣掉第 1 帧**再算平均（TRT 首次运行有 warmup 开销）。

适用场景：回答"这个管线在 Jetson Nano 上能跑到多少 FPS、瓶颈在哪一档"。

### 典型用法

```bash
# 仅基准（不写盘），完整计时报表
python3 tools/offline_benchmark.py \
    --video /path/clip.mp4 \
    --no-write

# 带异步写盘（默认开）+ 降到半分辨率
python3 tools/offline_benchmark.py \
    --video /path/clip.mp4 \
    --out /tmp/bench.mp4 \
    --out-scale 0.5
```

---

## 5. `tools/scan_detections.py`

**用途**：录了一段 5 分钟的飞行视频，不知道无人机在哪几秒出现。这个脚本每隔 N 帧抽一帧跑 YOLO，把"连续有检测"的片段合并打印出来。

```bash
# stride 默认 10（每 10 帧抽一帧），足够定位到 1/3 秒的粒度
python3 tools/scan_detections.py --video long_clip.mp4

# 更细粒度
python3 tools/scan_detections.py --video long_clip.mp4 --stride 3
```

输出：

```
detected segments (start, end, max_det_count):
  frames     30 -    240  (  7.0s)  max_det=1
  frames    840 -   1260  ( 14.0s)  max_det=1
  ...
```

之后用 `ffmpeg -i long_clip.mp4 -ss $(python -c "print(30/30)") -t 7 -c copy sub.mp4` 就能截出切片喂 `test_video.py`。

---

## 6. 实战工作流范例

场景：刚录了几段新视频，想知道默认参数够不够用、要不要调。

```bash
# 1) 扫视频找有目标的时段
python3 tools/scan_detections.py --video raw_long.mp4

# 2) 截几段典型切片（ffmpeg 自己来）
ffmpeg -i raw_long.mp4 -ss 00:01:20 -t 10 -c copy video/clip_a.mp4

# 3) 用默认参数跑一下看效果
python3 scripts/test_video_640.py --video video/clip_a.mp4 --log-miss

# 4) 如果 [SWEEP] 摘要里 miss_frames / first_tracking_frame 不理想
#    就跑扫参（默认 3 段切片 + 三组全扫 + D 组验证，几十秒内出结果）
python3 scripts/sweep_params.py --videos video/clip_a.mp4 video/clip_b.mp4

# 5) 看排名第一的配置，如果确认可靠，回到 assoc_tracker_core.py
#    把新的默认值写到 AssocParams 里；同时同步：
#      - launch/assoc_single_tracker.launch / launch/assoc_dual_tracker_fused.launch  (<arg default>)
#      - docs/assoc_tracker_core.md        (参数表)
#      - scripts/test_video_640.py 帮助文本（如果有硬编码的 default）
```

三处同步很关键，否则"代码默认"、"launch 默认"、"文档默认"会逐渐漂移。
