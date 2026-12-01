# 关联跟踪器（assoc_tracker）参数调优报告

对象：[代码改动说明.md](代码改动说明.md) 中由 Python 迁移到 C++ 的单目标关联跟踪器
（`include/assoc_tracker_dual/assoc_tracker.hpp`、`src/assoc_tracker.cpp`）。
本次工作只围绕这个跟踪器，不涉及 AutoTrack、多目标跟踪或检测模型本身。

数据：`vds/{9,18,24,27,30,33,38,42}.mp4`，1280×704、30 FPS、共 19,351 帧。
检测：仓库内 `yolov5s_best_nwd24_1280_5.9w_without_fixed.pt`，conf=0.30、NMS IoU=0.45、agnostic=true，
逐帧结果已缓存于 `output/autotrack/detections/`。

## 1. 结论

**推荐参数**（其余全部保持 `assoc_dual_tracker_fused.launch` 默认值）：

| 参数 | 原值 | 调优值 | 说明 |
|---|---:|---:|---|
| `yolo_conf` | 0.30 | **0.35** | 低分误检不进入关联 |
| `gate_dist_abs_min` | 100 px | **150 px** | 相机中等幅度运动后仍能重新关联 |
| `max_missed_tracking` | 15 | **5** | 连续 5 帧漏检（30 FPS 约 0.17 s）即进入 LOST |
| `max_lost_frames` | 20 | **8** | LOST 后约 0.27 s 重置并重新捕获 |

全 8 段、19,248 个评估帧、全时长：

| 指标 | 原 launch | 调优后 | 变化 |
|---|---:|---:|---:|
| 与任意检测 IoU≥0.3 | 0.7121 | **0.7726** | +6.1 pp |
| 与稳定检测链 IoU≥0.3 | 0.4965 | **0.5406** | +4.4 pp |
| 中心 20 px 内命中（稳定检测） | 0.5202 | **0.5786** | +5.8 pp |
| 中心误差中位数（原始 / 稳定） | 2.33 / 1.7 px | **1.62 / 1.3 px** | 更小 |
| 相邻帧位移 >30 px 比例 | 0.0758 | 0.0996 | +2.4 pp |
| 稳定检测链切换次数 | 45 | 48 | +3 |
| 跟踪核心耗时 | 0.05–0.06 ms/帧 | 0.05–0.06 ms/帧 | 不变（约 1.7 万 FPS） |

逐视频（与稳定检测链 IoU≥0.3）：

| 视频 | 原 launch | 调优后 | 变化 | 链切换（原→后） |
|---|---:|---:|---:|---:|
| 9 | 0.7782 | 0.7911 | +1.3 pp | 4 → 4 |
| 18 | 0.5070 | 0.6006 | +9.4 pp | 5 → 3 |
| 24 | 0.3252 | 0.3879 | +6.3 pp | 2 → 4 |
| 27 | 0.6086 | 0.6385 | +3.0 pp | 12 → 10 |
| 30 | 0.2061 | 0.2501 | +4.4 pp | 1 → 3 |
| 33 | 0.5607 | 0.6126 | +5.2 pp | 14 → 20 |
| 38 | 0.9267 | 0.9227 | −0.4 pp | 0 → 0 |
| 42 | 0.4466 | 0.5044 | +5.8 pp | 7 → 4 |

7/8 段提升，第 38 段（本身已 0.93）小幅下降 0.4 pp，链切换总数基本持平。
第 33 段的链切换 14→20 是唯一明显上升项，说明更快的丢失恢复在快速运动片段里会多换几次锁定。

**核心判断**：这批视频的主要失败模式是"卡在错误框上不放手"，而不是"跟得不够紧"。
所有收紧门限的改动（`gate_abs30`、`gate_hist0.60`、`retry1.0`、`lost60`）都明显掉点，
而缩短丢失/漏检计数都涨点。因此推荐参数的方向是**更早放弃、更快重捕**。

## 2. 评估口径

只用"与当帧任意检测 IoU≥0.3"会被两种情形抬高分数，因此同时报告两套口径：

1. **指标自洽**：`box_blend_alpha` 越接近 1，输出框越等于检测框；实测 `blend=1.0` 时一致率
   可到 0.7951（中心误差 0.0 px），但这不是跟踪变准。
2. **误检干扰**：单帧闪烁误检只要恰好落在跟踪框附近就会被计为一致。

为此新增 `assoc_tracker_eval.py`，在不重跑跟踪的前提下重新打分：

- 把检测按 IoU≥0.05 或中心距≤24 px 逐帧链接成链（允许 2 帧间断），只保留长度 ≥5 帧的**稳定链**；
- 跟踪框只与稳定链比对，得到 `s_iou03 / s_iou01 / s_c20 / s_c40 / s_med`；
- **`switches`**：相邻帧命中不同稳定链的次数，作为"换目标"的离线代理指标；
- `mean_step_px / jump30`：输出框平滑性；
- `--free-only`：剔除被检测重锚定的帧（本报告未使用，保留给需要区分"自由跟踪"的场合）。

这些仍然**不是准确率**：没有人工逐帧标注，检测本身的漏检/错检会被当作真值，
也无法给出 Success AUC、ID 切换率。

## 3. 新增工具

### 3.1 `src/assoc_tracker_dual/src/assoc_tracker_benchmark.cpp`（新增）

只跑关联跟踪器的离线基准，不依赖 AutoTrack / ROS / pybind：

- 输入 config.json：`video`、`detections`、`output`、`init_frame`、`init_box`、`max_frames`、
  `write_overlay`、`detection_conf_min`、`params`（AssocParams 全字段，launch 风格命名）；
- 初始化固定在给定首帧框，三种对比共用同一起点；
- 输出 `tracks.csv`：逐帧框、耗时、`state`、`hit`、`missed_streak`、`lost_frames`、`last_cost`，
  以及与该帧检测的最大 IoU 和最近中心距；
- `detection_conf_min` 只作用于**送入跟踪器的检测**，评估仍使用全部检测，避免指标被自我筛选污染；
- 已加入 `native/CMakeLists.txt` 构建目标，与 `autotrack_benchmark` 并列、互不影响。

### 3.2 `scripts/assoc_tracker_param_sweep.py`（新增）

按 JSON 网格并行跑"多组参数 × 多段视频"，Python 只做配置、调用与汇总。
汇总指标：`iou03/iou01/c20/c40/med_center_px/mean_step_px/jump30/mean_ms/p95_ms`，
跨视频按帧数加权；每段视频额外写 `summary.json`（初始帧、初始框、检测 SHA256）。

### 3.3 `scripts/assoc_tracker_eval.py`（新增）

稳定检测链重打分，见 §2。

## 4. 调优过程

共 6 轮、约 85 组配置，除注明外均为全时长、8 段视频。

### 第 1 轮：单参数（31 组，部署 launch 为基线）

| 改动 | 稳定一致率 | 链切换 |
|---|---:|---:|
| 部署 launch（基线） | 0.4965 | 45 |
| `gate_dist_abs_min` 100→150 | 0.5037 | 55 |
| `gate_dist_abs_min` 100→30 | 0.4556 | — |
| `max_lost_frames` 20→10 | 0.5077 | **44** |
| `max_missed_tracking` 15→8 | 0.5045 | 52 |
| `max_lost_frames` 20→60 | 0.4291 | — |
| `gate_hist_dist` 0.85→0.60 | 0.4360 | — |
| `box_blend_alpha` 0.80→0.50 | 0.3645 | — |
| `miss_retry_inflate` 1.25→1.0 | 0.4135 | — |
| 结构体默认值（非 launch） | 0.4842 | — |

顺带确认：部署 launch 的参数本来就优于代码里的结构体默认值（0.4965 vs 0.4842），
所以调优基准取 launch 而非 `AssocParams()`。

### 第 2/3 轮：组合与平滑度权衡

| 配置 | 稳定一致率 | 跳变率 | 链切换 |
|---|---:|---:|---:|
| launch | 0.4965 | 0.0759 | 45 |
| lost10 | 0.5077 | 0.0870 | 44 |
| comboA = lost10 + missed8 + gate150 | 0.5265 | 0.0981 | 61 |
| comboA + blend 0.90 | 0.5455 | 0.0991 | 102 |
| comboA + blend 0.95 | 0.5494 | 0.0992 | 148 |
| blend 1.0（每帧贴合检测） | 0.5563 | 0.0995 | 148 |

`blend` 每提高 0.05，一致率涨 1–2 pp，但链切换近乎翻倍——增益主要来自"更贴检测"，
不是"跟得更稳"。因此**最终保持 `box_blend_alpha=0.80` 不变**。

### 第 4 轮：检测置信度下限

关联环节原先完全不看检测分数。增加 `detection_conf_min`（部署对应 `yolo_conf`）后：

| 配置 | 稳定一致率 | 链切换 |
|---|---:|---:|
| comboA + conf 0.35 | **0.5336** | 52 |
| comboA + conf 0.40 | 0.5253 | 46 |
| comboA + conf 0.50 | 0.5121 | 54 |
| launch + conf 0.40 | 0.4722 | 44 |

**该下限对不同基线方向相反**：comboA 上 0.35 最好，launch 基线上任何过滤都掉点
（LOST 后可用于重捕的候选变少）。所以 0.35 必须与组合参数一起用，不能单独加到旧配置上。

### 第 5 轮：邻域细化（改用独立 assoc 基准，15 组）

| 配置 | 原始一致率 | 稳定一致率 | 链切换 |
|---|---:|---:|---:|
| tuned = gate150 + missed8 + lost10 + conf0.35 | 0.7641 | 0.5336 | 52 |
| gate 120 | 0.7513 | 0.5225 | 45 |
| gate 180 | 0.7627 | 0.5325 | 53 |
| gate 200 | 0.7543 | 0.5265 | 54 |
| lost 8 | 0.7641 | 0.5333 | 54 |
| lost 12 | 0.7585 | 0.5291 | 53 |
| lost 15 | 0.7526 | 0.5270 | 53 |
| missed 5 | 0.7716 | 0.5390 | 52 |
| missed 10 | 0.7552 | 0.5278 | 53 |
| missed 12 | 0.7516 | 0.5264 | 53 |
| conf 0.30 | 0.7575 | 0.5265 | 61 |
| conf 0.40 | 0.7487 | 0.5253 | 46 |
| retry 1.6 | 0.7695 | 0.5387 | 57 |
| blend 0.85 | 0.8039 | 0.5502 | 75 |
| launch | 0.7121 | 0.4965 | 45 |

`gate=150`、`lost=10`、`conf=0.35` 都已落在局部最优点；`missed` 还有下探空间。

### 第 6 轮：`max_missed_tracking` 细化（7 组）

| 配置 | 原始一致率 | 稳定一致率 | 链切换 |
|---|---:|---:|---:|
| **missed5 + lost8（最终）** | **0.7726** | **0.5406** | **48** |
| missed5 + lost10 | 0.7716 | 0.5390 | 52 |
| missed5 + retry1.4 | 0.7709 | 0.5370 | 55 |
| missed8 + lost10（上一版） | 0.7641 | 0.5336 | 52 |
| missed6 + lost10 | 0.7632 | 0.5331 | 51 |
| missed4 + lost10 | 0.7613 | 0.5310 | 54 |
| missed5 + conf0.40 | 0.7595 | 0.5294 | 59 |

最终取 `missed=5`、`lost=8`：两项口径都是最优，且链切换最少。
`max_missed_tracking` 再降到 4 反而变差，说明 5 是拐点。

> 第 1–4 轮的 assoc 结果是在一个多方法基准里以"只跑 assoc"的方式得到的；
> 第 5 轮起改用独立的 `assoc_tracker_benchmark`，并对关键配置做了复跑：
> launch（0.7121 / 0.4965）与 tuned（0.7641 / 0.5336）数值完全一致，说明两套入口跑的是同一个跟踪器。

## 5. 使用方式

### 5.1 部署

```bash
roslaunch assoc_tracker_dual assoc_dual_tracker_fused_tuned.launch
```

等价于在原 launch 上覆盖参数：

```bash
roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
  yolo_conf:=0.35 gate_dist_abs_min:=150.0 \
  max_missed_tracking:=5 max_lost_frames:=8
```

参数集也保存在 `config/tracker_tuned_params.json`，且是**完整参数集**而非仅 3 个差异项——
离线基准的默认值来自 `AssocParams()` 结构体，与 launch 显式传值并不相同（例如 `gate_dist_abs_min`
结构体默认 60、launch 默认 100），只写差异项会让复现结果落到 0.7620 而不是 0.7726。
该文件直接作为 `params` 使用时，离线可复现上述全部数值。

部署侧仍只需 4 个覆盖项，见 `<launch/assoc_dual_tracker_fused_tuned.launch>`；
初始化三项（`init_confirm_frames/init_window_size/init_required_hits`）只在离线基准里被固定为 1，
以保证每组参数共用同一个首帧框，部署仍用 launch 的 3/6/3。

### 5.2 离线验证 / 继续调参

```bash
# 构建（与 autotrack 目标互不影响）
cmake -S src/assoc_tracker_dual/native -B build/autotrack -DCMAKE_BUILD_TYPE=Release
cmake --build build/autotrack -j8

# 参数扫描
python3 src/assoc_tracker_dual/scripts/assoc_tracker_param_sweep.py \
  --binary build/autotrack/assoc_tracker_benchmark \
  --video-dir vds --detections-dir output/autotrack/detections \
  --output-dir tmp/assoc_tune/round2 --grid tmp/assoc_tune/grid2.json --jobs 8

# 稳定检测链重打分
python3 src/assoc_tracker_dual/scripts/assoc_tracker_eval.py \
  --detections-dir output/autotrack/detections \
  --results-dir tmp/assoc_tune/round2 --output tmp/assoc_tune/round2_eval.csv
```

### 5.3 参数含义速查

| 参数 | 作用位置 | 调大 | 调小 |
|---|---|---|---|
| `yolo_conf` | 检测输出 | 更少误检、更少重捕机会 | 更多候选、更易被误检带偏 |
| `gate_dist_abs_min` | 关联距离门 | 容忍更大运动，也可能跳到远处目标 | 更保守，快速运动时易丢 |
| `max_missed_tracking` | TRACKING→LOST 阈值 | 更耐短时漏检，也可能长停在错误框 | 更快放弃，误检多时更稳 |
| `max_lost_frames` | LOST→重置阈值 | 更久搜索，找回概率高但更慢 | 更快重置，重新从最高分检测起步 |

## 6. 局限与风险

- **没有人工标注**：所有指标是与 YOLO 检测的一致性代理，检测错误会被当作真值。
- **多目标画面**：抽查第 24 段第 656 帧可见至少 3 架无人机，单目标跟踪器只能跟随其中一架，
  "与任意检测一致"不能区分跟对了没有；`switches` 只是近似。
- **稳定链阈值是自定的**：长度 5 帧、IoU 门 0.05、中心门 24 px；改阈值会改变绝对值
  （实测配置间排名稳定）。
- **conf 口径不完全等价**：离线是对 conf=0.30 的缓存检测做 `≥0.35` 过滤，部署是 YOLO 内部先过滤再 NMS。
  严格对拍需用 `offline_yolo_pt_detect.py --conf 0.35` 重新生成检测序列。
- **调优数据即验证数据**：参数是在同一批 8 段视频上选出的，没有留出独立验证集；
  新增现场数据后建议按 §5.2 复跑确认，不要直接当作已验证结论。
- **未在目标机验证**：本机无 ROS1/TensorRT，`assoc_dual_tracker_fused.launch` 全链路未回放。
- **FPS 受并行影响**：扫描时 8 进程并行，`mean_ms` 偏高，只用于横向比较。

## 7. 文件清单

| 文件 | 类型 | 说明 |
|---|---|---|
| `src/assoc_tracker_benchmark.cpp` | 新增 | 关联跟踪器独立离线基准（配置驱动） |
| `native/CMakeLists.txt` | 修改 | 增加 `assoc_tracker_benchmark` 目标 |
| `scripts/assoc_tracker_param_sweep.py` | 新增 | 参数网格并行扫描与汇总 |
| `scripts/assoc_tracker_eval.py` | 新增 | 稳定检测链重打分（含链切换） |
| `config/tracker_tuned_params.json` | 新增 | 调优参数集 |
| `launch/assoc_dual_tracker_fused_tuned.launch` | 新增 | 4 参数覆盖的原 launch 封装 |
| `docs/ASSOC_TRACKER_TUNING_REPORT.md` | 新增 | 本文 |

`assoc_tracker.cpp` / `assoc_tracker.hpp` 的算法与默认值**未做任何修改**；
AutoTrack 相关文件也未被改动。
