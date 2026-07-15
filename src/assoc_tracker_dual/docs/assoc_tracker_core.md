# AssocTracker 核心算法与参数

> 本文档只讲 `scripts/assoc_tracker_core.py` 里的**算法内核**：它怎么工作、每个参数是干什么的、默认值是怎么来的。ROS 接口见 [`assoc_tracker_node.md`](./assoc_tracker_node.md)；离线测试/扫参工具见 [`test_and_sweep.md`](./test_and_sweep.md)。
> 本文档对应代码版本：2026-04-21 扫参后 stable tier（`gate_hist_dist=0.85`, `miss_retry_inflate=1.6`）。

---

## 1. 一句话总结

**AssocTracker 是一个"不做图像搜索"的单目标跟踪器 —— 它每帧只在 YOLO 已经给出的候选里做数据关联，选出最符合"上一帧目标"的那一个。**

这带来两个关键特性：

- **快**：每帧开销正比于候选数（通常 ≤10 条），`step()` 实测 < 1 ms；不做特征金字塔、不做滑窗搜索。
- **可替换、可离线**：没有任何隐藏在 OpenCV tracker 对象里的状态。所有字段都是普通 Python 数值/ndarray，可序列化、可在离线视频上完整复现。

和传统 KCF/CSRT 的最大区别不是"精度高低"，而是**输入假设不同**：传统 tracker 假设"我自己在图上找目标"；AssocTracker 假设"YOLO 已经在图上找好了，我只负责从中挑并保持身份"。

---

## 2. 数据流 & 状态机

```
YOLO 检测集合                                     AssocTracker.step()
  (Detection[])  ──────>  ┌──────────────────────────────────────┐
  原图 bgr        ──────>  │  INITIALIZING                        │
                          │    连续 N 次稳定关联 ─> TRACKING      │
                          │  TRACKING                            │
                          │    严格门 -> 软门 retry -> miss      │
                          │    连续 M 次 miss ─> LOST            │
                          │  LOST                                │
                          │    宽门回钩 -> TRACKING              │
                          │    超时 K 帧 ─> reset()              │
                          └──────────────────────────────────────┘
                                    │
                                    └─> (state, box_xywh, confidence)
```

三个状态的行为差异（`TrackerState` enum，值对齐 C++ 版 kcf_csrt_track_dual）：

| 状态 | 值 | 含义 | 门控 |
|---|---|---|---|
| `INITIALIZING` | 0 | 尚未锁定；正在攒连续命中 | 起始帧直接接受高置信度 seed；后续帧用 `inflate=1.2` 的软门 |
| `TRACKING`     | 1 | 正常跟踪；每帧期望有候选 | 先用严格门（`inflate=1.0`），被拒则用 `miss_retry_inflate` 再试一次 |
| `LOST`         | 2 | 最近 M 帧都没关联上 | 三条门都乘 `lost_gate_inflate`（默认 1.8）；一命中立即硬替换回 TRACKING |

**状态跳转触发条件一览**：

| 跳转 | 条件 | 相关参数 |
|---|---|---|
| INIT → TRACKING | 连续 `init_confirm_frames` 次关联命中 | `init_confirm_frames` |
| TRACKING → LOST | 连续 `max_missed_tracking` 帧 miss | `max_missed_tracking` |
| LOST → TRACKING | 宽门下任意一次成功关联 | `lost_gate_inflate` |
| LOST → INIT（reset）| 停留 `max_lost_frames` 帧仍没回钩 | `max_lost_frames` |

---

## 3. 最关键的环节：`_associate()`

这是整个 tracker 的心脏，`_step_init` / `_step_tracking` / `_step_lost` 都调它。流程只有 4 步：

```
1) 用常速度模型预测本帧目标中心 (pcx, pcy)
2) 按 inflate 算出三条门的阈值：距离门 / 面积门 / 直方图门
3) 对每条候选依次过三条硬门，全过才打分（加权成本）
4) 返回成本最低那条下标；如果全被门拒，返回 -1
```

三条**硬门**的设计思路：

- **距离门** `gate_dist = max(gate_dist_ratio * inflate * diag, gate_dist_abs_min * inflate)`
  - 按目标对角线倍数设定；小目标时 `diag` 会退化到几十像素，所以额外加了一个 `abs_min` 下限保护，防止门缩到 40px 以内就"一动不动"。
- **面积门** `[gate_area_ratio_min/inflate, gate_area_ratio_max*inflate]`
  - 新框面积不能突然比旧框小太多或大太多；避免从无人机瞬间吸到"一棵树"。
- **直方图门** `min(1.0, gate_hist_dist * inflate)`
  - Bhattacharyya 距离 ∈ [0, 1]，放在最后一步算（相对贵）。前两条门先把明显不对的剔掉，再算直方图。

**加权成本**（三条硬门都过的候选里挑最小）：

```
d_cost = dist / gate_dist                               # 按实际生效门归一化
s_cost = |log(area_ratio)| / log(gate_area_ratio_max)   # 对数尺度面积差
h_cost = hist_distance / gate_hist_dist

total  = w_dist * d_cost + w_area * s_cost + w_hist * h_cost
```

三项都被压到 [0, 1] 附近，所以 `w_dist + w_area + w_hist ≈ 1` 时，`total` 的量级也约为 1。扫参时如果要改 `w_hist`，记得把差额吸到 `w_dist` 上，否则不同配置下的 `total` 就不可比了。

---

## 4. 关键细节：三个"看不见但很重要"的设计

### 4.1 miss retry 软门（`miss_retry_inflate`）

TRACKING 状态下，如果严格门把所有候选都拒了，并不立刻记 miss —— 会再用一个更宽的 inflate 跑一次 `_associate()`。这专门用来救"**检测确实在，但单帧大位移或色相瞬变把候选踩到门边缘**"的常见毛刺。

扫参实测：`1.4 -> 1.6` 把 3 段切片上的 miss 帧数从 `(6, 6, 0)` 全部压到 0，没有任何 LOST/锁错副作用。所以默认值从 1.4 提到了 1.6。

### 4.2 直方图模板只在"可信关联"时才更新（`hist_update_cost_th`）

`_apply_update()` 里有一条保护：

```python
if cost <= self.p.hist_update_cost_th:   # 默认 0.35
    # 只有关联很可信时才把 det 的直方图 EMA 进模板
```

**为什么要有这条门**：EMA 的学习率 `hist_blend_beta=0.08` 看着很小，但如果 tracker 被"勉强过门的近似目标"吸住几十帧，模板还是会被慢慢带偏。有这条门，模板只跟随高质量匹配学习。

### 4.3 LOST 回钩时"硬替换"，不做 EMA

`_step_lost()` 调 `_apply_update(... blend_box=False)`：LOST 期间 box 是按速度外推的、很可能已经飘出去几十像素，此时如果还用 EMA `0.7*det + 0.3*old`，就会把那 30% 的漂移保留进新状态。硬替换是"彻底忘掉 LOST 期间的位置历史"。

---

## 5. 完整参数表

> 字段顺序与 `AssocParams` dataclass 完全一致。**默认值取自代码**，修改默认值时请同步更新本表 + launch 文件的 `<arg default>`。

### 直方图（Histogram）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `hist_h_bins` | 16 | H 通道 bin 数 | 通常 16，增大反而对光照变化更敏感 |
| `hist_s_bins` | 16 | S 通道 bin 数 | 同上 |
| `hist_inner_ratio` | 0.7 | 计算直方图时的内缩比例 | 目标框紧的可到 0.8；松框宜调到 0.6，避免背景污染模板 |
| `s_min` | 20 | 饱和度下限（mask 掉近灰像素） | 灰白目标（无人机）可降到 10，否则直方图几乎全被 mask 掉 |
| `v_min` | 20 | 亮度下限（mask 近黑） | 夜景降到 5 |
| `v_max` | 240 | 亮度上限（mask 近白） | 雪地/强曝光场景降到 220 |

### 硬门（Gating）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `gate_dist_ratio` | 2.5 | 距离门 = 对角线 × 该倍数 | 目标剧烈机动时可 3.0；静态目标 2.0 更稳 |
| `gate_dist_abs_min` | 60.0 | 距离门像素绝对下限 | 小目标（像素 <20）下非常重要；不动容易"目标停了 tracker 也跟丢" |
| `gate_area_ratio_min` | 0.3 | 新框面积 / 旧框 下限 | 目标快速变小（拉远镜）时降到 0.2 |
| `gate_area_ratio_max` | 3.5 | 新框面积 / 旧框 上限 | 目标快速变大（拉近镜）时升到 5.0 |
| `gate_hist_dist` | **0.85** | Bhattacharyya 距离上限 | **2026-04-21 由 0.7→0.85**（扫参结论）。目标色相稳定时可回到 0.5~0.7；雾霾 / 低对比度场景保持 0.85 |

### 加权成本（Weighted cost）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `w_dist` | 0.5 | 距离项权重 | 降低 → 更依赖外观；升高 → 更信任"离得近就是它" |
| `w_area` | 0.2 | 面积项权重 | 目标尺寸变化慢的场景可调小到 0.1 |
| `w_hist` | 0.3 | 直方图项权重 | 色相容易变的场景（光照突变）调小到 0.15，同时把差值加到 w_dist |

改 `w_hist` 时建议同时改 `w_dist` 保持 `w_dist+w_area+w_hist ≈ 1.0`，否则 `total` 量级会偏移，`hist_update_cost_th` 也要跟着调。

### 模板更新（Template update）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `box_blend_alpha` | 0.7 | box EMA：`new = a*det + (1-a)*old` | 1.0 = 每帧硬跟随 YOLO；0.5 更稳但滞后 |
| `hist_blend_beta` | 0.08 | 直方图 EMA 学习率 | 很小；改 >0.3 模板几乎立刻被污染 |
| `hist_update_cost_th` | 0.35 | 只有 cost ≤ 该值才更新直方图 | 调低会更保守（模板更稳但遇到光变容易失配） |

### 状态机（State machine）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `init_confirm_frames` | 4 | INIT→TRACKING 所需连续命中次数 | 2：锁得快但容易被幻影锁住；4：稳但慢 0.2s 左右 |
| `max_missed_tracking` | 5 | TRACKING→LOST 连续 miss 阈值 | 检测经常抖可升到 8；追求快速识别丢失可降到 3 |
| `max_lost_frames` | 40 | LOST→reset 超时 | ~40 帧即 ~1.3s @ 30fps；太大会把新目标锁进旧身份 |
| `lost_gate_inflate` | 1.8 | LOST 状态下三条门放宽倍数 | 太大会吸错目标；1.5~2.0 是安全区 |
| `miss_retry_inflate` | **1.6** | TRACKING 严格门全拒时的软重试倍率 | **2026-04-21 由 1.4→1.6**（扫参结论）。1.0 = 禁用重试 |

### 初始挑选（Init selection）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `init_strategy` | `"confidence"` | INIT 阶段挑候选的策略 | `"center"`：更适合"目标一定在画面中心"的瞄准场景 |
| `init_conf_threshold` | 0.5 | INIT 阶段单独的置信度阈值 | 设为 0 可关闭此限制；雾霾场景 0.3~0.4 在锁定速度和误锁风险之间折中 |

### 运动模型（Motion model）

| 参数 | 默认 | 作用 | 调参建议 |
|---|---|---|---|
| `use_velocity` | True | 是否用常速度模型预测关联中心 | 静态目标可 False，减少速度估计噪声 |
| `velocity_lr` | 0.7 | 速度 EMA 学习率 | 越大对新位移越敏感，但也更容易被单帧大位移带偏 |

---

## 6. 典型调参配方（Presets）

实战中常需要的几个预设（直接作为 `AssocParams(**preset)` 参数传入）：

### 预设 A：雾霾 / 低对比度（当前默认）

```python
{
    "gate_hist_dist": 0.85,
    "miss_retry_inflate": 1.6,
    "init_conf_threshold": 0.5,
    "init_confirm_frames": 4,
}
```

稳健优先，允许锁慢 0.1~0.2s，换来 miss 帧数≈0。

### 预设 B：瞄准场景"先锁上再说"

```python
{
    "init_conf_threshold": 0.3,
    "init_confirm_frames": 2,
    "init_strategy": "center",
}
```

锁定速度 2x，但可能被短暂幻影 / 图像中心附近的云雾锁住。

### 预设 C：色相不可靠（强逆光、过曝、目标近灰色）

```python
{
    "w_hist": 0.1,
    "w_dist": 0.7,
    "w_area": 0.2,
    "gate_hist_dist": 1.0,      # 几乎等于关掉直方图门
    "hist_update_cost_th": 0.1,  # 只在非常可信时才更新模板
}
```

主要靠位置 + 面积关联；直方图仅作兜底。

---

## 7. 参数调优工作流

1. **先用默认值跑一遍** `test_video_640.py --video xxx.mp4 --log-miss`，看屏幕输出里 `miss_runs` / `first_tracking_frame` / `first_lost_frame` 三个数。
2. 如果 `first_tracking_frame` 太大（锁得慢）—— 动 **A 组**：`init_conf_threshold` / `init_confirm_frames`。
3. 如果 `miss_runs` 或 `miss_frames` 大（TRACKING 里经常 miss）—— 动 **B 组**：`max_missed_tracking` / `miss_retry_inflate`。
4. 如果看视频发现目标明明在检测里但 tracker 没选它 —— 动 **C 组**：`gate_hist_dist` / `w_hist`（门可能太严）。
5. 不要一次动多组参数；每组独立扫参后再做组合验证。
6. 多切片批量扫用 `scripts/sweep_params.py`（见 [`test_and_sweep.md`](./test_and_sweep.md)）。

---

## 8. 已知局限

- **只跟一个目标**。YOLO 每帧给多框也不会同时跟；只选最符合"上一帧模板"的那条。如果要多目标需要上层开多个 AssocTracker 实例并做身份分配。
- **强依赖 YOLO 召回**。YOLO 连续几帧没检测到，tracker 只能靠速度外推（coast），超过 `max_missed_tracking` 就进 LOST。
- **直方图对形变敏感度低、对色相变化敏感度高**。相同颜色不同形状的物体容易换锁；同一物体经过高光/阴影交替容易短暂失配。
- **常速度模型**。目标强加速 / 拐弯时 `_associate()` 的中心预测会有偏差，靠 `gate_dist_abs_min` 兜底；如果拐得太猛需要把 `gate_dist_ratio` 调大。

---

## 9. 相关文件

| 文件 | 作用 |
|---|---|
| `scripts/assoc_tracker_core.py` | 本文档对应的算法实现（`AssocParams` / `AssocTracker`） |
| `scripts/assoc_tracker_node.py` | 把本算法封进 ROS 节点，见 [`assoc_tracker_node.md`](./assoc_tracker_node.md) |
| `scripts/test_video.py`, `scripts/test_video_640.py` | 离线跑视频验证效果 |
| `scripts/sweep_params.py` | 多切片批量扫参工具 |
| `tools/offline_benchmark.py` | FPS 基准工具（没有 ROS 依赖） |
| `tools/scan_detections.py` | 扫视频找"有目标"的连续段落，方便截切片 |
