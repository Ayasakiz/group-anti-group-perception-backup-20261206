# 多目标关联跟踪 C++ 实现（fused_multi_assoc_tracker）

把 `scripts/multi_assoc_tracker_core.py` 的多目标关联跟踪移植为 C++，
通过可选的 pybind11 扩展 `multi_assoc_tracker_cpp` 接入现有 ROS 节点。
**启动方式不变**：仍是 `roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch`，
仍用原来的 `multi_tracker_backend` 参数切换后端，未构建扩展时自动回退 Python。

## 1. 新增 / 修改的文件

| 文件 | 类型 | 说明 |
|---|---|---|
| `include/assoc_tracker_dual/multi_assoc_tracker.hpp` | 新增 | `MultiAssocParams` / `MultiTrack` / `TrackCandidate` / `MultiAssocTracker` / `IffAccumulator` |
| `src/multi_assoc_tracker.cpp` | 新增 | 关联、状态机、候选池、Hungarian、直方图与 IFF |
| `src/multi_assoc_tracker_py.cpp` | 新增 | pybind11 绑定，接口对齐 Python 版 |
| `CMakeLists.txt` | 修改 | 可选构建 `multi_assoc_tracker_cpp`，与 `assoc_tracker_cpp` 同一条件 |
| `scripts/fused_multi_assoc_tracker_node.py` | 修改 | `multi_tracker_backend` 支持 `cpp` / `auto`，失败自动回退 |
| `launch/fused_multi_assoc_tracker.launch` | 修改 | `multi_tracker_backend` 默认值改为 `cpp`（参数名、文件、启动命令不变） |
| `scripts/multi_tracker_parity.py` | 新增 | Python ↔ C++ 逐帧对拍脚本 |

## 2. 接入方式（不改启动流程）

```bash
# 与原来完全相同的命令；扩展已构建时走 C++
roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch

# 需要时仍可显式指定后端
roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch multi_tracker_backend:=cpp
roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch multi_tracker_backend:=assoc
roslaunch assoc_tracker_dual fused_multi_assoc_tracker.launch multi_tracker_backend:=bytetrack
```

节点逻辑：

1. `multi_tracker_backend=bytetrack` → ByteTrack 适配器（行为不变）；
2. `cpp` 或 `auto` 且扩展可导入 → C++ 多目标跟踪；
3. 其余情况（含扩展未构建、导入失败、构造异常）→ Python `MultiAssocTracker`，日志给出原因。

`assoc_ir_multi_tracker.launch`、`offline_test.launch` 仍把该参数透传给同一节点，
默认值未改动，需要时用 `multi_tracker_backend:=cpp` 即可。

## 3. 接口兼容性

节点侧代码无需改动即可使用，因为绑定暴露了 Python 版本的全部访问点：

| 访问点 | C++ 绑定 |
|---|---|
| `tracker.step(bgr, dets, image_center=...)` | 同签名，返回快照列表 |
| `tracker.reset()` / `tracker.counts()` | 同 |
| `tracker.snapshot(selected_track_id=0)` | 返回字典列表，键与 Python 一致（`id/state/state_name/box/confidence/cls/iff_cls/iff_conf/age/hits/tracked_frames/missed_streak/lost_frames/last_match_idx/last_cost/selected`） |
| `tracker.track_by_id(id)` / `tracker.tracks` | 返回 `MultiTrack` 副本（无则 `None` / 空列表） |
| `track.state` | 返回 `assoc_tracker_core.TrackerState` 枚举，可直接 `== TrackerState.TRACKING`、`.name` |
| `track.current_box_xywh()` / `track.box` | 元组或 `None` |
| `track.hist` / `track.velocity` | numpy 数组（直方图为 None 时返回 `None`） |
| `track.confidence/cls/hits/consecutive_hits/tracked_frames/missed_streak/lost_frames/last_match_idx/last_cost/last_step_hit/last_inflate/age` | 只读属性 |
| `track.iff` | `IffAccumulator`，含 `vote()/temporal_cls()/confidence()/merge()/observe()/reset()`，并暴露 `_ours/_baji/_total/_last` 以兼容 Python 侧 `IffAccumulator.merge(track_iff)` |

参数通过 `vars(self.params)` 传入，53 个字段全部读取。

## 4. 构建

catkin 下与单目标模块使用同一套可选条件（pybind11 + Python 开发头 + OpenCV）：

```bash
catkin build assoc_tracker_dual    # 或 catkin_make
```

未满足条件时 CMake 打印
`multi_assoc_tracker_cpp disabled: ...`，节点自动回退到 Python。

脱离 catkin 的独立编译（本机验证用）：

```bash
cd src/assoc_tracker_dual
g++ -O2 -shared -fPIC -std=c++14 -I include \
    $(pkg-config --cflags opencv4) $(python3-config --includes) \
    src/assoc_tracker.cpp src/multi_assoc_tracker.cpp src/multi_assoc_tracker_py.cpp \
    -o multi_assoc_tracker_cpp$(python3-config --extension-suffix) \
    $(pkg-config --libs opencv4)
```

## 5. 验证：Python ↔ C++ 逐帧对拍

同一段视频、同一份 YOLO 检测记录，两个实现逐帧比对轨迹 id、状态和框：

| 视频 | 帧数 | id 集合差异帧 | 状态差异帧 | 框平均误差 | 框最大误差 | Python 每帧 | C++ 每帧 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 9.mp4 | 1241 | 0 | 0 | 0.000000 px | 0.000000 px | 6.309 ms | 0.090 ms |
| 30.mp4 | 4666 | 0 | 0 | 0.000000 px | 0.000000 px | 0.488 ms | 0.049 ms |
| 18.mp4 | 300 | 0 | 0 | 0.000000 px | 0.000000 px | 1.371 ms | 0.134 ms |

复现：

```bash
python3 src/assoc_tracker_dual/scripts/multi_tracker_parity.py \
  --video vds/18.mp4 --detections output/autotrack/detections/18.json
```

补充单测：关联求解器与 Python 精确解在 400 组随机矩阵（1–14 阶、35% 无穷项）上
**解集合与总代价完全一致**。

### 5.1 按 launch 参数复刻的全量对比

上表使用 `MultiAssocParams()` 结构体默认值。另用 `fused_multi_assoc_tracker.launch`
的 arg 默认值（8 项与结构体默认不同：`box_blend_alpha=0.65`、`init_window_size=8`、
`init_required_hits=4`、`tracking_switch_confirm_frames=10`、
`tracking_switch_dist_abs_min=30`、`tracking_far_candidate_enable=false`、
`tracking_far_candidate_conf_min=0.5`、`use_velocity=false`）跑完 8 段视频全时长：

| 指标 | 结果 |
|---|---|
| 总帧数 | 19,351 |
| id 集合差异帧 | **0** |
| 状态差异帧 | **0** |
| 框最大误差 | 0.000122 px（float32 精度） |
| Python 平均 | 3.531 ms/帧 |
| C++ 平均 | 0.180 ms/帧 |
| 加速 | **19.6×** |

逐视频速度与跟踪规模、对比视频位置见 `output/tune_compare_multi/README.md`，
复现脚本为 `tmp/multi_launch_compare.py`。

## 6. 语义说明与已知差异

1. **取整方式**：Python 直方图 ROI 用 `int(round(...))`（银行家舍入，.5 取偶），
   C++ 用 `std::nearbyint` 匹配；这是最初对拍失败的根因——
   `std::lround`（.5 远离零）会让十几像素的小目标 ROI 偏移 1 像素，进而改变直方图与关联代价。
   单目标 `assoc_tracker.cpp` 仍使用 `lround`，本次未改动（其既有验证结果不受影响），
   若后续要求两个后端逐位一致，可一并改为 `nearbyint`。
2. **关联求解器**：Python 依赖 SciPy 的 `linear_sum_assignment`，无 SciPy 时用精确穷举；
   C++ 内置 Hungarian（势函数增广路），目标函数相同（先最大化可行匹配数，再最小化总代价）。
   本机 WSL 无 SciPy，因此对拍基准是 Python 的精确穷举；400 组随机矩阵验证两者解一致。
   目标机上 SciPy 存在时，理论上只在代价完全相等时可能出现不同的最优配对。
3. **参数语义**：每条轨迹持有参数副本而非共享引用。节点运行期不修改参数，行为一致；
   若未来支持热更新参数，需要改为共享或重建轨迹。
4. **返回副本**：`tracks` / `track_by_id` 返回轨迹副本，避免 C++ 向量扩容导致的悬垂引用；
   节点只读取属性，行为无差异。
5. **诊断接口**：`tracker._debug_candidates()` 返回候选池，仅供离线对拍排查，节点不使用。

## 7. 未覆盖范围

- 本机没有 ROS1 环境，未执行完整 `roslaunch` 回放；验证基于同一帧序列的离线对拍。
- `bytetrack` 后端未受影响，也未改动。
- 多目标跟踪的 `iff` 旁路统计已移植（计数衰减与 Python 一致），但范围内的 IFF 判定逻辑
  （`_iff_ours_locked` 等）仍在 Python 节点侧，作用对象是轨迹属性，未改变。
