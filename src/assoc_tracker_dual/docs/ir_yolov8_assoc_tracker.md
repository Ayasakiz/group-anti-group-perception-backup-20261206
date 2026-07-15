# Infrared YOLOv8 Association Tracker

本文档说明如何复用 `assoc_tracker_dual` 的关联跟踪器，加载红外数据集训练得到的
YOLOv8/Ultralytics 模型：

- 权重：`/home/ubuntu/catkin_ws/src/ir_tracker/best.pt`
- 自定义 Ultralytics 源码：`/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics`
- 启动文件：`assoc_tracker_dual/launch/assoc_ir_tracker.launch`

## 1. 总体方案

红外版本不重写 tracker。系统仍然使用 `AssocTracker` 做单目标关联跟踪：

```text
infrared image topic
    -> fused_assoc_tracker_node.py
        -> custom Ultralytics YOLOv8 best.pt
        -> AssocTracker.step()
        -> tracking_rect / target_error / result_image
```

`AssocTracker` 的输入是每帧检测框和图像，不绑定可见光模型。因此红外接入只需要解决
YOLO 模型加载和 launch 参数，不需要复制一份跟踪算法。

## 2. 原系统影响边界

不能口头承诺“绝对零风险”，但本次实现按最小影响面处理，目标是让原有启动文件和原有
YOLO 后端的默认行为保持不变。具体边界如下：

- 没有修改 `AssocTracker` 跟踪算法核心，也没有改动 tracker 参数默认值所在的核心 dataclass。
- 没有修改已有 `assoc_single_tracker.launch`、`assoc_single_tracker_two_stage.launch`、
  `assoc_dual_tracker_fused.launch`。
- 新增的红外参数 `ultralytics_root` 默认是空字符串；只有新 launch 或用户显式传参时生效。
- YOLOv5 / YOLOv5-TPH 路径仍走原来的 `_load_yolov5_modules()` 分支，没有进入
  `yolo_runtime.factory.create_detector()`。
- YOLOv6 路径仍走原 YOLOv6 backend。`factory.py` 只是在进入 YOLOv6 backend 前丢弃
  新增的 `ultralytics_root` 参数，避免新增参数破坏 YOLOv6 构造函数。
- YOLOv10 路径仍走同一个 Ultralytics backend；在不传 `ultralytics_root` 时仍默认使用
  `$(find yolov10_ros)/src/ultralytics`。
- 自定义红外 Ultralytics 源码和 `MultiScaleDeformableAttention` 扩展路径只在
  `UltralyticsPtBackend` 初始化时加入 `sys.path`，且需要显式使用 `yolov8_ir` 或显式传
  `ultralytics_root` 才会指向红外源码。

因此，按现有 launch 启动原系统时，不会加载红外权重，不会使用红外 launch 里的 tracker
参数，也不会切到 `/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics`。

### 2.1 仍需注意的共享点

有两类变化属于共享代码层面的兼容性扩展：

- `UltralyticsPtBackend` 多了 `ultralytics_root` 处理逻辑。对原 YOLOv10，如果该参数为空，
  fallback 路径保持原来的 `yolov10_ros/src/ultralytics`。
- 为了避免同一进程里先后加载不同 Ultralytics 源码树时串包，backend 会在目标源码树不同时
  清理 `sys.modules` 中已加载的 `ultralytics.*`。原有单模型/单后端启动不受影响；如果未来在
  同一个 Python 进程里同时混用两个不同 Ultralytics 源码树，需要单独压测。

## 3. 文件级改动清单

### 3.1 新增文件

`launch/assoc_ir_tracker.launch`

- 新增红外单路启动入口。
- 默认 `yolo_pkg:=yolov8_ir`。
- 默认 `yolo_weights:=/home/ubuntu/catkin_ws/src/ir_tracker/best.pt`。
- 默认 `ultralytics_root:=/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics`。
- 默认 `yolo_device:=0`，因为该红外模型的 `Wav_FPN` cross attention 前向要求 CUDA。
- 红外 launch 独立设置了更宽松的 HSV 直方图参数：`hist_s_min=0`、`hist_v_min=0`、
  `hist_v_max=255`。这些只作用于 `assoc_ir_tracker.launch`，不会改变其它 launch。

`docs/ir_yolov8_assoc_tracker.md`

- 本说明文档。
- 记录架构、启动命令、参数、依赖、验证结果、常见问题和本节改动清单。

### 3.2 修改文件

`scripts/yolo_runtime/common.py`

- 在 `normalize_backend()` 中增加别名：
  `yolov8_ir`、`ir_yolov8`、`ultralytics`、`yolov8_ros`、`yolo8`、`v8` -> `yolov8`。
- 同时补齐 `yolov6_ros` -> `yolov6`、`yolov10_ros` -> `yolov10`，用于 runtime factory
  的统一规范化。
- 不改变已有 YOLOv5/YOLOv6/YOLOv10 backend 的推理实现。

`scripts/yolo_runtime/factory.py`

- `backend in ("yolov8", "yolov10")` 时走 `UltralyticsPtBackend`。
- YOLOv6 分支进入原 backend 前 `kwargs.pop("ultralytics_root", None)`，防止新增参数影响
  原 YOLOv6 构造函数。

`scripts/yolo_runtime/ultralytics_pt_backend.py`

- 新增构造参数 `ultralytics_root`，默认空字符串。
- `ultralytics_root` 为空时，仍默认使用原路径：
  `Path(rospkg.RosPack().get_path("yolov10_ros")) / "src" / "ultralytics"`。
- `ultralytics_root` 非空时，允许传 `ultralytics` 包目录或父目录，并自动规范成父目录。
- 新增 `_clear_loaded_ultralytics()`，防止不同 Ultralytics 源码树在同一进程里被 Python
  模块缓存混用。
- 新增 `_add_custom_extension_paths()`，自动加入红外模型需要的
  `model_WaveAdapter/ops` 和 `ops/build/lib.*`，使
  `MultiScaleDeformableAttention` 能被导入。
- `infer()` 的输入输出格式未改，仍返回 `Nx6` 的 `xyxy, conf, cls` numpy 数组。

`scripts/integrated_two_stage_detector_node.py`

- `_backend_from_yolo_pkg()` 增加 `yolov8` / `yolov8_ir` 等别名。
- `EmbeddedYolo.__init__()` 增加可选参数 `ultralytics_root=""`。
- 非 YOLOv5 backend 创建时，把 `ultralytics_root` 透传给 runtime factory。
- integrated two-stage 节点公共参数字典中读取 `~ultralytics_root`，用于后续兼容红外
  Ultralytics 后端。

`scripts/fused_assoc_tracker_node.py`

- 读取 ROS 参数 `~ultralytics_root`，默认 `""`。
- 加载 `EmbeddedYolo` 时透传该参数。
- 其它 tracker、发布话题、状态机和目标误差逻辑未改。

`scripts/embedded_yolo_detector_node.py`

- 独立 detector 节点加载 `EmbeddedYolo` 时透传 `~ultralytics_root`。
- 仅用于保持 detector 节点和 fused 节点参数一致；默认空字符串不会改变原 detector 行为。

## 4. 已增加的代码入口

### 4.1 YOLO 后端别名

现在 `yolov8_ir`、`ir_yolov8`、`ultralytics` 都会映射到 Ultralytics `.pt`
后端。保留原有 `yolov5_ros`、`yolov5_tph_ros`、`yolov6_ros`、`yolov10_ros`
用法。

### 4.2 `ultralytics_root` 参数

Ultralytics 后端新增 ROS 参数：

```xml
<param name="ultralytics_root"
       value="/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics" />
```

该参数可以写 `ultralytics` 包目录，也可以写它的父目录：

- `/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics`
- `/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github`

代码会自动规范成 Python 应该加入 `sys.path` 的父目录。

### 4.3 专用 launch

新增：

```text
/home/ubuntu/catkin_ws/src/assoc_tracker_dual/launch/assoc_ir_tracker.launch
```

默认加载：

```xml
<arg name="yolo_pkg" default="yolov8_ir" />
<arg name="yolo_weights" default="/home/ubuntu/catkin_ws/src/ir_tracker/best.pt" />
<arg name="ultralytics_root"
     default="/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics" />
<arg name="yolo_data"
     default="/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/yaml/irstd1k_local.yaml" />
```

`irstd1k_local.yaml` 当前内容是单类：

```yaml
nc: 1
names: ["target"]
```

## 5. 启动方式

先 source 工作空间：

```bash
source /home/ubuntu/catkin_ws/devel/setup.bash
```

默认短焦/默认相机话题启动：

```bash
roslaunch assoc_tracker_dual assoc_ir_tracker.launch
```

指定红外图像话题：

```bash
roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
  image_topic:=/your/ir/image_raw
```

使用长焦命名空间：

```bash
roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
  single_camera:=long \
  image_topic:=/your/ir/image_raw
```

不启用 `camera_manager`，直接输出 `/gimbal/target_error`：

```bash
roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
  use_manager:=false \
  image_topic:=/your/ir/image_raw
```

## 6. 主要话题

默认 `single_camera:=short` 时：

- 跟踪框：`/tracker_short/tracking_rect`
- 内部误差：`/tracker_short/target_error_internal`
- 结果图：`/tracker_short/result_image`
- 单路 tracker enable：`/tracker_short/enable`
- 单路 detector enable：`/tracker_short/detector_enable`

默认启用 `camera_manager` 时，对外控制/状态仍沿用已有接口：

- 总 tracking enable：`/control/tracking_enable`
- 总 detection enable：`/control/detection_enable`
- 对外云台误差：`/gimbal/target_error`
- 目标状态：`/control/target_state`
- 当前路线：`/control/active_camera_type`

## 7. 关键参数

### 7.1 模型和推理

- `yolo_weights`：红外权重路径，默认 `/home/ubuntu/catkin_ws/src/ir_tracker/best.pt`
- `ultralytics_root`：红外模型对应的自定义 Ultralytics 源码
- `yolo_data`：类别名配置，用于显示和 fallback names
- `yolo_conf`：检测置信度阈值，默认 `0.25`
- `yolo_iou`：NMS IoU 阈值，默认 `0.45`
- `yolo_infer_w` / `yolo_infer_h`：推理输入尺寸，默认 `640x640`
- `yolo_device`：`0` 使用 `cuda:0`，也可设 `cpu`
- `yolo_half`：默认 `false`；确认模型和设备支持后可试 `true`
- `yolo_classes`：默认空字符串，表示不过滤类别；单类模型通常不用改

### 7.2 红外图像外观直方图

红外图像经常饱和度低，原可见光 HSV 筛选可能过严。因此红外 launch 默认：

```xml
<arg name="hist_s_min" default="0" />
<arg name="hist_v_min" default="0" />
<arg name="hist_v_max" default="255" />
```

如果现场发现目标容易被相似热源带跑，可以再调：

- `gate_hist_dist`：调小会更严格，调大更容易重新关联
- `w_hist`：降低会让关联更依赖距离/面积，升高会更依赖外观
- `hist_update_cost_th`：调小可减少模板被错误目标污染

### 7.3 初始化和丢失恢复

- `init_conf_threshold`：初始化候选最低置信度，默认 `0.5`
- `init_required_hits`：初始化窗口内需要命中的次数，默认 `10`
- `max_missed_tracking`：TRACKING 状态下连续 miss 后进入 LOST 的帧数
- `max_lost_frames`：LOST 状态保留多久
- `lost_gate_inflate`：LOST 期间重新找回时的门限放大倍数
- `miss_retry_inflate`：TRACKING miss 后二次扩大门限重试的倍数

红外模型如果偶尔漏检，可优先调大 `max_missed_tracking` 或 `miss_retry_inflate`。
如果误检较多，优先提高 `yolo_conf` 或 `init_conf_threshold`。

### 7.4 当前推荐参数

根据 `/home/ubuntu/catkin_ws/src/ir_tracker` 下 4 段原始屏幕录制视频调参：

- `屏幕录制 2026-06-14 202031.mp4`：前 1500 帧
- `屏幕录制 2026-06-14 202319.mp4`：全量 998 帧
- `屏幕录制 2026-06-14 203744.mp4`：前 1500 帧
- `屏幕录制 2026-06-14 205038.mp4`：前 1500 帧

先对每段视频生成 YOLO 检测缓存，再重放 tracker 做参数比较。结果记录在：

```text
/home/ubuntu/catkin_ws/src/ir_tracker/ir_assoc_param_sweep_summary.txt
```

当前 `assoc_ir_tracker.launch` 默认使用综合最优的 `tolerant_miss8`：

```xml
<arg name="init_conf_threshold" default="0.3" />
<arg name="init_required_hits" default="5" />
<arg name="max_missed_tracking" default="8" />
<arg name="max_lost_frames" default="60" />
<arg name="lost_gate_inflate" default="2.2" />
<arg name="miss_retry_inflate" default="2.0" />
<arg name="gate_dist_ratio" default="3.0" />
<arg name="gate_hist_dist" default="0.90" />
<arg name="w_dist" default="0.55" />
<arg name="w_area" default="0.20" />
<arg name="w_hist" default="0.25" />
```

sweep 统计：

```text
tolerant_miss8 score=3338.3 track_ratio=0.790 tracking=4345 init=574 lost=579 lost_switches=20
```

与 `init_conf_threshold=0.3, init_required_hits=5` 的基础版相比，`tolerant_miss8`
通过更宽松的 miss/reacquire 门限提升了总体 tracking 帧数，并减少了部分视频中的
INIT 停留。它的取舍是 LOST 状态保留更久、重捕门更宽，因此多热源干扰场景下仍要看
标注视频确认是否出现错误吸附。

## 8. 依赖检查

当前 `best.pt` 是 Ultralytics `8.3.92` 训练权重，模型结构里包含自定义模块：

- `Wav_FPN`
- `diff_cross_attns`
- `MSDeformAttnConvOffset2`

这些模块来自：

```text
/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics
```

加载模型还需要 Python 依赖。本机已用当前 `python3` 的用户环境安装：

```text
pytorch_wavelets
PyWavelets
```

如果其它机器或其它 Python 环境启动时报：

```text
ModuleNotFoundError: No module named 'pytorch_wavelets'
ModuleNotFoundError: No module named 'pywt'
```

需要在 ROS 节点使用的 Python 环境中安装：

```bash
python3 -m pip install --user pytorch_wavelets PyWavelets
```

模型还依赖自定义 CUDA/CPP 扩展：

```text
MultiScaleDeformableAttention
```

仓库里已有 aarch64/Python 3.8 编译产物：

```text
/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics/nn/modules/model_WaveAdapter/ops/build/lib.linux-aarch64-cpython-38/MultiScaleDeformableAttention.cpython-38-aarch64-linux-gnu.so
```

`ultralytics_pt_backend.py` 会自动把 `ops/` 和 `ops/build/lib.*` 加入 `sys.path`。
如果换机器、换 Python 版本或换 PyTorch/CUDA 版本，需要到该目录重新编译：

```bash
cd /home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics/nn/modules/model_WaveAdapter/ops
sh make.sh
```

安装和扩展路径确认后，建议先做最小加载检查：

```bash
python3 - <<'PY'
import cv2
import sys
sys.path.insert(0, "/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github")
from ultralytics import YOLO
model = YOLO("/home/ubuntu/catkin_ws/src/ir_tracker/best.pt")
print("loaded", model.names)
PY
```

做一次真实前向需要 CUDA；该模型的 `Wav_FPN` cross attention 不支持 CPU 前向：

```bash
python3 - <<'PY'
import cv2
import numpy as np
import sys
sys.path.insert(0, "/home/ubuntu/catkin_ws/src/assoc_tracker_dual/scripts")
from yolo_runtime.factory import create_detector, runtime_modules
from yolo_runtime.common import select_device

model = create_detector(
    yolo_backend="yolov8_ir",
    name="ir-test",
    modules=runtime_modules("yolov8_ir"),
    weights="/home/ubuntu/catkin_ws/src/ir_tracker/best.pt",
    data="/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/yaml/irstd1k_local.yaml",
    device=select_device("0"),
    dnn=False,
    half=False,
    inference_size_h=640,
    inference_size_w=640,
    conf_thres=0.25,
    iou_thres=0.45,
    agnostic_nms=True,
    max_det=100,
    classes="",
    letterbox_auto=False,
    ultralytics_root="/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics",
)
det = model.infer(np.zeros((640, 640, 3), dtype=np.uint8))
print(model._backend_name(), model.names, det.shape)
PY
```

当前本机检查结果：

```text
backend ultralytics-pt root /home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github names {0: 'uav'} det_shape (0, 6)
```

权重里自带类别名 `{0: 'uav'}`，会优先于 `yolo_data` 中的 `target`，不影响单目标跟踪。

注意：在 Jetson/aarch64 环境中，如果先导入 Ultralytics 再导入 OpenCV，可能遇到：

```text
ImportError: libGLdispatch.so.0: cannot allocate memory in static TLS block
```

`fused_assoc_tracker_node.py` 本身会先 `import cv2` 再加载 Ultralytics，一般能避开该问题。
手工测试时也建议先 `import cv2`。

## 9. 常见问题

### 9.1 权重加载找不到自定义层

现象可能是：

```text
AttributeError / ModuleNotFoundError: ultralytics.nn.modules.Wav_FPN
```

检查：

```bash
ls /home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics/nn/modules/Wav_FPN.py
```

并确认 launch 中：

```bash
ultralytics_root:=/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics
```

### 9.2 启动后没有检测

先确认图像话题存在：

```bash
rostopic hz /your/ir/image_raw
```

再打开检测日志：

```bash
roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
  image_topic:=/your/ir/image_raw \
  yolo_log_detections:=true \
  yolo_log_detection_every_n:=1
```

如果有推理但无框，尝试降低：

```bash
yolo_conf:=0.15
```

### 9.3 有检测但不进入稳定跟踪

先降低初始化要求：

```bash
init_conf_threshold:=0.3 init_required_hits:=5
```

如果目标移动快或检测跳动大，尝试：

```bash
gate_dist_ratio:=3.5 miss_retry_inflate:=2.0
```

### 9.4 跟踪框停在旧位置

确认检测节点关闭或无检测时是否仍在推进。当前 fused 单进程节点每帧都会推进 tracker，
不像外部 detection topic 模式那样依赖空 `BoundingBoxes` 消息，因此通常不会卡在旧框。
如果不想发布 LOST 状态旧框：

```bash
publish_lost_box:=false
```

## 10. 与原 `assoc_single_tracker.launch` 的关系

`assoc_ir_tracker.launch` 基本复用了原单路融合链路，只是默认换成红外模型相关参数：

- `yolo_pkg:=yolov8_ir`
- `yolo_weights:=/home/ubuntu/catkin_ws/src/ir_tracker/best.pt`
- `ultralytics_root:=/home/ubuntu/catkin_ws/src/IR_install/yolov8_mdn_github/ultralytics`
- 红外更宽松的 HSV 直方图筛选参数
- 默认开启 `publish_result_image`
- 默认关闭 H264 RTP 推流

如果后续要做双路红外/可见光融合，可以继续复用同一个 `fused_assoc_tracker_node.py`，
给不同 route 配不同 `weights`、`image_topic`、`ultralytics_root` 即可。

## 11. 建议验证流程

1. 确认依赖和模型能加载。
2. 确认红外图像话题频率正常。
3. 用 `publish_result_image:=true` 看 `/tracker_short/result_image`。
4. 打开检测日志确认 YOLO 输出框数量和置信度。
5. 再调 tracker 初始化、miss 和 histogram 参数。
6. 最后接入云台控制链路。

推荐第一轮命令：

```bash
roslaunch assoc_tracker_dual assoc_ir_tracker.launch \
  image_topic:=/your/ir/image_raw \
  yolo_log_model_config:=true \
  yolo_log_detections:=true \
  yolo_log_detection_every_n:=10 \
  publish_result_image:=true
```
