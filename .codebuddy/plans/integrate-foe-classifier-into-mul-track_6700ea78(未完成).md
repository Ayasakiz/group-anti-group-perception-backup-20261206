---
name: integrate-foe-classifier-into-mul-track
overview: 在 mul_track 的多目标跟踪流程中集成已有的 DroneClassifier 决策树分类器，在检测结果进入跟踪器之前对每个检测框进行敌我分类，过滤掉"ours"（我方）检测框，只保留"baji"（敌方）检测框参与后续跟踪。
todos:
  - id: create-classifier-filter
    content: 创建 classifier_filter.py 模块，实现 ClassifierFilter 类（惰性加载模型、精确裁剪 crop、决策树分类过滤）
    status: pending
  - id: integrate-tracker-node
    content: 在 multi_assoc_tracker_node.py 的 _process_frame 中集成分类过滤逻辑，新增 ROS 参数并插入过滤调用
    status: pending
    dependencies:
      - create-classifier-filter
  - id: update-launch-file
    content: 在 multi_assoc_tracker.launch 中新增 classifier_enable、classifier_model_path、classifier_conf_threshold 参数
    status: pending
    dependencies:
      - integrate-tracker-node
  - id: enhance-visualization
    content: 在结果图像渲染中标注分类结果，区分敌方/我方检测框
    status: pending
    dependencies:
      - integrate-tracker-node
  - id: test-verification
    content: 编写单元测试验证分类过滤逻辑，确保边界情况和异常处理正确
    status: pending
    dependencies:
      - create-classifier-filter
      - integrate-tracker-node
---

## 用户需求

在 `/home/ubuntu/catkin_ws/src/mul_track` 的 YOLO 检测之后、多目标关联跟踪之前，集成已有的决策树分类器进行敌我识别：

- 从原始图像中按检测框精确裁剪 crop（不扩充边界）
- 将 crop 送入决策树分类，区分"baji"（敌方）和"ours"（我方）
- 过滤掉分类为"baji"的检测框
- 仅保留"ours"（己方）检测框参与后续多目标关联跟踪、目标选择、结果发布等流程

## 产品概述

为现有无人机多目标跟踪系统增加敌我分类过滤能力，提高目标选择的准确性，避免误将我机作为跟踪目标。

## 核心功能

- 可配置开关（默认关闭，向后兼容），支持通过 ROS 参数启用/禁用分类过滤
- 检测后自动裁剪检测框区域（无 padding），调用决策树模型进行二分类
- 自动过滤"baji"（敌方）检测框，仅将"ours"（己方）框传入后续跟踪管线
- 分类仅做过滤，不修改任何可视化输出
- 所有尺寸的检测框均参与分类，不按尺寸跳过
- 统计日志输出：分类处理耗时、过滤前后检测数量

## 技术栈

- **语言**：Python 3（与现有项目一致）
- **分类器**：scikit-learn 决策树模型（`DroneClassifier`，已有 `src/classifier/predict.py`）
- **特征提取**：OpenCV + NumPy 手工特征（18维，已有 `src/classifier/features.py`）
- **ROS 集成**：沿用现有 ROS 参数模式，在 `_process_frame` 中单点注入

## 实现方案

### 核心策略：单点注入，最小侵入

在 `MultiAssocTrackerNode._process_frame()` 方法中，`self.tracker.step(bgr, detections, ...)` 调用之前插入分类过滤逻辑。这是唯一的注入点，因为：

1. 此时已拿到解码后的 BGR 原图 + 经过基础过滤（类别/置信度/面积/宽高比）的 detections 列表
2. 两阶段模式（`multi_assoc_tracker_two_stage_node.py`）直接调用父类 `_process_frame()`，无需额外修改
3. 后续所有流程（多目标关联跟踪、目标选择、结果发布）自动享受过滤效果

### 架构设计

```mermaid
graph TD
    A[YOLO Detector] -->|BoundingBoxes| B[_cb_detections]
    C[Camera Image] -->|BGR| D[_process_frame]
    B -->|convert + basic filter| D
    D -->|bgr + detections| E{Classifier<br/>Enabled?}
    E -->|No| F[tracker.step]
    E -->|Yes| G[ClassifierFilter<br/>.filter_detections]
    G -->|crop each box| H[DroneClassifier<br/>.predict]
    H -->|baji/ours + conf| G
    G -->|only ours| F
    F --> I[Multi-target<br/>Association]
    I --> J[Target Selection]
    J --> K[Publish Outputs]
```

### 模块设计

#### 新增模块：`classifier_filter.py`

创建独立的分类过滤包装器，解耦分类器加载和检测过滤逻辑：

- `ClassifierFilter` 类：惰性加载 `DroneClassifier`（首次使用时才加载模型）
- `filter_detections(bgr, detections)`：主入口
- 对每个 detection 从 bgr 中按 `(xmin, ymin, xmax, ymax)` 精确裁剪（int 转换 + clamp 到图像边界）
- 所有尺寸的 crop 均参与分类，不跳过任何检测框
- 调用 `classifier.predict(crop)` 获取 `(label, confidence)`
- 仅保留 label == "ours" 的检测框（过滤掉 "baji"）
- 返回 `(ours_detections, filtered_count)` 二元组供日志使用

### 注入点修改：`multi_assoc_tracker_node.py`

在 `_process_frame()` 方法（第 1294–1295 行之间）插入：

```python
if self.classifier_enabled and self.classifier_filter is not None and detections:
    detections, filtered_count = self.classifier_filter.filter_detections(bgr, detections)
    # log: filtered X baji from Y detections (Z ms)
```

新增 ROS 参数：

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `~classifier_enable` | bool | false | 是否启用敌我分类过滤 |
| `~classifier_model_path` | str | `/home/ubuntu/catkin_ws/src/classifier/models/drone_classifier_tree.pkl` | 决策树模型路径 |
| `~classifier_conf_threshold` | float | 0.0 | 分类置信度阈值，低于此值保留（避免过滤过度） |


## 实现细节

### 性能考量

- 决策树推理极快（< 1ms/张），无需 GPU
- 延迟来自特征提取的 `cv2.findContours` + `cv2.Sobel`，每张 crop 约 0.5–1ms
- 最坏情况：20 个检测框 × 1ms = 20ms，在 15fps 下可容忍
- 所有尺寸的检测框均参与分类，不做尺寸过滤

### 边界处理

- crop 坐标 clamp 到 `[0, width-1]` / `[0, height-1]`
- 所有尺寸均参与分类，分类异常时默认保留该检测框（保守策略，避免漏检）
- 分类异常（如模型加载失败）：记录错误日志但不阻断流程，保留全部检测

### 日志策略

- 每当有"baji"被过滤时，每秒最多日志一次（`rospy.loginfo_throttle`）
- 统计日志格式：`[Classifier] filtered X baji from Y detections, kept Z ours (W ms)`

### 目录结构

```
src/mul_track/
├── scripts/
│   ├── classifier_filter.py              # [NEW] 分类过滤模块
│   │   - ClassifierFilter 类：惰性加载 DroneClassifier，提供 filter_detections() 方法
│   │   - _extract_crop()：从 BGR 图像中按检测框精确裁剪
│   │   - 默认模型路径：/home/ubuntu/catkin_ws/src/classifier/models/drone_classifier_tree.pkl
│   └── multi_assoc_tracker_node.py        # [MODIFY] 集成分类过滤
│       - __init__()：新增 ~classifier_enable、~classifier_model_path、~classifier_conf_threshold 参数
│       - _process_frame()：在 tracker.step() 前调用 classifier_filter.filter_detections()
└── launch/
    └── multi_assoc_tracker.launch        # [MODIFY] 新增分类器参数
        - classifier_enable：默认 false（向后兼容）
        - classifier_model_path：默认 /home/ubuntu/catkin_ws/src/classifier/models/drone_classifier_tree.pkl
        - classifier_conf_threshold：默认 0.0
```

### 关键代码结构

`ClassifierFilter` 核心接口：

```python
class ClassifierFilter:
    def __init__(self, model_path: str, conf_threshold: float = 0.0):
        """惰性初始化，存储配置但不加载模型"""
        
    def _ensure_loaded(self) -> bool:
        """首次调用时加载 DroneClassifier，失败返回 False"""
        
    def filter_detections(
        self, bgr: np.ndarray, detections: List[Detection]
    ) -> Tuple[List[Detection], int]:
        """
        Returns:
            (ours_detections, filtered_count)
            ours_detections: 只包含 label == "ours" 的检测框
            filtered_count: 被过滤掉的 "baji" 检测框数量
        """
```