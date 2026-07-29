---
name: mobilenet-classifier-integration
overview: 为敌我分类系统新增 MobileNet 模型支持，实现 decision_tree / mobilenet 二选一，via `classifier_type` 参数。launch 文件中分类开关默认 false，true 时默认使用 mobilenet。
todos:
  - id: refactor-predict
    content: 重构 predict.py：新增 MobileNetBackend，DroneClassifier 支持 classifier_type 参数切换决策树/MobileNet
    status: completed
  - id: update-classifier-filter
    content: 更新 classifier_filter.py：新增 classifier_type 参数，透传给 DroneClassifier
    status: completed
    dependencies:
      - refactor-predict
  - id: update-fused-node
    content: 更新 fused_assoc_tracker_node.py：读取 ~classifier_type 参数并传给 DroneClassifier
    status: completed
    dependencies:
      - refactor-predict
  - id: update-multi-node
    content: 更新 multi_assoc_tracker_node.py：读取 ~classifier_type 参数并传给 ClassifierFilter
    status: completed
    dependencies:
      - update-classifier-filter
  - id: update-launch-files
    content: 更新两个 launch 文件：新增 classifier_type arg（默认 mobilenet），classifier_enable 默认 false
    status: completed
    dependencies:
      - update-fused-node
      - update-multi-node
  - id: update-test-video
    content: 更新 test_video_classifier.py：新增 --classifier-type 命令行参数
    status: completed
    dependencies:
      - refactor-predict
  - id: verify-integration
    content: 端到端验证：分别用 mobilenet 和 decision_tree 模式测试推理，确认两个节点加载正确
    status: completed
    dependencies:
      - update-launch-files
      - update-test-video
---

## 用户需求

在现有决策树敌我分类器基础上，集成新训练的 MobileNetV3-Small 分类模型，支持通过 ROS 参数在两种模型间二选一切换。

## 产品概述

扩展现有 `DroneClassifier`，使其同时支持决策树和 MobileNet 两种推理后端。通过 `classifier_type` 参数（decision_tree / mobilenet）切换，两个 tracker launch 文件默认关闭分类器，开启时默认使用 mobilenet。

## 核心功能

1. **双模型支持**：`predict.py` 新增 `MobileNetClassifier`，重构 `DroneClassifier` 支持 `classifier_type` 参数切换
2. **Launch 参数扩展**：两个 launch 文件新增 `classifier_type` arg，默认 `mobilenet`，`classifier_enable` 默认 `false`
3. **节点适配**：`fused_assoc_tracker_node.py` 和 `multi_assoc_tracker_node.py` 读取并传递 `~classifier_type` 参数
4. **惰性加载**：MobileNet 的 torch 依赖仅在 mobilenet 模式下导入，不影响非 ROS 环境

## 技术栈

- Python 3.8 / ROS (rospy)
- PyTorch + torchvision 0.16.0（仅 mobilenet 模式）
- NumPy（决策树模式）
- OpenCV（图片预处理）

## 实现方案

### 整体策略

采用策略模式重构 `DroneClassifier`：将决策树和 MobileNet 各自封装为独立的后端类，`DroneClassifier` 作为统一外观（Facade），根据 `classifier_type` 参数选择后端，对外 `predict()` 接口完全不变。

```mermaid
flowchart TD
    subgraph 旧架构
        A1[predict.py] --> D1[PureTreeClassifier]
    end

    subgraph 新架构
        A2[predict.py: DroneClassifier] --> |classifier_type| CHOOSE{参数选择}
        CHOOSE --> |decision_tree| DT[TreeBackend]
        CHOOSE --> |mobilenet| MN[MobileNetBackend]
        DT --> FEAT[features.py 特征提取]
        DT --> TREE[PureTreeClassifier]
        MN --> PREP[resize 64x64 + normalize]
        MN --> MODEL[MobileNetV3-Small]
    end

    subgraph 调用方
        FUSED[fused_assoc_tracker_node.py] --> A2
        MULTI[multi_assoc_tracker_node.py] --> CF[classifier_filter.py] --> A2
    end

    style 旧架构 fill:#fdd
    style 新架构 fill:#dfd
```

### 关键设计决策

1. **保持 `DroneClassifier` 作为唯一入口**：外部调用方（`classifier_filter.py`、`fused_assoc_tracker_node.py`）只需传入 `classifier_type`，无需知道后端细节
2. **惰性加载 torch**：`MobileNetBackend` 类在 `__init__` 时才 `import torch`，避免非 mobilenet 模式下的无谓依赖
3. **预处理管道**：MobileNet 需要 resize(64,64) → RGB 转换 → ImageNet normalize，封装在 Backend 内部
4. **默认模型路径**：决策树默认 `models/drone_classifier_tree.npz`，MobileNet 默认 `best_mobilenetv3_small_64x64.pt`（均相对于 `classifier/` 目录）

### 实现细节

**`predict.py` 重构要点**：

- 保留 `PureTreeClassifier`（不变）
- 新增 `MobileNetBackend` 类：封装模型加载、预处理、推理
- 使用 `torchvision.models.mobilenet_v3_small(num_classes=2)` 构建结构
- 加载 checkpoint 中的 `model_state_dict`
- 预处理：BGR→RGB, resize(64,64), ToTensor, Normalize(mean/std)
- 推理：`model.eval()`, `torch.no_grad()`, softmax
- 重构 `DroneClassifier.__init__`：接受 `classifier_type` 和 `model_path`
- `classifier_type="decision_tree"` → 加载 npz，使用 PureTreeClassifier
- `classifier_type="mobilenet"` → 加载 .pt，使用 MobileNetBackend
- `model_path` 为 None 时根据 type 自动选择默认路径
- `predict()` 方法分派到后端，保持 `(label, confidence)` 返回格式

**参数流向**：

```
launch arg classifier_type=“mobilenet”
  → rosparam ~classifier_type
    → fused_assoc_tracker_node: DroneClassifier(classifier_type=..., model_path=...)
    → multi_assoc_tracker_node: ClassifierFilter(model_path=..., classifier_type=...)
      → DroneClassifier(classifier_type=..., model_path=...)
```

### 性能考量

- 决策树：~0.3ms/帧，CPU only
- MobileNet：~2-5ms/帧（GPU），~10-20ms/帧（Jetson CPU），单帧推理无批量加速
- MobileNet 在 `__init__` 时加载模型（~70ms），惰性加载不影响非分类场景

### 目录结构

```
src/classifier/
├── best_mobilenetv3_small_64x64.pt     # [已存在] MobileNet 模型权重
├── models/
│   └── drone_classifier_tree.npz       # [已存在] 决策树模型
├── features.py                         # [不变] 决策树特征提取
├── predict.py                          # [MODIFY] 新增 MobileNetBackend, 重构 DroneClassifier
├── classifier_filter.py                # [MODIFY] 新增 classifier_type 参数
├── test_video_classifier.py            # [MODIFY] 新增 --classifier-type 参数

src/assoc_tracker_dual/
├── launch/
│   ├── assoc_dual_tracker_fused.launch  # [MODIFY] 新增 classifier_type arg, enable 默认 false
│   └── multi_assoc_tracker.launch       # [MODIFY] 新增 classifier_type arg, enable 默认 false
└── scripts/
    ├── fused_assoc_tracker_node.py      # [MODIFY] 读取 ~classifier_type, 传给 DroneClassifier
    └── multi_assoc_tracker_node.py      # [MODIFY] 读取 ~classifier_type, 传给 ClassifierFilter
```

## 关键代码结构

```python
# predict.py 核心类型

class MobileNetBackend:
    def __init__(self, model_path: str):
        # 惰性 import torch/torchvision
        # 构建 mobilenet_v3_small(num_classes=2)
        # 加载 state_dict, model.eval()
        # 定义 normalize 参数
    
    def predict(self, image: np.ndarray) -> Tuple[str, float]:
        # BGR→RGB, resize(64,64), ToTensor, normalize
        # model(x), softmax → argmax → (label, confidence)

class DroneClassifier:
    def __init__(self, model_path=None, classifier_type="decision_tree"):
        if classifier_type == "decision_tree":
            self._backend = self._init_tree(model_path)
        elif classifier_type == "mobilenet":
            self._backend = MobileNetBackend(model_path)
    
    def predict(self, image, return_features=False):
        # 分派到 self._backend.predict()
```

```python
# classifier_filter.py 关键变更

class ClassifierFilter:
    def __init__(self, model_path=..., conf_threshold=0.0, classifier_type="decision_tree"):
        self._classifier_type = classifier_type
        # load() 时传给 DroneClassifier
```