---
name: classifier-multi-model-refactor
overview: 将 classifier_type 改为数字(0/1/2)，统一 mobilenet 路径为 mobilenetv3_small_pure.pt，并接入 shufflenetv2 和 efficientnet_lite0 两个新分类模型。
todos:
  - id: refactor-predict-core
    content: 重构 predict.py：MobileNetClassifier 泛化为 TorchClassifier，新增 ShuffleNetV2/EfficientNet 架构支持，更新模型路径，DroneClassifier 新增类型映射
    status: pending
  - id: update-classifier-filter
    content: 更新 classifier_filter.py：classifier_type 默认值改为 0，小框跳过逻辑扩展到所有神经网络分类器
    status: pending
    dependencies:
      - refactor-predict-core
  - id: update-fused-node
    content: 更新 fused_assoc_tracker_node.py：classifier_type 默认值改为 0，is_mobilenet 改为 is_deep 扩展判断
    status: pending
    dependencies:
      - refactor-predict-core
  - id: update-multi-node
    content: 更新 multi_assoc_tracker_node.py：classifier_type 默认值改为 0
    status: pending
    dependencies:
      - refactor-predict-core
  - id: update-launch-files
    content: 更新两个 launch 文件：classifier_type 默认值改为 0，模型路径 eval 支持四路分发
    status: pending
    dependencies:
      - refactor-predict-core
  - id: update-test-video
    content: 更新 test_video_classifier.py：--classifier-type choices 扩展，保持字符串向后兼容
    status: pending
    dependencies:
      - refactor-predict-core
  - id: verify-syntax
    content: 语法验证：对所有修改的 Python 文件进行编译检查
    status: pending
    dependencies:
      - update-classifier-filter
      - update-fused-node
      - update-multi-node
      - update-launch-files
      - update-test-video
---

## 用户需求

1. **更新 mobilenet 模型路径**：将所有 mobilenet 的模型文件路径改为 `/home/ubuntu/catkin_ws/src/classifier/mobilenetv3_small_pure.pt`
2. **接入两个新分类模型**：

- ShuffleNetV2：`/home/ubuntu/catkin_ws/src/classifier/shufflenetv2_pure.pt`（纯权重，ShuffleNetV2 架构）
- EfficientNet-Lite0：`/home/ubuntu/catkin_ws/src/classifier/efficientnet_lite0_pure.pt`（纯权重，EfficientNet-B0 作为最接近替代架构）

3. **classifier_type 改为数字**：0=mobilenet, 1=shufflenetv2, 2=efficientnet_lite0。同时保持 "decision_tree" 字符串的向后兼容。launch 文件中敌我分类开关 `classifier_enable` 默认 false，`classifier_type` 为 true 时默认 0(mobilenet)。
4. **小框跳过逻辑扩展**：mobilenet 的面积 < 300px 跳过分类逻辑扩展到所有深度学习分类器（0/1/2），decision_tree 模式不适用此规则。
5. **assoc_dual_tracker_fused 节点和 mul_track 节点**均需支持三种深度学习分类器二选一（通过 classifier_type 参数控制）。

## 技术栈

- Python 3 + PyTorch + torchvision
- ROS Noetic (rospy)
- 现有项目架构：classifier 模块（predict.py）→ ClassifierFilter / FusedAssocTrackerNode

## 实现方案

### 核心策略：泛化 MobileNetClassifier 为 TorchClassifier

当前 `MobileNetClassifier` 的推理逻辑（transform → forward → softmax → argmax）已是通用的图像分类流程，与具体架构无关。通过添加 `arch` 参数，将模型构建委托给一个架构工厂映射表，即可在不重复代码的前提下支持三种架构。

### 架构映射

| classifier_type | 输入 | 内部 arch | torchvision 模型 |
| --- | --- | --- | --- |
| 0 | "0" 或 "mobilenet" | mobilenet | `mobilenet_v3_small(num_classes=2)` |
| 1 | "1" 或 "shufflenetv2" | shufflenetv2 | `shufflenet_v2_x1_0(num_classes=2)` |
| 2 | "2" 或 "efficientnet_lite0" | efficientnet | `efficientnet_b0(num_classes=2)` |
| — | "decision_tree" | decision_tree | PureTreeClassifier |


### 关键设计决策

1. **向后兼容**：DroneClassifier 内部维护映射表，将数字 0/1/2 和字符串 "mobilenet"/"shufflenetv2"/"efficientnet_lite0" 统一映射到 arch 名称。`"decision_tree"` 保持原行为不变。
2. **小框跳过逻辑**：将 `self._classifier_type == "mobilenet"` 改为 `self._classifier_type in ("0", "1", "2", "mobilenet", "shufflenetv2", "efficientnet_lite0")`，即所有神经网络分类器均启用面积 < 300 跳过逻辑。
3. **launch 文件模型路径动态选择**：使用 roslaunch `$(eval ...)` 三元链根据 `classifier_type` 选择对应 .pt 文件或 .npz 文件。
4. **避免重复代码**：TorchClassifier 的 predict() 方法完全复用，仅 `__init__` 中模型构建部分通过 `_ARCH_BUILDERS` 字典分发。

## 涉及文件及改动

### 1. predict.py — 核心重构

- 新增模型路径常量：`SHUFFLENET_MODEL_PATH`、`EFFICIENTNET_MODEL_PATH`
- 更新 `MOBILENET_MODEL_PATH` 指向 `mobilenetv3_small_pure.pt`
- `MobileNetClassifier` 重命名为 `TorchClassifier`，新增 `arch` 参数
- 添加 `_ARCH_BUILDERS` 字典映射 arch 名称 → 模型工厂函数
- DroneClassifier 中新增 `_NORMALIZE_TYPE()` 方法处理类型映射
- 更新 `VALID_TYPES` 及相关注释

### 2. classifier_filter.py — 类型默认值与小框逻辑

- `classifier_type` 默认值从 `"mobilenet"` 改为 `0`
- 小框跳过条件从 `self._classifier_type == "mobilenet"` 扩展为所有神经网络类型
- 新增 `_IS_DEEP_TYPES` 集合用于判断是否需要小框跳过

### 3. fused_assoc_tracker_node.py — 类型默认值与小框逻辑

- `classifier_type` 默认值从 `"mobilenet"` 改为 `0`
- `is_mobilenet` 变量重命名为 `is_deep`，条件扩展为所有神经网络类型

### 4. multi_assoc_tracker_node.py — 类型默认值

- `classifier_type` 默认值从 `"mobilenet"` 改为 `0`

### 5. 两个 launch 文件 — 默认值与路径 eval

- `classifier_type` 默认值从 `"mobilenet"` 改为 `"0"`
- `classifier_model_path` 的 `$(eval ...)` 改为四路分发：0/mobilenet → .pt, 1/shufflenetv2 → .pt, 2/efficientnet_lite0 → .pt, 其他 → .npz

### 6. test_video_classifier.py — CLI 选项更新

- `--classifier-type` choices 更新，新增 "0"/"1"/"2" 和 "shufflenetv2"/"efficientnet_lite0"
- 保持 "decision_tree" 和 "mobilenet" 字符串向后兼容