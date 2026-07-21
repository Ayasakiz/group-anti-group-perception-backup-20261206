---
name: integrate-foe-classifier-into-mul-track
overview: 在 mul_track 的 _process_frame 中集成敌我决策树分类器，检测后对每个框裁剪分类，保留"ours"（己方）框参与后续跟踪，过滤"baji"（敌方）。无可视化改动。
---

## 用户需求

在 `/home/ubuntu/catkin_ws/src/mul_track` 的 YOLO 检测之后、多目标关联跟踪之前，集成已有的决策树分类器进行敌我识别：

- 从原始图像中按检测框精确裁剪 crop（不扩充边界）
- 将 crop 送入决策树分类，区分 "baji"（敌方）和 "ours"（我方）
- **保留 "ours"（己方）检测框**，过滤掉 "baji"（敌方）检测框
- 分类仅做过滤，**不修改任何可视化输出**
- **所有尺寸的检测框均参与分类**，不跳过小框
- 分类异常时保留原检测框（保守策略，避免漏检）

## 核心功能

- 可配置开关（默认关闭 `~classifier_enable=false`，向后兼容）
- 检测后自动裁剪检测框区域（无 padding），调用决策树模型进行二分类
- 自动过滤 "baji"，仅将 "ours" 传入后续跟踪管线
- 统计日志：每秒最多一次，格式 `[Classifier] filtered X baji from Y detections, kept Z ours (W ms)`

## 技术栈

- **语言**：Python 3
- **分类器**：scikit-learn 决策树（`DroneClassifier`，已有 `src/classifier/predict.py`）
- **特征提取**：OpenCV + NumPy 18维手工特征（已有 `src/classifier/features.py`）
- **ROS 集成**：沿用现有 ROS 参数模式，在 `_process_frame` 中单点注入

## 实现方案

### 核心策略：单点注入，最小侵入

在 `MultiAssocTrackerNode._process_frame()` 方法中，`self.tracker.step(bgr, detections, ...)` 调用之前（第 1294-1295 行之间）插入分类过滤逻辑。理由：

1. 此时已拿到解码后的 BGR 原图 +