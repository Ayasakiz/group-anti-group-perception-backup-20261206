# 模型管理

远端模型统一放在：

```text
/home/ubuntu/catkin_ws/src/assoc_tracker_dual/infra/UAV_models
```

Infra 启动时直接扫描这个目录，不再使用 `models.yaml`。配置中的
`Global_model`、`Local_model`、`Cali_model` 填写模型完整文件名，或填写不带
扩展名的完整模型名。

新增模型只需把 `.pt`、`.engine`、`.onnx` 或 `.torchscript` 文件放入该目录，
然后重新创建 Infra 实例。
