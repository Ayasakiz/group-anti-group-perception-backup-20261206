# UAV 检测 Infra

系统可支持接收单帧或帧流并返回检测结果，不包含保存视频、绘制界面或上传文件内容。

## 目录文件

```text
UAV_models/          模型文件和 YOLO 数据集说明
config.yaml          检测系统开关和超参数
config.py            配置校验与 UAV_models 目录扫描
uav_infra.py         对外调用入口和三状态检测逻辑
uav_tile_infra.py    ROI 分块、坐标反映射和 ByteTrack 适配
dehaze.py            暗通道去雾
video_test.py        Infra 视频测试与完整 MP4/JSON 输出
examples/            最小调用示例
tests/               配置与基础算法测试
requirements.txt     离线测试和 Infra 直接调用依赖
```

## 参数配置说明

三个开关：

```yaml
Enable_tile: true
Enable_ByteTrack: true
Enable_dehaze: false
```

固定公开参数：

```yaml
Global_model: M2_woattn_Antiuav_Mergeuav_woINT8
Local_model: M1_woattn_Antiuav_Mergeuav_INT8_bs1_crcali
Model_conf: 0.25
Skip_num: 1
Patience_num: 2
Cali_num: 2
Cali_model: M2_woattn_Antiuav_Mergeuav_woINT8
BT_high: 0.25
BT_low: 0.12

# 通常无需修改
model_dir: UAV_models
```

所有模型统一放在：

```text
/home/ubuntu/catkin_ws/src/assoc_tracker_dual/infra/UAV_models
```

Infra 每次启动时直接扫描该目录，不使用 `models.yaml`注册表，也没有固定模型槽位。
支持 `.pt`、`.engine`、`.onnx` 和 `.torchscript`。三个模型参数可以填写：

```yaml
# 不带扩展名的完整模型名
Global_model: M2_woattn_Antiuav_Mergeuav_woINT8

# 或目录中的完整文件名
Local_model: M1_woattn_Antiuav_Mergeuav_INT8_bs1_crcali.engine
```

新增或替换模型时，把文件放入 `UAV_models` 并重新创建 Infra 实例即可，无需修改
Python 代码或注册表。同一目录不能同时存在同名不同扩展模型，例如 `M2.pt` 和
`M2.engine`；这种情况会直接报错，避免误选模型。

## 两种运行状态

### 实施部署

用于相机、ROS topic、RTSP 解码器或其他实时业务。上层程序把 OpenCV BGR
帧交给 Infra，并立即读取或发布 `FrameResult`。

单帧调用：

```python
import cv2
from infra import UAVDetectionInfra

infra = UAVDetectionInfra.from_yaml("infra/config.yaml", frame_rate=30)

# frame 由相机、ROS 或其他上层程序提供，格式为 OpenCV BGR numpy 数组。
frame = cv2.imread("example.jpg")
result = infra.process_frame(frame)

print(result.detections)   # [x1, y1, x2, y2, confidence, class_id]
print(result.mode)         # SEARCH / TRACK / TRANSITION_*
print(result.skipped)
print(result.inference_ms)
```

`detections` 坐标始终对应输入原图。开启去雾时，`result.inference_frame` 是去雾后的模型输入帧。

连续实时流调用：

```python
def publish(result):
    ros_publisher.publish(result.detections)

for result in infra.process_stream(frame_source, on_result=publish):
    update_ui(result)
```

完整示例见 `examples/realtime_stream.py`。

### 视频测试

视频测试是 Infra 的正式能力，逐帧调用同一个检测核心，并输出带检测结果的
完整 MP4 和 JSON：

```bash
cd /home/ubuntu/catkin_ws/src/assoc_tracker_dual

python3 infra/video_test.py \
  --config infra/config.yaml \
  --source /path/to/input.mp4 \
  --out /tmp/uav_test_output.mp4 \
  --output-width 960
```

命令会直接生成：

```text
/tmp/uav_test_output.mp4
/tmp/uav_test_output.json
```

`--source` 也可填写摄像头编号 `0` 或 RTSP/HTTP 流地址。

## 状态切换

两种状态共用 `config.yaml`、模型、分块、跳帧、ByteTrack、去雾和状态机，
不需要修改检测参数：

```text
实施部署：业务程序 import UAVDetectionInfra，调用 process_frame/process_stream
视频测试：运行 /home/ubuntu/catkin_ws/src/assoc_tracker_dual/infra/video_test.py
```

因此切换状态只是更换输入输出入口，不会改变检测结果的处理逻辑。

实战部署时，上层程序仍需负责：

- 获取输入帧，例如相机或 ROS topic。
- 使用检测结果，例如控制云台、发布消息或显示画面。

这些输入输出方式与检测算法解耦，不需要写进 infra。
