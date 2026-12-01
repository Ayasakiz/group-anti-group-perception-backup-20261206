# AutoTrack native C++ implementation

本实现参考 Li et al., CVPR 2020, *AutoTrack: Towards High-Performance Visual
Tracking for UAV with Automatic Spatio-Temporal Regularization*。

- 论文：<https://arxiv.org/abs/2003.12949>
- 作者 MATLAB 实现：<https://github.com/vision4robotics/AutoTrack>
- 核对的作者提交：`e9b34ae09702f152407a7bf7cce5e3ed75bf2797`

`../src/autotrack.cpp` 独立实现跟踪和优化；不调用 OpenCV TrackerKCF / CSRT，
不需要神经网络权重或 Python 推理。Python 批测脚本只负责配置、调用可执行文件、汇总。
Color Names 查找表需要随程序部署：`../assets/CNnorm.bin`。

## 构建和测试

Ubuntu / WSL2，已安装 CMake、C++14 编译器、OpenCV 开发库：

```bash
cmake -S src/assoc_tracker_dual/native -B build/autotrack -DCMAKE_BUILD_TYPE=Release
cmake --build build/autotrack -j4
ctest --test-dir build/autotrack --output-on-failure
```

Windows 本次使用 WSL2 Ubuntu 22.04 编译执行，目录为：
`/mnt/d/1Projects/group-anti-group-perception`。
源码也可使用安装了 OpenCV 开发库的 Windows CMake 工具链构建；本次未验证 MSVC。
FHOG 的 x86 SSE2 路径已验证；提供 sse2neon 的 ARM 分支，但未在 Jetson 实机编译/测速。

## 批测全部现场视频

先用现有真实 YOLOv5 模型生成逐帧检测记录，每个视频一个 JSON。例如：

```bash
python src/assoc_tracker_dual/scripts/offline_yolo_pt_detect.py \
  --video '比测现场录制数据/18.mp4' \
  --weights src/yolov5s_best_nwd24_1280_5.9w_without_fixed.pt \
  --data src/assoc_tracker_dual/infra/UAV_models/anti_uav.yaml \
  --yolov5-root src/yolov5_ros/src/yolov5 \
  --device 0 --infer-w 1280 --infer-h 704 --conf 0.3 \
  --output output/autotrack/detections/18.json
```

已有 `output/autotrack/detections/{9,18,24,27,30,33,38,42}.json` 后运行：

```bash
python3 src/assoc_tracker_dual/scripts/offline_autotrack_benchmark.py \
  --binary build/autotrack/autotrack_benchmark \
  --video-dir 比测现场录制数据 \
  --detections-dir output/autotrack/detections \
  --output-dir output/autotrack/results \
  --color-names src/assoc_tracker_dual/assets/CNnorm.bin
```

`--only 9 18` 可选视频；`--max-frames 300` 做短试跑。完整测试不要指定 `--max-frames`。
所有跟踪操作都在 C++ 可执行文件里，三个方法接收同一解码图像。
输出包含每视频配置、叠框 MP4、逐帧 CSV、日志和汇总 JSON。
汇总中的 detector agreement 只表示和**任意 YOLO 检测**的一致率，不是准确率，
不验证原始目标身份，也不是论文的 Precision / Success AUC。

初始化规则固定：从头扫描，找到第一个置信度 >= 0.5、距边缘 >= 16 px 的检测，
选择该帧最高置信度框作为三个方法共同的初始框。此后 pure 模式不再读检测结果。
这会保留片头大幅相机运动造成的失败，未针对各片段挑选容易的起始帧。

`autotrack_benchmark config.json` 也可直接执行，JSON 参数示例：

```json
{
  "video": "/absolute/video.mp4",
  "detections": "/absolute/detections.json",
  "output": "/absolute/existing_output_directory",
  "color_names": "/absolute/CNnorm.bin",
  "init_frame": 0,
  "init_box": [100, 80, 20, 16],
  "max_frames": 0
}
```

## 关联跟踪器参数调优

`assoc_tracker_benchmark` 是只跑关联跟踪器（`../src/assoc_tracker.cpp`）的离线基准，
不依赖 AutoTrack、ROS 或 pybind。config.json 中的 `params`（AssocParams 全字段，launch 风格命名）、
`detection_conf_min`（只过滤送入跟踪器的检测，评估仍用全部检测）、`write_overlay` 均可选。

```bash
./build/autotrack/assoc_tracker_benchmark config.json
```

- `scripts/assoc_tracker_param_sweep.py`：按 JSON 网格并行跑多组参数 × 多段视频并汇总。
- `scripts/assoc_tracker_eval.py`：不重跑跟踪，用「连续稳定检测链」重新打分，并统计链切换次数。

调优后的参数集见 `../config/tracker_tuned_params.json` 与 `../launch/assoc_dual_tracker_fused_tuned.launch`，
方法和全部扫描结果见 `../docs/ASSOC_TRACKER_TUNING_REPORT.md`。

## 在 C++ 节点中调用

```cpp
#include "assoc_tracker_dual/autotrack.hpp"
assoc_tracker_dual::AutoTrackParams params;
params.color_names_path = "/absolute/CNnorm.bin";
assoc_tracker_dual::AutoTrack tracker(params);
tracker.init(first_bgr, cv::Rect2f(x, y, width, height));
auto result = tracker.update(next_bgr);
// result.box: xywh; result.psr: 诊断值，非概率；model_updated: 本帧是否学习。
```

链接 `autotrack_core`。在有 OpenCV 的 catkin 构建中也会生成此库并安装查找表。
输入是非空 `CV_8UC3` BGR 图像；初始框至少 2x2 像素。一个实例跟一个目标。
本次添加的是可复用核心和离线执行入口，没有把 ROS 的默认后端切换为 AutoTrack。
低响应、丢失和重新检测需要由调用方决定，不能直接用 `initialized()` 作为控制有效标志。

## 与作者发布版本的关系

保留 42 维特征、5 倍搜索区、150²~200² 归一化搜索面积、5 次 Newton 峰值优化、
4 次 ADMM、delta=0.2 / zeta=13 / nu=0.2、33 级尺度和 1.03 尺度步长。
全局变化采用作者 `updateRefmu.m` 的矩阵谱范数除以 1e4、阈值 0.3。

明确的数值/工程差异：

1. 响应相对变化的分母增加 1e-6 下限，防止零除。
2. 时间权重使用论文式(14)的所有通道平方范数之和，并限制不小于零；作者 MATLAB
   循环会逐通道覆盖该值，最后仅留下最后一个通道的矩阵谱范数结果。
3. 采用 OpenCV 的图像采样/缩放、FFT 和 SVD，未复用 MATLAB MEX 插值器。
4. 每帧在新尺度处重新提取尺度训练样本，没有使用作者的尺度特征移位复用捷径。
5. 跟踪中心限制在图像范围内；无自动重初始化、无相机运动补偿。

因此这是对核心方法的 C++ 移植与工程验证，未做 MATLAB 原版逐帧数值对拍，
不能把本地结果当作论文基准成绩的复现。第三方来源和修改见 `../third_party/NOTICE.md`。
