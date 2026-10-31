# C++ Tracker Validation

The native backend was compared with the existing Python `AssocTracker` on
the same decoded frames and the same deterministic detection sequence. The
video fixture was `比测现场录制数据/9.mp4` (1280x704, 30 FPS). This isolates
the association tracker; it does not include YOLO inference, ROS transport, or
RTP encoding.

| Run | Frames | Python step FPS | C++ step FPS | State mismatch | Box MAE | Box max error |
|---|---:|---:|---:|---:|---:|---:|
| 300-frame replay | 300 | 2,865 | 7,821 | 0/300 | 5.9e-7 px | 3.1e-5 px |
| Full video replay | 1,241 | 2,916 | 7,366 | 0/1,241 | 7.4e-7 px | 3.1e-5 px |

The tracker-only speedup in these runs is approximately 2.5x to 2.7x. End-to-
end wall FPS is dominated by video decoding and output encoding, so it is not
used as the language-layer speedup claim.

The saved overlay videos use synthetic moving-target detections because this
workspace does not contain the YOLO engine referenced by the launch file. The
overlays verify that both implementations draw the same tracker box for the
same detections; field-level YOLO/ROS visual validation still requires the
target Ubuntu ROS1/TensorRT machine and its model files.

To run the same benchmark after building the extension:

On Ubuntu/ROS1, install the native build dependencies once:

```bash
sudo apt-get install build-essential cmake libopencv-dev pybind11-dev python3-dev python3-numpy
```

```bash
PYTHONPATH=devel/lib/python3/dist-packages \
python3 src/assoc_tracker_dual/scripts/offline_tracker_benchmark.py \
  --video "比测现场录制数据/9.mp4" \
  --cpp-module assoc_tracker_cpp \
  --output-dir tracker_benchmark_9
```
