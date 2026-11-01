# Offline tracker benchmark

`offline_tracker_benchmark.py` compares the association tracker without ROS or
the YOLO runtime. Both implementations read the same video frames and receive
the same per-frame detections, so the reported `tracker_step_fps` measures the
tracker language/runtime layer. `loop_fps` includes OpenCV video decoding and
the tracker call.

The script always runs the Python baseline. Pass `--cpp-module` after the C++
pybind11 module has been built. The binding should expose:

```python
tracker = AssocTracker()
state, box_xywh, confidence = tracker.step(frame_bgr, detections)
```

The detection records are `[xmin, ymin, xmax, ymax, confidence, class_id]`.
The adapter accepts a module `Detection` type, plain records, and tuple/dict
tracker results.

Use `--params-json` to pass the same launch-style tracker parameters to both
implementations. Keys such as `hist_s_min`/`hist_v_min` are mapped to the
corresponding `AssocParams` fields.

From the repository root on a machine with Python and OpenCV:

```bash
python src/assoc_tracker_dual/scripts/offline_tracker_benchmark.py \
  --video "比测现场录制数据/9.mp4" \
  --output-dir bench_py \
  --max-frames 0 \
  --synthetic-profile moving_distractor
```

After building the C++ binding:

```bash
python src/assoc_tracker_dual/scripts/offline_tracker_benchmark.py \
  --video "比测现场录制数据/9.mp4" \
  --output-dir bench_py_cpp \
  --cpp-module assoc_tracker_cpp \
  --synthetic-profile moving_distractor
```

Outputs are `summary.json`, `per_frame_comparison.csv` (when C++ is enabled),
`python_overlay.mp4`, and `cpp_overlay.mp4`. The JSON includes mean/p50/p95
step latency, tracker FPS, state counts, state mismatch rate, and pixel error
between the two `xywh` box sequences.

The default synthetic fixture is deterministic and contains a moving target,
a lower-confidence distractor, and optional periodic misses via
`--drop-every N`. For a detector replay, provide a JSON file with either a
list indexed by frame or a `{ "frames": { "0": [...] } }` object:

```bash
python src/assoc_tracker_dual/scripts/offline_tracker_benchmark.py \
  --video "比测现场录制数据/9.mp4" \
  --detections-json detections.json \
  --cpp-module assoc_tracker_cpp \
  --output-dir bench_replay
```

This benchmark does not claim end-to-end YOLO/ROS FPS. Use the original ROS
launch and the `result_fps`/`wall_fps` diagnostics for that system-level number.
