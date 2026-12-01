#!/usr/bin/env python3
"""Frame-by-frame parity check: Python MultiAssocTracker vs the C++ port.

Both trackers receive the same decoded frames and the same cached YOLO
detections. Compares track ids, states and boxes; reports the first frame
where they diverge.

Requires the optional ``multi_assoc_tracker_cpp`` extension (see
docs/multi_assoc_tracker_cpp.md).

usage:
    multi_tracker_parity.py --video vds/18.mp4 \
        --detections output/autotrack/detections/18.json [--max-frames N]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2

_SCRIPTS = Path(__file__).resolve().parent
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))

from assoc_tracker_core import Detection  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402

try:
    from multi_assoc_tracker_cpp import MultiAssocTracker as CppTracker
except Exception as exc:  # pragma: no cover - depends on the local build
    raise SystemExit(
        "multi_assoc_tracker_cpp is not importable (%s). Build it with catkin "
        "(pybind11 + Python dev headers + OpenCV) or see the doc for the "
        "standalone g++ command." % exc
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--video", type=Path, required=True)
    parser.add_argument("--detections", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()

    frames_det = json.loads(args.detections.read_text(encoding="utf-8"))["frames"]
    params = MultiAssocParams()
    py_tracker = MultiAssocTracker(params)
    cpp_tracker = CppTracker(vars(params))

    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {args.video}")
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    center = (width * 0.5, height * 0.5)

    frames = id_mismatch = state_mismatch = 0
    box_max = box_sum = 0.0
    box_count = 0
    py_time = cpp_time = 0.0
    first = None

    while True:
        ok, frame = cap.read()
        if not ok or (args.max_frames and frames >= args.max_frames):
            break
        if frames >= len(frames_det):
            raise SystemExit("detections shorter than video")
        dets = [
            Detection(xmin=d[0], ymin=d[1], xmax=d[2], ymax=d[3],
                      confidence=d[4], cls=int(d[5]))
            for d in frames_det[frames]
        ]

        t0 = time.perf_counter()
        py_tracker.step(frame, dets, image_center=center)
        t1 = time.perf_counter()
        cpp_tracker.step(frame, dets, image_center=center)
        t2 = time.perf_counter()
        py_time += t1 - t0
        cpp_time += t2 - t1

        a = {int(t.id): (int(t.state), tuple(float(v) for v in t.current_box_xywh()))
             for t in py_tracker.tracks if t.has_box}
        b = {int(t.id): (int(t.state), tuple(float(v) for v in t.current_box_xywh()))
             for t in cpp_tracker.tracks if t.has_box}

        if set(a) != set(b):
            id_mismatch += 1
            if first is None:
                first = (frames, sorted(a), sorted(b))
        for tid in set(a) & set(b):
            if a[tid][0] != b[tid][0]:
                state_mismatch += 1
                if first is None:
                    first = (frames, f"state id={tid} py={a[tid][0]} cpp={b[tid][0]}")
            diff = max(abs(x - y) for x, y in zip(a[tid][1], b[tid][1]))
            box_max = max(box_max, diff)
            box_sum += diff
            box_count += 1
        frames += 1

    cap.release()
    print(f"video={args.video.name} frames={frames}")
    print(f"id_set_mismatch_frames={id_mismatch}")
    print(f"state_mismatch_frames={state_mismatch}")
    print(f"box_mean_abs_diff_px={box_sum / max(1, box_count):.6f}")
    print(f"box_max_abs_diff_px={box_max:.6f}")
    print(f"python_ms_per_frame={1000 * py_time / max(1, frames):.3f}")
    print(f"cpp_ms_per_frame={1000 * cpp_time / max(1, frames):.3f}")
    if first is not None:
        print("first_divergence:", first)
    return 0 if id_mismatch == 0 and state_mismatch == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
