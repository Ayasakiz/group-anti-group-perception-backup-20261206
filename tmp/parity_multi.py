#!/usr/bin/env python3
"""Frame-by-frame parity check: Python MultiAssocTracker vs C++ port.

Runs both trackers on the same decoded video and detection records, comparing
track ids, states and boxes. No ROS, no detector.

usage: parity_multi.py <video> <detections.json> [max_frames]
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
SCRIPTS = ROOT / "src/assoc_tracker_dual/scripts"
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, "/tmp")

from assoc_tracker_core import Detection, TrackerState  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402
from multi_assoc_tracker_cpp import MultiAssocTracker as CppTracker  # noqa: E402


def main():
    video = Path(sys.argv[1])
    detections_path = Path(sys.argv[2])
    max_frames = int(sys.argv[3]) if len(sys.argv) > 3 else 0

    data = json.loads(detections_path.read_text(encoding="utf-8"))
    frames_det = data["frames"]

    params = MultiAssocParams()
    py_tracker = MultiAssocTracker(params)
    cpp_tracker = CppTracker(vars(params))

    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {video}")
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    center = (width * 0.5, height * 0.5)

    frames = 0
    id_set_mismatch = 0
    state_mismatch = 0
    box_max = 0.0
    box_sum = 0.0
    box_count = 0
    py_time = 0.0
    cpp_time = 0.0
    first_divergence = None

    while True:
        ok, frame = cap.read()
        if not ok or (max_frames and frames >= max_frames):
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
            id_set_mismatch += 1
            if first_divergence is None:
                first_divergence = (frames, sorted(a), sorted(b))
        for tid in set(a) & set(b):
            if a[tid][0] != b[tid][0]:
                state_mismatch += 1
                if first_divergence is None:
                    first_divergence = (frames, f"state id={tid} py={a[tid][0]} cpp={b[tid][0]}")
            diff = max(abs(x - y) for x, y in zip(a[tid][1], b[tid][1]))
            box_max = max(box_max, diff)
            box_sum += diff
            box_count += 1
        frames += 1

    cap.release()
    print(f"video={video.name} frames={frames}")
    print(f"id_set_mismatch_frames={id_set_mismatch}")
    print(f"state_mismatch_frames={state_mismatch}")
    print(f"box_mean_abs_diff_px={box_sum / max(1, box_count):.6f}")
    print(f"box_max_abs_diff_px={box_max:.6f}")
    print(f"python_ms_per_frame={1000 * py_time / max(1, frames):.3f}")
    print(f"cpp_ms_per_frame={1000 * cpp_time / max(1, frames):.3f}")
    if first_divergence:
        print("first_divergence:", first_divergence)


if __name__ == "__main__":
    main()
