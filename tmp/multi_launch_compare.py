#!/usr/bin/env python3
"""Multi-target backend comparison with the exact launch parameters.

Runs the Python MultiAssocTracker (old) and the C++ MultiAssocTracker (new) on
the same frames with every parameter copied from
launch/fused_multi_assoc_tracker.launch, and writes an overlay video plus
per-video metrics.

Overlay legend: blue = Python backend (drawn expanded by 2 px so the two borders
stay distinguishable), green = C++ backend (drawn on the box).

usage: multi_launch_compare.py [--max-frames N] [--jobs 4] [videos...]
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
SCRIPTS = ROOT / "src/assoc_tracker_dual/scripts"
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, "/tmp")

from assoc_tracker_core import Detection  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402
from multi_assoc_tracker_cpp import MultiAssocTracker as CppTracker  # noqa: E402

# Verbatim from launch/fused_multi_assoc_tracker.launch (arg defaults), with the
# launch alias names mapped onto MultiAssocParams fields.
LAUNCH_PARAMS = {
    "hist_h_bins": 16,
    "hist_s_bins": 16,
    "hist_inner_ratio": 0.7,
    "s_min": 20,            # hist_s_min
    "v_min": 20,            # hist_v_min
    "v_max": 240,           # hist_v_max
    "gate_dist_ratio": 2.5,
    "gate_dist_abs_min": 100.0,
    "gate_area_ratio_min": 0.3,
    "gate_area_ratio_max": 3.5,
    "gate_iou_min": 0.0,
    "gate_hist_dist": 0.85,
    "w_dist": 0.5,
    "w_area": 0.2,
    "w_hist": 0.3,
    "w_iou": 0.25,
    "box_blend_alpha": 0.65,
    "hist_blend_beta": 0.08,
    "hist_update_cost_th": 0.35,
    "init_confirm_frames": 3,
    "init_window_size": 8,
    "init_required_hits": 4,
    "max_missed_tracking": 15,
    "max_lost_frames": 20,
    "lost_gate_inflate": 1.25,
    "lost_gate_iou_min": 0.0,
    "lost_reacquire_confirm_frames": 3,
    "lost_reacquire_iou_min": 0.05,
    "miss_retry_inflate": 1.25,
    "tracking_switch_confirm_frames": 10,
    "tracking_switch_dist_ratio": 1.2,
    "tracking_switch_dist_abs_min": 30.0,
    "tracking_switch_iou_min": 0.03,
    "tracking_switch_candidate_iou_min": 0.02,
    "tracking_switch_candidate_dist_ratio": 2.0,
    "tracking_switch_candidate_dist_abs_min": 12.0,
    "tracking_far_candidate_enable": False,
    "tracking_far_candidate_conf_min": 0.5,
    "tracking_far_candidate_hist_dist": 0.95,
    "init_strategy": "confidence",
    "init_conf_threshold": 0.3,
    "init_candidate_max_missed": 2,
    "use_velocity": False,
    "velocity_lr": 0.3,
    "max_tracks": 16,
    "max_candidates": 32,
    "new_track_iou_thresh": 0.3,
    "candidate_max_idle": 6,
    "candidate_assoc_inflate": 1.2,
    "primary_strategy": "confidence",
    # Node-side switches that affect the tracker inputs.
    "multi_target_publish_min_age_frames": 5,
}

TRACKING = 1


def make_params():
    params = MultiAssocParams()
    for key, value in LAUNCH_PARAMS.items():
        if hasattr(params, key):
            setattr(params, key, value)
    return params


def boxes(tracks):
    return {int(t.id): (int(t.state), tuple(float(v) for v in t.current_box_xywh()))
            for t in tracks if t.has_box}


def zoom_crop(frame, box, out_size, color):
    cw, ch = 64, 48
    cx = box[0] + box[2] / 2
    cy = box[1] + box[3] / 2
    x0, y0 = int(round(cx)) - cw // 2, int(round(cy)) - ch // 2
    crop = np.full((ch, cw, 3), 35, np.uint8)
    xa, ya = max(0, x0), max(0, y0)
    xb = min(frame.shape[1], x0 + cw)
    yb = min(frame.shape[0], y0 + ch)
    if xb > xa and yb > ya:
        crop[ya - y0:yb - y0, xa - x0:xb - x0] = frame[ya:yb, xa:xb]
    cv2.rectangle(crop,
                  (int(box[0]) - x0, int(box[1]) - y0),
                  (int(box[0] + box[2]) - x0, int(box[1] + box[3]) - y0),
                  color, 1)
    return cv2.resize(crop, out_size, interpolation=cv2.INTER_NEAREST)


def run_video(stem, out_root, max_frames):
    video = ROOT / "vds" / f"{stem}.mp4"
    det_path = ROOT / "output/autotrack/detections" / f"{stem}.json"
    det_frames = json.loads(det_path.read_text(encoding="utf-8"))["frames"]
    out_dir = out_root / stem
    out_dir.mkdir(parents=True, exist_ok=True)

    params = make_params()
    py = MultiAssocTracker(params)
    cpp = CppTracker(vars(params))

    cap = cv2.VideoCapture(str(video))
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    center = (width * 0.5, height * 0.5)

    panel = 200
    writer = cv2.VideoWriter(str(out_dir / "overlay.mp4"),
                             cv2.VideoWriter_fourcc(*"mp4v"), fps,
                             (width, height + panel))

    frames = id_mismatch = state_mismatch = 0
    box_max = box_sum = 0.0
    box_count = 0
    py_ms = cpp_ms = 0.0
    tracks_sum = tracks_max = 0
    tracking_frames = 0
    seen_ids = set()
    first = None

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if max_frames and frames >= max_frames:
            break
        if frames >= len(det_frames):
            break
        dets = [Detection(xmin=d[0], ymin=d[1], xmax=d[2], ymax=d[3],
                          confidence=d[4], cls=int(d[5]))
                for d in det_frames[frames]]

        t0 = time.perf_counter()
        py.step(frame, dets, image_center=center)
        t1 = time.perf_counter()
        cpp.step(frame, dets, image_center=center)
        t2 = time.perf_counter()
        py_ms += (t1 - t0) * 1000
        cpp_ms += (t2 - t1) * 1000

        a, b = boxes(py.tracks), boxes(cpp.tracks)
        seen_ids.update(a)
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

        n_tracks = len(a)
        tracks_sum += n_tracks
        tracks_max = max(tracks_max, n_tracks)
        if any(v[0] == TRACKING for v in a.values()):
            tracking_frames += 1

        # ---- rendering ----
        canvas = np.zeros((height + panel, width, 3), np.uint8)
        canvas[:height] = frame
        for d in dets:
            cv2.rectangle(canvas, (int(d.xmin), int(d.ymin)),
                          (int(d.xmax), int(d.ymax)), (110, 110, 110), 1)
        for tid, (state, box) in sorted(a.items()):
            color = (255, 140, 30) if state == TRACKING else (170, 110, 40)
            x, y, w, h = (int(round(v)) for v in box)
            cv2.rectangle(canvas, (x - 2, y - 2), (x + w + 2, y + h + 2), color, 1)
        for tid, (state, box) in sorted(b.items()):
            color = (60, 255, 60) if state == TRACKING else (40, 150, 40)
            x, y, w, h = (int(round(v)) for v in box)
            cv2.rectangle(canvas, (x, y), (x + w, y + h), color, 1)
            if state == TRACKING:
                cv2.putText(canvas, str(tid), (x, max(12, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1, cv2.LINE_AA)
        cv2.putText(canvas,
                    f"frame {frames} | old=Python tracks {len(a)} | new=C++ tracks {len(b)} "
                    f"| dets {len(dets)}",
                    (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA)
        cv2.putText(canvas,
                    "blue=old (expanded 2px)  green=new  grey=YOLO detections",
                    (12, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)

        primary_a = max(a.values(), key=lambda v: v[1][2] * v[1][3]) if a else None
        primary_b = max(b.values(), key=lambda v: v[1][2] * v[1][3]) if b else None
        if primary_a is not None:
            crop = zoom_crop(frame, primary_a[1], (192, 144), (255, 140, 30))
            canvas[height + 34:height + 178, 20:212] = crop
            cv2.putText(canvas, "old: Python", (20, height + 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 140, 30), 1, cv2.LINE_AA)
        if primary_b is not None:
            crop = zoom_crop(frame, primary_b[1], (192, 144), (60, 255, 60))
            canvas[height + 34:height + 178, 232:424] = crop
            cv2.putText(canvas, "new: C++", (232, height + 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 255, 60), 1, cv2.LINE_AA)
        common = set(a) & set(b)
        cv2.putText(canvas,
                    f"ids identical: {set(a) == set(b)} | box diff this frame: "
                    f"{(max((max(abs(x - y) for x, y in zip(a[t][1], b[t][1])) for t in common), default=0.0)):.3f} px",
                    (446, height + 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (225, 225, 225), 1, cv2.LINE_AA)
        writer.write(canvas)
        frames += 1
        if frames % 500 == 0:
            print(f"  {stem}: {frames} frames", flush=True)

    cap.release()
    writer.release()
    result = {
        "video": f"{stem}.mp4",
        "frames": frames,
        "id_mismatch_frames": id_mismatch,
        "state_mismatch_frames": state_mismatch,
        "box_mean_abs_diff_px": box_sum / max(1, box_count),
        "box_max_abs_diff_px": box_max,
        "py_ms_per_frame": py_ms / max(1, frames),
        "cpp_ms_per_frame": cpp_ms / max(1, frames),
        "speedup": (py_ms / max(1e-9, cpp_ms)) if cpp_ms > 0 else 0.0,
        "avg_tracks": tracks_sum / max(1, frames),
        "max_tracks_seen": tracks_max,
        "unique_ids": len(seen_ids),
        "frames_with_tracking": tracking_frames,
        "first_divergence": first,
    }
    (out_dir / "summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"  {stem}: frames={frames} id_diff={id_mismatch} state_diff={state_mismatch} "
          f"box_max={box_max:.4f} py={result['py_ms_per_frame']:.3f}ms "
          f"cpp={result['cpp_ms_per_frame']:.3f}ms ids={len(seen_ids)}", flush=True)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", type=Path, default=ROOT / "output/tune_compare_multi")
    parser.add_argument("videos", nargs="*")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    stems = args.videos or ["9", "18", "24", "27", "30", "33", "38", "42"]

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(
            lambda s: run_video(s, args.out, args.max_frames), stems))

    with (args.out / "summary.csv").open("w", newline="") as f:
        keys = ["video", "frames", "id_mismatch_frames", "state_mismatch_frames",
                "box_mean_abs_diff_px", "box_max_abs_diff_px", "py_ms_per_frame",
                "cpp_ms_per_frame", "speedup", "avg_tracks", "max_tracks_seen",
                "unique_ids", "frames_with_tracking"]
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        for r in results:
            w.writerow({k: (f"{v:.6f}" if isinstance(v, float) else v) for k, v in r.items()})

    total_frames = sum(r["frames"] for r in results)
    print("\n== totals")
    for r in results:
        print(f"  {r['video']:8s} frames={r['frames']:5d} id_diff={r['id_mismatch_frames']:3d} "
              f"state_diff={r['state_mismatch_frames']:3d} box_max={r['box_max_abs_diff_px']:.4f} "
              f"py={r['py_ms_per_frame']:6.3f}ms cpp={r['cpp_ms_per_frame']:6.3f}ms "
              f"ids={r['unique_ids']:3d}")
    print(f"  total frames={total_frames} "
          f"id_diff_frames={sum(r['id_mismatch_frames'] for r in results)} "
          f"state_diff_frames={sum(r['state_mismatch_frames'] for r in results)}")
    print(f"  mean python={sum(r['py_ms_per_frame'] * r['frames'] for r in results) / total_frames:.3f} ms/frame")
    print(f"  mean cpp={sum(r['cpp_ms_per_frame'] * r['frames'] for r in results) / total_frames:.3f} ms/frame")


if __name__ == "__main__":
    main()
