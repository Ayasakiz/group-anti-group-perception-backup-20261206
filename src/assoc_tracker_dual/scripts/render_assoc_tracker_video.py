#!/usr/bin/env python3
"""Run AssocTracker on a video and save an annotated MP4."""

from __future__ import annotations

import argparse
import os
import sys
import time
from collections import Counter
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_tracker_core import AssocParams, Detection, TrackerState
from bench_assoc_tracker_video import (
    DetectionMap,
    OfflineYoloDetector,
    load_detections_csv,
    open_video,
    scale_detections,
    synthetic_detections,
)
from assoc_tracker_core import AssocTracker


STATE_NAMES = {
    TrackerState.INITIALIZING: "INIT",
    TrackerState.TRACKING: "TRACKING",
    TrackerState.LOST: "LOST",
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", required=True, help="Input video path.")
    parser.add_argument("--output", default="", help="Output MP4 path.")
    parser.add_argument(
        "--video-backend",
        default="ffmpeg",
        choices=("ffmpeg", "any", "gstreamer"),
        help="OpenCV video backend.",
    )
    parser.add_argument(
        "--detector",
        default="yolo",
        choices=("yolo", "csv", "synthetic", "none"),
        help="Detection source.",
    )
    parser.add_argument("--detections-csv", default="", help="Optional detections CSV.")
    parser.add_argument("--frame-col", default="frame")
    parser.add_argument("--xmin-col", default="xmin")
    parser.add_argument("--ymin-col", default="ymin")
    parser.add_argument("--xmax-col", default="xmax")
    parser.add_argument("--ymax-col", default="ymax")
    parser.add_argument("--conf-col", default="confidence")
    parser.add_argument(
        "--synthetic-box",
        default="center",
        choices=("center", "none"),
        help="Synthetic detections when --detector synthetic is used.",
    )
    parser.add_argument("--synthetic-box-ratio", type=float, default=0.12)
    parser.add_argument("--resize-width", type=int, default=0)
    parser.add_argument("--resize-height", type=int, default=0)
    parser.add_argument("--yolo-pkg", default="yolov5_ros")
    parser.add_argument("--weights", default="")
    parser.add_argument("--data", default="")
    parser.add_argument("--device", default="0")
    parser.add_argument("--dnn", action="store_true")
    parser.add_argument("--half", action="store_true")
    parser.add_argument("--infer-width", type=int, default=1280)
    parser.add_argument("--infer-height", type=int, default=704)
    parser.add_argument("--conf-thres", type=float, default=0.3)
    parser.add_argument("--iou-thres", type=float, default=0.45)
    parser.add_argument("--max-det", type=int, default=100)
    parser.add_argument("--agnostic-nms", dest="agnostic_nms", action="store_true", default=True)
    parser.add_argument("--no-agnostic-nms", dest="agnostic_nms", action="store_false")
    parser.add_argument("--letterbox-auto", action="store_true")
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--hist-h-bins", type=int, default=16)
    parser.add_argument("--hist-s-bins", type=int, default=16)
    parser.add_argument("--hist-inner-ratio", type=float, default=0.7)
    parser.add_argument("--hist-s-min", type=int, default=20)
    parser.add_argument("--hist-v-min", type=int, default=20)
    parser.add_argument("--hist-v-max", type=int, default=240)
    parser.add_argument("--gate-dist-ratio", type=float, default=2.5)
    parser.add_argument("--gate-dist-abs-min", type=float, default=60.0)
    parser.add_argument("--gate-area-ratio-min", type=float, default=0.3)
    parser.add_argument("--gate-area-ratio-max", type=float, default=3.5)
    parser.add_argument("--gate-iou-min", type=float, default=0.0)
    parser.add_argument("--gate-hist-dist", type=float, default=0.85)
    parser.add_argument("--w-dist", type=float, default=0.5)
    parser.add_argument("--w-area", type=float, default=0.2)
    parser.add_argument("--w-hist", type=float, default=0.3)
    parser.add_argument("--w-iou", type=float, default=0.25)
    parser.add_argument("--box-blend-alpha", type=float, default=0.65)
    parser.add_argument("--hist-blend-beta", type=float, default=0.08)
    parser.add_argument("--hist-update-cost-th", type=float, default=0.35)
    parser.add_argument("--init-confirm-frames", type=int, default=3)
    parser.add_argument("--init-strategy", default="confidence", choices=("confidence", "center"))
    parser.add_argument("--init-conf-threshold", type=float, default=0.3)
    parser.add_argument("--init-candidate-max-missed", type=int, default=2)
    parser.add_argument("--init-window-size", type=int, default=12)
    parser.add_argument("--init-required-hits", type=int, default=6)
    parser.add_argument("--max-missed-tracking", type=int, default=18)
    parser.add_argument("--max-lost-frames", type=int, default=40)
    parser.add_argument("--lost-gate-inflate", type=float, default=1.25)
    parser.add_argument("--lost-gate-iou-min", type=float, default=0.0)
    parser.add_argument("--lost-reacquire-confirm-frames", type=int, default=8)
    parser.add_argument("--lost-reacquire-iou-min", type=float, default=0.05)
    parser.add_argument(
        "--lost-box-keep-frames",
        type=int,
        default=6,
        help="Draw the last box for this many LOST frames; -1 keeps old behavior, 0 hides immediately.",
    )
    parser.add_argument("--miss-retry-inflate", type=float, default=1.25)
    parser.add_argument("--tracking-switch-confirm-frames", type=int, default=15)
    parser.add_argument("--tracking-switch-dist-ratio", type=float, default=1.2)
    parser.add_argument("--tracking-switch-dist-abs-min", type=float, default=30.0)
    parser.add_argument("--tracking-switch-iou-min", type=float, default=0.03)
    parser.add_argument("--tracking-switch-candidate-iou-min", type=float, default=0.02)
    parser.set_defaults(use_velocity=False)
    parser.add_argument("--use-velocity", dest="use_velocity", action="store_true")
    parser.add_argument("--no-velocity", dest="use_velocity", action="store_false")
    parser.add_argument("--velocity-lr", type=float, default=0.3)
    parser.add_argument("--draw-detections", action="store_true")
    parser.add_argument("--progress-interval", type=int, default=120)
    return parser.parse_args()


def default_output_path(video_path: Path) -> Path:
    return video_path.with_name("%s_assoc_tracked.mp4" % video_path.stem)


def clamp_box_xywh(
    box: Tuple[float, float, float, float],
    width: int,
    height: int,
) -> Optional[Tuple[int, int, int, int]]:
    x, y, w, h = box
    x1 = max(0, min(width - 1, int(round(x))))
    y1 = max(0, min(height - 1, int(round(y))))
    x2 = max(0, min(width - 1, int(round(x + w))))
    y2 = max(0, min(height - 1, int(round(y + h))))
    if x2 <= x1 or y2 <= y1:
        return None
    return x1, y1, x2, y2


def draw_label(
    frame,
    text: str,
    origin: Tuple[int, int],
    color: Tuple[int, int, int],
    scale: float = 0.55,
) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    thickness = 1
    (tw, th), baseline = cv2.getTextSize(text, font, scale, thickness)
    x, y = origin
    y = max(th + baseline + 4, y)
    cv2.rectangle(frame, (x, y - th - baseline - 4), (x + tw + 6, y + 3), color, -1)
    cv2.putText(
        frame,
        text,
        (x + 3, y - baseline),
        font,
        scale,
        (0, 0, 0),
        thickness,
        cv2.LINE_AA,
    )


def draw_detections(
    frame,
    detections: Sequence[Detection],
    matched_idx: int,
) -> None:
    for i, det in enumerate(detections):
        box = clamp_box_xywh(det.as_xywh(), frame.shape[1], frame.shape[0])
        if box is None:
            continue
        color = (255, 220, 0) if i == matched_idx else (255, 200, 80)
        thickness = 2 if i == matched_idx else 1
        cv2.rectangle(frame, (box[0], box[1]), (box[2], box[3]), color, thickness)


def draw_tracker(
    frame,
    state: TrackerState,
    box: Optional[Tuple[float, float, float, float]],
    confidence: float,
) -> None:
    if box is None:
        return
    clipped = clamp_box_xywh(box, frame.shape[1], frame.shape[0])
    if clipped is None:
        return
    if state == TrackerState.TRACKING:
        color = (40, 240, 80)
    elif state == TrackerState.LOST:
        color = (40, 40, 255)
    else:
        color = (0, 220, 255)
    cv2.rectangle(frame, (clipped[0], clipped[1]), (clipped[2], clipped[3]), color, 2)
    label = "%s %.2f" % (STATE_NAMES.get(state, str(int(state))), confidence)
    draw_label(frame, label, (clipped[0], max(18, clipped[1] - 4)), color, scale=0.5)


def open_writer(output_path: Path, fps: float, width: int, height: int) -> cv2.VideoWriter:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(output_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps if fps > 0.0 else 30.0,
        (width, height),
    )
    if not writer.isOpened():
        raise RuntimeError("Failed to open VideoWriter: %s" % output_path)
    return writer


def build_detections(args: argparse.Namespace) -> Optional[DetectionMap]:
    if args.detections_csv:
        args.detector = "csv"
    if args.detector != "csv":
        return None
    if not args.detections_csv:
        raise ValueError("--detector csv requires --detections-csv")
    return load_detections_csv(
        args.detections_csv,
        args.frame_col,
        args.xmin_col,
        args.ymin_col,
        args.xmax_col,
        args.ymax_col,
        args.conf_col,
    )


def make_launch_params(args: argparse.Namespace) -> AssocParams:
    """Mirror assoc_single_tracker.launch / fused_assoc_tracker_node.py params."""
    params = AssocParams()
    params.hist_h_bins = args.hist_h_bins
    params.hist_s_bins = args.hist_s_bins
    params.hist_inner_ratio = args.hist_inner_ratio
    params.s_min = args.hist_s_min
    params.v_min = args.hist_v_min
    params.v_max = args.hist_v_max
    params.gate_dist_ratio = args.gate_dist_ratio
    params.gate_dist_abs_min = args.gate_dist_abs_min
    params.gate_area_ratio_min = args.gate_area_ratio_min
    params.gate_area_ratio_max = args.gate_area_ratio_max
    params.gate_iou_min = args.gate_iou_min
    params.gate_hist_dist = args.gate_hist_dist
    params.w_dist = args.w_dist
    params.w_area = args.w_area
    params.w_hist = args.w_hist
    params.w_iou = args.w_iou
    params.box_blend_alpha = args.box_blend_alpha
    params.hist_blend_beta = args.hist_blend_beta
    params.hist_update_cost_th = args.hist_update_cost_th
    params.init_confirm_frames = args.init_confirm_frames
    params.init_window_size = args.init_window_size
    params.init_required_hits = args.init_required_hits
    params.max_missed_tracking = args.max_missed_tracking
    params.max_lost_frames = args.max_lost_frames
    params.lost_gate_inflate = args.lost_gate_inflate
    params.lost_gate_iou_min = args.lost_gate_iou_min
    params.lost_reacquire_confirm_frames = args.lost_reacquire_confirm_frames
    params.lost_reacquire_iou_min = args.lost_reacquire_iou_min
    params.miss_retry_inflate = args.miss_retry_inflate
    params.tracking_switch_confirm_frames = args.tracking_switch_confirm_frames
    params.tracking_switch_dist_ratio = args.tracking_switch_dist_ratio
    params.tracking_switch_dist_abs_min = args.tracking_switch_dist_abs_min
    params.tracking_switch_iou_min = args.tracking_switch_iou_min
    params.tracking_switch_candidate_iou_min = args.tracking_switch_candidate_iou_min
    params.init_strategy = args.init_strategy
    params.init_conf_threshold = args.init_conf_threshold
    params.init_candidate_max_missed = args.init_candidate_max_missed
    params.use_velocity = bool(args.use_velocity)
    params.velocity_lr = args.velocity_lr
    return params


def main() -> int:
    args = parse_args()
    video_path = Path(args.video).expanduser()
    if not video_path.exists():
        print("Video not found: %s" % video_path, file=sys.stderr)
        return 2
    output_path = Path(args.output).expanduser() if args.output else default_output_path(video_path)

    try:
        detections_by_frame = build_detections(args)
        yolo_detector = OfflineYoloDetector(args) if args.detector == "yolo" else None
        cap = open_video(video_path, args.video_backend)
    except Exception as exc:
        print("Initialization failed: %s" % exc, file=sys.stderr)
        return 2

    source_fps = cap.get(cv2.CAP_PROP_FPS) or 0.0
    source_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    source_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
    source_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
    output_width = args.resize_width if args.resize_width > 0 else source_width
    output_height = args.resize_height if args.resize_height > 0 else source_height

    try:
        writer = open_writer(output_path, source_fps, output_width, output_height)
    except RuntimeError as exc:
        cap.release()
        print(str(exc), file=sys.stderr)
        return 2

    tracker = AssocTracker(make_launch_params(args))
    state_counts: Counter = Counter()
    detection_counts: Counter = Counter()
    processed_frames = 0
    tracking_frames = 0
    first_tracking = -1
    frame_idx = 0
    start = time.perf_counter()

    print("input=%s" % video_path)
    print("output=%s" % output_path)
    print(
        "source=%dx%d fps=%.3f frames=%d detector=%s"
        % (source_width, source_height, source_fps, source_frames, args.detector)
    )
    print(
        "launch_config=assoc_dual_tracker_fused.launch "
        "conf=%.2f iou=%.2f max_det=%d agnostic_nms=%s infer=%dx%d "
        "init_confirm=%d init_window=%d/%d lost_confirm=%d lost_box_keep=%d "
        "velocity=%s velocity_lr=%.2f"
        % (
            args.conf_thres,
            args.iou_thres,
            args.max_det,
            args.agnostic_nms,
            args.infer_width,
            args.infer_height,
            tracker.p.init_confirm_frames,
            tracker.p.init_required_hits,
            tracker.p.init_window_size,
            tracker.p.lost_reacquire_confirm_frames,
            args.lost_box_keep_frames,
            tracker.p.use_velocity,
            tracker.p.velocity_lr,
        )
    )

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if args.max_frames > 0 and processed_frames >= args.max_frames:
                break

            original_h, original_w = frame.shape[:2]
            sx = sy = 1.0
            if args.resize_width > 0 or args.resize_height > 0:
                target_w = args.resize_width if args.resize_width > 0 else original_w
                target_h = args.resize_height if args.resize_height > 0 else original_h
                frame = cv2.resize(frame, (target_w, target_h), interpolation=cv2.INTER_LINEAR)
                sx = float(target_w) / float(original_w)
                sy = float(target_h) / float(original_h)

            height, width = frame.shape[:2]
            image_center = (width * 0.5, height * 0.5)
            if args.detector == "yolo" and yolo_detector is not None:
                detections = yolo_detector.detect(frame)
            elif args.detector == "csv" and detections_by_frame is not None:
                detections = scale_detections(
                    detections_by_frame.get(frame_idx, []),
                    sx,
                    sy,
                    width,
                    height,
                )
            elif args.detector == "synthetic" and args.synthetic_box == "center":
                detections = synthetic_detections(width, height, args.synthetic_box_ratio)
            else:
                detections = []

            state, box, conf = tracker.step(frame, detections, image_center)
            state_counts[int(state)] += 1
            detection_counts[len(detections)] += 1
            if state == TrackerState.TRACKING:
                tracking_frames += 1
                if first_tracking < 0:
                    first_tracking = frame_idx

            output_box = box
            if state == TrackerState.LOST:
                keep = int(args.lost_box_keep_frames)
                if keep >= 0 and int(tracker.lost_frames) >= keep:
                    output_box = None

            if args.draw_detections:
                matched_idx = tracker.last_match_idx
                draw_detections(frame, detections, matched_idx)
            draw_tracker(frame, state, output_box, conf)
            draw_label(
                frame,
                "frame %d/%d det %d" % (frame_idx, source_frames, len(detections)),
                (10, 24),
                (230, 230, 230),
                scale=0.55,
            )
            writer.write(frame)

            processed_frames += 1
            frame_idx += 1
            if args.progress_interval > 0 and processed_frames % args.progress_interval == 0:
                elapsed = time.perf_counter() - start
                fps = processed_frames / elapsed if elapsed > 0.0 else 0.0
                print(
                    "progress frames=%d/%d fps=%.2f state=%s det=%d"
                    % (
                        processed_frames,
                        source_frames,
                        fps,
                        STATE_NAMES.get(state, str(int(state))),
                        len(detections),
                    ),
                    flush=True,
                )
    finally:
        cap.release()
        writer.release()

    elapsed = time.perf_counter() - start
    print("processed_frames=%d wall_seconds=%.3f" % (processed_frames, elapsed))
    print(
        "state_counts=INIT:%d TRACKING:%d LOST:%d first_tracking_frame=%d tracking_frames=%d"
        % (
            state_counts[int(TrackerState.INITIALIZING)],
            state_counts[int(TrackerState.TRACKING)],
            state_counts[int(TrackerState.LOST)],
            first_tracking,
            tracking_frames,
        )
    )
    if detection_counts:
        common = ", ".join("%d:%d" % (k, v) for k, v in detection_counts.most_common(8))
        print("detections_per_frame_counts=%s" % common)
    print("saved=%s" % output_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
