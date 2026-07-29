#!/usr/bin/env python3
"""Run MultiAssocTracker on a video and save an annotated MP4."""

from __future__ import annotations

import argparse
import os
import sys
import time
from collections import Counter
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

np.bool = np.bool_  # compatibility with TensorRT/older YOLO helpers

_HERE = os.path.dirname(os.path.realpath(__file__))
_PKG_DIR = os.path.dirname(_HERE)
_SRC_DIR = os.path.dirname(_PKG_DIR)
_ASSOC_SCRIPTS_DIR = os.path.join(_SRC_DIR, "assoc_tracker_dual", "scripts")
for _path in (_HERE, _ASSOC_SCRIPTS_DIR):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from assoc_tracker_core import Detection, TrackerState  # noqa: E402
from bench_assoc_tracker_video import (  # noqa: E402
    DetectionMap,
    OfflineYoloDetector,
    load_detections_csv,
    open_video,
    scale_detections,
    synthetic_detections,
)
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402


STATE_NAMES = {
    TrackerState.INITIALIZING: "INIT",
    TrackerState.TRACKING: "TRACKING",
    TrackerState.LOST: "LOST",
}

STATE_COLORS = {
    TrackerState.INITIALIZING: (0, 220, 255),
    TrackerState.TRACKING: (40, 240, 80),
    TrackerState.LOST: (40, 40, 255),
}

TRACK_COLORS: List[Tuple[int, int, int]] = [
    (0, 200, 255),
    (255, 128, 0),
    (0, 210, 0),
    (255, 0, 200),
    (255, 255, 0),
    (0, 255, 255),
    (200, 100, 255),
    (80, 180, 255),
    (255, 200, 100),
    (180, 255, 100),
]


def parse_args(default_profile: str = "standard") -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--association-profile",
        choices=("standard", "small-target"),
        default=default_profile,
    )
    parser.add_argument("--video", required=True)
    parser.add_argument("--output", default="")
    parser.add_argument("--video-backend", default="ffmpeg", choices=("ffmpeg", "any", "gstreamer"))
    parser.add_argument("--detector", default="yolo", choices=("yolo", "csv", "synthetic", "none"))
    parser.add_argument("--detections-csv", default="")
    parser.add_argument("--frame-col", default="frame")
    parser.add_argument("--xmin-col", default="xmin")
    parser.add_argument("--ymin-col", default="ymin")
    parser.add_argument("--xmax-col", default="xmax")
    parser.add_argument("--ymax-col", default="ymax")
    parser.add_argument("--conf-col", default="confidence")
    parser.add_argument("--synthetic-box", default="center", choices=("center", "none"))
    parser.add_argument("--synthetic-box-ratio", type=float, default=0.12)
    parser.add_argument("--resize-width", type=int, default=0)
    parser.add_argument("--resize-height", type=int, default=0)

    parser.add_argument("--yolo-pkg", default="yolov5_ros")
    parser.add_argument(
        "--weights",
        default="/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.8w_704_1280.engine",
    )
    parser.add_argument("--data", default="/home/ubuntu/catkin_ws/src/yolov5_ros/data.yaml")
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
    parser.add_argument("--init-window-size", type=int, default=12)
    parser.add_argument("--init-required-hits", type=int, default=6)
    parser.add_argument("--max-missed-tracking", type=int, default=18)
    parser.add_argument("--max-lost-frames", type=int, default=40)
    parser.add_argument("--lost-gate-inflate", type=float, default=1.25)
    parser.add_argument("--lost-gate-iou-min", type=float, default=0.0)
    parser.add_argument("--lost-reacquire-confirm-frames", type=int, default=8)
    parser.add_argument("--lost-reacquire-iou-min", type=float, default=0.05)
    parser.add_argument("--miss-retry-inflate", type=float, default=1.25)
    parser.add_argument("--tracking-switch-confirm-frames", type=int, default=15)
    parser.add_argument("--tracking-switch-dist-ratio", type=float, default=1.2)
    parser.add_argument("--tracking-switch-dist-abs-min", type=float, default=30.0)
    parser.add_argument("--tracking-switch-iou-min", type=float, default=0.03)
    parser.add_argument("--tracking-switch-candidate-iou-min", type=float, default=0.02)
    parser.add_argument("--init-strategy", default="confidence", choices=("confidence", "center"))
    parser.add_argument("--init-conf-threshold", type=float, default=0.3)
    parser.add_argument("--init-candidate-max-missed", type=int, default=2)
    parser.set_defaults(use_velocity=False)
    parser.add_argument("--use-velocity", dest="use_velocity", action="store_true")
    parser.add_argument("--no-velocity", dest="use_velocity", action="store_false")
    parser.add_argument("--velocity-lr", type=float, default=0.3)

    parser.add_argument("--max-tracks", type=int, default=16)
    parser.add_argument("--max-candidates", type=int, default=32)
    parser.add_argument("--new-track-iou-thresh", type=float, default=0.3)
    parser.add_argument("--candidate-max-idle", type=int, default=6)
    parser.add_argument("--candidate-assoc-inflate", type=float, default=1.2)
    parser.add_argument("--primary-strategy", default="confidence", choices=("confidence", "area", "oldest"))
    parser.set_defaults(small_target_adaptive=True)
    parser.add_argument("--small-target-adaptive", dest="small_target_adaptive", action="store_true")
    parser.add_argument("--no-small-target-adaptive", dest="small_target_adaptive", action="store_false")
    parser.add_argument("--small-target-area-low", type=float, default=256.0)
    parser.add_argument("--small-target-area-high", type=float, default=1600.0)

    parser.add_argument("--lost-box-keep-frames", type=int, default=6)
    parser.add_argument(
        "--selected-target-id",
        type=int,
        default=0,
        help="Simulate an external selected_target_id request. <=0 uses auto selection.",
    )
    parser.set_defaults(auto_select_target=True)
    parser.add_argument("--auto-select-target", dest="auto_select_target", action="store_true")
    parser.add_argument("--no-auto-select-target", dest="auto_select_target", action="store_false")
    parser.add_argument(
        "--auto-select-hold-lost-frames",
        type=int,
        default=-999,
        help="Hold an auto-selected LOST target for this many frames. Default follows --lost-box-keep-frames.",
    )
    parser.add_argument(
        "--label-mode",
        default="compact",
        choices=("compact", "full", "none"),
        help="Track label style. compact shows only small #id; full shows state/conf.",
    )
    parser.add_argument("--draw-detections", action="store_true")
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--progress-interval", type=int, default=120)
    return parser.parse_args()


def default_output_path(video_path: Path) -> Path:
    return Path("/home/ubuntu/catkin_ws/src/mul_track") / ("%s_mul_track.mp4" % video_path.stem)


def make_params(args: argparse.Namespace) -> MultiAssocParams:
    if args.association_profile == "small-target":
        from multi_assoc_tracker_core_small_target import MultiAssocParams as Params
    else:
        Params = MultiAssocParams
    params = Params()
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
    params.max_tracks = args.max_tracks
    params.max_candidates = args.max_candidates
    params.new_track_iou_thresh = args.new_track_iou_thresh
    params.candidate_max_idle = args.candidate_max_idle
    params.candidate_assoc_inflate = args.candidate_assoc_inflate
    params.primary_strategy = args.primary_strategy
    if args.association_profile == "small-target":
        params.small_target_adaptive = bool(args.small_target_adaptive)
        params.small_target_area_low = float(args.small_target_area_low)
        params.small_target_area_high = float(args.small_target_area_high)
    return params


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


def load_csv_if_needed(args: argparse.Namespace) -> Optional[DetectionMap]:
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


def color_for_id(track_id: int) -> Tuple[int, int, int]:
    if track_id <= 0:
        return (220, 220, 220)
    return TRACK_COLORS[(track_id - 1) % len(TRACK_COLORS)]


def draw_label(
    frame: np.ndarray,
    text: str,
    origin: Tuple[int, int],
    color: Tuple[int, int, int],
    scale: float = 0.5,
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


def draw_text_outline(
    frame: np.ndarray,
    text: str,
    origin: Tuple[int, int],
    color: Tuple[int, int, int],
    scale: float = 0.4,
) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    x, y = origin
    cv2.putText(frame, text, (x, y), font, scale, (0, 0, 0), 2, cv2.LINE_AA)
    cv2.putText(frame, text, (x, y), font, scale, color, 1, cv2.LINE_AA)


def draw_detections(frame: np.ndarray, detections: Sequence[Detection]) -> None:
    for det in detections:
        clipped = clamp_box_xywh(det.as_xywh(), frame.shape[1], frame.shape[0])
        if clipped is None:
            continue
        cv2.rectangle(frame, (clipped[0], clipped[1]), (clipped[2], clipped[3]), (240, 240, 240), 1)


def draw_tracks(
    frame: np.ndarray,
    snapshot: Sequence[Dict[str, object]],
    primary_id: int,
    lost_box_keep_frames: int,
    label_mode: str,
) -> None:
    for item in snapshot:
        box = item.get("box")
        if box is None:
            continue
        state = TrackerState(int(item["state"]))
        lost_frames = int(item.get("lost_frames", 0))
        if state == TrackerState.LOST and lost_box_keep_frames >= 0 and lost_frames >= lost_box_keep_frames:
            continue
        clipped = clamp_box_xywh(box, frame.shape[1], frame.shape[0])  # type: ignore[arg-type]
        if clipped is None:
            continue

        track_id = int(item["id"])
        color = color_for_id(track_id) if state == TrackerState.TRACKING else STATE_COLORS[state]
        thickness = 3 if track_id == primary_id and state == TrackerState.TRACKING else 2
        cv2.rectangle(frame, (clipped[0], clipped[1]), (clipped[2], clipped[3]), color, thickness)
        if label_mode == "full":
            label = "#%d %s %.2f" % (
                track_id,
                STATE_NAMES.get(state, str(int(state))),
                float(item["confidence"]),
            )
            draw_label(frame, label, (clipped[0], max(18, clipped[1] - 4)), color, scale=0.42)
        elif label_mode == "compact":
            lx = max(0, min(frame.shape[1] - 20, clipped[0] + 2))
            ly = max(12, clipped[1] - 3)
            draw_text_outline(frame, "#%d" % track_id, (lx, ly), color, scale=0.38)


def draw_center_crosshair(frame: np.ndarray) -> None:
    height, width = frame.shape[:2]
    cx = width // 2
    cy = height // 2
    cv2.line(frame, (cx - 10, cy), (cx + 10, cy), (0, 0, 255), 2, cv2.LINE_AA)
    cv2.line(frame, (cx, cy - 10), (cx, cy + 10), (0, 0, 255), 2, cv2.LINE_AA)


def track_is_selectable(track, hold_lost_frames: int) -> bool:
    if track is None or not track.has_box:
        return False
    if track.state == TrackerState.TRACKING:
        return True
    if track.state == TrackerState.LOST:
        return hold_lost_frames < 0 or int(track.lost_frames) < int(hold_lost_frames)
    return False


def select_primary_track(
    tracker: MultiAssocTracker,
    requested_target_id: int,
    active_target_id: int,
    auto_select_target: bool,
    hold_lost_frames: int,
):
    if requested_target_id > 0:
        active_target_id = int(requested_target_id)
        return tracker.track_by_id(requested_target_id), active_target_id, "requested"

    if not auto_select_target:
        return None, 0, "disabled"

    current = tracker.track_by_id(active_target_id)
    if track_is_selectable(current, hold_lost_frames):
        return current, int(active_target_id), "hold"

    candidates = [
        track
        for track in tracker.tracks
        if track.has_box and track.state == TrackerState.TRACKING
    ]
    if not candidates:
        return None, 0, "none"

    selected = max(candidates, key=lambda t: (float(t.confidence), int(t.hits), -int(t.id)))
    return selected, int(selected.id), "auto"


def main(default_profile: str = "standard") -> int:
    args = parse_args(default_profile)
    video_path = Path(args.video).expanduser()
    if not video_path.exists():
        print("Video not found: %s" % video_path, file=sys.stderr)
        return 2
    output_path = Path(args.output).expanduser() if args.output else default_output_path(video_path)

    try:
        detections_by_frame = load_csv_if_needed(args)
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

    params = make_params(args)
    if args.association_profile == "small-target":
        from multi_assoc_tracker_core_small_target import MultiAssocTracker as Tracker
    else:
        Tracker = MultiAssocTracker
    tracker = Tracker(params)
    state_counts: Counter = Counter()
    detection_counts: Counter = Counter()
    track_count_hist: Counter = Counter()
    requested_target_id = max(0, int(args.selected_target_id))
    active_target_id = requested_target_id
    hold_lost_frames = (
        int(args.lost_box_keep_frames)
        if int(args.auto_select_hold_lost_frames) == -999
        else int(args.auto_select_hold_lost_frames)
    )
    processed_frames = 0
    frame_idx = 0
    start = time.perf_counter()

    print("input=%s" % video_path)
    print("output=%s" % output_path)
    print(
        "source=%dx%d fps=%.3f frames=%d detector=%s"
        % (source_width, source_height, source_fps, source_frames, args.detector)
    )
    print(
        "launch_params=yolo_pkg=%s weights=%s conf=%.2f iou=%.2f infer=%dx%d "
        "init_window=%d/%d max_tracks=%d selected_id=%d auto_select=%s hold_lost=%d"
        % (
            args.yolo_pkg,
            args.weights,
            args.conf_thres,
            args.iou_thres,
            args.infer_width,
            args.infer_height,
            args.init_required_hits,
            args.init_window_size,
            args.max_tracks,
            requested_target_id,
            bool(args.auto_select_target),
            hold_lost_frames,
        )
    )
    print("association_profile=%s" % args.association_profile)
    if args.association_profile == "small-target":
        print(
            "small_target_adaptive=%s area_low=%.1f area_high=%.1f"
            % (
                bool(args.small_target_adaptive),
                float(args.small_target_area_low),
                float(args.small_target_area_high),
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

            tracker.step(frame, detections, image_center)
            primary, active_target_id, selection_source = select_primary_track(
                tracker,
                requested_target_id,
                active_target_id,
                bool(args.auto_select_target),
                hold_lost_frames,
            )
            primary_id = int(primary.id) if primary is not None else 0
            selected_id = int(primary.id) if primary is not None else int(active_target_id)
            snapshot = tracker.snapshot(selected_track_id=selected_id)

            for item in snapshot:
                state_counts[int(item["state"])] += 1
            detection_counts[len(detections)] += 1
            track_count_hist[len(snapshot)] += 1

            if args.draw_detections:
                draw_detections(frame, detections)
            draw_tracks(frame, snapshot, primary_id, args.lost_box_keep_frames, args.label_mode)
            draw_center_crosshair(frame)
            draw_label(
                frame,
                "frame %d/%d det %d tracks %d primary #%d %s"
                % (
                    frame_idx,
                    source_frames,
                    len(detections),
                    len(snapshot),
                    primary_id,
                    selection_source,
                ),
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
                    "progress frames=%d/%d fps=%.2f det=%d tracks=%d"
                    % (processed_frames, source_frames, fps, len(detections), len(snapshot)),
                    flush=True,
                )
    finally:
        cap.release()
        writer.release()

    elapsed = time.perf_counter() - start
    print("processed_frames=%d wall_seconds=%.3f" % (processed_frames, elapsed))
    print(
        "track_state_counts=INIT:%d TRACKING:%d LOST:%d"
        % (
            state_counts[int(TrackerState.INITIALIZING)],
            state_counts[int(TrackerState.TRACKING)],
            state_counts[int(TrackerState.LOST)],
        )
    )
    if detection_counts:
        print(
            "detections_per_frame_counts=%s"
            % ", ".join("%d:%d" % (k, v) for k, v in detection_counts.most_common(8))
        )
    if track_count_hist:
        print(
            "tracks_per_frame_counts=%s"
            % ", ".join("%d:%d" % (k, v) for k, v in track_count_hist.most_common(8))
        )
    print("saved=%s" % output_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
