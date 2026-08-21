#!/usr/bin/env python3
"""Benchmark AssocTracker.step() on a video file with optional offline detection."""

from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path
from typing import DefaultDict, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_tracker_core import AssocParams, AssocTracker, Detection, TrackerState


DetectionMap = Dict[int, List[Detection]]
VIDEO_BACKENDS = {
    "ffmpeg": getattr(cv2, "CAP_FFMPEG", 1900),
    "any": cv2.CAP_ANY,
    "gstreamer": cv2.CAP_GSTREAMER,
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Measure pure assoc_tracker_dual tracker.step() FPS on a video. "
            "Default mode runs YOLO first, then measures only tracker.step()."
        )
    )
    parser.add_argument("--video", required=True, help="Input MP4/video path.")
    parser.add_argument(
        "--video-backend",
        default="ffmpeg",
        choices=tuple(VIDEO_BACKENDS.keys()),
        help="OpenCV video backend. ffmpeg avoids Jetson GStreamer decode crashes.",
    )
    parser.add_argument(
        "--detector",
        default="yolo",
        choices=("yolo", "csv", "synthetic", "none"),
        help="Detection source. yolo runs offline YOLO; csv replays boxes; synthetic is FPS-only.",
    )
    parser.add_argument("--detections-csv", default="", help="Optional per-frame detections CSV.")
    parser.add_argument(
        "--frame-col",
        default="frame",
        help="CSV frame index column name when --detections-csv is used.",
    )
    parser.add_argument("--xmin-col", default="xmin", help="CSV xmin column.")
    parser.add_argument("--ymin-col", default="ymin", help="CSV ymin column.")
    parser.add_argument("--xmax-col", default="xmax", help="CSV xmax column.")
    parser.add_argument("--ymax-col", default="ymax", help="CSV ymax column.")
    parser.add_argument(
        "--conf-col",
        default="confidence",
        help="CSV confidence column; falls back to probability/conf if missing.",
    )
    parser.add_argument(
        "--synthetic-box",
        default="center",
        choices=("center", "none"),
        help="Synthetic detections when no CSV is provided.",
    )
    parser.add_argument(
        "--synthetic-box-ratio",
        type=float,
        default=0.12,
        help="Synthetic box side ratio relative to min(width,height).",
    )
    parser.add_argument("--resize-width", type=int, default=0, help="Resize frames before tracking.")
    parser.add_argument("--resize-height", type=int, default=0, help="Resize frames before tracking.")
    parser.add_argument("--yolo-pkg", default="yolov5_ros", help="ROS package containing src/yolov5.")
    parser.add_argument(
        "--weights",
        default="",
        help="YOLO weights path. Default uses yolov5_ros/xiaobaji_yolov5s_best_2k_int8_640.engine.",
    )
    parser.add_argument("--data", default="", help="YOLO data.yaml path; defaults to <yolo_pkg>/data.yaml.")
    parser.add_argument("--device", default="0", help="YOLO device, e.g. 0 or cpu.")
    parser.add_argument("--dnn", action="store_true", help="Use OpenCV DNN backend for supported weights.")
    parser.add_argument("--half", action="store_true", help="Use FP16 when backend supports it.")
    parser.add_argument("--infer-width", type=int, default=640, help="YOLO inference width.")
    parser.add_argument("--infer-height", type=int, default=640, help="YOLO inference height.")
    parser.add_argument("--conf-thres", type=float, default=0.3, help="YOLO confidence threshold.")
    parser.add_argument("--iou-thres", type=float, default=0.45, help="YOLO NMS IoU threshold.")
    parser.add_argument("--max-det", type=int, default=100, help="YOLO maximum detections per frame.")
    parser.add_argument("--agnostic-nms", action="store_true", help="Use class-agnostic NMS.")
    parser.add_argument("--letterbox-auto", action="store_true", help="Use YOLO letterbox auto padding.")
    parser.add_argument("--max-frames", type=int, default=0, help="Stop after N frames; 0 means all.")
    parser.add_argument("--warmup", type=int, default=20, help="Exclude first N measured frames.")
    parser.add_argument(
        "--repeat-step",
        type=int,
        default=1,
        help="Call tracker.step this many times per decoded frame for micro-benchmarking.",
    )
    parser.add_argument("--init-strategy", default="confidence", choices=("confidence", "center"))
    parser.add_argument("--init-conf-threshold", type=float, default=0.3)
    parser.add_argument("--init-window-size", type=int, default=12)
    parser.add_argument("--init-required-hits", type=int, default=6)
    parser.add_argument("--max-missed-tracking", type=int, default=12)
    parser.add_argument("--max-lost-frames", type=int, default=40)
    parser.add_argument("--gate-iou-min", type=float, default=0.0)
    parser.add_argument("--lost-gate-iou-min", type=float, default=0.0)
    parser.add_argument("--lost-reacquire-confirm-frames", type=int, default=8)
    parser.add_argument("--lost-reacquire-iou-min", type=float, default=0.05)
    parser.add_argument("--w-iou", type=float, default=0.25)
    parser.set_defaults(use_velocity=False)
    parser.add_argument("--use-velocity", dest="use_velocity", action="store_true")
    parser.add_argument("--no-velocity", dest="use_velocity", action="store_false")
    parser.add_argument("--velocity-lr", type=float, default=0.3)
    parser.add_argument("--quiet", action="store_true", help="Print only the summary lines.")
    return parser.parse_args()


def resolve_yolo_path(yolo_pkg: str, value: str, default_name: str) -> str:
    if value:
        return str(Path(value).expanduser())
    try:
        import rospkg

        pkg_path = Path(rospkg.RosPack().get_path(yolo_pkg))
    except Exception:
        workspace_src = Path(__file__).resolve().parents[2]
        pkg_path = workspace_src / yolo_pkg
    return str(pkg_path / default_name)


def load_yolov5_modules(yolo_pkg: str):
    try:
        import rospkg

        pkg_path = Path(rospkg.RosPack().get_path(yolo_pkg))
    except Exception:
        workspace_src = Path(__file__).resolve().parents[2]
        pkg_path = workspace_src / yolo_pkg
    root = pkg_path / "src" / "yolov5"
    if not root.exists():
        raise RuntimeError("YOLO root not found: %s" % root)
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))

    from models.common import DetectMultiBackend
    from utils.augmentations import letterbox
    from utils.general import check_img_size, non_max_suppression, scale_coords
    from utils.torch_utils import select_device

    return {
        "DetectMultiBackend": DetectMultiBackend,
        "check_img_size": check_img_size,
        "letterbox": letterbox,
        "non_max_suppression": non_max_suppression,
        "scale_coords": scale_coords,
        "select_device": select_device,
    }


class OfflineYoloDetector:
    """Small YOLO wrapper that returns assoc_tracker_core.Detection objects."""

    def __init__(self, args: argparse.Namespace) -> None:
        import torch
        import torch.backends.cudnn as cudnn

        self.torch = torch
        modules = load_yolov5_modules(args.yolo_pkg)
        self.letterbox = modules["letterbox"]
        self.non_max_suppression = modules["non_max_suppression"]
        self.scale_coords = modules["scale_coords"]

        weights = resolve_yolo_path(
            args.yolo_pkg,
            args.weights,
            "xiaobaji_yolov5s_best_2k_int8_640.engine",
        )
        data = resolve_yolo_path(args.yolo_pkg, args.data, "data.yaml")
        if not Path(weights).exists():
            raise FileNotFoundError("YOLO weights not found: %s" % weights)
        if not Path(data).exists():
            raise FileNotFoundError("YOLO data file not found: %s" % data)

        self.device = modules["select_device"](str(args.device))
        DetectMultiBackend = modules["DetectMultiBackend"]
        check_img_size = modules["check_img_size"]
        self.model = DetectMultiBackend(
            weights,
            device=self.device,
            dnn=bool(args.dnn),
            data=data,
        )
        self.stride, self.pt, self.jit, self.onnx, self.engine = (
            self.model.stride,
            self.model.pt,
            self.model.jit,
            self.model.onnx,
            self.model.engine,
        )
        self.img_size = check_img_size([args.infer_height, args.infer_width], s=self.stride)
        self.half = bool(args.half)
        self.half &= (
            self.pt or self.jit or self.onnx or self.engine
        ) and self.device.type != "cpu"
        if self.pt or self.jit:
            self.model.model.half() if self.half else self.model.model.float()
        cudnn.benchmark = True

        self.conf_thres = float(args.conf_thres)
        self.iou_thres = float(args.iou_thres)
        self.agnostic_nms = bool(args.agnostic_nms)
        self.max_det = int(args.max_det)
        self.classes = None
        self.letterbox_auto = bool(args.letterbox_auto)

        self.model.warmup(imgsz=(1, 3, self.img_size[0], self.img_size[1]))
        self.weights = weights
        self.data = data

    def detect(self, bgr: np.ndarray) -> List[Detection]:
        with self.torch.no_grad():
            im0 = bgr
            im = np.array([
                self.letterbox(
                    im0,
                    self.img_size,
                    stride=self.stride,
                    auto=self.letterbox_auto,
                )[0]
            ])
            im = im[..., ::-1].transpose((0, 3, 1, 2))
            im = np.ascontiguousarray(im)

            tensor = self.torch.from_numpy(im).to(self.device)
            tensor = tensor.half() if self.half else tensor.float()
            tensor /= 255
            if len(tensor.shape) == 3:
                tensor = tensor[None]

            pred = self.model(tensor, augment=False, visualize=False)
            if isinstance(pred, (list, tuple)):
                pred = pred[0]
            pred = self.non_max_suppression(
                pred,
                self.conf_thres,
                self.iou_thres,
                self.classes,
                self.agnostic_nms,
                max_det=self.max_det,
            )

            det = pred[0].detach().cpu().numpy()
            if len(det):
                det[:, :4] = self.scale_coords(tensor.shape[2:], det[:, :4], im0.shape).round()
            out: List[Detection] = []
            height, width = bgr.shape[:2]
            for xmin, ymin, xmax, ymax, conf, cls in det:
                xmin = max(0.0, min(float(width), float(xmin)))
                ymin = max(0.0, min(float(height), float(ymin)))
                xmax = max(0.0, min(float(width), float(xmax)))
                ymax = max(0.0, min(float(height), float(ymax)))
                if xmax - xmin >= 2.0 and ymax - ymin >= 2.0:
                    out.append(Detection(xmin, ymin, xmax, ymax, float(conf), int(cls)))
            return out


def open_video(path: Path, backend_name: str) -> cv2.VideoCapture:
    backend = VIDEO_BACKENDS[backend_name]
    cap = cv2.VideoCapture(str(path), backend)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(
            "Failed to open video with OpenCV backend '%s': %s" % (backend_name, path)
        )
    return cap


def load_detections_csv(
    path: str,
    frame_col: str,
    xmin_col: str,
    ymin_col: str,
    xmax_col: str,
    ymax_col: str,
    conf_col: str,
) -> DetectionMap:
    detections: DefaultDict[int, List[Detection]] = defaultdict(list)
    with open(path, newline="") as fh:
        reader = csv.DictReader(fh)
        if reader.fieldnames is None:
            raise ValueError("CSV has no header row: %s" % path)

        conf_candidates = [conf_col, "probability", "prob", "conf", "score"]
        actual_conf_col = next((name for name in conf_candidates if name in reader.fieldnames), "")
        required = [frame_col, xmin_col, ymin_col, xmax_col, ymax_col]
        missing = [name for name in required if name not in reader.fieldnames]
        if missing:
            raise ValueError("CSV missing columns %s in %s" % (missing, path))

        for row in reader:
            frame_idx = int(float(row[frame_col]))
            confidence = float(row[actual_conf_col]) if actual_conf_col else 1.0
            detections[frame_idx].append(
                Detection(
                    xmin=float(row[xmin_col]),
                    ymin=float(row[ymin_col]),
                    xmax=float(row[xmax_col]),
                    ymax=float(row[ymax_col]),
                    confidence=confidence,
                    cls=0,
                )
            )
    return dict(detections)


def synthetic_detections(width: int, height: int, ratio: float) -> List[Detection]:
    side = max(4.0, min(width, height) * max(0.001, ratio))
    cx = width * 0.5
    cy = height * 0.5
    return [
        Detection(
            xmin=max(0.0, cx - side * 0.5),
            ymin=max(0.0, cy - side * 0.5),
            xmax=min(float(width), cx + side * 0.5),
            ymax=min(float(height), cy + side * 0.5),
            confidence=1.0,
            cls=0,
        )
    ]


def scale_detections(
    detections: Sequence[Detection],
    sx: float,
    sy: float,
    width: int,
    height: int,
) -> List[Detection]:
    if sx == 1.0 and sy == 1.0:
        return list(detections)
    scaled: List[Detection] = []
    for det in detections:
        xmin = max(0.0, min(float(width), det.xmin * sx))
        ymin = max(0.0, min(float(height), det.ymin * sy))
        xmax = max(0.0, min(float(width), det.xmax * sx))
        ymax = max(0.0, min(float(height), det.ymax * sy))
        if xmax - xmin >= 2.0 and ymax - ymin >= 2.0:
            scaled.append(Detection(xmin, ymin, xmax, ymax, det.confidence, det.cls))
    return scaled


def make_params(args: argparse.Namespace) -> AssocParams:
    params = AssocParams()
    params.init_strategy = args.init_strategy
    params.init_conf_threshold = args.init_conf_threshold
    params.init_window_size = args.init_window_size
    params.init_required_hits = args.init_required_hits
    params.max_missed_tracking = args.max_missed_tracking
    params.max_lost_frames = args.max_lost_frames
    params.gate_iou_min = args.gate_iou_min
    params.lost_gate_iou_min = args.lost_gate_iou_min
    params.lost_reacquire_confirm_frames = args.lost_reacquire_confirm_frames
    params.lost_reacquire_iou_min = args.lost_reacquire_iou_min
    params.w_iou = args.w_iou
    params.use_velocity = bool(args.use_velocity)
    params.velocity_lr = args.velocity_lr
    return params


def percentile(values: Sequence[float], pct: float) -> float:
    if not values:
        return 0.0
    return float(np.percentile(np.asarray(values, dtype=np.float64), pct))


def mean(values: Sequence[float]) -> float:
    return float(np.mean(values)) if values else 0.0


def main() -> int:
    args = parse_args()
    video_path = Path(args.video).expanduser()
    if not video_path.exists():
        print("Video not found: %s" % video_path, file=sys.stderr)
        return 2

    detections_by_frame: Optional[DetectionMap] = None
    if args.detector == "csv" and not args.detections_csv:
        print("--detector csv requires --detections-csv", file=sys.stderr)
        return 2
    if args.detections_csv:
        args.detector = "csv"
    if args.detector == "csv":
        detections_by_frame = load_detections_csv(
            args.detections_csv,
            args.frame_col,
            args.xmin_col,
            args.ymin_col,
            args.xmax_col,
            args.ymax_col,
            args.conf_col,
        )

    yolo_detector: Optional[OfflineYoloDetector] = None
    if args.detector == "yolo":
        try:
            yolo_detector = OfflineYoloDetector(args)
        except Exception as exc:
            print("Failed to initialize YOLO detector: %s" % exc, file=sys.stderr)
            print(
                "Tip: for GPU/TensorRT weights use --device 0 on a CUDA-enabled shell; "
                "for CPU testing use --device cpu with a .pt/.onnx weight, not a .engine file.",
                file=sys.stderr,
            )
            return 2

    try:
        cap = open_video(video_path, args.video_backend)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        print(
            "Tip: this machine's GStreamer path can fail on MP4; default is --video-backend ffmpeg.",
            file=sys.stderr,
        )
        return 2

    source_fps = cap.get(cv2.CAP_PROP_FPS) or 0.0
    source_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    source_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
    source_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)

    tracker = AssocTracker(make_params(args))
    step_times_ms: List[float] = []
    detection_times_ms: List[float] = []
    state_counts: Counter = Counter()
    detection_counts: Counter = Counter()
    decode_start = time.perf_counter()
    measured_step_seconds = 0.0
    processed_frames = 0
    measured_calls = 0
    frame_idx = 0
    last_state = TrackerState.INITIALIZING

    if not args.quiet:
        print("video=%s" % video_path)
        print(
            "source=%dx%d fps=%.3f frames=%d"
            % (source_width, source_height, source_fps, source_frames)
        )
        if args.detector == "yolo" and yolo_detector is not None:
            mode = "yolo:%s" % yolo_detector.weights
        elif args.detector == "csv":
            mode = "csv:%s" % args.detections_csv
        elif args.detector == "synthetic":
            mode = "synthetic:%s" % args.synthetic_box
        else:
            mode = "none"
        print(
            "detector=%s repeat_step=%d warmup=%d video_backend=%s"
            % (mode, args.repeat_step, args.warmup, args.video_backend)
        )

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
            t_det0 = time.perf_counter()
            detections = yolo_detector.detect(frame)
            detection_elapsed = time.perf_counter() - t_det0
            if processed_frames >= args.warmup:
                detection_times_ms.append(detection_elapsed * 1000.0)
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

        detection_counts[len(detections)] += 1

        for _ in range(max(1, args.repeat_step)):
            t0 = time.perf_counter()
            state, _box, _conf = tracker.step(frame, detections, image_center)
            elapsed = time.perf_counter() - t0
            last_state = state
            if processed_frames >= args.warmup:
                measured_step_seconds += elapsed
                step_times_ms.append(elapsed * 1000.0)
                measured_calls += 1

        state_counts[int(last_state)] += 1
        processed_frames += 1
        frame_idx += 1

    cap.release()
    wall_seconds = time.perf_counter() - decode_start

    algo_fps = measured_calls / measured_step_seconds if measured_step_seconds > 0.0 else 0.0
    wall_fps = processed_frames / wall_seconds if wall_seconds > 0.0 else 0.0
    mean_ms = float(np.mean(step_times_ms)) if step_times_ms else 0.0

    print("processed_frames=%d measured_calls=%d" % (processed_frames, measured_calls))
    print("pure_tracker_fps=%.2f mean_step_ms=%.4f" % (algo_fps, mean_ms))
    print(
        "step_ms_p50=%.4f p90=%.4f p99=%.4f max=%.4f"
        % (
            percentile(step_times_ms, 50),
            percentile(step_times_ms, 90),
            percentile(step_times_ms, 99),
            max(step_times_ms) if step_times_ms else 0.0,
        )
    )
    if detection_times_ms:
        print(
            "detector_mean_ms=%.4f detector_p50=%.4f detector_p90=%.4f detector_p99=%.4f"
            % (
                mean(detection_times_ms),
                percentile(detection_times_ms, 50),
                percentile(detection_times_ms, 90),
                percentile(detection_times_ms, 99),
            )
        )
    print("decode_plus_tracker_wall_fps=%.2f wall_seconds=%.3f" % (wall_fps, wall_seconds))
    print(
        "state_counts=INIT:%d TRACKING:%d LOST:%d"
        % (
            state_counts[int(TrackerState.INITIALIZING)],
            state_counts[int(TrackerState.TRACKING)],
            state_counts[int(TrackerState.LOST)],
        )
    )
    if detection_counts:
        common = ", ".join("%d:%d" % (k, v) for k, v in detection_counts.most_common(8))
        print("detections_per_frame_counts=%s" % common)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
