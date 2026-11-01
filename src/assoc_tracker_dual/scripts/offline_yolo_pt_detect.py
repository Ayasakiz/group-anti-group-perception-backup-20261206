#!/usr/bin/env python3
"""Run the launch-equivalent YOLOv5 .pt detector offline and save detections."""
from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

if sys.platform == "win32":
    pathlib.PosixPath = pathlib.WindowsPath
_original_torch_load = torch.load


def _trusted_torch_load(*args, **kwargs):
    kwargs.setdefault("weights_only", False)
    return _original_torch_load(*args, **kwargs)


torch.load = _trusted_torch_load


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", required=True, type=Path)
    parser.add_argument("--weights", required=True, type=Path)
    parser.add_argument("--data", required=True, type=Path)
    parser.add_argument("--yolov5-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--device", default="0")
    parser.add_argument("--infer-w", type=int, default=1280)
    parser.add_argument("--infer-h", type=int, default=704)
    parser.add_argument("--conf", type=float, default=0.3)
    parser.add_argument("--iou", type=float, default=0.45)
    parser.add_argument("--max-det", type=int, default=30)
    parser.add_argument("--agnostic-nms", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--half", action=argparse.BooleanOptionalAction, default=False)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    root = args.yolov5_root.resolve()
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from models.common import DetectMultiBackend
    from utils.augmentations import letterbox
    from utils.general import non_max_suppression, scale_coords
    from utils.torch_utils import select_device

    device = select_device(args.device)
    model = DetectMultiBackend(str(args.weights), device=device, dnn=False, data=str(args.data))
    img_size = [int(args.infer_h), int(args.infer_w)]
    model.warmup(imgsz=(1, 3, img_size[0], img_size[1]))

    capture = cv2.VideoCapture(str(args.video))
    if not capture.isOpened():
        raise SystemExit(f"cannot open video: {args.video}")
    source_fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    source_frames = int(capture.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    frames = []
    infer_seconds = 0.0
    total_start = time.perf_counter()
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        image = np.array([letterbox(frame, img_size, stride=model.stride, auto=False)[0]])
        image = np.ascontiguousarray(image[..., ::-1].transpose((0, 3, 1, 2)))
        tensor = torch.from_numpy(image).to(device).float() / 255.0
        if tensor.ndim == 3:
            tensor = tensor[None]
        if device.type == "cuda":
            torch.cuda.synchronize(device)
        start = time.perf_counter()
        with torch.no_grad():
            prediction = model(tensor, augment=False, visualize=False)
        prediction = prediction[0] if isinstance(prediction, (list, tuple)) else prediction
        prediction = non_max_suppression(
            prediction,
            float(args.conf),
            float(args.iou),
            classes=None,
            agnostic=args.agnostic_nms,
            max_det=int(args.max_det),
        )[0]
        if device.type == "cuda":
            torch.cuda.synchronize(device)
        infer_seconds += time.perf_counter() - start
        detections = prediction.detach().cpu().numpy()
        if len(detections):
            detections[:, :4] = scale_coords(tensor.shape[2:], detections[:, :4], frame.shape).round()
        frames.append([
            [float(row[0]), float(row[1]), float(row[2]), float(row[3]), float(row[4]), int(row[5])]
            for row in detections
        ])

    capture.release()
    wall_seconds = time.perf_counter() - total_start
    result = {
        "video": str(args.video.resolve()),
        "weights": str(args.weights.resolve()),
        "data": str(args.data.resolve()),
        "source_fps": source_fps,
        "source_frames": source_frames,
        "frames_processed": len(frames),
        "yolo_infer_seconds": infer_seconds,
        "yolo_infer_fps": len(frames) / infer_seconds if infer_seconds else 0.0,
        "wall_seconds": wall_seconds,
        "wall_fps": len(frames) / wall_seconds if wall_seconds else 0.0,
        "params": {
            "img_w": args.infer_w,
            "img_h": args.infer_h,
            "conf": args.conf,
            "iou": args.iou,
            "max_det": args.max_det,
            "agnostic_nms": args.agnostic_nms,
            "device": args.device,
            "half": args.half,
            "dnn": False,
            "letterbox_auto": False,
        },
        "frames": frames,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key != "frames"}, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
