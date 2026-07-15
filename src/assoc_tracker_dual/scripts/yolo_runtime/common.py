from __future__ import annotations

import math
import sys
from copy import copy
from pathlib import Path
from typing import Any, Iterable, List, Optional, Sequence

import numpy as np
import torch


def add_sys_path(path: Path) -> None:
    path = Path(path).resolve()
    if str(path) in sys.path:
        sys.path.remove(str(path))
    sys.path.insert(0, str(path))


def normalize_backend(name: Any) -> str:
    value = str(name or "yolov5").strip().lower()
    aliases = {
        "v5": "yolov5",
        "yolo5": "yolov5",
        "v6": "yolov6",
        "yolo6": "yolov6",
        "yolov6_ros": "yolov6",
        "v8": "yolov8",
        "yolo8": "yolov8",
        "yolov8_ros": "yolov8",
        "yolov8_ir": "yolov8",
        "ir_yolov8": "yolov8",
        "ultralytics": "yolov8",
        "v10": "yolov10",
        "yolo10": "yolov10",
        "yolov10_ros": "yolov10",
    }
    return aliases.get(value, value)


def select_device(device_name: Any = "") -> torch.device:
    value = str(device_name or "").strip().lower()
    if value in ("", "none", "auto"):
        return torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    if value == "cpu":
        return torch.device("cpu")
    if value.startswith("cuda"):
        return torch.device(value if torch.cuda.is_available() else "cpu")
    if value.isdigit():
        return torch.device("cuda:%s" % value if torch.cuda.is_available() else "cpu")
    return torch.device(value)


def make_divisible(x: int, divisor: int) -> int:
    return int(math.ceil(float(x) / float(divisor)) * divisor)


def check_img_size(img_size: Sequence[int], stride: int = 32) -> List[int]:
    if isinstance(img_size, int):
        h = w = int(img_size)
    else:
        h, w = int(img_size[0]), int(img_size[1])
    return [make_divisible(h, int(stride)), make_divisible(w, int(stride))]


def parse_classes(value: Any) -> Optional[List[int]]:
    if value is None:
        return None
    if isinstance(value, str):
        value = value.strip()
        if not value or value.lower() in ("all", "none"):
            return None
        return [int(v.strip()) for v in value.split(",") if v.strip()]
    if isinstance(value, Iterable):
        out = [int(v) for v in value]
        return out if out else None
    return [int(value)]


def parse_names(value: Any = None, data: Any = None, fallback: str = "UAV"):
    if value:
        if isinstance(value, dict):
            return {int(k): str(v) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            return [str(v) for v in value]
        text = str(value).strip()
        if text:
            return [v.strip() for v in text.split(",") if v.strip()]

    data_path = Path(str(data)).expanduser() if data else None
    if data_path and data_path.exists():
        try:
            import yaml

            with data_path.open("r", encoding="utf-8") as f:
                data_yaml = yaml.safe_load(f) or {}
            names = data_yaml.get("names")
            if isinstance(names, dict):
                return {int(k): str(v) for k, v in names.items()}
            if isinstance(names, (list, tuple)):
                return [str(v) for v in names]
        except Exception:
            pass

    return [fallback]


def clone_names(names):
    return copy(names) if isinstance(names, dict) else list(names)


def scale_boxes(img_shape, boxes: torch.Tensor, original_shape):
    if boxes.numel() == 0:
        return boxes
    gain = min(float(img_shape[0]) / float(original_shape[0]), float(img_shape[1]) / float(original_shape[1]))
    pad_x = (float(img_shape[1]) - float(original_shape[1]) * gain) / 2.0
    pad_y = (float(img_shape[0]) - float(original_shape[0]) * gain) / 2.0
    boxes[:, [0, 2]] -= pad_x
    boxes[:, [1, 3]] -= pad_y
    boxes[:, :4] /= gain
    boxes[:, 0].clamp_(0, original_shape[1])
    boxes[:, 1].clamp_(0, original_shape[0])
    boxes[:, 2].clamp_(0, original_shape[1])
    boxes[:, 3].clamp_(0, original_shape[0])
    return boxes


def empty_detections() -> np.ndarray:
    return np.zeros((0, 6), dtype=np.float32)


def detections_to_numpy(det) -> np.ndarray:
    if det is None:
        return empty_detections()
    if isinstance(det, torch.Tensor):
        if det.numel() == 0:
            return empty_detections()
        return det.detach().cpu().numpy().astype(np.float32, copy=False)
    det = np.asarray(det)
    if det.size == 0:
        return empty_detections()
    return det.astype(np.float32, copy=False).reshape(-1, det.shape[-1])[:, :6]
