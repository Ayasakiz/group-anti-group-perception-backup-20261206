from __future__ import annotations

from pathlib import Path

from .common import normalize_backend, select_device


def create_detector(*, yolo_backend: str, **kwargs):
    backend = normalize_backend(yolo_backend)
    if backend == "yolov6":
        kwargs.pop("ultralytics_root", None)
        weights = str(kwargs.get("weights", ""))
        suffix = Path(weights).suffix.lower()
        if suffix in (".engine", ".trt", ".plan"):
            from .yolov6_trt_backend import YoloV6TensorRTBackend

            return YoloV6TensorRTBackend(**kwargs)
        from .yolov6_pt_backend import YoloV6PtBackend

        return YoloV6PtBackend(**kwargs)
    if backend in ("yolov8", "yolov10"):
        from .ultralytics_pt_backend import UltralyticsPtBackend

        return UltralyticsPtBackend(**kwargs)
    raise ValueError("Unsupported non-YOLOv5 backend: %s" % yolo_backend)


def runtime_modules(yolo_backend: str):
    return {
        "backend": normalize_backend(yolo_backend),
        "select_device": select_device,
    }
