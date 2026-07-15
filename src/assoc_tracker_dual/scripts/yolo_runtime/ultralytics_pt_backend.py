from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import rospkg
import sys
import torch

from .common import add_sys_path, empty_detections, parse_classes, parse_names


class UltralyticsPtBackend:
    def __init__(
        self,
        *,
        name: str,
        modules,
        weights: str,
        data: str,
        device,
        dnn: bool,
        half: bool,
        inference_size_h: int,
        inference_size_w: int,
        conf_thres: float,
        iou_thres: float,
        agnostic_nms: bool,
        max_det: int,
        classes,
        letterbox_auto: bool,
        profile_infer: bool = False,
        profile_sync_cuda: bool = True,
        names=None,
        ultralytics_root: str = "",
    ) -> None:
        self.name = name
        self.modules = modules
        self.weights = str(weights)
        self.data = data
        self.device = device
        self.conf_thres = float(conf_thres)
        self.iou_thres = float(iou_thres)
        self.agnostic_nms = bool(agnostic_nms)
        self.max_det = int(max_det)
        self.classes = parse_classes(classes)
        self.letterbox_auto = bool(letterbox_auto)
        self.profile_infer = bool(profile_infer)
        self.profile_sync_cuda = bool(profile_sync_cuda)
        self.last_profile = {}
        self.img_size = [int(inference_size_h), int(inference_size_w)]
        self.half = bool(half) and self.device.type != "cpu"
        self.pt, self.jit, self.onnx, self.engine = True, False, False, False

        root = self._resolve_ultralytics_root(ultralytics_root)
        if not root.exists():
            raise RuntimeError("Ultralytics source root not found: %s" % root)
        self.ultralytics_root = str(root)
        self._clear_loaded_ultralytics(root)
        add_sys_path(root)
        self._add_custom_extension_paths(root)

        from ultralytics import YOLO

        self.model = YOLO(self.weights)
        self.names = parse_names(names, data=data)
        model_names = getattr(self.model, "names", None)
        if not names and model_names:
            self.names = model_names
        self._warmup()

    @torch.no_grad()
    def infer(self, bgr: np.ndarray):
        profile = self.profile_infer
        total_t0 = time.perf_counter() if profile else 0.0
        t0 = total_t0

        results = self.model.predict(
            source=bgr,
            imgsz=(self.img_size[0], self.img_size[1]),
            conf=self.conf_thres,
            iou=self.iou_thres,
            max_det=self.max_det,
            classes=self.classes,
            agnostic_nms=self.agnostic_nms,
            device=self._device_arg(),
            half=self.half,
            verbose=False,
        )
        if not results:
            return empty_detections()
        boxes = getattr(results[0], "boxes", None)
        if boxes is None or len(boxes) == 0:
            det = empty_detections()
        else:
            xyxy = boxes.xyxy.detach().cpu().numpy()
            conf = boxes.conf.detach().cpu().numpy().reshape(-1, 1)
            cls = boxes.cls.detach().cpu().numpy().reshape(-1, 1)
            det = np.concatenate((xyxy, conf, cls), axis=1).astype(np.float32, copy=False)
        if profile:
            elapsed = (time.perf_counter() - total_t0) * 1000.0
            self.last_profile = {
                "preprocess": 0.0,
                "forward": elapsed,
                "nms": 0.0,
                "to_cpu": 0.0,
                "scale": 0.0,
                "boxes": int(len(det)),
                "total": elapsed,
            }
        return det

    def class_name(self, class_id: int) -> str:
        try:
            if isinstance(self.names, dict):
                return str(self.names.get(class_id, class_id))
            if 0 <= class_id < len(self.names):
                return str(self.names[class_id])
        except Exception:
            pass
        return str(class_id)

    def _backend_name(self) -> str:
        return "ultralytics-pt"

    @staticmethod
    def _resolve_ultralytics_root(root_param: str) -> Path:
        if root_param:
            root = Path(str(root_param)).expanduser().resolve()
            if (root / "__init__.py").exists() and root.name == "ultralytics":
                return root.parent
            return root
        return Path(rospkg.RosPack().get_path("yolov10_ros")) / "src" / "ultralytics"

    @staticmethod
    def _clear_loaded_ultralytics(root: Path) -> None:
        current_root = str(root.resolve())
        loaded_root = None
        module = sys.modules.get("ultralytics")
        module_file = getattr(module, "__file__", "") if module is not None else ""
        if module_file:
            loaded_root = str(Path(module_file).resolve())
        if loaded_root and loaded_root.startswith(current_root):
            return
        for name in list(sys.modules):
            if name == "ultralytics" or name.startswith("ultralytics."):
                del sys.modules[name]

    @staticmethod
    def _add_custom_extension_paths(root: Path) -> None:
        ops_root = root / "ultralytics" / "nn" / "modules" / "model_WaveAdapter" / "ops"
        if not ops_root.exists():
            return
        add_sys_path(ops_root)
        build_root = ops_root / "build"
        if build_root.exists():
            for path in sorted(build_root.glob("lib.*")):
                if path.is_dir():
                    add_sys_path(path)

    def _device_arg(self) -> str:
        if self.device.type == "cuda":
            index = self.device.index if self.device.index is not None else 0
            return str(index)
        return str(self.device)

    def _warmup(self) -> None:
        try:
            dummy = np.zeros((self.img_size[0], self.img_size[1], 3), dtype=np.uint8)
            self.model.predict(
                source=dummy,
                imgsz=(self.img_size[0], self.img_size[1]),
                conf=self.conf_thres,
                iou=self.iou_thres,
                max_det=1,
                device=self._device_arg(),
                half=self.half,
                verbose=False,
            )
            if self.device.type == "cuda" and torch.cuda.is_available():
                torch.cuda.synchronize(self.device)
        except Exception:
            pass
