"""Shared embedded YOLO runtime used by fused tracker nodes."""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

np.bool = np.bool_  # compatibility with older TensorRT/NumPy combinations

import rospkg
import rospy
import torch

from yolo_runtime.common import parse_classes


def _backend_from_yolo_pkg(yolo_pkg: str) -> str:
    name = str(yolo_pkg or "").strip().lower()
    aliases = {
        "yolov5": "yolov5",
        "yolov5_ros": "yolov5",
        "yolov5_tph": "yolov5",
        "yolov5_tph_ros": "yolov5",
        "yolov6": "yolov6",
        "yolov6_ros": "yolov6",
        "yolov8": "yolov8",
        "yolov8_ros": "yolov8",
        "yolov8_ir": "yolov8",
        "ir_yolov8": "yolov8",
        "ultralytics": "yolov8",
        "yolov10": "yolov10",
        "yolov10_ros": "yolov10",
    }
    backend = aliases.get(name)
    if backend is None:
        raise RuntimeError(
            "Unsupported yolo_pkg '%s'. Expected one of: yolov5_ros, "
            "yolov5_tph_ros, yolov6_ros, yolov8_ir, yolov10_ros" % yolo_pkg
        )
    return backend


def _load_yolov5_modules(yolo_pkg: str):
    backend = _backend_from_yolo_pkg(yolo_pkg)
    if backend != "yolov5":
        from yolo_runtime.factory import runtime_modules

        return runtime_modules(backend)

    pkg_path = Path(rospkg.RosPack().get_path(yolo_pkg))
    root = pkg_path / "src" / "yolov5"
    if not root.exists():
        raise RuntimeError("YOLO root not found: %s" % root)
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))

    from models.common import DetectMultiBackend
    from utils.augmentations import letterbox
    from utils.general import check_img_size, non_max_suppression, scale_coords
    from utils.plots import Annotator, colors
    from utils.torch_utils import select_device

    return {
        "backend": "yolov5",
        "DetectMultiBackend": DetectMultiBackend,
        "Annotator": Annotator,
        "colors": colors,
        "check_img_size": check_img_size,
        "letterbox": letterbox,
        "non_max_suppression": non_max_suppression,
        "scale_coords": scale_coords,
        "select_device": select_device,
    }


class EmbeddedYolo:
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

        backend = str(modules.get("backend", "yolov5"))
        if backend != "yolov5":
            from yolo_runtime.factory import create_detector

            self.impl = create_detector(
                yolo_backend=backend,
                name=name,
                modules=modules,
                weights=weights,
                data=data,
                device=device,
                dnn=dnn,
                half=half,
                inference_size_h=inference_size_h,
                inference_size_w=inference_size_w,
                conf_thres=conf_thres,
                iou_thres=iou_thres,
                agnostic_nms=agnostic_nms,
                max_det=max_det,
                classes=classes,
                letterbox_auto=letterbox_auto,
                profile_infer=profile_infer,
                profile_sync_cuda=profile_sync_cuda,
                ultralytics_root=ultralytics_root,
            )
            self.names = getattr(self.impl, "names", [])
            self.pt = getattr(self.impl, "pt", False)
            self.jit = getattr(self.impl, "jit", False)
            self.onnx = getattr(self.impl, "onnx", False)
            self.engine = getattr(self.impl, "engine", False)
            self.img_size = getattr(
                self.impl,
                "img_size",
                [int(inference_size_h), int(inference_size_w)],
            )
            self.half = getattr(self.impl, "half", False)
            return

        self.impl = None
        DetectMultiBackend = modules["DetectMultiBackend"]
        check_img_size = modules["check_img_size"]

        self.model = DetectMultiBackend(
            self.weights,
            device=self.device,
            dnn=bool(dnn),
            data=self.data,
        )
        self.stride, self.names, self.pt, self.jit, self.onnx, self.engine = (
            self.model.stride,
            self.model.names,
            self.model.pt,
            self.model.jit,
            self.model.onnx,
            self.model.engine,
        )

        requested_img_size = check_img_size(
            [int(inference_size_h), int(inference_size_w)], s=self.stride
        )
        self.img_size = requested_img_size
        engine_img_size = self._static_engine_img_size()
        if engine_img_size is not None:
            if requested_img_size != engine_img_size:
                rospy.logwarn(
                    "[EmbeddedYolo] TensorRT engine %s has fixed input %dx%d; "
                    "overriding requested input %dx%d",
                    self.weights,
                    engine_img_size[1],
                    engine_img_size[0],
                    requested_img_size[1],
                    requested_img_size[0],
                )
            self.img_size = engine_img_size
        self.half = bool(half)
        self.half &= (
            self.pt or self.jit or self.onnx or self.engine
        ) and self.device.type != "cpu"
        if self.pt or self.jit:
            self.model.model.half() if self.half else self.model.model.float()

        self.model.warmup(imgsz=(1, 3, self.img_size[0], self.img_size[1]))

    def _static_engine_img_size(self):
        if not self.engine or getattr(self.model, "dynamic", False):
            return None
        bindings = getattr(self.model, "bindings", None)
        input_name = getattr(self.model, "trt_input_name", None)
        if not bindings or not input_name or input_name not in bindings:
            return None
        shape = tuple(getattr(bindings[input_name], "shape", ()))
        if len(shape) != 4:
            return None
        h, w = int(shape[2]), int(shape[3])
        if h <= 0 or w <= 0:
            return None
        return [h, w]

    @torch.no_grad()
    def infer(self, bgr: np.ndarray):
        if self.impl is not None:
            det = self.impl.infer(bgr)
            self.last_profile = getattr(self.impl, "last_profile", {}) or {}
            return det

        letterbox = self.modules["letterbox"]
        non_max_suppression = self.modules["non_max_suppression"]
        scale_coords = self.modules["scale_coords"]
        profile = self.profile_infer
        profile_data = {}
        total_t0 = time.perf_counter() if profile else 0.0

        im0 = bgr
        t0 = time.perf_counter() if profile else 0.0
        im = np.array([
            letterbox(im0, self.img_size, stride=self.stride, auto=self.letterbox_auto)[0]
        ])
        if profile:
            profile_data["letterbox"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()
        im = im[..., ::-1].transpose((0, 3, 1, 2))
        im = np.ascontiguousarray(im)
        tensor = torch.from_numpy(im)
        if profile:
            profile_data["tensor"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()
        tensor = tensor.to(self.device)
        if profile:
            self._profile_sync()
            profile_data["h2d"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()
        tensor = tensor.half() if self.half else tensor.float()
        tensor /= 255
        if len(tensor.shape) == 3:
            tensor = tensor[None]
        if profile:
            self._profile_sync()
            profile_data["normalize"] = (time.perf_counter() - t0) * 1000.0
            profile_data["preprocess"] = (
                profile_data["letterbox"]
                + profile_data["tensor"]
                + profile_data["h2d"]
                + profile_data["normalize"]
            )
            t0 = time.perf_counter()

        pred = self.model(tensor, augment=False, visualize=False)
        if profile:
            self._profile_sync()
            profile_data["forward"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()
        if self.engine and getattr(self.model, "trt_efficient_nms", False):
            det_tensor = self._efficient_nms_outputs_to_det(pred)
            if profile:
                profile_data["nms"] = 0.0
                t0 = time.perf_counter()
            det = det_tensor.detach().cpu().numpy()
            if profile:
                profile_data["to_cpu"] = (time.perf_counter() - t0) * 1000.0
                t0 = time.perf_counter()
            if len(det):
                det[:, :4] = scale_coords(tensor.shape[2:], det[:, :4], im0.shape).round()
            if profile:
                profile_data["scale"] = (time.perf_counter() - t0) * 1000.0
                profile_data["boxes"] = int(len(det))
                profile_data["total"] = (time.perf_counter() - total_t0) * 1000.0
                self.last_profile = profile_data
            return det
        if isinstance(pred, (list, tuple)):
            pred = pred[0]
        pred = non_max_suppression(
            pred,
            self.conf_thres,
            self.iou_thres,
            self.classes,
            self.agnostic_nms,
            max_det=self.max_det,
        )
        if profile:
            self._profile_sync()
            profile_data["nms"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        det = pred[0].detach().cpu().numpy()
        if profile:
            profile_data["to_cpu"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()
        if len(det):
            det[:, :4] = scale_coords(tensor.shape[2:], det[:, :4], im0.shape).round()
        if profile:
            profile_data["scale"] = (time.perf_counter() - t0) * 1000.0
            profile_data["boxes"] = int(len(det))
            profile_data["total"] = (time.perf_counter() - total_t0) * 1000.0
            self.last_profile = profile_data
        return det

    def _efficient_nms_outputs_to_det(self, outputs):
        if not isinstance(outputs, (list, tuple)) or len(outputs) != 4:
            raise RuntimeError(
                "EfficientNMS engine must return 4 outputs: "
                "num_detections, detection_boxes, detection_scores, detection_classes"
            )
        num_dets, boxes, scores, classes = outputs
        count = int(num_dets.reshape(-1)[0].item())
        count = min(count, boxes.shape[1], scores.shape[1], classes.shape[1])
        if count <= 0:
            return torch.zeros((0, 6), device=boxes.device, dtype=torch.float32)

        boxes = boxes[0, :count].float()
        scores = scores[0, :count].float()
        classes = classes[0, :count].float()

        keep = scores >= self.conf_thres
        if self.classes is not None:
            class_filter = torch.as_tensor(self.classes, device=classes.device, dtype=classes.dtype)
            keep &= (classes[:, None] == class_filter[None, :]).any(1)
        boxes = boxes[keep]
        scores = scores[keep]
        classes = classes[keep]
        if self.max_det > 0 and boxes.shape[0] > self.max_det:
            boxes = boxes[: self.max_det]
            scores = scores[: self.max_det]
            classes = classes[: self.max_det]
        if boxes.shape[0] == 0:
            return torch.zeros((0, 6), device=boxes.device, dtype=torch.float32)
        return torch.cat((boxes, scores[:, None], classes[:, None]), dim=1)

    def class_name(self, class_id: int) -> str:
        if self.impl is not None:
            return self.impl.class_name(class_id)

        try:
            if isinstance(self.names, dict):
                return str(self.names.get(class_id, class_id))
            if 0 <= class_id < len(self.names):
                return str(self.names[class_id])
        except Exception:
            pass
        return str(class_id)

    def _profile_sync(self) -> None:
        if not self.profile_sync_cuda:
            return
        try:
            if self.device.type == "cuda" and torch.cuda.is_available():
                torch.cuda.synchronize(self.device)
        except Exception:
            pass

    def _backend_name(self) -> str:
        if self.impl is not None:
            return self.impl._backend_name()

        enabled = []
        for flag, name in (
            (self.pt, "pt"),
            (self.jit, "jit"),
            (self.onnx, "onnx"),
            (self.engine, "engine"),
        ):
            if flag:
                enabled.append(name)
        return "+".join(enabled) if enabled else "unknown"
