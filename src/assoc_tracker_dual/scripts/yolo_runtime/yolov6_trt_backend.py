from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import rospkg
import torch

from .common import add_sys_path, detections_to_numpy, parse_classes, parse_names


class YoloV6TensorRTBackend:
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
        self.names = parse_names(names, data=data)
        self.pt, self.jit, self.onnx, self.engine = False, False, False, True

        if self.device.type != "cuda":
            raise RuntimeError("YOLOv6 TensorRT backend requires CUDA device, got: %s" % self.device)
        if not torch.cuda.is_available():
            raise RuntimeError("YOLOv6 TensorRT backend requires torch.cuda.is_available()")

        root = Path(rospkg.RosPack().get_path("yolov6_ros")) / "src" / "YOLOv6"
        trt_root = root / "deploy" / "TensorRT"
        if not root.exists():
            raise RuntimeError("YOLOv6 source root not found: %s" % root)
        if not trt_root.exists():
            raise RuntimeError("YOLOv6 TensorRT source root not found: %s" % trt_root)
        add_sys_path(root)
        add_sys_path(trt_root)

        from tensorrt_processor import Processor, letterbox

        self.letterbox = letterbox
        self.processor = Processor(
            self.weights,
            num_classes=self._num_classes(),
            device=self.device,
            is_end2end=False,
        )
        end2end_outputs = {"num_dets", "det_boxes", "det_scores", "det_classes"}
        if end2end_outputs.intersection(set(self.processor.output_names)):
            raise RuntimeError(
                "YOLOv6 TensorRT backend expects a non-end2end engine, got outputs: %s"
                % ", ".join(self.processor.output_names)
            )
        if len(self.processor.output_names) != 1:
            raise RuntimeError(
                "YOLOv6 TensorRT backend expects one non-end2end output, got: %s"
                % ", ".join(self.processor.output_names)
            )
        self.img_size = [int(self.processor.input_shape[0]), int(self.processor.input_shape[1])]
        self.input_dtype = self.processor.bindings[self.processor.input_names[0]].data.dtype
        self._warmup()

    @torch.no_grad()
    def infer(self, bgr: np.ndarray):
        profile = self.profile_infer
        profile_data = {}
        total_t0 = time.perf_counter() if profile else 0.0
        t0 = total_t0

        im0 = bgr
        image, ratio, pad = self.letterbox(
            im0,
            self.img_size,
            auto=False,
            scaleup=False,
        )
        image = image.transpose((2, 0, 1))[::-1]
        image = np.ascontiguousarray(image)
        tensor = torch.from_numpy(image).to(self.device)
        tensor = tensor.half() if self.input_dtype == torch.float16 else tensor.float()
        tensor /= 255.0
        tensor = tensor.unsqueeze(0)
        if profile:
            self._profile_sync()
            profile_data["preprocess"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        pred = self.processor.inference(tensor)
        if pred.ndim == 2:
            pred = pred.unsqueeze(0)
        pred = pred.float()
        if profile:
            self._profile_sync()
            profile_data["forward"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        det = self.processor.non_max_suppression(
            pred,
            conf_thres=self.conf_thres,
            iou_thres=self.iou_thres,
            classes=self.classes,
            agnostic=self.agnostic_nms,
            multi_label=False,
            max_det=self.max_det,
        )[0]
        if profile:
            self._profile_sync()
            profile_data["nms"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        if det is not None and len(det):
            self.processor.scale_coords(
                self.img_size,
                det[:, :4],
                im0.shape[:2],
                ((ratio, ratio), pad),
            )
            det[:, :4] = det[:, :4].round()
        det_np = detections_to_numpy(det)
        if profile:
            profile_data["to_cpu"] = (time.perf_counter() - t0) * 1000.0
            profile_data["scale"] = 0.0
            profile_data["boxes"] = int(len(det_np))
            profile_data["total"] = (time.perf_counter() - total_t0) * 1000.0
            self.last_profile = profile_data
        return det_np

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
        return "yolov6-tensorrt"

    def _num_classes(self) -> int:
        try:
            if isinstance(self.names, dict):
                return max(int(k) for k in self.names.keys()) + 1
            return max(1, len(self.names))
        except Exception:
            return 1

    def _profile_sync(self) -> None:
        if not self.profile_sync_cuda:
            return
        try:
            if self.device.type == "cuda" and torch.cuda.is_available():
                torch.cuda.synchronize(self.device)
        except Exception:
            pass

    def _warmup(self) -> None:
        try:
            im = torch.zeros(1, 3, self.img_size[0], self.img_size[1], device=self.device)
            im = im.half() if self.input_dtype == torch.float16 else im.float()
            self.processor.inference(im)
            self._profile_sync()
        except Exception:
            pass
