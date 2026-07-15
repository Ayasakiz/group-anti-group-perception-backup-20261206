from __future__ import annotations

import os
import time
from pathlib import Path

import numpy as np
import rospkg
import torch

from .common import (
    add_sys_path,
    check_img_size,
    clone_names,
    detections_to_numpy,
    empty_detections,
    parse_classes,
    parse_names,
    scale_boxes,
)


class YoloV6PtBackend:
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

        root = Path(rospkg.RosPack().get_path("yolov6_ros")) / "src" / "YOLOv6"
        if not root.exists():
            raise RuntimeError("YOLOv6 source root not found: %s" % root)
        add_sys_path(root)

        from yolov6.data.data_augment import letterbox
        from yolov6.layers.common import DetectBackend, RepVGGBlock
        from yolov6.utils.nms import non_max_suppression

        self.letterbox = letterbox
        self.non_max_suppression = non_max_suppression
        self.RepVGGBlock = RepVGGBlock

        self.model = DetectBackend(self.weights, device=self.device, dnn=bool(dnn))
        self.stride = int(self.model.stride)
        self.img_size = check_img_size([int(inference_size_h), int(inference_size_w)], self.stride)
        self.pt, self.jit, self.onnx, self.engine = True, False, False, False
        self.half = bool(half) and self.device.type != "cpu"

        self._switch_to_deploy()
        self.model.model.half() if self.half else self.model.model.float()
        self.model.eval()
        self._warmup()

    @torch.no_grad()
    def infer(self, bgr: np.ndarray):
        profile = self.profile_infer
        profile_data = {}
        total_t0 = time.perf_counter() if profile else 0.0
        t0 = total_t0

        im0 = bgr
        im = self.letterbox(
            im0,
            self.img_size,
            stride=self.stride,
            auto=self.letterbox_auto,
        )[0]
        im = im.transpose((2, 0, 1))[::-1]
        im = np.ascontiguousarray(im)
        tensor = torch.from_numpy(im).to(self.device)
        tensor = tensor.half() if self.half else tensor.float()
        tensor /= 255.0
        if len(tensor.shape) == 3:
            tensor = tensor[None]
        if profile:
            self._profile_sync()
            profile_data["preprocess"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        pred = self.model(tensor)
        if profile:
            self._profile_sync()
            profile_data["forward"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        det = self.non_max_suppression(
            pred,
            self.conf_thres,
            self.iou_thres,
            self.classes,
            self.agnostic_nms,
            max_det=self.max_det,
        )[0]
        if profile:
            self._profile_sync()
            profile_data["nms"] = (time.perf_counter() - t0) * 1000.0
            t0 = time.perf_counter()

        if det is not None and len(det):
            det[:, :4] = scale_boxes(tensor.shape[2:], det[:, :4], im0.shape).round()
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

    def _profile_sync(self) -> None:
        if not self.profile_sync_cuda:
            return
        try:
            if self.device.type == "cuda" and torch.cuda.is_available():
                torch.cuda.synchronize(self.device)
        except Exception:
            pass

    def _backend_name(self) -> str:
        return "yolov6-pt"

    def _switch_to_deploy(self) -> None:
        for layer in self.model.model.modules():
            if isinstance(layer, self.RepVGGBlock):
                layer.switch_to_deploy()
            elif isinstance(layer, torch.nn.Upsample) and not hasattr(layer, "recompute_scale_factor"):
                layer.recompute_scale_factor = None

    def _warmup(self) -> None:
        try:
            im = torch.zeros(1, 3, self.img_size[0], self.img_size[1], device=self.device)
            im = im.half() if self.half else im.float()
            self.model(im)
            self._profile_sync()
        except Exception:
            pass
