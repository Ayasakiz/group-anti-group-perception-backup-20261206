"""Shared embedded YOLO runtime used by fused tracker nodes."""

from __future__ import annotations

import os
import sys
import time
import warnings
from pathlib import Path

import numpy as np

np.bool = np.bool_  # compatibility with older TensorRT/NumPy combinations

import cv2
import rospkg
import rospy
import torch
import torch.nn.functional as F
import torchvision

warnings.filterwarnings("ignore", category=DeprecationWarning)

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




# ===========================================================================
#  敌我识别 (IFF) — TensorRT 动态 batch engine
# ===========================================================================
_IFF_MEAN = [0.485, 0.456, 0.406]
_IFF_STD = [0.229, 0.224, 0.225]
_IFF_LABELS = ["baji", "ours"]  # preds: 0=baji(敌方), 1=ours(我方)
_IFF_SKIP_AREA = 300.0  # 面积小于此值默认 drone, 不走 IFF

IFF_THR = 0.56  # ours 概率阈值, 高于此才判我方, 否则判敌方
IFF_SVDD_RADIUS = 0.08  # SVDD cosine distance 阈值, cos_d <= 此值 → ours(我方)
_IFF_CENTER_MAGIC = b"IFC\x01\x00\x00\x00"  # center 区段标记, 追加在 engine 文件尾部

class TRTEngine:
    """轻量级 TensorRT 封装: 缓存 set_binding_shape, 避免逐帧 reshape。"""

    def __init__(self, engine_path, device):
        import tensorrt as trt
        self.device = device
        logger = trt.Logger(trt.Logger.ERROR)
        trt.init_libnvinfer_plugins(logger, "")
        with open(engine_path, "rb") as f:
            raw = f.read()
        pos = raw.rfind(_IFF_CENTER_MAGIC)
        if pos >= 0:
            raw = raw[:pos]
        runtime = trt.Runtime(logger)
        self.engine = runtime.deserialize_cuda_engine(raw)
        if self.engine is None:
            raise RuntimeError("Failed to deserialize: %s" % engine_path)
        self.context = self.engine.create_execution_context()

        self.input_name = None
        self.output_names = []
        for i in range(self.engine.num_bindings):
            name = self.engine.get_binding_name(i)
            if self.engine.binding_is_input(i):
                self.input_name = name
            else:
                self.output_names.append(name)

        self._in_idx = self.engine.get_binding_index(self.input_name)
        self._out_idx = self.engine.get_binding_index(self.output_names[0])

        in_shape = tuple(self.engine.get_binding_shape(self._in_idx))
        self._dynamic = (-1 in in_shape)

        if self._dynamic:
            self._max_batch = self.engine.get_profile_shape(0, self.input_name)[2][0]
            out_dims = tuple(self.engine.get_binding_shape(self._out_idx))
            out_shape = (self._max_batch,) + tuple(d for i, d in enumerate(out_dims) if i != 0)
            self._out_gpu = torch.zeros(out_shape, dtype=torch.float32, device=device)
            self._addrs = [0] * self.engine.num_bindings
            self._addrs[self._out_idx] = int(self._out_gpu.data_ptr())
            self._cached_n = -1
            rospy.loginfo("[TRTEngine] dynamic  max_batch=%d", self._max_batch)
        else:
            self._max_batch = in_shape[0]
            out_shape = tuple(self.engine.get_binding_shape(self._out_idx))
            self._out_gpu = torch.zeros(out_shape, dtype=torch.float32, device=device)
            self._addrs = [0] * self.engine.num_bindings
            self._addrs[self._out_idx] = int(self._out_gpu.data_ptr())
            rospy.loginfo("[TRTEngine] static  batch=%d", self._max_batch)

    def infer(self, x):
        n = x.shape[0]
        if self._dynamic:
            if n <= self._max_batch:
                return self._infer_dyn(x)
            outs = []
            for i in range(0, n, self._max_batch):
                outs.append(self._infer_dyn(x[i:i + self._max_batch]))
            return torch.cat(outs)
        outs = []
        for i in range(n):
            self._addrs[self._in_idx] = int(x[i:i + 1].data_ptr())
            self.context.execute_v2(self._addrs)
            outs.append(self._out_gpu[:1].clone())
        return torch.cat(outs)

    def _infer_dyn(self, x):
        n = x.shape[0]
        if n != self._cached_n:
            self.context.set_binding_shape(self._in_idx, x.shape)
            self._cached_n = n
        self._addrs[self._in_idx] = int(x.data_ptr())
        self.context.execute_v2(self._addrs)
        return self._out_gpu[:n]



class TRTEngine2Out:
    """TensorRT engine with 2 outputs (logits + features) for multi-task IFF."""

    def __init__(self, engine_path, device):
        import tensorrt as trt
        import struct
        self.device = device
        logger = trt.Logger(trt.Logger.ERROR)
        trt.init_libnvinfer_plugins(logger, "")
        with open(engine_path, "rb") as f:
            raw = f.read()
        pos = raw.rfind(_IFF_CENTER_MAGIC)
        if pos >= 0:
            raw = raw[:pos]
        runtime = trt.Runtime(logger)
        self.engine = runtime.deserialize_cuda_engine(raw)
        if self.engine is None:
            raise RuntimeError("Failed to deserialize: %s" % engine_path)
        self.context = self.engine.create_execution_context()

        self.input_name = None
        self.output_names = []
        for i in range(self.engine.num_bindings):
            name = self.engine.get_binding_name(i)
            if self.engine.binding_is_input(i):
                self.input_name = name
            else:
                self.output_names.append(name)

        self._in_idx = self.engine.get_binding_index(self.input_name)
        self._out_indices = [self.engine.get_binding_index(n) for n in self.output_names]
        in_shape = tuple(self.engine.get_binding_shape(self._in_idx))
        self._dynamic = (-1 in in_shape)
        if self._dynamic:
            self._max_batch = self.engine.get_profile_shape(0, self.input_name)[2][0]
        else:
            self._max_batch = in_shape[0]
        self._out_shapes = []
        for idx in self._out_indices:
            self._out_shapes.append(tuple(self.engine.get_binding_shape(idx)))
        self._cached_n = -1
        rospy.loginfo("[TRTEngine2Out] outputs=%s dynamic=%s max_batch=%d",
                      self.output_names, self._dynamic, self._max_batch)

    def infer(self, x):
        n = x.shape[0]
        if n > self._max_batch:
            outs = [self.infer(x[i:i + self._max_batch]) for i in range(0, n, self._max_batch)]
            return tuple(torch.cat(o) for o in zip(*outs))
        addrs = [0] * self.engine.num_bindings
        out_gpus = []
        for i, idx in enumerate(self._out_indices):
            out_dims = self._out_shapes[i]
            if self._dynamic and -1 in out_dims:
                out_full = (n,) + tuple(d for d in out_dims[1:])
            else:
                out_full = out_dims
            og = torch.zeros(out_full, dtype=torch.float32, device=self.device)
            out_gpus.append(og)
            addrs[idx] = int(og.data_ptr())
        if self._dynamic:
            if n != self._cached_n:
                self.context.set_binding_shape(self._in_idx, x.shape)
                self._cached_n = n
        addrs[self._in_idx] = int(x.data_ptr())
        self.context.execute_v2(addrs)
        return tuple(og[:n].clone() for og in out_gpus)


class IFFClassifier:
    """敌我识别分类器 (TensorRT 动态 batch)。

    支持三种模式:
      model="ce"   : CE 二分类, engine 输出 logits → softmax + 阈值
      model="svdd"  : CosSVDD 开集, engine 输出 raw embedding → F.normalize → cosine distance
      model="multi" : Multi-task 单次推理, engine 输出 (logits, features) → AND 融合

    crop/resize/normalize 全在 GPU 上完成。
    """

    def __init__(self, engine_path, device, size=128, model="ce"):
        self.device = device
        self.size = size
        self.model_type = model
        self.svdd_radius = IFF_SVDD_RADIUS

        # normalize for raw [0,255] input: out = x/255 * (1/std) + (-mean/std)
        scale = torch.tensor([1.0 / s for s in _IFF_STD], device=device)
        bias = torch.tensor([-m / s for m, s in zip(_IFF_MEAN, _IFF_STD)], device=device)
        self._norm_scale = scale.view(1, 3, 1, 1)
        self._norm_bias = bias.view(1, 3, 1, 1)
        # normalize for [0,1] input (reuse YOLO preprocessed tensor):
        # out = x * (1/std) + (-mean/std)
        self._norm_scale_01 = scale.view(1, 3, 1, 1)
        self._norm_bias_01 = bias.view(1, 3, 1, 1)

        # SVDD: center 追加在 engine 文件尾部 (magic + dim + center_data)
        self.svdd_center = None
        self._svdd_center_np = None
        if model in ("svdd", "multi"):
            self.svdd_center = self._load_svdd_center(engine_path, device)
            self._svdd_center_np = self.svdd_center.cpu().numpy()
            rospy.loginfo("[IFF] svdd center loaded from engine, radius=%.4f",
                          self.svdd_radius)

        if device.type == "cuda" and os.path.exists(engine_path):
            if model == "multi":
                self.model = TRTEngine2Out(engine_path, device)
            else:
                self.model = TRTEngine(engine_path, device)
            self.use_trt = True
            dummy = torch.randn(1, 3, size, size, device=device)
            for _ in range(3):
                self.model.infer(dummy)
            rospy.loginfo("[IFF] backend=TensorRT  model=%s  engine=%s  size=%d",
                          model, engine_path, size)
        else:
            rospy.logerr("[IFF] engine not found or device is not CUDA: %s", engine_path)
            raise RuntimeError("IFF engine not found: %s" % engine_path)

    @staticmethod
    def _load_svdd_center(engine_path, device):
        with open(engine_path, "rb") as f:
            raw = f.read()
        pos = raw.rfind(_IFF_CENTER_MAGIC)
        if pos < 0:
            raise RuntimeError("SVDD center not found in %s" % engine_path)
        import struct
        ml = len(_IFF_CENTER_MAGIC)
        dim = struct.unpack("<i", raw[pos + ml:pos + ml + 4])[0]
        data = raw[pos + ml + 4:pos + ml + 4 + dim * 4]
        center = torch.frombuffer(data, dtype=torch.float32).clone().to(device)
        return F.normalize(center, dim=0)

    def classify(self, frame_gpu, det_np, width, height):
        """GPU crop + resize, 复用 YOLO 已上传的帧 tensor。

        frame_gpu: (3,H,W) float32 [0,1] RGB, on device (YOLO _preprocess 产物)
        det_np: (N,6+) 检测数组, 用 [:,0:4] 做框
        返回 (preds_np, confs_np): 0=baji,1=ours; float32 confs
        """
        n = len(det_np)
        if n == 0:
            return np.empty(0, dtype=np.int64), np.empty(0, dtype=np.float32)
        sz = self.size
        batch = torch.empty(n, 3, sz, sz, device=self.device)
        boxes = det_np[:, :4].astype(np.int32)
        x1 = np.clip(boxes[:, 0], 0, width)
        y1 = np.clip(boxes[:, 1], 0, height)
        x2 = np.clip(boxes[:, 2], 0, width)
        y2 = np.clip(boxes[:, 3], 0, height)
        x1, y1 = np.minimum(x1, x2 - 1), np.minimum(y1, y2 - 1)
        for i in range(n):
            c = frame_gpu[:, y1[i]:y2[i], x1[i]:x2[i]].unsqueeze(0)
            batch[i:i + 1] = F.interpolate(
                c, size=(sz, sz), mode="bilinear", align_corners=False)
        batch = batch.mul_(self._norm_scale_01).add_(self._norm_bias_01)

        with torch.no_grad():
            out = self.model.infer(batch) if self.use_trt else self.model(batch)

        if self.model_type == "multi":
            # Multi-task: out = (logits, features) → AND fusion
            logits, features = out
            logits_np = logits.cpu().numpy()
            mx = logits_np.max(axis=1, keepdims=True)
            ex = np.exp(logits_np - mx)
            probs = ex / ex.sum(axis=1, keepdims=True)
            prob_ours = probs[:, 0]
            ce_pred = prob_ours > IFF_THR
            feat_np = features.cpu().numpy()
            center_np = self._svdd_center_np
            norms = np.sqrt((feat_np * feat_np).sum(axis=1, keepdims=True).clip(min=1e-12))
            emb_np = feat_np / norms
            cos_sim_np = (emb_np * center_np).sum(axis=1)
            
            # AND
            svdd_pred = cos_sim_np >= (1.0 - self.svdd_radius)
            preds = (ce_pred & svdd_pred).astype(np.int64)
            
            #Score fusion
            #score = 0.5 * prob_ours + 0.5 * cos_sim_np
            #preds = (score > 0.5).astype(np.int64)
            
        elif self.model_type == "svdd":
            # D2H first, then CPU postprocessing (avoid multiple small GPU kernels)
            out_np = out.cpu().numpy()
            center_np = self._svdd_center_np
            norms = np.sqrt((out_np * out_np).sum(axis=1, keepdims=True).clip(min=1e-12))
            emb_np = out_np / norms
            cos_sim_np = (emb_np * center_np).sum(axis=1)
            preds = (cos_sim_np >= (1.0 - self.svdd_radius)).astype(np.int64)
        else:
            # CE: logits → softmax + threshold
            out_np = out.cpu().numpy()
            mx = out_np.max(axis=1, keepdims=True)
            ex = np.exp(out_np - mx)
            probs = ex / ex.sum(axis=1, keepdims=True)
            prob_ours = probs[:, 0]
            preds = (prob_ours > IFF_THR).astype(np.int64)
        return preds


class FastYoloInfer:
    """Optimized YOLOv5 inference: direct GPU upload + GPU NMS.

    Mirrors example.py's YoloDetector pipeline:
    * skips letterbox when input matches engine size (the common case)
    * runs NMS on GPU (torchvision.ops.nms) instead of CPU non_max_suppression
    * returns a (n,6) numpy array [x1,y1,x2,y2,conf,cls] in original image
      coordinates, the same format as EmbeddedYolo.infer(), so the node's
      _detections_to_assoc works unchanged.
    """

    def __init__(self, modules, weights, data, device, dnn, half,
                 inference_size_h, inference_size_w, conf_thres, iou_thres,
                 agnostic_nms, max_det, classes, letterbox_auto, iff_engine="", iff_size=128,
                 iff_model="ce", secondary_weights="", secondary_inference_size_h=0,
                 secondary_inference_size_w=0):
        DetectMultiBackend = modules["DetectMultiBackend"]
        check_img_size = modules["check_img_size"]
        self.device = device
        self.conf_thres = float(conf_thres)
        self.iou_thres = float(iou_thres)
        self.agnostic_nms = bool(agnostic_nms)
        self.max_det = int(max_det)
        self.classes = classes

        self.model = DetectMultiBackend(weights, device=device, dnn=dnn, data=data)
        self.names = self.model.names
        self.stride = int(self.model.stride)
        self.secondary_model = None
        self.secondary_img_size = None
        self._iff = None
        self._iff_frame = 0
        if iff_engine:
            try:
                self._iff = IFFClassifier(iff_engine, device, iff_size, model=iff_model)
            except Exception as exc:
                rospy.logwarn("[FastYolo] IFF init failed: %s", exc)
        self.half = bool(half) and self.model.engine and device.type != "cpu"

        self.img_size = [int(inference_size_h), int(inference_size_w)]
        engine_size = self._static_engine_img_size(self.model)
        if engine_size is not None:
            if list(engine_size) != self.img_size:
                rospy.logwarn(
                    "[FastYolo] TensorRT engine fixed input %dx%d; overriding requested %dx%d",
                    engine_size[1], engine_size[0], self.img_size[1], self.img_size[0],
                )
            self.img_size = list(engine_size)
        else:
            self.img_size = check_img_size(self.img_size, s=self.stride)

        self.model.warmup(imgsz=(1, 3, self.img_size[0], self.img_size[1]))
        if secondary_weights:
            self.secondary_model = DetectMultiBackend(
                secondary_weights, device=device, dnn=dnn, data=data
            )
            self.secondary_img_size = [int(secondary_inference_size_h), int(secondary_inference_size_w)]
            secondary_engine_size = self._static_engine_img_size(self.secondary_model)
            if secondary_engine_size is not None:
                if list(secondary_engine_size) != self.secondary_img_size:
                    rospy.logwarn(
                        "[FastYolo] secondary TensorRT fixed input %dx%d; overriding requested %dx%d",
                        secondary_engine_size[1], secondary_engine_size[0],
                        self.secondary_img_size[1], self.secondary_img_size[0],
                    )
                self.secondary_img_size = list(secondary_engine_size)
            else:
                self.secondary_img_size = check_img_size(self.secondary_img_size, s=self.stride)
            self.secondary_model.warmup(
                imgsz=(1, 3, self.secondary_img_size[0], self.secondary_img_size[1])
            )
        rospy.loginfo(
            "[FastYolo] ready: infer=%dx%d secondary=%s half=%s stride=%d",
            self.img_size[1], self.img_size[0],
            "%dx%d" % tuple(self.secondary_img_size[::-1]) if self.secondary_img_size else "disabled",
            self.half, self.stride,
        )

    def _static_engine_img_size(self, model):
        if not getattr(model, "engine", False) or getattr(model, "dynamic", False):
            return None
        bindings = getattr(model, "bindings", None)
        name = getattr(model, "trt_input_name", None)
        if not bindings or not name or name not in bindings:
            return None
        shape = tuple(getattr(bindings[name], "shape", ()))
        if len(shape) != 4 or shape[2] <= 0 or shape[3] <= 0:
            return None
        return int(shape[2]), int(shape[3])

    def _preprocess(self, im0, img_size):
        """Direct upload: permute + BGR->RGB + normalize on GPU.

        Skips letterbox entirely when the frame already matches the engine's
        fixed input size (the production case). Returns (tensor, gain, pad).
        """
        h0, w0 = im0.shape[:2]
        ih, iw = img_size[0], img_size[1]

        if h0 == ih and w0 == iw:
            im = torch.from_numpy(im0).to(self.device, non_blocking=True)
            im = im.permute(2, 0, 1).unsqueeze(0)[:, [2, 1, 0], :, :]
            im = im.half() if self.half else im.float().div_(255.0)
            return im, 1.0, 0.0, 0.0

        r = min(ih / h0, iw / w0, 1.0)
        nh, nw = int(round(h0 * r)), int(round(w0 * r))
        im = cv2.resize(im0, (nw, nh), interpolation=cv2.INTER_LINEAR) if (nh, nw) != (h0, w0) else im0
        dh, dw = ih - nh, iw - nw
        top, left = dh // 2, dw // 2
        if dw or dh:
            im = cv2.copyMakeBorder(im, top, dh - top, left, dw - left, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        im = torch.from_numpy(im).to(self.device, non_blocking=True)
        im = im.permute(2, 0, 1).unsqueeze(0)[:, [2, 1, 0], :, :].contiguous()
        im = im.half() if self.half else im.float()
        im /= 255.0
        return im, r, dw / 2.0, dh / 2.0

    def _fast_nms(self, pred):
        """CPU NMS: single D2H + numpy decode + torchvision NMS.

        Moving conf-filter and decode to CPU eliminates ~7 small GPU
        kernel launches whose scheduling jitter caused p99 spikes.
        Only the final NMS uses torchvision.ops.nms (1 kernel).
        """
        x = pred[0].cpu().numpy()
        mask = x[:, 4] > self.conf_thres
        x = x[mask]
        if x.shape[0] == 0:
            return np.zeros((0, 6), dtype=np.float32)
        x[:, 5:] *= x[:, 4:5]
        box = np.empty_like(x[:, :4])
        box[:, 0] = x[:, 0] - x[:, 2] / 2
        box[:, 1] = x[:, 1] - x[:, 3] / 2
        box[:, 2] = x[:, 0] + x[:, 2] / 2
        box[:, 3] = x[:, 1] + x[:, 3] / 2
        conf = x[:, 5:].max(axis=1).astype(np.float32)
        j = x[:, 5:].argmax(axis=1).astype(np.float32)
        mask2 = conf > self.conf_thres
        box = box[mask2]
        conf = conf[mask2]
        j = j[mask2]
        if len(box) == 0:
            return np.zeros((0, 6), dtype=np.float32)
        result = np.column_stack([box, conf, j])
        i = torchvision.ops.nms(
            torch.from_numpy(np.ascontiguousarray(result[:, :4])),
            torch.from_numpy(np.ascontiguousarray(result[:, 4])),
            self.iou_thres)
        if i.shape[0] > self.max_det:
            i = i[:self.max_det]
        return result[i.numpy()]

    def infer(self, bgr):
        """Run inference. Returns (n,6) numpy array [x1,y1,x2,y2,conf,cls].

        YOLO _preprocess uploads the frame to GPU once; IFF reuses that
        tensor for GPU crop, eliminating the second H2D upload.
        """
        h0, w0 = bgr.shape[:2]
        if self.secondary_model is not None and bgr.shape[:2] == tuple(self.secondary_img_size):
            model = self.secondary_model
            img_size = self.secondary_img_size
        else:
            model = self.model
            img_size = self.img_size
        im, gain, pad_x, pad_y = self._preprocess(bgr, img_size)
        pred = model(im, augment=False, visualize=False)
        det = self._fast_nms(pred)  # CPU numpy array
        if det.shape[0] == 0:
            return np.zeros((0, 6), dtype=np.float32)
        # Scale boxes back to original image coordinates (on CPU)
        if gain != 1.0 or pad_x or pad_y:
            det[:, [0, 2]] -= pad_x
            det[:, [1, 3]] -= pad_y
            det[:, :4] /= gain
            det[:, 0] = np.clip(det[:, 0], 0, w0)
            det[:, 1] = np.clip(det[:, 1], 0, h0)
            det[:, 2] = np.clip(det[:, 2], 0, w0)
            det[:, 3] = np.clip(det[:, 3], 0, h0)
        # im: (1,3,H,W) float32 [0,1] RGB — reuse for IFF GPU crop
        frame_gpu = im[0] if self._iff is not None else None
        return self._run_iff(frame_gpu, det, h0, w0)

    def _run_iff(self, frame_gpu, det, h0, w0):
        """如果 IFF 已启用, 对检测框做敌我分类, 合并到 cls。

        隔帧执行 (skip-frame): 奇数帧做 IFF 分类, 偶数帧跳过, cls 保持 0。
        跳过的帧在 IffAccumulator 中不参与计数, 自然实现降频。
        复用 YOLO _preprocess 已上传的 GPU tensor 做 crop, 零额外 H2D。
        """
        if self._iff is None or len(det) == 0:
            return det
        if frame_gpu is None:
            return det
        self._iff_frame += 1
        if self._iff_frame % 2 == 0:
            return det
        areas = (det[:, 2] - det[:, 0]) * (det[:, 3] - det[:, 1])
        mask = areas >= _IFF_SKIP_AREA
        det = det.copy()
        if mask.any():
            large = det[mask]
            preds = self._iff.classify(frame_gpu, large, w0, h0)
            indices = np.where(mask)[0]
            det[indices, 5] = np.where(preds == 1, 2.0, 1.0)
        return det
