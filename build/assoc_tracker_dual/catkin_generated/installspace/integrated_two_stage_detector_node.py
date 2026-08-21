#!/usr/bin/env python3
"""Integrated two-stage YOLO detector for one tracker route.

This node keeps the public control surface of the old two-stage launch, but
runs high/full-frame inference and low/ROI inference inside one process. It
avoids the ROI Image republish path and avoids running separate high/low YOLO
ROS nodes for the same route.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

np.bool = np.bool_  # compatibility with older TensorRT/NumPy combinations

import rospkg
import rospy
import torch
import torch.backends.cudnn as cudnn
from cv_bridge import CvBridge
from detection_msgs.msg import BoundingBox, BoundingBoxes
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32MultiArray, Int32, String

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_topics import DEFAULT_TOPICS
from yolo_runtime.common import parse_classes


TRACKER_INIT = 0
TRACKER_TRACKING = 1
TRACKER_LOST = 2

TARGET_LOST = 0
TARGET_FOUND = 1
TARGET_TRACKING = 2
TARGET_LOCKED = 3

STAGE_HIGH = "high"
STAGE_LOW = "low"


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


class IntegratedTwoStageDetectorNode:
    def __init__(self) -> None:
        topics = DEFAULT_TOPICS
        self.yolo_pkg = rospy.get_param("~yolo_pkg", "yolov5_ros")
        self.modules = _load_yolov5_modules(self.yolo_pkg)

        self.input_image_topic = rospy.get_param("~input_image_topic")
        self.output_topic = rospy.get_param("~output_topic")
        self.tracking_rect_topic = rospy.get_param(
            "~tracking_rect_topic", topics.short.local_tracking_rect
        )
        self.camera_type = float(rospy.get_param("~camera_type", 0.0))

        self.global_enable_topic = rospy.get_param(
            "~detection_enable_topic", topics.control.detection_enable
        )
        self.detection_state_topic = rospy.get_param(
            "~detection_state_topic", topics.control.detection_state
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.high_enable_topic = rospy.get_param("~high_enable_topic", "")
        self.low_enable_topic = rospy.get_param("~low_enable_topic", "")
        self.high_state_topic = rospy.get_param("~high_state_topic", "")
        self.low_state_topic = rospy.get_param("~low_state_topic", "")
        self.stage_state_topic = rospy.get_param("~stage_state_topic", "stage")
        self.target_state_topic = rospy.get_param(
            "~target_state_topic", topics.control.target_state
        )

        self.detection_enabled = self._as_bool(rospy.get_param("~initial_enable", True))
        self.route_enabled = self._as_bool(rospy.get_param("~initial_route_enable", True))
        self.stage = self._normalize_stage(rospy.get_param("~initial_stage", STAGE_HIGH))

        self.locked_state = int(rospy.get_param("~locked_state", TRACKER_TRACKING))
        self.switch_to_low_confirm_frames = int(
            rospy.get_param("~switch_to_low_confirm_frames", 5)
        )
        self.switch_to_low_delay_sec = float(
            rospy.get_param("~switch_to_low_delay_sec", 0.0)
        )
        self.switch_to_high_confirm_frames = int(
            rospy.get_param("~switch_to_high_confirm_frames", 1)
        )
        self.switch_to_high_delay_sec = float(
            rospy.get_param("~switch_to_high_delay_sec", 0.0)
        )
        self.min_stage_dwell_sec = float(rospy.get_param("~min_stage_dwell_sec", 0.3))
        self.tracking_rect_timeout_sec = float(
            rospy.get_param("~tracking_rect_timeout_sec", 0.75)
        )
        self.low_crop_width = max(1.0, float(rospy.get_param("~low_crop_width", 640.0)))
        self.low_crop_height = max(1.0, float(rospy.get_param("~low_crop_height", 640.0)))
        self.low_max_box_ratio = max(
            0.0, float(rospy.get_param("~low_max_box_ratio", 0.65))
        )
        self.low_max_box_area_ratio = max(
            0.0, float(rospy.get_param("~low_max_box_area_ratio", 0.0))
        )
        self.reset_to_high_on_disable = self._as_bool(
            rospy.get_param("~reset_to_high_on_disable", True)
        )
        self.reset_to_high_on_route_disable = self._as_bool(
            rospy.get_param("~reset_to_high_on_route_disable", True)
        )
        self.publish_empty_when_disabled = self._as_bool(
            rospy.get_param("~publish_empty_when_disabled", True)
        )
        self.use_target_state_gate = self._as_bool(
            rospy.get_param("~use_target_state_gate", True)
        )
        self.target_locked_state = int(
            rospy.get_param("~target_locked_state", TARGET_LOCKED)
        )
        self.target_lost_state = int(rospy.get_param("~target_lost_state", TARGET_LOST))
        self.latest_target_state = int(
            rospy.get_param("~initial_target_state", TARGET_LOST)
        )
        if self.use_target_state_gate and self.latest_target_state != self.target_locked_state:
            self.stage = STAGE_HIGH

        self.resize_roi = self._as_bool(rospy.get_param("~resize_roi", False))
        self.roi_scale = float(rospy.get_param("~roi_scale", 4.0))
        self.min_roi_size = float(rospy.get_param("~min_roi_size", 160.0))
        self.max_roi_size = float(rospy.get_param("~max_roi_size", 0.0))
        self.roi_interpolation = self._parse_interpolation(
            rospy.get_param("~interpolation", "linear")
        )
        self.require_tracking_state_for_roi = self._as_bool(
            rospy.get_param("~require_tracking_state_for_roi", True)
        )

        self.publish_image = self._as_bool(rospy.get_param("~publish_image", False))
        self.view_image = self._as_bool(rospy.get_param("~view_image", False))
        self.publish_image_async = self._as_bool(
            rospy.get_param("~publish_image_async", True)
        )
        self.output_image_topic = rospy.get_param("~output_image_topic", "")
        self.line_thickness = int(rospy.get_param("~line_thickness", 3))
        self.publish_target_error = self._as_bool(
            rospy.get_param("~publish_target_error", False)
        )
        self.target_error_topic = rospy.get_param(
            "~target_error_topic", "detector_target_error"
        )
        self.target_error_width = float(rospy.get_param("~target_error_width", 1920.0))
        self.target_error_height = float(rospy.get_param("~target_error_height", 1080.0))

        device = self.modules["select_device"](str(rospy.get_param("~device", "")))
        cudnn.benchmark = True
        common = {
            "modules": self.modules,
            "data": rospy.get_param("~data", None),
            "device": device,
            "dnn": self._as_bool(rospy.get_param("~dnn", False)),
            "half": self._as_bool(rospy.get_param("~half", False)),
            "conf_thres": float(rospy.get_param("~confidence_threshold", 0.5)),
            "iou_thres": float(rospy.get_param("~iou_threshold", 0.45)),
            "agnostic_nms": self._as_bool(rospy.get_param("~agnostic_nms", False)),
            "max_det": int(rospy.get_param("~maximum_detections", 1000)),
            "classes": rospy.get_param("~classes", None),
            "letterbox_auto": self._as_bool(rospy.get_param("~letterbox_auto", False)),
            "ultralytics_root": rospy.get_param("~ultralytics_root", ""),
        }
        self.high_model = EmbeddedYolo(
            name="high",
            weights=rospy.get_param("~weights_high"),
            inference_size_h=int(rospy.get_param("~inference_size_h_high", 704)),
            inference_size_w=int(rospy.get_param("~inference_size_w_high", 1280)),
            **common,
        )
        self.low_model = EmbeddedYolo(
            name="low",
            weights=rospy.get_param("~weights_low"),
            inference_size_h=int(rospy.get_param("~inference_size_h_low", 640)),
            inference_size_w=int(rospy.get_param("~inference_size_w_low", 640)),
            **common,
        )
        self.lock = threading.RLock()
        self.latest_tracker_state = TRACKER_INIT
        self.tracking_frames = 0
        self.non_tracking_frames = 0
        self.tracking_since: Optional[rospy.Time] = None
        self.non_tracking_since: Optional[rospy.Time] = rospy.Time.now()
        self.stage_enter_time = rospy.Time.now()
        self.last_tracking_rect_time: Optional[rospy.Time] = None
        self.latest_box: Optional[Tuple[float, float, float, float]] = None
        self.latest_box_size = None

        self.bridge = CvBridge()
        self.pub_output = rospy.Publisher(self.output_topic, BoundingBoxes, queue_size=10)
        self.pub_detection_state = self._make_bool_pub(self.detection_state_topic)
        self.pub_route_state = None
        if self.route_state_topic:
            self.pub_route_state = rospy.Publisher(
                self.route_state_topic, Bool, queue_size=1, latch=True
            )
        self.pub_high_enable = self._make_bool_pub(self.high_enable_topic)
        self.pub_low_enable = self._make_bool_pub(self.low_enable_topic)
        self.pub_high_state = self._make_bool_pub(self.high_state_topic)
        self.pub_low_state = self._make_bool_pub(self.low_state_topic)
        self.pub_stage_state = rospy.Publisher(
            self.stage_state_topic, String, queue_size=1, latch=True
        )
        self.image_pub = None
        if self.publish_image:
            self.image_pub = rospy.Publisher(self.output_image_topic, Image, queue_size=10)
        self.error_pub = None
        if self.publish_target_error:
            self.error_pub = rospy.Publisher(self.target_error_topic, Point, queue_size=1)

        self.visual_publish_thread = None
        self.visual_publish_cv = threading.Condition()
        self.pending_visual_task = None
        self.stop_visual_publish_thread = False
        if self.publish_image_async and (self.publish_image or self.view_image):
            self.visual_publish_thread = threading.Thread(
                target=self._visual_publish_loop,
                name="integrated_two_stage_visual_pub",
                daemon=True,
            )
            self.visual_publish_thread.start()

        rospy.Subscriber(self.global_enable_topic, Bool, self._cb_global_enable, queue_size=1)
        if self.route_enable_topic:
            rospy.Subscriber(self.route_enable_topic, Bool, self._cb_route_enable, queue_size=1)
        if self.use_target_state_gate and self.target_state_topic:
            rospy.Subscriber(self.target_state_topic, Int32, self._cb_target_state, queue_size=1)
        rospy.Subscriber(
            self.tracking_rect_topic, Float32MultiArray, self._cb_tracking_rect, queue_size=10
        )

        rospy.Subscriber(
            self.input_image_topic, Image, self._cb_image, queue_size=1, buff_size=2**24
        )

        rospy.Timer(rospy.Duration(0.1), self._timer_cb)
        rospy.on_shutdown(self.shutdown)
        self._publish_controls()

    @staticmethod
    def _as_bool(value) -> bool:
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    @staticmethod
    def _normalize_stage(value) -> str:
        stage = str(value).strip().lower()
        aliases = {
            "search": STAGE_HIGH,
            "large": STAGE_HIGH,
            "1280": STAGE_HIGH,
            "1280x704": STAGE_HIGH,
            "lock": STAGE_LOW,
            "locked": STAGE_LOW,
            "small": STAGE_LOW,
            "640": STAGE_LOW,
            "640x640": STAGE_LOW,
        }
        stage = aliases.get(stage, stage)
        return stage if stage in (STAGE_HIGH, STAGE_LOW) else STAGE_HIGH

    @staticmethod
    def _parse_interpolation(value):
        table = {
            "nearest": cv2.INTER_NEAREST,
            "linear": cv2.INTER_LINEAR,
            "area": cv2.INTER_AREA,
            "cubic": cv2.INTER_CUBIC,
        }
        return table.get(str(value).strip().lower(), cv2.INTER_LINEAR)

    @staticmethod
    def _make_bool_pub(topic: str):
        if not topic:
            return None
        return rospy.Publisher(topic, Bool, queue_size=1, latch=True)

    def _effective_enabled(self) -> bool:
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def _publish_controls(self) -> None:
        effective = self._effective_enabled()
        high_active = effective and self.stage == STAGE_HIGH
        low_active = effective and self.stage == STAGE_LOW
        if self.pub_detection_state is not None:
            self.pub_detection_state.publish(Bool(data=bool(self.detection_enabled)))
        if self.pub_route_state is not None:
            self.pub_route_state.publish(Bool(data=effective))
        if self.pub_high_enable is not None:
            self.pub_high_enable.publish(Bool(data=high_active))
        if self.pub_low_enable is not None:
            self.pub_low_enable.publish(Bool(data=low_active))
        if self.pub_high_state is not None:
            self.pub_high_state.publish(Bool(data=high_active))
        if self.pub_low_state is not None:
            self.pub_low_state.publish(Bool(data=low_active))
        self.pub_stage_state.publish(String(data=self.stage))

    def _set_stage(self, stage: str, reason: str) -> None:
        stage = self._normalize_stage(stage)
        if stage == self.stage:
            self._publish_controls()
            return
        self.stage = stage
        self.stage_enter_time = rospy.Time.now()
        self._publish_controls()

    def _cb_global_enable(self, msg: Bool) -> None:
        with self.lock:
            self.detection_enabled = bool(msg.data)
            if not self.detection_enabled and self.reset_to_high_on_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()

    def _cb_route_enable(self, msg: Bool) -> None:
        with self.lock:
            self.route_enabled = bool(msg.data)
            if not self.route_enabled and self.reset_to_high_on_route_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()

    def _cb_target_state(self, msg: Int32) -> None:
        with self.lock:
            new_state = int(msg.data)
            if new_state == self.latest_target_state:
                return
            self.latest_target_state = new_state
            if self.latest_target_state == self.target_lost_state:
                self._reset_stage_state(reset_stage=True)
                self._publish_controls()
                return
            self._evaluate_stage()
            self._publish_controls()

    def _reset_stage_state(self, reset_stage: bool) -> None:
        self.latest_tracker_state = TRACKER_INIT
        self.tracking_frames = 0
        self.non_tracking_frames = 0
        self.tracking_since = None
        self.non_tracking_since = rospy.Time.now()
        self.last_tracking_rect_time = None
        self.latest_box_size = None
        if reset_stage:
            self.stage = STAGE_HIGH
            self.stage_enter_time = rospy.Time.now()

    def _cb_tracking_rect(self, msg: Float32MultiArray) -> None:
        with self.lock:
            state = TRACKER_TRACKING
            box = None
            box_size = None
            if len(msg.data) >= 4:
                x, y, w, h = [float(v) for v in msg.data[:4]]
                if w > 0.0 and h > 0.0:
                    box = (x, y, w, h)
                    box_size = (w, h)
            if len(msg.data) >= 6:
                state = int(round(float(msg.data[5])))
            if box is not None:
                self.latest_box = box
            elif state != TRACKER_TRACKING:
                self.latest_box = None
            self._update_tracker_state(state, rospy.Time.now(), box_size)
            self._evaluate_stage()

    def _update_tracker_state(self, state: int, now: rospy.Time, box_size=None) -> None:
        self.latest_tracker_state = state
        self.last_tracking_rect_time = now
        if state == self.locked_state and box_size is not None:
            self.latest_box_size = box_size
        else:
            self.latest_box_size = None
        if state == self.locked_state:
            self.tracking_frames += 1
            self.non_tracking_frames = 0
            self.non_tracking_since = None
            if self.tracking_since is None:
                self.tracking_since = now
        else:
            self.non_tracking_frames += 1
            self.tracking_frames = 0
            self.tracking_since = None
            if self.non_tracking_since is None:
                self.non_tracking_since = now

    def _timer_cb(self, _event) -> None:
        with self.lock:
            now = rospy.Time.now()
            if (
                self.last_tracking_rect_time is not None
                and self.tracking_rect_timeout_sec > 0.0
                and (now - self.last_tracking_rect_time).to_sec()
                > self.tracking_rect_timeout_sec
            ):
                self._update_tracker_state(TRACKER_INIT, now)
            self._evaluate_stage()
            self._publish_controls()

    def _low_stage_box_fits(self):
        if self.low_max_box_ratio <= 0.0 and self.low_max_box_area_ratio <= 0.0:
            return True, "low box size gate disabled"
        if self.latest_box_size is None:
            return False, "no valid tracking box size for low stage"

        box_w, box_h = self.latest_box_size
        if self.low_max_box_ratio > 0.0:
            max_w = self.low_crop_width * self.low_max_box_ratio
            max_h = self.low_crop_height * self.low_max_box_ratio
            if box_w > max_w or box_h > max_h:
                return (
                    False,
                    "box %.1fx%.1f exceeds low side limit %.1fx%.1f"
                    % (box_w, box_h, max_w, max_h),
                )

        if self.low_max_box_area_ratio > 0.0:
            max_area = self.low_crop_width * self.low_crop_height * self.low_max_box_area_ratio
            box_area = box_w * box_h
            if box_area > max_area:
                return (
                    False,
                    "box area %.1f exceeds low area limit %.1f"
                    % (box_area, max_area),
                )

        return True, "box %.1fx%.1f fits low stage" % (box_w, box_h)

    def _target_state_allows_low(self) -> bool:
        return (
            not self.use_target_state_gate
            or self.latest_target_state == self.target_locked_state
        )

    def _evaluate_stage(self) -> None:
        if not self._effective_enabled():
            return

        now = rospy.Time.now()
        dwell_ok = (now - self.stage_enter_time).to_sec() >= self.min_stage_dwell_sec

        if self.stage == STAGE_HIGH and self.latest_tracker_state == self.locked_state:
            if not self._target_state_allows_low():
                return
            box_fits, box_reason = self._low_stage_box_fits()
            frames_ok = (
                self.switch_to_low_confirm_frames <= 0
                or self.tracking_frames >= self.switch_to_low_confirm_frames
            )
            elapsed = 0.0
            if self.tracking_since is not None:
                elapsed = (now - self.tracking_since).to_sec()
            time_ok = elapsed >= self.switch_to_low_delay_sec
            if dwell_ok and frames_ok and time_ok and box_fits:
                self._set_stage(
                    STAGE_LOW,
                    "target_state=%d, locked for %d frames / %.2fs, %s"
                    % (
                        self.latest_target_state,
                        self.tracking_frames,
                        elapsed,
                        box_reason,
                    ),
                )
            return

        if self.stage == STAGE_LOW and self.latest_tracker_state == self.locked_state:
            box_fits, box_reason = self._low_stage_box_fits()
            if not box_fits:
                self._set_stage(STAGE_HIGH, box_reason)
                return

        if self.stage == STAGE_LOW and self.latest_tracker_state != self.locked_state:
            frames_ok = (
                self.switch_to_high_confirm_frames <= 0
                or self.non_tracking_frames >= self.switch_to_high_confirm_frames
            )
            elapsed = 0.0
            if self.non_tracking_since is not None:
                elapsed = (now - self.non_tracking_since).to_sec()
            time_ok = elapsed >= self.switch_to_high_delay_sec
            if dwell_ok and frames_ok and time_ok:
                self._set_stage(
                    STAGE_HIGH,
                    "tracker state %d for %d frames / %.2fs"
                    % (self.latest_tracker_state, self.non_tracking_frames, elapsed),
                )

    def _cb_image(self, data) -> None:
        with self.lock:
            effective = self._effective_enabled()
            selected_stage = self.stage
            box = self.latest_box
            tracker_state = self.latest_tracker_state

        if not effective and not self.view_image and not self.publish_image:
            if self.publish_empty_when_disabled:
                self._publish_empty(data.header)
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(data, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[IntegratedTwoStage] image decode failed: %s", exc)
            return

        if not effective:
            if self.publish_empty_when_disabled:
                self._publish_empty(data.header)
            self._publish_visual_if_needed(bgr, [])
            return

        source_img = bgr
        roi = None
        if selected_stage == STAGE_LOW:
            roi = self._make_roi_for_box(box, tracker_state, bgr)
            if roi is None:
                self._publish_empty(data.header)
                return
            source_img = roi["image"]

        model = self.low_model if selected_stage == STAGE_LOW else self.high_model
        try:
            det = model.infer(source_img)
        except Exception as exc:
            rospy.logerr_throttle(
                2.0, "[IntegratedTwoStage] %s inference failed: %s", selected_stage, exc
            )
            return

        boxes = self._detections_to_boxes(det, model, data.header, roi, bgr.shape[:2])

        self.pub_output.publish(boxes)
        if self.publish_target_error:
            self._publish_target_error(boxes, bgr.shape[:2])
        self._publish_visual_if_needed(bgr, boxes.bounding_boxes)

    def _make_roi_for_box(self, box, tracker_state: int, bgr: np.ndarray):
        if box is None:
            return None
        if self.require_tracking_state_for_roi and tracker_state != TRACKER_TRACKING:
            return None
        img_hw = bgr.shape[:2]
        H, W = img_hw
        roi_rect = self._compute_roi(box, W, H)
        if roi_rect is None:
            return None
        x0, y0, roi_w, roi_h = roi_rect
        crop = bgr[y0:y0 + roi_h, x0:x0 + roi_w]
        if crop.size == 0:
            return None
        if self.resize_roi:
            out_img = cv2.resize(
                crop,
                (int(round(self.low_crop_width)), int(round(self.low_crop_height))),
                interpolation=self.roi_interpolation,
            )
        else:
            out_img = crop
        out_h, out_w = out_img.shape[:2]
        return {
            "rect": (x0, y0, roi_w, roi_h),
            "out_size": (out_w, out_h),
            "image": out_img,
        }

    def _compute_roi(self, box, image_w: int, image_h: int):
        if self.resize_roi:
            return self._compute_scaled_square_roi(box, image_w, image_h)
        return self._compute_fixed_roi(box, image_w, image_h)

    def _compute_fixed_roi(self, box, image_w: int, image_h: int):
        x, y, w, h = box
        crop_w = int(round(self.low_crop_width))
        crop_h = int(round(self.low_crop_height))
        if image_w <= 1 or image_h <= 1 or w <= 1.0 or h <= 1.0:
            return None
        if image_w < crop_w or image_h < crop_h:
            rospy.logwarn_throttle(
                2.0,
                "[IntegratedTwoStage] source image %dx%d is smaller than fixed crop %dx%d",
                image_w,
                image_h,
                crop_w,
                crop_h,
            )
            return None
        cx = x + 0.5 * w
        cy = y + 0.5 * h
        x0 = int(round(cx - 0.5 * crop_w))
        y0 = int(round(cy - 0.5 * crop_h))
        x0 = max(0, min(image_w - crop_w, x0))
        y0 = max(0, min(image_h - crop_h, y0))
        return x0, y0, crop_w, crop_h

    def _compute_scaled_square_roi(self, box, image_w: int, image_h: int):
        x, y, w, h = box
        if image_w <= 1 or image_h <= 1 or w <= 1.0 or h <= 1.0:
            return None
        max_side = float(min(image_w, image_h))
        side = max(w, h) * max(1.0, self.roi_scale)
        side = max(side, self.min_roi_size)
        if self.max_roi_size > 0.0:
            side = min(side, self.max_roi_size)
        side = min(side, max_side)
        side_i = int(round(side))
        side_i = max(2, min(int(max_side), side_i))

        cx = x + 0.5 * w
        cy = y + 0.5 * h
        x0 = int(round(cx - 0.5 * side_i))
        y0 = int(round(cy - 0.5 * side_i))
        x0 = max(0, min(image_w - side_i, x0))
        y0 = max(0, min(image_h - side_i, y0))
        return x0, y0, side_i, side_i

    def _detections_to_boxes(self, det, model: EmbeddedYolo, header, roi, img_hw):
        boxes = BoundingBoxes()
        boxes.header = header
        boxes.image_header = header
        H, W = img_hw

        sx = 1.0
        sy = 1.0
        x0 = 0.0
        y0 = 0.0
        max_x = float(W)
        max_y = float(H)
        if roi is not None:
            x0, y0, roi_w, roi_h = roi["rect"]
            out_w, out_h = roi["out_size"]
            sx = float(roi_w) / float(out_w)
            sy = float(roi_h) / float(out_h)

        for *xyxy, conf, cls in reversed(det):
            c = int(cls)
            box = BoundingBox()
            box.Class = model.class_name(c)
            box.probability = float(conf)
            box.xmin = int(round(max(0.0, min(max_x, x0 + float(xyxy[0]) * sx))))
            box.ymin = int(round(max(0.0, min(max_y, y0 + float(xyxy[1]) * sy))))
            box.xmax = int(round(max(0.0, min(max_x, x0 + float(xyxy[2]) * sx))))
            box.ymax = int(round(max(0.0, min(max_y, y0 + float(xyxy[3]) * sy))))
            if box.xmax > box.xmin and box.ymax > box.ymin:
                boxes.bounding_boxes.append(box)
        return boxes

    def _publish_empty(self, header) -> None:
        empty = BoundingBoxes()
        empty.header = header
        empty.image_header = header
        self.pub_output.publish(empty)

    def _publish_target_error(self, boxes: BoundingBoxes, img_hw: Tuple[int, int]) -> None:
        if self.error_pub is None or not boxes.bounding_boxes:
            return
        H, W = img_hw
        best = max(boxes.bounding_boxes, key=lambda b: float(b.probability))
        cx = 0.5 * (best.xmin + best.xmax)
        cy = 0.5 * (best.ymin + best.ymax)
        msg = Point()
        msg.x = (cx - W * 0.5) * (self.target_error_width / float(W))
        msg.y = (cy - H * 0.5) * (self.target_error_height / float(H))
        msg.z = self.camera_type
        self.error_pub.publish(msg)

    def _publish_visual_if_needed(self, bgr: np.ndarray, boxes) -> None:
        if not self.view_image and not self.publish_image:
            return
        if self.publish_image_async:
            with self.visual_publish_cv:
                self.pending_visual_task = (bgr.copy(), list(boxes))
                self.visual_publish_cv.notify()
        else:
            self._publish_visual_image(bgr, boxes)

    def _visual_publish_loop(self) -> None:
        while True:
            with self.visual_publish_cv:
                self.visual_publish_cv.wait_for(
                    lambda: self.pending_visual_task is not None
                    or self.stop_visual_publish_thread
                )
                if self.stop_visual_publish_thread:
                    break
                image, boxes = self.pending_visual_task
                self.pending_visual_task = None
            try:
                self._publish_visual_image(image, boxes)
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "[IntegratedTwoStage] visual publish failed: %s", exc)

    def _publish_visual_image(self, bgr: np.ndarray, boxes) -> None:
        image = bgr
        if boxes:
            image = bgr.copy()
            Annotator = self.modules.get("Annotator")
            colors = self.modules.get("colors")
            if Annotator is not None and colors is not None:
                annotator = Annotator(image, line_width=self.line_thickness, example="")
                for box in boxes:
                    cls_id = 0
                    label = "%s %.2f" % (box.Class, box.probability)
                    annotator.box_label(
                        [box.xmin, box.ymin, box.xmax, box.ymax],
                        label,
                        color=colors(cls_id, True),
                    )
                image = annotator.result()
            else:
                for box in boxes:
                    pt1 = (int(box.xmin), int(box.ymin))
                    pt2 = (int(box.xmax), int(box.ymax))
                    label = "%s %.2f" % (box.Class, box.probability)
                    cv2.rectangle(image, pt1, pt2, (0, 255, 0), max(1, self.line_thickness))
                    cv2.putText(
                        image,
                        label,
                        (pt1[0], max(0, pt1[1] - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        1,
                        cv2.LINE_AA,
                    )
        if self.view_image:
            cv2.imshow(str(int(self.camera_type)), image)
            cv2.waitKey(1)
        if self.publish_image and self.image_pub is not None:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(image, "bgr8"))

    def shutdown(self) -> None:
        if self.visual_publish_thread is not None:
            with self.visual_publish_cv:
                self.stop_visual_publish_thread = True
                self.visual_publish_cv.notify_all()
            self.visual_publish_thread.join(timeout=1.0)


if __name__ == "__main__":
    rospy.init_node("integrated_two_stage_detector")
    node = IntegratedTwoStageDetectorNode()
    rospy.spin()
