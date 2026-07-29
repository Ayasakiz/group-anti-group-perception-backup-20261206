#!/usr/bin/env python3
"""Two-stage YOLO + multi-target association tracker.

This node is intentionally additive: it reuses ``multi_assoc_tracker_node`` for
all multi-target association, selection, publishing, and visualization behavior,
then replaces the external detector topic with embedded high/low YOLO inference.

Stage policy:
  high: run full-frame inference, usually 1280x704;
  low: after the selected target is stable, crop around it and run 640x640.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from typing import List, Optional, Tuple

import cv2
import numpy as np

np.bool = np.bool_  # compatibility with older TensorRT/NumPy combinations

import rospy
import torch.backends.cudnn as cudnn
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Int32, String

_HERE = os.path.dirname(os.path.realpath(__file__))
_PKG_DIR = os.path.dirname(_HERE)
_SRC_DIR = os.path.dirname(_PKG_DIR)
_ASSOC_TRACKER_SCRIPTS_DIR = os.path.join(_SRC_DIR, "assoc_tracker_dual", "scripts")
for _path in (_HERE, _ASSOC_TRACKER_SCRIPTS_DIR):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from assoc_tracker_core import Detection, TrackerState  # noqa: E402
from integrated_two_stage_detector_node import (  # noqa: E402
    EmbeddedYolo,
    STAGE_HIGH,
    STAGE_LOW,
    TARGET_LOCKED,
    TARGET_LOST,
    TRACKER_INIT,
    TRACKER_TRACKING,
    _load_yolov5_modules,
)
from multi_assoc_tracker_node import MultiAssocTrackerNode  # noqa: E402


class MultiAssocTwoStageTrackerNode(MultiAssocTrackerNode):
    def __init__(self) -> None:
        self._two_stage_ready = False
        self._two_stage_stage_ready = False
        self._external_detections_warned = False
        super().__init__()

        self.stage_lock = threading.RLock()
        self._load_two_stage_params()
        self._init_two_stage_models()
        self._init_two_stage_ros()
        self._two_stage_stage_ready = True
        self._two_stage_ready = True
        self._publish_controls()

        rospy.loginfo(
            "[MultiAssocTwoStage] ready. high=%s low=%s stage=%s image=%s",
            self.high_model.weights,
            self.low_model.weights,
            self.stage,
            self.input_image_topic,
        )

    @staticmethod
    def _make_bool_pub(topic: str):
        if not topic:
            return None
        return rospy.Publisher(topic, Bool, queue_size=1, latch=True)

    @staticmethod
    def _make_float_pub(topic: str):
        if not topic:
            return None
        return rospy.Publisher(topic, Float32, queue_size=1)

    def _load_two_stage_params(self) -> None:
        self.global_detection_enable_topic = rospy.get_param(
            "~detection_enable_topic",
            "/control/detection_enable",
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.high_enable_topic = rospy.get_param("~high_enable_topic", "")
        self.low_enable_topic = rospy.get_param("~low_enable_topic", "")
        self.high_state_topic = rospy.get_param("~high_state_topic", "")
        self.low_state_topic = rospy.get_param("~low_state_topic", "")
        self.stage_state_topic = rospy.get_param("~stage_state_topic", "detection_stage")
        self.target_state_topic = rospy.get_param(
            "~target_state_topic",
            "/control/target_state",
        )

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
            0.0,
            float(rospy.get_param("~low_max_box_ratio", 0.9)),
        )
        self.low_max_box_area_ratio = max(
            0.0,
            float(rospy.get_param("~low_max_box_area_ratio", 0.9)),
        )
        self.reset_to_high_on_disable = self._as_bool(
            rospy.get_param("~reset_to_high_on_disable", True)
        )
        self.reset_to_high_on_route_disable = self._as_bool(
            rospy.get_param("~reset_to_high_on_route_disable", True)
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
        self.external_detections_fallback = self._as_bool(
            rospy.get_param("~external_detections_fallback", False)
        )

        self.latest_tracker_state = TRACKER_INIT
        self.tracking_frames = 0
        self.non_tracking_frames = 0
        self.tracking_since: Optional[rospy.Time] = None
        self.non_tracking_since: Optional[rospy.Time] = rospy.Time.now()
        self.stage_enter_time = rospy.Time.now()
        self.last_tracking_rect_time: Optional[rospy.Time] = None
        self.latest_box: Optional[Tuple[float, float, float, float]] = None
        self.latest_box_size: Optional[Tuple[float, float]] = None

    def _init_two_stage_models(self) -> None:
        self.yolo_pkg = rospy.get_param("~yolo_pkg", "yolov5_ros")
        self.modules = _load_yolov5_modules(self.yolo_pkg)
        device = self.modules["select_device"](str(rospy.get_param("~device", "")))
        cudnn.benchmark = True

        yolo_common = {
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
        }
        self.high_model = EmbeddedYolo(
            name="high",
            weights=rospy.get_param("~weights_high"),
            inference_size_h=int(rospy.get_param("~inference_size_h_high", 704)),
            inference_size_w=int(rospy.get_param("~inference_size_w_high", 1280)),
            **yolo_common,
        )
        self.low_model = EmbeddedYolo(
            name="low",
            weights=rospy.get_param("~weights_low"),
            inference_size_h=int(rospy.get_param("~inference_size_h_low", 640)),
            inference_size_w=int(rospy.get_param("~inference_size_w_low", 640)),
            **yolo_common,
        )

    def _init_two_stage_ros(self) -> None:
        self.pub_detection_state = self._make_bool_pub(self.detection_state_topic)
        self.pub_route_state = self._make_bool_pub(self.route_state_topic)
        self.pub_high_enable = self._make_bool_pub(self.high_enable_topic)
        self.pub_low_enable = self._make_bool_pub(self.low_enable_topic)
        self.pub_high_state = self._make_bool_pub(self.high_state_topic)
        self.pub_low_state = self._make_bool_pub(self.low_state_topic)
        self.pub_stage_state = rospy.Publisher(
            self.stage_state_topic,
            String,
            queue_size=1,
            latch=True,
        )

        rospy.Subscriber(
            self.global_detection_enable_topic,
            Bool,
            self._cb_global_detection_enable,
            queue_size=1,
        )
        if self.route_enable_topic:
            rospy.Subscriber(
                self.route_enable_topic,
                Bool,
                self._cb_route_enable,
                queue_size=1,
            )
        if self.use_target_state_gate and self.target_state_topic:
            rospy.Subscriber(
                self.target_state_topic,
                Int32,
                self._cb_target_state,
                queue_size=1,
            )
        rospy.Timer(rospy.Duration(0.1), self._timer_stage_cb)

    @staticmethod
    def _normalize_stage(value) -> str:
        stage = str(value).strip().lower()
        aliases = {
            "search": STAGE_HIGH,
            "large": STAGE_HIGH,
            "1280": STAGE_HIGH,
            "1280x704": STAGE_HIGH,
            "full": STAGE_HIGH,
            "lock": STAGE_LOW,
            "locked": STAGE_LOW,
            "small": STAGE_LOW,
            "640": STAGE_LOW,
            "640x640": STAGE_LOW,
            "roi": STAGE_LOW,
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

    def _effective_detection_enabled(self) -> bool:
        return bool(self.detection_enabled) and bool(getattr(self, "route_enabled", True))

    def _publish_controls(self) -> None:
        if not getattr(self, "_two_stage_stage_ready", False):
            return
        effective = self._effective_detection_enabled()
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
        rospy.loginfo("[MultiAssocTwoStage] stage -> %s (%s)", stage, reason)
        self._publish_controls()

    def _cb_enable(self, msg: Bool) -> None:
        super()._cb_enable(msg)
        if not getattr(self, "_two_stage_stage_ready", False):
            return
        if not bool(msg.data):
            with self.stage_lock:
                self._reset_stage_state(reset_stage=self.reset_to_high_on_disable)
                self._publish_controls()

    def _cb_detection_state(self, msg: Bool) -> None:
        self.detection_enabled = bool(msg.data)

    def _cb_global_detection_enable(self, msg: Bool) -> None:
        with self.stage_lock:
            self.detection_enabled = bool(msg.data)
            if not self.detection_enabled and self.reset_to_high_on_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()

    def _cb_route_enable(self, msg: Bool) -> None:
        with self.stage_lock:
            self.route_enabled = bool(msg.data)
            if not self.route_enabled and self.reset_to_high_on_route_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()

    def _cb_target_state(self, msg: Int32) -> None:
        with self.stage_lock:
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
        self.latest_box = None
        self.latest_box_size = None
        if reset_stage:
            self.stage = STAGE_HIGH
            self.stage_enter_time = rospy.Time.now()

    def _publish_tracking_rect(
        self,
        box: Optional[Tuple[float, float, float, float]],
        conf: float,
        state: TrackerState,
        img_wh: Optional[Tuple[int, int]],
        target_id: int = 0,
        measurement_valid: Optional[bool] = None,
    ) -> None:
        super()._publish_tracking_rect(
            box,
            conf,
            state,
            img_wh,
            target_id,
            measurement_valid,
        )
        if not getattr(self, "_two_stage_stage_ready", False):
            return
        with self.stage_lock:
            self._update_tracker_stage_state(state, box)

    def _update_tracker_stage_state(
        self,
        state: TrackerState,
        box: Optional[Tuple[float, float, float, float]],
    ) -> None:
        now = rospy.Time.now()
        state_int = int(state)
        box_size = None
        if box is not None:
            self.latest_box = box
            box_size = (float(box[2]), float(box[3]))
        elif state_int != self.locked_state:
            self.latest_box = None
        self._update_tracker_state(state_int, now, box_size)
        self._evaluate_stage()
        self._publish_controls()

    def _update_tracker_state(
        self,
        state: int,
        now: rospy.Time,
        box_size: Optional[Tuple[float, float]] = None,
    ) -> None:
        self.latest_tracker_state = int(state)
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

    def _timer_stage_cb(self, _event) -> None:
        if not getattr(self, "_two_stage_stage_ready", False):
            return
        with self.stage_lock:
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

    def _low_stage_box_fits(self) -> Tuple[bool, str]:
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
        if not self._effective_detection_enabled():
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

    def _cb_detections(self, msg) -> None:
        if getattr(self, "external_detections_fallback", False):
            super()._cb_detections(msg)
            return
        if not self._external_detections_warned:
            rospy.logwarn(
                "[MultiAssocTwoStage] ignoring external detections; embedded two-stage detection is active"
            )
            self._external_detections_warned = True

    def _cb_image(self, msg: Image) -> None:
        if not getattr(self, "_two_stage_ready", False):
            return

        with self.stage_lock:
            effective_detection = self._effective_detection_enabled()
            selected_stage = self.stage
            roi_box = self.latest_box
            tracker_state = self.latest_tracker_state
            tracker_enabled = self.enabled

        need_visual = self._has_result_output()
        if not tracker_enabled and not effective_detection and not need_visual:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[MultiAssocTwoStage] cv_bridge failed: %s", exc)
            return

        self._record_input_frame(bgr)

        stamp = msg.header.stamp.to_sec() if msg.header.stamp else rospy.Time.now().to_sec()
        with self.image_lock:
            self.image_buffer.append((stamp, bgr))

        detections: List[Detection] = []
        used_stage = selected_stage
        roi = None

        if effective_detection:
            model = self.high_model
            source_img = bgr
            if selected_stage == STAGE_LOW:
                roi = self._make_roi_for_box(roi_box, tracker_state, bgr)
                if roi is None:
                    with self.stage_lock:
                        self._set_stage(STAGE_HIGH, "low ROI unavailable")
                    used_stage = STAGE_HIGH
                else:
                    used_stage = STAGE_LOW
                    model = self.low_model
                    source_img = roi["image"]

            try:
                det = model.infer(source_img)
            except Exception as exc:
                rospy.logerr_throttle(
                    2.0,
                    "[MultiAssocTwoStage] %s inference failed: %s",
                    used_stage,
                    exc,
                )
                return

            detections = self._detections_to_assoc(det, roi, bgr.shape[:2], model)

        if tracker_enabled:
            self._process_frame(bgr, detections, stamp, rospy.Time.now().to_sec())
            self.last_detection_step_wall = time.time()
        elif effective_detection:
            self._publish_detection_overlay_image(bgr, detections)
        else:
            self._publish_passthrough_image(bgr)

    def _make_roi_for_box(self, box, tracker_state: int, bgr: np.ndarray):
        if box is None:
            return None
        if self.require_tracking_state_for_roi and int(tracker_state) != TRACKER_TRACKING:
            return None
        height, width = bgr.shape[:2]
        roi_rect = self._compute_roi(box, width, height)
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
                "[MultiAssocTwoStage] source image %dx%d smaller than fixed crop %dx%d",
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

    def _detections_to_assoc(self, det, roi, img_hw: Tuple[int, int], model=None) -> List[Detection]:
        height, width = img_hw
        sx = 1.0
        sy = 1.0
        x0 = 0.0
        y0 = 0.0
        if roi is not None:
            x0, y0, roi_w, roi_h = roi["rect"]
            out_w, out_h = roi["out_size"]
            sx = float(roi_w) / float(out_w)
            sy = float(roi_h) / float(out_h)

        detections: List[Detection] = []
        for *xyxy, conf, cls in reversed(det):
            cls_id = int(cls)
            class_label = ""
            if model is not None:
                try:
                    class_label = str(model.class_name(cls_id))
                except Exception:
                    class_label = ""
            xmin = max(0.0, min(float(width), x0 + float(xyxy[0]) * sx))
            ymin = max(0.0, min(float(height), y0 + float(xyxy[1]) * sy))
            xmax = max(0.0, min(float(width), x0 + float(xyxy[2]) * sx))
            ymax = max(0.0, min(float(height), y0 + float(xyxy[3]) * sy))
            if not self._detection_passes_filters(
                xmin=xmin,
                ymin=ymin,
                xmax=xmax,
                ymax=ymax,
                confidence=float(conf),
                class_id=cls_id,
                class_label=class_label,
                img_hw=img_hw,
            ):
                continue
            detections.append(
                Detection(
                    xmin=xmin,
                    ymin=ymin,
                    xmax=xmax,
                    ymax=ymax,
                    confidence=float(conf),
                    cls=cls_id,
                )
            )
        return detections


def main() -> None:
    rospy.init_node("multi_assoc_tracker_two_stage", anonymous=False)
    MultiAssocTwoStageTrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
