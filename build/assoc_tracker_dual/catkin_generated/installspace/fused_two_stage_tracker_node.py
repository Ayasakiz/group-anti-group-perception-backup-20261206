#!/usr/bin/env python3
"""Fused two-stage YOLO inference and association tracking for one route.

This node keeps the tracker-facing ROS API used by camera_manager:

  image -> YOLO high/low inference -> AssocTracker.step()
        -> tracking_rect + target_error_internal + result_image

It is intentionally separate from assoc_tracker_node.py so the original launch
files can keep using the existing detector -> tracker topic pipeline.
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
from cv_bridge import CvBridge
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

try:
    from tools import AsyncVideoWriter
except ImportError:
    rospy.logwarn("[FusedTwoStage] tools.py not found. Video utilities disabled.")
    AsyncVideoWriter = None

from assoc_topics import DEFAULT_TOPICS
from assoc_tracker_core import AssocParams, AssocTracker, Detection, TrackerState
from integrated_two_stage_detector_node import (
    EmbeddedYolo,
    STAGE_HIGH,
    STAGE_LOW,
    TARGET_LOCKED,
    TARGET_LOST,
    TRACKER_INIT,
    TRACKER_TRACKING,
    _load_yolov5_modules,
)
from target_error_frame_lock import TargetErrorFrameLocker


STATE_COLORS = {
    TrackerState.INITIALIZING: (0, 255, 255),
    TrackerState.TRACKING: (0, 255, 0),
    TrackerState.LOST: (0, 0, 255),
}


class H264RtpStreamer:
    def __init__(
        self,
        *,
        name: str,
        target_host: str,
        target_port: int,
        fps: float,
        bitrate_kbps: int,
        keyframe_interval: int,
        use_hw_encoder: bool,
        auto_fallback_software: bool,
    ) -> None:
        self.name = name
        self.target_host = str(target_host)
        self.target_port = int(target_port)
        self.fps = max(float(fps), 1.0)
        self.bitrate_kbps = max(int(bitrate_kbps), 1)
        self.keyframe_interval = max(int(keyframe_interval), 1)
        self.use_hw_encoder = bool(use_hw_encoder)
        self.auto_fallback_software = bool(auto_fallback_software)
        self.writer = None
        self.writer_size = None
        self.writer_encoder = None
        self.frames_streamed = 0
        self.frame_interval = 1.0 / self.fps
        self.next_write_time = 0.0
        self.fps_window_start = 0.0
        self.fps_window_frames = 0
        self.actual_fps = 0.0

    def wants_frame(self) -> bool:
        return self.next_write_time <= 0.0 or time.monotonic() >= self.next_write_time

    def write(self, frame: np.ndarray) -> bool:
        now = time.monotonic()
        if self.next_write_time > 0.0 and now < self.next_write_time:
            return False

        height, width = frame.shape[:2]
        if not self._ensure_writer(width, height):
            return False

        try:
            self.writer.write(np.ascontiguousarray(frame))
        except cv2.error as exc:
            rospy.logerr_throttle(
                2.0,
                "[FusedTwoStage] H264 RTP write failed for %s: %s",
                self.name,
                exc,
            )
            self.close()
            return False

        self.frames_streamed += 1
        self._advance_schedule(now)
        self._update_actual_fps(now)
        return True

    def _advance_schedule(self, now: float) -> None:
        if self.next_write_time <= 0.0:
            self.next_write_time = now + self.frame_interval
            return
        self.next_write_time += self.frame_interval
        if self.next_write_time < now - self.frame_interval:
            self.next_write_time = now + self.frame_interval

    def _update_actual_fps(self, now: float) -> None:
        if self.fps_window_start <= 0.0:
            self.fps_window_start = now
            self.fps_window_frames = 1
            return
        self.fps_window_frames += 1
        elapsed = now - self.fps_window_start
        if elapsed >= 0.5:
            self.actual_fps = self.fps_window_frames / max(elapsed, 1e-6)
            self.fps_window_start = now
            self.fps_window_frames = 0

    def _ensure_writer(self, width: int, height: int) -> bool:
        if self.writer is not None and self.writer.isOpened():
            if self.writer_size == (width, height):
                return True
            self.close()

        encoder_order = []
        if self.use_hw_encoder:
            encoder_order.append("nvv4l2h264enc")
        if not self.use_hw_encoder or self.auto_fallback_software:
            encoder_order.append("x264enc")

        for encoder in encoder_order:
            pipeline = self._build_pipeline(width, height, encoder)
            writer = cv2.VideoWriter(
                pipeline,
                cv2.CAP_GSTREAMER,
                0,
                self.fps,
                (width, height),
                True,
            )
            if writer.isOpened():
                self.writer = writer
                self.writer_size = (width, height)
                self.writer_encoder = encoder
                return True
            writer.release()
            rospy.logwarn(
                "[FusedTwoStage] H264 RTP %s failed to open pipeline with %s",
                self.name,
                encoder,
            )

        rospy.logerr_throttle(
            5.0,
            "[FusedTwoStage] H264 RTP %s has no usable encoder pipeline",
            self.name,
        )
        return False

    def _build_pipeline(self, width: int, height: int, encoder: str) -> str:
        fps_int = max(1, int(round(self.fps)))
        appsrc_caps = (
            "appsrc is-live=true block=false do-timestamp=true format=time "
            f"caps=video/x-raw,format=BGR,width={width},height={height},framerate={fps_int}/1"
        )
        common_tail = (
            f"! h264parse ! rtph264pay config-interval=1 pt=96 "
            f"! udpsink host={self.target_host} port={self.target_port} sync=false async=false"
        )

        if encoder == "nvv4l2h264enc":
            bitrate_bps = self.bitrate_kbps * 1000
            return (
                f"{appsrc_caps} ! queue leaky=downstream max-size-buffers=2 "
                f"! videoconvert ! video/x-raw,format=BGRx "
                f"! nvvidconv ! video/x-raw(memory:NVMM),format=NV12,width={width},height={height},framerate={fps_int}/1 "
                f"! nvv4l2h264enc bitrate={bitrate_bps} control-rate=1 insert-sps-pps=true "
                f"iframeinterval={self.keyframe_interval} idrinterval={self.keyframe_interval} {common_tail}"
            )

        return (
            f"{appsrc_caps} ! queue leaky=downstream max-size-buffers=2 "
            f"! videoconvert ! x264enc tune=zerolatency speed-preset=veryfast "
            f"bitrate={self.bitrate_kbps} key-int-max={self.keyframe_interval} {common_tail}"
        )

    def close(self) -> None:
        if self.writer is not None:
            self.writer.release()
        self.writer = None
        self.writer_size = None
        self.writer_encoder = None


class FusedTwoStageTrackerNode:
    def __init__(self) -> None:
        topics = DEFAULT_TOPICS
        self.input_image_topic = rospy.get_param(
            "~input_image_topic", topics.short.image_raw
        )
        self.error_topic = rospy.get_param(
            "~error_topic", topics.short.local_target_error_internal
        )
        self.enable_topic = rospy.get_param("~enable_topic", topics.short.local_enable)
        self.state_topic = rospy.get_param("~state_topic", "")
        self.initial_enable = self._as_bool(rospy.get_param("~initial_enable", True))

        camera_type_param = int(rospy.get_param("~camera_type", -1))
        if camera_type_param in (0, 1):
            self.camera_type = float(camera_type_param)
        else:
            topic_for_infer = self.input_image_topic.lower()
            self.camera_type = (
                1.0
                if "camera1" in topic_for_infer
                or "tele" in topic_for_infer
                or "long" in topic_for_infer
                else 0.0
            )
        self.cam_tag = "long" if self.camera_type == 1.0 else "short"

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
        self.stage_state_topic = rospy.get_param("~stage_state_topic", "detection_stage")
        self.target_state_topic = rospy.get_param(
            "~target_state_topic", topics.control.target_state
        )

        self.detection_enabled = self._as_bool(
            rospy.get_param("~initial_detection_enable", True)
        )
        self.route_enabled = self._as_bool(rospy.get_param("~initial_route_enable", True))
        self.enabled = bool(self.initial_enable)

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
            0.0, float(rospy.get_param("~low_max_box_ratio", 0.9))
        )
        self.low_max_box_area_ratio = max(
            0.0, float(rospy.get_param("~low_max_box_area_ratio", 0.9))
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

        self.publish_result_image = self._as_bool(
            rospy.get_param("~publish_result_image", True)
        )
        self.result_image_topic = rospy.get_param(
            "~result_image_topic", topics.short.local_result_image
        )
        self.result_image_async = self._as_bool(rospy.get_param("~result_image_async", True))
        self.result_image_width = int(rospy.get_param("~result_image_width", 0))
        self.result_image_height = int(rospy.get_param("~result_image_height", 0))
        self.publish_lost_box = self._as_bool(rospy.get_param("~publish_lost_box", True))
        self.lost_box_keep_frames = int(rospy.get_param("~lost_box_keep_frames", 6))
        self.stream_result_h264 = self._as_bool(
            rospy.get_param("~stream_result_h264", False)
        )
        self.result_stream_host = str(
            rospy.get_param("~result_stream_host", "127.0.0.1")
        )
        self.result_stream_port = int(
            rospy.get_param(
                "~result_stream_port", 5601 if self.cam_tag == "long" else 5600
            )
        )
        self.result_stream_fps = float(rospy.get_param("~result_stream_fps", 20.0))
        self.result_stream_bitrate_kbps = int(
            rospy.get_param("~result_stream_bitrate_kbps", 4000)
        )
        self.result_stream_keyframe_interval = int(
            rospy.get_param("~result_stream_keyframe_interval", 30)
        )
        self.result_stream_use_hw_encoder = self._as_bool(
            rospy.get_param("~result_stream_use_hw_encoder", True)
        )
        self.result_stream_auto_fallback_software = self._as_bool(
            rospy.get_param("~result_stream_auto_fallback_software", True)
        )
        self.result_fps_topic = str(rospy.get_param("~result_fps_topic", "result_fps"))
        self.result_fps_window_start = 0.0
        self.result_fps_window_frames = 0
        self.result_fps = 0.0
        if self.stream_result_h264 and not self.result_image_async:
            rospy.logwarn(
                "[FusedTwoStage] H264 RTP streaming requires async result output; forcing result_image_async=true"
            )
            self.result_image_async = True
        self.target_error_w = float(rospy.get_param("~target_error_width", 1920.0))
        self.target_error_h = float(rospy.get_param("~target_error_height", 1080.0))
        self.target_error_frame_locker = TargetErrorFrameLocker.from_ros_params(
            rospy,
            log_func=lambda *args, **kwargs: None,
            log_label="[FusedTwoStage] Target error",
        )

        self.video_recording_enable_topic = rospy.get_param(
            "~video_recording_enable_topic", topics.control.video_recording_enable
        )
        self.video_recording_state_topic = rospy.get_param(
            "~video_recording_state_topic", topics.control.video_recording_state
        )
        self.video_fps = float(rospy.get_param("~video_fps", 60.0))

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
        self.params = self._load_tracker_params()
        self.tracker = AssocTracker(self.params)
        self.tracker_lock = threading.Lock()
        self.state_lock = threading.RLock()

        self.bridge = CvBridge()
        self.latest_tracker_state = TRACKER_INIT
        self.tracking_frames = 0
        self.non_tracking_frames = 0
        self.tracking_since: Optional[rospy.Time] = None
        self.non_tracking_since: Optional[rospy.Time] = rospy.Time.now()
        self.stage_enter_time = rospy.Time.now()
        self.last_tracking_rect_time: Optional[rospy.Time] = None
        self.latest_box: Optional[Tuple[float, float, float, float]] = None
        self.latest_box_size = None

        self.pub_box = rospy.Publisher("tracking_rect", Float32MultiArray, queue_size=10)
        self.pub_error = rospy.Publisher(self.error_topic, Quaternion, queue_size=10)
        self.pub_state = None
        if self.state_topic:
            self.pub_state = rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
        self.pub_detection_state = self._make_bool_pub(self.detection_state_topic)
        self.pub_route_state = self._make_bool_pub(self.route_state_topic)
        self.pub_high_enable = self._make_bool_pub(self.high_enable_topic)
        self.pub_low_enable = self._make_bool_pub(self.low_enable_topic)
        self.pub_high_state = self._make_bool_pub(self.high_state_topic)
        self.pub_low_state = self._make_bool_pub(self.low_state_topic)
        self.pub_stage_state = rospy.Publisher(
            self.stage_state_topic, String, queue_size=1, latch=True
        )
        self.pub_video_recording_state = rospy.Publisher(
            self.video_recording_state_topic, Bool, queue_size=1, latch=True
        )
        self.pub_result_fps = self._make_float_pub(self.result_fps_topic)

        self.pub_result = None
        if self.publish_result_image:
            self.pub_result = rospy.Publisher(self.result_image_topic, Image, queue_size=2)
        self.result_streamer = None
        if self.stream_result_h264:
            self.result_streamer = H264RtpStreamer(
                name=self.cam_tag,
                target_host=self.result_stream_host,
                target_port=self.result_stream_port,
                fps=self.result_stream_fps,
                bitrate_kbps=self.result_stream_bitrate_kbps,
                keyframe_interval=self.result_stream_keyframe_interval,
                use_hw_encoder=self.result_stream_use_hw_encoder,
                auto_fallback_software=self.result_stream_auto_fallback_software,
            )

        self.result_publish_thread = None
        self.result_publish_cv = threading.Condition()
        self.pending_result_task = None
        self.stop_result_publish_thread = False
        if (
            self.pub_result is not None or self.result_streamer is not None
        ) and self.result_image_async:
            self.result_publish_thread = threading.Thread(
                target=self._result_publish_loop,
                name="fused_result_pub_%s" % self.cam_tag,
                daemon=True,
            )
            self.result_publish_thread.start()

        self.video_writer = None
        self.video_path_prefix = "/home/ubuntu/catkin_ws/tmp/video_%s" % self.cam_tag
        if (
            self._as_bool(rospy.get_param("~enable_video_recording", False))
            and AsyncVideoWriter is not None
        ):
            self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)

        rospy.Subscriber(
            self.input_image_topic,
            Image,
            self._cb_image,
            queue_size=1,
            buff_size=2**24,
        )
        rospy.Subscriber(self.enable_topic, Bool, self._cb_enable, queue_size=1)
        rospy.Subscriber(
            self.global_enable_topic, Bool, self._cb_global_enable, queue_size=1
        )
        if self.route_enable_topic:
            rospy.Subscriber(self.route_enable_topic, Bool, self._cb_route_enable, queue_size=1)
        if self.use_target_state_gate and self.target_state_topic:
            rospy.Subscriber(self.target_state_topic, Int32, self._cb_target_state, queue_size=1)
        rospy.Subscriber(
            self.video_recording_enable_topic, Bool, self._cb_record_enable, queue_size=1
        )
        rospy.Subscriber("~enable_record", Bool, self._cb_record_enable, queue_size=1)

        rospy.Timer(rospy.Duration(0.1), self._timer_cb)
        rospy.on_shutdown(self._on_shutdown)

        self._publish_controls()
        self._publish_state()
        self._publish_video_recording_state()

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

    @staticmethod
    def _make_float_pub(topic: str):
        if not topic:
            return None
        return rospy.Publisher(topic, Float32, queue_size=1)

    def _load_tracker_params(self) -> AssocParams:
        p = AssocParams()
        p.hist_h_bins = int(rospy.get_param("~hist_h_bins", p.hist_h_bins))
        p.hist_s_bins = int(rospy.get_param("~hist_s_bins", p.hist_s_bins))
        p.hist_inner_ratio = float(rospy.get_param("~hist_inner_ratio", p.hist_inner_ratio))
        p.s_min = int(rospy.get_param("~hist_s_min", p.s_min))
        p.v_min = int(rospy.get_param("~hist_v_min", p.v_min))
        p.v_max = int(rospy.get_param("~hist_v_max", p.v_max))

        p.gate_dist_ratio = float(rospy.get_param("~gate_dist_ratio", p.gate_dist_ratio))
        p.gate_dist_abs_min = float(
            rospy.get_param("~gate_dist_abs_min", p.gate_dist_abs_min)
        )
        p.gate_area_ratio_min = float(
            rospy.get_param("~gate_area_ratio_min", p.gate_area_ratio_min)
        )
        p.gate_area_ratio_max = float(
            rospy.get_param("~gate_area_ratio_max", p.gate_area_ratio_max)
        )
        p.gate_iou_min = float(rospy.get_param("~gate_iou_min", p.gate_iou_min))
        p.gate_hist_dist = float(rospy.get_param("~gate_hist_dist", p.gate_hist_dist))

        p.w_dist = float(rospy.get_param("~w_dist", p.w_dist))
        p.w_area = float(rospy.get_param("~w_area", p.w_area))
        p.w_hist = float(rospy.get_param("~w_hist", p.w_hist))
        p.w_iou = float(rospy.get_param("~w_iou", p.w_iou))

        p.box_blend_alpha = float(rospy.get_param("~box_blend_alpha", p.box_blend_alpha))
        p.hist_blend_beta = float(rospy.get_param("~hist_blend_beta", p.hist_blend_beta))
        p.hist_update_cost_th = float(
            rospy.get_param("~hist_update_cost_th", p.hist_update_cost_th)
        )

        p.init_confirm_frames = int(
            rospy.get_param("~init_confirm_frames", p.init_confirm_frames)
        )
        p.init_window_size = int(rospy.get_param("~init_window_size", p.init_window_size))
        p.init_required_hits = int(
            rospy.get_param("~init_required_hits", p.init_required_hits)
        )
        p.max_missed_tracking = int(
            rospy.get_param("~max_missed_tracking", p.max_missed_tracking)
        )
        p.max_lost_frames = int(rospy.get_param("~max_lost_frames", p.max_lost_frames))
        p.lost_gate_inflate = float(
            rospy.get_param("~lost_gate_inflate", p.lost_gate_inflate)
        )
        p.lost_gate_iou_min = float(
            rospy.get_param("~lost_gate_iou_min", p.lost_gate_iou_min)
        )
        p.lost_reacquire_confirm_frames = int(
            rospy.get_param("~lost_reacquire_confirm_frames", p.lost_reacquire_confirm_frames)
        )
        p.lost_reacquire_iou_min = float(
            rospy.get_param("~lost_reacquire_iou_min", p.lost_reacquire_iou_min)
        )
        p.miss_retry_inflate = float(
            rospy.get_param("~miss_retry_inflate", p.miss_retry_inflate)
        )
        p.tracking_switch_confirm_frames = int(
            rospy.get_param(
                "~tracking_switch_confirm_frames",
                p.tracking_switch_confirm_frames,
            )
        )
        p.tracking_switch_dist_ratio = float(
            rospy.get_param("~tracking_switch_dist_ratio", p.tracking_switch_dist_ratio)
        )
        p.tracking_switch_dist_abs_min = float(
            rospy.get_param(
                "~tracking_switch_dist_abs_min",
                p.tracking_switch_dist_abs_min,
            )
        )
        p.tracking_switch_iou_min = float(
            rospy.get_param("~tracking_switch_iou_min", p.tracking_switch_iou_min)
        )
        p.tracking_switch_candidate_iou_min = float(
            rospy.get_param(
                "~tracking_switch_candidate_iou_min",
                p.tracking_switch_candidate_iou_min,
            )
        )
        p.init_strategy = str(rospy.get_param("~init_strategy", p.init_strategy))
        p.init_conf_threshold = float(
            rospy.get_param("~init_conf_threshold", p.init_conf_threshold)
        )
        p.init_candidate_max_missed = int(
            rospy.get_param("~init_candidate_max_missed", p.init_candidate_max_missed)
        )
        p.use_velocity = self._as_bool(rospy.get_param("~use_velocity", p.use_velocity))
        p.velocity_lr = float(rospy.get_param("~velocity_lr", p.velocity_lr))
        return p

    def _effective_detection_enabled(self) -> bool:
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def _publish_controls(self) -> None:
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
        self._publish_controls()

    def _cb_enable(self, msg: Bool) -> None:
        was_enabled = self.enabled
        self.enabled = bool(msg.data)
        if self.enabled != was_enabled:
            self._publish_state()
        if not self.enabled:
            self.target_error_frame_locker.reset()
            with self.tracker_lock:
                self.tracker.reset()
            with self.state_lock:
                self._reset_stage_state(reset_stage=self.reset_to_high_on_disable)
                self._publish_controls()
            self._publish_tracking_rect(None, 0.0, TrackerState.INITIALIZING)

    def _cb_global_enable(self, msg: Bool) -> None:
        with self.state_lock:
            self.detection_enabled = bool(msg.data)
            if not self.detection_enabled and self.reset_to_high_on_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()

    def _cb_route_enable(self, msg: Bool) -> None:
        with self.state_lock:
            self.route_enabled = bool(msg.data)
            if not self.route_enabled and self.reset_to_high_on_route_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()

    def _cb_target_state(self, msg: Int32) -> None:
        with self.state_lock:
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
            box_size = (box[2], box[3])
        elif state_int != self.locked_state:
            self.latest_box = None
        self._update_tracker_state(state_int, now, box_size)
        self._evaluate_stage()
        self._publish_controls()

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
        with self.state_lock:
            now = rospy.Time.now()
            if (
                self.last_tracking_rect_time is not None
                and self.tracking_rect_timeout_sec > 0.0
                and (now - self.last_tracking_rect_time).to_sec()
                > self.tracking_rect_timeout_sec
            ):
                self._update_tracker_state(TRACKER_INIT, now)
            self._evaluate_stage()
            # self._publish_controls()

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

    def _cb_image(self, msg: Image) -> None:
        with self.state_lock:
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
            rospy.logwarn_throttle(5.0, "[FusedTwoStage] cv_bridge failed: %s", exc)
            return

        writer = self.video_writer
        if writer is not None:
            writer.push(bgr.copy())

        detections: List[Detection] = []
        model = self.high_model
        used_stage = selected_stage
        roi = None

        if effective_detection:
            source_img = bgr
            if selected_stage == STAGE_LOW:
                roi = self._make_roi_for_box(roi_box, tracker_state, bgr)
                if roi is None:
                    with self.state_lock:
                        self._set_stage(STAGE_HIGH, "low ROI unavailable")
                    used_stage = STAGE_HIGH
                    model = self.high_model
                    source_img = bgr
                else:
                    used_stage = STAGE_LOW
                    model = self.low_model
                    source_img = roi["image"]

            try:
                det = model.infer(source_img)
            except Exception as exc:
                rospy.logerr_throttle(
                    2.0, "[FusedTwoStage] %s inference failed: %s", used_stage, exc
                )
                return

            detections = self._detections_to_assoc(det, roi, bgr.shape[:2])

        if tracker_enabled:
            state, box, conf, match_idx, lost_frames = self._step_tracker(bgr, detections)

            output_box = self._box_for_output(box, state, lost_frames)
            self._publish_tracking_rect(output_box, conf, state, (bgr.shape[1], bgr.shape[0]))
            if state == TrackerState.TRACKING and box is not None:
                self._publish_target_error(box, (bgr.shape[1], bgr.shape[0]), 0)
            else:
                self._publish_target_error(box, (bgr.shape[1], bgr.shape[0]), 1)
            if self._has_result_output():
                self._publish_result_image(bgr, detections, output_box, state, match_idx)

            with self.state_lock:
                self._update_tracker_stage_state(state, box)
        elif effective_detection:
            self._publish_detection_overlay_image(bgr, detections)
        else:
            self._publish_passthrough_image(bgr)

    def _step_tracker(self, bgr: np.ndarray, detections: List[Detection]):
        H, W = bgr.shape[:2]
        image_center = (W * 0.5, H * 0.5)
        with self.tracker_lock:
            state, box, conf = self.tracker.step(bgr, detections, image_center)
            match_idx = self.tracker.last_match_idx
            lost_frames = self.tracker.lost_frames
        return state, box, conf, match_idx, lost_frames

    def _make_roi_for_box(self, box, tracker_state: int, bgr: np.ndarray):
        if box is None:
            return None
        if self.require_tracking_state_for_roi and tracker_state != TRACKER_TRACKING:
            return None
        H, W = bgr.shape[:2]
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
                "[FusedTwoStage] source image %dx%d smaller than fixed crop %dx%d",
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

    def _detections_to_assoc(self, det, roi, img_hw: Tuple[int, int]) -> List[Detection]:
        H, W = img_hw
        sx = 1.0
        sy = 1.0
        x0 = 0.0
        y0 = 0.0
        if roi is not None:
            x0, y0, roi_w, roi_h = roi["rect"]
            out_w, out_h = roi["out_size"]
            sx = float(roi_w) / float(out_w)
            sy = float(roi_h) / float(out_h)

        out: List[Detection] = []
        for *xyxy, conf, cls in reversed(det):
            xmin = max(0.0, min(float(W), x0 + float(xyxy[0]) * sx))
            ymin = max(0.0, min(float(H), y0 + float(xyxy[1]) * sy))
            xmax = max(0.0, min(float(W), x0 + float(xyxy[2]) * sx))
            ymax = max(0.0, min(float(H), y0 + float(xyxy[3]) * sy))
            if xmax - xmin < 2.0 or ymax - ymin < 2.0:
                continue
            out.append(
                Detection(
                    xmin=xmin,
                    ymin=ymin,
                    xmax=xmax,
                    ymax=ymax,
                    confidence=float(conf),
                    cls=int(cls),
                )
            )
        return out

    def _box_for_output(
        self,
        box: Optional[Tuple[float, float, float, float]],
        state: TrackerState,
        lost_frames: int = 0,
    ) -> Optional[Tuple[float, float, float, float]]:
        if state == TrackerState.LOST:
            if not self.publish_lost_box:
                return None
            keep = int(self.lost_box_keep_frames)
            if keep >= 0 and int(lost_frames) >= keep:
                return None
        return box

    def _publish_tracking_rect(
        self,
        box: Optional[Tuple[float, float, float, float]],
        conf: float,
        state: TrackerState,
        img_wh: Optional[Tuple[int, int]] = None,
    ) -> None:
        msg = Float32MultiArray()
        if box is not None and state != TrackerState.INITIALIZING:
            msg.data = [
                float(box[0]),
                float(box[1]),
                float(box[2]),
                float(box[3]),
                float(conf),
                float(int(state)),
            ]
        else:
            msg.data = [0.0, 0.0, 0.0, 0.0, 0.0, float(int(state))]
        if img_wh is not None:
            msg.data.extend([float(img_wh[0]), float(img_wh[1])])
        self.pub_box.publish(msg)

    def _publish_target_error(
        self,
        box: Optional[Tuple[float, float, float, float]],
        img_wh: Tuple[int, int],
        lost: int,
    ) -> None:
        W, H = img_wh
        if box is not None:
            cx = box[0] + 0.5 * box[2]
            cy = box[1] + 0.5 * box[3]
            ex = (cx - W * 0.5) * (self.target_error_w / float(W))
            ey = (cy - H * 0.5) * (self.target_error_h / float(H))
        else:
            ex = 0.0
            ey = 0.0
        msg = Quaternion()
        msg.x = float(ex)
        msg.y = float(ey)
        msg.z = float(lost)
        msg.w = self.camera_type
        msg = self.target_error_frame_locker.apply(
            msg,
            route=self.camera_type,
            tracking_enabled=self.enabled,
        )
        self.pub_error.publish(msg)

    def _publish_result_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        box: Optional[Tuple[float, float, float, float]],
        state: TrackerState,
        match_idx: int,
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(("tracking", bgr, detections, box, state, match_idx))

    def _publish_detection_overlay_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(("detections", bgr, detections))

    def _publish_passthrough_image(self, bgr: np.ndarray) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(("passthrough", bgr))

    def _has_result_ros_subscribers(self) -> bool:
        return self.pub_result is not None and self.pub_result.get_num_connections() > 0

    def _has_result_output(self) -> bool:
        if self._has_result_ros_subscribers():
            return True
        return self.result_streamer is not None and self.result_streamer.wants_frame()

    def _submit_result_task(self, task) -> None:
        if not self._has_result_output():
            return
        if not self.result_image_async:
            self._render_and_publish_result_task(task)
            return
        with self.result_publish_cv:
            self.pending_result_task = task
            self.result_publish_cv.notify()

    def _result_publish_loop(self) -> None:
        while True:
            with self.result_publish_cv:
                self.result_publish_cv.wait_for(
                    lambda: self.pending_result_task is not None
                    or self.stop_result_publish_thread
                )
                if self.stop_result_publish_thread:
                    break
                task = self.pending_result_task
                self.pending_result_task = None
            self._render_and_publish_result_task(task)

    def _resize_result_image_if_needed(self, img: np.ndarray) -> np.ndarray:
        src_h, src_w = img.shape[:2]
        dst_w = self.result_image_width if self.result_image_width > 0 else src_w
        dst_h = self.result_image_height if self.result_image_height > 0 else src_h
        if dst_w == src_w and dst_h == src_h:
            return img
        interpolation = cv2.INTER_AREA if dst_w <= src_w and dst_h <= src_h else cv2.INTER_LINEAR
        return cv2.resize(img, (dst_w, dst_h), interpolation=interpolation)

    def _publish_rendered_result_image(self, img: np.ndarray) -> None:
        output = self._resize_result_image_if_needed(img)
        output_written = False
        if self._has_result_ros_subscribers():
            try:
                out = self.bridge.cv2_to_imgmsg(output, "bgr8")
                self.pub_result.publish(out)
                output_written = True
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "[FusedTwoStage] publish result failed: %s", exc)
        if self.result_streamer is not None:
            output_written = self.result_streamer.write(output) or output_written
        if output_written:
            self._record_result_output_fps()

    def _record_result_output_fps(self) -> None:
        now = time.time()
        if self.result_fps_window_start <= 0.0:
            self.result_fps_window_start = now
            self.result_fps_window_frames = 1
            return
        self.result_fps_window_frames += 1
        elapsed = now - self.result_fps_window_start
        if elapsed < 0.5:
            return
        self.result_fps = self.result_fps_window_frames / max(elapsed, 1e-6)
        self.result_fps_window_start = now
        self.result_fps_window_frames = 0
        if self.pub_result_fps is not None:
            self.pub_result_fps.publish(Float32(data=float(self.result_fps)))

    def _draw_center_crosshair(self, img: np.ndarray) -> None:
        h, w = img.shape[:2]
        cx = w // 2
        cy = h // 2
        arm = 10
        cv2.line(img, (cx - arm, cy), (cx + arm, cy), (0, 0, 255), 2, cv2.LINE_AA)
        cv2.line(img, (cx, cy - arm), (cx, cy + arm), (0, 0, 255), 2, cv2.LINE_AA)

    def _render_and_publish_result_task(self, task) -> None:
        if task is None or not self._has_result_output():
            return
        mode = task[0]
        if mode == "tracking":
            _, bgr, detections, box, state, match_idx = task
            img = bgr.copy()
            for i, det in enumerate(detections):
                color = (255, 255, 255)
                thick = 2
                if i == match_idx and state == TrackerState.TRACKING:
                    color = (0, 200, 255)
                cv2.rectangle(
                    img,
                    (int(det.xmin), int(det.ymin)),
                    (int(det.xmax), int(det.ymax)),
                    color,
                    thick,
                )
            if box is not None:
                x, y, w, h = box
                color = STATE_COLORS.get(state, (255, 255, 255))
                cv2.rectangle(img, (int(x), int(y)), (int(x + w), int(y + h)), color, 2)
                cv2.putText(
                    img,
                    state.name,
                    (int(x), max(0, int(y) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    color,
                    1,
                    cv2.LINE_AA,
                )
            self._draw_center_crosshair(img)
            self._publish_rendered_result_image(img)
            return

        if mode == "detections":
            _, bgr, detections = task
            img = bgr.copy()
            for det in detections:
                cv2.rectangle(
                    img,
                    (int(det.xmin), int(det.ymin)),
                    (int(det.xmax), int(det.ymax)),
                    (255, 0, 0),
                    2,
                )
            self._draw_center_crosshair(img)
            self._publish_rendered_result_image(img)
            return

        if mode == "passthrough":
            _, bgr = task
            img = bgr.copy()
            self._draw_center_crosshair(img)
            self._publish_rendered_result_image(img)
            return

        rospy.logwarn_throttle(5.0, "[FusedTwoStage] unknown result task: %s", mode)

    def _publish_state(self) -> None:
        if self.pub_state is not None:
            self.pub_state.publish(Bool(data=self.enabled))

    def _publish_video_recording_state(self) -> None:
        self.pub_video_recording_state.publish(Bool(data=self.video_writer is not None))

    def _cb_record_enable(self, msg: Bool) -> None:
        turn_on = bool(msg.data)
        if turn_on and self.video_writer is None:
            if AsyncVideoWriter is None:
                rospy.logerr("[FusedTwoStage] AsyncVideoWriter not available.")
                self._publish_video_recording_state()
                return
            self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)
        elif not turn_on and self.video_writer is not None:
            writer = self.video_writer
            self.video_writer = None
            writer.release()
        self._publish_video_recording_state()

    def _on_shutdown(self) -> None:
        if self.result_publish_thread is not None:
            with self.result_publish_cv:
                self.stop_result_publish_thread = True
                self.result_publish_cv.notify_all()
            self.result_publish_thread.join(timeout=1.0)
        writer = self.video_writer
        self.video_writer = None
        if writer is not None:
            writer.release()
        if self.result_streamer is not None:
            self.result_streamer.close()
        self._publish_video_recording_state()


def main() -> None:
    rospy.init_node("fused_two_stage_tracker", anonymous=False)
    FusedTwoStageTrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
