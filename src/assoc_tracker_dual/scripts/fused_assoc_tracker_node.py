#!/usr/bin/env python3
"""Single-stage fused YOLO inference and association tracking for one route.

This node replaces the detector -> BoundingBoxes topic -> assoc_tracker_node
pipeline for one camera route:

    image -> embedded YOLO inference -> AssocTracker.step()
          -> tracking_rect + target_error_internal + result_image

It keeps the tracker-facing ROS API used by camera_manager, so the short/long
route manager can keep controlling ``~enable`` and reading ``tracking_rect``.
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
from std_msgs.msg import Bool, Float32, Float32MultiArray

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

_CLASSIFIER_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "classifier",
)
if _CLASSIFIER_DIR not in sys.path:
    sys.path.insert(0, _CLASSIFIER_DIR)

try:
    from predict import DroneClassifier
except ImportError:
    rospy.logwarn("[FusedAssocTracker] classifier predict.py not found. Classifier disabled.")
    DroneClassifier = None

try:
    from tools import AsyncVideoWriter
except ImportError:
    rospy.logwarn("[FusedAssocTracker] tools.py not found. Video utilities disabled.")
    AsyncVideoWriter = None

from assoc_topics import DEFAULT_TOPICS
from assoc_tracker_core import (
    AssocParams,
    AssocTracker,
    Detection,
    TrackerState,
    tracking_measurement_is_valid,
)
from integrated_two_stage_detector_node import EmbeddedYolo, _load_yolov5_modules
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
        self.last_status_log_time = 0.0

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
                "[FusedAssocTracker] H264 RTP write failed for %s: %s",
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
                "[FusedAssocTracker] H264 RTP %s failed to open pipeline with %s",
                self.name,
                encoder,
            )

        rospy.logerr_throttle(
            5.0,
            "[FusedAssocTracker] H264 RTP %s has no usable encoder pipeline",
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


class FusedAssocTrackerNode:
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
            self.camera_type = 1.0 if (
                "camera1" in topic_for_infer
                or "tele" in topic_for_infer
                or "long" in topic_for_infer
            ) else 0.0
        self.cam_tag = "long" if self.camera_type == 1.0 else "short"

        self.global_enable_topic = rospy.get_param(
            "~detection_enable_topic", topics.control.detection_enable
        )
        self.detection_state_topic = rospy.get_param(
            "~detection_state_topic", topics.control.detection_state
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.detection_enabled = self._as_bool(
            rospy.get_param("~initial_detection_enable", True)
        )
        self.route_enabled = self._as_bool(rospy.get_param("~initial_route_enable", True))
        self.enabled = bool(self.initial_enable)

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
                "[FusedAssocTracker] H264 RTP streaming requires async result output; forcing result_image_async=true"
            )
            self.result_image_async = True
        self.target_error_w = float(rospy.get_param("~target_error_width", 1920.0))
        self.target_error_h = float(rospy.get_param("~target_error_height", 1080.0))
        self.target_error_miss_stop_frames = max(
            1,
            int(rospy.get_param("~target_error_miss_stop_frames", 5)),
        )
        self.target_error_frame_locker = TargetErrorFrameLocker.from_ros_params(
            rospy,
            log_func=lambda *args, **kwargs: None,
            log_label="[FusedAssocTracker] Target error",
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
        self.device_name = str(rospy.get_param("~device", ""))
        cudnn.benchmark = True
        self.model = None
        self.model_lock = threading.Lock()
        self.model_config_logged = False
        self.weights = rospy.get_param("~weights")
        self.data = rospy.get_param("~data", None)
        self.ultralytics_root = rospy.get_param("~ultralytics_root", "")
        self.dnn = self._as_bool(rospy.get_param("~dnn", False))
        self.half = self._as_bool(rospy.get_param("~half", False))
        self.inference_size_h = int(rospy.get_param("~inference_size_h", 640))
        self.inference_size_w = int(rospy.get_param("~inference_size_w", 640))
        self.conf_thres = float(rospy.get_param("~confidence_threshold", 0.5))
        self.iou_thres = float(rospy.get_param("~iou_threshold", 0.45))
        self.agnostic_nms = self._as_bool(rospy.get_param("~agnostic_nms", False))
        self.max_det = int(rospy.get_param("~maximum_detections", 1000))
        self.classes = rospy.get_param("~classes", None)
        self.letterbox_auto = self._as_bool(rospy.get_param("~letterbox_auto", False))
        if self._effective_detection_enabled():
            self._ensure_model_loaded()

        self.params = self._load_tracker_params()
        self.tracker = AssocTracker(self.params)
        self.tracker_lock = threading.Lock()

        self.bridge = CvBridge()
        self.pub_box = rospy.Publisher("tracking_rect", Float32MultiArray, queue_size=10)
        self.pub_error = rospy.Publisher(self.error_topic, Quaternion, queue_size=10)
        self.pub_state = None
        if self.state_topic:
            self.pub_state = rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
        self.pub_detection_state = self._make_bool_pub(self.detection_state_topic)
        self.pub_route_state = self._make_bool_pub(self.route_state_topic)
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
        if (self.pub_result is not None or self.result_streamer is not None) and self.result_image_async:
            self.result_publish_thread = threading.Thread(
                target=self._result_publish_loop,
                name="fused_assoc_result_pub_%s" % self.cam_tag,
                daemon=True,
            )
            self.result_publish_thread.start()

        self.video_writer = None
        self.video_path_prefix = "/home/ubuntu/catkin_ws/tmp/video_%s" % self.cam_tag
        if self._as_bool(rospy.get_param("~enable_video_recording", False)) and AsyncVideoWriter is not None:
            self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)

        # --- Classifier for friend/foe identification ---
        self.classifier_enable = self._as_bool(rospy.get_param("~classifier_enable", False))
        self.classifier_model_path = rospy.get_param(
            "~classifier_model_path",
            "/home/ubuntu/catkin_ws/src/classifier/models/drone_classifier_tree.pkl",
        )
        self.classifier = None
        if self.classifier_enable and DroneClassifier is not None:
            try:
                self.classifier = DroneClassifier(model_path=self.classifier_model_path)
                rospy.loginfo(
                    "[FusedAssocTracker(%s)] Classifier loaded: %s",
                    self.cam_tag,
                    self.classifier_model_path,
                )
            except Exception as exc:
                rospy.logwarn(
                    "[FusedAssocTracker(%s)] Classifier init failed: %s. Classifier disabled.",
                    self.cam_tag,
                    exc,
                )
                self.classifier = None

        rospy.Subscriber(
            self.input_image_topic,
            Image,
            self._cb_image,
            queue_size=1,
            buff_size=2**24,
        )
        rospy.Subscriber(self.enable_topic, Bool, self._cb_enable, queue_size=1)
        rospy.Subscriber(self.global_enable_topic, Bool, self._cb_global_enable, queue_size=1)
        if self.route_enable_topic:
            rospy.Subscriber(self.route_enable_topic, Bool, self._cb_route_enable, queue_size=1)
        rospy.Subscriber(
            self.video_recording_enable_topic, Bool, self._cb_record_enable, queue_size=1
        )
        rospy.Subscriber("~enable_record", Bool, self._cb_record_enable, queue_size=1)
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
        p.gate_dist_abs_min = float(rospy.get_param("~gate_dist_abs_min", p.gate_dist_abs_min))
        p.gate_area_ratio_min = float(rospy.get_param("~gate_area_ratio_min", p.gate_area_ratio_min))
        p.gate_area_ratio_max = float(rospy.get_param("~gate_area_ratio_max", p.gate_area_ratio_max))
        p.gate_iou_min = float(rospy.get_param("~gate_iou_min", p.gate_iou_min))
        p.gate_hist_dist = float(rospy.get_param("~gate_hist_dist", p.gate_hist_dist))
        p.w_dist = float(rospy.get_param("~w_dist", p.w_dist))
        p.w_area = float(rospy.get_param("~w_area", p.w_area))
        p.w_hist = float(rospy.get_param("~w_hist", p.w_hist))
        p.w_iou = float(rospy.get_param("~w_iou", p.w_iou))
        p.box_blend_alpha = float(rospy.get_param("~box_blend_alpha", p.box_blend_alpha))
        p.hist_blend_beta = float(rospy.get_param("~hist_blend_beta", p.hist_blend_beta))
        p.hist_update_cost_th = float(rospy.get_param("~hist_update_cost_th", p.hist_update_cost_th))
        p.init_confirm_frames = int(rospy.get_param("~init_confirm_frames", p.init_confirm_frames))
        p.init_window_size = int(rospy.get_param("~init_window_size", p.init_window_size))
        p.init_required_hits = int(rospy.get_param("~init_required_hits", p.init_required_hits))
        p.max_missed_tracking = int(rospy.get_param("~max_missed_tracking", p.max_missed_tracking))
        p.max_lost_frames = int(rospy.get_param("~max_lost_frames", p.max_lost_frames))
        p.lost_gate_inflate = float(rospy.get_param("~lost_gate_inflate", p.lost_gate_inflate))
        p.lost_gate_iou_min = float(rospy.get_param("~lost_gate_iou_min", p.lost_gate_iou_min))
        p.lost_reacquire_confirm_frames = int(
            rospy.get_param("~lost_reacquire_confirm_frames", p.lost_reacquire_confirm_frames)
        )
        p.lost_reacquire_iou_min = float(
            rospy.get_param("~lost_reacquire_iou_min", p.lost_reacquire_iou_min)
        )
        p.miss_retry_inflate = float(rospy.get_param("~miss_retry_inflate", p.miss_retry_inflate))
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
        p.tracking_switch_candidate_dist_ratio = float(
            rospy.get_param(
                "~tracking_switch_candidate_dist_ratio",
                p.tracking_switch_candidate_dist_ratio,
            )
        )
        p.tracking_switch_candidate_dist_abs_min = float(
            rospy.get_param(
                "~tracking_switch_candidate_dist_abs_min",
                p.tracking_switch_candidate_dist_abs_min,
            )
        )
        p.tracking_far_candidate_enable = self._as_bool(
            rospy.get_param(
                "~tracking_far_candidate_enable",
                p.tracking_far_candidate_enable,
            )
        )
        p.tracking_far_candidate_conf_min = float(
            rospy.get_param(
                "~tracking_far_candidate_conf_min",
                p.tracking_far_candidate_conf_min,
            )
        )
        p.tracking_far_candidate_hist_dist = float(
            rospy.get_param(
                "~tracking_far_candidate_hist_dist",
                p.tracking_far_candidate_hist_dist,
            )
        )
        p.init_strategy = str(rospy.get_param("~init_strategy", p.init_strategy))
        p.init_conf_threshold = float(rospy.get_param("~init_conf_threshold", p.init_conf_threshold))
        p.init_candidate_max_missed = int(
            rospy.get_param("~init_candidate_max_missed", p.init_candidate_max_missed)
        )
        p.use_velocity = self._as_bool(rospy.get_param("~use_velocity", p.use_velocity))
        p.velocity_lr = float(rospy.get_param("~velocity_lr", p.velocity_lr))
        return p

    def _effective_detection_enabled(self) -> bool:
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def _ensure_model_loaded(self) -> bool:
        if self.model is not None:
            return True
        with self.model_lock:
            if self.model is not None:
                return True
            try:
                device = self.modules["select_device"](self.device_name)
                self.model = EmbeddedYolo(
                    name="single",
                    modules=self.modules,
                    weights=self.weights,
                    data=self.data,
                    device=device,
                    dnn=self.dnn,
                    half=self.half,
                    inference_size_h=self.inference_size_h,
                    inference_size_w=self.inference_size_w,
                    conf_thres=self.conf_thres,
                    iou_thres=self.iou_thres,
                    agnostic_nms=self.agnostic_nms,
                    max_det=self.max_det,
                    classes=self.classes,
                    letterbox_auto=self.letterbox_auto,
                    profile_infer=False,
                    profile_sync_cuda=True,
                    ultralytics_root=self.ultralytics_root,
                )
                return True
            except Exception as exc:
                rospy.logerr_throttle(2.0, "[FusedAssocTracker] model load failed: %s", exc)
                return False

    def _publish_controls(self) -> None:
        effective = self._effective_detection_enabled()
        if self.pub_detection_state is not None:
            self.pub_detection_state.publish(Bool(data=bool(self.detection_enabled)))
        if self.pub_route_state is not None:
            self.pub_route_state.publish(Bool(data=effective))

    def _cb_enable(self, msg: Bool) -> None:
        was_enabled = self.enabled
        self.enabled = bool(msg.data)
        if self.enabled != was_enabled:
            self._publish_state()
        if not self.enabled:
            self.target_error_frame_locker.reset()
            with self.tracker_lock:
                self.tracker.reset()
            self._publish_tracking_rect(None, 0.0, TrackerState.INITIALIZING)

    def _cb_global_enable(self, msg: Bool) -> None:
        self.detection_enabled = bool(msg.data)
        self._publish_controls()
        if self._effective_detection_enabled():
            self._ensure_model_loaded()

    def _cb_route_enable(self, msg: Bool) -> None:
        self.route_enabled = bool(msg.data)
        self._publish_controls()
        if self._effective_detection_enabled():
            self._ensure_model_loaded()

    def _cb_image(self, msg: Image) -> None:
        effective_detection = self._effective_detection_enabled()
        tracker_enabled = self.enabled
        need_visual = self._has_result_output()
        if not tracker_enabled and not effective_detection and not need_visual:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[FusedAssocTracker] image decode failed: %s", exc)
            return

        writer = self.video_writer
        if writer is not None:
            writer.push(bgr.copy())

        detections: List[Detection] = []
        classifier_dropped: List[Detection] = []

        if effective_detection:
            if not self._ensure_model_loaded():
                self._publish_passthrough_image(bgr)
                return
            try:
                det = self.model.infer(bgr)
            except Exception as exc:
                rospy.logerr_throttle(2.0, "[FusedAssocTracker] inference failed: %s", exc)
                return
            detections = self._detections_to_assoc(det, bgr.shape[:2])

            # --- Classifier filter: keep only enemy (baji), filter out friendly (ours) ---
            if self.classifier is not None and detections:
                t_cls = time.time()
                filtered: List[Detection] = []
                for d in detections:
                    try:
                        x1 = int(max(0, d.xmin))
                        y1 = int(max(0, d.ymin))
                        x2 = int(min(bgr.shape[1], d.xmax))
                        y2 = int(min(bgr.shape[0], d.ymax))
                        if x2 <= x1 or y2 <= y1:
                            filtered.append(d)  # invalid crop, keep
                            continue
                        crop = bgr[y1:y2, x1:x2]
                        label, _conf = self.classifier.predict(crop)
                        if label == "baji":
                            filtered.append(d)  # enemy, keep for tracking
                        else:
                            classifier_dropped.append(d)  # friendly/ours, draw red only
                    except Exception:
                        filtered.append(d)  # classification error, keep
                elapsed_ms = (time.time() - t_cls) * 1000
                n_total = len(detections)
                n_kept = len(filtered)
                n_dropped = n_total - n_kept
                if n_dropped > 0:
                    rospy.loginfo_throttle(
                        1.0,
                        "[Classifier(%s)] dropped %d ours, kept %d baji of %d dets (%.1f ms)",
                        self.cam_tag,
                        n_dropped,
                        n_kept,
                        n_total,
                        elapsed_ms,
                    )
                detections = filtered

        if tracker_enabled and effective_detection:
            (
                state,
                box,
                conf,
                match_idx,
                lost_frames,
                last_step_hit,
                missed_streak,
                switch_pending,
            ) = self._step_tracker(
                bgr,
                detections,
            )

            output_box = self._box_for_output(box, state, lost_frames)
            measurement_valid = False
            if state == TrackerState.TRACKING and box is not None:
                measurement_valid = tracking_measurement_is_valid(
                    state,
                    last_step_hit,
                    missed_streak,
                    self.target_error_miss_stop_frames,
                    switch_pending,
                )
                self._publish_target_error(
                    box,
                    (bgr.shape[1], bgr.shape[0]),
                    0 if measurement_valid else 1,
                )
            elif state == TrackerState.INITIALIZING and box is not None:
                self._publish_target_error(box, (bgr.shape[1], bgr.shape[0]), 2)
            else:
                self._publish_target_error(box, (bgr.shape[1], bgr.shape[0]), 1)
            self._publish_tracking_rect(
                output_box,
                conf,
                state,
                (bgr.shape[1], bgr.shape[0]),
                measurement_valid,
            )
            self._publish_result_image(
                bgr,
                detections,
                classifier_dropped,
                output_box,
                state,
                match_idx,
                measurement_valid,
            )
        elif effective_detection:
            self._publish_detection_overlay_image(bgr, detections, classifier_dropped)
        else:
            self._publish_passthrough_image(bgr)

    def _step_tracker(self, bgr: np.ndarray, detections: List[Detection]):
        H, W = bgr.shape[:2]
        image_center = (W * 0.5, H * 0.5)
        with self.tracker_lock:
            state, box, conf = self.tracker.step(bgr, detections, image_center)
            match_idx = self.tracker.last_match_idx
            lost_frames = self.tracker.lost_frames
            last_step_hit = self.tracker.last_step_hit
            missed_streak = self.tracker.missed_streak
            switch_pending = self.tracker.tracking_candidate_pending
        return (
            state,
            box,
            conf,
            match_idx,
            lost_frames,
            last_step_hit,
            missed_streak,
            switch_pending,
        )

    def _detections_to_assoc(self, det, img_hw: Tuple[int, int]) -> List[Detection]:
        H, W = img_hw
        out: List[Detection] = []
        for *xyxy, conf, cls in reversed(det):
            xmin = max(0.0, min(float(W), float(xyxy[0])))
            ymin = max(0.0, min(float(H), float(xyxy[1])))
            xmax = max(0.0, min(float(W), float(xyxy[2])))
            ymax = max(0.0, min(float(H), float(xyxy[3])))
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
        measurement_valid: Optional[bool] = None,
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
            msg.data.append(1.0 if measurement_valid else 0.0)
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
        out = Quaternion()
        out.x = float(ex)
        out.y = float(ey)
        out.z = float(lost)
        out.w = self.camera_type
        out = self.target_error_frame_locker.apply(
            out,
            route=self.camera_type,
            tracking_enabled=self.enabled,
        )
        self.pub_error.publish(out)

    def _publish_result_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        classifier_dropped: List[Detection],
        box: Optional[Tuple[float, float, float, float]],
        state: TrackerState,
        match_idx: int,
        measurement_valid: Optional[bool] = None,
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(
            (
                "tracking",
                bgr,
                detections,
                classifier_dropped,
                box,
                state,
                match_idx,
                measurement_valid,
            )
        )

    def _publish_detection_overlay_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        classifier_dropped: List[Detection],
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(("detections", bgr, detections, classifier_dropped))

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

    def _make_result_canvas(self, bgr: np.ndarray) -> Tuple[np.ndarray, float, float]:
        src_h, src_w = bgr.shape[:2]
        dst_w = self.result_image_width if self.result_image_width > 0 else src_w
        dst_h = self.result_image_height if self.result_image_height > 0 else src_h
        if dst_w == src_w and dst_h == src_h:
            img = bgr.copy()
        else:
            interpolation = cv2.INTER_AREA if dst_w <= src_w and dst_h <= src_h else cv2.INTER_LINEAR
            img = cv2.resize(bgr, (dst_w, dst_h), interpolation=interpolation)
        dst_h, dst_w = img.shape[:2]
        scale_x = float(dst_w) / float(src_w) if src_w > 0 else 1.0
        scale_y = float(dst_h) / float(src_h) if src_h > 0 else 1.0
        return img, scale_x, scale_y

    @staticmethod
    def _scaled_rect(
        xmin: float,
        ymin: float,
        xmax: float,
        ymax: float,
        scale_x: float,
        scale_y: float,
    ) -> Tuple[Tuple[int, int], Tuple[int, int]]:
        return (
            (int(round(xmin * scale_x)), int(round(ymin * scale_y))),
            (int(round(xmax * scale_x)), int(round(ymax * scale_y))),
        )

    def _publish_rendered_result_image(self, img: np.ndarray) -> None:
        output_written = False
        if self._has_result_ros_subscribers():
            try:
                out = self.bridge.cv2_to_imgmsg(img, "bgr8")
                self.pub_result.publish(out)
                output_written = True
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "[FusedAssocTracker] publish result failed: %s", exc)
        if self.result_streamer is not None:
            output_written = self.result_streamer.write(img) or output_written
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
            _, bgr, detections, classifier_dropped, box, state, match_idx, measurement_valid = task
            img, scale_x, scale_y = self._make_result_canvas(bgr)
            for det in classifier_dropped:
                pt1, pt2 = self._scaled_rect(
                    det.xmin, det.ymin, det.xmax, det.ymax, scale_x, scale_y
                )
                cv2.rectangle(img, pt1, pt2, (0, 0, 255), 2)
            for i, det in enumerate(detections):
                color = (255, 255, 255)
                if i == match_idx and state == TrackerState.TRACKING:
                    color = (0, 200, 255)
                pt1, pt2 = self._scaled_rect(
                    det.xmin, det.ymin, det.xmax, det.ymax, scale_x, scale_y
                )
                cv2.rectangle(
                    img,
                    pt1,
                    pt2,
                    color,
                    2,
                )
            if box is not None:
                x, y, w, h = box
                color = STATE_COLORS.get(state, (255, 255, 255))
                label = state.name
                if state == TrackerState.TRACKING and measurement_valid is False:
                    color = (160, 160, 160)
                    label = "COASTING"
                pt1, pt2 = self._scaled_rect(x, y, x + w, y + h, scale_x, scale_y)
                cv2.rectangle(img, pt1, pt2, color, 2)
                cv2.putText(
                    img,
                    label,
                    (pt1[0], max(0, pt1[1] - 6)),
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
            _, bgr, detections, classifier_dropped = task
            img, scale_x, scale_y = self._make_result_canvas(bgr)
            for det in classifier_dropped:
                pt1, pt2 = self._scaled_rect(
                    det.xmin, det.ymin, det.xmax, det.ymax, scale_x, scale_y
                )
                cv2.rectangle(img, pt1, pt2, (0, 0, 255), 2)
            for det in detections:
                pt1, pt2 = self._scaled_rect(
                    det.xmin, det.ymin, det.xmax, det.ymax, scale_x, scale_y
                )
                cv2.rectangle(
                    img,
                    pt1,
                    pt2,
                    (255, 0, 0),
                    2,
                )
            self._draw_center_crosshair(img)
            self._publish_rendered_result_image(img)
            return
        if mode == "passthrough":
            _, bgr = task
            img, _, _ = self._make_result_canvas(bgr)
            self._draw_center_crosshair(img)
            self._publish_rendered_result_image(img)
            return
        rospy.logwarn_throttle(5.0, "[FusedAssocTracker] unknown result task: %s", mode)

    def _publish_state(self) -> None:
        if self.pub_state is not None:
            self.pub_state.publish(Bool(data=self.enabled))

    def _publish_video_recording_state(self) -> None:
        self.pub_video_recording_state.publish(Bool(data=self.video_writer is not None))

    def _cb_record_enable(self, msg: Bool) -> None:
        turn_on = bool(msg.data)
        if turn_on and self.video_writer is None:
            if AsyncVideoWriter is None:
                rospy.logerr("[FusedAssocTracker] AsyncVideoWriter not available.")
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
    rospy.init_node("fused_assoc_tracker", anonymous=False)
    FusedAssocTrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
