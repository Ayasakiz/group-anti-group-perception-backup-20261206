#!/usr/bin/env python3
"""ROS wrapper for the multi-target association tracker."""

from __future__ import annotations

import os
import sys
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional, Set, Tuple

import cv2
import numpy as np

import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import Image
from std_msgs.msg import (
    Bool,
    Float32,
    Float32MultiArray,
    Int32,
    MultiArrayDimension,
    String,
)

try:
    from detection_msgs.msg import BoundingBoxes
except ImportError as exc:  # pragma: no cover
    rospy.logerr("Failed to import detection_msgs: %s", exc)
    raise

_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG_DIR = os.path.dirname(_HERE)
_SRC_DIR = os.path.dirname(_PKG_DIR)
_ASSOC_TRACKER_SCRIPTS_DIR = os.path.join(_SRC_DIR, "assoc_tracker_dual", "scripts")
for _path in (_HERE, _ASSOC_TRACKER_SCRIPTS_DIR):
    if _path not in sys.path:
        sys.path.insert(0, _path)

try:
    from assoc_topics import DEFAULT_TOPICS  # noqa: E402
except Exception:  # pragma: no cover
    DEFAULT_TOPICS = None

from assoc_tracker_core import AssocTracker, Detection, TrackerState  # noqa: E402
from classifier_filter import ClassifierFilter  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402

try:
    from target_error_frame_lock import TargetErrorFrameLocker  # noqa: E402
except Exception:  # pragma: no cover
    TargetErrorFrameLocker = None

try:
    from tools import AsyncVideoWriter  # noqa: E402
except Exception:  # pragma: no cover
    rospy.logwarn("[MultiAssocTracker] tools.py not found. Video utilities disabled.")
    AsyncVideoWriter = None


STATE_COLORS = {
    TrackerState.INITIALIZING: (0, 255, 255),
    TrackerState.TRACKING: (0, 255, 0),
    TrackerState.LOST: (0, 0, 255),
}

TRACK_ID_COLORS: List[Tuple[int, int, int]] = [
    (0, 200, 255),
    (255, 128, 0),
    (0, 210, 0),
    (255, 0, 200),
    (255, 255, 0),
    (0, 255, 255),
    (200, 100, 255),
    (80, 180, 255),
    (255, 200, 100),
    (180, 255, 100),
]

TRACK_FIELDS = [
    "id",
    "x",
    "y",
    "w",
    "h",
    "confidence",
    "state",
    "age",
    "hits",
    "missed",
    "selected",
    "error_x",
    "error_y",
]

TARGET_FIELDS = [
    "id",
    "x",
    "y",
    "w",
    "h",
    "confidence",
    "state",
    "error_x",
    "error_y",
]


def _color_for_id(track_id: int) -> Tuple[int, int, int]:
    if track_id <= 0:
        return (200, 200, 200)
    return TRACK_ID_COLORS[(track_id - 1) % len(TRACK_ID_COLORS)]


class _NoopTargetErrorFrameLocker:
    def reset(self) -> None:
        pass

    def apply(self, msg: Quaternion, route: float, tracking_enabled: bool) -> Quaternion:
        del route, tracking_enabled
        return msg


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
                "[MultiAssocTracker] H264 RTP write failed for %s: %s",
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
                rospy.loginfo(
                    "[MultiAssocTracker] H264 RTP %s opened with %s -> udp://%s:%d",
                    self.name,
                    encoder,
                    self.target_host,
                    self.target_port,
                )
                return True
            writer.release()
            rospy.logwarn(
                "[MultiAssocTracker] H264 RTP %s failed to open pipeline with %s",
                self.name,
                encoder,
            )

        rospy.logerr_throttle(
            5.0,
            "[MultiAssocTracker] H264 RTP %s has no usable encoder pipeline",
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


class MultiAssocTrackerNode:
    def __init__(self) -> None:
        topics = DEFAULT_TOPICS

        short_image = (
            topics.short.image_raw if topics is not None else "/camera0/camera_node/image_raw"
        )
        short_detections = (
            topics.short.detections if topics is not None else "/yolov5/detections0"
        )
        short_error = (
            topics.short.local_target_error_internal
            if topics is not None
            else "target_error_internal"
        )

        self.input_image_topic = rospy.get_param("~input_image_topic", short_image)
        self.detections_topic = rospy.get_param("~detections_topic", short_detections)
        self.error_topic = rospy.get_param("~error_topic", short_error)
        self.enable_topic = rospy.get_param("~enable_topic", "enable")
        self.initial_enable = self._as_bool(rospy.get_param("~initial_enable", True))
        self.state_topic = str(rospy.get_param("~state_topic", ""))
        self.detection_state_topic = rospy.get_param(
            "~detection_state_topic",
            "/control/detection_enabled_state",
        )
        self.initial_detection_enable = self._as_bool(
            rospy.get_param("~initial_detection_enable", True)
        )
        self.video_recording_enable_topic = rospy.get_param(
            "~video_recording_enable_topic",
            topics.control.video_recording_enable if topics is not None else "/control/video_recording_enable",
        )
        self.video_recording_state_topic = rospy.get_param(
            "~video_recording_state_topic",
            topics.control.video_recording_state if topics is not None else "/control/video_recording_enabled_state",
        )
        self.video_fps = float(rospy.get_param("~video_fps", 60.0))

        camera_type_param = int(rospy.get_param("~camera_type", -1))
        if camera_type_param in (0, 1):
            self.camera_type = float(camera_type_param)
        else:
            topic_lower = str(self.input_image_topic).lower()
            self.camera_type = 1.0 if (
                "camera1" in topic_lower or "tele" in topic_lower or "long" in topic_lower
            ) else 0.0
        self.cam_tag = "long" if self.camera_type == 1.0 else "short"

        self.publish_result_image = self._as_bool(
            rospy.get_param("~publish_result_image", True)
        )
        self.result_image_topic = str(
            rospy.get_param("~result_image_topic", "multi_assoc_tracker/result")
        )
        self.result_image_async = self._as_bool(
            rospy.get_param("~result_image_async", True)
        )
        self.result_image_width = int(rospy.get_param("~result_image_width", 0))
        self.result_image_height = int(rospy.get_param("~result_image_height", 0))
        self.stream_result_h264 = self._as_bool(
            rospy.get_param("~stream_result_h264", False)
        )
        self.result_stream_host = str(
            rospy.get_param("~result_stream_host", "127.0.0.1")
        )
        self.result_stream_port = int(
            rospy.get_param(
                "~result_stream_port",
                5601 if self.cam_tag == "long" else 5600,
            )
        )
        self.result_stream_fps = float(rospy.get_param("~result_stream_fps", 15.0))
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
                "[MultiAssocTracker] H264 RTP streaming requires async result output; forcing result_image_async=true"
            )
            self.result_image_async = True
        self.result_label_mode = str(
            rospy.get_param("~result_label_mode", "compact")
        ).strip().lower()
        if self.result_label_mode not in ("compact", "full", "none"):
            rospy.logwarn(
                "[MultiAssocTracker] unknown result_label_mode=%s, using compact",
                self.result_label_mode,
            )
            self.result_label_mode = "compact"
        self.result_label_scale = max(
            0.2,
            float(rospy.get_param("~result_label_scale", 0.75)),
        )
        self.result_label_thickness = max(
            1,
            int(rospy.get_param("~result_label_thickness", 2)),
        )

        self.target_error_w = float(rospy.get_param("~target_error_width", 1920.0))
        self.target_error_h = float(rospy.get_param("~target_error_height", 1080.0))
        if TargetErrorFrameLocker is not None:
            self.target_error_frame_locker = TargetErrorFrameLocker.from_ros_params(
                rospy,
                log_func=rospy.loginfo,
                log_label="[MultiAssocTracker] Target error",
            )
        else:
            self.target_error_frame_locker = _NoopTargetErrorFrameLocker()

        self.publish_lost_box = self._as_bool(rospy.get_param("~publish_lost_box", True))
        self.lost_box_keep_frames = int(rospy.get_param("~lost_box_keep_frames", 6))
        self.max_image_buffer = int(rospy.get_param("~image_buffer_frames", 10))
        self.match_stamp_tol_sec = float(rospy.get_param("~match_stamp_tol_sec", 0.2))
        self.no_detection_step_timeout_sec = float(
            rospy.get_param("~no_detection_step_timeout_sec", 0.0)
        )
        self.allowed_detection_classes = self._parse_string_set(
            rospy.get_param("~allowed_detection_classes", "uav,drone")
        )
        self.allowed_detection_class_ids = self._parse_int_set(
            rospy.get_param("~allowed_detection_class_ids", "0")
        )
        self.min_detection_confidence = float(
            rospy.get_param("~min_detection_confidence", 0.0)
        )
        self.min_detection_box_area = float(
            rospy.get_param("~min_detection_box_area", 4.0)
        )
        self.max_detection_box_area = float(
            rospy.get_param("~max_detection_box_area", 0.0)
        )
        self.max_detection_box_area_ratio = float(
            rospy.get_param("~max_detection_box_area_ratio", 0.0)
        )
        self.min_detection_aspect_ratio = float(
            rospy.get_param("~min_detection_aspect_ratio", 0.2)
        )
        self.max_detection_aspect_ratio = float(
            rospy.get_param("~max_detection_aspect_ratio", 5.0)
        )

        # ── 敌我分类过滤 ──
        self.classifier_enabled = self._as_bool(
            rospy.get_param("~classifier_enable", False)
        )
        self.classifier_model_path = str(
            rospy.get_param(
                "~classifier_model_path",
                "/home/ubuntu/catkin_ws/src/classifier/models/drone_classifier_tree.pkl",
            )
        )
        self.classifier_conf_threshold = float(
            rospy.get_param("~classifier_conf_threshold", 0.0)
        )
        self.classifier_filter: Optional[ClassifierFilter] = None
        if self.classifier_enabled:
            self.classifier_filter = ClassifierFilter(
                model_path=self.classifier_model_path,
                conf_threshold=self.classifier_conf_threshold,
            )
            if not self.classifier_filter.load():
                detail = getattr(self.classifier_filter, "_load_error", "unknown")
                rospy.logerr(
                    "[MultiAssocTracker] classifier model failed to load from %s: %s "
                    "- disabling classifier filter",
                    self.classifier_model_path,
                    detail,
                )
                self.classifier_filter = None
                self.classifier_enabled = False

        self.selected_target_id_topic = str(
            rospy.get_param("~selected_target_id_topic", "selected_target_id")
        )
        self.selected_target_id_state_topic = str(
            rospy.get_param("~selected_target_id_state_topic", "selected_target_id_state")
        )
        self.enable_selected_target_topic = self._as_bool(
            rospy.get_param("~enable_selected_target_topic", True)
        )
        default_gimbal_control_mode_topic = (
            topics.control.gimbal_control_mode
            if topics is not None
            else "/control/gimbal_control_mode"
        )
        self.gimbal_control_mode_topic = str(
            rospy.get_param(
                "~gimbal_control_mode_topic",
                default_gimbal_control_mode_topic,
            )
        )
        self.switch_gimbal_to_target_on_external_selection = self._as_bool(
            rospy.get_param(
                "~switch_gimbal_to_target_on_external_selection",
                True,
            )
        )
        self.auto_select_target_topic = str(
            rospy.get_param("~auto_select_target_topic", "auto_select_target")
        )
        self.auto_select_target_state_topic = str(
            rospy.get_param("~auto_select_target_state_topic", "auto_select_target_state")
        )
        self.enable_auto_select_target_topic = self._as_bool(
            rospy.get_param("~enable_auto_select_target_topic", True)
        )
        self.reset_multi_select_topic = str(
            rospy.get_param("~reset_multi_select_topic", "reset_multi_select")
        )
        self.enable_reset_multi_select_topic = self._as_bool(
            rospy.get_param("~enable_reset_multi_select_topic", True)
        )
        self.tracks_topic = str(rospy.get_param("~tracks_topic", "tracks"))
        self.track_count_topic = str(rospy.get_param("~track_count_topic", "track_count"))
        self.targets_topic = str(rospy.get_param("~targets_topic", "targets"))
        self.target_count_topic = str(rospy.get_param("~target_count_topic", "target_count"))
        self.multi_target_publish_min_age_frames = max(
            0,
            int(rospy.get_param("~multi_target_publish_min_age_frames", 5)),
        )
        self.publish_targets = self._as_bool(rospy.get_param("~publish_targets", True))
        self.auto_select_target = self._as_bool(
            rospy.get_param("~auto_select_target", True)
        )
        self.auto_select_hold_lost_frames = int(
            rospy.get_param("~auto_select_hold_lost_frames", self.lost_box_keep_frames)
        )
        self.initial_selected_target_id = max(
            0,
            int(rospy.get_param("~initial_selected_target_id", 0)),
        )
        self.selected_target_single_tracker = self._as_bool(
            rospy.get_param("~selected_target_single_tracker", True)
        )
        self.auto_select_single_tracker = self._as_bool(
            rospy.get_param("~auto_select_single_tracker", True)
        )
        self.lock_single_after_selection = self._as_bool(
            rospy.get_param("~lock_single_after_selection", True)
        )
        self.selected_target_single_tracker_detection_mode = str(
            rospy.get_param(
                "~selected_target_single_tracker_detection_mode",
                "all",
            )
        ).strip().lower()
        if self.selected_target_single_tracker_detection_mode not in (
            "selected",
            "all",
            "all_after_lock",
        ):
            rospy.logwarn(
                "[MultiAssocTracker] unknown selected_target_single_tracker_detection_mode=%s, using all",
                self.selected_target_single_tracker_detection_mode,
            )
            self.selected_target_single_tracker_detection_mode = "all"

        self.params = self._load_params()
        self.tracker = MultiAssocTracker(self.params)
        self.single_tracker = AssocTracker(self.params)
        self.single_tracker_target_id = 0
        self.tracker_lock = threading.Lock()

        self.bridge = CvBridge()
        self.enabled = bool(self.initial_enable)
        self.detection_enabled = bool(self.initial_detection_enable)
        self.requested_target_id = int(self.initial_selected_target_id)
        self.active_target_id = int(self.initial_selected_target_id)
        self.single_target_locked = False
        self.single_target_locked_id = 0
        self.single_target_lock_source = ""
        self.single_target_lock_seeded = False

        self.image_buffer: Deque[Tuple[float, np.ndarray]] = deque(
            maxlen=max(1, self.max_image_buffer)
        )
        self.image_lock = threading.Lock()
        self.last_detection_step_wall = 0.0

        self.pub_box = rospy.Publisher("tracking_rect", Float32MultiArray, queue_size=10)
        self.pub_error = rospy.Publisher(self.error_topic, Quaternion, queue_size=10)
        self.pub_tracks = rospy.Publisher(self.tracks_topic, Float32MultiArray, queue_size=10)
        self.pub_track_count = rospy.Publisher(
            self.track_count_topic,
            Float32MultiArray,
            queue_size=1,
        )
        self.pub_targets = (
            rospy.Publisher(self.targets_topic, Float32MultiArray, queue_size=10)
            if self.publish_targets and self.targets_topic
            else None
        )
        self.pub_target_count = (
            rospy.Publisher(self.target_count_topic, Float32MultiArray, queue_size=1)
            if self.publish_targets and self.target_count_topic
            else None
        )
        self.pub_selected_target_id_state = (
            rospy.Publisher(
                self.selected_target_id_state_topic,
                Int32,
                queue_size=1,
                latch=True,
            )
            if self.selected_target_id_state_topic
            else None
        )
        self.pub_gimbal_control_mode = (
            rospy.Publisher(
                self.gimbal_control_mode_topic,
                String,
                queue_size=1,
            )
            if self.switch_gimbal_to_target_on_external_selection
            and self.gimbal_control_mode_topic
            else None
        )
        self.pub_auto_select_target_state = (
            rospy.Publisher(
                self.auto_select_target_state_topic,
                Bool,
                queue_size=1,
                latch=True,
            )
            if self.auto_select_target_state_topic
            else None
        )
        self.pub_state = (
            rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
            if self.state_topic
            else None
        )
        self.pub_video_recording_state = rospy.Publisher(
            self.video_recording_state_topic,
            Bool,
            queue_size=1,
            latch=True,
        )
        self.pub_result = (
            rospy.Publisher(self.result_image_topic, Image, queue_size=2)
            if self.publish_result_image
            else None
        )
        self.pub_result_fps = (
            rospy.Publisher(self.result_fps_topic, Float32, queue_size=1)
            if self.result_fps_topic
            else None
        )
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
            rospy.loginfo(
                "[MultiAssocTracker] H264 RTP %s enabled -> udp://%s:%d fps=%.1f bitrate=%dkbps",
                self.cam_tag,
                self.result_stream_host,
                self.result_stream_port,
                self.result_stream_fps,
                self.result_stream_bitrate_kbps,
            )

        self.result_publish_thread: Optional[threading.Thread] = None
        self.result_publish_cv = threading.Condition()
        self.pending_result_task: Optional[Tuple[Any, ...]] = None
        self.stop_result_publish_thread = False
        if (self.pub_result is not None or self.result_streamer is not None) and self.result_image_async:
            self.result_publish_thread = threading.Thread(
                target=self._result_publish_loop,
                name="multi_assoc_result_pub_%s" % self.cam_tag,
                daemon=True,
            )
            self.result_publish_thread.start()

        self.video_writer = None
        self.video_path_prefix = "/home/ubuntu/catkin_ws/tmp/video_%s" % self.cam_tag
        if self._as_bool(rospy.get_param("~enable_video_recording", False)):
            if AsyncVideoWriter is None:
                rospy.logerr("[MultiAssocTracker] AsyncVideoWriter not available.")
            else:
                self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)
                rospy.loginfo(
                    "[MultiAssocTracker] Video recorder: ENABLED -> %s (%.1f fps)",
                    self.video_writer.get_output_path(),
                    self.video_fps,
                )

        rospy.Subscriber(
            self.input_image_topic,
            Image,
            self._cb_image,
            queue_size=1,
            buff_size=2 ** 24,
        )
        rospy.Subscriber(
            self.detections_topic,
            BoundingBoxes,
            self._cb_detections,
            queue_size=5,
        )
        rospy.Subscriber(self.enable_topic, Bool, self._cb_enable, queue_size=1)
        rospy.Subscriber(
            self.detection_state_topic,
            Bool,
            self._cb_detection_state,
            queue_size=1,
        )
        rospy.Subscriber(
            self.video_recording_enable_topic,
            Bool,
            self._cb_record_enable,
            queue_size=1,
        )
        rospy.Subscriber("~enable_record", Bool, self._cb_record_enable, queue_size=1)
        if self.enable_selected_target_topic and self.selected_target_id_topic:
            rospy.Subscriber(
                self.selected_target_id_topic,
                Int32,
                self._cb_selected_target_id,
                queue_size=1,
            )
        if self.enable_auto_select_target_topic and self.auto_select_target_topic:
            rospy.Subscriber(
                self.auto_select_target_topic,
                Bool,
                self._cb_auto_select_target,
                queue_size=1,
            )
        if self.enable_reset_multi_select_topic and self.reset_multi_select_topic:
            rospy.Subscriber(
                self.reset_multi_select_topic,
                Bool,
                self._cb_reset_multi_select,
                queue_size=1,
            )

        self.frame_count = 0
        self.last_stat_time = time.time()
        rospy.on_shutdown(self._on_shutdown)
        self._publish_state()
        self._publish_video_recording_state()
        self._publish_selected_target_id_state()
        self._publish_auto_select_target_state()
        rospy.loginfo(
            "[MultiAssocTracker] ready. image=%s det=%s tracks=%s err=%s camera_type=%.0f max_tracks=%d primary=%s selected_single=%s auto_single=%s/%s lock_after_select=%s",
            self.input_image_topic,
            self.detections_topic,
            self.tracks_topic,
            self.error_topic,
            self.camera_type,
            int(self.params.max_tracks),
            self.params.primary_strategy,
            bool(self.selected_target_single_tracker),
            bool(self.auto_select_single_tracker),
            self.selected_target_single_tracker_detection_mode,
            bool(self.lock_single_after_selection),
        )
        rospy.loginfo(
            "[MultiAssocTracker] detection filters: classes=%s class_ids=%s min_conf=%.2f area=[%.1f, %.1f] max_area_ratio=%.3f aspect=[%.2f, %.2f]",
            ",".join(sorted(self.allowed_detection_classes)) or "<any>",
            ",".join(str(v) for v in sorted(self.allowed_detection_class_ids)) or "<any>",
            float(self.min_detection_confidence),
            float(self.min_detection_box_area),
            float(self.max_detection_box_area),
            float(self.max_detection_box_area_ratio),
            float(self.min_detection_aspect_ratio),
            float(self.max_detection_aspect_ratio),
        )

    @staticmethod
    def _as_bool(value) -> bool:
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    @staticmethod
    def _parse_string_set(value) -> Set[str]:
        if value is None:
            return set()
        if isinstance(value, str):
            items = value.replace(";", ",").split(",")
        elif isinstance(value, (list, tuple, set)):
            items = value
        else:
            items = [value]
        return {str(item).strip().lower() for item in items if str(item).strip()}

    @staticmethod
    def _parse_int_set(value) -> Set[int]:
        if value is None:
            return set()
        if isinstance(value, str):
            raw_items = value.replace(";", ",").split(",")
        elif isinstance(value, (list, tuple, set)):
            raw_items = value
        else:
            raw_items = [value]

        out: Set[int] = set()
        for item in raw_items:
            text = str(item).strip()
            if not text:
                continue
            try:
                out.add(int(float(text)))
            except Exception:
                rospy.logwarn(
                    "[MultiAssocTracker] ignored invalid allowed_detection_class_ids item: %s",
                    text,
                )
        return out

    @staticmethod
    def _is_numeric_label(value: str) -> bool:
        try:
            int(float(str(value).strip()))
            return True
        except Exception:
            return False

    def _parse_detection_class(self, raw_value) -> Tuple[int, Optional[int], str]:
        if raw_value is None:
            return 0, None, ""
        label = str(raw_value).strip()
        if not label:
            return 0, None, ""
        try:
            cls_id = int(float(label))
            return cls_id, cls_id, label
        except Exception:
            return 0, None, label

    def _detection_passes_filters(
        self,
        *,
        xmin: float,
        ymin: float,
        xmax: float,
        ymax: float,
        confidence: float,
        class_id: Optional[int],
        class_label: str,
        img_hw: Tuple[int, int],
    ) -> bool:
        width = max(0.0, float(xmax) - float(xmin))
        height = max(0.0, float(ymax) - float(ymin))
        if width < 2.0 or height < 2.0:
            return False

        if float(confidence) < float(self.min_detection_confidence):
            return False

        area = width * height
        if self.min_detection_box_area > 0.0 and area < self.min_detection_box_area:
            return False
        if self.max_detection_box_area > 0.0 and area > self.max_detection_box_area:
            return False

        img_h, img_w = img_hw
        img_area = max(1.0, float(img_h) * float(img_w))
        if (
            self.max_detection_box_area_ratio > 0.0
            and area / img_area > self.max_detection_box_area_ratio
        ):
            return False

        aspect = width / max(1.0, height)
        if self.min_detection_aspect_ratio > 0.0 and aspect < self.min_detection_aspect_ratio:
            return False
        if self.max_detection_aspect_ratio > 0.0 and aspect > self.max_detection_aspect_ratio:
            return False

        if self.allowed_detection_classes or self.allowed_detection_class_ids:
            label = str(class_label or "").strip().lower()
            label_ok = bool(label) and label in self.allowed_detection_classes

            # If a detector gives a real class name like "bird", do not let a
            # fallback id=0 accidentally bypass the name whitelist.
            if (
                self.allowed_detection_classes
                and label
                and not self._is_numeric_label(label)
            ):
                return label_ok

            id_ok = (
                class_id is not None
                and int(class_id) in self.allowed_detection_class_ids
            )
            return label_ok or id_ok

        return True

    def _load_params(self) -> MultiAssocParams:
        p = MultiAssocParams()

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
            rospy.get_param(
                "~lost_reacquire_confirm_frames",
                p.lost_reacquire_confirm_frames,
            )
        )
        p.lost_reacquire_iou_min = float(
            rospy.get_param(
                "~lost_reacquire_iou_min",
                p.lost_reacquire_iou_min,
            )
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
            rospy.get_param(
                "~tracking_switch_dist_ratio",
                p.tracking_switch_dist_ratio,
            )
        )
        p.tracking_switch_dist_abs_min = float(
            rospy.get_param(
                "~tracking_switch_dist_abs_min",
                p.tracking_switch_dist_abs_min,
            )
        )
        p.tracking_switch_iou_min = float(
            rospy.get_param(
                "~tracking_switch_iou_min",
                p.tracking_switch_iou_min,
            )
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

        p.max_tracks = int(rospy.get_param("~max_tracks", p.max_tracks))
        p.max_candidates = int(rospy.get_param("~max_candidates", p.max_candidates))
        p.new_track_iou_thresh = float(
            rospy.get_param("~new_track_iou_thresh", p.new_track_iou_thresh)
        )
        p.candidate_max_idle = int(
            rospy.get_param("~candidate_max_idle", p.candidate_max_idle)
        )
        p.candidate_assoc_inflate = float(
            rospy.get_param("~candidate_assoc_inflate", p.candidate_assoc_inflate)
        )
        p.primary_strategy = str(rospy.get_param("~primary_strategy", p.primary_strategy))
        return p

    def _cb_enable(self, msg: Bool) -> None:
        previous = self.enabled
        self.enabled = bool(msg.data)
        if previous != self.enabled:
            rospy.loginfo("[MultiAssocTracker] enable -> %s", self.enabled)
            self._publish_state()
        if not self.enabled:
            with self.tracker_lock:
                self.tracker.reset()
                self._clear_single_target_lock_locked(reset_single=False)
                self._reset_single_tracker_locked()
            self.target_error_frame_locker.reset()
            self._publish_tracking_rect(None, 0.0, TrackerState.INITIALIZING, None)
            self._publish_tracks([])

    def _cb_detection_state(self, msg: Bool) -> None:
        self.detection_enabled = bool(msg.data)

    def _cb_selected_target_id(self, msg: Int32) -> None:
        requested_id = int(msg.data)
        if requested_id <= 0:
            rospy.logwarn(
                "[MultiAssocTracker] ignored non-positive requested target id -> %d; use reset_multi_select to return to multi-target selection",
                requested_id,
            )
            self._publish_selected_target_id_state()
            return

        with self.tracker_lock:
            previous_id = int(self.requested_target_id)
            requested_track = self.tracker.track_by_id(requested_id)
            if not self._track_is_selectable(requested_track):
                rospy.logwarn(
                    "[MultiAssocTracker] ignored invalid requested target id -> %d",
                    requested_id,
                )
                self._publish_selected_target_id_state()
                return
            self.requested_target_id = requested_id
            self.active_target_id = requested_id
            self._lock_single_target_locked(requested_id, "requested")
            if requested_id != previous_id:
                self._reset_single_tracker_locked(requested_id)
        rospy.loginfo("[MultiAssocTracker] requested target id -> %d", requested_id)
        self.target_error_frame_locker.reset()
        self._publish_selected_target_id_state()
        self._request_gimbal_target_mode(requested_id)

    def _cb_auto_select_target(self, msg: Bool) -> None:
        enabled = bool(msg.data)
        if self.auto_select_target == enabled:
            self._publish_auto_select_target_state()
            return

        self.auto_select_target = enabled
        if self.single_target_locked:
            self.active_target_id = int(self.single_target_locked_id)
            self._publish_selected_target_id_state(self.active_target_id)
        elif not enabled and self.requested_target_id <= 0:
            self.active_target_id = 0
            with self.tracker_lock:
                self._reset_single_tracker_locked()
            self.target_error_frame_locker.reset()
            self._publish_selected_target_id_state(0)
        elif enabled and self.requested_target_id <= 0:
            self.active_target_id = 0
            with self.tracker_lock:
                self._reset_single_tracker_locked()

        self._publish_auto_select_target_state()
        rospy.loginfo("[MultiAssocTracker] auto-select target -> %s", enabled)

    def _cb_reset_multi_select(self, msg: Bool) -> None:
        if not bool(msg.data):
            return
        with self.tracker_lock:
            self._reset_to_multi_select_locked()
        self.target_error_frame_locker.reset()
        self._publish_selected_target_id_state(0)
        rospy.loginfo("[MultiAssocTracker] reset to multi-target selection state")

    def _cb_image(self, msg: Image) -> None:
        need_passthrough = (
            not self.enabled
            and not self.detection_enabled
            and self._has_result_output()
        )
        if not self.enabled and not self.detection_enabled and not need_passthrough:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[MultiAssocTracker] cv_bridge failed: %s", exc)
            return

        self._record_input_frame(bgr)

        stamp = msg.header.stamp.to_sec() if msg.header.stamp else rospy.Time.now().to_sec()
        with self.image_lock:
            self.image_buffer.append((stamp, bgr))
        if need_passthrough:
            self._publish_passthrough_image(bgr)

        self._maybe_step_without_detection(bgr, stamp)

    def _cb_detections(self, msg: BoundingBoxes) -> None:
        system_now = rospy.Time.now().to_sec()
        det_stamp = (
            msg.image_header.stamp.to_sec()
            if msg.image_header.stamp
            else (msg.header.stamp.to_sec() if msg.header.stamp else rospy.Time.now().to_sec())
        )

        frame = self._find_image_for_stamp(det_stamp)
        if frame is None:
            rospy.logwarn_throttle(
                2.0,
                "[MultiAssocTracker] no image matched detection stamp %.3f",
                det_stamp,
            )
            return

        detections = self._convert_detections(msg, frame.shape[:2])
        if not self.enabled:
            if self.detection_enabled:
                self._publish_detection_overlay_image(frame, detections)
            return

        self._process_frame(frame, detections, det_stamp, system_now)
        self.last_detection_step_wall = time.time()

    def _maybe_step_without_detection(self, bgr: np.ndarray, stamp: float) -> None:
        timeout = self.no_detection_step_timeout_sec
        if timeout <= 0.0 or not self.enabled:
            return
        now = time.time()
        if self.last_detection_step_wall > 0.0 and now - self.last_detection_step_wall < timeout:
            return
        self.last_detection_step_wall = now
        self._process_frame(bgr.copy(), [], stamp, rospy.Time.now().to_sec())

    def _find_image_for_stamp(self, stamp: float) -> Optional[np.ndarray]:
        with self.image_lock:
            if not self.image_buffer:
                return None
            best: Optional[Tuple[float, np.ndarray]] = None
            best_dt = float("inf")
            for frame_stamp, image in self.image_buffer:
                dt = abs(frame_stamp - stamp)
                if dt < best_dt:
                    best_dt = dt
                    best = (frame_stamp, image)
            if best is None:
                return None
            if best_dt > self.match_stamp_tol_sec:
                best = self.image_buffer[-1]
            return best[1].copy()

    def _convert_detections(
        self,
        msg: BoundingBoxes,
        img_hw: Tuple[int, int],
    ) -> List[Detection]:
        height, width = img_hw
        detections: List[Detection] = []
        for box in msg.bounding_boxes:
            xmin = max(0.0, float(box.xmin))
            ymin = max(0.0, float(box.ymin))
            xmax = min(float(width), float(box.xmax))
            ymax = min(float(height), float(box.ymax))
            raw_class = getattr(box, "Class", "")
            cls_value, filter_cls_id, class_label = self._parse_detection_class(raw_class)
            confidence = float(box.probability)
            if not self._detection_passes_filters(
                xmin=xmin,
                ymin=ymin,
                xmax=xmax,
                ymax=ymax,
                confidence=confidence,
                class_id=filter_cls_id,
                class_label=class_label,
                img_hw=img_hw,
            ):
                continue
            if hasattr(box, "Class"):
                try:
                    cls_value = int(box.Class)
                except Exception:
                    pass
            detections.append(
                Detection(
                    xmin=xmin,
                    ymin=ymin,
                    xmax=xmax,
                    ymax=ymax,
                    confidence=confidence,
                    cls=cls_value,
                )
            )
        return detections

    def _reset_single_tracker_locked(self, target_id: int = 0) -> None:
        self.single_tracker.reset()
        self.single_tracker_target_id = max(0, int(target_id))
        self.single_target_lock_seeded = False

    def _clear_single_target_lock_locked(self, reset_single: bool = True) -> None:
        self.single_target_locked = False
        self.single_target_locked_id = 0
        self.single_target_lock_source = ""
        self.single_target_lock_seeded = False
        if reset_single:
            self._reset_single_tracker_locked()

    def _lock_single_target_locked(self, target_id: int, selection_source: str) -> None:
        target_id = max(0, int(target_id))
        if (
            target_id <= 0
            or not self.lock_single_after_selection
            or not self.selected_target_single_tracker
        ):
            return
        if self.single_target_locked and int(self.single_target_locked_id) == target_id:
            return
        self.single_target_locked = True
        self.single_target_locked_id = target_id
        self.single_target_lock_source = str(selection_source or "selected")
        self.single_target_lock_seeded = False
        self.active_target_id = target_id

    def _reset_to_multi_select_locked(self) -> None:
        self.requested_target_id = 0
        self.active_target_id = 0
        self._clear_single_target_lock_locked(reset_single=True)

    def _use_single_tracker_locked(self, target_id: int, selection_source: str) -> bool:
        if self.single_target_locked:
            return (
                self.selected_target_single_tracker
                and int(self.single_target_locked_id) > 0
            )
        if int(target_id) <= 0 or not self.selected_target_single_tracker:
            return False
        if int(self.requested_target_id) > 0:
            return True
        return bool(
            self.auto_select_single_tracker
            and self.auto_select_target
            and selection_source in ("auto", "hold")
        )

    def _seed_single_tracker_from_multitrack_locked(self, track) -> bool:
        if track is None or not getattr(track, "has_box", False):
            return False
        box = track.current_box_xywh()
        hist = getattr(track, "hist", None)
        if box is None or hist is None:
            return False

        state = TrackerState(int(getattr(track, "state", TrackerState.TRACKING)))
        self.single_tracker.reset()
        self.single_tracker.box = np.array(box, dtype=np.float32)
        self.single_tracker.hist = np.asarray(hist, dtype=np.float32).copy()
        velocity = getattr(track, "velocity", None)
        if velocity is not None:
            self.single_tracker.velocity = np.asarray(velocity, dtype=np.float32).copy()
        self.single_tracker.state = state
        self.single_tracker.confidence = float(getattr(track, "confidence", 0.0))
        self.single_tracker.consecutive_hits = max(
            1,
            int(getattr(track, "consecutive_hits", 1)),
        )
        self.single_tracker.missed_streak = int(getattr(track, "missed_streak", 0))
        self.single_tracker.lost_frames = int(getattr(track, "lost_frames", 0))
        self.single_tracker.last_match_idx = int(getattr(track, "last_match_idx", -1))
        self.single_tracker.last_cost = float(getattr(track, "last_cost", float("inf")))
        self.single_tracker.last_step_hit = bool(getattr(track, "last_step_hit", False))
        self.single_tracker.last_inflate = float(getattr(track, "last_inflate", 1.0))
        return True

    def _selected_detection_for_track(
        self,
        track,
        detections: List[Detection],
    ) -> Tuple[List[Detection], List[int]]:
        if track is None:
            return [], []
        idx = int(getattr(track, "last_match_idx", -1))
        if idx < 0 or idx >= len(detections):
            return [], []
        return [detections[idx]], [idx]

    def _single_tracker_inputs_locked(
        self,
        detections: List[Detection],
        selected_detections: List[Detection],
        selected_indices: List[int],
        prefer_selected_when_unseeded: bool = True,
        force_all: bool = False,
    ) -> Tuple[List[Detection], List[int]]:
        if force_all:
            return list(detections), list(range(len(detections)))

        mode = self.selected_target_single_tracker_detection_mode
        if mode == "all":
            if prefer_selected_when_unseeded and not self.single_tracker.has_box:
                return list(selected_detections), list(selected_indices)
            return list(detections), list(range(len(detections)))
        if mode == "selected":
            return list(selected_detections), list(selected_indices)
        if self.single_tracker.state in (TrackerState.TRACKING, TrackerState.LOST):
            return list(detections), list(range(len(detections)))
        return list(selected_detections), list(selected_indices)

    def _step_selected_single_tracker_locked(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        selected_track,
        image_center: Tuple[float, float],
        target_id: int,
        allow_multitrack_seed: bool = True,
    ) -> Tuple[TrackerState, Optional[Tuple[float, float, float, float]], float, int, int, bool]:
        target_id = int(target_id)
        if target_id <= 0:
            self._reset_single_tracker_locked()
            return TrackerState.INITIALIZING, None, 0.0, -1, 0, False

        if int(self.single_tracker_target_id) != target_id:
            self._reset_single_tracker_locked(target_id)
            self.target_error_frame_locker.reset()

        seeded = False
        if (
            allow_multitrack_seed
            and (
                not self.single_tracker.has_box
                or (
                    self.single_tracker.state == TrackerState.INITIALIZING
                    and selected_track is not None
                    and selected_track.state == TrackerState.TRACKING
                )
            )
        ):
            if self._seed_single_tracker_from_multitrack_locked(selected_track):
                self.single_tracker_target_id = target_id
                seeded = True

        selected_detections, selected_indices = self._selected_detection_for_track(
            selected_track,
            detections,
        )
        tracking_detections, index_map = self._single_tracker_inputs_locked(
            detections,
            selected_detections,
            selected_indices,
            prefer_selected_when_unseeded=allow_multitrack_seed,
            force_all=not allow_multitrack_seed,
        )
        state, box, conf = self.single_tracker.step(
            bgr,
            tracking_detections,
            image_center,
        )
        lost_frames = int(self.single_tracker.lost_frames)
        match_idx = int(self.single_tracker.last_match_idx)
        if 0 <= match_idx < len(index_map):
            match_idx = int(index_map[match_idx])
        else:
            match_idx = -1
        return state, box, float(conf), match_idx, lost_frames, seeded

    def _process_frame(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        stamp: float,
        system_now: float,
    ) -> None:
        del system_now
        height, width = bgr.shape[:2]
        image_center = (width * 0.5, height * 0.5)

        # ── 敌我分类过滤：仅保留己方(ours)检测框 ──
        if (
            self.classifier_enabled
            and self.classifier_filter is not None
            and detections
        ):
            detections, filtered_count = self.classifier_filter.filter_detections(
                bgr, detections
            )

        with self.tracker_lock:
            self.tracker.step(bgr, detections, image_center=image_center)
            if self.single_target_locked and int(self.single_target_locked_id) > 0:
                selected_id = int(self.single_target_locked_id)
                primary = (
                    self.tracker.track_by_id(selected_id)
                    if not self.single_target_lock_seeded
                    else None
                )
                selection_source = "locked"
            else:
                primary, selection_source = self._select_primary_track_locked()
                selected_id = int(primary.id) if primary is not None else int(self.active_target_id)
            use_single = self._use_single_tracker_locked(selected_id, selection_source)
            if (
                use_single
                and not self.single_target_locked
                and selected_id > 0
                and selection_source in ("requested", "auto", "hold")
            ):
                self._lock_single_target_locked(selected_id, selection_source)

            primary_state = TrackerState.INITIALIZING
            primary_box = None
            primary_conf = 0.0
            primary_match_idx = -1
            primary_id = 0
            lost_frames = 0

            if use_single:
                (
                    primary_state,
                    primary_box,
                    primary_conf,
                    primary_match_idx,
                    lost_frames,
                    seeded,
                ) = self._step_selected_single_tracker_locked(
                    bgr,
                    detections,
                    primary,
                    image_center,
                    selected_id,
                    allow_multitrack_seed=not self.single_target_lock_seeded,
                )
                if self.single_target_locked and (seeded or self.single_tracker.has_box):
                    self.single_target_lock_seeded = True
                if primary_box is not None and primary_state != TrackerState.INITIALIZING:
                    primary_id = int(selected_id)
                else:
                    primary_id = 0
            elif primary is not None:
                primary_id = int(primary.id)
                primary_state = primary.state
                primary_box = primary.current_box_xywh()
                primary_conf = float(primary.confidence)
                primary_match_idx = int(primary.last_match_idx)
                lost_frames = int(primary.lost_frames)
            else:
                self._clear_single_target_lock_locked(reset_single=False)
                self._reset_single_tracker_locked()

            if use_single:
                primary_id = int(selected_id)
                snapshot = self._single_tracker_snapshot_locked(
                    primary_id,
                    primary_box,
                    primary_state,
                    primary_conf,
                    lost_frames,
                )
            else:
                snapshot = self.tracker.snapshot(selected_track_id=selected_id)

        output_box = self._box_for_output(primary_box, primary_state, lost_frames)
        self._publish_tracking_rect(
            output_box,
            primary_conf,
            primary_state,
            (width, height),
            primary_id,
        )
        self._publish_tracks(snapshot, (width, height))
        self._publish_selected_target_id_state(primary_id)

        if primary_state == TrackerState.TRACKING and primary_box is not None:
            self._publish_target_error(primary_box, (width, height), lost=0)
        elif primary_state == TrackerState.INITIALIZING and primary_box is not None:
            self._publish_target_error(primary_box, (width, height), lost=2)
        else:
            self._publish_target_error(primary_box, (width, height), lost=1)

        if use_single:
            self._publish_single_result_image(
                bgr,
                detections,
                output_box,
                primary_state,
                primary_match_idx,
                primary_id,
            )
        else:
            self._publish_result_image(bgr, detections, snapshot, primary_id, primary_match_idx)

        self.frame_count += 1
        now = time.time()
        if now - self.last_stat_time >= 2.0:
            fps = self.frame_count / max(1e-6, now - self.last_stat_time)
            total, tracking, initializing, lost = self.tracker.counts()
            rospy.loginfo_throttle(
                2.0,
                "[MultiAssocTracker] tracks=%d tracking=%d init=%d lost=%d primary=%d state=%s det=%d fps=%.1f",
                total,
                tracking,
                initializing,
                lost,
                primary_id,
                primary_state.name,
                len(detections),
                fps,
            )
            self.frame_count = 0
            self.last_stat_time = now

    def _track_is_selectable(self, track) -> bool:
        if track is None or not track.has_box:
            return False
        if track.state == TrackerState.TRACKING:
            return True
        if track.state == TrackerState.LOST:
            keep = int(self.auto_select_hold_lost_frames)
            return keep < 0 or int(track.lost_frames) < keep
        return False

    def _select_primary_track_locked(self):
        """Choose the one target used for tracking_rect/target_error output.

        Selection policy:
          1. external requested id wins and stays strict until cleared;
          2. otherwise keep the current auto-selected id while it is usable;
          3. otherwise choose the currently TRACKING target with highest confidence.
        """
        if self.requested_target_id > 0:
            requested = self.tracker.track_by_id(self.requested_target_id)
            if self._track_is_selectable(requested):
                self.active_target_id = int(self.requested_target_id)
                return requested, "requested"
            rospy.logwarn_throttle(
                1.0,
                "[MultiAssocTracker] requested target id %d is unavailable; keeping previous output",
                int(self.requested_target_id),
            )
            self.requested_target_id = 0

        if not self.auto_select_target:
            self.active_target_id = 0
            return None, "disabled"

        current = self.tracker.track_by_id(self.active_target_id)
        if self._track_is_selectable(current):
            return current, "hold"

        candidates = [
            track
            for track in self.tracker.tracks
            if track.has_box and track.state == TrackerState.TRACKING
        ]
        if not candidates:
            self.active_target_id = 0
            return None, "none"

        selected = max(candidates, key=lambda t: (float(t.confidence), int(t.hits), -int(t.id)))
        if int(selected.id) != int(self.active_target_id):
            rospy.loginfo_throttle(
                1.0,
                "[MultiAssocTracker] auto-selected target id=%d conf=%.2f",
                int(selected.id),
                float(selected.confidence),
            )
        self.active_target_id = int(selected.id)
        return selected, "auto"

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

    def _single_tracker_snapshot_locked(
        self,
        target_id: int,
        box: Optional[Tuple[float, float, float, float]],
        state: TrackerState,
        confidence: float,
        lost_frames: int,
    ) -> List[Dict[str, object]]:
        output_box = self._box_for_output(box, state, lost_frames)
        missed = lost_frames if state == TrackerState.LOST else int(self.single_tracker.missed_streak)
        age = max(
            int(self.single_tracker.consecutive_hits),
            int(self.single_tracker.missed_streak) + int(self.single_tracker.lost_frames),
            1,
        )
        return [
            {
                "id": int(target_id),
                "state": int(state),
                "state_name": state.name,
                "box": output_box,
                "confidence": float(confidence),
                "cls": 0,
                "age": age,
                "hits": int(self.single_tracker.consecutive_hits),
                "tracked_frames": int(self.single_tracker.consecutive_hits),
                "missed_streak": int(missed),
                "lost_frames": int(lost_frames),
                "last_match_idx": int(self.single_tracker.last_match_idx),
                "last_cost": float(self.single_tracker.last_cost),
                "selected": 1,
            }
        ]

    def _publish_tracking_rect(
        self,
        box: Optional[Tuple[float, float, float, float]],
        conf: float,
        state: TrackerState,
        img_wh: Optional[Tuple[int, int]],
        target_id: int = 0,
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
        msg.data.append(float(int(target_id)))
        self.pub_box.publish(msg)

    def _target_error_for_box(
        self,
        box: Optional[Tuple[float, float, float, float]],
        img_wh: Optional[Tuple[int, int]],
    ) -> Tuple[float, float]:
        if box is None or img_wh is None:
            return 0.0, 0.0
        width, height = img_wh
        if width <= 0 or height <= 0:
            return 0.0, 0.0
        cx = float(box[0]) + 0.5 * float(box[2])
        cy = float(box[1]) + 0.5 * float(box[3])
        ex = (cx - float(width) * 0.5) * (self.target_error_w / float(width))
        ey = (cy - float(height) * 0.5) * (self.target_error_h / float(height))
        return float(ex), float(ey)

    def _publish_tracks(
        self,
        snapshot: List[Dict[str, object]],
        img_wh: Optional[Tuple[int, int]] = None,
    ) -> None:
        min_age = int(self.multi_target_publish_min_age_frames)
        if min_age > 0 and not any(
            int(item.get("age", 0)) >= min_age
            and int(item.get("missed_streak", 0)) == 0
            and int(item.get("last_match_idx", -1)) >= 0
            for item in snapshot
        ):
            return

        msg = Float32MultiArray()
        flat: List[float] = []
        for item in snapshot:
            state = TrackerState(int(item["state"]))
            lost_frames = int(item.get("lost_frames", 0))
            box = self._box_for_output(
                item.get("box"),  # type: ignore[arg-type]
                state,
                lost_frames,
            )
            if box is None:
                x = y = w = h = 0.0
            else:
                x, y, w, h = box
            error_x, error_y = self._target_error_for_box(box, img_wh)
            missed = (
                lost_frames
                if state == TrackerState.LOST
                else int(item.get("missed_streak", 0))
            )
            flat.extend(
                [
                    float(item["id"]),
                    float(x),
                    float(y),
                    float(w),
                    float(h),
                    float(item["confidence"]),
                    float(item["state"]),
                    float(item["age"]),
                    float(item["hits"]),
                    float(missed),
                    float(item.get("selected", 0)),
                    float(error_x),
                    float(error_y),
                ]
            )
        msg.data = flat
        d0 = MultiArrayDimension()
        d0.label = "track"
        d0.size = len(snapshot)
        d0.stride = len(flat)
        d1 = MultiArrayDimension()
        d1.label = "field"
        d1.size = len(TRACK_FIELDS)
        d1.stride = len(TRACK_FIELDS)
        msg.layout.dim = [d0, d1]
        msg.layout.data_offset = 0
        self.pub_tracks.publish(msg)

        counts = [0, 0, 0, 0]
        counts[0] = len(snapshot)
        for item in snapshot:
            state = int(item["state"])
            if state == int(TrackerState.TRACKING):
                counts[1] += 1
            elif state == int(TrackerState.INITIALIZING):
                counts[2] += 1
            elif state == int(TrackerState.LOST):
                counts[3] += 1
        count_msg = Float32MultiArray()
        count_msg.data = [float(value) for value in counts]
        self.pub_track_count.publish(count_msg)
        if self.pub_target_count is not None:
            self.pub_target_count.publish(count_msg)
        self._publish_targets_compat(snapshot, img_wh)

    def _publish_targets_compat(
        self,
        snapshot: List[Dict[str, object]],
        img_wh: Optional[Tuple[int, int]] = None,
    ) -> None:
        if self.pub_targets is None:
            return
        msg = Float32MultiArray()
        flat: List[float] = []
        for item in snapshot:
            state = TrackerState(int(item["state"]))
            lost_frames = int(item.get("lost_frames", 0))
            box = self._box_for_output(
                item.get("box"),  # type: ignore[arg-type]
                state,
                lost_frames,
            )
            if box is None:
                x = y = w = h = 0.0
            else:
                x, y, w, h = box
            error_x, error_y = self._target_error_for_box(box, img_wh)
            flat.extend(
                [
                    float(item["id"]),
                    float(x),
                    float(y),
                    float(w),
                    float(h),
                    float(item["confidence"]),
                    float(item["state"]),
                    float(error_x),
                    float(error_y),
                ]
            )
        msg.data = flat
        d0 = MultiArrayDimension()
        d0.label = "target"
        d0.size = len(snapshot)
        d0.stride = len(flat)
        d1 = MultiArrayDimension()
        d1.label = "field"
        d1.size = len(TARGET_FIELDS)
        d1.stride = len(TARGET_FIELDS)
        msg.layout.dim = [d0, d1]
        msg.layout.data_offset = 0
        self.pub_targets.publish(msg)

    def _publish_target_error(
        self,
        box: Optional[Tuple[float, float, float, float]],
        img_wh: Tuple[int, int],
        lost: int,
    ) -> None:
        ex, ey = self._target_error_for_box(box, img_wh)
        msg = Quaternion()
        msg.x = float(ex)
        msg.y = float(ey)
        msg.z = float(lost)
        msg.w = float(self.camera_type)
        msg = self.target_error_frame_locker.apply(
            msg,
            route=self.camera_type,
            tracking_enabled=self.enabled,
        )
        self.pub_error.publish(msg)

    def _publish_state(self) -> None:
        if self.pub_state is not None:
            self.pub_state.publish(Bool(data=bool(self.enabled)))

    def _publish_video_recording_state(self) -> None:
        if self.pub_video_recording_state is not None:
            self.pub_video_recording_state.publish(Bool(data=self.video_writer is not None))

    def _record_input_frame(self, bgr: np.ndarray) -> None:
        writer = self.video_writer
        if writer is not None:
            writer.push(bgr.copy())

    def _publish_selected_target_id_state(self, resolved_id: Optional[int] = None) -> None:
        if self.pub_selected_target_id_state is None:
            return
        value = int(self.active_target_id if resolved_id is None else resolved_id)
        self.pub_selected_target_id_state.publish(Int32(data=value))

    def _request_gimbal_target_mode(self, target_id: int) -> None:
        if self.pub_gimbal_control_mode is None:
            return
        self.pub_gimbal_control_mode.publish(String(data="target"))
        rospy.loginfo(
            "[MultiAssocTracker] requested gimbal target mode for external target id %d -> %s",
            int(target_id),
            self.gimbal_control_mode_topic,
        )

    def _publish_auto_select_target_state(self) -> None:
        if self.pub_auto_select_target_state is None:
            return
        self.pub_auto_select_target_state.publish(Bool(data=bool(self.auto_select_target)))

    def _has_result_ros_subscribers(self) -> bool:
        return self.pub_result is not None and self.pub_result.get_num_connections() > 0

    def _has_result_output(self) -> bool:
        if self._has_result_ros_subscribers():
            return True
        return self.result_streamer is not None and self.result_streamer.wants_frame()

    def _publish_result_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        snapshot: List[Dict[str, object]],
        primary_id: int,
        primary_match_idx: int,
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(
            ("tracking", bgr, detections, snapshot, primary_id, primary_match_idx)
        )

    def _publish_single_result_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        box: Optional[Tuple[float, float, float, float]],
        state: TrackerState,
        match_idx: int,
        target_id: int,
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(
            ("single_tracking", bgr, detections, box, state, match_idx, target_id)
        )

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

    def _submit_result_task(self, task: Tuple[Any, ...]) -> None:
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
                    return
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
        output_img = self._resize_result_image_if_needed(img)
        output_written = False
        if self._has_result_ros_subscribers():
            try:
                out = self.bridge.cv2_to_imgmsg(output_img, "bgr8")
                self.pub_result.publish(out)
                output_written = True
            except Exception as exc:
                rospy.logwarn_throttle(
                    5.0,
                    "[MultiAssocTracker] publish result img failed: %s",
                    exc,
                )
        if self.result_streamer is not None:
            output_written = self.result_streamer.write(output_img) or output_written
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
        height, width = img.shape[:2]
        cx = width // 2
        cy = height // 2
        color = (0, 0, 255)
        cv2.line(img, (cx - 10, cy), (cx + 10, cy), color, 2, cv2.LINE_AA)
        cv2.line(img, (cx, cy - 10), (cx, cy + 10), color, 2, cv2.LINE_AA)

    def _draw_text_outline(
        self,
        img: np.ndarray,
        text: str,
        origin: Tuple[int, int],
        color: Tuple[int, int, int],
        scale: float = 0.4,
        thickness: int = 1,
    ) -> None:
        font = cv2.FONT_HERSHEY_SIMPLEX
        x, y = origin
        thickness = max(1, int(thickness))
        cv2.putText(
            img,
            text,
            (x, y),
            font,
            scale,
            (0, 0, 0),
            thickness + 2,
            cv2.LINE_AA,
        )
        cv2.putText(img, text, (x, y), font, scale, color, thickness, cv2.LINE_AA)

    def _render_and_publish_result_task(self, task: Optional[Tuple[Any, ...]]) -> None:
        if task is None:
            return
        if not self._has_result_output():
            return

        mode = task[0]
        if mode == "single_tracking":
            _, bgr, detections, box, state, match_idx, _target_id = task
            img = bgr.copy()
            for idx, det in enumerate(detections):
                color = (255, 255, 255)
                thickness = 2
                if idx == match_idx and state == TrackerState.TRACKING:
                    color = (0, 200, 255)
                cv2.rectangle(
                    img,
                    (int(det.xmin), int(det.ymin)),
                    (int(det.xmax), int(det.ymax)),
                    color,
                    thickness,
                    cv2.LINE_AA,
                )
            if box is not None:
                x, y, w, h = box
                color = STATE_COLORS.get(state, (255, 255, 255))
                cv2.rectangle(
                    img,
                    (int(x), int(y)),
                    (int(x + w), int(y + h)),
                    color,
                    2,
                    cv2.LINE_AA,
                )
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

        if mode == "tracking":
            _, bgr, detections, snapshot, primary_id, primary_match_idx = task
            img = bgr.copy()
            for idx, det in enumerate(detections):
                color = (255, 255, 255)
                thickness = 1
                if idx == primary_match_idx:
                    color = (0, 200, 255)
                    thickness = 2
                cv2.rectangle(
                    img,
                    (int(det.xmin), int(det.ymin)),
                    (int(det.xmax), int(det.ymax)),
                    color,
                    thickness,
                    cv2.LINE_AA,
                )

            for item in snapshot:
                box = item.get("box")
                if box is None:
                    continue
                state = TrackerState(int(item["state"]))
                if state == TrackerState.LOST and not self.publish_lost_box:
                    continue
                tid = int(item["id"])
                x, y, w, h = box
                base = _color_for_id(tid)
                color = base if state == TrackerState.TRACKING else STATE_COLORS[state]
                thickness = 3 if tid == primary_id and state == TrackerState.TRACKING else 2
                pt1 = (int(x), int(y))
                pt2 = (int(x + w), int(y + h))
                cv2.rectangle(img, pt1, pt2, color, thickness, cv2.LINE_AA)

                if self.result_label_mode == "full":
                    label = "#%d %s" % (tid, state.name)
                    if item.get("selected", 0):
                        label += " *"
                    (tw, th), _ = cv2.getTextSize(
                        label,
                        cv2.FONT_HERSHEY_SIMPLEX,
                        self.result_label_scale,
                        self.result_label_thickness,
                    )
                    lx = int(x)
                    ly = max(th + 4, int(y) - 4)
                    cv2.rectangle(img, (lx, ly - th - 8), (lx + tw + 8, ly + 2), color, -1)
                    cv2.putText(
                        img,
                        label,
                        (lx + 4, ly - 4),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        self.result_label_scale,
                        (0, 0, 0),
                        self.result_label_thickness,
                        cv2.LINE_AA,
                    )
                elif self.result_label_mode == "compact":
                    label = "#%d" % tid
                    (tw, th), _ = cv2.getTextSize(
                        label,
                        cv2.FONT_HERSHEY_SIMPLEX,
                        self.result_label_scale,
                        self.result_label_thickness,
                    )
                    lx = max(0, min(img.shape[1] - tw - 6, int(x) + 4))
                    ly = max(th + 6, int(y) - 6)
                    self._draw_text_outline(
                        img,
                        label,
                        (lx, ly),
                        color,
                        scale=self.result_label_scale,
                        thickness=self.result_label_thickness,
                    )

            info = "tracks=%d primary=#%d" % (len(snapshot), int(primary_id))
            cv2.putText(
                img,
                info,
                (16, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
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
                    cv2.LINE_AA,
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

    def _cb_record_enable(self, msg: Bool) -> None:
        turn_on = bool(msg.data)
        if turn_on and self.video_writer is None:
            if AsyncVideoWriter is None:
                rospy.logerr("[MultiAssocTracker] AsyncVideoWriter not available.")
                self._publish_video_recording_state()
                return
            self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)
            rospy.loginfo(
                "[MultiAssocTracker] Video recording STARTED. Saving to: %s",
                self.video_writer.get_output_path(),
            )
        elif not turn_on and self.video_writer is not None:
            writer = self.video_writer
            self.video_writer = None
            saved_path = writer.get_output_path()
            writer.release()
            rospy.loginfo(
                "[MultiAssocTracker] Video recording STOPPED. File saved: %s",
                saved_path,
            )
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
    rospy.init_node("multi_assoc_tracker", anonymous=False)
    MultiAssocTrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
