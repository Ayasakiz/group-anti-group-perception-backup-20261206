#!/usr/bin/env python3
"""ROS wrapper for the multi-target association tracker."""
from __future__ import annotations
import os
import sys
import threading
import time
import math
from typing import Any, Dict, List, Optional, Set, Tuple
import cv2
import numpy as np

import rospy
import torch.backends.cudnn as cudnn

# Ensure scripts dir is on sys.path for shm_image_transport
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from shm_image_transport import ShmImageSubscriber
from cv_bridge import CvBridge
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import Image, CompressedImage
# shm_image_transport import is deferred until after sys.path setup below

from std_msgs.msg import (
    Bool,
    Float32,
    Float32MultiArray,
    Int32,
    MultiArrayDimension,
)

_HERE = os.path.dirname(os.path.realpath(__file__))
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

from assoc_tracker_core import (  # noqa: E402
    AssocTracker,
    Detection,
    TrackerState,
    load_tracker_params,
    tracking_measurement_is_valid,
)
from background_context import classify_background  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402
from bytetrack_assoc_adapter import MultiAssocTrackerByteTrack  # noqa: E402
from iff_accumulator import CLS_OURS  # noqa: E402

try:  # Optional native multi-target backend; Python stays the fallback.
    from multi_assoc_tracker_cpp import (  # noqa: E402
        MultiAssocTracker as CppMultiAssocTracker,
    )
except Exception:  # pragma: no cover - extension is optional at runtime
    CppMultiAssocTracker = None

from embedded_yolo import (  # noqa: E402
    EmbeddedYolo,
    FastYoloInfer,
    _load_yolov5_modules,
)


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

IFF_COLOR_OURS = (0, 0, 255)     # 我方: 红色
IFF_COLOR_BAJI = (255, 0, 0)    # 敌方: 蓝色
IFF_COLOR_DRONE = (128, 128, 128)  # 小框未走IFF: 灰色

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

IFF_COLORS = [IFF_COLOR_DRONE, IFF_COLOR_BAJI, IFF_COLOR_OURS]  # 0=drone, 1=baji, 2=ours


def _iff_color(cls: int) -> Tuple[int, int, int]:
    """根据 cls 返回颜色: 0=drone(灰), 1=baji(红), 2=ours(绿)。"""
    if 0 <= cls < len(IFF_COLORS):
        return IFF_COLORS[cls]
    return IFF_COLOR_DRONE


_IFF_LABELS = ["DRONE", "BAJI", "OURS"]


def _iff_label(cls: int, conf: float = 0.0) -> str:
    """时序 IFF 文字标签，带置信度百分比（低置信度时标 ?）。"""
    label = _IFF_LABELS[cls] if 0 <= cls < len(_IFF_LABELS) else "?"
    if conf > 0.0:
        return "%s(%d%%)" % (label, int(round(conf * 100.0)))
    return label + "?"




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

        self.input_image_topic = rospy.get_param("~input_image_topic", topics.short.image_raw)
        self.use_shm = self._as_bool(rospy.get_param("~use_shm", False))
        self.shm_name = str(rospy.get_param("~shm_name", "tracker_img_shm"))
        self.error_topic = rospy.get_param("~error_topic", topics.short.local_target_error_internal)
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
        self.detection_enabled = bool(self.initial_detection_enable)

        # ---- embedded YOLO inference (same as fused_assoc_tracker_node) ----
        self.yolo_pkg = rospy.get_param("~yolo_pkg", "yolov5_ros")
        self.modules = _load_yolov5_modules(self.yolo_pkg)
        self.device_name = str(rospy.get_param("~device", ""))
        cudnn.benchmark = True
        self.model = None
        self.model_lock = threading.Lock()
        self.model_config_logged = False
        self.weights = rospy.get_param("~weights")
        self.crop_weights = str(
            rospy.get_param("~crop_weights", "")
        )
        self.single_tracker_crop_detection_enable = self._as_bool(
            rospy.get_param("~single_tracker_crop_detection_enable", True)
        )
        self.single_tracker_crop_w = max(
            1,
            int(rospy.get_param("~single_tracker_crop_w", 640)),
        )
        self.single_tracker_crop_h = max(
            1,
            int(rospy.get_param("~single_tracker_crop_h", 640)),
        )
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
        self._fast_infer = self._as_bool(rospy.get_param("~fast_infer", True))

        self.iff_engine_path = str(
            rospy.get_param(
                "~iff_engine_path",
                "/home/ubuntu/catkin_ws/src/yolov5_ros/iff_mobilenetv3_large_ce_128_fp16_dyn.engine",
            )
        )
        self.iff_size = int(rospy.get_param("~iff_size", 128))
        self.iff_enable = self._as_bool(rospy.get_param("~iff_enable", False))
        self.iff_model = str(rospy.get_param("~iff_model", "ce"))  # "ce" or "svdd"

        self.frame_count = 0
        self.last_stat_time = time.time()
        self._stat_started = False
        self._infer_times = []
        self._proc_times = []
        self._decode_times = []
        self._crop_detection_frames = 0

        if self.detection_enabled:
            self._ensure_model_loaded()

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
        self.result_image_jpeg = self._as_bool(
            rospy.get_param("~result_image_jpeg", False)
        )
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
        self.target_error_miss_stop_frames = max(
            1,
            int(rospy.get_param("~target_error_miss_stop_frames", 5)),
        )
        # 脱靶量双轴硬截断: 各轴超阈值则两轴同乘 min-scale, 方向不变。
        # target_error_clamp_x/y 分别是 X/Y 方向(虚拟坐标系)的幅值上限; 0 关闭该轴。
        self.target_error_clamp_x = float(
            rospy.get_param("~target_error_clamp_x", 0.0)
        )
        self.target_error_clamp_y = float(
            rospy.get_param("~target_error_clamp_y", 0.0)
        )

        self.publish_lost_box = self._as_bool(rospy.get_param("~publish_lost_box", True))
        self.lost_box_keep_frames = int(rospy.get_param("~lost_box_keep_frames", 6))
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

        # ── 时序 IFF 我方排除 ──
        self.iff_ours_reject_min_conf = float(
            rospy.get_param("~iff_ours_reject_min_conf", 0.5)
        )

        self.selected_target_id_topic = str(
            rospy.get_param("~selected_target_id_topic", "selected_target_id")
        )
        self.enable_selected_target_topic = self._as_bool(
            rospy.get_param("~enable_selected_target_topic", True)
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
        # ---- sky / ground background filter ----
        # When enabled, tracks whose background is consistently ground clutter
        # (buildings, wires, terrain) are filtered out of the published tracks
        # list and excluded from auto-selection.  Per-track sky ratio is tracked
        # in a sliding window so a single misclassification does not drop a
        # genuine sky target.
        self.sky_filter_enable = self._as_bool(
            rospy.get_param("~sky_filter_enable", False)
        )
        self.sky_filter_min_sky_ratio = float(
            rospy.get_param("~sky_filter_min_sky_ratio", 0.5)
        )
        self.sky_filter_window = max(
            1,
            int(rospy.get_param("~sky_filter_window", 20)),
        )
        # track_id -> list of bool (True = sky)
        self._sky_stats: Dict[int, List[bool]] = {}
        self.publish_targets = self._as_bool(rospy.get_param("~publish_targets", True))
        self.initial_selected_target_id = max(
            0,
            int(rospy.get_param("~initial_selected_target_id", 0)),
        )
        # Single-target mode: only selected_target_id and auto_select_target drive
        # the multi<->single switch. The multi-target tracker always runs; the
        # single tracker (AssocTracker) is (re)seeded from a multi-target track
        # when a target is locked, and re-seeded if it loses the target.
        self.reseed_lost_frames = max(
           0,
           int(rospy.get_param("~single_reseed_lost_frames", 3)),
        )
        # reseed_lost_frames: when the single tracker enters LOST, wait this many
        # frames; if the corresponding multi-target track is still TRACKING,
        # re-seed the single tracker immediately instead of waiting for the
        # full LOST timeout (max_lost_frames).  0 disables early re-seed.
        # Once a single target has been seeded from a multi-target track, do
        # not let the independent single tracker choose from every detection.
        # ``bound`` gives it only that track's matched detection; ``all`` is
        # retained for compatibility and diagnostic A/B runs.
        self.single_tracker_detection_mode = str(
            rospy.get_param("~single_tracker_detection_mode", "bound")
        ).strip().lower()
        if self.single_tracker_detection_mode not in ("bound", "all"):
            rospy.logwarn(
                "[MultiAssocTracker] unknown single_tracker_detection_mode=%s; using bound",
                self.single_tracker_detection_mode,
            )
            self.single_tracker_detection_mode = "bound"
        self.debug_trace_enable = self._as_bool(
            rospy.get_param("~debug_trace_enable", False)
        )
        self.debug_trace_start_frame = max(
            0,
            int(rospy.get_param("~debug_trace_start_frame", 0)),
        )
        self.debug_trace_end_frame = int(
            rospy.get_param("~debug_trace_end_frame", -1)
        )

        self.params = self._load_params()
        self._multi_tracker_backend = str(
            rospy.get_param("~multi_tracker_backend", "assoc")
        ).strip().lower()
        self.tracker = None
        if self._multi_tracker_backend == "bytetrack":
            self.tracker = MultiAssocTrackerByteTrack(self.params)
            rospy.loginfo("[MultiAssocTracker] multi-target backend = bytetrack")
        elif self._multi_tracker_backend in ("cpp", "auto") and CppMultiAssocTracker is not None:
            try:
                self.tracker = CppMultiAssocTracker(vars(self.params))
                self._multi_tracker_backend = "cpp"
                rospy.loginfo("[MultiAssocTracker] multi-target backend = cpp")
            except Exception as exc:
                rospy.logwarn(
                    "[MultiAssocTracker] C++ multi-target tracker unavailable (%s); "
                    "falling back to the Python backend",
                    exc,
                )
        if self.tracker is None:
            self.tracker = MultiAssocTracker(self.params)
            self._multi_tracker_backend = "assoc"
            rospy.loginfo("[MultiAssocTracker] multi-target backend = assoc")
        self.single_tracker = AssocTracker(self.params)
        self.single_tracker_target_id = 0
        self.tracker_lock = threading.Lock()

        self.bridge = CvBridge()
        self.enabled = bool(self.initial_enable)
        self.detection_enabled = bool(self.initial_detection_enable)
        # selected_target_id: -1 = no single-target lock (multi/auto mode);
        # >= 1 = the multi-target track id we are locked onto.
        self.selected_target_id = (
            int(self.initial_selected_target_id)
            if int(self.initial_selected_target_id) > 0
            else -1
        )
        self.auto_select_target = self._as_bool(
            rospy.get_param("~auto_select_target", True)
        )

        # Auto-select fallback: when the single tracker stays INITIALIZING
        # despite repeated decision target_ids or tracks publications,
        # locally pick the best TRACKING multi-target track to seed.
        self.auto_select_fail_frames = max(
            1, int(rospy.get_param("~auto_select_fail_frames", 10))
        )
        self.auto_select_tracks_frames = max(
            1, int(rospy.get_param("~auto_select_tracks_frames", 20))
        )
        self.reseed_fail_count = 0
        self.tracks_publish_count = 0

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
            rospy.Publisher(self.result_image_topic,
                            CompressedImage if self.result_image_jpeg else Image,
                            queue_size=2)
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

        if self.use_shm:
            self._shm_sub = ShmImageSubscriber(
                self.input_image_topic,
                self._cb_image_bgr,
                shm_name=self.shm_name,
                queue_size=1,
            )
            rospy.loginfo("[FusedMultiAssocTracker] using shared memory transport (shm=%s)", self.shm_name)
        else:
            rospy.Subscriber(
                self.input_image_topic,
                Image,
                self._cb_image,
                queue_size=1,
                buff_size=2 ** 24,
                tcp_nodelay=True,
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

        rospy.on_shutdown(self._on_shutdown)
        self._publish_state()
        self._publish_video_recording_state()
        self._publish_auto_select_target_state()
        rospy.loginfo(
            "[FusedMultiAssocTracker] ready. image=%s det=<internal> tracks=%s err=%s camera_type=%.0f max_tracks=%d primary=%s reseed_lost_frames=%d auto_select=%s selected_target_id=%d",
            self.input_image_topic,
            self.tracks_topic,
            self.error_topic,
            self.camera_type,
            int(self.params.max_tracks),
            self.params.primary_strategy,
            int(self.reseed_lost_frames),
            bool(self.auto_select_target),
            int(self.selected_target_id),
        )
        rospy.loginfo(
            "[MultiAssocTracker] sky_filter: enable=%s min_sky_ratio=%.2f window=%d",
            bool(self.sky_filter_enable),
            float(self.sky_filter_min_sky_ratio),
            int(self.sky_filter_window),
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
        return load_tracker_params(rospy.get_param, MultiAssocParams())

    def _cb_enable(self, msg: Bool) -> None:
        previous = self.enabled
        self.enabled = bool(msg.data)
        if previous != self.enabled:
            rospy.loginfo("[MultiAssocTracker] enable -> %s", self.enabled)
            self._publish_state()
        if not self.enabled:
            with self.tracker_lock:
                self.tracker.reset()
                self.selected_target_id = -1
                self._reset_single_tracker_locked()
                self._sky_stats.clear()
            self._publish_tracking_rect(None, 0.0, TrackerState.INITIALIZING, None)
            self._publish_tracks([])

    def _cb_detection_state(self, msg: Bool) -> None:
        self.detection_enabled = bool(msg.data)
        if self.detection_enabled:
            self._ensure_model_loaded()

    def _cb_selected_target_id(self, msg: Int32) -> None:
        requested_id = int(msg.data)
        if requested_id <= 0:
            rospy.logwarn(
                "[MultiAssocTracker] ignored non-positive requested target id -> %d; use reset_multi_select to return to multi-target selection",
                requested_id,
            )
            return

        with self.tracker_lock:
            current = int(self.single_tracker_target_id)
            if self.single_tracker.state == TrackerState.TRACKING:
                # A single target is active (TRACKING). While active we do
                # not sync multi-target info to CameraManager, so a selection
                # request should not arrive; ignore it. Only reset_multi_select
                # can break out of single-target mode.
                if requested_id != current:
                    rospy.logwarn_throttle(
                        2.0,
                        "[MultiAssocTracker] already locked on id=%d; ignore selection -> %d "
                        "(use reset_multi_select to reselect)",
                        current,
                        requested_id,
                    )
                return
            # No active single target: record the selection as an intent.
            # _process_frame seeds the single tracker on the next frame.
        self.selected_target_id = int(requested_id)
        rospy.loginfo("[MultiAssocTracker] requested target id -> %d", requested_id)

    def _cb_auto_select_target(self, msg: Bool) -> None:
        enabled = bool(msg.data)
        if self.auto_select_target == enabled:
            self._publish_auto_select_target_state()
            return

        self.auto_select_target = enabled
        # auto_select only affects behaviour when not locked onto a target
        # (selected_target_id < 0). It never touches the single tracker state.
        self._publish_auto_select_target_state()
        rospy.loginfo("[MultiAssocTracker] auto-select target -> %s", enabled)

    def _cb_reset_multi_select(self, msg: Bool) -> None:
        if not bool(msg.data):
            return
        with self.tracker_lock:
            self.selected_target_id = -1
            self._reset_single_tracker_locked()
            self._sky_stats.clear()
        rospy.loginfo("[MultiAssocTracker] reset to multi-target selection state")

    def _cb_image_bgr(self, bgr: np.ndarray) -> None:
        """Shared-memory callback: bgr is already a decoded numpy array."""
        self._cb_image_core(bgr)


    def _cb_image(self, msg: Image) -> None:
        tracker_enabled = self.enabled
        effective_detection = bool(self.detection_enabled)
        need_visual = self._has_result_output()
        if not tracker_enabled and not effective_detection and not need_visual:
            return

        _dt0 = time.perf_counter()
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[FusedMultiAssocTracker] cv_bridge failed: %s", exc)
            return
        _decode_ms = (time.perf_counter() - _dt0) * 1000.0
        self._cb_image_core(bgr, _decode_ms)

    def _cb_image_core(self, bgr: np.ndarray, _decode_ms: float = 0.0) -> None:
        tracker_enabled = self.enabled
        effective_detection = bool(self.detection_enabled)
        need_visual = self._has_result_output()
        if not tracker_enabled and not effective_detection and not need_visual:
            return

        if not self._stat_started:
            self._stat_started = True
            self.last_stat_time = time.time()
            self.frame_count = 0

        self._decode_times.append(_decode_ms)

        writer = self.video_writer
        if writer is not None:
            writer.push(bgr.copy())

        detections: List[Detection] = []
        if effective_detection:
            if not self._ensure_model_loaded():
                self._publish_passthrough_image(bgr)
                return
            _it0 = time.perf_counter()
            try:
                crop, crop_offset = self._single_tracker_crop(bgr)
                infer_image = bgr if crop is None else crop
                det = self.model.infer(infer_image)
                if crop_offset is not None:
                    det = self._offset_detections(det, crop_offset, bgr.shape[:2])
            except Exception as exc:
                rospy.logerr_throttle(2.0, "[FusedMultiAssocTracker] inference failed: %s", exc)
                return
            _infer_ms = (time.perf_counter() - _it0) * 1000.0
            if crop is not None:
                self._crop_detection_frames += 1
            detections = self._detections_to_assoc(det, bgr.shape[:2])

        if tracker_enabled and effective_detection:
            _pt0 = time.perf_counter()
            self._process_frame(bgr, detections)
            _proc_ms = (time.perf_counter() - _pt0) * 1000.0
            self._infer_times.append(_infer_ms)
            self._proc_times.append(_proc_ms)
        elif effective_detection:
            self._publish_detection_overlay_image(bgr, detections)
        elif need_visual:
            self._publish_passthrough_image(bgr)

    def _ensure_model_loaded(self) -> bool:
        if self.model is not None:
            return True
        with self.model_lock:
            if self.model is not None:
                return True
            try:
                device = self.modules["select_device"](self.device_name)
                self.model = self._build_model(
                    weights=self.weights,
                    device=device,
                    inference_size_h=self.inference_size_h,
                    inference_size_w=self.inference_size_w,
                    name="full-frame",
                    secondary_weights=self.crop_weights
                    if self.single_tracker_crop_detection_enable
                    else "",
                    secondary_inference_size_h=self.single_tracker_crop_h,
                    secondary_inference_size_w=self.single_tracker_crop_w,
                )
                if self.single_tracker_crop_detection_enable and not self.crop_weights:
                    rospy.logwarn(
                        "[FusedMultiAssocTracker] crop_weights is empty; 640 crop engine disabled"
                    )
                return True
            except Exception as exc:
                rospy.logerr_throttle(2.0, "[FusedMultiAssocTracker] model load failed: %s", exc)
                return False

    def _build_model(
        self,
        *,
        weights: str,
        device,
        inference_size_h: int,
        inference_size_w: int,
        name: str,
        secondary_weights: str = "",
        secondary_inference_size_h: int = 0,
        secondary_inference_size_w: int = 0,
    ):
        if self._fast_infer:
            return FastYoloInfer(
                modules=self.modules,
                weights=weights,
                data=self.data,
                device=device,
                dnn=self.dnn,
                half=self.half,
                inference_size_h=inference_size_h,
                inference_size_w=inference_size_w,
                conf_thres=self.conf_thres,
                iou_thres=self.iou_thres,
                agnostic_nms=self.agnostic_nms,
                max_det=self.max_det,
                classes=self.classes,
                letterbox_auto=self.letterbox_auto,
                iff_engine=self.iff_engine_path if self.iff_enable else "",
                iff_size=self.iff_size,
                iff_model=self.iff_model,
                secondary_weights=secondary_weights,
                secondary_inference_size_h=secondary_inference_size_h,
                secondary_inference_size_w=secondary_inference_size_w,
            )
        return EmbeddedYolo(
            name=name,
            modules=self.modules,
            weights=weights,
            data=self.data,
            device=device,
            dnn=self.dnn,
            half=self.half,
            inference_size_h=inference_size_h,
            inference_size_w=inference_size_w,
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

    def _detections_to_assoc(self, det, img_hw: Tuple[int, int]) -> List[Detection]:
        H, W = img_hw
        out: List[Detection] = []
        for *xyxy, conf, cls in reversed(det):
            xmin = max(0.0, min(float(W), float(xyxy[0])))
            ymin = max(0.0, min(float(H), float(xyxy[1])))
            xmax = max(0.0, min(float(W), float(xyxy[2])))
            ymax = max(0.0, min(float(H), float(xyxy[3])))
            confidence = float(conf)
            cls_value = int(cls)
            if not self._detection_passes_filters(
                xmin=xmin,
                ymin=ymin,
                xmax=xmax,
                ymax=ymax,
                confidence=confidence,
                class_id=cls_value,
                class_label="",
                img_hw=img_hw,
            ):
                continue
            out.append(
                Detection(
                    xmin=xmin,
                    ymin=ymin,
                    xmax=xmax,
                    ymax=ymax,
                    confidence=confidence,
                    cls=cls_value,
                )
            )
        return out

    def _reset_single_tracker_locked(self, target_id: int = 0) -> None:
        self.single_tracker.reset()
        self.reseed_fail_count = 0
        self.tracks_publish_count = 0
        self.single_tracker_target_id = max(0, int(target_id))

    def _seed_single_tracker_from_multitrack_locked(self, track) -> bool:
        """Seed the single-target tracker from a multi-target track.

        Copies box / hist / velocity / state so the single tracker can keep
        coasting independently of the multi-target association.
        """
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
        # Transfer temporal-IFF history from the multi-target track so the
        # locked single target keeps its accumulated enemy/friend verdict.
        track_iff = getattr(track, "iff", None)
        single_iff = getattr(self.single_tracker, "iff", None)
        if track_iff is not None and single_iff is not None:
            single_iff.merge(track_iff)
        return True

    def _single_tracker_output_locked(self):
        """Read the single tracker's current frame output in one shot."""
        st = self.single_tracker
        box = st.current_box_xywh()
        iff = getattr(st, "iff", None)
        iff_cls = int(iff.temporal_cls()) if iff is not None else 0
        iff_conf = float(iff.confidence()) if iff is not None else 0.0
        return (
            st.state,
            box,
            float(st.confidence),
            int(st.lost_frames),
            int(st.last_match_idx),
            bool(st.last_step_hit),
            int(st.missed_streak),
            bool(st.tracking_candidate_pending),
            iff_cls,
            iff_conf,
        )

    def _single_tracker_inputs_locked(
        self,
        detections: List[Detection],
    ) -> Tuple[List[Detection], List[int]]:
        """Return detections visible to the locked single-target tracker.

        ``bound`` mode (default) uses the multi-target track as the identity
        authority: when the multi track matched a detection this frame, only
        that detection is forwarded so the single tracker cannot silently
        drift onto a neighbouring aircraft.

        When the bound multi-track exists but did *not* match this frame
        (pending candidate, coast, or LOST), the single tracker receives an
        empty list and freezes.  The bound track typically recovers within
        1-3 frames, and the single tracker's ``max_missed_tracking`` gives
        ample headroom.  This prevents the single tracker from drifting onto
        a neighbouring target during the brief gap.

        When the bound track is deleted entirely (``track_by_id`` returns
        None), all detections are forwarded so the reseed / auto-select
        mechanism can pick up a new target.
        """
        if self.single_tracker_detection_mode == "all":
            return list(detections), list(range(len(detections)))

        track = self.tracker.track_by_id(int(self.single_tracker_target_id))
        if track is None:
            return list(detections), list(range(len(detections)))
        match_idx = int(getattr(track, "last_match_idx", -1))
        if match_idx < 0 or match_idx >= len(detections):
            return [], []
        return [detections[match_idx]], [match_idx]

    def _debug_trace_locked(
        self,
        frame_idx: int,
        detections: List[Detection],
        input_indices: List[int],
        state_before: TrackerState,
    ) -> None:
        if not self.debug_trace_enable:
            return
        if frame_idx < self.debug_trace_start_frame:
            return
        if self.debug_trace_end_frame >= 0 and frame_idx > self.debug_trace_end_frame:
            return

        def box_text(box) -> str:
            if box is None:
                return "-"
            return "(%.1f,%.1f,%.1f,%.1f)" % tuple(float(v) for v in box)

        track_text = ";".join(
            "id=%d/%s/m=%d/h=%d/miss=%d/b=%s"
            % (
                int(track.id),
                track.state.name,
                int(getattr(track, "last_match_idx", -1)),
                int(getattr(track, "hits", 0)),
                int(getattr(track, "missed_streak", 0)),
                box_text(track.current_box_xywh()),
            )
            for track in self.tracker.tracks
        )
        det_text = ";".join(
            "%d:(%.1f,%.1f,%.1f,%.1f)/c=%.2f"
            % (idx, det.xmin, det.ymin, det.xmax, det.ymax, det.confidence)
            for idx, det in enumerate(detections)
        )
        rospy.loginfo(
            "[AssocTrace] f=%d mode=%s bound=%d in=%s single=%s->%s "
            "sm=%d miss=%d tracks=[%s] det=[%s]",
            frame_idx,
            self.single_tracker_detection_mode,
            int(self.single_tracker_target_id),
            input_indices,
            state_before.name,
            self.single_tracker.state.name,
            int(self.single_tracker.last_match_idx),
            int(self.single_tracker.missed_streak),
            track_text,
            det_text,
        )

    def _try_reseed_single_locked(self) -> Tuple[bool, bool]:
        """Try to initialize the single tracker from the selected id.

        Returns ``(had_intent, seeded)``: *had_intent* is True when an
        operator-selected id was present (> 0); *seeded* is True when the
        single tracker was successfully bound (now TRACKING).
        """
        bound_id = int(self.selected_target_id)
        self.selected_target_id = -1  # consumed either way
        if bound_id <= 0:
            return False, False
        track = self.tracker.track_by_id(bound_id)
        if track is None or track.state != TrackerState.TRACKING:
            return True, False
        if self._is_iff_ours_locked(track):
            rospy.logwarn_throttle(
                2.0,
                "[MultiAssocTracker] operator selected id=%d is ours; rejected",
                bound_id,
            )
            return True, False
        if self._seed_single_tracker_from_multitrack_locked(track):
            self.single_tracker_target_id = bound_id
            rospy.loginfo_throttle(
                2.0,
                "[MultiAssocTracker] single tracker initialized from id=%d",
                bound_id,
            )
            return True, True
        return True, False

    def _update_sky_stats_locked(self, bgr: np.ndarray) -> None:
        """Classify background for each TRACKING track and update sky stats.

        Called once per frame after tracker.step(), before any publishing.
        Only tracks with a box and state == TRACKING are classified — LOST
        / INITIALIZING tracks keep their accumulated stats unchanged.
        """
        if not self.sky_filter_enable:
            return
        tracking_tracks = [
            t for t in self.tracker.tracks
            if t.has_box and t.state == TrackerState.TRACKING
        ]
        if not tracking_tracks:
            return
        boxes = [list(t.current_box_xywh()) for t in tracking_tracks]
        # classify_background expects [x1, y1, x2, y2]
        xyxy_boxes = [
            [b[0], b[1], b[0] + b[2], b[1] + b[3]] for b in boxes
        ]
        labels = classify_background(bgr, xyxy_boxes)
        for track, (label, _density) in zip(tracking_tracks, labels):
            is_sky = label == "sky"
            history = self._sky_stats.setdefault(int(track.id), [])
            history.append(is_sky)
            if len(history) > self.sky_filter_window:
                del history[: len(history) - self.sky_filter_window]

    def _track_is_sky_locked(self, track_id: int) -> bool:
        """Return True if the track has enough history and is mostly ground.

        A track is considered ground (non-sky) when the sky ratio falls below
        ``sky_filter_min_sky_ratio`` AND we have at least a few samples.
        Tracks without enough history are considered sky (not filtered).
        """
        if not self.sky_filter_enable:
            return True  # filter disabled → treat all as sky (pass through)
        history = self._sky_stats.get(int(track_id))
        if not history or len(history) < 3:
            return True  # not enough data yet → don't filter
        sky_ratio = sum(history) / float(len(history))
        return sky_ratio >= self.sky_filter_min_sky_ratio

    def _is_iff_ours_locked(self, track) -> bool:
        """Return True if a track's temporal-IFF verdict is "ours" (我方).
        """
        if not self.iff_enable:
            return False
        min_conf = float(self.iff_ours_reject_min_conf)
        if isinstance(track, dict):
            iff_cls = int(track.get("iff_cls", 0))
            iff_conf = float(track.get("iff_conf", 0.0))
        else:
            iff_cls, iff_conf = track.iff.vote()
        # 稳定且判定为 ours → 排除
        return iff_conf >= min_conf and iff_cls == CLS_OURS

    def _select_primary_track_locked(self, image_center=(0.0, 0.0)):
        """Pick the TRACKING multi-target track closest to image center.

        Returns the track whose box center is nearest to *image_center*, or
        None when no TRACKING candidate exists.  Tracks whose temporal-IFF
        verdict is "ours" (我方) are excluded so the system never locks onto
        a friendly.
        """
        candidates = [
            track
            for track in self.tracker.tracks
            if track.has_box and track.state == TrackerState.TRACKING
            and self._track_is_sky_locked(track.id)
            and not self._is_iff_ours_locked(track)
        ]
        if not candidates:
            return None
        cx0, cy0 = float(image_center[0]), float(image_center[1])

        def _dist(t):
            box = t.current_box_xywh()
            if box is None:
                return float("inf")
            bx = float(box[0]) + 0.5 * float(box[2])
            by = float(box[1]) + 0.5 * float(box[3])
            return (bx - cx0) ** 2 + (by - cy0) ** 2

        return min(candidates, key=_dist)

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

    def _process_frame(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
    ) -> None:
        height, width = bgr.shape[:2]
        image_center = (width * 0.5, height * 0.5)

        with self.tracker_lock:
            # 1) Multi-target association always runs.
            self.tracker.step(bgr, detections, image_center=image_center)

            # 1b) Update sky/ground background stats for TRACKING tracks.
            self._update_sky_stats_locked(bgr)

            # 2) If the single tracker has no target yet (INITIALIZING), try to
            #    initialize it from the operator-selected id. The multi-target
            #    tracker already stepped this frame, so on success the seeded
            #    box/state is current and no step is needed. Otherwise (TRACKING
            #    or LOST) step the single tracker normally.
            if self.single_tracker.state == TrackerState.INITIALIZING:
                had_intent, seeded = self._try_reseed_single_locked()
                if not seeded and self.auto_select_target and (
                    self.reseed_fail_count >= self.auto_select_fail_frames
                    or self.tracks_publish_count >= self.auto_select_tracks_frames
                ):
                    primary = self._select_primary_track_locked(image_center)
                    if primary is not None and self._seed_single_tracker_from_multitrack_locked(primary):
                        self.single_tracker_target_id = int(primary.id)
                        seeded = True
                        rospy.loginfo_throttle(
                            2.0,
                            "[MultiAssocTracker] auto-selected target id=%d",
                            int(primary.id),
                        )
                if had_intent and not seeded:
                    self.reseed_fail_count += 1
            else:
                state_before = self.single_tracker.state
                tracking_detections, index_map = self._single_tracker_inputs_locked(
                    detections
                )
                self.single_tracker.step(bgr, tracking_detections, image_center)
                if 0 <= self.single_tracker.last_match_idx < len(index_map):
                    self.single_tracker.last_match_idx = index_map[
                        self.single_tracker.last_match_idx
                    ]
                else:
                    self.single_tracker.last_match_idx = -1
                self._debug_trace_locked(
                    int(getattr(self.tracker, "frame_idx", 0)),
                    detections,
                    index_map,
                    state_before,
                )
                self.reseed_fail_count = 0
                self.tracks_publish_count = 0
                
                # ── 时序 IFF self-check ──
                if self.iff_enable and self._is_iff_ours_locked(self.single_tracker):
                    rospy.logwarn_throttle(
                        2.0,
                        "[MultiAssocTracker] single tracker locked onto ours (id=%d); resetting",
                        int(self.single_tracker_target_id),
                    )
                    self._reset_single_tracker_locked()

            (
                primary_state, primary_box, primary_conf, lost_frames,
                primary_match_idx, primary_last_step_hit,
                primary_missed_streak, primary_switch_pending,
                primary_iff_cls, primary_iff_conf,
            ) = self._single_tracker_output_locked()
            # If the single tracker fell back to INITIALIZING on its own (LOST
            # timeout -> reset() inside step()), clear the stale bound id so we
            # do not publish an id that is no longer being tracked.
            if primary_state == TrackerState.INITIALIZING:
                self.single_tracker_target_id = 0
            primary_id = int(self.single_tracker_target_id)

            snapshot: Optional[List[Dict[str, object]]] = None
            # Only need the multi-target snapshot when there is no single
            # target to display; it feeds the tracks topic and result image.
            if primary_box is None:
                snapshot = self.tracker.snapshot(selected_track_id=primary_id)

        output_box = self._box_for_output(primary_box, primary_state, lost_frames)
        measurement_valid = tracking_measurement_is_valid(
            primary_state,
            primary_last_step_hit,
            primary_missed_streak,
            self.target_error_miss_stop_frames,
            primary_switch_pending,
        )
        self._publish_tracking_rect(
            output_box,
            primary_conf,
            primary_state,
            (width, height),
            measurement_valid,
        )
        if primary_state == TrackerState.INITIALIZING:
            self._publish_tracks(snapshot, (width, height))
            self.tracks_publish_count += 1

        if primary_state == TrackerState.TRACKING and primary_box is not None:
            self._publish_target_error(
                primary_box,
                (width, height),
                lost=0 if measurement_valid else 1,
            )
        elif primary_state == TrackerState.INITIALIZING and primary_box is not None:
            self._publish_target_error(primary_box, (width, height), lost=2)
        else:
            self._publish_target_error(primary_box, (width, height), lost=1)

        if primary_box is not None:
            self._publish_single_result_image(
                bgr,
                detections,
                output_box,
                primary_state,
                primary_match_idx,
                primary_id,
                iff_cls=primary_iff_cls,
                iff_conf=primary_iff_conf,
            )
        else:
            self._publish_result_image(bgr, detections, snapshot, primary_id, primary_match_idx)

        self.frame_count += 1
        now = time.time()
        if now - self.last_stat_time >= 2.0:
            _vi = np.array(self._infer_times) if self._infer_times else np.array([0.0])
            _vp = np.array(self._proc_times) if self._proc_times else np.array([0.0])
            _vd = np.array(self._decode_times) if self._decode_times else np.array([0.0])
            # Processing FPS: based on total compute time (decode + infer + process),
            # excluding any time spent waiting for the next image to arrive.
            _compute_total_ms = float(_vd.sum()) + float(_vi.sum()) + float(_vp.sum())
            proc_fps = (len(_vp) / (_compute_total_ms / 1000.0)) if _compute_total_ms > 0 else 0.0
            wall_fps = self.frame_count / max(1e-6, now - self.last_stat_time)
            total, tracking, initializing, lost = self.tracker.counts()
            rospy.loginfo(
                "[MultiAssocTracker] tracks=%d tracking=%d init=%d lost=%d primary=%d state=%s det=%d "
                "proc_fps=%.1f wall_fps=%.1f crop=%d | "
                "decode avg=%.1f p99=%.1f | infer avg=%.1f p99=%.1f | proc avg=%.1f p99=%.1f | n=%d",
                total, tracking, initializing, lost,
                primary_id, primary_state.name, len(detections),
                proc_fps, wall_fps,
                self._crop_detection_frames,
                _vd.mean(), np.percentile(_vd, 99),
                _vi.mean(), np.percentile(_vi, 99),
                _vp.mean(), np.percentile(_vp, 99), len(_vi),
            )
            self._infer_times = []
            self._proc_times = []
            self._decode_times = []
            self._crop_detection_frames = 0
            self.frame_count = 0
            self.last_stat_time = now

    def _single_tracker_crop(
        self, bgr: np.ndarray
    ) -> Tuple[Optional[np.ndarray], Optional[Tuple[int, int]]]:
        if not self.single_tracker_crop_detection_enable or not self.crop_weights:
            return None, None

        with self.tracker_lock:
            if self.single_tracker.state != TrackerState.TRACKING:
                return None, None
            box = self.single_tracker.current_box_xywh()

        if box is None:
            return None, None
        height, width = bgr.shape[:2]
        crop_h = min(self.single_tracker_crop_h, height)
        crop_w = min(self.single_tracker_crop_w, width)
        center_x = float(box[0]) + 0.5 * float(box[2])
        center_y = float(box[1]) + 0.5 * float(box[3])
        x1 = int(round(center_x - crop_w * 0.5))
        y1 = int(round(center_y - crop_h * 0.5))
        x1 = min(max(x1, 0), width - crop_w)
        y1 = min(max(y1, 0), height - crop_h)
        if not np.isfinite([x1, y1, center_x, center_y]).all():
            return None, None
        return bgr[y1 : y1 + crop_h, x1 : x1 + crop_w], (x1, y1)

    @staticmethod
    def _offset_detections(
        det: np.ndarray,
        offset: Tuple[int, int],
        image_hw: Tuple[int, int],
    ) -> np.ndarray:
        if det.size == 0:
            return det
        det = det.copy()
        height, width = image_hw
        det[:, 0] = np.clip(det[:, 0] + offset[0], 0, width)
        det[:, 1] = np.clip(det[:, 1] + offset[1], 0, height)
        det[:, 2] = np.clip(det[:, 2] + offset[0], 0, width)
        det[:, 3] = np.clip(det[:, 3] + offset[1], 0, height)
        return det

    def _publish_tracking_rect(
        self,
        box: Optional[Tuple[float, float, float, float]],
        conf: float,
        state: TrackerState,
        img_wh: Optional[Tuple[int, int]],
        measurement_valid: Optional[bool] = None,
    ) -> None:
        # Protocol aligned with fused_assoc_tracker_node: data layout is
        #   [x, y, w, h, conf, state, img_w, img_h, measurement_valid]
        # so camera_manager (which reads data[8] as measurement_valid) gets the
        # correct control-validity flag, not the target id.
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

    def _clamp_target_error(self, msg: Quaternion) -> None:
        """Per-axis magnitude cap; when either axis exceeds its limit, both axes
        are scaled by the same (smaller) ratio so the direction is preserved.

        target_error_clamp_x/y are the X/Y limits in the virtual target-error
        coordinate frame. 0 disables that axis.  Only the axis that exceeds its
        limit drives the scale, but the scale is applied to both axes (min-scale
        same-scale), so the vector direction never changes.
        """
        ex = float(msg.x)
        ey = float(msg.y)
        ax = float(msg.x)
        ay = float(msg.y)
        scale = 1.0
        if self.target_error_clamp_x > 0.0 and abs(ex) > self.target_error_clamp_x:
            scale = min(scale, self.target_error_clamp_x / abs(ex))
        if self.target_error_clamp_y > 0.0 and abs(ey) > self.target_error_clamp_y:
            scale = min(scale, self.target_error_clamp_y / abs(ey))
        if scale >= 1.0:
            return
        msg.x = float(ex * scale)
        msg.y = float(ey * scale)

    def _publish_tracks(
        self,
        snapshot: List[Dict[str, object]],
        img_wh: Optional[Tuple[int, int]] = None,
    ) -> None:
        if self.sky_filter_enable:
            snapshot = [
                item for item in snapshot
                if self._track_is_sky_locked(int(item["id"]))
            ]
        if self.iff_enable:
            snapshot = [
                item for item in snapshot
                if not self._is_iff_ours_locked(item)
            ]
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
        self._clamp_target_error(msg)
        self.pub_error.publish(msg)

    def _publish_state(self) -> None:
        if self.pub_state is not None:
            self.pub_state.publish(Bool(data=bool(self.enabled)))

    def _publish_video_recording_state(self) -> None:
        if self.pub_video_recording_state is not None:
            self.pub_video_recording_state.publish(Bool(data=self.video_writer is not None))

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
        iff_cls: int = 0,
        iff_conf: float = 0.0,
    ) -> None:
        if not self._has_result_output():
            return
        self._submit_result_task(
            ("single_tracking", bgr, detections, box, state, match_idx,
             target_id, iff_cls, iff_conf)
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
                if self.result_image_jpeg:
                    ok, enc = cv2.imencode(".jpg", output_img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        msg = CompressedImage(format="jpeg", data=enc.tobytes())
                        self.pub_result.publish(msg)
                        output_written = True
                else:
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
            _, bgr, detections, box, state, match_idx, _target_id, iff_cls, iff_conf = task
            img = bgr.copy()
            for idx, det in enumerate(detections):
                color = _iff_color(det.cls)
                thickness = 2
                if idx == match_idx and state == TrackerState.TRACKING:
                    color = (0, 200, 255)
                    thickness = 3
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
                label = state.name
                if iff_conf > 0.0:
                    label = "%s %s" % (state.name, _iff_label(iff_cls, iff_conf))
                cv2.putText(
                    img,
                    label,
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
                color = _iff_color(det.cls)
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
                    _iff_color(det.cls),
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
