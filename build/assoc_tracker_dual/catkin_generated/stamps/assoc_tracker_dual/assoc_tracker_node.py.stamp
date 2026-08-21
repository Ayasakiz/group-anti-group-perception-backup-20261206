#!/usr/bin/env python3
"""AssocTracker 的 ROS 节点封装 / ROS node wrapping AssocTracker.

接口设计
--------
接口字段与老的 ``kcf_csrt_track_dual::cpp_tracker_node_dual`` **完全对齐**，这样
上游 ``camera_manager.py`` 切换到本节点时一行代码都不用改。话题全部使用私有
命名空间（"~xxx"），对应 launch 里按 group ns 分区的模式（tracker_short /
tracker_long）。

    订阅 Subscribed:
      ~input_image_topic      sensor_msgs/Image           原图 BGR
      ~detections_topic       detection_msgs/BoundingBoxes  YOLO 输出
      ~enable                 std_msgs/Bool               上层开关（latched）

    发布 Published:
      ~tracking_rect          std_msgs/Float32MultiArray
                                  [x, y, w, h, conf, state] 共 6 个 float
                                  state: 0=INIT, 1=TRACKING, 2=LOST
      ~target_error_internal  geometry_msgs/Quaternion
                                  目标中心相对画面中心的像素误差，
                                  按 ``target_error_width/height`` 缩放到
                                  1920x1080 的虚拟分辨率（对齐 CSRT 节点行为）
      ~assoc_tracker/result   sensor_msgs/Image
                                  带标注的调试图（只有 publish_result_image=True
                                  且真的有订阅者时才实际编码）

关键时序约束
------------
YOLO 的检测和相机原图 **不在同一条回调链**上：
  * 图像以高频进来，存到 ringbuffer（按时间戳，容量 ``image_buffer_frames``）；
  * 每来一帧 YOLO 检测，才去 ringbuffer 里按 ``stamp`` 找最接近的帧，
    对那一帧跑一次 tracker.step()。
这样 tracker 以"检测帧率"推进（通常 10~30 Hz），不会被相机的 60 Hz 带着空转。
"""

from __future__ import annotations

import os
import sys
import threading
import time
from collections import deque
from typing import Deque, List, Optional, Tuple

import cv2
import numpy as np

import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Quaternion
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Float32MultiArray

try:
    from detection_msgs.msg import BoundingBoxes
except ImportError as exc:  # pragma: no cover
    rospy.logerr("Failed to import detection_msgs: %s" % exc)
    raise

# [新增] 导入刚才写的异步视频录制工具
try:
    _HERE = os.path.dirname(os.path.abspath(__file__))
    if _HERE not in sys.path:
        sys.path.insert(0, _HERE)
    from tools import AsyncVideoWriter, Logger, Counter
except ImportError:
    rospy.logwarn("[AssocTracker] kcf_tools.py not found! Video recording and logging will be disabled.")
    AsyncVideoWriter = None
    Logger = None
    Counter = None

# Allow running from the source tree without installing.
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_topics import DEFAULT_TOPICS
from target_error_frame_lock import TargetErrorFrameLocker
from assoc_tracker_core import (
    AssocParams,
    AssocTracker,
    Detection,
    TrackerState,
)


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
                "[AssocTracker] H264 RTP write failed for %s: %s",
                self.name,
                exc,
            )
            self.close()
            return False

        self.frames_streamed += 1
        self._advance_schedule(now)
        self._update_actual_fps(now)
        if self.frames_streamed % max(int(round(self.fps)), 1) == 0:
            rospy.loginfo_throttle(
                5.0,
                "[AssocTracker] H264 RTP %s streamed %d frames, fps=%.1f, size=%dx%d, encoder=%s",
                self.name,
                self.frames_streamed,
                self.actual_fps,
                width,
                height,
                self.writer_encoder or "unknown",
            )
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
                    "[AssocTracker] H264 RTP %s opened with %s -> udp://%s:%d",
                    self.name,
                    encoder,
                    self.target_host,
                    self.target_port,
                )
                rospy.loginfo("[AssocTracker] H264 RTP pipeline: %s", pipeline)
                return True
            writer.release()
            rospy.logwarn(
                "[AssocTracker] H264 RTP %s failed to open pipeline with %s",
                self.name,
                encoder,
            )

        rospy.logerr_throttle(
            5.0,
            "[AssocTracker] H264 RTP %s has no usable encoder pipeline",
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


class AssocTrackerNode:
    """主节点类；一次实例化对应一个 tracker（短焦或长焦各起一个）。"""

    def __init__(self) -> None:
        topics = DEFAULT_TOPICS
        # ---------------- ROS 接口参数 / ROS interface params ----------------
        # 话题名一律用私有命名空间，真实话题由 launch 里的 group ns 拼出。
        self.input_image_topic = rospy.get_param("~input_image_topic", topics.short.image_raw)
        self.detections_topic = rospy.get_param("~detections_topic", topics.short.detections)
        self.error_topic = rospy.get_param(
            "~error_topic", topics.short.local_target_error_internal
        )
        self.enable_topic = rospy.get_param("~enable_topic", topics.short.local_enable)
        # 是否开机默认就开启（False 时要等外部发 enable=True 才开始跟踪）。
        self.initial_enable = rospy.get_param("~initial_enable", True)
        self.state_topic = rospy.get_param("~state_topic", "")
        self.detection_state_topic = rospy.get_param(
            "~detection_state_topic", topics.control.detection_state
        )
        self.video_recording_enable_topic = rospy.get_param(
            "~video_recording_enable_topic", topics.control.video_recording_enable
        )
        self.video_recording_state_topic = rospy.get_param(
            "~video_recording_state_topic", topics.control.video_recording_state
        )
        self.initial_detection_enable = rospy.get_param("~initial_detection_enable", True)
        self.video_fps = float(rospy.get_param("~video_fps", 60.0))
        camera_type_param = int(rospy.get_param("~camera_type", -1))
        if camera_type_param in (0, 1):
            self.camera_type = float(camera_type_param)
        else:
            topic_for_infer = self.input_image_topic.lower()
            if "camera1" in topic_for_infer or "tele" in topic_for_infer or "long" in topic_for_infer:
                self.camera_type = 1.0
            else:
                self.camera_type = 0.0

        self.cam_tag = "long" if self.camera_type == 1.0 else "short"

        # 调试图发布开关；即使开了，也只在有订阅者时才真的走 imgmsg 编码。
        self.publish_result_image = rospy.get_param("~publish_result_image", True)
        self.result_image_topic = rospy.get_param(
            "~result_image_topic", topics.short.local_result_image
        )
        self.result_image_async = self._as_bool(rospy.get_param("~result_image_async", True))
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
                "~result_stream_port", 5601 if self.cam_tag == "long" else 5600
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
                "[AssocTracker] H264 RTP streaming requires async result output; forcing result_image_async=true"
            )
            self.result_image_async = True

        # 目标误差映射到的虚拟分辨率——保持和 kcf_csrt_track_dual 对齐。
        # 这样不管相机实际多大（1920x1080 / 960x528 / 3840x2160），下游 PID 里
        # 的 Kp/Ki/Kd 都不用跟着相机改。
        self.target_error_w = float(rospy.get_param("~target_error_width", 1920.0))
        self.target_error_h = float(rospy.get_param("~target_error_height", 1080.0))
        self.target_error_frame_locker = TargetErrorFrameLocker.from_ros_params(
            rospy,
            log_func=rospy.loginfo,
            log_label="[AssocTracker] Target error",
        )
        # LOST 后只短暂显示旧框；内部 tracker 仍可继续用 max_lost_frames 尝试回钩。
        # lost_box_keep_frames=-1 可恢复整个 LOST 阶段都显示旧框，0 表示立刻隐藏。
        self.publish_lost_box = bool(rospy.get_param("~publish_lost_box", True))
        self.lost_box_keep_frames = int(rospy.get_param("~lost_box_keep_frames", 6))

        # 图像 ringbuffer 容量 + 图像-检测时间戳匹配容差。
        # 容差太小会经常 fallback 到"最新帧"；太大会让 tracker 用到已经过期的图。
        self.max_image_buffer = int(rospy.get_param("~image_buffer_frames", 10))
        self.match_stamp_tol_sec = float(rospy.get_param("~match_stamp_tol_sec", 0.2))
        # 外部 YOLO 若在无目标时不发布空检测消息，检测回调就不会触发，旧框也不会
        # 累计 miss。默认 0.0 关闭，保持原行为；设为 >0 时由图像回调定期送空检测。
        self.no_detection_step_timeout_sec = float(
            rospy.get_param("~no_detection_step_timeout_sec", 0.0)
        )
        self.enable_timing_stats = self._as_bool(
            rospy.get_param("~enable_timing_stats", False)
        )
        self.timing_log_interval = max(1, int(rospy.get_param("~timing_log_interval", 30)))
        self.timing_count = 0
        self.timing_sums_ms = {
            "tracker": 0.0,
            "publish": 0.0,
            "total": 0.0,
            "image_delay": 0.0,
        }

        # ---------------- 算法参数 / algorithm params ----------------
        # 从 AssocParams 的默认值开始，逐项用 rosparam 覆盖。
        # 字段名与 AssocParams 的 dataclass 字段名严格一致；这样在 launch 里
        # 改参数 == 在离线 test_video.py 里改参数，不会出现"改了一个忘了同步
        # 另一个"的踩坑。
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
        # 新增：滑动窗口初始化判据。
        # init_required_hits=0 时关闭滑窗，回退到老的"连续命中"逻辑（向后兼容）。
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
        p.init_strategy = str(rospy.get_param("~init_strategy", p.init_strategy))
        p.init_conf_threshold = float(rospy.get_param("~init_conf_threshold", p.init_conf_threshold))
        p.init_candidate_max_missed = int(
            rospy.get_param("~init_candidate_max_missed", p.init_candidate_max_missed)
        )
        p.use_velocity = self._as_bool(rospy.get_param("~use_velocity", p.use_velocity))
        p.velocity_lr = float(rospy.get_param("~velocity_lr", p.velocity_lr))

        self.params = p
        self.tracker = AssocTracker(p)
        # tracker 的 step() 本身很快（<1ms），但图像回调和检测回调是两条独立
        # 的 ROS 线程，tracker 内部状态必须串行访问。
        self.tracker_lock = threading.Lock()

        # ---------------- 运行期状态 / runtime state ----------------
        self.bridge = CvBridge()
        self.enabled = bool(self.initial_enable)
        self.detection_enabled = bool(self.initial_detection_enable)

        # 图像环形缓冲：保留最近 N 帧 (stamp_sec, bgr) 供检测回调按时间戳取帧。
        self.image_buffer: Deque[Tuple[float, np.ndarray]] = deque(maxlen=self.max_image_buffer)
        self.image_lock = threading.Lock()
        self.image_size: Optional[Tuple[int, int]] = None   # (w, h)

        # FPS 统计：每 2 秒打一条 log，避免刷屏。
        self.frame_count = 0
        self.last_stat_time = time.time()
        self.last_log_time = 0.0
        self.last_detection_step_wall = 0.0

        # ---------------- 发布者 / publishers ----------------
        # queue_size 给得稍大一点（10），防止下游 camera_manager 忙时漏包。
        self.pub_box = rospy.Publisher("tracking_rect", Float32MultiArray, queue_size=10)
        self.pub_error = rospy.Publisher(self.error_topic, Quaternion, queue_size=10)
        self.pub_state = None
        if self.state_topic:
            self.pub_state = rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
        self.pub_video_recording_state = rospy.Publisher(
            self.video_recording_state_topic, Bool, queue_size=1, latch=True
        )
        self.pub_result = None
        if self.publish_result_image:
            # 调试图带宽大，queue_size=2 就够，避免堆积。
            self.pub_result = rospy.Publisher(self.result_image_topic, Image, queue_size=2)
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
                "[AssocTracker] H264 RTP %s enabled -> udp://%s:%d fps=%.1f bitrate=%dkbps",
                self.cam_tag,
                self.result_stream_host,
                self.result_stream_port,
                self.result_stream_fps,
                self.result_stream_bitrate_kbps,
            )

        # 结果图异步发布 mailbox：跟 C++ 版本一样，只保留最新一帧，避免编码/发布阻塞主路径。
        self.result_publish_thread = None
        self.result_publish_cv = threading.Condition()
        self.pending_result_task = None
        self.stop_result_publish_thread = False
        if (self.pub_result is not None or self.result_streamer is not None) and self.result_image_async:
            self.result_publish_thread = threading.Thread(
                target=self._result_publish_loop,
                name="assoc_result_pub_%s" % self.cam_tag,
                daemon=True,
            )
            self.result_publish_thread.start()

        # ---------------- 订阅者 / subscribers ----------------
        # 图像订阅：buff_size=16MB，避免大图时 ROS 底层队列爆掉丢帧；
        # queue_size=1，只保留最新一帧（老帧滞后了也没意义）。
        rospy.Subscriber(
            self.input_image_topic, Image, self._cb_image,
            queue_size=1, buff_size=2 ** 24,
        )
        # 检测队列稍深（5），让 tracker 即使一瞬间跟不上也不会立刻丢检测。
        rospy.Subscriber(
            self.detections_topic, BoundingBoxes, self._cb_detections,
            queue_size=5,
        )
        rospy.Subscriber(
            self.enable_topic, Bool, self._cb_enable, queue_size=1,
        )
        rospy.Subscriber(
            self.detection_state_topic, Bool, self._cb_detection_state, queue_size=1,
        )

        # ---------------- [新增] 工具类初始化：日志、计数器、视频录制 ----------------
        self.frame_logger = None
        if Logger is not None:
            self.frame_logger = Logger(f"/home/ubuntu/catkin_ws/tmp/logger_{self.cam_tag}")
            rospy.loginfo("[AssocTracker] Frame logger: ENABLED -> %s", self.frame_logger.log_path)
            
        # [修改] 专门用于统计跟踪节点实际运行帧率（检测驱动）的计数器
        self.fps_counter = Counter() if Counter is not None else None
        self.last_track_time = 0.0  # 用于计算两帧之间的时间间隔

        # 打印状态信息的定时器
        self.frame_count = 0
        self.last_stat_time = time.time()


        self.video_writer = None
        self.video_path_prefix = f"/home/ubuntu/catkin_ws/tmp/video_{self.cam_tag}"
        if rospy.get_param("~enable_video_recording", False) and AsyncVideoWriter is not None:
            self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)
            rospy.loginfo("[AssocTracker] Video recorder: ENABLED -> %s (%.1f fps)", 
                          self.video_writer.get_output_path(), self.video_fps)

        rospy.Subscriber(self.video_recording_enable_topic, Bool, self._cb_record_enable, queue_size=1)
        rospy.Subscriber("~enable_record", Bool, self._cb_record_enable, queue_size=1)
        
        rospy.on_shutdown(self._on_shutdown)
        self._publish_video_recording_state()

        rospy.loginfo(
            "[AssocTracker] ready. image=%s det=%s err=%s enable=%s (initial=%s) camera_type=%.0f result_async=%s result_size=%sx%s",
            self.input_image_topic, self.detections_topic,
            self.error_topic, self.enable_topic, self.enabled, self.camera_type,
            self.result_image_async,
            self.result_image_width if self.result_image_width > 0 else "orig",
            self.result_image_height if self.result_image_height > 0 else "orig",
        )
        if self.target_error_frame_locker.enabled:
            rospy.loginfo(
                "[AssocTracker] Target error frame lock enabled: %s",
                self.target_error_frame_locker.config_summary(),
            )
        self._publish_state()

    @staticmethod
    def _as_bool(value) -> bool:
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    # ---------------------------------------------------------------- 回调
    # 三个回调各跑在 ROS 自己的线程上：图像线程、检测线程、enable 线程。
    # 所有对 tracker 的访问都通过 tracker_lock 串行化。

    def _cb_enable(self, msg: Bool) -> None:
        """上层开关回调。关闭时立刻 reset tracker，防止下次启用时带着陈旧状态。"""
        was_enabled = self.enabled
        self.enabled = bool(msg.data)
        if self.enabled != was_enabled:
            rospy.loginfo("[AssocTracker] enable -> %s", self.enabled)
            self._publish_state()
        if not self.enabled:
            self.target_error_frame_locker.reset()
            with self.tracker_lock:
                self.tracker.reset()
            self._publish_tracking_rect(None, 0.0, TrackerState.INITIALIZING)

    def _cb_detection_state(self, msg: Bool) -> None:
        self.detection_enabled = bool(msg.data)

    def _publish_video_recording_state(self) -> None:
        self.pub_video_recording_state.publish(Bool(data=self.video_writer is not None))

    # [新增] 视频录制动态开关回调
    def _cb_record_enable(self, msg: Bool) -> None:
        turn_on = bool(msg.data)
        if turn_on and self.video_writer is None:
            if AsyncVideoWriter is None:
                rospy.logerr("[AssocTracker] AsyncVideoWriter not available (missing tools.py).")
                self._publish_video_recording_state()
                return
            self.video_writer = AsyncVideoWriter(self.video_path_prefix, self.video_fps)
            rospy.loginfo(">>> Video recording STARTED. Saving to: %s <<<", self.video_writer.get_output_path())
            
        elif not turn_on and self.video_writer is not None:
            writer = self.video_writer
            self.video_writer = None
            saved_path = writer.get_output_path()
            writer.release()
            rospy.loginfo("<<< Video recording STOPPED. File saved: %s <<<", saved_path)
        self._publish_video_recording_state()

    # [新增] 节点关闭时安全释放录制器和日志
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
        if self.frame_logger is not None:
            self.frame_logger.close()

    def _cb_image(self, msg: Image) -> None:
        """图像回调：只做 cv_bridge 解码 + 入 ringbuffer，不触发 tracker。

        这样做的好处：图像线程从不阻塞在 tracker 上，tracker 完全由检测回调
        驱动。即便 YOLO 暂时掉帧，图像 buffer 里依然有最新帧可用。
        """
        need_passthrough = (
            not self.enabled
            and not self.detection_enabled
            and self._has_result_output()
        )
        if not self.enabled and not self.detection_enabled and not need_passthrough:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # cv_bridge 异常
            rospy.logwarn_throttle(5.0, "[AssocTracker] cv_bridge failed: %s" % exc)
            return
        stamp = msg.header.stamp.to_sec() if msg.header.stamp else rospy.Time.now().to_sec()
        with self.image_lock:
            self.image_buffer.append((stamp, bgr))
            self.image_size = (bgr.shape[1], bgr.shape[0])
        if need_passthrough:
            self._publish_passthrough_image(bgr)
        
        # [新增] 异步视频录制：压入原始帧（使用 .copy() 确保线程安全）
        writer = self.video_writer
        if writer is not None:
            writer.push(bgr.copy())

        self._maybe_step_without_detection(bgr, stamp)

    def _cb_detections(self, msg: BoundingBoxes) -> None:
        """检测回调：真正的"推进一帧"入口。

        流程：
          1. 用检测消息里的 ``image_header.stamp`` 去 buffer 里找对应原图；
          2. 把 BoundingBoxes 转成 AssocTracker 认识的 ``Detection`` 列表；
          3. 调 ``_process_frame`` 跑一步 tracker、发结果。
        """
        # 记录当前系统时间，用于计算延迟
        system_now = rospy.Time.now().to_sec()

        # 优先用 image_header（yolov5_ros 填进去的原图时间戳），拿不到再退而
        # 求其次用 header.stamp 或 now()。
        det_stamp = msg.image_header.stamp.to_sec() if msg.image_header.stamp else \
            (msg.header.stamp.to_sec() if msg.header.stamp else rospy.Time.now().to_sec())

        frame = self._find_image_for_stamp(det_stamp)
        if frame is None:
            rospy.logwarn_throttle(
                2.0,
                "[AssocTracker] no image matched detection stamp %.3f" % det_stamp,
            )
            return

        if not self.enabled:
            if self.detection_enabled:
                detections = self._convert_detections(msg, frame.shape[:2])
                self._publish_detection_overlay_image(frame, detections)
            return

        detections = self._convert_detections(msg, frame.shape[:2])
        self._process_frame(frame, detections, det_stamp, system_now)
        self.last_detection_step_wall = time.time()

    # ----------------------------------------------------------- 处理内核

    def _maybe_step_without_detection(self, bgr: np.ndarray, stamp: float) -> None:
        """Optionally advance tracker when external YOLO stops publishing empty messages."""
        timeout = self.no_detection_step_timeout_sec
        if timeout <= 0.0 or not self.enabled:
            return
        now = time.time()
        if self.last_detection_step_wall > 0.0 and now - self.last_detection_step_wall < timeout:
            return
        self.last_detection_step_wall = now
        self._process_frame(bgr, [], stamp, rospy.Time.now().to_sec())

    def _find_image_for_stamp(self, stamp: float) -> Optional[np.ndarray]:
        """按时间戳在图像 ringbuffer 里挑最接近的一帧，返回拷贝。"""
        with self.image_lock:
            if not self.image_buffer:
                return None
            # 线性扫描；buffer 通常只有 10 帧，开销忽略不计。
            best: Optional[Tuple[float, np.ndarray]] = None
            best_dt = float("inf")
            for s, img in self.image_buffer:
                dt = abs(s - stamp)
                if dt < best_dt:
                    best_dt = dt
                    best = (s, img)
            if best is None:
                return None
            if best_dt > self.match_stamp_tol_sec:
                # 容差都超了说明图像/检测时钟不一致（或者 buffer 被挤掉了对应
                # 的那一帧）——退而求其次用最新帧，至少保证 tracker 不停摆。
                best = self.image_buffer[-1]
            # 必须 copy：buffer 里的数组可能被下一次图像回调覆写。
            return best[1].copy()

    def _convert_detections(
        self,
        msg: BoundingBoxes,
        img_hw: Tuple[int, int],
    ) -> List[Detection]:
        """把 ROS BoundingBoxes 转成 AssocTracker 用的 Detection。

        附带做两件事：
          1. 把坐标裁回图像范围（YOLO 偶尔会吐出越界框）；
          2. 过滤掉 <2 像素的退化小框（直方图算不出来，tracker 会拒）。
        """
        H, W = img_hw
        out: List[Detection] = []
        for b in msg.bounding_boxes:
            xmin = max(0.0, float(b.xmin))
            ymin = max(0.0, float(b.ymin))
            xmax = min(float(W), float(b.xmax))
            ymax = min(float(H), float(b.ymax))
            if xmax - xmin < 2.0 or ymax - ymin < 2.0:
                continue
            out.append(Detection(
                xmin=xmin, ymin=ymin, xmax=xmax, ymax=ymax,
                confidence=float(b.probability), cls=0,
            ))
        return out

    def _process_frame(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        stamp: float,
        system_now: float
    ) -> None:
        """推进一帧：调 tracker.step() + 发布所有下游话题。"""

        total_t0 = time.perf_counter()

        H, W = bgr.shape[:2]
        image_center = (W * 0.5, H * 0.5)

        # tracker 内部有状态；串行访问。step 本身 <1ms，锁几乎不争抢。
        tracker_t0 = time.perf_counter()
        with self.tracker_lock:
            state, box, conf = self.tracker.step(bgr, detections, image_center)
            match_idx = self.tracker.last_match_idx
            lost_frames = self.tracker.lost_frames
        tracker_ms = (time.perf_counter() - tracker_t0) * 1000.0

        publish_t0 = time.perf_counter()
        # tracking_rect：无论什么状态都发（下游靠 state 字段判断有效性）。
        output_box = self._box_for_output(box, state, lost_frames)
        self._publish_tracking_rect(output_box, conf, state, (W, H))

        # target_error：只在 TRACKING 且有框时发；INIT/LOST 时不发，避免
        # 云台 PID 被 LOST 时的外推框带跑。
        if state == TrackerState.TRACKING and box is not None:
            self._publish_target_error(box, (W, H), 0)
        else:
            self._publish_target_error(box, (W, H), 1)

        # 调试图/H264：按实际输出需求决定是否渲染（昂贵）。
        self._publish_result_image(bgr, detections, output_box, state, match_idx)
        publish_ms = (time.perf_counter() - publish_t0) * 1000.0

        total_ms = (time.perf_counter() - total_t0) * 1000.0
        img_delay_ms = (system_now - stamp) * 1000.0 
        self._record_timing(
            tracker=tracker_ms,
            publish=publish_ms,
            total=total_ms,
            image_delay=img_delay_ms,
        )

        # [指标 C] 真实跟踪帧率计算 (基于两次调用间隔)
        if self.fps_counter is not None:
            if self.last_track_time > 0.0:
                interval_ms = (total_t0 - self.last_track_time) * 1000.0
                if interval_ms > 1.0:
                    self.fps_counter.push(interval_ms)
            self.last_track_time = total_t0

            # 防止除以 0
            cur_fps = 1000.0 / self.fps_counter.latest if self.fps_counter.latest > 0 else 0.0
            avg_fps = 1000.0 / self.fps_counter.average if self.fps_counter.average > 0 else 0.0

            # 3. 写入文件日志 (格式: 帧号, 算法耗时ms, 图像延迟ms, 瞬时FPS, 平均FPS, 当前状态)
            if self.frame_logger is not None:
                self.frame_logger.logf(
                    "%d,%.2f,%.2f,%.1f,%.1f,%s",
                    self.fps_counter.count,
                    tracker_ms,
                    img_delay_ms,
                    cur_fps,
                    avg_fps,
                    state.name,
                )

        # 每 2 秒打一条 FPS + 状态摘要。
        self.frame_count += 1
        now = time.time()
        if now - self.last_stat_time >= 2.0:
            fps = self.frame_count / (now - self.last_stat_time)
            # rospy.loginfo_throttle(
            #     2.0,
            #     "[AssocTracker] state=%s det=%d fps=%.1f",
            #     state.name, len(detections), fps,
            # )
            self.frame_count = 0
            self.last_stat_time = now

    # --------------------------------------------------------------- 发布实现

    def _record_timing(self, **timings_ms) -> None:
        if not self.enable_timing_stats:
            return
        self.timing_count += 1
        for key, value in timings_ms.items():
            if key in self.timing_sums_ms:
                self.timing_sums_ms[key] += float(value)
        if self.timing_log_interval > 0 and self.timing_count % self.timing_log_interval == 0:
            window_count = min(self.timing_log_interval, self.timing_count)
            avg = {
                key: self.timing_sums_ms[key] / max(1, window_count)
                for key in self.timing_sums_ms
            }
            rospy.loginfo(
                "[AssocTracker:%s] Timing[%d] ms window=%d avg tracker=%.2f publish=%.2f total=%.2f image_delay=%.2f",
                self.cam_tag,
                self.timing_count,
                window_count,
                avg["tracker"],
                avg["publish"],
                avg["total"],
                avg["image_delay"],
            )
            for key in self.timing_sums_ms:
                self.timing_sums_ms[key] = 0.0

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
        """发 ``tracking_rect``：兼容前 6 项，后面可追加图像宽高。

        格式：[x, y, w, h, conf, state_int, image_width, image_height]
          * INIT 状态下（或无 box 时）把前 5 项填 0，只保留 state，
            避免下游在"还没锁上"时误把 (0,0,0,0) 当成一个真实框；
          * TRACKING 下发真实的 xywh；
          * LOST 是否继续下发旧框由 publish_lost_box/lost_box_keep_frames 控制。
          * image_width/image_height 是本帧 tracker 实际处理图像尺寸；旧订阅者只读前 6 项即可。
        """
        msg = Float32MultiArray()
        if box is not None and state != TrackerState.INITIALIZING:
            msg.data = [float(box[0]), float(box[1]), float(box[2]), float(box[3]),
                        float(conf), float(int(state))]
        else:
            msg.data = [0.0, 0.0, 0.0, 0.0, 0.0, float(int(state))]
        if img_wh is not None:
            msg.data.extend([float(img_wh[0]), float(img_wh[1])])
        self.pub_box.publish(msg)

    def _publish_target_error(
        self,
        box: Tuple[float, float, float, float],
        img_wh: Tuple[int, int],
        lost: int
    ) -> None:
        """把像素误差映射到虚拟分辨率（1920x1080）再发。

        为什么要映射：下游 PID 的 Kp/Ki 是在 1920x1080 的相机上调好的，
        如果换了 960x528 的相机再直接发原始像素误差，等效增益会翻倍。
        这一层映射吸收了相机分辨率差异。
        """
        W, H = img_wh
        if box is not None:
            cx = box[0] + 0.5 * box[2]
            cy = box[1] + 0.5 * box[3]
            icx, icy = W * 0.5, H * 0.5
            ex = (cx - icx) * (self.target_error_w / float(W))
            ey = (cy - icy) * (self.target_error_h / float(H))
        else:
            ex = 0
            ey = 0
        
        p = Quaternion()
        p.x = float(ex)
        p.y = float(ey)
        p.z = lost
        p.w = self.camera_type   # 0=short, 1=long
        p = self.target_error_frame_locker.apply(
            p,
            route=self.camera_type,
            tracking_enabled=self.enabled,
        )
        self.pub_error.publish(p)

    def _publish_result_image(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
        box: Optional[Tuple[float, float, float, float]],
        state: TrackerState,
        match_idx: int,
    ) -> None:
        """发调试图（画检测 + 目标框 + 状态标签）。"""
        if not self._has_result_output():
            return
        self._submit_result_task(("tracking", bgr, detections, box, state, match_idx))

    def _draw_center_crosshair(self, img: np.ndarray) -> None:
        h, w = img.shape[:2]
        cx = w // 2
        cy = h // 2
        color = (0, 0, 255)
        arm = 10
        cv2.line(img, (cx - arm, cy), (cx + arm, cy), color, 2, cv2.LINE_AA)
        cv2.line(img, (cx, cy - arm), (cx, cy + arm), color, 2, cv2.LINE_AA)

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
                    lambda: self.pending_result_task is not None or self.stop_result_publish_thread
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
        img = self._resize_result_image_if_needed(img)
        output_written = False
        if self._has_result_ros_subscribers():
            try:
                out = self.bridge.cv2_to_imgmsg(img, "bgr8")
                self.pub_result.publish(out)
                output_written = True
            except Exception as exc:  # pragma: no cover
                rospy.logwarn_throttle(5.0, "[AssocTracker] publish result img failed: %s" % exc)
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
                    thick = 2
                cv2.rectangle(
                    img,
                    (int(det.xmin), int(det.ymin)),
                    (int(det.xmax), int(det.ymax)),
                    color,
                    thick,
                )
            if box is not None:
                x, y, w, h = box
                c = STATE_COLORS.get(state, (255, 255, 255))
                cv2.rectangle(img, (int(x), int(y)), (int(x + w), int(y + h)), c, 2)
                cv2.putText(
                    img,
                    state.name,
                    (int(x), max(0, int(y) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    c,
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
            if detections:
                cv2.putText(
                    img,
                    "Detections",
                    (16, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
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

        rospy.logwarn_throttle(5.0, "[AssocTracker] unknown result task mode: %s" % mode)

    def _publish_state(self) -> None:
        if self.pub_state is not None:
            self.pub_state.publish(Bool(data=self.enabled))


def main() -> None:
    """入口：匿名 False 意味着同一进程里只能有一个 assoc_tracker，
    多 tracker 场景（短焦 + 长焦）走 launch 里的 group ns 起两次进程。"""
    rospy.init_node("assoc_tracker", anonymous=False)
    AssocTrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
