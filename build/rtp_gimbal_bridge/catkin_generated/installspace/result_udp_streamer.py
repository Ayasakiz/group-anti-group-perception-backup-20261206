#!/usr/bin/env python3

import os
import sys
import threading

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from rtp_topics import DEFAULT_TOPICS


class ResultUdpStreamer:
    def __init__(self):
        rospy.init_node("result_udp_streamer", anonymous=False)
        topics = DEFAULT_TOPICS

        self.input_topic = rospy.get_param("~input_topic", topics.short.result_image)
        self.target_host = rospy.get_param("~target_host", "127.0.0.1")
        self.target_port = int(rospy.get_param("~target_port", 5600))
        self.fps = float(rospy.get_param("~fps", 20.0))
        self.bitrate_kbps = int(rospy.get_param("~bitrate_kbps", 4000))
        self.output_width = int(rospy.get_param("~output_width", 0))
        self.output_height = int(rospy.get_param("~output_height", 0))
        self.keyframe_interval = int(rospy.get_param("~keyframe_interval", 30))
        self.use_hw_encoder = bool(rospy.get_param("~use_hw_encoder", True))
        self.auto_fallback_software = bool(rospy.get_param("~auto_fallback_software", True))

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_frame = None
        self.latest_seq = 0
        self.last_sent_seq = 0
        self.writer = None
        self.writer_size = None
        self.writer_encoder = None
        self.frames_streamed = 0

        timer_period = max(1.0 / max(self.fps, 1.0), 0.001)

        self.sub = rospy.Subscriber(
            self.input_topic,
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=1 << 24,
        )
        self.timer = rospy.Timer(rospy.Duration(timer_period), self.stream_timer_cb)
        rospy.on_shutdown(self.shutdown)

        rospy.loginfo(
            "result_udp_streamer started: input=%s -> tcp://%s:%d, fps=%.1f, bitrate=%dkbps, hw=%s",
            self.input_topic,
            self.target_host,
            self.target_port,
            self.fps,
            self.bitrate_kbps,
            str(self.use_hw_encoder).lower(),
        )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logerr_throttle(2.0, "cv_bridge convert failed: %s", exc)
            return

        frame = self._resize_if_needed(frame)

        with self.lock:
            self.latest_frame = frame.copy()
            self.latest_seq += 1

    def stream_timer_cb(self, _event):
        with self.lock:
            if self.latest_frame is None or self.latest_seq == self.last_sent_seq:
                return
            frame = self.latest_frame.copy()
            seq = self.latest_seq

        if not self._ensure_writer(frame.shape[1], frame.shape[0]):
            return

        try:
            self.writer.write(frame)
        except cv2.error as exc:
            rospy.logerr_throttle(2.0, "GStreamer write failed: %s", exc)
            self._close_writer()
            return

        self.last_sent_seq = seq
        self.frames_streamed += 1

        if self.frames_streamed % max(int(round(self.fps)), 1) == 0:
            rospy.loginfo_throttle(
                5.0,
                "streaming %d frames, size=%dx%d, encoder=%s",
                self.frames_streamed,
                frame.shape[1],
                frame.shape[0],
                self.writer_encoder or "unknown",
            )

    def _resize_if_needed(self, frame):
        src_h, src_w = frame.shape[:2]
        dst_w, dst_h = self._resolve_output_size(src_w, src_h)
        if (dst_w, dst_h) == (src_w, src_h):
            return frame
        return cv2.resize(frame, (dst_w, dst_h), interpolation=cv2.INTER_LINEAR)

    def _resolve_output_size(self, src_w, src_h):
        dst_w = self.output_width
        dst_h = self.output_height

        if dst_w <= 0 and dst_h <= 0:
            return src_w, src_h
        if dst_w > 0 and dst_h > 0:
            return dst_w, dst_h
        if dst_w > 0:
            return dst_w, max(1, int(round(src_h * dst_w / float(src_w))))
        return max(1, int(round(src_w * dst_h / float(src_h)))), dst_h

    def _ensure_writer(self, width, height):
        if self.writer is not None and self.writer.isOpened():
            if self.writer_size == (width, height):
                return True
            self._close_writer()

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
                max(self.fps, 1.0),
                (width, height),
                True,
            )
            if writer.isOpened():
                self.writer = writer
                self.writer_size = (width, height)
                self.writer_encoder = encoder
                rospy.loginfo("opened GStreamer pipeline with %s", encoder)
                rospy.loginfo("pipeline: %s", pipeline)
                return True
            writer.release()
            rospy.logwarn("failed to open GStreamer pipeline with %s", encoder)

        rospy.logerr_throttle(5.0, "no usable GStreamer H264 encoder pipeline")
        return False

    def _build_pipeline(self, width, height, encoder):
        fps_int = max(1, int(round(self.fps)))
        gop = max(1, self.keyframe_interval)
        appsrc_caps = (
            "appsrc is-live=true block=false do-timestamp=true format=time "
            f"caps=video/x-raw,format=BGR,width={width},height={height},framerate={fps_int}/1"
        )
        common_tail = (
            f"! h264parse ! rtph264pay config-interval=1 pt=96 "
            f"! rtpstreampay ! tcpclientsink host={self.target_host} "
            f"port={self.target_port} sync=false async=false"
        )

        if encoder == "nvv4l2h264enc":
            bitrate_bps = self.bitrate_kbps * 1000
            return (
                f"{appsrc_caps} ! queue leaky=downstream max-size-buffers=2 "
                f"! videoconvert ! video/x-raw,format=BGRx "
                f"! nvvidconv ! video/x-raw(memory:NVMM),format=NV12,width={width},height={height},framerate={fps_int}/1 "
                f"! nvv4l2h264enc bitrate={bitrate_bps} control-rate=1 insert-sps-pps=true "
                f"iframeinterval={gop} idrinterval={gop} {common_tail}"
            )

        return (
            f"{appsrc_caps} ! queue leaky=downstream max-size-buffers=2 "
            f"! videoconvert ! x264enc tune=zerolatency speed-preset=veryfast "
            f"bitrate={self.bitrate_kbps} key-int-max={gop} {common_tail}"
        )

    def _close_writer(self):
        if self.writer is not None:
            self.writer.release()
        self.writer = None
        self.writer_size = None
        self.writer_encoder = None

    def shutdown(self):
        self.timer.shutdown()
        self._close_writer()


if __name__ == "__main__":
    ResultUdpStreamer()
    rospy.spin()
