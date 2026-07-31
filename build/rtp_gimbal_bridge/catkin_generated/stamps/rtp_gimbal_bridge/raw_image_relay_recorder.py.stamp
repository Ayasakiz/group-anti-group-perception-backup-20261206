#!/usr/bin/env python3

import os
import sys
import threading

import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


def _workspace_tools_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    workspace_src = os.path.abspath(os.path.join(here, "..", ".."))
    return os.path.join(workspace_src, "assoc_tracker_dual", "scripts")


TOOLS_DIR = _workspace_tools_dir()
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from rtp_topics import DEFAULT_TOPICS

try:
    from tools import AsyncVideoWriter
except ImportError as exc:
    raise RuntimeError("Failed to import AsyncVideoWriter from assoc_tracker_dual/scripts/tools.py") from exc


class RawImageRelayRecorder:
    def __init__(self):
        rospy.init_node("raw_image_relay_recorder", anonymous=False)
        topics = DEFAULT_TOPICS

        self.input_topic0 = rospy.get_param("~input_topic0", topics.cameras.short_image_raw)
        self.input_topic1 = rospy.get_param("~input_topic1", topics.cameras.long_image_raw)
        self.output_topic0 = rospy.get_param("~output_topic0", topics.relay.short_image_raw)
        self.output_topic1 = rospy.get_param("~output_topic1", topics.relay.long_image_raw)
        self.video_recording_enable_topic = rospy.get_param(
            "~video_recording_enable_topic", topics.control.video_recording_enable
        )
        self.video_recording_state_topic = rospy.get_param(
            "~video_recording_state_topic", topics.control.video_recording_state
        )
        self.video_fps = float(rospy.get_param("~video_fps", 30.0))
        self.record_combined = bool(rospy.get_param("~record_combined", False))
        self.output_dir = os.path.expanduser(rospy.get_param("~output_dir", "~/dual_camera_records"))
        self.base_name = rospy.get_param("~base_name", "dual_raw_bridge")
        self.initial_recording_enable = bool(rospy.get_param("~initial_recording_enable", False))

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.record_enabled = self.initial_recording_enable
        self.writer0 = None
        self.writer1 = None
        self.writer_combined = None
        self.release_threads = []
        self.latest_frame0 = None
        self.latest_frame1 = None

        os.makedirs(self.output_dir, exist_ok=True)
        self.video_path_prefix0 = os.path.join(self.output_dir, f"{self.base_name}_camera0")
        self.video_path_prefix1 = os.path.join(self.output_dir, f"{self.base_name}_camera1")
        self.video_path_prefix_combined = os.path.join(self.output_dir, f"{self.base_name}_combined")

        self.pub0 = rospy.Publisher(self.output_topic0, Image, queue_size=1)
        self.pub1 = rospy.Publisher(self.output_topic1, Image, queue_size=1)
        self.record_state_pub = rospy.Publisher(
            self.video_recording_state_topic, Bool, queue_size=1, latch=True
        )

        self.sub0 = rospy.Subscriber(
            self.input_topic0, Image, self._image_cb0, queue_size=1, buff_size=1 << 24
        )
        self.sub1 = rospy.Subscriber(
            self.input_topic1, Image, self._image_cb1, queue_size=1, buff_size=1 << 24
        )
        self.record_enable_sub = rospy.Subscriber(
            self.video_recording_enable_topic, Bool, self._record_enable_cb, queue_size=1
        )
        self.record_enable_private_sub = rospy.Subscriber(
            "~enable_record", Bool, self._record_enable_cb, queue_size=1
        )

        rospy.on_shutdown(self._on_shutdown)
        self._publish_record_state()

        rospy.loginfo("Raw image relay recorder ready")
        rospy.loginfo("  input0: %s -> output0: %s", self.input_topic0, self.output_topic0)
        rospy.loginfo("  input1: %s -> output1: %s", self.input_topic1, self.output_topic1)
        rospy.loginfo("  record_enable_topic: %s", self.video_recording_enable_topic)
        rospy.loginfo("  record_state_topic: %s", self.video_recording_state_topic)
        rospy.loginfo("  initial_recording_enable: %s", str(self.record_enabled).lower())
        rospy.loginfo("  record_combined: %s", str(self.record_combined).lower())

    def _publish_record_state(self):
        self.record_state_pub.publish(Bool(data=self.record_enabled))

    def _record_enable_cb(self, msg):
        turn_on = bool(msg.data)
        with self.lock:
            if turn_on and self.writer0 is None and self.writer1 is None:
                self._start_recording_locked()
            elif not turn_on and (self.writer0 is not None or self.writer1 is not None):
                self._stop_recording_locked()
            else:
                self.record_enabled = turn_on
        self._publish_record_state()

    def _start_recording_locked(self):
        self.record_enabled = True
        self.writer0 = AsyncVideoWriter(self.video_path_prefix0, self.video_fps)
        self.writer1 = AsyncVideoWriter(self.video_path_prefix1, self.video_fps)
        if self.record_combined:
            self.writer_combined = AsyncVideoWriter(self.video_path_prefix_combined, self.video_fps)
        rospy.loginfo(">>> Raw video recording STARTED <<<")
        rospy.loginfo("  %s", self.writer0.get_output_path())
        rospy.loginfo("  %s", self.writer1.get_output_path())
        if self.writer_combined is not None:
            rospy.loginfo("  %s", self.writer_combined.get_output_path())

    def _stop_recording_locked(self, async_release=True):
        writer0 = self.writer0
        writer1 = self.writer1
        writer_combined = self.writer_combined
        path0 = writer0.get_output_path() if writer0 is not None else ""
        path1 = writer1.get_output_path() if writer1 is not None else ""
        combined_path = writer_combined.get_output_path() if writer_combined is not None else ""
        self.writer0 = None
        self.writer1 = None
        self.writer_combined = None
        self.record_enabled = False
        if async_release:
            self._release_writers_async(writer0, writer1, writer_combined)
            rospy.loginfo("<<< Raw video recording STOP requested; finalizing files in background <<<")
        else:
            self._release_writers(writer0, writer1, writer_combined)
            rospy.loginfo("<<< Raw video recording STOPPED <<<")
        if path0:
            rospy.loginfo("  %s", path0)
        if path1:
            rospy.loginfo("  %s", path1)
        if combined_path:
            rospy.loginfo("  %s", combined_path)

    def _release_writers_async(self, *writers):
        writers = [writer for writer in writers if writer is not None]
        if not writers:
            return

        def worker():
            self._release_writers(*writers)
            rospy.loginfo("<<< Raw video files finalized <<<")

        thread = threading.Thread(target=worker, daemon=True)
        self.release_threads.append(thread)
        thread.start()

    @staticmethod
    def _release_writers(*writers):
        for writer in writers:
            if writer is None:
                continue
            try:
                writer.release()
            except Exception as exc:
                rospy.logerr("raw relay writer release failed: %s", exc)

    def _image_cb0(self, msg):
        self.pub0.publish(msg)
        self._handle_image(msg, camera_index=0)

    def _image_cb1(self, msg):
        self.pub1.publish(msg)
        self._handle_image(msg, camera_index=1)

    def _handle_image(self, msg, camera_index):
        with self.lock:
            need_record = self.writer0 is not None or self.writer1 is not None or self.writer_combined is not None
        if not need_record:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logerr_throttle(1.0, "raw relay cv_bridge failed: %s", exc)
            return

        frame = bgr.copy()
        with self.lock:
            if camera_index == 0:
                self.latest_frame0 = frame
                writer = self.writer0
            else:
                self.latest_frame1 = frame
                writer = self.writer1

            if writer is not None:
                writer.push(frame.copy())

            if self.writer_combined is not None and self.latest_frame0 is not None and self.latest_frame1 is not None:
                combined = self._build_combined_frame(self.latest_frame0, self.latest_frame1)
                self.writer_combined.push(combined)

    @staticmethod
    def _build_combined_frame(frame0, frame1):
        h = max(frame0.shape[0], frame1.shape[0])
        w = frame0.shape[1] + frame1.shape[1]
        combined = np.zeros((h, w, 3), dtype=np.uint8)
        combined[0 : frame0.shape[0], 0 : frame0.shape[1]] = frame0
        combined[0 : frame1.shape[0], frame0.shape[1] : frame0.shape[1] + frame1.shape[1]] = frame1
        return combined

    def _on_shutdown(self):
        with self.lock:
            if self.writer0 is not None or self.writer1 is not None or self.writer_combined is not None:
                self._stop_recording_locked(async_release=False)
            else:
                self.record_enabled = False
        self._publish_record_state()


if __name__ == "__main__":
    RawImageRelayRecorder()
    rospy.spin()
