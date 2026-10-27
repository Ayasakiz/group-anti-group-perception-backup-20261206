#!/usr/bin/env python3
"""Subscribe to the tracker's result image topic and save it as a video file.

Strategy: callback appends frames to an in-memory deque (instant, ~0ms);
a background thread calls VideoWriter.write() at its own pace.
This avoids per-frame write latency (~19ms on Jetson) causing frame drops
while still writing the video file as frames arrive.
"""
from __future__ import annotations
import argparse
import os
import threading
import time
import collections
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge


def _try_open_writer(path, fps, size, codec_list):
    w, h = size
    for codec in codec_list:
        fourcc = cv2.VideoWriter_fourcc(*codec)
        writer = cv2.VideoWriter(path, fourcc, fps, (w, h))
        if writer.isOpened():
            return writer, codec
        writer.release()
    fourcc = cv2.VideoWriter_fourcc(*codec_list[0])
    writer = cv2.VideoWriter(path, fourcc, fps, (w, h))
    return writer, codec_list[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/tracker_long/result_image",
                    help="result image topic to subscribe")
    ap.add_argument("--output", default="/home/ubuntu/IFF/offline_test_result.mp4",
                    help="output video file")
    ap.add_argument("--fps", type=float, default=0,
                    help="output video fps (0 = auto-detect from incoming frame rate)")
    ap.add_argument("--idle-timeout", type=float, default=15.0,
                    help="seconds of no new frames before saving and exiting")
    ap.add_argument("--jpeg", action="store_true",
                    help="subscribe to CompressedImage instead of Image")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("result_recorder", anonymous=True)
    bridge = CvBridge()

    frame_queue = collections.deque()
    writer_holder = [None]      # cv2.VideoWriter, created on first frame
    writer_codec = [None]
    out_fps = float(args.fps) if args.fps > 0 else 30.0
    state = {
        "last_frame_time": rospy.Time.now(),
        "frame_count": 0,
    }
    stop_event = threading.Event()

    def _writer_thread():
        """Background thread: pull frames from deque, write to file."""
        while not stop_event.is_set() or frame_queue:
            try:
                frame = frame_queue.popleft()
            except IndexError:
                time.sleep(0.001)
                continue
            w = writer_holder[0]
            if w is not None:
                w.write(frame)
        if writer_holder[0] is not None:
            writer_holder[0].release()

    wt = threading.Thread(target=_writer_thread, daemon=True, name="video_writer")
    wt.start()

    def _on_frame(frame):
        if writer_holder[0] is None:
            h, w = frame.shape[:2]
            codec_list = ["mp4v", "MJPG", "XVID", "X264"]
            writer_holder[0], writer_codec[0] = _try_open_writer(
                args.output, out_fps, (w, h), codec_list
            )
            rospy.loginfo("result_recorder: %dx%d -> %s codec=%s (opened=%s)",
                          w, h, args.output, writer_codec[0], writer_holder[0].isOpened())
        frame_queue.append(frame)
        state["last_frame_time"] = rospy.Time.now()
        state["frame_count"] += 1
        if state["frame_count"] % 200 == 0:
            qlen = len(frame_queue)
            mem_mb = sum(f.nbytes for f in frame_queue) / 1e6
            rospy.loginfo("result_recorder: %d frames received (queue=%d, %.1f MB)",
                          state["frame_count"], qlen, mem_mb)

    def cb(msg):
        try:
            frame = bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn("cv_bridge: %s", e)
            return
        _on_frame(frame)

    def cb_compressed(msg):
        try:
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        except Exception as e:
            rospy.logwarn("imdecode: %s", e)
            return
        if frame is None:
            rospy.logwarn("imdecode returned None")
            return
        _on_frame(frame)

    if args.jpeg:
        rospy.Subscriber(args.topic, CompressedImage, cb_compressed, queue_size=30)
    else:
        rospy.Subscriber(args.topic, Image, cb, queue_size=30)
    rospy.loginfo("result_recorder: subscribing to %s (jpeg=%s) -> %s (background-writer mode)",
                  args.topic, args.jpeg, args.output)

    idle_timeout = rospy.Duration(args.idle_timeout)
    try:
        while not rospy.is_shutdown():
            if (rospy.Time.now() - state["last_frame_time"]) > idle_timeout and state["frame_count"] > 0:
                rospy.loginfo("result_recorder: idle timeout, %d frames received, flushing writer...",
                              state["frame_count"])
                break
            rospy.sleep(0.5)
    finally:
        stop_event.set()
        wt.join(timeout=60.0)
        if writer_holder[0] is not None:
            # Writer already released by the thread; just report
            exists = os.path.exists(args.output)
            fsize = os.path.getsize(args.output) if exists else 0
            rospy.loginfo("result_recorder: saved %s (%d frames, codec=%s, file=%s size=%d MB)",
                          args.output, state["frame_count"], writer_codec[0],
                          exists, fsize // (1024 * 1024))
        else:
            rospy.logwarn("result_recorder: no frames received, nothing saved")


if __name__ == "__main__":
    main()
