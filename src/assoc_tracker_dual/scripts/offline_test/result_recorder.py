#!/usr/bin/env python3
"""Subscribe to the tracker's result image topic and save it as a video file."""
from __future__ import annotations
import argparse
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


def _try_open_writer(path, fps, size, codec_list):
    """Try opening VideoWriter with a list of codecs; return first that works."""
    w, h = size
    for codec in codec_list:
        fourcc = cv2.VideoWriter_fourcc(*codec)
        writer = cv2.VideoWriter(path, fourcc, fps, (w, h))
        if writer.isOpened():
            return writer, codec
        writer.release()
    # Last resort: reopen with the first codec even if isOpened reports False
    # (some OpenCV builds report False but still write correctly)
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
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("result_recorder", anonymous=True)
    bridge = CvBridge()
    writer = [None]
    writer_codec = [None]
    state = {
        "last_frame_time": rospy.Time.now(),
        "frame_count": 0,
        "first_frame_stamp": None,
        "fps": float(args.fps) if args.fps > 0 else 0.0,
    }

    def cb(msg):
        try:
            frame = bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn("cv_bridge: %s", e)
            return
        if writer[0] is None:
            h, w = frame.shape[:2]
            out_fps = state["fps"]
            if out_fps <= 0:
                out_fps = 30.0
                rospy.loginfo("result_recorder: fps=0, using default %.0f", out_fps)
            # Try codecs in order of preference; .avi+MJPG is most reliable on Jetson
            codec_list = ["mp4v", "MJPG", "XVID", "X264"]
            writer[0], writer_codec[0] = _try_open_writer(
                args.output, out_fps, (w, h), codec_list
            )
            rospy.loginfo("result_recorder: %dx%d -> %s codec=%s (opened=%s)",
                          w, h, args.output, writer_codec[0], writer[0].isOpened())
        writer[0].write(frame)
        state["last_frame_time"] = rospy.Time.now()
        state["frame_count"] += 1
        if state["first_frame_stamp"] is None:
            state["first_frame_stamp"] = rospy.Time.now()

    rospy.Subscriber(args.topic, Image, cb, queue_size=10)
    rospy.loginfo("result_recorder: subscribing to %s -> %s", args.topic, args.output)

    idle_timeout = rospy.Duration(args.idle_timeout)
    try:
        while not rospy.is_shutdown():
            if (rospy.Time.now() - state["last_frame_time"]) > idle_timeout and state["frame_count"] > 0:
                rospy.loginfo("result_recorder: idle timeout, %d frames received", state["frame_count"])
                break
            rospy.sleep(0.5)
    finally:
        if writer[0] is not None:
            writer[0].release()
            import os
            exists = os.path.exists(args.output)
            size = os.path.getsize(args.output) if exists else 0
            rospy.loginfo("result_recorder: saved %s (%d frames, codec=%s, file=%s size=%d)",
                          args.output, state["frame_count"], writer_codec[0], exists, size)
        else:
            rospy.logwarn("result_recorder: no frames received, nothing saved")


if __name__ == "__main__":
    main()
