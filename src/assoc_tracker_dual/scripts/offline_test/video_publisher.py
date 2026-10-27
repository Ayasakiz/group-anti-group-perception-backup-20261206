#!/usr/bin/env python3
"""Publish video frames as ROS Image messages (simulates a camera node).

Backpressure model (fps=0 / "unlimited"):
  The tracker subscribes with queue_size=1, so if we publish faster than the
  tracker can process, ROS silently drops frames.  To guarantee 1:1 frame
  delivery we implement a lightweight ack loop: after publishing a frame we
  wait until the tracker has processed it (detected via a self-subscription
  to a lightweight output topic) or a short timeout expires.  This makes the
  publisher run exactly as fast as the tracker can consume — no frame loss.

  The ack topic defaults to /tracker_long/tracking_rect (Float32MultiArray,
  ~40 bytes, published synchronously right after tracking completes, BEFORE
  the expensive result-image rendering).  This keeps the ack latency minimal.
  If result_image is needed as ack (e.g. to verify rendering), pass
  --ack-topic /tracker_long/result_image.
"""
from __future__ import annotations
import argparse
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video", help="input video file")
    ap.add_argument("--topic", default="/camera1/camera_node/image_raw",
                    help="output topic name")
    ap.add_argument("--fps", type=float, default=0,
                    help="publish rate (0 = adaptive backpressure)")
    ap.add_argument("--loop", action="store_true", help="loop the video")
    ap.add_argument("--max-frames", type=int, default=0,
                    help="stop after N frames (0=all)")
    ap.add_argument("--start-delay", type=float, default=5.0,
                    help="delay before publishing (seconds, wait for tracker to load)")
    ap.add_argument("--ack-topic", default="/tracker_long/tracking_rect",
                    help="topic used for backpressure ack (fps=0 only)")
    ap.add_argument("--ack-timeout", type=float, default=3.0,
                    help="max seconds to wait for ack before publishing next frame")
    ap.add_argument("--use-shm", action="store_true",
                    help="use shared memory transport instead of ROS Image")
    ap.add_argument("--shm-name", default="tracker_img_shm",
                    help="shared memory block name")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("video_publisher", anonymous=True)
    if args.use_shm:
        import sys, os
        scripts_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        from shm_image_transport import ShmImagePublisher
        pub = ShmImagePublisher(args.topic, args.shm_name)
        rospy.loginfo("video_publisher: using shared memory transport (shm=%s)", args.shm_name)
    else:
        pub = rospy.Publisher(args.topic, Image, queue_size=1, tcp_nodelay=True)

    use_ack = args.fps <= 0
    ack_received = {"flag": False}

    def ack_cb_image(_msg):
        ack_received["flag"] = True

    def ack_cb_generic(_msg):
        ack_received["flag"] = True

    ack_sub = None
    if use_ack:
        # Float32MultiArray for tracking_rect, Image for result_image
        if "result_image" in args.ack_topic:
            ack_sub = rospy.Subscriber(args.ack_topic, Image, ack_cb_image, queue_size=10)
        else:
            ack_sub = rospy.Subscriber(args.ack_topic, Float32MultiArray, ack_cb_generic, queue_size=10)

    rospy.loginfo("video_publisher: waiting %.1fs for tracker model to load...", args.start_delay)
    rospy.sleep(args.start_delay)
    bridge = CvBridge()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        rospy.logfatal("cannot open video: %s", args.video)
        return

    src_fps = cap.get(cv2.CAP_PROP_FPS)
    nframes = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    mode = "adaptive(ack=%s)" % args.ack_topic if use_ack else "%gfps" % args.fps
    rospy.loginfo("video=%s  %d frames  src_fps=%.1f  mode=%s  topic=%s",
                  args.video, nframes, src_fps, mode, args.topic)

    frame_idx = 0
    rate = rospy.Rate(args.fps) if args.fps > 0 else None
    dropped = 0

    import time as _time

    # ── Prefetch: read + serialize the next frame while tracker processes ──
    def _read_and_serialize():
        _rt0 = _time.perf_counter()
        ok, frame = cap.read()
        _read_ms = (_time.perf_counter() - _rt0) * 1000.0
        if not ok:
            return None, _read_ms, 0.0
        if args.use_shm:
            return frame, _read_ms, 0.0
        _st0 = _time.perf_counter()
        msg = bridge.cv2_to_imgmsg(frame, "bgr8")
        _ser_ms = (_time.perf_counter() - _st0) * 1000.0
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "camera"
        return msg, _read_ms, _ser_ms

    _pfps_t0 = _time.time()

    # Prime the first frame
    next_msg, _read_ms, _ser_ms = _read_and_serialize()

    while not rospy.is_shutdown():
        if next_msg is None:
            if args.loop:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                frame_idx = 0
                next_msg, _read_ms, _ser_ms = _read_and_serialize()
                continue
            break

        if use_ack and ack_sub is not None:
            ack_received["flag"] = False
            _pt0 = _time.perf_counter()
            pub.publish(next_msg)
            _pub_ms = (_time.perf_counter() - _pt0) * 1000.0
            frame_idx += 1
            # Prefetch next frame *while* waiting for ack — read + serialize
            # overlaps with tracker's infer + process on the current frame.
            prefetch_msg, _read_ms, _ser_ms = _read_and_serialize()
            _at0 = _time.perf_counter()
            while not ack_received["flag"]:
                if rospy.is_shutdown():
                    break
                elapsed = _time.perf_counter() - _at0
                if elapsed > args.ack_timeout:
                    dropped += 1
                    break
                rospy.sleep(0.001)
            _ack_ms = (_time.perf_counter() - _at0) * 1000.0
            next_msg = prefetch_msg
            if frame_idx % 200 == 0:
                rospy.loginfo(
                    "video_publisher: %d frames sent (ack_timeouts=%d) | "
                    "read=%.1f ser=%.1f pub=%.1f ack=%.1f",
                    frame_idx, dropped, _read_ms, _ser_ms, _pub_ms, _ack_ms,
                )
        else:
            _pt0 = _time.perf_counter()
            pub.publish(next_msg)
            _pub_ms = (_time.perf_counter() - _pt0) * 1000.0
            frame_idx += 1
            next_msg, _read_ms, _ser_ms = _read_and_serialize()
            if frame_idx % 200 == 0:
                _now = _time.time()
                _pfps = 200.0 / max(1e-6, _now - _pfps_t0)
                _pfps_t0 = _now
                rospy.loginfo(
                    "video_publisher: %d frames sent | "
                    "read=%.1f ser=%.1f pub=%.1f pub_fps=%.1f",
                    frame_idx, _read_ms, _ser_ms, _pub_ms, _pfps,
                )

        if args.max_frames and frame_idx >= args.max_frames:
            break
        if rate is not None:
            rate.sleep()

    cap.release()
    rospy.loginfo("video_publisher done: %d frames (ack_timeouts=%d)", frame_idx, dropped)


if __name__ == "__main__":
    main()
