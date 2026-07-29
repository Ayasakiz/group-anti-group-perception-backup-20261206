#!/usr/bin/env python3

import ast
import os
import sys
import threading
import queue
import time

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from rostopic import get_topic_type
from sensor_msgs.msg import Image, CompressedImage
from botsort.msg import TrackedBox, TrackedBoxes


FILE_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(FILE_DIR, ".."))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from lib.test.evaluation.tracker import Tracker, YOLOv5Detector


class HiTRosNode:
    def __init__(self):
        self.tracker_name = rospy.get_param("~tracker_name", "HiT")
        self.tracker_param = rospy.get_param("~tracker_param", "HiT_Tiny")
        self.debug = rospy.get_param("~debug", 0)

        self.view_image = rospy.get_param("~view_image", False)
        self.publish_image = rospy.get_param("~publish_image", False)
        self.line_thickness = rospy.get_param("~line_thickness", 2)
        self.queue_size = max(1, int(rospy.get_param("~queue_size", 2)))
        self.min_track_score = float(rospy.get_param("~min_track_score", 0.05))
        self.lost_patience = max(1, int(rospy.get_param("~lost_patience", 3)))
        self.frame_idx = 0

        self.yolo_update_interval = max(0, int(rospy.get_param("~yolo_update_interval", 0)))
        self.yolo_weights = rospy.get_param("~yolo_weights", "yolov5/weights/yolov5s_best.pt")
        self.yolo_conf_thres = float(rospy.get_param("~yolo_conf_thres", 0.5))
        self.yolo_calib_conf_thres = float(rospy.get_param("~yolo_calib_conf_thres", self.yolo_conf_thres))
        self.yolo_iou_thres = float(rospy.get_param("~yolo_iou_thres", 0.45))
        self.yolo_imgsz = int(rospy.get_param("~yolo_imgsz", 640))
        self.yolo_device = rospy.get_param("~yolo_device", "")

        self.init_bbox = self._parse_bbox_param(rospy.get_param("~init_bbox", []))
        self.init_bbox_topic = rospy.get_param("~init_bbox_topic", "/hit/init_bbox")

        self.bridge = CvBridge()
        self._frame_q = queue.Queue(maxsize=self.queue_size)
        self._running = True
        self._state_lock = threading.Lock()
        self._pending_init_bbox = self.init_bbox
        self._initialized = False
        self._low_score_count = 0
        self._fps_total_time = 0.0
        self._fps_total_frames = 0
        self._fps_track_time = 0.0
        self._fps_track_frames = 0
        self._fps_track_yolo_time = 0.0
        self._fps_track_yolo_frames = 0
        self._latest_yolo_candidate_box = None
        self._latest_yolo_candidate_conf = None
        self._latest_yolo_candidate_frame = -1
        self._prof_lock = threading.Lock()
        self._profile_log_interval = float(rospy.get_param("~profile_log_interval", 2.0))
        self._last_profile_log_t = time.perf_counter()
        self._stage_stats = {
            "input_get": {"total": 0.0, "count": 0, "max": 0.0},
            "preprocess": {"total": 0.0, "count": 0, "max": 0.0},
            "init_reinit": {"total": 0.0, "count": 0, "max": 0.0},
            "track_infer": {"total": 0.0, "count": 0, "max": 0.0},
            "yolo_branch": {"total": 0.0, "count": 0, "max": 0.0},
            "post_output": {"total": 0.0, "count": 0, "max": 0.0},
        }
        self._track_sub_stats = {
            "crop_search": {"total": 0.0, "count": 0, "max": 0.0},
            "tensor_preprocess": {"total": 0.0, "count": 0, "max": 0.0},
            "network_forward": {"total": 0.0, "count": 0, "max": 0.0},
            "decode_and_update": {"total": 0.0, "count": 0, "max": 0.0},
            "debug_visual": {"total": 0.0, "count": 0, "max": 0.0},
            "total_track": {"total": 0.0, "count": 0, "max": 0.0},
        }

        self.tracker = self._build_tracker(self.tracker_name, self.tracker_param, self.debug)
        self.yolo_detector = None
        if self.yolo_update_interval > 0:
            self.yolo_detector = YOLOv5Detector(
                weights=self.yolo_weights,
                device=self.yolo_device,
                imgsz=self.yolo_imgsz,
                conf_thres=self.yolo_conf_thres,
                iou_thres=self.yolo_iou_thres,
            )

        input_topic = rospy.get_param("~input_image_topic", "/camera/image_raw")
        try:
            input_type, _, _ = get_topic_type(input_topic, blocking=True)
            self.compressed_input = input_type == "sensor_msgs/CompressedImage"
        except Exception:
            self.compressed_input = False

        if self.compressed_input:
            self.image_sub = rospy.Subscriber(input_topic, CompressedImage, self._image_cb, queue_size=1)
        else:
            self.image_sub = rospy.Subscriber(input_topic, Image, self._image_cb, queue_size=1)

        self.init_sub = rospy.Subscriber(self.init_bbox_topic, TrackedBoxes, self._init_bbox_cb, queue_size=1)

        self.pred_pub = rospy.Publisher(
            rospy.get_param("~output_topic", "/hit/detections"), TrackedBoxes, queue_size=10
        )
        if self.publish_image:
            self.image_pub = rospy.Publisher(
                rospy.get_param("~output_image_topic", "/hit/image_out"), Image, queue_size=10
            )

        self._worker = threading.Thread(target=self._tracking_loop, daemon=True)
        self._worker.start()
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo("%s ROS node initialized.", self.tracker_name)

    def _build_tracker(self, tracker_name, tracker_param, debug):
        wrapper = Tracker(tracker_name, tracker_param, "video")
        params = wrapper.get_parameters()
        params.debug = debug
        params.tracker_name = tracker_name
        params.param_name = tracker_param
        params.profile_track_detail = bool(rospy.get_param("~profile_track_detail", True))
        params.profile_track_sync_cuda = bool(rospy.get_param("~profile_track_sync_cuda", True))
        checkpoint = rospy.get_param("~checkpoint", "")
        if checkpoint:
            params.checkpoint = checkpoint
        model1_weight = rospy.get_param("~model1_weight", "")
        model2_weight = rospy.get_param("~model2_weight", "")
        if model1_weight and hasattr(params, "cfg") and hasattr(params.cfg, "MODEL1"):
            params.cfg.MODEL1.WEIGHT = model1_weight
        if model2_weight and hasattr(params, "cfg") and hasattr(params.cfg, "MODEL2"):
            params.cfg.MODEL2.WEIGHT = model2_weight
        threshold = rospy.get_param("~threshold", "")
        if threshold:
            try:
                threshold_value = float(threshold)
                params.threshold = threshold_value
                if hasattr(params, "cfg") and hasattr(params.cfg, "TEST"):
                    params.cfg.TEST.THRESHOLD = threshold_value
                rospy.loginfo("Set threshold to %f for %s", threshold_value, tracker_name)
            except ValueError:
                rospy.logwarn("Invalid threshold value: %s, using default", threshold)
        else:
            # 如果没有设置阈值，使用配置文件中的默认值
            if hasattr(params, "cfg") and hasattr(params.cfg, "TEST") and hasattr(params.cfg.TEST, "THRESHOLD"):
                default_threshold = params.cfg.TEST.THRESHOLD
                params.threshold = default_threshold
                rospy.loginfo("Using default threshold %f for %s", default_threshold, tracker_name)
        return wrapper.create_tracker(params)

    def _parse_bbox_param(self, value):
        if isinstance(value, (list, tuple)) and len(value) == 4:
            return self._sanitize_bbox(value)
        if isinstance(value, str):
            text = value.strip()
            if not text:
                return None
            try:
                parsed = ast.literal_eval(text)
            except Exception:
                parsed = [v.strip() for v in text.split(",")]
            if isinstance(parsed, (list, tuple)) and len(parsed) == 4:
                return self._sanitize_bbox(parsed)
        return None

    def _sanitize_bbox(self, bbox):
        try:
            x, y, w, h = [int(float(v)) for v in bbox]
        except Exception:
            return None
        if w <= 0 or h <= 0:
            return None
        return [x, y, w, h]

    def _tracked_box_to_xywh(self, box_msg):
        x1 = int(box_msg.xmin)
        y1 = int(box_msg.ymin)
        x2 = int(box_msg.xmax)
        y2 = int(box_msg.ymax)
        w = x2 - x1
        h = y2 - y1
        if w <= 0 or h <= 0:
            return None
        return [x1, y1, w, h]

    def _image_cb(self, msg):
        input_t0 = time.perf_counter()
        if self.compressed_input:
            frame_bgr = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        else:
            frame_bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self._enqueue_latest(self._frame_q, (msg.header, frame_bgr))
        self._update_stage("input_get", time.perf_counter() - input_t0)

    def _init_bbox_cb(self, msg):
        if not msg.bounding_boxes:
            return
        bbox = self._tracked_box_to_xywh(msg.bounding_boxes[0])
        if bbox is None:
            return
        with self._state_lock:
            self._pending_init_bbox = bbox
            self._initialized = False
            self._low_score_count = 0
        rospy.loginfo("Received init bbox: %s", str(bbox))

    def _enqueue_latest(self, q_obj, item):
        while True:
            try:
                q_obj.put_nowait(item)
                return
            except queue.Full:
                try:
                    q_obj.get_nowait()
                except queue.Empty:
                    return

    def _tracking_loop(self):
        while self._running and not rospy.is_shutdown():
            try:
                header, frame_bgr = self._frame_q.get(timeout=0.1)
            except queue.Empty:
                continue
            frame_t0 = time.perf_counter()

            pre_t0 = time.perf_counter()
            frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
            self._update_stage("preprocess", time.perf_counter() - pre_t0)
            with self._state_lock:
                pending_init = self._pending_init_bbox
                initialized = self._initialized

            if not initialized:
                if pending_init is None:
                    if self.yolo_detector is not None:
                        yolo_t0 = time.perf_counter()
                        det_box, det_conf = self.yolo_detector.detect_best(frame_bgr)
                        self._update_stage("yolo_branch", time.perf_counter() - yolo_t0)
                        if det_box is not None:
                            init_t0 = time.perf_counter()
                            self.tracker.initialize(frame_rgb, {"init_bbox": det_box})
                            self._update_stage("init_reinit", time.perf_counter() - init_t0)
                            with self._state_lock:
                                self._initialized = True
                                self._pending_init_bbox = None
                                self._low_score_count = 0
                            rospy.loginfo("Tracker initialized by YOLO bbox=%s conf=%.3f", str(det_box), det_conf)
                            post_t0 = time.perf_counter()
                            self._publish_result(header, frame_bgr, det_box, float(det_conf), True)
                            self._update_stage("post_output", time.perf_counter() - post_t0)
                            self._update_total_fps(time.perf_counter() - frame_t0)
                            self._maybe_log_profile()
                            continue
                    post_t0 = time.perf_counter()
                    self._publish_empty(header, frame_bgr)
                    self._update_stage("post_output", time.perf_counter() - post_t0)
                    self._update_total_fps(time.perf_counter() - frame_t0)
                    self._maybe_log_profile()
                    continue
                init_t0 = time.perf_counter()
                self.tracker.initialize(frame_rgb, {"init_bbox": pending_init})
                self._update_stage("init_reinit", time.perf_counter() - init_t0)
                with self._state_lock:
                    self._initialized = True
                    self._pending_init_bbox = None
                    self._low_score_count = 0
                rospy.loginfo("Tracker initialized with bbox: %s", str(pending_init))

            self.frame_idx += 1
            yolo_cycle_t0 = None
            if self.yolo_detector is not None and self.yolo_update_interval > 0:
                yolo_cycle_t0 = time.perf_counter()
                # Calibrate every N frames using only previous-frame (or older) valid YOLO cache.
                if self.frame_idx % self.yolo_update_interval == 0:
                    if self._latest_yolo_candidate_box is not None and self._latest_yolo_candidate_frame < self.frame_idx:
                        init_t0 = time.perf_counter()
                        self.tracker.initialize(frame_rgb, {"init_bbox": list(self._latest_yolo_candidate_box)})
                        self._update_stage("init_reinit", time.perf_counter() - init_t0)
                        with self._state_lock:
                            self._low_score_count = 0

                # Always detect on current frame to refresh cache for future calibration frames.
                detect_t0 = time.perf_counter()
                det_box, det_conf = self.yolo_detector.detect_best(frame_bgr)
                self._update_stage("yolo_branch", time.perf_counter() - detect_t0)
                if det_box is not None and det_conf is not None and float(det_conf) >= self.yolo_calib_conf_thres:
                    self._latest_yolo_candidate_box = det_box
                    self._latest_yolo_candidate_conf = float(det_conf)
                    self._latest_yolo_candidate_frame = self.frame_idx

            t0 = time.perf_counter()
            info = {}
            if self.debug:
                info["gt_bbox"] = np.array(self.tracker.state, dtype=np.float32)
            out = self.tracker.track(frame_rgb, info)
            track_time = time.perf_counter() - t0
            self._update_stage("track_infer", track_time)
            self._update_track_sub(out.get("track_profile", {}))
            self._update_track_fps(track_time)

            state = [int(v) for v in out["target_bbox"]]
            track_score = float(out.get("track_score", 1.0))

            with self._state_lock:
                if track_score < self.min_track_score:
                    self._low_score_count += 1
                else:
                    self._low_score_count = 0
                target_visible = self._low_score_count < self.lost_patience

            post_t0 = time.perf_counter()
            self._publish_result(header, frame_bgr, state, track_score, target_visible)
            self._update_stage("post_output", time.perf_counter() - post_t0)
            if yolo_cycle_t0 is not None:
                self._update_track_yolo_fps(time.perf_counter() - yolo_cycle_t0)
            self._update_total_fps(time.perf_counter() - frame_t0)
            self._log_fps(track_time, track_score, target_visible)
            self._maybe_log_profile()

    def _update_stage(self, name, elapsed):
        if elapsed <= 0:
            return
        with self._prof_lock:
            s = self._stage_stats[name]
            s["total"] += elapsed
            s["count"] += 1
            if elapsed > s["max"]:
                s["max"] = elapsed

    def _stage_avg_ms(self, name):
        s = self._stage_stats[name]
        if s["count"] <= 0:
            return 0.0
        return 1000.0 * s["total"] / s["count"]

    def _stage_max_ms(self, name):
        return 1000.0 * self._stage_stats[name]["max"]

    def _update_track_sub(self, profile):
        if not profile:
            return
        with self._prof_lock:
            for name, elapsed in profile.items():
                if name not in self._track_sub_stats or elapsed is None or elapsed <= 0:
                    continue
                s = self._track_sub_stats[name]
                s["total"] += elapsed
                s["count"] += 1
                if elapsed > s["max"]:
                    s["max"] = elapsed

    def _track_sub_avg_ms(self, name):
        s = self._track_sub_stats[name]
        if s["count"] <= 0:
            return 0.0
        return 1000.0 * s["total"] / s["count"]

    def _track_sub_max_ms(self, name):
        return 1000.0 * self._track_sub_stats[name]["max"]

    def _format_stage_profile(self):
        with self._prof_lock:
            return (
                "{} Stage avg(ms): ".format(self.tracker_name) +
                "input={:.2f}({}) pre={:.2f}({}) init={:.2f}({}) track={:.2f}({}) yolo={:.2f}({}) post={:.2f}({}) "
                "| max input={:.2f} pre={:.2f} init={:.2f} track={:.2f} yolo={:.2f} post={:.2f}; "
                "track_detail avg(ms): crop={:.2f} pre={:.2f} fwd={:.2f} decode={:.2f} debug={:.2f} total={:.2f} "
                "| track_detail_max(ms): crop={:.2f} pre={:.2f} fwd={:.2f} decode={:.2f} debug={:.2f} total={:.2f}"
            ).format(
                self._stage_avg_ms("input_get"), self._stage_stats["input_get"]["count"],
                self._stage_avg_ms("preprocess"), self._stage_stats["preprocess"]["count"],
                self._stage_avg_ms("init_reinit"), self._stage_stats["init_reinit"]["count"],
                self._stage_avg_ms("track_infer"), self._stage_stats["track_infer"]["count"],
                self._stage_avg_ms("yolo_branch"), self._stage_stats["yolo_branch"]["count"],
                self._stage_avg_ms("post_output"), self._stage_stats["post_output"]["count"],
                self._stage_max_ms("input_get"),
                self._stage_max_ms("preprocess"),
                self._stage_max_ms("init_reinit"),
                self._stage_max_ms("track_infer"),
                self._stage_max_ms("yolo_branch"),
                self._stage_max_ms("post_output"),
                self._track_sub_avg_ms("crop_search"),
                self._track_sub_avg_ms("tensor_preprocess"),
                self._track_sub_avg_ms("network_forward"),
                self._track_sub_avg_ms("decode_and_update"),
                self._track_sub_avg_ms("debug_visual"),
                self._track_sub_avg_ms("total_track"),
                self._track_sub_max_ms("crop_search"),
                self._track_sub_max_ms("tensor_preprocess"),
                self._track_sub_max_ms("network_forward"),
                self._track_sub_max_ms("decode_and_update"),
                self._track_sub_max_ms("debug_visual"),
                self._track_sub_max_ms("total_track"),
            )

    def _maybe_log_profile(self):
        now = time.perf_counter()
        if now - self._last_profile_log_t < self._profile_log_interval:
            return
        self._last_profile_log_t = now
        rospy.loginfo(self._format_stage_profile())

    def _update_total_fps(self, elapsed):
        if elapsed <= 0:
            return
        self._fps_total_time += elapsed
        self._fps_total_frames += 1

    def _update_track_fps(self, elapsed):
        if elapsed <= 0:
            return
        self._fps_track_time += elapsed
        self._fps_track_frames += 1

    def _update_track_yolo_fps(self, elapsed):
        if elapsed <= 0:
            return
        self._fps_track_yolo_time += elapsed
        self._fps_track_yolo_frames += 1

    @staticmethod
    def _avg_fps(frames, total_time):
        if frames <= 0 or total_time <= 0:
            return 0.0
        return frames / total_time

    def _log_fps(self, track_time=None, track_score=None, visible=None):
        track_only_fps = self._avg_fps(self._fps_track_frames, self._fps_track_time)
        track_yolo_fps = self._avg_fps(self._fps_track_yolo_frames, self._fps_track_yolo_time)
        total_fps = self._avg_fps(self._fps_total_frames, self._fps_total_time)
        
        # 计算纯跟踪环节FPS（network_forward部分）
        network_forward_fps = 0.0
        if hasattr(self, '_track_sub_stats') and "network_forward" in self._track_sub_stats:
            stats = self._track_sub_stats["network_forward"]
            if stats["count"] > 0 and stats["total"] > 0:
                network_forward_fps = stats["count"] / stats["total"]

        extra = ""
        if track_time is not None and track_score is not None and visible is not None:
            extra = " track_time={:.3f}s score={:.3f} visible={}".format(track_time, track_score, str(visible))

        rospy.loginfo_throttle(
            1.0,
            "%s FPS: network=%.2f track_only=%.2f track+yolo=%.2f total=%.2f%s",
            self.tracker_name,
            network_forward_fps,
            track_only_fps,
            track_yolo_fps,
            total_fps,
            extra,
        )

    def _publish_empty(self, header, frame_bgr):
        msg = TrackedBoxes()
        msg.header = header
        msg.image_header = header
        self.pred_pub.publish(msg)

        if self.publish_image or self.view_image:
            visual = frame_bgr.copy()
            cv2.putText(
                visual,
                "Waiting for init bbox...",
                (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2,
            )
            if self.view_image:
                cv2.imshow(self.tracker_name, visual)
                cv2.waitKey(1)
            if self.publish_image:
                img_msg = self.bridge.cv2_to_imgmsg(visual, "bgr8")
                img_msg.header = header
                self.image_pub.publish(img_msg)

    def _publish_result(self, header, frame_bgr, state, score, visible):
        x, y, w, h = state
        x2 = x + w
        y2 = y + h

        msg = TrackedBoxes()
        msg.header = header
        msg.image_header = header

        if visible:
            box = TrackedBox()
            box.Class = "0"
            box.track_id = 0
            box.probability = score
            box.xmin = int(x)
            box.ymin = int(y)
            box.xmax = int(x2)
            box.ymax = int(y2)
            msg.bounding_boxes.append(box)

        self.pred_pub.publish(msg)

        if self.publish_image or self.view_image:
            visual = frame_bgr.copy()
            if visible:
                cv2.rectangle(visual, (int(x), int(y)), (int(x2), int(y2)), (0, 255, 0), self.line_thickness)
            else:
                cv2.putText(
                    visual,
                    "Target lost",
                    (20, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 0, 255),
                    2,
                )
            cv2.putText(
                visual,
                "score={:.3f}".format(score),
                (20, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2,
            )
            if self.view_image:
                cv2.imshow(self.tracker_name, visual)
                cv2.waitKey(1)
            if self.publish_image:
                img_msg = self.bridge.cv2_to_imgmsg(visual, "bgr8")
                img_msg.header = header
                self.image_pub.publish(img_msg)

    def _shutdown(self):
        self._running = False
        rospy.loginfo(self._format_stage_profile())


if __name__ == "__main__":
    rospy.init_node("hit", anonymous=True)
    node = HiTRosNode()
    rospy.spin()
    cv2.destroyAllWindows()
