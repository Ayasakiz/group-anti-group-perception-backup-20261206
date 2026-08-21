#!/usr/bin/env python3
"""Generic embedded YOLO detector for packages without a ROS detect.py node."""

from __future__ import annotations

import os
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np

np.bool = np.bool_

import rospy
import torch.backends.cudnn as cudnn
from cv_bridge import CvBridge
from detection_msgs.msg import BoundingBox, BoundingBoxes
from geometry_msgs.msg import Point
from rostopic import get_topic_type
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from integrated_two_stage_detector_node import EmbeddedYolo, _load_yolov5_modules
from assoc_topics import DEFAULT_TOPICS


class EmbeddedYoloDetectorNode:
    def __init__(self) -> None:
        topics = DEFAULT_TOPICS
        self.yolo_pkg = rospy.get_param("~yolo_pkg", "yolov6_ros")
        self.modules = _load_yolov5_modules(self.yolo_pkg)
        self.input_image_topic = rospy.get_param("~input_image_topic")
        self.output_topic = rospy.get_param("~output_topic")
        self.output_image_topic = rospy.get_param("~output_image_topic", "")

        self.conf_thres = float(rospy.get_param("~confidence_threshold", 0.5))
        self.iou_thres = float(rospy.get_param("~iou_threshold", 0.45))
        self.agnostic_nms = self._as_bool(rospy.get_param("~agnostic_nms", False))
        self.max_det = int(rospy.get_param("~maximum_detections", 1000))
        self.classes = rospy.get_param("~classes", None)
        self.line_thickness = int(rospy.get_param("~line_thickness", 3))
        self.view_image = self._as_bool(rospy.get_param("~view_image", False))
        self.publish_image = self._as_bool(rospy.get_param("~publish_image", False))
        self.publish_image_async = self._as_bool(
            rospy.get_param("~publish_image_async", True)
        )
        self.enable_timing_stats = self._as_bool(
            rospy.get_param("~enable_timing_stats", False)
        )
        self.timing_log_interval = max(
            1, int(rospy.get_param("~timing_log_interval", 30))
        )
        self.log_fps_stats = self._as_bool(rospy.get_param("~log_fps_stats", True))
        self.log_model_config = self._as_bool(rospy.get_param("~log_model_config", True))
        self.log_detections = self._as_bool(rospy.get_param("~log_detections", False))
        self.log_detection_every_n = max(
            1, int(rospy.get_param("~log_detection_every_n", 60))
        )
        self.log_detection_max_boxes = int(
            rospy.get_param("~log_detection_max_boxes", 5)
        )
        self.tph_log_to_file = self._as_bool(rospy.get_param("~tph_log_to_file", False))
        self.tph_log_dir = str(
            rospy.get_param("~tph_log_dir", "/home/ubuntu/catkin_ws/tmp")
        )
        self.tph_log_prefix = str(rospy.get_param("~tph_log_prefix", "embedded"))
        self.tph_log_file = None
        self.tph_log_path = ""
        self.tph_log_lock = threading.Lock()
        self._open_tph_log_file()

        self.detection_enabled = self._as_bool(
            rospy.get_param("~initial_enable", True)
        )
        self.detection_enable_topic = rospy.get_param(
            "~detection_enable_topic", topics.control.detection_enable
        )
        self.state_topic = rospy.get_param(
            "~state_topic", topics.control.detection_state
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.route_enabled = self._as_bool(
            rospy.get_param("~initial_route_enable", True)
        )

        camera_type_param = int(rospy.get_param("~camera_type", -1))
        if camera_type_param in (0, 1):
            self.camera_type = float(camera_type_param)
        else:
            topic = self.input_image_topic.lower()
            self.camera_type = 1.0 if (
                "camera1" in topic or "tele" in topic or "long" in topic
            ) else 0.0

        self.bridge = CvBridge()
        self.pred_pub = rospy.Publisher(self.output_topic, BoundingBoxes, queue_size=10)
        self.state_pub = None
        if self.state_topic:
            self.state_pub = rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
        self.route_state_pub = None
        if self.route_state_topic:
            self.route_state_pub = rospy.Publisher(
                self.route_state_topic, Bool, queue_size=1, latch=True
            )

        self.publish_target_error = self._as_bool(
            rospy.get_param("~publish_target_error", False)
        )
        self.target_error_topic = rospy.get_param(
            "~target_error_topic", "detector_target_error"
        )
        self.error_pub = None
        if self.publish_target_error:
            self.error_pub = rospy.Publisher(self.target_error_topic, Point, queue_size=1)

        self.image_pub = None
        if self.publish_image:
            self.image_pub = rospy.Publisher(self.output_image_topic, Image, queue_size=10)

        self.visual_publish_thread = None
        self.visual_publish_cv = threading.Condition()
        self.pending_visual_task = None
        self.stop_visual_publish_thread = False
        if self.publish_image_async and (self.publish_image or self.view_image):
            self.visual_publish_thread = threading.Thread(
                target=self._visual_publish_loop,
                name="embedded_yolo_visual_pub",
                daemon=True,
            )
            self.visual_publish_thread.start()

        device = self.modules["select_device"](str(rospy.get_param("~device", "")))
        cudnn.benchmark = True
        self.model = EmbeddedYolo(
            name="single",
            modules=self.modules,
            weights=rospy.get_param("~weights"),
            data=rospy.get_param("~data", None),
            device=device,
            dnn=self._as_bool(rospy.get_param("~dnn", False)),
            half=self._as_bool(rospy.get_param("~half", False)),
            inference_size_h=int(rospy.get_param("~inference_size_h", 640)),
            inference_size_w=int(rospy.get_param("~inference_size_w", 640)),
            conf_thres=self.conf_thres,
            iou_thres=self.iou_thres,
            agnostic_nms=self.agnostic_nms,
            max_det=self.max_det,
            classes=self.classes,
            letterbox_auto=self._as_bool(rospy.get_param("~letterbox_auto", False)),
            profile_infer=self.enable_timing_stats,
            profile_sync_cuda=True,
            ultralytics_root=rospy.get_param("~ultralytics_root", ""),
        )
        self._log_model_config()

        input_image_type, input_image_topic, _ = get_topic_type(
            self.input_image_topic, blocking=True
        )
        self.compressed_input = input_image_type == "sensor_msgs/CompressedImage"
        msg_type = CompressedImage if self.compressed_input else Image
        rospy.Subscriber(
            input_image_topic,
            msg_type,
            self._cb_image,
            queue_size=1,
            buff_size=2**24,
        )
        rospy.Subscriber(
            self.detection_enable_topic, Bool, self._cb_global_enable, queue_size=1
        )
        if self.route_enable_topic:
            rospy.Subscriber(
                self.route_enable_topic, Bool, self._cb_route_enable, queue_size=1
            )
        rospy.on_shutdown(self._on_shutdown)

        self.frame_count = 0
        self.start_time = time.time()
        self.timing_count = 0
        self.timing_sums_ms = {
            "decode": 0.0,
            "infer": 0.0,
            "postprocess": 0.0,
            "publish": 0.0,
            "total": 0.0,
        }
        self._publish_state()
        rospy.loginfo(
            "[EmbeddedYoloDetector] ready yolo_pkg=%s image=%s output=%s camera_type=%.0f",
            self.yolo_pkg,
            input_image_topic,
            self.output_topic,
            self.camera_type,
        )

    @staticmethod
    def _as_bool(value) -> bool:
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    def _effective_detection_enabled(self) -> bool:
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def _cb_global_enable(self, msg: Bool) -> None:
        self.detection_enabled = bool(msg.data)
        self._publish_state()
        if self._effective_detection_enabled():
            self._reset_fps_counter()

    def _cb_route_enable(self, msg: Bool) -> None:
        self.route_enabled = bool(msg.data)
        self._publish_state()
        if self._effective_detection_enabled():
            self._reset_fps_counter()

    def _publish_state(self) -> None:
        if self.state_pub is not None:
            self.state_pub.publish(Bool(data=bool(self.detection_enabled)))
        if self.route_state_pub is not None:
            self.route_state_pub.publish(Bool(data=self._effective_detection_enabled()))

    def _cb_image(self, msg) -> None:
        total_t0 = time.perf_counter()
        self.frame_count += 1
        frame_seq = self.frame_count
        effective = self._effective_detection_enabled()

        if not effective and not self.view_image and not self.publish_image:
            self._publish_empty(msg.header)
            return

        t0 = time.perf_counter()
        try:
            if self.compressed_input:
                bgr = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[EmbeddedYoloDetector] image decode failed: %s", exc)
            return
        decode_ms = (time.perf_counter() - t0) * 1000.0

        if not effective:
            self._publish_empty(msg.header)
            self._publish_visual_if_needed(bgr, [])
            return

        t0 = time.perf_counter()
        try:
            det = self.model.infer(bgr)
        except Exception as exc:
            rospy.logerr_throttle(2.0, "[EmbeddedYoloDetector] inference failed: %s", exc)
            return
        infer_ms = (time.perf_counter() - t0) * 1000.0

        t0 = time.perf_counter()
        boxes = self._detections_to_boxes(det, msg.header, bgr.shape[:2])
        post_ms = (time.perf_counter() - t0) * 1000.0

        t0 = time.perf_counter()
        self.pred_pub.publish(boxes)
        if self.publish_target_error:
            self._publish_target_error(boxes, bgr.shape[:2])
        self._publish_visual_if_needed(bgr, boxes.bounding_boxes)
        publish_ms = (time.perf_counter() - t0) * 1000.0

        total_ms = (time.perf_counter() - total_t0) * 1000.0
        self._record_timing(
            decode=decode_ms,
            infer=infer_ms,
            postprocess=post_ms,
            publish=publish_ms,
            total=total_ms,
        )
        self._record_fps(len(boxes.bounding_boxes))
        if self._should_log_detections(frame_seq):
            self._log_frame_detections(frame_seq, msg.header, bgr.shape, boxes.bounding_boxes)

    def _detections_to_boxes(self, det, header, img_hw):
        boxes = BoundingBoxes()
        boxes.header = header
        boxes.image_header = header
        H, W = img_hw
        max_x = float(W)
        max_y = float(H)

        for *xyxy, conf, cls in reversed(det):
            c = int(cls)
            box = BoundingBox()
            box.Class = self.model.class_name(c)
            box.probability = float(conf)
            box.xmin = int(round(max(0.0, min(max_x, float(xyxy[0])))))
            box.ymin = int(round(max(0.0, min(max_y, float(xyxy[1])))))
            box.xmax = int(round(max(0.0, min(max_x, float(xyxy[2])))))
            box.ymax = int(round(max(0.0, min(max_y, float(xyxy[3])))))
            if box.xmax > box.xmin and box.ymax > box.ymin:
                boxes.bounding_boxes.append(box)
        return boxes

    def _publish_empty(self, header) -> None:
        empty = BoundingBoxes()
        empty.header = header
        empty.image_header = header
        self.pred_pub.publish(empty)

    def _publish_target_error(self, boxes: BoundingBoxes, img_hw) -> None:
        if self.error_pub is None or not boxes.bounding_boxes:
            return
        H, W = img_hw
        best = max(boxes.bounding_boxes, key=lambda b: float(b.probability))
        cx = 0.5 * (best.xmin + best.xmax)
        cy = 0.5 * (best.ymin + best.ymax)
        msg = Point()
        msg.x = cx - W * 0.5
        msg.y = cy - H * 0.5
        msg.z = self.camera_type
        self.error_pub.publish(msg)

    def _publish_visual_if_needed(self, bgr: np.ndarray, boxes) -> None:
        if not self.view_image and not self.publish_image:
            return
        if self.publish_image_async:
            with self.visual_publish_cv:
                self.pending_visual_task = (bgr.copy(), list(boxes))
                self.visual_publish_cv.notify()
        else:
            self._publish_visual_image(bgr, boxes)

    def _visual_publish_loop(self) -> None:
        while True:
            with self.visual_publish_cv:
                self.visual_publish_cv.wait_for(
                    lambda: self.pending_visual_task is not None
                    or self.stop_visual_publish_thread
                )
                if self.stop_visual_publish_thread:
                    break
                image, boxes = self.pending_visual_task
                self.pending_visual_task = None
            try:
                self._publish_visual_image(image, boxes)
            except Exception as exc:
                rospy.logwarn_throttle(
                    5.0, "[EmbeddedYoloDetector] visual publish failed: %s", exc
                )

    def _publish_visual_image(self, bgr: np.ndarray, boxes) -> None:
        image = bgr
        if boxes:
            image = bgr.copy()
            for box in boxes:
                pt1 = (int(box.xmin), int(box.ymin))
                pt2 = (int(box.xmax), int(box.ymax))
                label = "%s %.2f" % (box.Class, box.probability)
                cv2.rectangle(image, pt1, pt2, (0, 255, 0), max(1, self.line_thickness))
                cv2.putText(
                    image,
                    label,
                    (pt1[0], max(0, pt1[1] - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    1,
                    cv2.LINE_AA,
                )
        if self.view_image:
            cv2.imshow(str(int(self.camera_type)), image)
            cv2.waitKey(1)
        if self.publish_image and self.image_pub is not None:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(image, "bgr8"))

    def _record_timing(self, **timings_ms) -> None:
        if not self.enable_timing_stats:
            return
        self.timing_count += 1
        for key, value in timings_ms.items():
            if key in self.timing_sums_ms:
                self.timing_sums_ms[key] += float(value)
        if self.timing_count % self.timing_log_interval == 0:
            window_count = min(self.timing_log_interval, self.timing_count)
            avg = {
                key: self.timing_sums_ms[key] / max(1, window_count)
                for key in self.timing_sums_ms
            }
            rospy.loginfo(
                "[EmbeddedYoloDetector] Timing[%d] ms avg decode=%.2f infer=%.2f "
                "post=%.2f publish=%.2f total=%.2f",
                self.timing_count,
                avg["decode"],
                avg["infer"],
                avg["postprocess"],
                avg["publish"],
                avg["total"],
            )
            for key in self.timing_sums_ms:
                self.timing_sums_ms[key] = 0.0

    def _record_fps(self, det_count: int) -> None:
        if not self.log_fps_stats or self.frame_count % 30 != 0:
            return
        elapsed = time.time() - self.start_time
        if elapsed <= 0.0:
            return
        rospy.loginfo(
            "[EmbeddedYoloDetector] det=%d fps=%.1f",
            det_count,
            self.frame_count / elapsed,
        )
        if self.frame_count > 300:
            self._reset_fps_counter()

    def _reset_fps_counter(self) -> None:
        self.frame_count = 0
        self.start_time = time.time()

    def _should_log_detections(self, frame_seq: int) -> bool:
        return self.log_detections and frame_seq % self.log_detection_every_n == 0

    def _open_tph_log_file(self) -> None:
        if not self.tph_log_to_file:
            return
        try:
            os.makedirs(self.tph_log_dir, exist_ok=True)
            node_name = rospy.get_name().strip("/").replace("/", "_") or "embedded"
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = "%s_%s_%s_%s.log" % (
                self.tph_log_prefix,
                node_name,
                stamp,
                os.getpid(),
            )
            self.tph_log_path = os.path.join(self.tph_log_dir, filename)
            self.tph_log_file = open(self.tph_log_path, "a", buffering=1)
            self._tph_log_info("[tph] log_file path=%s", self.tph_log_path)
        except Exception as exc:
            self.tph_log_file = None
            self.tph_log_path = ""
            rospy.logwarn_throttle(10.0, "[tph] open embedded log file failed: %s", exc)

    def _close_tph_log_file(self) -> None:
        with self.tph_log_lock:
            log_file = self.tph_log_file
            self.tph_log_file = None
            if log_file is not None:
                try:
                    log_file.close()
                except Exception:
                    pass

    def _write_tph_log_file(self, line: str) -> None:
        log_file = self.tph_log_file
        if log_file is None:
            return
        try:
            now = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            with self.tph_log_lock:
                if self.tph_log_file is not None:
                    self.tph_log_file.write("%s %s\n" % (now, line))
        except Exception as exc:
            rospy.logwarn_throttle(10.0, "[tph] write embedded log file failed: %s", exc)

    @staticmethod
    def _format_tph_line(msg: str, args) -> str:
        if args:
            try:
                return msg % args
            except Exception:
                return "%s %s" % (msg, args)
        return str(msg)

    def _tph_log_info(self, msg: str, *args) -> None:
        line = self._format_tph_line(msg, args)
        rospy.loginfo("%s", line)
        self._write_tph_log_file(line)

    def _log_model_config(self) -> None:
        if not self.log_model_config:
            return
        self._tph_log_info(
            "[tph] embedded_model_config node=%s yolo_pkg=%s weights_file=%s "
            "weights_path=%s backend=%s infer_h=%s infer_w=%s data=%s device=%s "
            "half=%s conf_thres=%.4f iou_thres=%.4f agnostic_nms=%s max_det=%s "
            "classes_filter=%s input_topic=%s output_topic=%s",
            rospy.get_name(),
            self.yolo_pkg,
            os.path.basename(self.model.weights),
            self.model.weights,
            self.model._backend_name(),
            self.model.img_size[0],
            self.model.img_size[1],
            self.model.data,
            self.model.device,
            self.model.half,
            self.model.conf_thres,
            self.model.iou_thres,
            self.model.agnostic_nms,
            self.model.max_det,
            "all" if self.model.classes is None else self.model.classes,
            self.input_image_topic,
            self.output_topic,
        )

    def _log_frame_detections(self, frame_seq: int, header, image_shape, boxes) -> None:
        height, width = image_shape[:2]
        stamp = header.stamp.to_sec() if header.stamp else 0.0
        self._tph_log_info(
            "[tph] frame=%s stamp=%.6f image_w=%s image_h=%s boxes=%s",
            frame_seq,
            stamp,
            width,
            height,
            len(boxes),
        )
        max_boxes = len(boxes) if self.log_detection_max_boxes < 0 else self.log_detection_max_boxes
        for idx, box in enumerate(boxes[:max_boxes]):
            self._tph_log_info(
                "[tph] frame=%s box=%s class=%s conf=%.4f xyxy=(%d,%d,%d,%d)",
                frame_seq,
                idx,
                box.Class,
                box.probability,
                box.xmin,
                box.ymin,
                box.xmax,
                box.ymax,
            )

    def _on_shutdown(self) -> None:
        if self.visual_publish_thread is not None:
            with self.visual_publish_cv:
                self.stop_visual_publish_thread = True
                self.visual_publish_cv.notify_all()
            self.visual_publish_thread.join(timeout=1.0)
        self._close_tph_log_file()


def main() -> None:
    rospy.init_node("embedded_yolo_detector_node")
    EmbeddedYoloDetectorNode()
    rospy.spin()


if __name__ == "__main__":
    main()
