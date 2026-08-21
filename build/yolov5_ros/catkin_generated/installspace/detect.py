#!/usr/bin/env python3

import rospy
import cv2
import torch
import torch.backends.cudnn as cudnn
import numpy as np
np.bool = np.bool_  # 兼容性补丁
from cv_bridge import CvBridge
from pathlib import Path
import os
import sys
import time
import threading
from rostopic import get_topic_type

from sensor_msgs.msg import Image, CompressedImage
from detection_msgs.msg import BoundingBox, BoundingBoxes
from geometry_msgs.msg import Point
from std_msgs.msg import Bool

# add yolov5 submodule to path
FILE = Path(__file__).resolve()
ROOT = FILE.parents[0] / "yolov5"
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))  # add ROOT to PATH
ROOT = Path(os.path.relpath(ROOT, Path.cwd()))  # relative path

# import from yolov5 submodules
from models.common import DetectMultiBackend
from utils.general import (
    check_img_size,
    check_requirements,
    non_max_suppression,
    scale_coords
)
from utils.plots import Annotator, colors
from utils.torch_utils import select_device
from utils.augmentations import letterbox


@torch.no_grad()
class Yolov5Detector:
    def __init__(self):
        # 1. Load parameters
        self.conf_thres = rospy.get_param("~confidence_threshold", 0.5)
        self.iou_thres = rospy.get_param("~iou_threshold", 0.45)
        self.agnostic_nms = rospy.get_param("~agnostic_nms", False)
        self.max_det = rospy.get_param("~maximum_detections", 1000)
        self.classes = rospy.get_param("~classes", None)
        self.line_thickness = rospy.get_param("~line_thickness", 3)
        self.view_image = rospy.get_param("~view_image", False)
        self.publish_image = rospy.get_param("~publish_image", False)
        self.publish_image_async = rospy.get_param("~publish_image_async", True)
        self.enable_timing_stats = rospy.get_param("~enable_timing_stats", False)
        self.timing_log_interval = int(rospy.get_param("~timing_log_interval", 30))
        self.log_fps_stats = rospy.get_param("~log_fps_stats", True)
        self.detection_enabled = rospy.get_param("~initial_enable", True)
        self.detection_enable_topic = rospy.get_param(
            "~detection_enable_topic", "/control/detection_enable"
        )
        self.state_topic = rospy.get_param(
            "~state_topic", "/control/detection_enabled_state"
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.route_enabled = rospy.get_param("~initial_route_enable", True)
        self.input_image_topic = rospy.get_param("~input_image_topic")
        camera_type_param = int(rospy.get_param("~camera_type", -1))
        if camera_type_param in (0, 1):
            self.camera_type = float(camera_type_param)
        else:
            topic_for_infer = self.input_image_topic.lower()
            if "camera1" in topic_for_infer or "tele" in topic_for_infer or "long" in topic_for_infer:
                self.camera_type = 1.0
            else:
                self.camera_type = 0.0
        
        # 核心修改：读取 Launch 文件中的尺寸参数
        self.inference_size_h = int(rospy.get_param("~inference_size_h", 640))
        self.inference_size_w = int(rospy.get_param("~inference_size_w", 640))
        
        # Initialize weights 
        weights = rospy.get_param("~weights", "yolov5s.pt")
        
        # Initialize model
        self.device = select_device(str(rospy.get_param("~device","")))
        rospy.loginfo(f"device: {self.device}")
        
        self.model = DetectMultiBackend(weights, device=self.device, dnn=rospy.get_param("~dnn"), data=rospy.get_param("~data"))
        rospy.loginfo(f"✅ Loaded Model: {weights}")
        rospy.loginfo(f"Model classes: {self.model.names}")

        self.stride, self.names, self.pt, self.jit, self.onnx, self.engine = (
            self.model.stride,
            self.model.names,
            self.model.pt,
            self.model.jit,
            self.model.onnx,
            self.model.engine,
        )
        engine_img_size = self._static_engine_img_size()
        if engine_img_size is not None:
            engine_h, engine_w = engine_img_size
            if (self.inference_size_h, self.inference_size_w) != (engine_h, engine_w):
                rospy.logwarn(
                    "TensorRT engine %s has fixed input %dx%d; overriding requested input %dx%d",
                    weights,
                    engine_w,
                    engine_h,
                    self.inference_size_w,
                    self.inference_size_h,
                )
            self.inference_size_h = engine_h
            self.inference_size_w = engine_w
        
        # Log Inference Size
        rospy.loginfo(f"Inference Size set to: [{self.inference_size_h}, {self.inference_size_w}]")

        # Half precision check
        self.half = rospy.get_param("~half", False)
        self.half &= (
            self.pt or self.jit or self.onnx or self.engine
        ) and self.device.type != "cpu"  
        
        if self.pt or self.jit:
            self.model.model.half() if self.half else self.model.model.float()
        
        cudnn.benchmark = True  
        
        # 核心修改：Warmup 必须严格匹配模型尺寸 (1, 3, h, w)
        # 注意：PyTorch 顺序是 (Batch, Channel, Height, Width)
        self.model.warmup(imgsz=(1, 3, self.inference_size_h, self.inference_size_w))
        
        # Initialize CV_Bridge
        self.bridge = CvBridge()
        self.state_pub = rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
        self.route_state_pub = None
        if self.route_state_topic:
            self.route_state_pub = rospy.Publisher(self.route_state_topic, Bool, queue_size=1, latch=True)
        self.enable_sub = rospy.Subscriber(
            self.detection_enable_topic, Bool, self.handle_enable
        )
        self.route_enable_sub = None
        if self.route_enable_topic:
            self.route_enable_sub = rospy.Subscriber(
                self.route_enable_topic, Bool, self.handle_route_enable
            )
        self.publish_state()

        # Initialize prediction publisher
        self.pred_pub = rospy.Publisher(
            rospy.get_param("~output_topic"), BoundingBoxes, queue_size=10
        )
        
        # Initialize target error publisher（）
        self.publish_target_error = rospy.get_param("~publish_target_error", False)
        self.target_error_topic = rospy.get_param("~target_error_topic", "/gimbal/target_error")
        
        self.error_pub = None
        if self.publish_target_error:
            self.error_pub = rospy.Publisher(
                self.target_error_topic, Point, queue_size=1
            )
            rospy.loginfo(f"✅ Target Error Publisher Enabled: {self.target_error_topic}")
        else:
            rospy.loginfo("ℹ️  Target Error Publisher Disabled")
        
        # Initialize image publisher
        self.output_image_topic = rospy.get_param("~output_image_topic", "")
        if not self.output_image_topic:
            self.output_image_topic = (
                "/tracker_long/result_image" if self.camera_type > 0.5 else "/tracker_short/result_image"
            )
        if self.publish_image:
            self.image_pub = rospy.Publisher(
                self.output_image_topic, Image, queue_size=10
            )
        else:
            self.image_pub = None

        # Asynchronous visual output: keep only the latest frame to avoid
        # blocking the detection callback on draw/encode/publish.
        self.visual_publish_thread = None
        self.visual_publish_cv = threading.Condition()
        self.pending_visual_task = None
        self.stop_visual_publish_thread = False
        if self.publish_image_async and (self.publish_image or self.view_image):
            self.visual_publish_thread = threading.Thread(
                target=self.visualPublishLoop,
                name="yolov5_visual_pub",
                daemon=True,
            )
            self.visual_publish_thread.start()

        # Initialize subscriber
        input_image_type, input_image_topic, _ = get_topic_type(self.input_image_topic, blocking = True)
        rospy.loginfo(
            "Target error camera type: %.0f (topic: %s), result image topic: %s",
            self.camera_type,
            input_image_topic,
            self.output_image_topic,
        )
        self.compressed_input = input_image_type == "sensor_msgs/CompressedImage"
        
        # buff_size increased to handle large images better
        if self.compressed_input:
            self.image_sub = rospy.Subscriber(
                input_image_topic, CompressedImage, self.callback, queue_size=10, buff_size=2**24
            )
        else:
            self.image_sub = rospy.Subscriber(
                input_image_topic, Image, self.callback, queue_size=10, buff_size=2**24
            )
            
        # FPS Counter variables
        self.frame_count = 0
        self.start_time = time.time()
        self.last_callback_end_time = None
        self._reset_timing_stats()

    def effective_detection_enabled(self):
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def reset_fps_counter(self):
        self.frame_count = 0
        self.start_time = time.time()

    def _reset_timing_stats(self):
        self.timing_count = 0
        self.timing_sums_ms = {
            "decode": 0.0,
            "preprocess": 0.0,
            "letterbox": 0.0,
            "tensorize": 0.0,
            "h2d": 0.0,
            "infer": 0.0,
            "nms": 0.0,
            "postprocess": 0.0,
            "publish": 0.0,
            "total": 0.0,
        }
        self.timing_last_ms = dict(self.timing_sums_ms)

    def _cuda_sync(self):
        if self.device.type != "cpu":
            torch.cuda.synchronize(self.device)

    def _static_engine_img_size(self):
        if not self.engine or getattr(self.model, "dynamic", False):
            return None
        bindings = getattr(self.model, "bindings", None)
        input_name = getattr(self.model, "trt_input_name", None)
        if not bindings or not input_name or input_name not in bindings:
            return None
        shape = tuple(getattr(bindings[input_name], "shape", ()))
        if len(shape) != 4:
            return None
        h, w = int(shape[2]), int(shape[3])
        if h <= 0 or w <= 0:
            return None
        return h, w

    def shutdown(self):
        if self.visual_publish_thread is not None:
            with self.visual_publish_cv:
                self.stop_visual_publish_thread = True
                self.visual_publish_cv.notify_all()
            self.visual_publish_thread.join(timeout=1.0)

    def _record_timing(self, **timings_ms):
        if not self.enable_timing_stats:
            return
        self.timing_count += 1
        for key, value in timings_ms.items():
            if key in self.timing_sums_ms:
                self.timing_sums_ms[key] += value
                self.timing_last_ms[key] = value

        if self.timing_log_interval > 0 and self.timing_count % self.timing_log_interval == 0:
            avg = {
                key: self.timing_sums_ms[key] / max(1, self.timing_count)
                for key in self.timing_sums_ms
            }
            rospy.loginfo(
                "Timing[%d] ms avg decode=%.2f preprocess=%.2f(letterbox=%.2f tensor=%.2f h2d=%.2f) infer=%.2f nms=%.2f post=%.2f publish=%.2f total=%.2f | last infer=%.2f total=%.2f",
                self.timing_count,
                avg["decode"],
                avg["preprocess"],
                avg["letterbox"],
                avg["tensorize"],
                avg["h2d"],
                avg["infer"],
                avg["nms"],
                avg["postprocess"],
                avg["publish"],
                avg["total"],
                self.timing_last_ms["infer"],
                self.timing_last_ms["total"],
            )

    def publish_state(self):
        self.state_pub.publish(Bool(data=self.detection_enabled))
        if self.route_state_pub is not None:
            self.route_state_pub.publish(Bool(data=self.effective_detection_enabled()))

    def handle_enable(self, msg):
        was_effective = self.effective_detection_enabled()
        self.detection_enabled = bool(msg.data)
        is_effective = self.effective_detection_enabled()
        if is_effective and not was_effective:
            self.reset_fps_counter()
        self.publish_state()
        rospy.loginfo(
            "Streaming YOLO detection gate %s",
            "enabled" if self.detection_enabled else "disabled",
        )

    def handle_route_enable(self, msg):
        was_effective = self.effective_detection_enabled()
        self.route_enabled = bool(msg.data)
        is_effective = self.effective_detection_enabled()
        if is_effective and not was_effective:
            self.reset_fps_counter()
        self.publish_state()
        # rospy.loginfo(
        #     "Streaming YOLO route gate %s",
        #     "enabled" if self.route_enabled else "disabled",
        # )

    def callback(self, data):  
        """adapted from yolov5/detect.py"""
        callback_start_time = time.time()
        if self.last_callback_end_time is not None:
            self.cb_time = (callback_start_time - self.last_callback_end_time) * 1000.0
            pass
            # rospy.loginfo(
            #     "Callback idle interval: %.2f ms",
            #     self.cb_time,
            # )

        try:
            start_time = time.time()
            total_t0 = time.perf_counter()
            effective_detection_enabled = self.effective_detection_enabled()

            if not effective_detection_enabled and not self.view_image and not self.publish_image:
                empty_boxes = BoundingBoxes()
                empty_boxes.header = data.header
                empty_boxes.image_header = data.header
                self.pred_pub.publish(empty_boxes)
                return

            # Decode Image
            t0 = time.perf_counter()
            if self.compressed_input:
                im = self.bridge.compressed_imgmsg_to_cv2(data, desired_encoding="bgr8")
            else:
                im = self.bridge.imgmsg_to_cv2(data, desired_encoding="bgr8")
            decode_ms = (time.perf_counter() - t0) * 1000.0

            if not effective_detection_enabled:
                empty_boxes = BoundingBoxes()
                empty_boxes.header = data.header
                empty_boxes.image_header = data.header
                self.pred_pub.publish(empty_boxes)

                if self.view_image:
                    cv2.imshow(str(0), im)
                    cv2.waitKey(1)
                if self.publish_image:
                    if self.publish_image_async:
                        self.submitVisualTask(("raw", im.copy()))
                    else:
                        self.image_pub.publish(self.bridge.cv2_to_imgmsg(im, "bgr8"))
                self._record_timing(
                    decode=decode_ms,
                    preprocess=0.0,
                    letterbox=0.0,
                    tensorize=0.0,
                    h2d=0.0,
                    infer=0.0,
                    nms=0.0,
                    postprocess=0.0,
                    publish=0.0,
                    total=(time.perf_counter() - total_t0) * 1000.0,
                )
                return
            
            # Preprocess
            t0 = time.perf_counter()
            im, im0 = self.preprocess(im)
            letterbox_ms = (time.perf_counter() - t0) * 1000.0
            
            # Run inference
            t0 = time.perf_counter()
            im = torch.from_numpy(im)
            tensorize_ms = (time.perf_counter() - t0) * 1000.0

            t0 = time.perf_counter()
            im = im.to(self.device)
            # self._cuda_sync()
            h2d_ms = (time.perf_counter() - t0) * 1000.0

            t0 = time.perf_counter()
            im = im.half() if self.half else im.float()
            im /= 255
            if len(im.shape) == 3:
                im = im[None]
            # self._cuda_sync()
            infer_t0 = time.perf_counter()
            pred = self.model(im, augment=False, visualize=False)
            # self._cuda_sync()
            infer_ms = (time.perf_counter() - infer_t0) * 1000.0
            tensor_math_ms = (time.perf_counter() - t0) * 1000.0 - infer_ms
            preprocess_ms = letterbox_ms + tensorize_ms + h2d_ms + tensor_math_ms
            
            # NMS
            t0 = time.perf_counter()
            pred = non_max_suppression(
                pred, self.conf_thres, self.iou_thres, self.classes, self.agnostic_nms, max_det=self.max_det
            )
            #self._cuda_sync()
            nms_ms = (time.perf_counter() - t0) * 1000.0
            
            # Process predictions 
            t0 = time.perf_counter()
            det = pred[0].cpu().numpy()
            
            bounding_boxes = BoundingBoxes()
            bounding_boxes.header = data.header
            bounding_boxes.image_header = data.header
            
            draw_boxes = self.publish_image or self.view_image

            # Target error initialization
            target_point = None
            
            if len(det):
                # Rescale boxes from img_size to im0 size
                det[:, :4] = scale_coords(im.shape[2:], det[:, :4], im0.shape).round()

                # Image center (current image resolution)
                im0_h, im0_w = im0.shape[:2]
                img_center_x = im0_w / 2.0
                img_center_y = im0_h / 2.0
                
                # Target resolution for error mapping (1920x1080)
                target_w = 1920.0
                target_h = 1080.0
                
                # Calculate scale factors
                scale_x = target_w / im0_w
                scale_y = target_h / im0_h

                # Write results
                for *xyxy, conf, cls in reversed(det):
                    c = int(cls)
                    
                    # 1. Fill ROS Message (Always do this)
                    bounding_box = BoundingBox()
                    bounding_box.Class = self.names[c]
                    bounding_box.probability = conf 
                    bounding_box.xmin = int(xyxy[0])
                    bounding_box.ymin = int(xyxy[1])
                    bounding_box.xmax = int(xyxy[2])
                    bounding_box.ymax = int(xyxy[3])
                    bounding_boxes.bounding_boxes.append(bounding_box)

                    # Calculate box center
                    box_center_x = (xyxy[0] + xyxy[2]) / 2.0
                    box_center_y = (xyxy[1] + xyxy[3]) / 2.0
                    
                    # Calculate error in current resolution
                    error_x_raw = box_center_x - img_center_x
                    error_y_raw = box_center_y - img_center_y
                    
                    # Map error to 1920x1080 resolution
                    error_x_mapped = error_x_raw * scale_x
                    error_y_mapped = error_y_raw * scale_y
                    
                    # Create target error message (use the last/highest confidence detection)
                    target_point = Point()
                    target_point.x = error_x_mapped
                    target_point.y = error_y_mapped
                    target_point.z = self.camera_type  # 0=short, 1=long

                # Log detections (Throttled to avoid spam)
                det_info = [f"{self.names[int(cls)]}:{conf:.2f}" for *_, conf, cls in reversed(det)]
                rospy.loginfo_throttle(1.0, f"[YOLO] Detected: {', '.join(det_info)}")
            postprocess_ms = (time.perf_counter() - t0) * 1000.0

            # Publish prediction (Always)
            t0 = time.perf_counter()
            self.pred_pub.publish(bounding_boxes)
            
            # Publish target error (if enabled and detection exists)
            if target_point is not None and self.publish_target_error and self.error_pub:
                self.error_pub.publish(target_point)

            # Publish & visualize images (Only if parameter enabled)
            if draw_boxes:
                if self.publish_image_async:
                    det_for_visual = det.copy() if len(det) else None
                    self.submitVisualTask(("detections", im0.copy(), det_for_visual))
                else:
                    visual_img = self.renderVisualImage(im0, det if len(det) else None)
                    self.publishVisualImage(visual_img)
            publish_ms = (time.perf_counter() - t0) * 1000.0
            total_ms = (time.perf_counter() - total_t0) * 1000.0
            self._record_timing(
                decode=decode_ms,
                preprocess=preprocess_ms,
                letterbox=letterbox_ms,
                tensorize=tensorize_ms + tensor_math_ms,
                h2d=h2d_ms,
                infer=infer_ms,
                nms=nms_ms,
                postprocess=postprocess_ms,
                publish=publish_ms,
                total=total_ms,
            )
            
            # FPS Calculation
            self.frame_count += 1
            
            if self.log_fps_stats and self.frame_count % 30 == 0:
                elapsed = time.time() - self.start_time
                if elapsed > 0:
                    fps = self.frame_count / elapsed
                    rospy.loginfo(f"Detector FPS: {fps:.1f}")
                    # fps2 = 1.0 / (time.time() - start_time)
                    # rospy.loginfo(f"Pure Detector FPS: {fps2:.1f}")
                    # Reset periodically to keep average fresh
                    if self.frame_count > 300:
                        self.frame_count = 0
                        self.start_time = time.time()
                    
                    rospy.loginfo(
                        "Callback idle interval: %.2f ms",
                        self.cb_time,
                    )
        finally:
            self.last_callback_end_time = time.time()

    def preprocess(self, img):
        """
        Adapted from yolov5/utils/datasets.py LoadStreams class
        """
        img0 = img.copy()
        
        # 核心修改：强制使用 launch 文件指定的 h 和 w
        # 并且 auto=False 强制 TensorRT 兼容模式
        target_size = (self.inference_size_h, self.inference_size_w)
        
        img = np.array([letterbox(img, target_size, stride=self.stride, auto=False)[0]])
        
        # Convert
        img = img[..., ::-1].transpose((0, 3, 1, 2))  # BGR to RGB, BHWC to BCHW
        img = np.ascontiguousarray(img)

        return img, img0 

    def submitVisualTask(self, task):
        if self.visual_publish_thread is None:
            return
        with self.visual_publish_cv:
            self.pending_visual_task = task
            self.visual_publish_cv.notify()

    def visualPublishLoop(self):
        while True:
            with self.visual_publish_cv:
                self.visual_publish_cv.wait_for(
                    lambda: self.pending_visual_task is not None or self.stop_visual_publish_thread
                )
                if self.stop_visual_publish_thread:
                    break
                task = self.pending_visual_task
                self.pending_visual_task = None

            try:
                if task[0] == "raw":
                    _, img = task
                    self.publishVisualImage(img)
                elif task[0] == "detections":
                    _, img, det = task
                    visual_img = self.renderVisualImage(img, det)
                    self.publishVisualImage(visual_img)
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "Visual publish failed: %s", exc)

    def renderVisualImage(self, im0, det):
        if det is None or len(det) == 0:
            return im0

        annotator = Annotator(im0, line_width=self.line_thickness, example=str(self.names))
        for *xyxy, conf, cls in reversed(det):
            c = int(cls)
            label = f"{self.names[c]} {conf:.2f}"
            annotator.box_label(xyxy, label, color=colors(c, True))
        return annotator.result()

    def publishVisualImage(self, img):
        if self.view_image:
            cv2.imshow(str(0), img)
            cv2.waitKey(1)
        if self.publish_image and self.image_pub is not None:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(img, "bgr8"))


if __name__ == "__main__":
    check_requirements(exclude=("tensorboard", "thop"))
    rospy.init_node("yolov5", anonymous=True)
    detector = Yolov5Detector()
    rospy.on_shutdown(detector.shutdown)
    rospy.spin()
