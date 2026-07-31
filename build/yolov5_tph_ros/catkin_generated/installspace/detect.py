#!/usr/bin/env python3

import rospy
import cv2
import torch
import torch.backends.cudnn as cudnn
import numpy as np
np.bool = np.bool_  # compatibility with some TensorRT/NumPy combinations
from cv_bridge import CvBridge
from datetime import datetime
from pathlib import Path
import os
import sys
import threading
from rostopic import get_topic_type

from sensor_msgs.msg import Image, CompressedImage
from detection_msgs.msg import BoundingBox, BoundingBoxes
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
        self.conf_thres = float(rospy.get_param("~confidence_threshold", 0.5))
        self.iou_thres = float(rospy.get_param("~iou_threshold", 0.45))
        self.agnostic_nms = self._as_bool(rospy.get_param("~agnostic_nms", False))
        self.max_det = int(rospy.get_param("~maximum_detections", 1000))
        self.classes = rospy.get_param("~classes", None)
        self.line_thickness = int(rospy.get_param("~line_thickness", 3))
        self.view_image = self._as_bool(rospy.get_param("~view_image", False))
        self.log_model_config = self._as_bool(rospy.get_param("~log_model_config", True))
        self.log_detections = self._as_bool(rospy.get_param("~log_detections", True))
        self.log_detection_every_n = max(1, int(rospy.get_param("~log_detection_every_n", 1)))
        self.log_detection_max_boxes = int(rospy.get_param("~log_detection_max_boxes", -1))
        self.tph_log_to_file = self._as_bool(rospy.get_param("~tph_log_to_file", True))
        self.tph_log_dir = str(rospy.get_param("~tph_log_dir", "/home/ubuntu/catkin_ws/tmp"))
        self.tph_log_prefix = str(rospy.get_param("~tph_log_prefix", "tph"))
        self.tph_log_file = None
        self.tph_log_path = ""
        self.tph_log_lock = threading.Lock()
        self.frame_seq = 0
        self.detection_enabled = self._as_bool(rospy.get_param("~initial_enable", True))
        self.detection_enable_topic = rospy.get_param(
            "~detection_enable_topic", "/control/detection_enable"
        )
        self.state_topic = rospy.get_param(
            "~state_topic", "/control/detection_enabled_state"
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.route_enabled = self._as_bool(rospy.get_param("~initial_route_enable", True))
        self._open_tph_log_file()
        rospy.on_shutdown(self._close_tph_log_file)
        # Initialize weights 
        weights = rospy.get_param("~weights", "yolov5s.pt")
        self.weights = str(weights)
        self.weights_name = os.path.basename(self.weights) or self.weights
        self.data = rospy.get_param("~data", None)
        self.dnn = self._as_bool(rospy.get_param("~dnn", False))
        #rospy.loginfo(f"weights: {self.weights}")
        # Initialize model
        self.device = select_device(str(rospy.get_param("~device","")))
        self._tph_log_info("[tph] device: %s", self.device)
        self.model = DetectMultiBackend(
            weights,
            device=self.device,
            dnn=self.dnn,
            data=self.data,
        )
        self._tph_log_info("[tph] 当前加载的模型路径: %s", weights)
        self._tph_log_info("[tph] Model classes: %s", self.model.names)
        #rospy.loginfo(f"dnn mode: {self.dnn}") 
        self.stride, self.names, self.pt, self.jit, self.onnx, self.engine = (
            self.model.stride,
            self.model.names,
            self.model.pt,
            self.model.jit,
            self.model.onnx,
            self.model.engine,
        )
        
        # Setting inference size
        self.inference_size_h = int(rospy.get_param("~inference_size_h", 640))
        self.inference_size_w = int(rospy.get_param("~inference_size_w", 640))
        self.img_size = [self.inference_size_h, self.inference_size_w]
        self.img_size = check_img_size(self.img_size, s=self.stride)

        # Half
        self.half = self._as_bool(rospy.get_param("~half", False))
        self.half &= (
            self.pt or self.jit or self.onnx or self.engine
        ) and self.device.type != "cpu"  # FP16 supported on limited backends with CUDA
        if self.pt or self.jit:
            self.model.model.half() if self.half else self.model.model.float()
        bs = 1  # batch_size
        cudnn.benchmark = True  # set True to speed up constant image size inference
        self.model.warmup(imgsz=(1, 3, self.img_size[0], self.img_size[1]))  # warmup

        # Initialize prediction publisher
        self.output_topic = rospy.get_param("~output_topic")
        self.pred_pub = rospy.Publisher(
            self.output_topic, BoundingBoxes, queue_size=10
        )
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

        # Initialize image publisher
        self.publish_image = self._as_bool(rospy.get_param("~publish_image", False))
        self.output_image_topic = rospy.get_param("~output_image_topic", "")
        if self.publish_image:
            self.image_pub = rospy.Publisher(
                self.output_image_topic, Image, queue_size=10
            )
        # Initialize CV_Bridge
        self.bridge = CvBridge()

        # Initialize subscriber to Image/CompressedImage topic
        self.input_image_topic = rospy.get_param("~input_image_topic")
        self._log_model_config()
        input_image_type, input_image_topic, _ = get_topic_type(
            self.input_image_topic, blocking=True
        )
        self.compressed_input = input_image_type == "sensor_msgs/CompressedImage"

        if self.compressed_input:
            self.image_sub = rospy.Subscriber(
                input_image_topic, CompressedImage, self.callback, queue_size=1
            )
        else:
            self.image_sub = rospy.Subscriber(
                input_image_topic, Image, self.callback, queue_size=1
            )

    def effective_detection_enabled(self):
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def publish_state(self):
        self.state_pub.publish(Bool(data=bool(self.detection_enabled)))
        if self.route_state_pub is not None:
            self.route_state_pub.publish(Bool(data=self.effective_detection_enabled()))

    def handle_enable(self, msg):
        self.detection_enabled = bool(msg.data)
        self.publish_state()
        self._tph_log_info(
            "[tph] detection gate %s",
            "enabled" if self.detection_enabled else "disabled",
        )

    def handle_route_enable(self, msg):
        self.route_enabled = bool(msg.data)
        self.publish_state()
        self._tph_log_info(
            "[tph] route gate %s",
            "enabled" if self.route_enabled else "disabled",
        )

    def callback(self, data):  
        """adapted from yolov5/detect.py"""
        # print(data.header)
        self.frame_seq += 1
        frame_seq = self.frame_seq
        if not self.effective_detection_enabled() and not self.view_image and not self.publish_image:
            empty_boxes = BoundingBoxes()
            empty_boxes.header = data.header
            empty_boxes.image_header = data.header
            self.pred_pub.publish(empty_boxes)
            return

        if self.compressed_input:
            im = self.bridge.compressed_imgmsg_to_cv2(data, desired_encoding="bgr8")
        else:
            im = self.bridge.imgmsg_to_cv2(data, desired_encoding="bgr8")

        if not self.effective_detection_enabled():
            empty_boxes = BoundingBoxes()
            empty_boxes.header = data.header
            empty_boxes.image_header = data.header
            self.pred_pub.publish(empty_boxes)

            if self.view_image:
                cv2.imshow(str(0), im)
                cv2.waitKey(1)
            if self.publish_image:
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(im, "bgr8"))
            return
        
        self.inference_size_h = int(rospy.get_param("~inference_size_h", self.inference_size_h))
        self.inference_size_w = int(rospy.get_param("~inference_size_w", self.inference_size_w))
        self.img_size = [self.inference_size_h, self.inference_size_w]
        self.img_size = check_img_size(self.img_size, s=self.stride)

        im, im0 = self.preprocess(im)
        # print(im.shape)
        # print(img0.shape)
        # print(img.shape)
        
        # Run inference
        im = torch.from_numpy(im).to(self.device) 
        im = im.half() if self.half else im.float()
        im /= 255
        if len(im.shape) == 3:
            im = im[None]
        pred = self.model(im, augment=False, visualize=False)
        # predicted_class_ids = torch.argmax(pred[0][:, -1], dim=1)
        if isinstance(pred, (list, tuple)):
            pred = pred[0]
        pred = non_max_suppression(
            pred, self.conf_thres, self.iou_thres, self.classes, self.agnostic_nms, max_det=self.max_det
        )
        
        #rospy.loginfo(f"Predictions after NMS: {pred}")#调试用

        ### To-do move pred to CPU and fill BoundingBox messages
        
        # Process predictions 
        det = pred[0].cpu().numpy()
        logged_boxes = [] if self._should_log_detections(frame_seq) else None
        
        bounding_boxes = BoundingBoxes()
        bounding_boxes.header = data.header
        bounding_boxes.image_header = data.header
        
        annotator = Annotator(im0, line_width=self.line_thickness, example=str(self.names))
        if len(det):
            # Rescale boxes from img_size to im0 size
            det[:, :4] = scale_coords(im.shape[2:], det[:, :4], im0.shape).round()

            # Write results
            for *xyxy, conf, cls in reversed(det):
                bounding_box = BoundingBox()
                c = int(cls)
                #rospy.loginfo(f"Model categories: {self.names}")
                #if c != 0: # 如果预测类别不是 'drone'（即类别 ID 不是 0），则跳过
                   #rospy.loginfo(f"Prediction ID: {c}, Prediction Name: {self.names.get(c, 'Unknown')}, Confidence: {conf:.2f}")
                   #continue
                

                #rospy.loginfo(f"Prediction ID: {c}, Prediction Name: {self.names.get(c, 'Unknown')}")  # Add this line
                # Fill in bounding box message
                class_name = self._class_name(c)
                bounding_box.Class = class_name
                bounding_box.probability = float(conf)
                bounding_box.xmin = int(xyxy[0])
                bounding_box.ymin = int(xyxy[1])
                bounding_box.xmax = int(xyxy[2])
                bounding_box.ymax = int(xyxy[3])

                bounding_boxes.bounding_boxes.append(bounding_box)
                if logged_boxes is not None:
                    logged_boxes.append((
                        c,
                        class_name,
                        float(conf),
                        bounding_box.xmin,
                        bounding_box.ymin,
                        bounding_box.xmax,
                        bounding_box.ymax,
                    ))

                # Annotate the image
                if self.publish_image or self.view_image:  # Add bbox to image
                      # integer class
                    label = f"{class_name} {float(conf):.2f}"
                    annotator.box_label(xyxy, label, color=colors(c, True))       

                
                ### POPULATE THE DETECTION MESSAGE HERE

            # Stream results
            im0 = annotator.result()

        if logged_boxes is not None:
            self._log_frame_detections(frame_seq, data, im0.shape, logged_boxes)

        # Publish prediction
        self.pred_pub.publish(bounding_boxes)

        # Publish & visualize images
        if self.view_image:
            cv2.imshow(str(0), im0)
            cv2.waitKey(1)  # 1 millisecond
        if self.publish_image:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(im0, "bgr8"))
    def preprocess(self, img):
        """
        Adapted from yolov5/utils/datasets.py LoadStreams class
        """
        img0 = img.copy()
        img = np.array([letterbox(img, self.img_size, stride=self.stride, auto=self.pt)[0]])
        # Convert
        img = img[..., ::-1].transpose((0, 3, 1, 2))  # BGR to RGB, BHWC to BCHW
        #img = img.transpose((0, 3, 1, 2))
        img = np.ascontiguousarray(img)

        return img, img0 

    @staticmethod
    def _as_bool(value):
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    def _class_name(self, class_id):
        try:
            if isinstance(self.names, dict):
                return str(self.names.get(class_id, class_id))
            if 0 <= class_id < len(self.names):
                return str(self.names[class_id])
        except Exception:
            pass
        return str(class_id)

    def _model_backend_name(self):
        enabled = []
        for flag, name in (
            (self.pt, "pt"),
            (self.jit, "jit"),
            (self.onnx, "onnx"),
            (self.engine, "engine"),
        ):
            if flag:
                enabled.append(name)
        return "+".join(enabled) if enabled else "unknown"

    def _should_log_detections(self, frame_seq):
        return self.log_detections and frame_seq % self.log_detection_every_n == 0

    def _open_tph_log_file(self):
        if not self.tph_log_to_file:
            return
        try:
            os.makedirs(self.tph_log_dir, exist_ok=True)
            node_name = rospy.get_name().strip("/").replace("/", "_") or "detect"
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
            rospy.logwarn_throttle(10.0, "[tph] open tph log file failed: %s" % exc)

    def _close_tph_log_file(self):
        with self.tph_log_lock:
            log_file = self.tph_log_file
            self.tph_log_file = None
            if log_file is not None:
                try:
                    log_file.close()
                except Exception:
                    pass

    def _write_tph_log_file(self, line):
        log_file = self.tph_log_file
        if log_file is None:
            return
        try:
            now = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            with self.tph_log_lock:
                if self.tph_log_file is not None:
                    self.tph_log_file.write("%s %s\n" % (now, line))
        except Exception as exc:
            rospy.logwarn_throttle(10.0, "[tph] write tph log file failed: %s" % exc)

    def _format_tph_line(self, msg, args):
        if args:
            try:
                return msg % args
            except Exception:
                return "%s %s" % (msg, args)
        return str(msg)

    def _tph_log_info(self, msg, *args):
        line = self._format_tph_line(msg, args)
        rospy.loginfo("%s", line)
        self._write_tph_log_file(line)

    def _tph_log_warn_throttle(self, period, msg, *args):
        line = self._format_tph_line(msg, args)
        rospy.logwarn_throttle(period, "%s" % line)
        self._write_tph_log_file(line)

    def _log_model_config(self):
        if not self.log_model_config:
            return
        try:
            self._tph_log_info(
                "[tph] model_config node=%s weights_file=%s weights_path=%s "
                "data=%s backend=%s device=%s half=%s dnn=%s infer_h=%s infer_w=%s "
                "conf_thres=%.4f iou_thres=%.4f agnostic_nms=%s max_det=%s classes_filter=%s "
                "class_names=%s input_topic=%s output_topic=%s publish_image=%s output_image_topic=%s "
                "view_image=%s line_thickness=%s detection_enabled=%s route_enabled=%s "
                "log_detections=%s log_every_n=%s log_max_boxes=%s",
                rospy.get_name(),
                self.weights_name,
                self.weights,
                self.data,
                self._model_backend_name(),
                self.device,
                self.half,
                self.dnn,
                self.img_size[0],
                self.img_size[1],
                self.conf_thres,
                self.iou_thres,
                self.agnostic_nms,
                self.max_det,
                "all" if self.classes is None else self.classes,
                self.names,
                self.input_image_topic,
                self.output_topic,
                self.publish_image,
                self.output_image_topic,
                self.view_image,
                self.line_thickness,
                self.detection_enabled,
                self.route_enabled,
                self.log_detections,
                self.log_detection_every_n,
                self.log_detection_max_boxes,
            )
        except Exception as exc:
            self._tph_log_warn_throttle(10.0, "[tph] model config log failed: %s", exc)

    def _log_frame_detections(self, frame_seq, msg, image_shape, boxes):
        try:
            height, width = image_shape[:2]
            stamp = msg.header.stamp.to_sec() if msg.header.stamp else 0.0
            self._tph_log_info(
                "[tph] frame=%s stamp=%.6f image_w=%s image_h=%s "
                "weights_file=%s boxes=%s conf_thres=%.4f iou_thres=%.4f "
                "agnostic_nms=%s max_det=%s classes_filter=%s infer_h=%s infer_w=%s",
                frame_seq,
                stamp,
                width,
                height,
                self.weights_name,
                len(boxes),
                self.conf_thres,
                self.iou_thres,
                self.agnostic_nms,
                self.max_det,
                "all" if self.classes is None else self.classes,
                self.img_size[0],
                self.img_size[1],
            )

            max_boxes = len(boxes) if self.log_detection_max_boxes < 0 else self.log_detection_max_boxes
            limit = min(len(boxes), max_boxes)
            for idx, (class_id, class_name, conf, xmin, ymin, xmax, ymax) in enumerate(boxes[:limit]):
                self._tph_log_info(
                    "[tph] frame=%s box[%s] cls=%s(%s) conf=%.4f "
                    "xyxy=(%s,%s,%s,%s) wh=(%s,%s)",
                    frame_seq,
                    idx,
                    class_id,
                    class_name,
                    conf,
                    xmin,
                    ymin,
                    xmax,
                    ymax,
                    xmax - xmin,
                    ymax - ymin,
                )
            if len(boxes) > limit:
                self._tph_log_info(
                    "[tph] frame=%s boxes truncated: logged=%s total=%s",
                    frame_seq,
                    limit,
                    len(boxes),
                )
        except Exception as exc:
            self._tph_log_warn_throttle(5.0, "[tph] detection log failed: %s", exc)


if __name__ == "__main__":

    check_requirements(exclude=("tensorboard", "thop"))
    
    rospy.init_node("tph-yolov5", anonymous=True)
    detector = Yolov5Detector()
    
    rospy.spin() 
