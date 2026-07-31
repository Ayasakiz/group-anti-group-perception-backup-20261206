#!/usr/bin/env python3

import rospy
import cv2
import torch
import numpy as np
from cv_bridge import CvBridge
from pathlib import Path
import sys
import warnings
from std_msgs.msg import Bool

# Suppress warnings
warnings.filterwarnings("ignore")

# Import custom messages and services
from kcf_csrt_track_dual.msg import YoloResult, YoloDetection
from kcf_csrt_track_dual.srv import YoloDetect, YoloDetectResponse

# Setup YOLO Path
FILE = Path(__file__).resolve()
# 脚本路径：catkin_ws/src/kcf_csrt_track_dual/scripts/yolo_service_node.py
# parents[2] = catkin_ws/src
WORKSPACE_SRC = FILE.parents[2]
YOLOV5_PATH = WORKSPACE_SRC / "yolov5_ros" / "src" / "yolov5"

if YOLOV5_PATH.exists():
    sys.path.append(str(YOLOV5_PATH))
else:
    rospy.logwarn(f"YOLOv5 path not found: {YOLOV5_PATH}")

try:
    from models.common import DetectMultiBackend
    from utils.general import non_max_suppression, scale_coords, check_img_size
    from utils.augmentations import letterbox
    from utils.torch_utils import select_device
except ImportError as e:
    rospy.logerr(f"YOLO Import Error: {e}")

class YoloServiceNode:
    def __init__(self):
        rospy.init_node("yolo_service_node", anonymous=True)

        # Parameters
        self.conf_thres = rospy.get_param("~confidence_threshold", 0.5)
        self.iou_thres = rospy.get_param("~iou_threshold", 0.45)
        self.agnostic_nms = rospy.get_param("~agnostic_nms", True)
        self.max_det = rospy.get_param("~maximum_detections", 1000)
        self.classes = rospy.get_param("~classes", None)
        self.detection_enabled = rospy.get_param("~initial_enable", True)
        self.detection_enable_topic = rospy.get_param(
            "~detection_enable_topic", "/control/detection_enable"
        )
        self.state_topic = rospy.get_param(
            "~state_topic", "/control/detection_enabled_state"
        )
        
        weights = rospy.get_param("~weights", "yolov5s.pt")
        data_yaml = rospy.get_param("~data", "data.yaml")
        
        # Load Model
        self.device = select_device(str(rospy.get_param("~device", "0")))
        self.model = DetectMultiBackend(weights, device=self.device, dnn=False, data=data_yaml)
        self.stride, self.names, self.pt = self.model.stride, self.model.names, self.model.pt
        
        self.img_size = [rospy.get_param("~inference_size_h", 640), rospy.get_param("~inference_size_w", 640)]
        self.img_size = check_img_size(self.img_size, s=self.stride)

        # Half precision
        self.half = rospy.get_param("~half", False)
        self.half &= (self.pt or self.model.jit or self.model.onnx or self.model.engine) and self.device.type != "cpu"
        if self.pt or self.model.jit:
            self.model.model.half() if self.half else self.model.model.float()
            
        self.model.warmup(imgsz=(1, 3, self.img_size[0], self.img_size[1]))
        self.bridge = CvBridge()
        self.state_pub = rospy.Publisher(self.state_topic, Bool, queue_size=1, latch=True)
        self.enable_sub = rospy.Subscriber(
            self.detection_enable_topic, Bool, self.handle_enable
        )
        self.publish_state()

        # [KEY CHANGE] Service Server instead of Publisher
        self.service = rospy.Service('/yolo/detect_on_demand', YoloDetect, self.handle_request)
        
        rospy.loginfo("YOLO On-Demand Service Ready!")
        rospy.loginfo(
            "YOLO detection gate: %s (topic: %s)",
            "ENABLED" if self.detection_enabled else "DISABLED",
            self.detection_enable_topic,
        )

    def publish_state(self):
        self.state_pub.publish(Bool(data=self.detection_enabled))

    def handle_enable(self, msg):
        self.detection_enabled = bool(msg.data)
        self.publish_state()
        rospy.loginfo(
            "YOLO detection gate %s",
            "enabled" if self.detection_enabled else "disabled",
        )

    def handle_request(self, req):
        if not self.detection_enabled:
            return YoloDetectResponse()

        # 1. Convert ROS Image to CV2
        try:
            im = self.bridge.imgmsg_to_cv2(req.image_input, "bgr8")
        except Exception as e:
            rospy.logerr(f"CV Bridge Error: {e}")
            return YoloDetectResponse()

        # 2. Preprocess
        img = letterbox(im, self.img_size, stride=self.stride, auto=self.pt)[0]
        img = img.transpose((2, 0, 1))[::-1]
        img = np.ascontiguousarray(img)
        img = torch.from_numpy(img).to(self.device)
        img = img.half() if self.half else img.float()
        img /= 255.0
        if len(img.shape) == 3:
            img = img[None]

        # 3. Inference
        pred = self.model(img, augment=False, visualize=False)
        pred = non_max_suppression(pred, self.conf_thres, self.iou_thres, self.classes, self.agnostic_nms, max_det=self.max_det)

        # 4. Pack Response
        yolo_result = YoloResult()
        yolo_result.header = req.image_input.header
        yolo_result.detections = []

        for i, det in enumerate(pred):
            if len(det):
                det[:, :4] = scale_coords(img.shape[2:], det[:, :4], im.shape).round()
                for *xyxy, conf, cls in reversed(det):
                    coords = []
                    for value in xyxy:
                        if hasattr(value, "detach"):
                            value = value.detach().cpu().item()
                        coords.append(float(value))
                    coords = np.asarray(coords, dtype=np.float32)
                    conf_f = float(conf.detach().cpu().item() if hasattr(conf, "detach") else conf)
                    cls_f = float(cls.detach().cpu().item() if hasattr(cls, "detach") else cls)
                    if not np.isfinite(coords).all() or not np.isfinite(conf_f) or not np.isfinite(cls_f):
                        rospy.logwarn_throttle(1.0, "YOLO service dropped non-finite detection")
                        continue

                    x1, y1, x2, y2 = [int(v) for v in coords]
                    x1 = max(0, min(im.shape[1] - 1, x1))
                    y1 = max(0, min(im.shape[0] - 1, y1))
                    x2 = max(0, min(im.shape[1], x2))
                    y2 = max(0, min(im.shape[0], y2))
                    if x2 <= x1 or y2 <= y1:
                        rospy.logwarn_throttle(1.0, "YOLO service dropped degenerate detection box")
                        continue

                    detection = YoloDetection()
                    detection.x = x1
                    detection.y = y1
                    detection.w = x2 - x1
                    detection.h = y2 - y1
                    detection.confidence = conf_f
                    detection.class_id = int(cls_f)
                    yolo_result.detections.append(detection)

        return YoloDetectResponse(yolo_result)

if __name__ == "__main__":
    YoloServiceNode()
    rospy.spin()
