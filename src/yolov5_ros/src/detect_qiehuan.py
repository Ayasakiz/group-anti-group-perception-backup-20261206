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
from rostopic import get_topic_type

from sensor_msgs.msg import Image, CompressedImage
from detection_msgs.msg import BoundingBox, BoundingBoxes
from geometry_msgs.msg import PoseArray, Pose, Point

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
        
        # 核心修改：读取 Launch 文件中的尺寸参数
        self.inference_size_h = rospy.get_param("~inference_size_h", 640)
        self.inference_size_w = rospy.get_param("~inference_size_w", 640)
        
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
        self.model.warmup(imgsz=(1, 3, self.inference_size_h, self.inference_size_w))
        
        # Initialize CV_Bridge
        self.bridge = CvBridge()

        # Initialize prediction publisher
        self.pred_pub = rospy.Publisher(
            rospy.get_param("~output_topic"), BoundingBoxes, queue_size=10
        )

        # Initialize center publisher
        self.center_pub = rospy.Publisher(
            rospy.get_param("~output_center_topic", "/yolov5/center_coords"), PoseArray, queue_size=10
        )
        
        # --- [NEW] Initialize target error publisher (Configurable) ---
        self.publish_target_error = rospy.get_param("~publish_target_error", True)
        self.target_error_topic = rospy.get_param("~target_error_topic", "/gimbal/target_error")
        
        self.error_pub = None
        if self.publish_target_error:
            self.error_pub = rospy.Publisher(
                self.target_error_topic, Point, queue_size=1
            )
            rospy.loginfo(f"Target Error Publisher Enabled on: {self.target_error_topic}")
        else:
            rospy.loginfo("Target Error Publisher Disabled.")
        # --------------------------------------------------------------
        
        # Initialize image publisher
        if self.publish_image:
            self.image_pub = rospy.Publisher(
                rospy.get_param("~output_image_topic"), Image, queue_size=10
            )

        # Initialize subscriber
        input_image_type, input_image_topic, _ = get_topic_type(rospy.get_param("~input_image_topic"), blocking = True)
        self.compressed_input = input_image_type == "sensor_msgs/CompressedImage"
        
        # buff_size increased to handle large images better
        if self.compressed_input:
            self.image_sub = rospy.Subscriber(
                input_image_topic, CompressedImage, self.callback, queue_size=1, buff_size=2**24
            )
        else:
            self.image_sub = rospy.Subscriber(
                input_image_topic, Image, self.callback, queue_size=1, buff_size=2**24
            )
            
        # FPS Counter variables
        self.frame_count = 0
        self.start_time = time.time()

    def callback(self, data):  
        """adapted from yolov5/detect.py"""
        
        # Decode Image
        if self.compressed_input:
            im = self.bridge.compressed_imgmsg_to_cv2(data, desired_encoding="bgr8")
        else:
            im = self.bridge.imgmsg_to_cv2(data, desired_encoding="bgr8")
        
        # Save original shape for scaling coordinates later (needed even if we don't keep im0)
        im_shape = im.shape

        # Preprocess
        # Optimization: Only copy original image if we need to draw
        draw_boxes = self.publish_image or self.view_image
        if draw_boxes:
            im, im0 = self.preprocess(im, return_im0=True)
        else:
            im, _ = self.preprocess(im, return_im0=False)
            im0 = None # Not needed
        
        # Run inference
        im = torch.from_numpy(im).to(self.device) 
        im = im.half() if self.half else im.float()
        im /= 255
        if len(im.shape) == 3:
            im = im[None]
            
        pred = self.model(im, augment=False, visualize=False)
        
        # NMS
        pred = non_max_suppression(
            pred, self.conf_thres, self.iou_thres, self.classes, self.agnostic_nms, max_det=self.max_det
        )
        
        # Process predictions 
        det = pred[0].cpu().numpy()
        
        bounding_boxes = BoundingBoxes()
        bounding_boxes.header = data.header
        bounding_boxes.image_header = data.header
        
        pose_array = PoseArray()
        pose_array.header = data.header
        
        # Optimization: Only initialize Annotator if we are actually going to draw
        draw_boxes = self.publish_image or self.view_image
        annotator = None
        if draw_boxes:
            annotator = Annotator(im0, line_width=self.line_thickness, example=str(self.names))

        target_point = None
        if len(det):
            # Rescale boxes from img_size to im0 size
            det[:, :4] = scale_coords(im.shape[2:], det[:, :4], im_shape).round()

            # Image center
            im0_h, im0_w = im_shape[:2]
            img_center_x = im0_w / 2.0
            img_center_y = im0_h / 2.0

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

                # Calculate center relative to image center
                box_center_x = (xyxy[0] + xyxy[2]) / 2.0
                box_center_y = (xyxy[1] + xyxy[3]) / 2.0
                
                pose = Pose()
                pose.position.x = float(box_center_x - img_center_x)
                pose.position.y = float(box_center_y - img_center_y)
                pose.orientation.w = 1.0 
                pose_array.poses.append(pose)

                # Capture the best target (last in reversed list is highest confidence)
                # Note: This logic assumes the last one is the one we want for gimbal control
                target_point = Point()
                target_point.x = pose.position.x
                target_point.y = pose.position.y
                target_point.z = 0.0

                # 2. Draw on Image (Only if parameter enabled)
                if draw_boxes and annotator:
                    label = f"{self.names[c]} {conf:.2f}"
                    annotator.box_label(xyxy, label, color=colors(c, True))      

            # Log detections (Throttled to avoid spam)
            det_info = [f"{self.names[int(cls)]}:{conf:.2f}" for *_, conf, cls in reversed(det)]
            rospy.loginfo_throttle(1.0, f"[YOLO] Detected: {', '.join(det_info)}")

            # Specific log for Airplanes
            planes = [conf for *_, conf, cls in reversed(det) if 'plane' in self.names[int(cls)].lower()]
            if planes:
                rospy.loginfo_throttle(1.0, f"✈️ Airplanes Detected: {len(planes)} | Confidence: {[f'{x:.2f}' for x in planes]}")

        # Publish prediction (Always)
        self.pred_pub.publish(bounding_boxes)
        self.center_pub.publish(pose_array)
        
        # --- [NEW] Publish Target Error (Configurable) ---
        if target_point and self.publish_target_error and self.error_pub:
            self.error_pub.publish(target_point)
        # -------------------------------------------------

        # Publish & visualize images (Only if parameter enabled)
        if draw_boxes and annotator:
            im0 = annotator.result()
            if self.view_image:
                cv2.imshow(str(0), im0)
                cv2.waitKey(1)
            if self.publish_image:
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(im0, "bgr8"))
        
        # FPS Calculation
        self.frame_count += 1
        if self.frame_count % 30 == 0:
            elapsed = time.time() - self.start_time
            if elapsed > 0:
                fps = self.frame_count / elapsed
                rospy.loginfo(f"Detector FPS: {fps:.1f}")
                # Reset periodically to keep average fresh
                if self.frame_count > 300:
                    self.frame_count = 0
                    self.start_time = time.time()

    def preprocess(self, img, return_im0=True):
        """
        Adapted from yolov5/utils/datasets.py LoadStreams class
        """
        if return_im0:
            img0 = img.copy()
        else:
            img0 = None
        
        # 核心修改：强制使用 launch 文件指定的 h 和 w
        target_size = (self.inference_size_h, self.inference_size_w)
        
        img = np.array([letterbox(img, target_size, stride=self.stride, auto=False)[0]])
        
        # Convert
        img = img[..., ::-1].transpose((0, 3, 1, 2))  # BGR to RGB, BHWC to BCHW
        img = np.ascontiguousarray(img)

        return img, img0 


if __name__ == "__main__":
    check_requirements(exclude=("tensorboard", "thop"))
    rospy.init_node("yolov5", anonymous=True)
    detector = Yolov5Detector()
    rospy.spin()