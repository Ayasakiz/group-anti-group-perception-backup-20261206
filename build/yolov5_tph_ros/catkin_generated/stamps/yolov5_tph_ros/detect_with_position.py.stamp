#!/usr/bin/env python3

import rospy
import cv2
import torch
import torch.backends.cudnn as cudnn
import numpy as np
from cv_bridge import CvBridge
from pathlib import Path
import os
import sys
from rostopic import get_topic_type

from sensor_msgs.msg import Image, CompressedImage
from detection_msgs.msg import BoundingBox, BoundingBoxes, ObjectRelativePose
# 导入自定义消息（需提前创建）


# 导入云台SDK（根据实际路径调整）
from siyi_sdk import SIYISDK

# 添加yolov5子模块路径
FILE = Path(__file__).resolve()
ROOT = FILE.parents[0] / "yolov5"
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))
ROOT = Path(os.path.relpath(ROOT, Path.cwd()))

# 导入yolov5相关模块
from models.target_position_estimator import TargetPositionEstimator
from models.common import DetectMultiBackend
from utils.general import check_img_size, non_max_suppression, scale_coords
from utils.plots import Annotator, colors
from utils.torch_utils import select_device
from utils.augmentations import letterbox


@torch.no_grad()
class Yolov5WithPosition:
    def __init__(self):
        # 1. 初始化YOLOv5参数
        self.conf_thres = rospy.get_param("~confidence_threshold", 0.5)
        self.iou_thres = rospy.get_param("~iou_threshold", 0.45)
        self.agnostic_nms = rospy.get_param("~agnostic_nms", False)
        self.max_det = rospy.get_param("~maximum_detections", 1000)
        self.classes = rospy.get_param("~classes", None)
        self.line_thickness = rospy.get_param("~line_thickness", 3)
        self.view_image = rospy.get_param("~view_image", False)
        
        # 2. 初始化模型
        weights = rospy.get_param("~weights", "yolov5s.pt")
        self.device = select_device(rospy.get_param("~device", ""))
        self.model = DetectMultiBackend(weights, device=self.device, 
                                      dnn=rospy.get_param("~dnn", False))
        self.stride, self.names = self.model.stride, self.model.names
        self.img_size = check_img_size(rospy.get_param("~img_size", [640, 640]), s=self.stride)
        
        # 3. 初始化位置估算器
        self.estimator = TargetPositionEstimator()
        # 从参数服务器加载相机内参（替换为实际标定值）
        self.estimator.fx = rospy.get_param("~fx", 800.0)
        self.estimator.fy = rospy.get_param("~fy", 800.0)
        self.estimator.cx = rospy.get_param("~cx", 640.0)
        self.estimator.cy = rospy.get_param("~cy", 360.0)
        # 设置目标实际宽度（根据检测目标调整）
        self.estimator.target_width = rospy.get_param("~target_width", 1.8)
        
        # 4. 连接云台相机获取姿态
        cam_ip = rospy.get_param("~camera_ip", "192.168.144.25")
        cam_port = rospy.get_param("~camera_port", 37260)
        self.cam = SIYISDK(server_ip=cam_ip, port=cam_port)  # 这里传入 IP 和端口
        
        if not self.cam.connect(maxWaitTime=5.0):  # 仅传递 maxWaitTime 参数
            rospy.logwarn("云台相机连接失败，将使用默认姿态")

        # 5. 初始化ROS话题
        input_topic = rospy.get_param("~input_image_topic", "/image_raw")
        input_type, _, _ = get_topic_type(input_topic)
        self.compressed_input = input_type == "sensor_msgs/CompressedImage"
        
        if self.compressed_input:
            self.image_sub = rospy.Subscriber(input_topic, CompressedImage, self.callback, queue_size=1)
        else:
            self.image_sub = rospy.Subscriber(input_topic, Image, self.callback, queue_size=1)
        
        self.det_pub = rospy.Publisher(rospy.get_param("~output_detections", "/bounding_boxes"), 
                                      BoundingBoxes, queue_size=10)
        self.pose_pub = rospy.Publisher(rospy.get_param("~output_poses", "/object_poses"), 
                                       ObjectRelativePose, queue_size=10)
        self.bridge = CvBridge()

    def callback(self, data):
        # 1. 转换图像格式
        if self.compressed_input:
            im0 = self.bridge.compressed_imgmsg_to_cv2(data, "bgr8")
        else:
            im0 = self.bridge.imgmsg_to_cv2(data, "bgr8")
        
        # 2. 图像预处理
        im = letterbox(im0, self.img_size, stride=self.stride, auto=True)[0]
        im = im.transpose((2, 0, 1))[::-1]
        im = np.ascontiguousarray(im)
        im = torch.from_numpy(im).to(self.device).float() / 255.0
        if len(im.shape) == 3:
            im = im[None]
        
        # 3. YOLOv5推理
        pred = self.model(im)
        pred = non_max_suppression(pred, self.conf_thres, self.iou_thres, 
                                  self.classes, self.agnostic_nms, max_det=self.max_det)
        
        # 4. 处理检测结果
        bboxes_msg = BoundingBoxes()
        bboxes_msg.header = data.header
        annotator = Annotator(im0, line_width=self.line_thickness, example=str(self.names))
        
        for det in pred:
            if len(det):
                det[:, :4] = scale_coords(im.shape[2:], det[:, :4], im0.shape).round()
                
                for *xyxy, conf, cls in reversed(det):
                    # 填充检测框消息
                    xyxy = [x.cpu().numpy() for x in xyxy]  # 转移到 CPU 并转为 NumPy
                    bbox = BoundingBox()
                    bbox.Class = self.names[int(cls)]
                    bbox.probability = float(conf)
                    bbox.xmin, bbox.ymin, bbox.xmax, bbox.ymax = map(int, xyxy)
                    bboxes_msg.bounding_boxes.append(bbox)
                    
                    # 绘制检测框
                    annotator.box_label(xyxy, f"{bbox.Class} {conf:.2f}", color=colors(int(cls)))
                    
                    # 5. 计算相对位置（直接调用之前的估算器）
                    target_center = ((xyxy[0]+xyxy[2])/2, (xyxy[1]+xyxy[3])/2)  # (u, v)
                    target_bbox = (xyxy[0], xyxy[1], xyxy[2], xyxy[3])  # (x1,y1,x2,y2)
                    gimbal_attitude = self.cam.getAttitude() or (0, 0, 0)  # 获取云台姿态
                    
                    # 调用核心估算函数
                    rel_x, rel_y, rel_z = self.estimator.get_relative_position(
                        target_center, target_bbox, gimbal_attitude
                    )
                    
                    # 发布相对位置消息
                    pose_msg = ObjectRelativePose()
                    pose_msg.header = data.header
                    pose_msg.class_name = bbox.Class
                    pose_msg.x = rel_x
                    pose_msg.y = rel_y
                    pose_msg.z = rel_z
                    pose_msg.confidence = float(conf)
                    self.pose_pub.publish(pose_msg)
                    
                    rospy.loginfo(f"Class: {bbox.Class}, Confidence: {conf:.2f}, "
                              f"Relative Position -> X: {rel_x:.2f}, Y: {rel_y:.2f}, Z: {rel_z:.2f}")
    
        # 发布检测框和图像
        self.det_pub.publish(bboxes_msg)
        if self.view_image:
            cv2.imshow("Detection", im0)
            cv2.waitKey(1)

    def __del__(self):
        self.cam.disconnect()


if __name__ == "__main__":
    rospy.init_node("yolov5_with_position", anonymous=True)
    detector = Yolov5WithPosition()
    rospy.spin()
    
