#!/usr/bin/env python3

import threading
import time

import cv2
import rospy
from cv_bridge import CvBridge
from detection_msgs.msg import BoundingBoxes
from sensor_msgs.msg import CompressedImage, Image
from rostopic import get_topic_type


class Yolov5Visualizer:
    def __init__(self):
        self.input_image_topic = rospy.get_param("~input_image_topic", "/camera0/camera_node/image_raw")
        self.detections_topic = rospy.get_param("~detections_topic", "/yolov5/detections")
        self.output_image_topic = rospy.get_param("~output_image_topic", "/yolov5/result_image")
        self.line_thickness = int(rospy.get_param("~line_thickness", 2))
        self.show_labels = bool(rospy.get_param("~show_labels", True))
        self.max_box_age_sec = float(rospy.get_param("~max_box_age_sec", 0.25))
        self.max_publish_rate = float(rospy.get_param("~max_publish_rate", 15.0))
        self.output_width = int(rospy.get_param("~output_width", 960))
        self.output_height = int(rospy.get_param("~output_height", 544))
        self.view_image = bool(rospy.get_param("~view_image", False))

        self.bridge = CvBridge()
        self.last_publish_time = 0.0
        self.last_boxes = None
        self.last_boxes_stamp = 0.0
        self.box_lock = threading.Lock()

        self.pub_image = rospy.Publisher(self.output_image_topic, Image, queue_size=2)

        input_image_type, input_image_topic, _ = get_topic_type(self.input_image_topic, blocking=True)
        self.compressed_input = input_image_type == "sensor_msgs/CompressedImage"
        if self.compressed_input:
            rospy.Subscriber(
                input_image_topic,
                CompressedImage,
                self.image_callback,
                queue_size=1,
                buff_size=2 ** 24,
            )
        else:
            rospy.Subscriber(
                input_image_topic,
                Image,
                self.image_callback,
                queue_size=1,
                buff_size=2 ** 24,
            )
        rospy.Subscriber(self.detections_topic, BoundingBoxes, self.detections_callback, queue_size=10)

        rospy.loginfo(
            "[YOLOViz] ready. image=%s detections=%s output=%s rate<=%.1f size=%sx%s",
            input_image_topic,
            self.detections_topic,
            self.output_image_topic,
            self.max_publish_rate,
            self.output_width if self.output_width > 0 else "orig",
            self.output_height if self.output_height > 0 else "orig",
        )

    def detections_callback(self, msg):
        stamp = msg.image_header.stamp.to_sec() if msg.image_header.stamp else (
            msg.header.stamp.to_sec() if msg.header.stamp else rospy.Time.now().to_sec()
        )
        with self.box_lock:
            self.last_boxes = list(msg.bounding_boxes)
            self.last_boxes_stamp = stamp

    def image_callback(self, msg):
        if self.pub_image.get_num_connections() == 0 and not self.view_image:
            return

        now = rospy.Time.now().to_sec()
        if self.max_publish_rate > 0.0:
            min_dt = 1.0 / self.max_publish_rate
            if now - self.last_publish_time < min_dt:
                return

        try:
            if self.compressed_input:
                img = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[YOLOViz] cv_bridge failed: %s", exc)
            return

        msg_stamp = msg.header.stamp.to_sec() if msg.header.stamp else now
        with self.box_lock:
            boxes = self.last_boxes
            boxes_stamp = self.last_boxes_stamp

        if boxes is not None and abs(msg_stamp - boxes_stamp) <= self.max_box_age_sec:
            self.draw_boxes(img, boxes)

        self.draw_crosshair(img)
        img = self.resize_if_needed(img)

        if self.view_image:
            cv2.imshow("YOLO Visualizer", img)
            cv2.waitKey(1)

        try:
            out = self.bridge.cv2_to_imgmsg(img, "bgr8")
            out.header = msg.header
            self.pub_image.publish(out)
            self.last_publish_time = now
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[YOLOViz] publish failed: %s", exc)

    def resize_if_needed(self, img):
        src_h, src_w = img.shape[:2]
        dst_w = self.output_width if self.output_width > 0 else src_w
        dst_h = self.output_height if self.output_height > 0 else src_h
        if dst_w == src_w and dst_h == src_h:
            return img
        interpolation = cv2.INTER_AREA if dst_w <= src_w and dst_h <= src_h else cv2.INTER_LINEAR
        return cv2.resize(img, (dst_w, dst_h), interpolation=interpolation)

    def draw_boxes(self, img, boxes):
        for box in boxes:
            x1 = int(box.xmin)
            y1 = int(box.ymin)
            x2 = int(box.xmax)
            y2 = int(box.ymax)
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 200, 255), self.line_thickness)
            if self.show_labels:
                label = f"{box.Class} {box.probability:.2f}"
                cv2.putText(
                    img,
                    label,
                    (x1, max(0, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 200, 255),
                    1,
                    cv2.LINE_AA,
                )

    def draw_crosshair(self, img):
        h, w = img.shape[:2]
        cx = w // 2
        cy = h // 2
        color = (0, 0, 255)
        arm = 10
        cv2.line(img, (cx - arm, cy), (cx + arm, cy), color, 2, cv2.LINE_AA)
        cv2.line(img, (cx, cy - arm), (cx, cy + arm), color, 2, cv2.LINE_AA)


def main():
    rospy.init_node("yolov5_visualizer", anonymous=False)
    Yolov5Visualizer()
    rospy.spin()


if __name__ == "__main__":
    main()
