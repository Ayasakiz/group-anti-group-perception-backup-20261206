#!/usr/bin/env python3
"""Publish a fixed-size ROI image around the current tracker box.

Input boxes are in the original image coordinate system. The output image is a
fixed-size crop, typically 640x640, and metadata is published on a companion
topic so downstream detections can be mapped back to original image pixels.
"""

from __future__ import annotations

import os
import sys
import threading
from typing import Optional, Tuple

import cv2
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point32, PolygonStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32MultiArray

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_topics import DEFAULT_TOPICS


TRACKER_TRACKING = 1


class RoiCropNode:
    def __init__(self) -> None:
        topics = DEFAULT_TOPICS
        self.input_image_topic = rospy.get_param("~input_image_topic")
        self.tracking_rect_topic = rospy.get_param(
            "~tracking_rect_topic", topics.short.local_tracking_rect
        )
        self.output_image_topic = rospy.get_param("~output_image_topic", "roi_image")
        self.output_roi_topic = rospy.get_param("~output_roi_topic", "roi_meta")
        self.enable_topic = rospy.get_param("~enable_topic", topics.short.local_enable)

        self.enabled = self._as_bool(rospy.get_param("~initial_enable", False))
        self.crop_w = int(rospy.get_param("~crop_width", 640))
        self.crop_h = int(rospy.get_param("~crop_height", 640))
        self.resize_roi = self._as_bool(rospy.get_param("~resize_roi", False))
        self.roi_scale = float(rospy.get_param("~roi_scale", 4.0))
        self.min_roi_size = float(rospy.get_param("~min_roi_size", 160.0))
        self.max_roi_size = float(rospy.get_param("~max_roi_size", 0.0))
        self.require_tracking_state = self._as_bool(
            rospy.get_param("~require_tracking_state", True)
        )
        self.interpolation = self._parse_interpolation(
            rospy.get_param("~interpolation", "linear")
        )

        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.latest_box: Optional[Tuple[float, float, float, float]] = None
        self.latest_state = 0

        self.pub_image = rospy.Publisher(self.output_image_topic, Image, queue_size=1)
        self.pub_roi = rospy.Publisher(self.output_roi_topic, PolygonStamped, queue_size=10)

        rospy.Subscriber(self.enable_topic, Bool, self._cb_enable, queue_size=1)
        rospy.Subscriber(
            self.tracking_rect_topic, Float32MultiArray, self._cb_tracking_rect, queue_size=10
        )
        rospy.Subscriber(
            self.input_image_topic, Image, self._cb_image, queue_size=1, buff_size=2 ** 24
        )

        rospy.loginfo(
            "[RoiCrop] ready. image=%s box=%s out_image=%s out_roi=%s size=%dx%d "
            "resize=%s scale=%.2f min=%.1f max=%.1f initial=%s",
            self.input_image_topic,
            self.tracking_rect_topic,
            self.output_image_topic,
            self.output_roi_topic,
            self.crop_w,
            self.crop_h,
            self.resize_roi,
            self.roi_scale,
            self.min_roi_size,
            self.max_roi_size,
            self.enabled,
        )

    @staticmethod
    def _as_bool(value) -> bool:
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    @staticmethod
    def _parse_interpolation(value):
        table = {
            "nearest": cv2.INTER_NEAREST,
            "linear": cv2.INTER_LINEAR,
            "area": cv2.INTER_AREA,
            "cubic": cv2.INTER_CUBIC,
        }
        return table.get(str(value).strip().lower(), cv2.INTER_LINEAR)

    def _cb_enable(self, msg: Bool) -> None:
        self.enabled = bool(msg.data)

    def _cb_tracking_rect(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 6:
            return
        x, y, w, h, _conf, state = [float(v) for v in msg.data[:6]]
        with self.lock:
            self.latest_state = int(round(state))
            if w > 1.0 and h > 1.0:
                self.latest_box = (x, y, w, h)
            elif self.latest_state != TRACKER_TRACKING:
                self.latest_box = None

    def _cb_image(self, msg: Image) -> None:
        if not self.enabled:
            return

        with self.lock:
            box = self.latest_box
            state = self.latest_state
        if box is None:
            return
        if self.require_tracking_state and state != TRACKER_TRACKING:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "[RoiCrop] cv_bridge failed: %s", exc)
            return

        H, W = bgr.shape[:2]
        roi = self._compute_roi(box, W, H)
        if roi is None:
            return
        x0, y0, roi_w, roi_h = roi
        crop = bgr[y0:y0 + roi_h, x0:x0 + roi_w]
        if crop.size == 0:
            return

        if self.resize_roi:
            out_img = cv2.resize(
                crop,
                (self.crop_w, self.crop_h),
                interpolation=self.interpolation,
            )
        else:
            out_img = crop

        roi_msg = PolygonStamped()
        roi_msg.header = msg.header
        roi_msg.polygon.points = [
            Point32(x=float(x0), y=float(y0), z=0.0),
            Point32(x=float(roi_w), y=float(roi_h), z=0.0),
            Point32(x=float(self.crop_w), y=float(self.crop_h), z=0.0),
            Point32(x=float(W), y=float(H), z=0.0),
        ]
        self.pub_roi.publish(roi_msg)

        out_msg = self.bridge.cv2_to_imgmsg(out_img, encoding="bgr8")
        out_msg.header = msg.header
        self.pub_image.publish(out_msg)

    def _compute_roi(
        self,
        box: Tuple[float, float, float, float],
        image_w: int,
        image_h: int,
    ) -> Optional[Tuple[int, int, int, int]]:
        if self.resize_roi:
            return self._compute_scaled_square_roi(box, image_w, image_h)
        return self._compute_fixed_roi(box, image_w, image_h)

    def _compute_fixed_roi(
        self,
        box: Tuple[float, float, float, float],
        image_w: int,
        image_h: int,
    ) -> Optional[Tuple[int, int, int, int]]:
        x, y, w, h = box
        if image_w <= 1 or image_h <= 1 or w <= 1.0 or h <= 1.0:
            return None
        if image_w < self.crop_w or image_h < self.crop_h:
            rospy.logwarn_throttle(
                2.0,
                "[RoiCrop] source image %dx%d is smaller than fixed crop %dx%d",
                image_w,
                image_h,
                self.crop_w,
                self.crop_h,
            )
            return None

        cx = x + 0.5 * w
        cy = y + 0.5 * h
        x0 = int(round(cx - 0.5 * self.crop_w))
        y0 = int(round(cy - 0.5 * self.crop_h))
        x0 = max(0, min(image_w - self.crop_w, x0))
        y0 = max(0, min(image_h - self.crop_h, y0))
        return x0, y0, self.crop_w, self.crop_h

    def _compute_scaled_square_roi(
        self,
        box: Tuple[float, float, float, float],
        image_w: int,
        image_h: int,
    ) -> Optional[Tuple[int, int, int, int]]:
        x, y, w, h = box
        if image_w <= 1 or image_h <= 1 or w <= 1.0 or h <= 1.0:
            return None
        max_side = float(min(image_w, image_h))
        side = max(w, h) * max(1.0, self.roi_scale)
        side = max(side, self.min_roi_size)
        if self.max_roi_size > 0.0:
            side = min(side, self.max_roi_size)
        side = min(side, max_side)
        side_i = int(round(side))
        side_i = max(2, min(int(max_side), side_i))

        cx = x + 0.5 * w
        cy = y + 0.5 * h
        x0 = int(round(cx - 0.5 * side_i))
        y0 = int(round(cy - 0.5 * side_i))
        x0 = max(0, min(image_w - side_i, x0))
        y0 = max(0, min(image_h - side_i, y0))
        return x0, y0, side_i, side_i


if __name__ == "__main__":
    rospy.init_node("roi_crop_node")
    RoiCropNode()
    rospy.spin()
