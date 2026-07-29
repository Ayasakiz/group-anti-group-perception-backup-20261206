#!/usr/bin/env python3
"""Two-stage detection gate and mux for one tracker route.

This node does not run inference by itself. It controls two detector nodes:

* high/search stage: larger input size, used while searching and during early
  tracking confirmation.
* low/lock stage: smaller input size, used after the tracker has stayed locked
  for a configurable number of frames/seconds.

Only the selected detector output is forwarded to the tracker-facing detection
topic, so the tracker and camera manager do not need special two-stage logic.
"""

from __future__ import annotations

import os
import sys
import threading
from typing import Optional

import rospy
from detection_msgs.msg import BoundingBox, BoundingBoxes
from geometry_msgs.msg import PolygonStamped
from std_msgs.msg import Bool, Float32MultiArray, Int32, String

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_topics import DEFAULT_TOPICS


TRACKER_INIT = 0
TRACKER_TRACKING = 1
TRACKER_LOST = 2

TARGET_LOST = 0
TARGET_FOUND = 1
TARGET_TRACKING = 2
TARGET_LOCKED = 3

STAGE_HIGH = "high"
STAGE_LOW = "low"


class TwoStageDetectorNode:
    def __init__(self) -> None:
        topics = DEFAULT_TOPICS
        self.high_detections_topic = rospy.get_param("~high_detections_topic")
        self.low_detections_topic = rospy.get_param("~low_detections_topic")
        self.low_roi_topic = rospy.get_param("~low_roi_topic", "")
        self.output_topic = rospy.get_param("~output_topic")
        self.tracking_rect_topic = rospy.get_param(
            "~tracking_rect_topic", topics.short.local_tracking_rect
        )

        self.global_enable_topic = rospy.get_param(
            "~detection_enable_topic", topics.control.detection_enable
        )
        self.detection_state_topic = rospy.get_param(
            "~detection_state_topic", topics.control.detection_state
        )
        self.route_enable_topic = rospy.get_param("~route_enable_topic", "")
        self.route_state_topic = rospy.get_param("~route_state_topic", "")
        self.high_enable_topic = rospy.get_param("~high_enable_topic")
        self.low_enable_topic = rospy.get_param("~low_enable_topic")
        self.stage_state_topic = rospy.get_param("~stage_state_topic", "stage")
        self.target_state_topic = rospy.get_param(
            "~target_state_topic", topics.control.target_state
        )

        self.detection_enabled = self._as_bool(rospy.get_param("~initial_enable", True))
        self.route_enabled = self._as_bool(rospy.get_param("~initial_route_enable", True))
        self.stage = self._normalize_stage(rospy.get_param("~initial_stage", STAGE_HIGH))

        self.locked_state = int(rospy.get_param("~locked_state", TRACKER_TRACKING))
        self.switch_to_low_confirm_frames = int(
            rospy.get_param("~switch_to_low_confirm_frames", 5)
        )
        self.switch_to_low_delay_sec = float(
            rospy.get_param("~switch_to_low_delay_sec", 0.0)
        )
        self.switch_to_high_confirm_frames = int(
            rospy.get_param("~switch_to_high_confirm_frames", 1)
        )
        self.switch_to_high_delay_sec = float(
            rospy.get_param("~switch_to_high_delay_sec", 0.0)
        )
        self.min_stage_dwell_sec = float(rospy.get_param("~min_stage_dwell_sec", 0.3))
        self.tracking_rect_timeout_sec = float(
            rospy.get_param("~tracking_rect_timeout_sec", 0.75)
        )
        self.low_crop_width = max(1.0, float(rospy.get_param("~low_crop_width", 640.0)))
        self.low_crop_height = max(1.0, float(rospy.get_param("~low_crop_height", 640.0)))
        self.low_max_box_ratio = max(
            0.0, float(rospy.get_param("~low_max_box_ratio", 0.65))
        )
        self.low_max_box_area_ratio = max(
            0.0, float(rospy.get_param("~low_max_box_area_ratio", 0.0))
        )
        self.reset_to_high_on_disable = self._as_bool(
            rospy.get_param("~reset_to_high_on_disable", True)
        )
        self.reset_to_high_on_route_disable = self._as_bool(
            rospy.get_param("~reset_to_high_on_route_disable", True)
        )
        self.publish_empty_when_disabled = self._as_bool(
            rospy.get_param("~publish_empty_when_disabled", False)
        )
        self.use_target_state_gate = self._as_bool(
            rospy.get_param("~use_target_state_gate", True)
        )
        self.target_locked_state = int(
            rospy.get_param("~target_locked_state", TARGET_LOCKED)
        )
        self.target_lost_state = int(rospy.get_param("~target_lost_state", TARGET_LOST))
        self.latest_target_state = int(
            rospy.get_param("~initial_target_state", TARGET_LOST)
        )
        if self.use_target_state_gate and self.latest_target_state != self.target_locked_state:
            self.stage = STAGE_HIGH

        self.lock = threading.RLock()
        self.roi_by_stamp = {}
        self.roi_stamp_fifo = []
        self.max_roi_cache = int(rospy.get_param("~max_roi_cache", 60))
        self.roi_stamp_tolerance_sec = float(
            rospy.get_param("~roi_stamp_tolerance_sec", 0.05)
        )
        self.latest_tracker_state = TRACKER_INIT
        self.tracking_frames = 0
        self.non_tracking_frames = 0
        self.tracking_since: Optional[rospy.Time] = None
        self.non_tracking_since: Optional[rospy.Time] = rospy.Time.now()
        self.stage_enter_time = rospy.Time.now()
        self.last_tracking_rect_time: Optional[rospy.Time] = None
        self.latest_box_size = None

        self.pub_high_enable = rospy.Publisher(
            self.high_enable_topic, Bool, queue_size=1, latch=True
        )
        self.pub_low_enable = rospy.Publisher(
            self.low_enable_topic, Bool, queue_size=1, latch=True
        )
        self.pub_output = rospy.Publisher(self.output_topic, BoundingBoxes, queue_size=10)
        self.pub_detection_state = None
        if self.detection_state_topic:
            self.pub_detection_state = rospy.Publisher(
                self.detection_state_topic, Bool, queue_size=1, latch=True
            )
        self.pub_route_state = None
        if self.route_state_topic:
            self.pub_route_state = rospy.Publisher(
                self.route_state_topic, Bool, queue_size=1, latch=True
            )
        self.pub_stage_state = rospy.Publisher(
            self.stage_state_topic, String, queue_size=1, latch=True
        )

        rospy.Subscriber(
            self.high_detections_topic,
            BoundingBoxes,
            lambda msg: self._cb_detections(msg, STAGE_HIGH),
            queue_size=10,
        )
        rospy.Subscriber(
            self.low_detections_topic,
            BoundingBoxes,
            lambda msg: self._cb_detections(msg, STAGE_LOW),
            queue_size=10,
        )
        if self.low_roi_topic:
            rospy.Subscriber(
                self.low_roi_topic, PolygonStamped, self._cb_low_roi, queue_size=10
            )
        rospy.Subscriber(
            self.tracking_rect_topic, Float32MultiArray, self._cb_tracking_rect, queue_size=10
        )
        rospy.Subscriber(self.global_enable_topic, Bool, self._cb_global_enable, queue_size=1)
        if self.route_enable_topic:
            rospy.Subscriber(self.route_enable_topic, Bool, self._cb_route_enable, queue_size=1)
        if self.use_target_state_gate and self.target_state_topic:
            rospy.Subscriber(
                self.target_state_topic, Int32, self._cb_target_state, queue_size=1
            )

        rospy.Timer(rospy.Duration(0.1), self._timer_cb)
        self._publish_controls()
        rospy.loginfo(
            "[TwoStageDetector] ready. high=%s low=%s output=%s tracker=%s "
            "initial_stage=%s switch_low_frames=%d switch_low_sec=%.2f "
            "switch_high_frames=%d switch_high_sec=%.2f dwell=%.2f "
            "low_crop=%.0fx%.0f low_max_box_ratio=%.2f low_max_area_ratio=%.2f "
            "target_gate=%s target_topic=%s",
            self.high_detections_topic,
            self.low_detections_topic,
            self.output_topic,
            self.tracking_rect_topic,
            self.stage,
            self.switch_to_low_confirm_frames,
            self.switch_to_low_delay_sec,
            self.switch_to_high_confirm_frames,
            self.switch_to_high_delay_sec,
            self.min_stage_dwell_sec,
            self.low_crop_width,
            self.low_crop_height,
            self.low_max_box_ratio,
            self.low_max_box_area_ratio,
            self.use_target_state_gate,
            self.target_state_topic,
        )

    @staticmethod
    def _as_bool(value) -> bool:
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    @staticmethod
    def _normalize_stage(value) -> str:
        stage = str(value).strip().lower()
        aliases = {
            "search": STAGE_HIGH,
            "large": STAGE_HIGH,
            "1280": STAGE_HIGH,
            "1280x704": STAGE_HIGH,
            "lock": STAGE_LOW,
            "locked": STAGE_LOW,
            "small": STAGE_LOW,
            "640": STAGE_LOW,
            "640x640": STAGE_LOW,
        }
        stage = aliases.get(stage, stage)
        return stage if stage in (STAGE_HIGH, STAGE_LOW) else STAGE_HIGH

    def _effective_enabled(self) -> bool:
        return bool(self.detection_enabled) and bool(self.route_enabled)

    def _publish_controls(self) -> None:
        effective = self._effective_enabled()
        self.pub_high_enable.publish(Bool(data=effective and self.stage == STAGE_HIGH))
        self.pub_low_enable.publish(Bool(data=effective and self.stage == STAGE_LOW))
        if self.pub_detection_state is not None:
            self.pub_detection_state.publish(Bool(data=bool(self.detection_enabled)))
        if self.pub_route_state is not None:
            self.pub_route_state.publish(Bool(data=effective))
        self.pub_stage_state.publish(String(data=self.stage))

    def _set_stage(self, stage: str, reason: str) -> None:
        stage = self._normalize_stage(stage)
        if stage == self.stage:
            self._publish_controls()
            return
        old_stage = self.stage
        self.stage = stage
        self.stage_enter_time = rospy.Time.now()
        self._publish_controls()
        rospy.loginfo(
            "[TwoStageDetector] stage %s -> %s (%s)", old_stage, self.stage, reason
        )

    def _cb_global_enable(self, msg: Bool) -> None:
        with self.lock:
            self.detection_enabled = bool(msg.data)
            if not self.detection_enabled and self.reset_to_high_on_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()
            rospy.loginfo(
                "[TwoStageDetector] global detection %s",
                "enabled" if self.detection_enabled else "disabled",
            )

    def _cb_route_enable(self, msg: Bool) -> None:
        with self.lock:
            self.route_enabled = bool(msg.data)
            if not self.route_enabled and self.reset_to_high_on_route_disable:
                self._reset_stage_state(reset_stage=True)
            self._publish_controls()
            rospy.loginfo(
                "[TwoStageDetector] route %s",
                "enabled" if self.route_enabled else "disabled",
            )

    def _cb_target_state(self, msg: Int32) -> None:
        with self.lock:
            old_state = self.latest_target_state
            new_state = int(msg.data)
            if new_state == old_state:
                return
            self.latest_target_state = new_state

            if self.latest_target_state == self.target_lost_state:
                self._reset_stage_state(reset_stage=True)
                self._publish_controls()
                if old_state != self.latest_target_state:
                    rospy.loginfo(
                        "[TwoStageDetector] target_state=%d, reset to high/full image",
                        self.latest_target_state,
                    )
                return

            if old_state != self.latest_target_state:
                rospy.loginfo(
                    "[TwoStageDetector] target_state=%d", self.latest_target_state
                )
            self._evaluate_stage()
            self._publish_controls()

    def _reset_stage_state(self, reset_stage: bool) -> None:
        self.latest_tracker_state = TRACKER_INIT
        self.tracking_frames = 0
        self.non_tracking_frames = 0
        self.tracking_since = None
        self.non_tracking_since = rospy.Time.now()
        self.last_tracking_rect_time = None
        self.latest_box_size = None
        if reset_stage:
            self.stage = STAGE_HIGH
            self.stage_enter_time = rospy.Time.now()

    def _cb_tracking_rect(self, msg: Float32MultiArray) -> None:
        with self.lock:
            state = TRACKER_TRACKING
            box_size = None
            if len(msg.data) >= 4:
                box_w = float(msg.data[2])
                box_h = float(msg.data[3])
                if box_w > 0.0 and box_h > 0.0:
                    box_size = (box_w, box_h)
            if len(msg.data) >= 6:
                state = int(round(float(msg.data[5])))
            self._update_tracker_state(state, rospy.Time.now(), box_size)
            self._evaluate_stage()

    def _cb_low_roi(self, msg: PolygonStamped) -> None:
        roi = self._parse_roi_msg(msg)
        if roi is None:
            return
        stamp = self._stamp_key(msg.header.stamp)
        with self.lock:
            self.roi_by_stamp[stamp] = roi
            self.roi_stamp_fifo.append(stamp)
            while len(self.roi_stamp_fifo) > self.max_roi_cache:
                old = self.roi_stamp_fifo.pop(0)
                self.roi_by_stamp.pop(old, None)

    @staticmethod
    def _parse_roi_msg(msg: PolygonStamped):
        pts = msg.polygon.points
        if len(pts) < 4:
            return None
        x0 = float(pts[0].x)
        y0 = float(pts[0].y)
        roi_w = float(pts[1].x)
        roi_h = float(pts[1].y)
        out_w = float(pts[2].x)
        out_h = float(pts[2].y)
        orig_w = float(pts[3].x)
        orig_h = float(pts[3].y)
        if roi_w <= 0.0 or roi_h <= 0.0 or out_w <= 0.0 or out_h <= 0.0:
            return None
        return {
            "x0": x0,
            "y0": y0,
            "roi_w": roi_w,
            "roi_h": roi_h,
            "out_w": out_w,
            "out_h": out_h,
            "orig_w": orig_w,
            "orig_h": orig_h,
        }

    @staticmethod
    def _stamp_key(stamp: rospy.Time) -> float:
        return float(stamp.to_sec()) if stamp else 0.0

    def _find_roi_for_stamp(self, stamp: rospy.Time):
        target = self._stamp_key(stamp)
        if not self.roi_by_stamp:
            return None
        if target in self.roi_by_stamp:
            return self.roi_by_stamp[target]

        best_key = None
        best_dt = float("inf")
        for key in self.roi_by_stamp.keys():
            dt = abs(key - target)
            if dt < best_dt:
                best_dt = dt
                best_key = key
        if best_key is None or best_dt > self.roi_stamp_tolerance_sec:
            return None
        return self.roi_by_stamp.get(best_key)

    def _update_tracker_state(self, state: int, now: rospy.Time, box_size=None) -> None:
        self.latest_tracker_state = state
        self.last_tracking_rect_time = now
        if state == self.locked_state and box_size is not None:
            self.latest_box_size = box_size
        else:
            self.latest_box_size = None
        if state == self.locked_state:
            self.tracking_frames += 1
            self.non_tracking_frames = 0
            self.non_tracking_since = None
            if self.tracking_since is None:
                self.tracking_since = now
        else:
            self.non_tracking_frames += 1
            self.tracking_frames = 0
            self.tracking_since = None
            if self.non_tracking_since is None:
                self.non_tracking_since = now

    def _timer_cb(self, _event) -> None:
        with self.lock:
            now = rospy.Time.now()
            if (
                self.last_tracking_rect_time is not None
                and self.tracking_rect_timeout_sec > 0.0
                and (now - self.last_tracking_rect_time).to_sec()
                > self.tracking_rect_timeout_sec
            ):
                self._update_tracker_state(TRACKER_INIT, now)
            self._evaluate_stage()
            self._publish_controls()

    def _low_stage_box_fits(self):
        if self.low_max_box_ratio <= 0.0 and self.low_max_box_area_ratio <= 0.0:
            return True, "low box size gate disabled"
        if self.latest_box_size is None:
            return False, "no valid tracking box size for low stage"

        box_w, box_h = self.latest_box_size
        if self.low_max_box_ratio > 0.0:
            max_w = self.low_crop_width * self.low_max_box_ratio
            max_h = self.low_crop_height * self.low_max_box_ratio
            if box_w > max_w or box_h > max_h:
                return (
                    False,
                    "box %.1fx%.1f exceeds low side limit %.1fx%.1f"
                    % (box_w, box_h, max_w, max_h),
                )

        if self.low_max_box_area_ratio > 0.0:
            max_area = self.low_crop_width * self.low_crop_height * self.low_max_box_area_ratio
            box_area = box_w * box_h
            if box_area > max_area:
                return (
                    False,
                    "box area %.1f exceeds low area limit %.1f"
                    % (box_area, max_area),
                )

        return True, "box %.1fx%.1f fits low stage" % (box_w, box_h)

    def _target_state_allows_low(self) -> bool:
        return (
            not self.use_target_state_gate
            or self.latest_target_state == self.target_locked_state
        )

    def _evaluate_stage(self) -> None:
        if not self._effective_enabled():
            return

        now = rospy.Time.now()
        dwell_ok = (now - self.stage_enter_time).to_sec() >= self.min_stage_dwell_sec

        if self.stage == STAGE_HIGH and self.latest_tracker_state == self.locked_state:
            if not self._target_state_allows_low():
                return
            box_fits, box_reason = self._low_stage_box_fits()
            frames_ok = (
                self.switch_to_low_confirm_frames <= 0
                or self.tracking_frames >= self.switch_to_low_confirm_frames
            )
            elapsed = 0.0
            if self.tracking_since is not None:
                elapsed = (now - self.tracking_since).to_sec()
            time_ok = elapsed >= self.switch_to_low_delay_sec
            if dwell_ok and frames_ok and time_ok and box_fits:
                self._set_stage(
                    STAGE_LOW,
                    "target_state=%d, locked for %d frames / %.2fs, %s"
                    % (
                        self.latest_target_state,
                        self.tracking_frames,
                        elapsed,
                        box_reason,
                    ),
                )
            return

        if self.stage == STAGE_LOW and self.latest_tracker_state == self.locked_state:
            box_fits, box_reason = self._low_stage_box_fits()
            if not box_fits:
                self._set_stage(STAGE_HIGH, box_reason)
                return

        if self.stage == STAGE_LOW and self.latest_tracker_state != self.locked_state:
            frames_ok = (
                self.switch_to_high_confirm_frames <= 0
                or self.non_tracking_frames >= self.switch_to_high_confirm_frames
            )
            elapsed = 0.0
            if self.non_tracking_since is not None:
                elapsed = (now - self.non_tracking_since).to_sec()
            time_ok = elapsed >= self.switch_to_high_delay_sec
            if dwell_ok and frames_ok and time_ok:
                self._set_stage(
                    STAGE_HIGH,
                    "tracker state %d for %d frames / %.2fs"
                    % (self.latest_tracker_state, self.non_tracking_frames, elapsed),
                )

    def _cb_detections(self, msg: BoundingBoxes, source_stage: str) -> None:
        with self.lock:
            effective = self._effective_enabled()
            selected_stage = self.stage
            roi = self._find_roi_for_stamp(msg.image_header.stamp or msg.header.stamp) \
                if source_stage == STAGE_LOW and self.low_roi_topic else None

        if effective and source_stage == selected_stage:
            if source_stage == STAGE_LOW and self.low_roi_topic:
                if not msg.bounding_boxes:
                    self.pub_output.publish(msg)
                    return
                if roi is None:
                    rospy.logwarn_throttle(
                        2.0,
                        "[TwoStageDetector] low detection has no matching ROI metadata; dropping frame",
                    )
                    return
                self.pub_output.publish(self._map_low_detections_to_original(msg, roi))
            else:
                self.pub_output.publish(msg)
            return

        if self.publish_empty_when_disabled and not effective and source_stage == selected_stage:
            empty = BoundingBoxes()
            empty.header = msg.header
            empty.image_header = msg.image_header
            self.pub_output.publish(empty)

    @staticmethod
    def _copy_box(src: BoundingBox) -> BoundingBox:
        dst = BoundingBox()
        dst.Class = src.Class
        dst.probability = src.probability
        dst.xmin = src.xmin
        dst.ymin = src.ymin
        dst.xmax = src.xmax
        dst.ymax = src.ymax
        return dst

    def _map_low_detections_to_original(self, msg: BoundingBoxes, roi) -> BoundingBoxes:
        mapped = BoundingBoxes()
        mapped.header = msg.header
        mapped.image_header = msg.image_header

        sx = roi["roi_w"] / roi["out_w"]
        sy = roi["roi_h"] / roi["out_h"]
        max_x = roi["orig_w"]
        max_y = roi["orig_h"]
        for box in msg.bounding_boxes:
            out = self._copy_box(box)
            out.xmin = int(round(max(0.0, min(max_x, roi["x0"] + float(box.xmin) * sx))))
            out.ymin = int(round(max(0.0, min(max_y, roi["y0"] + float(box.ymin) * sy))))
            out.xmax = int(round(max(0.0, min(max_x, roi["x0"] + float(box.xmax) * sx))))
            out.ymax = int(round(max(0.0, min(max_y, roi["y0"] + float(box.ymax) * sy))))
            if out.xmax > out.xmin and out.ymax > out.ymin:
                mapped.bounding_boxes.append(out)
        return mapped


if __name__ == "__main__":
    rospy.init_node("two_stage_detector_node")
    TwoStageDetectorNode()
    rospy.spin()
