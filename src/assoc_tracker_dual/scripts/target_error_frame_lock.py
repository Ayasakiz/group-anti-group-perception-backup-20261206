#!/usr/bin/env python3
"""Frame-lock helper for geometry_msgs/Quaternion target error messages."""

from __future__ import annotations

import math

from geometry_msgs.msg import Quaternion


VALID_TARGET_ERROR_PRELOCK_MODES = ("raw", "interpolate", "filter", "previous_scaled")


def normalize_target_error_prelock_mode(value, default="raw"):
    mode = str(value).strip().lower()
    aliases = {
        "none": "raw",
        "pass": "raw",
        "passthrough": "raw",
        "interp": "interpolate",
        "interpolation": "interpolate",
        "lowpass": "filter",
        "low_pass": "filter",
        "ema": "filter",
        "previous": "previous_scaled",
        "prev": "previous_scaled",
        "prev_scaled": "previous_scaled",
        "last_scaled": "previous_scaled",
        "scale": "previous_scaled",
        "scaled": "previous_scaled",
    }
    mode = aliases.get(mode, mode)
    return mode if mode in VALID_TARGET_ERROR_PRELOCK_MODES else default


def as_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def finite_float(value, default):
    try:
        out = float(value)
    except (TypeError, ValueError):
        return default
    return out if math.isfinite(out) else default


def clamp_float(value, default, low, high):
    out = finite_float(value, default)
    return max(low, min(high, out))


class TargetErrorFrameLocker:
    def __init__(
        self,
        enabled=False,
        lock_frames=0,
        prelock_mode="raw",
        interpolate_alpha=0.5,
        filter_alpha=0.35,
        prev_scale=1.0,
        log_func=None,
        log_label="Target error",
    ):
        self.enabled = as_bool(enabled)
        self.lock_frames = max(0, int(lock_frames))
        self.prelock_mode = normalize_target_error_prelock_mode(prelock_mode)
        self.interpolate_alpha = clamp_float(interpolate_alpha, 0.5, 0.0, 1.0)
        self.filter_alpha = clamp_float(filter_alpha, 0.35, 0.0, 1.0)
        self.prev_scale = finite_float(prev_scale, 1.0)
        self.log_func = log_func
        self.log_label = log_label
        self.reset()

    @classmethod
    def from_ros_params(cls, rospy, log_func=None, log_label="Target error"):
        return cls(
            enabled=rospy.get_param("~target_error_frame_lock_enable", False),
            lock_frames=rospy.get_param("~target_error_frame_lock_frames", 0),
            prelock_mode=rospy.get_param("~target_error_frame_lock_prelock_mode", "raw"),
            interpolate_alpha=rospy.get_param(
                "~target_error_frame_lock_interpolate_alpha", 0.5
            ),
            filter_alpha=rospy.get_param("~target_error_frame_lock_filter_alpha", 0.35),
            prev_scale=rospy.get_param("~target_error_frame_lock_prev_scale", 1.0),
            log_func=log_func,
            log_label=log_label,
        )

    def config_summary(self):
        return (
            "frames>%d, prelock=%s, interp_alpha=%.2f, "
            "filter_alpha=%.2f, prev_scale=%.3f"
        ) % (
            self.lock_frames,
            self.prelock_mode,
            self.interpolate_alpha,
            self.filter_alpha,
            self.prev_scale,
        )

    def reset(self):
        self.route = None
        self.count = 0
        self.locked_msg = None
        self.prev_raw_msg = None
        self.prev_out_msg = None

    def apply(self, msg, route=None, tracking_enabled=True):
        if not self.enabled:
            return msg

        route_key = self._route_key(route)
        if self.route != route_key:
            self.reset()
            self.route = route_key

        if not tracking_enabled or not self._is_valid_msg(msg):
            self.reset()
            return msg

        if self.locked_msg is not None:
            return self._copy_msg(msg, self.locked_msg.x, self.locked_msg.y)

        raw = self._copy_msg(msg)
        self.count += 1
        if self.count > self.lock_frames:
            self.locked_msg = raw
            out = raw
            if self.log_func is not None:
                self.log_func(
                    "%s frame locked on route=%s at count=%d: x=%.2f y=%.2f",
                    self.log_label,
                    self._route_label(route_key),
                    self.count,
                    raw.x,
                    raw.y,
                )
        else:
            out = self._prelock_msg(raw)

        self.prev_raw_msg = raw
        self.prev_out_msg = self._copy_msg(out)
        return out

    def _prelock_msg(self, raw):
        if self.prelock_mode == "interpolate" and self.prev_raw_msg is not None:
            prev = self.prev_raw_msg
            alpha = self.interpolate_alpha
            return self._copy_msg(
                raw,
                prev.x + (raw.x - prev.x) * alpha,
                prev.y + (raw.y - prev.y) * alpha,
            )

        if self.prelock_mode == "filter" and self.prev_out_msg is not None:
            prev = self.prev_out_msg
            alpha = self.filter_alpha
            return self._copy_msg(
                raw,
                prev.x + (raw.x - prev.x) * alpha,
                prev.y + (raw.y - prev.y) * alpha,
            )

        if self.prelock_mode == "previous_scaled" and self.prev_out_msg is not None:
            prev = self.prev_out_msg
            return self._copy_msg(raw, prev.x * self.prev_scale, prev.y * self.prev_scale)

        return raw

    @staticmethod
    def _copy_msg(msg, x=None, y=None):
        out = Quaternion()
        out.x = float(msg.x if x is None else x)
        out.y = float(msg.y if y is None else y)
        out.z = float(msg.z)
        out.w = float(msg.w)
        return out

    @staticmethod
    def _is_valid_msg(msg):
        return (
            float(msg.z) <= 0.5
            and math.isfinite(float(msg.x))
            and math.isfinite(float(msg.y))
        )

    @staticmethod
    def _route_key(route):
        if route is None:
            return None
        try:
            return int(float(route))
        except (TypeError, ValueError):
            return route

    @staticmethod
    def _route_label(route):
        if route == 0:
            return "short"
        if route == 1:
            return "long"
        return str(route)


class TargetErrorLinearDecay:
    """Linearly scale target error for a configurable number of tracking frames.

    The ramp starts when the tracker enters TRACKING after initialization (or
    reacquisition).  X and Y have independent thresholds; only an axis whose
    error exceeds its threshold is scaled.  Status/camera fields are kept.
    """

    def __init__(
        self,
        enabled=False,
        decay_frames=0,
        error_threshold_x=0.0,
        error_threshold_y=0.0,
        start_scale=0.0,
        end_scale=1.0,
    ):
        self.enabled = as_bool(enabled)
        self.decay_frames = max(0, int(decay_frames))
        self.error_threshold_x = max(0.0, finite_float(error_threshold_x, 0.0))
        self.error_threshold_y = max(0.0, finite_float(error_threshold_y, 0.0))
        self.start_scale = finite_float(start_scale, 0.0)
        self.end_scale = finite_float(end_scale, 1.0)
        self.reset()

    @classmethod
    def from_ros_params(cls, rospy):
        return cls(
            enabled=rospy.get_param("~target_error_linear_decay_enable", False),
            decay_frames=rospy.get_param("~target_error_linear_decay_frames", 0),
            error_threshold_x=rospy.get_param(
                "~target_error_linear_decay_threshold_x",
                rospy.get_param("~target_error_linear_decay_threshold", 0.0),
            ),
            error_threshold_y=rospy.get_param(
                "~target_error_linear_decay_threshold_y",
                rospy.get_param("~target_error_linear_decay_threshold", 0.0),
            ),
            start_scale=rospy.get_param("~target_error_linear_decay_start_scale", 0.0),
            end_scale=rospy.get_param("~target_error_linear_decay_end_scale", 1.0),
        )

    def reset(self):
        self._tracking = False
        self._frame = 0

    def apply(self, msg, state):
        """Apply the ramp; state 1 is TRACKING, other states reset it."""
        if not self.enabled or self.decay_frames <= 0:
            return msg

        try:
            is_tracking = int(state) == 1
        except (TypeError, ValueError):
            is_tracking = False
        if not is_tracking:
            self.reset()
            return msg

        x_active = abs(float(msg.x)) > self.error_threshold_x
        y_active = abs(float(msg.y)) > self.error_threshold_y
        if not x_active and not y_active:
            return msg

        if not self._tracking:
            self._tracking = True
            self._frame = 0
        progress = min(float(self._frame) / float(self.decay_frames), 1.0)
        scale = self.start_scale + (self.end_scale - self.start_scale) * progress
        out = self._copy_msg(
            msg,
            msg.x * scale if x_active else msg.x,
            msg.y * scale if y_active else msg.y,
        )
        self._frame += 1
        return out

    @staticmethod
    def _copy_msg(msg, x, y):
        out = Quaternion()
        out.x = float(x)
        out.y = float(y)
        out.z = float(msg.z)
        out.w = float(msg.w)
        return out
