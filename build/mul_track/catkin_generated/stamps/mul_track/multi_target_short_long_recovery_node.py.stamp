#!/usr/bin/env python3
"""ROS coordinator for long-focus tracking with short-focus loss recovery.

The node intentionally owns only ``/control/camera_mode``. The existing
camera_manager remains responsible for detector/tracker enables, active route,
target-error forwarding, and gimbal integration.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from typing import Optional

import rospy
from std_msgs.msg import Bool, Float32MultiArray, String

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from short_long_recovery_core import (  # noqa: E402
    MODE_LONG,
    MODE_SHORT,
    RecoveryConfig,
    ShortLongRecoveryPolicy,
    Transition,
    parse_multi_tracks,
    parse_tracking_rect,
)


class MultiTargetShortLongRecoveryNode:
    def __init__(self) -> None:
        self.lock = threading.RLock()

        self.status_source = str(rospy.get_param("~status_source", "tracks")).strip().lower()
        if self.status_source not in ("tracks", "tracking_rect"):
            raise ValueError("~status_source must be 'tracks' or 'tracking_rect'")

        self.initial_mode = str(rospy.get_param("~initial_mode", MODE_LONG)).strip().lower()
        if self.initial_mode not in (MODE_SHORT, MODE_LONG):
            raise ValueError("~initial_mode must be 'short' or 'long'")

        self.config = RecoveryConfig(
            short_stable_frames=int(rospy.get_param("~short_stable_frames", 10)),
            short_stable_sec=float(rospy.get_param("~short_stable_sec", 0.5)),
            long_lost_confirm_frames=int(
                rospy.get_param("~long_lost_confirm_frames", 5)
            ),
            long_lost_confirm_sec=float(
                rospy.get_param("~long_lost_confirm_sec", 0.3)
            ),
            long_startup_grace_sec=float(
                rospy.get_param("~long_startup_grace_sec", 2.0)
            ),
            route_timeout_sec=float(rospy.get_param("~route_timeout_sec", 1.0)),
            require_same_short_target=self._param_bool(
                "~require_same_short_target", True
            ),
            require_positive_target_id=self._param_bool(
                "~require_positive_target_id", self.status_source == "tracks"
            ),
        )

        self.short_tracks_topic = str(
            rospy.get_param("~short_tracks_topic", "/tracker_short/tracks")
        )
        self.long_tracks_topic = str(
            rospy.get_param("~long_tracks_topic", "/tracker_long/tracks")
        )
        self.short_rect_topic = str(
            rospy.get_param(
                "~short_tracking_rect_topic", "/tracker_short/tracking_rect"
            )
        )
        self.long_rect_topic = str(
            rospy.get_param(
                "~long_tracking_rect_topic", "/tracker_long/tracking_rect"
            )
        )
        self.camera_mode_topic = str(
            rospy.get_param("~camera_mode_topic", "/control/camera_mode")
        )
        self.camera_mode_state_topic = str(
            rospy.get_param(
                "~camera_mode_state_topic", "/control/camera_mode_state"
            )
        )
        self.tracking_state_topic = str(
            rospy.get_param(
                "~tracking_state_topic", "/control/tracking_enabled_state"
            )
        )
        self.policy_enable_topic = str(
            rospy.get_param(
                "~policy_enable_topic", "/control/short_long_recovery_enable"
            )
        )
        self.policy_enable_state_topic = str(
            rospy.get_param(
                "~policy_enable_state_topic",
                "/control/short_long_recovery_enabled_state",
            )
        )
        self.state_topic = str(
            rospy.get_param(
                "~state_topic", "/control/short_long_recovery_state"
            )
        )
        self.reason_topic = str(
            rospy.get_param(
                "~transition_reason_topic",
                "/control/short_long_recovery_transition_reason",
            )
        )

        self.policy_enabled = self._param_bool("~initial_policy_enable", True)
        self.tracking_enabled = self._param_bool("~initial_tracking_enable", True)
        self.startup_delay_sec = max(
            0.0, float(rospy.get_param("~startup_delay_sec", 1.0))
        )
        self.command_republish_sec = max(
            0.1, float(rospy.get_param("~command_republish_sec", 1.0))
        )
        self.started_at = time.monotonic()
        self.last_command_at = 0.0
        self.last_command_mode = ""
        self.manager_mode = ""

        now = time.monotonic()
        self.policy = ShortLongRecoveryPolicy(
            self.config,
            initial_mode=self.initial_mode,
            now=now,
        )

        self.pub_camera_mode = rospy.Publisher(
            self.camera_mode_topic, String, queue_size=1, latch=True
        )
        self.pub_policy_enable_state = rospy.Publisher(
            self.policy_enable_state_topic, Bool, queue_size=1, latch=True
        )
        self.pub_state = rospy.Publisher(
            self.state_topic, String, queue_size=1, latch=True
        )
        self.pub_reason = rospy.Publisher(
            self.reason_topic, String, queue_size=1, latch=True
        )

        if self.status_source == "tracks":
            rospy.Subscriber(
                self.short_tracks_topic,
                Float32MultiArray,
                self._cb_short_tracks,
                queue_size=10,
            )
            rospy.Subscriber(
                self.long_tracks_topic,
                Float32MultiArray,
                self._cb_long_tracks,
                queue_size=10,
            )
        else:
            rospy.Subscriber(
                self.short_rect_topic,
                Float32MultiArray,
                self._cb_short_rect,
                queue_size=10,
            )
            rospy.Subscriber(
                self.long_rect_topic,
                Float32MultiArray,
                self._cb_long_rect,
                queue_size=10,
            )

        rospy.Subscriber(
            self.camera_mode_state_topic,
            String,
            self._cb_camera_mode_state,
            queue_size=1,
        )
        rospy.Subscriber(
            self.tracking_state_topic,
            Bool,
            self._cb_tracking_state,
            queue_size=1,
        )
        rospy.Subscriber(
            self.policy_enable_topic,
            Bool,
            self._cb_policy_enable,
            queue_size=1,
        )

        self.timer = rospy.Timer(rospy.Duration(0.1), self._cb_timer)
        self._publish_policy_state()
        self.pub_reason.publish(String(data="startup"))
        rospy.loginfo(
            "[ShortLongRecovery] ready source=%s initial=%s short_stable=%d/%.2fs long_lost=%d/%.2fs grace=%.2fs timeout=%.2fs",
            self.status_source,
            self.initial_mode,
            self.config.short_stable_frames,
            self.config.short_stable_sec,
            self.config.long_lost_confirm_frames,
            self.config.long_lost_confirm_sec,
            self.config.long_startup_grace_sec,
            self.config.route_timeout_sec,
        )

    @staticmethod
    def _param_bool(name: str, default: bool) -> bool:
        value = rospy.get_param(name, default)
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    def _cb_short_tracks(self, msg: Float32MultiArray) -> None:
        observation = parse_multi_tracks(msg.data)
        if observation is None:
            rospy.logwarn_throttle(
                2.0,
                "[ShortLongRecovery] ignored malformed short tracks array (len=%d)",
                len(msg.data),
            )
            return
        self._observe_short(observation)

    def _cb_long_tracks(self, msg: Float32MultiArray) -> None:
        observation = parse_multi_tracks(msg.data)
        if observation is None:
            rospy.logwarn_throttle(
                2.0,
                "[ShortLongRecovery] ignored malformed long tracks array (len=%d)",
                len(msg.data),
            )
            return
        self._observe_long(observation)

    def _cb_short_rect(self, msg: Float32MultiArray) -> None:
        observation = parse_tracking_rect(msg.data)
        if observation is None:
            rospy.logwarn_throttle(
                2.0,
                "[ShortLongRecovery] ignored malformed short tracking_rect (len=%d)",
                len(msg.data),
            )
            return
        self._observe_short(observation)

    def _cb_long_rect(self, msg: Float32MultiArray) -> None:
        observation = parse_tracking_rect(msg.data)
        if observation is None:
            rospy.logwarn_throttle(
                2.0,
                "[ShortLongRecovery] ignored malformed long tracking_rect (len=%d)",
                len(msg.data),
            )
            return
        self._observe_long(observation)

    def _observe_short(self, observation) -> None:
        with self.lock:
            if not self._runtime_enabled():
                return
            transition = self.policy.observe_short(observation, time.monotonic())
            self._handle_transition(transition)

    def _observe_long(self, observation) -> None:
        with self.lock:
            if not self._runtime_enabled():
                return
            transition = self.policy.observe_long(observation, time.monotonic())
            self._handle_transition(transition)

    def _cb_camera_mode_state(self, msg: String) -> None:
        with self.lock:
            self.manager_mode = str(msg.data).strip().lower()

    def _cb_tracking_state(self, msg: Bool) -> None:
        with self.lock:
            enabled = bool(msg.data)
            if enabled == self.tracking_enabled:
                return
            self.tracking_enabled = enabled
            if enabled:
                self._reset_policy("tracking re-enabled")
            else:
                self._publish_policy_state()
                self.pub_reason.publish(String(data="tracking disabled"))

    def _cb_policy_enable(self, msg: Bool) -> None:
        with self.lock:
            enabled = bool(msg.data)
            if enabled == self.policy_enabled:
                self._publish_policy_state()
                return
            self.policy_enabled = enabled
            if enabled:
                self._reset_policy("policy enabled")
            else:
                self._publish_policy_state()
                self.pub_reason.publish(String(data="policy disabled"))

    def _reset_policy(self, reason: str) -> None:
        self.policy = ShortLongRecoveryPolicy(
            self.config,
            initial_mode=self.initial_mode,
            now=time.monotonic(),
        )
        self.last_command_at = 0.0
        self.last_command_mode = ""
        self._publish_policy_state()
        self.pub_reason.publish(String(data=reason))

    def _cb_timer(self, _event) -> None:
        with self.lock:
            if not self._runtime_enabled():
                self._publish_policy_state()
                return
            now = time.monotonic()
            transition = self.policy.tick(now)
            self._handle_transition(transition)
            if now - self.started_at < self.startup_delay_sec:
                return
            desired = self.policy.desired_camera_mode
            manager_mismatch = self.manager_mode and self.manager_mode != desired
            command_stale = now - self.last_command_at >= self.command_republish_sec
            if (
                self.last_command_mode != desired
                or manager_mismatch
                or command_stale
            ):
                self._publish_camera_mode(desired, now)

    def _runtime_enabled(self) -> bool:
        return bool(self.policy_enabled and self.tracking_enabled)

    def _handle_transition(self, transition: Optional[Transition]) -> None:
        if transition is None:
            return
        now = time.monotonic()
        rospy.loginfo(
            "[ShortLongRecovery] %s -> %s, camera=%s (%s)",
            transition.old_state,
            transition.new_state,
            transition.camera_mode,
            transition.reason,
        )
        self._publish_camera_mode(transition.camera_mode, now)
        self._publish_policy_state()
        self.pub_reason.publish(String(data=transition.reason))

    def _publish_camera_mode(self, mode: str, now: float) -> None:
        self.pub_camera_mode.publish(String(data=mode))
        self.last_command_mode = mode
        self.last_command_at = now

    def _publish_policy_state(self) -> None:
        enabled = self._runtime_enabled()
        self.pub_policy_enable_state.publish(Bool(data=bool(self.policy_enabled)))
        state = self.policy.state if enabled else "disabled"
        self.pub_state.publish(String(data=state))


def main() -> None:
    rospy.init_node("multi_target_short_long_recovery", anonymous=False)
    MultiTargetShortLongRecoveryNode()
    rospy.spin()


if __name__ == "__main__":
    main()
