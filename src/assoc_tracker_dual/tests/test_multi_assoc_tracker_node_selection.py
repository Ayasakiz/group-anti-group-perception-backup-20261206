#!/usr/bin/env python3

import os
import sys
import threading
import unittest
import types
from types import SimpleNamespace


SCRIPTS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scripts"))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

if "cv2" not in sys.modules:
    sys.modules["cv2"] = types.ModuleType("cv2")

from std_msgs.msg import Int32  # noqa: E402

from multi_assoc_tracker_node import MultiAssocTrackerNode, TrackerState  # noqa: E402
import rospy  # noqa: E402


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _Locker:
    def __init__(self):
        self.reset_count = 0

    def reset(self):
        self.reset_count += 1

    def apply(self, msg, **_kwargs):
        return msg


class _SingleTracker:
    def __init__(self):
        self.reset_count = 0

    def reset(self):
        self.reset_count += 1


class _Tracker:
    def __init__(self, track):
        self.track = track
        self.calls = []

    def track_by_id(self, track_id):
        self.calls.append(int(track_id))
        if self.track is not None and int(track_id) == int(self.track.id):
            return self.track
        return None


class MultiAssocTrackerNodeSelectionTest(unittest.TestCase):
    def setUp(self):
        self._orig_logwarn_throttle = rospy.logwarn_throttle
        self._orig_loginfo_throttle = rospy.loginfo_throttle
        rospy.logwarn_throttle = lambda *args, **kwargs: None
        rospy.loginfo_throttle = lambda *args, **kwargs: None
        self.addCleanup(self._restore_rospy_logging)
        self.track = SimpleNamespace(
            id=7,
            has_box=True,
            state=TrackerState.TRACKING,
            confidence=0.9,
            lost_frames=0,
        )
        self.node = MultiAssocTrackerNode.__new__(MultiAssocTrackerNode)
        self.node.tracker_lock = threading.Lock()
        self.node.tracker = _Tracker(self.track)
        self.node.single_tracker = _SingleTracker()
        self.node.requested_target_id = 0
        self.node.active_target_id = 0
        self.node.single_target_locked = False
        self.node.single_target_locked_id = 0
        self.node.single_target_lock_source = ""
        self.node.single_target_lock_seeded = False
        self.node.selected_target_single_tracker = True
        self.node.auto_select_single_tracker = True
        self.node.lock_single_after_selection = True
        self.node.target_error_frame_locker = _Locker()
        self.node.pub_selected_target_id_state = _Publisher()
        self.node.pub_gimbal_control_mode = _Publisher()
        self.node.gimbal_control_mode_topic = "/control/gimbal_control_mode"

    def _restore_rospy_logging(self):
        rospy.logwarn_throttle = self._orig_logwarn_throttle
        rospy.loginfo_throttle = self._orig_loginfo_throttle

    def test_repeated_same_selected_target_id_is_ignored(self):
        self.node._cb_selected_target_id(Int32(data=7))
        self.node._cb_selected_target_id(Int32(data=7))

        self.assertEqual(self.node.tracker.calls, [7])
        self.assertEqual(self.node.single_tracker.reset_count, 1)
        self.assertEqual(self.node.target_error_frame_locker.reset_count, 1)
        self.assertEqual(len(self.node.pub_gimbal_control_mode.messages), 1)
        self.assertEqual(self.node.requested_target_id, 7)
        self.assertEqual(self.node.active_target_id, 7)

    def test_unavailable_requested_target_is_kept_strict(self):
        self.node._cb_selected_target_id(Int32(data=7))
        self.node.tracker.track = None

        primary, source = self.node._select_primary_track_locked()

        self.assertIsNone(primary)
        self.assertEqual(source, "requested")
        self.assertEqual(self.node.requested_target_id, 7)
        self.assertEqual(self.node.active_target_id, 7)


if __name__ == "__main__":
    unittest.main()
