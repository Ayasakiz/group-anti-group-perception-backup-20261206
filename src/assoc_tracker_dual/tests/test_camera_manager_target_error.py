#!/usr/bin/env python3

import os
import sys
import unittest
from types import SimpleNamespace


SCRIPTS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scripts"))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from camera_manager import CameraManager  # noqa: E402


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


class CameraManagerTargetErrorTest(unittest.TestCase):
    def setUp(self):
        self.manager = CameraManager.__new__(CameraManager)
        self.manager.forward_nontracking_target_error = False
        self.manager.forward_lost_target_error = True
        self.manager.last_forwarded_target_error_state = {0: None, 1: None}
        self.manager.target_error_frame_locker = _Locker()
        self.manager.pub_final_error = _Publisher()
        self.manager.tracking_enabled = True

    def test_lost_is_forwarded_once_but_initializing_is_filtered(self):
        lost = SimpleNamespace(z=1.0)
        initializing = SimpleNamespace(z=2.0)

        self.manager.publish_final_target_error(lost, 1)
        self.manager.publish_final_target_error(lost, 1)
        self.manager.publish_final_target_error(initializing, 1)

        self.assertEqual(self.manager.pub_final_error.messages, [lost])
        self.assertEqual(self.manager.target_error_frame_locker.reset_count, 1)

    def test_tracking_after_lost_resumes_regular_forwarding(self):
        lost = SimpleNamespace(z=1.0)
        tracking = SimpleNamespace(z=0.0)

        self.manager.publish_final_target_error(lost, 1)
        self.manager.publish_final_target_error(tracking, 1)
        self.manager.publish_final_target_error(tracking, 1)

        self.assertEqual(
            self.manager.pub_final_error.messages,
            [lost, tracking, tracking],
        )

    def test_optional_tracking_rect_validity_flag(self):
        self.assertTrue(
            self.manager.tracking_rect_measurement_valid([0.0] * 8)
        )
        self.assertTrue(
            self.manager.tracking_rect_measurement_valid([0.0] * 8 + [1.0])
        )
        self.assertFalse(
            self.manager.tracking_rect_measurement_valid([0.0] * 8 + [0.0])
        )
        self.assertTrue(
            self.manager.tracking_rect_measurement_valid([0.0] * 8 + [7.0, 1.0])
        )
        self.assertFalse(
            self.manager.tracking_rect_measurement_valid([0.0] * 8 + [7.0, 0.0])
        )


if __name__ == "__main__":
    unittest.main()
