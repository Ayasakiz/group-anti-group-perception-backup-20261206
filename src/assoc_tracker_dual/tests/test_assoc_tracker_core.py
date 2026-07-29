#!/usr/bin/env python3

import os
import sys
import unittest
from dataclasses import fields

import cv2
import numpy as np


SCRIPTS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scripts"))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from assoc_tracker_core import (  # noqa: E402
    AssocParams,
    AssocTracker,
    Detection,
    TrackerState,
    compute_hs_hist,
    load_tracker_params,
    tracking_measurement_is_valid,
)


class AssocTrackerCoreTest(unittest.TestCase):
    def test_shared_param_loader_covers_every_dataclass_field(self):
        requested = []
        overrides = {
            "~hist_s_min": "31",
            "~tracking_far_candidate_enable": "true",
            "~tracking_switch_candidate_dist_abs_min": "245.5",
        }

        def get_param(name, default):
            requested.append(name)
            return overrides.get(name, default)

        params = load_tracker_params(get_param, AssocParams())
        expected = {
            "~%s" % {"s_min": "hist_s_min", "v_min": "hist_v_min", "v_max": "hist_v_max"}.get(
                item.name,
                item.name,
            )
            for item in fields(AssocParams)
        }

        self.assertEqual(set(requested), expected)
        self.assertEqual(params.s_min, 31)
        self.assertTrue(params.tracking_far_candidate_enable)
        self.assertAlmostEqual(params.tracking_switch_candidate_dist_abs_min, 245.5)

    def test_control_measurement_expires_before_tracker_identity(self):
        self.assertTrue(
            tracking_measurement_is_valid(TrackerState.TRACKING, True, 0, 5)
        )
        self.assertTrue(
            tracking_measurement_is_valid(TrackerState.TRACKING, False, 4, 5)
        )
        self.assertFalse(
            tracking_measurement_is_valid(TrackerState.TRACKING, False, 5, 5)
        )
        self.assertFalse(
            tracking_measurement_is_valid(TrackerState.LOST, False, 18, 5)
        )
        self.assertFalse(
            tracking_measurement_is_valid(
                TrackerState.TRACKING,
                False,
                1,
                5,
                switch_pending=True,
            )
        )

    def test_small_roi_histogram_falls_back_when_mask_has_few_pixels(self):
        params = AssocParams()
        params.hist_inner_ratio = 1.0

        image = np.full((12, 12, 3), 128, dtype=np.uint8)
        image[5, 5] = (0, 255, 0)
        hist = compute_hs_hist(image, (1.0, 1.0, 10.0, 10.0), params)

        self.assertIsNotNone(hist)
        self.assertGreaterEqual(np.count_nonzero(hist), 2)
        self.assertAlmostEqual(float(hist.sum()), 1.0, places=5)

    def test_moving_pending_candidate_can_leave_frozen_track_gate(self):
        params = AssocParams()
        params.gate_dist_abs_min = 100.0
        params.gate_hist_dist = 1.0
        params.miss_retry_inflate = 1.25
        params.tracking_switch_confirm_frames = 3
        params.tracking_switch_dist_abs_min = 30.0
        params.tracking_switch_dist_ratio = 1.2
        params.tracking_switch_iou_min = 0.03
        params.tracking_switch_candidate_iou_min = 0.02
        params.max_missed_tracking = 18

        image = np.full((300, 400, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.TRACKING
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        candidates = [
            Detection(150.0, 100.0, 170.0, 120.0, 0.8, 0),
            Detection(190.0, 100.0, 210.0, 120.0, 0.8, 0),
            Detection(230.0, 100.0, 250.0, 120.0, 0.8, 0),
        ]

        tracker.step(image, [candidates[0]])
        self.assertFalse(tracker.last_step_hit)
        self.assertEqual(tracker.missed_streak, 1)
        self.assertAlmostEqual(tracker.current_box_xywh()[0], 100.0)

        tracker.step(image, [candidates[1]])
        self.assertFalse(tracker.last_step_hit)
        self.assertEqual(tracker.missed_streak, 2)

        # This candidate is outside even the inflated gate around x=100, but
        # remains stable relative to the previous pending observation at x=190.
        tracker.step(image, [candidates[2]])
        self.assertTrue(tracker.last_step_hit)
        self.assertEqual(tracker.state, TrackerState.TRACKING)
        self.assertEqual(tracker.missed_streak, 0)
        self.assertAlmostEqual(tracker.current_box_xywh()[0], 230.0)

    def test_single_far_candidate_can_confirm_outside_main_gate(self):
        params = AssocParams()
        params.gate_dist_abs_min = 90.0
        params.gate_hist_dist = 1.0
        params.miss_retry_inflate = 1.25
        params.tracking_switch_confirm_frames = 3
        params.tracking_switch_candidate_dist_ratio = 6.0
        params.tracking_switch_candidate_dist_abs_min = 120.0
        params.tracking_far_candidate_enable = True
        params.tracking_far_candidate_conf_min = 0.5
        params.tracking_far_candidate_hist_dist = 1.0

        image = np.full((300, 700, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.TRACKING
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        for x in (250.0, 400.0):
            tracker.step(image, [Detection(x, 100.0, x + 20.0, 120.0, 0.8, 0)])
            self.assertFalse(tracker.last_step_hit)
            self.assertTrue(tracker.tracking_candidate_pending)

        tracker.step(
            image,
            [Detection(550.0, 100.0, 570.0, 120.0, 0.8, 0)],
        )
        self.assertTrue(tracker.last_step_hit)
        self.assertFalse(tracker.tracking_candidate_pending)
        self.assertAlmostEqual(tracker.current_box_xywh()[0], 550.0)

    def test_multiple_far_candidates_do_not_open_wide_gate(self):
        params = AssocParams()
        params.gate_dist_abs_min = 60.0
        params.gate_hist_dist = 1.0
        params.tracking_far_candidate_enable = True
        params.tracking_far_candidate_hist_dist = 1.0

        image = np.full((300, 700, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.TRACKING
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        tracker.step(
            image,
            [
                Detection(300.0, 100.0, 320.0, 120.0, 0.9, 0),
                Detection(500.0, 100.0, 520.0, 120.0, 0.8, 0),
            ],
        )
        self.assertFalse(tracker.last_step_hit)
        self.assertFalse(tracker.tracking_candidate_pending)
        self.assertAlmostEqual(tracker.current_box_xywh()[0], 100.0)

    def test_lost_can_reacquire_a_moving_far_single_candidate(self):
        params = AssocParams()
        params.gate_dist_abs_min = 90.0
        params.gate_hist_dist = 1.0
        params.lost_reacquire_confirm_frames = 3
        params.tracking_switch_candidate_dist_ratio = 6.0
        params.tracking_switch_candidate_dist_abs_min = 120.0
        params.tracking_far_candidate_enable = True
        params.tracking_far_candidate_hist_dist = 1.0

        image = np.full((300, 700, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.LOST
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        for x in (250.0, 400.0):
            tracker.step(image, [Detection(x, 100.0, x + 20.0, 120.0, 0.8, 0)])
            self.assertEqual(tracker.state, TrackerState.LOST)

        tracker.step(
            image,
            [Detection(550.0, 100.0, 570.0, 120.0, 0.8, 0)],
        )
        self.assertEqual(tracker.state, TrackerState.TRACKING)
        self.assertTrue(tracker.last_step_hit)
        self.assertAlmostEqual(tracker.current_box_xywh()[0], 550.0)

    def test_tracking_candidate_confirmation_requires_consecutive_frames(self):
        params = AssocParams()
        params.gate_hist_dist = 1.0
        params.tracking_switch_confirm_frames = 3
        params.tracking_far_candidate_enable = True
        params.tracking_far_candidate_hist_dist = 1.0

        image = np.full((300, 700, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.TRACKING
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        for _ in range(2):
            tracker.step(
                image,
                [Detection(300.0, 100.0, 320.0, 120.0, 0.8, 0)],
            )
            tracker.step(image, [])

        self.assertFalse(tracker.last_step_hit)
        self.assertFalse(tracker.tracking_candidate_pending)
        self.assertAlmostEqual(tracker.current_box_xywh()[0], 100.0)

    def test_pending_candidate_rejects_ambiguous_or_low_confidence_followup(self):
        params = AssocParams()
        params.gate_hist_dist = 1.0
        params.tracking_switch_confirm_frames = 3
        params.tracking_far_candidate_enable = True
        params.tracking_far_candidate_hist_dist = 1.0

        image = np.full((300, 700, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.TRACKING
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        tracker.step(
            image,
            [Detection(300.0, 100.0, 320.0, 120.0, 0.8, 0)],
        )
        self.assertTrue(tracker.tracking_candidate_pending)

        tracker.step(
            image,
            [
                Detection(340.0, 100.0, 360.0, 120.0, 0.8, 0),
                Detection(350.0, 100.0, 370.0, 120.0, 0.8, 0),
            ],
        )
        self.assertFalse(tracker.last_step_hit)
        self.assertFalse(tracker.tracking_candidate_pending)

    def test_normal_lost_candidate_keeps_narrow_continuity_gate(self):
        params = AssocParams()
        params.gate_dist_abs_min = 200.0
        params.gate_hist_dist = 1.0
        params.lost_reacquire_confirm_frames = 3
        params.tracking_switch_candidate_dist_abs_min = 120.0
        params.tracking_switch_candidate_dist_ratio = 6.0

        image = np.full((300, 700, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.LOST
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        for x in (100.0, 220.0, 100.0):
            tracker.step(
                image,
                [Detection(x, 100.0, x + 20.0, 120.0, 0.8, 0)],
            )

        self.assertEqual(tracker.state, TrackerState.LOST)

    def test_confirmed_fast_candidate_preserves_motion_estimate(self):
        params = AssocParams()
        params.gate_hist_dist = 1.0
        params.tracking_switch_confirm_frames = 3
        params.tracking_far_candidate_enable = True
        params.tracking_far_candidate_hist_dist = 1.0
        params.use_velocity = True

        image = np.full((300, 900, 3), (0, 180, 0), dtype=np.uint8)
        tracker = AssocTracker(params)
        tracker.state = TrackerState.TRACKING
        tracker.box = np.array((100.0, 100.0, 20.0, 20.0), dtype=np.float32)
        tracker.hist = compute_hs_hist(image, tuple(tracker.box), params)

        for x in (250.0, 400.0, 550.0):
            tracker.step(
                image,
                [Detection(x, 100.0, x + 20.0, 120.0, 0.8, 0)],
            )

        self.assertTrue(tracker.last_step_hit)
        self.assertGreater(float(tracker.velocity[0]), 0.0)


if __name__ == "__main__":
    unittest.main()
