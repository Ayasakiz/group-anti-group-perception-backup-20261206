#!/usr/bin/env python3

import os
import sys
import unittest

import numpy as np


SCRIPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "scripts")
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from multi_assoc_tracker_core import (  # noqa: E402
    Detection,
    MultiAssocParams,
    MultiAssocTracker,
    MultiTrack,
    TrackerState,
    compute_hs_hist,
)


class MultiTrackMatchGuardTest(unittest.TestCase):
    def setUp(self):
        self.image = np.zeros((120, 120, 3), dtype=np.uint8)
        self.image[:, :] = (0, 180, 0)

    def make_params(self):
        params = MultiAssocParams()
        params.gate_dist_abs_min = 200.0
        params.gate_hist_dist = 1.0
        params.max_missed_tracking = 10
        params.max_lost_frames = 20
        params.tracking_switch_confirm_frames = 3
        params.tracking_switch_dist_ratio = 0.1
        params.tracking_switch_dist_abs_min = 20.0
        params.tracking_switch_iou_min = 0.01
        params.tracking_switch_candidate_iou_min = 0.01
        params.lost_reacquire_confirm_frames = 3
        params.lost_reacquire_iou_min = 0.01
        return params

    def make_track(self, params, state):
        track = MultiTrack(params, track_id=1)
        track.box = np.array((10.0, 40.0, 10.0, 10.0), dtype=np.float32)
        track.hist = compute_hs_hist(self.image, tuple(track.box), params)
        self.assertIsNotNone(track.hist)
        track.state = state
        track.confidence = 0.8
        return track

    @staticmethod
    def far_detection():
        return Detection(80.0, 40.0, 90.0, 50.0, 0.9, 0)

    @staticmethod
    def near_detection():
        return Detection(14.0, 40.0, 24.0, 50.0, 0.9, 0)

    def test_near_tracking_match_is_not_delayed(self):
        params = self.make_params()
        tracker = MultiAssocTracker(params)
        tracker.tracks = [self.make_track(params, TrackerState.TRACKING)]

        tracker.step(self.image, [self.near_detection()])
        track = tracker.track_by_id(1)
        self.assertIsNotNone(track)
        self.assertGreater(float(track.box[0]), 10.0)
        self.assertLess(float(track.box[0]), 14.0)
        self.assertEqual(track.missed_streak, 0)

    def test_tracking_far_jump_requires_confirmation(self):
        params = self.make_params()
        tracker = MultiAssocTracker(params)
        tracker.tracks = [self.make_track(params, TrackerState.TRACKING)]

        for expected_misses in (1, 2):
            tracker.step(self.image, [self.far_detection()])
            track = tracker.track_by_id(1)
            self.assertIsNotNone(track)
            self.assertAlmostEqual(float(track.box[0]), 10.0)
            self.assertEqual(track.missed_streak, expected_misses)
            self.assertEqual(len(tracker.candidates), 0)

        tracker.step(self.image, [self.far_detection()])
        track = tracker.track_by_id(1)
        self.assertIsNotNone(track)
        self.assertAlmostEqual(float(track.box[0]), 80.0)
        self.assertEqual(track.state, TrackerState.TRACKING)
        self.assertEqual(track.missed_streak, 0)

    def test_lost_reacquire_requires_confirmation(self):
        params = self.make_params()
        tracker = MultiAssocTracker(params)
        tracker.tracks = [self.make_track(params, TrackerState.LOST)]

        for expected_lost_frames in (1, 2):
            tracker.step(self.image, [self.far_detection()])
            track = tracker.track_by_id(1)
            self.assertIsNotNone(track)
            self.assertEqual(track.state, TrackerState.LOST)
            self.assertAlmostEqual(float(track.box[0]), 10.0)
            self.assertEqual(track.lost_frames, expected_lost_frames)

        tracker.step(self.image, [self.far_detection()])
        track = tracker.track_by_id(1)
        self.assertIsNotNone(track)
        self.assertEqual(track.state, TrackerState.TRACKING)
        self.assertAlmostEqual(float(track.box[0]), 80.0)
        self.assertEqual(track.lost_frames, 0)

    def test_confirmed_moving_candidate_preserves_velocity(self):
        params = self.make_params()
        params.use_velocity = True
        tracker = MultiAssocTracker(params)
        tracker.tracks = [self.make_track(params, TrackerState.TRACKING)]

        for x in (50.0, 60.0, 70.0):
            tracker.step(
                self.image,
                [Detection(x, 40.0, x + 10.0, 50.0, 0.9, 0)],
            )

        track = tracker.track_by_id(1)
        self.assertIsNotNone(track)
        self.assertEqual(track.state, TrackerState.TRACKING)
        self.assertFalse(track.tracking_candidate_pending)
        self.assertGreater(float(track.velocity[0]), 0.0)


if __name__ == "__main__":
    unittest.main()
