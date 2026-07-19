#!/usr/bin/env python3

import os
import sys
import unittest


SCRIPTS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scripts"))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from short_long_recovery_core import (  # noqa: E402
    MODE_LONG,
    MODE_SHORT,
    RecoveryConfig,
    RouteObservation,
    ShortLongRecoveryPolicy,
    STATE_LONG_TRACKING,
    STATE_SHORT_SEARCH,
    parse_multi_tracks,
    parse_tracking_rect,
)


def track_row(track_id=3, state=1, selected=1, confidence=0.8):
    return [
        track_id,
        100,
        200,
        20,
        18,
        confidence,
        state,
        20,
        15,
        0,
        selected,
        1,
        2,
    ]


class ParserTests(unittest.TestCase):
    def test_multi_tracks_prefers_selected_tracking_target(self):
        values = track_row(2, selected=0, confidence=0.95) + track_row(
            7, selected=1, confidence=0.5
        )
        observation = parse_multi_tracks(values)
        self.assertTrue(observation.tracking)
        self.assertEqual(observation.target_id, 7)
        self.assertEqual(observation.tracking_count, 2)

    def test_empty_tracks_means_not_tracking(self):
        self.assertEqual(parse_multi_tracks([]), RouteObservation(False, 0, 0))

    def test_malformed_tracks_are_ignored(self):
        self.assertIsNone(parse_multi_tracks([1, 2, 3]))

    def test_selected_loss_is_not_masked_by_another_tracking_target(self):
        selected_lost = track_row(7, state=2, selected=1)
        other_tracking = track_row(9, state=1, selected=0)
        observation = parse_multi_tracks(selected_lost + other_tracking)
        self.assertFalse(observation.tracking)
        self.assertEqual(observation.target_id, 0)

    def test_tracks_without_selected_row_fall_back_to_best_tracking_id(self):
        values = track_row(4, selected=0, confidence=0.5) + track_row(
            9, selected=0, confidence=0.8
        )
        observation = parse_multi_tracks(values)
        self.assertTrue(observation.tracking)
        self.assertEqual(observation.target_id, 9)

    def test_tracking_rect_parser(self):
        observation = parse_tracking_rect([10, 20, 30, 40, 0.9, 1, 1920, 1080, 9])
        self.assertTrue(observation.tracking)
        self.assertEqual(observation.target_id, 9)


class RecoveryPolicyTests(unittest.TestCase):
    def make_policy(self, initial_mode=MODE_LONG):
        config = RecoveryConfig(
            short_stable_frames=3,
            short_stable_sec=0.2,
            long_lost_confirm_frames=3,
            long_lost_confirm_sec=0.2,
            long_startup_grace_sec=1.0,
            route_timeout_sec=0.5,
        )
        return ShortLongRecoveryPolicy(config, initial_mode=initial_mode, now=0.0)

    def test_long_loss_is_ignored_during_startup_grace(self):
        policy = self.make_policy()
        for now in (0.1, 0.4, 0.9):
            self.assertIsNone(policy.observe_long(RouteObservation(False), now))
        self.assertEqual(policy.state, STATE_LONG_TRACKING)

    def test_confirmed_long_loss_switches_to_short_search(self):
        policy = self.make_policy()
        self.assertIsNone(policy.observe_long(RouteObservation(False), 1.0))
        self.assertIsNone(policy.observe_long(RouteObservation(False), 1.1))
        transition = policy.observe_long(RouteObservation(False), 1.2)
        self.assertIsNotNone(transition)
        self.assertEqual(transition.camera_mode, MODE_SHORT)
        self.assertEqual(policy.state, STATE_SHORT_SEARCH)

    def test_silent_long_route_switches_to_short_search(self):
        policy = self.make_policy()
        transition = policy.tick(1.1)
        self.assertIsNotNone(transition)
        self.assertEqual(transition.camera_mode, MODE_SHORT)

    def test_stable_short_target_switches_to_long(self):
        policy = self.make_policy(initial_mode=MODE_SHORT)
        self.assertIsNone(policy.observe_short(RouteObservation(True, 4, 1), 0.0))
        self.assertIsNone(policy.observe_short(RouteObservation(True, 4, 1), 0.1))
        transition = policy.observe_short(RouteObservation(True, 4, 1), 0.2)
        self.assertIsNotNone(transition)
        self.assertEqual(transition.camera_mode, MODE_LONG)
        self.assertEqual(policy.state, STATE_LONG_TRACKING)

    def test_short_target_id_change_restarts_stability(self):
        policy = self.make_policy(initial_mode=MODE_SHORT)
        self.assertIsNone(policy.observe_short(RouteObservation(True, 4, 1), 0.0))
        self.assertIsNone(policy.observe_short(RouteObservation(True, 4, 1), 0.1))
        self.assertIsNone(policy.observe_short(RouteObservation(True, 8, 1), 0.2))
        self.assertEqual(policy.short_stable_frames, 1)
        self.assertEqual(policy.short_stable_target_id, 8)

    def test_valid_long_tracking_never_switches_by_target_size(self):
        policy = self.make_policy()
        for index in range(1, 101):
            now = 1.0 + index * 0.1
            self.assertIsNone(policy.observe_long(RouteObservation(True, 6, 1), now))
            self.assertIsNone(policy.tick(now))
        self.assertEqual(policy.state, STATE_LONG_TRACKING)


if __name__ == "__main__":
    unittest.main()
