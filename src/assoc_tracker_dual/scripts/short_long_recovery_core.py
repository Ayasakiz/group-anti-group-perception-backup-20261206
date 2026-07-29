#!/usr/bin/env python3
"""State machine and message parsers for short/long focus recovery."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional, Sequence


TRACKER_INITIALIZING = 0
TRACKER_TRACKING = 1
TRACKER_LOST = 2

MODE_SHORT = "short"
MODE_LONG = "long"

STATE_SHORT_SEARCH = "short_search"
STATE_LONG_TRACKING = "long_tracking"

MULTI_TRACK_FIELD_COUNT = 13
TIME_EPSILON_SEC = 1e-9


@dataclass(frozen=True)
class RouteObservation:
    """Tracking state derived from one route output message."""

    tracking: bool
    target_id: int = 0
    tracking_count: int = 0


@dataclass(frozen=True)
class RecoveryConfig:
    """Debounce and timeout settings for the recovery policy."""

    short_stable_frames: int = 10
    short_stable_sec: float = 0.5
    long_lost_confirm_frames: int = 5
    long_lost_confirm_sec: float = 0.3
    long_startup_grace_sec: float = 2.0
    route_timeout_sec: float = 1.0
    require_same_short_target: bool = True
    require_positive_target_id: bool = True

    def __post_init__(self) -> None:
        if self.short_stable_frames < 1:
            raise ValueError("short_stable_frames must be >= 1")
        if self.short_stable_sec < 0.0:
            raise ValueError("short_stable_sec must be >= 0")
        if self.long_lost_confirm_frames < 1:
            raise ValueError("long_lost_confirm_frames must be >= 1")
        if self.long_lost_confirm_sec < 0.0:
            raise ValueError("long_lost_confirm_sec must be >= 0")
        if self.long_startup_grace_sec < 0.0:
            raise ValueError("long_startup_grace_sec must be >= 0")
        if self.route_timeout_sec <= 0.0:
            raise ValueError("route_timeout_sec must be > 0")


@dataclass(frozen=True)
class Transition:
    old_state: str
    new_state: str
    camera_mode: str
    reason: str


def _finite_float(value) -> Optional[float]:
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    if parsed != parsed or parsed in (float("inf"), float("-inf")):
        return None
    return parsed


def parse_multi_tracks(values: Iterable[float]) -> Optional[RouteObservation]:
    """Parse mul_track's 13-value rows and report whether any track is active.

    A malformed non-empty array is ignored by returning ``None``. An empty
    array is valid and means that the route currently has no tracking target.
    """

    data = list(values)
    if not data:
        return RouteObservation(tracking=False)
    if len(data) % MULTI_TRACK_FIELD_COUNT != 0:
        return None

    candidates = []
    selected_rows = []
    for offset in range(0, len(data), MULTI_TRACK_FIELD_COUNT):
        row = data[offset : offset + MULTI_TRACK_FIELD_COUNT]
        parsed = [_finite_float(item) for item in row]
        if any(item is None for item in parsed):
            return None

        track_id = int(parsed[0])
        width = float(parsed[3])
        height = float(parsed[4])
        confidence = float(parsed[5])
        state = int(parsed[6])
        hits = int(parsed[8])
        selected = int(parsed[10])
        row_info = (selected == 1, confidence, hits, -track_id, track_id, state, width, height)
        if selected == 1:
            selected_rows.append(row_info)
        if state == TRACKER_TRACKING and width > 0.0 and height > 0.0:
            candidates.append(row_info)

    # ``selected=1`` identifies the target currently sent to the gimbal. Its
    # loss must not be masked by another unrelated target that is still alive.
    if selected_rows:
        selected_row = max(selected_rows)
        selected_tracking = (
            selected_row[5] == TRACKER_TRACKING
            and selected_row[6] > 0.0
            and selected_row[7] > 0.0
        )
        return RouteObservation(
            tracking=selected_tracking,
            target_id=int(selected_row[4]) if selected_tracking else 0,
            tracking_count=len(candidates),
        )

    if not candidates:
        return RouteObservation(tracking=False)

    best = max(candidates)
    return RouteObservation(
        tracking=True,
        target_id=int(best[4]),
        tracking_count=len(candidates),
    )


def parse_tracking_rect(values: Sequence[float]) -> Optional[RouteObservation]:
    """Parse the selected-target ``tracking_rect`` compatibility output."""

    data = list(values)
    if len(data) < 6:
        return None
    parsed = [_finite_float(item) for item in data[:6]]
    if any(item is None for item in parsed):
        return None

    state = int(parsed[5])
    width = float(parsed[2])
    height = float(parsed[3])
    target_id = 0
    if len(data) >= 9:
        parsed_id = _finite_float(data[8])
        if parsed_id is None:
            return None
        target_id = int(parsed_id)

    tracking = state == TRACKER_TRACKING and width > 0.0 and height > 0.0
    return RouteObservation(
        tracking=tracking,
        target_id=target_id if tracking else 0,
        tracking_count=1 if tracking else 0,
    )


class ShortLongRecoveryPolicy:
    """Keep long focus active, falling back to short focus only after loss."""

    def __init__(
        self,
        config: RecoveryConfig,
        *,
        initial_mode: str = MODE_LONG,
        now: float = 0.0,
    ) -> None:
        if initial_mode not in (MODE_SHORT, MODE_LONG):
            raise ValueError("initial_mode must be 'short' or 'long'")
        self.config = config
        self.state = (
            STATE_SHORT_SEARCH if initial_mode == MODE_SHORT else STATE_LONG_TRACKING
        )
        self.state_enter_time = float(now)
        self.last_short_observation_time: Optional[float] = None
        self.last_long_observation_time: Optional[float] = None
        self.short_stable_target_id = 0
        self.short_stable_frames = 0
        self.short_stable_since: Optional[float] = None
        self.long_lost_frames = 0
        self.long_lost_since: Optional[float] = None

    @property
    def desired_camera_mode(self) -> str:
        return MODE_SHORT if self.state == STATE_SHORT_SEARCH else MODE_LONG

    def observe_short(
        self,
        observation: RouteObservation,
        now: float,
    ) -> Optional[Transition]:
        now = float(now)
        self.last_short_observation_time = now
        if self.state != STATE_SHORT_SEARCH:
            return None

        valid = bool(observation.tracking)
        if self.config.require_positive_target_id and observation.target_id <= 0:
            valid = False

        if not valid:
            self._reset_short_stability()
            return None

        same_target = (
            not self.config.require_same_short_target
            or self.short_stable_target_id <= 0
            or int(observation.target_id) == self.short_stable_target_id
        )
        if not same_target:
            self._reset_short_stability()

        if self.short_stable_frames == 0:
            self.short_stable_target_id = int(observation.target_id)
            self.short_stable_since = now
        self.short_stable_frames += 1

        elapsed = (
            now - self.short_stable_since
            if self.short_stable_since is not None
            else 0.0
        )
        if (
            self.short_stable_frames >= self.config.short_stable_frames
            and elapsed + TIME_EPSILON_SEC >= self.config.short_stable_sec
        ):
            return self._enter(
                STATE_LONG_TRACKING,
                now,
                "short target id=%d stable for %d frames / %.2fs"
                % (
                    int(observation.target_id),
                    self.short_stable_frames,
                    elapsed,
                ),
            )
        return None

    def observe_long(
        self,
        observation: RouteObservation,
        now: float,
    ) -> Optional[Transition]:
        now = float(now)
        self.last_long_observation_time = now
        if self.state != STATE_LONG_TRACKING:
            return None

        if observation.tracking:
            self._reset_long_loss()
            return None

        if now - self.state_enter_time < self.config.long_startup_grace_sec:
            return None

        if self.long_lost_frames == 0:
            self.long_lost_since = now
        self.long_lost_frames += 1
        elapsed = (
            now - self.long_lost_since
            if self.long_lost_since is not None
            else 0.0
        )
        if (
            self.long_lost_frames >= self.config.long_lost_confirm_frames
            and elapsed + TIME_EPSILON_SEC >= self.config.long_lost_confirm_sec
        ):
            return self._enter(
                STATE_SHORT_SEARCH,
                now,
                "long target lost for %d frames / %.2fs"
                % (self.long_lost_frames, elapsed),
            )
        return None

    def tick(self, now: float) -> Optional[Transition]:
        """Detect a silent/stalled long-focus route."""

        now = float(now)
        if self.state != STATE_LONG_TRACKING:
            return None
        if now - self.state_enter_time < self.config.long_startup_grace_sec:
            return None

        reference = self.last_long_observation_time
        if reference is None:
            reference = self.state_enter_time
        silence = now - reference
        if silence <= self.config.route_timeout_sec:
            return None
        return self._enter(
            STATE_SHORT_SEARCH,
            now,
            "long route silent for %.2fs" % silence,
        )

    def _enter(self, state: str, now: float, reason: str) -> Transition:
        old_state = self.state
        self.state = state
        self.state_enter_time = float(now)
        self._reset_short_stability()
        self._reset_long_loss()
        if state == STATE_LONG_TRACKING:
            self.last_long_observation_time = None
        else:
            self.last_short_observation_time = None
        return Transition(
            old_state=old_state,
            new_state=state,
            camera_mode=self.desired_camera_mode,
            reason=reason,
        )

    def _reset_short_stability(self) -> None:
        self.short_stable_target_id = 0
        self.short_stable_frames = 0
        self.short_stable_since = None

    def _reset_long_loss(self) -> None:
        self.long_lost_frames = 0
        self.long_lost_since = None
