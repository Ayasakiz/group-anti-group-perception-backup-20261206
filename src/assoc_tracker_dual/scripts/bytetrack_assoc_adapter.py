#!/usr/bin/env python3
"""ByteTrack adapter: duck-type compatible with MultiAssocTracker.

Wraps :class:`ByteTrackTracker` (``bytetrack_tracker.py``) as a drop-in for
:class:`MultiAssocTracker` inside ``fused_multi_assoc_tracker_node`` — **without
touching any node logic**.

The adapter is a one-way read-only layer over ByteTrack's per-frame output
(``List[TrackResult]``). ByteTrack's internal Kalman / two-stage association /
lost-strack re-activation / ID allocation run fully autonomously; the adapter
only decides how to *present* those results to the node.

State-machine alignment
-----------------------
ByteTrack only returns ``Tracked`` tracks; absent tracks are either in
``lost_stracks`` (still alive, can be re-activated) or already Removed.
The adapter mirrors this directly:

* present in output          → TRACKING (update box/vel)
* absent                     → LOST     (coast box, hold last id)
* absent for ``max_lost``    → removed   (expire wrapper)

When ByteTrack re-activates a lost track, the same id reappears in results
and the wrapper goes back to TRACKING. The LOST state is needed so the node's
``_select_primary_track_locked`` / ``_seed_single_tracker_from_multitrack``
(both filter on ``state == TRACKING``) do not pick a stale coasting track.

Tunables are derived from the existing :class:`AssocParams` — no new launch
params are needed:

* ``confirm_new_tracks=True``
* ``min_hits``      ← ``init_required_hits`` (or ``init_confirm_frames``)
* ``track_buffer``  ← ``max_lost_frames``
"""

from __future__ import annotations

import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

_HERE = os.path.dirname(os.path.realpath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_tracker_core import Detection, TrackerState, compute_hs_hist  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams  # noqa: E402
from bytetrack_tracker import ByteTrackTracker, TrackResult  # noqa: E402
from iff_accumulator import IffAccumulator  # noqa: E402


def _bbox_iou(a: Tuple[float, float, float, float],
              b: Tuple[float, float, float, float]) -> float:
    ax2 = a[0] + a[2]
    ay2 = a[1] + a[3]
    bx2 = b[0] + b[2]
    by2 = b[1] + b[3]
    iw = max(0.0, min(ax2, bx2) - max(a[0], b[0]))
    ih = max(0.0, min(ay2, by2) - max(a[1], b[1]))
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    union = a[2] * a[3] + b[2] * b[3] - inter
    return inter / union if union > 0.0 else 0.0


def _match_tracks_to_detections(
    results: Sequence[TrackResult],
    detections: Sequence[Detection],
) -> List[int]:
    """Map each ByteTrack result back to its best-matching original detection.

    ByteTrack performs its own internal association and only exposes the final
    track boxes (``TrackResult.tlbr``) --- it does not report which input
    detection index each track was matched against.  The single-target tracker
    in *bound* mode needs that index (via ``last_match_idx``) to decide which
    detection to feed it.

    This helper brute-force matches by IoU with a small center-distance
    tiebreaker to recover the most likely detection index for each active
    track result.
    """
    n = len(results)
    det_boxes = [(d.xmin, d.ymin, d.w, d.h) for d in detections]
    det_cxs = [d.cx for d in detections]
    det_cys = [d.cy for d in detections]

    assigned: List[int] = [-1] * n
    used: set = set()
    scored: List[Tuple[float, int, int]] = []
    for ti, r in enumerate(results):
        tlbr = r.tlbr
        tbox = (
            float(tlbr[0]), float(tlbr[1]),
            float(tlbr[2] - tlbr[0]), float(tlbr[3] - tlbr[1]),
        )
        tcx = tbox[0] + 0.5 * tbox[2]
        tcy = tbox[1] + 0.5 * tbox[3]
        for di, dbox in enumerate(det_boxes):
            iou = _bbox_iou(tbox, dbox)
            dist = float(np.hypot(tcx - det_cxs[di], tcy - det_cys[di]))
            score = iou - 0.001 * dist
            scored.append((score, ti, di))
    scored.sort(reverse=True)
    for _score, ti, di in scored:
        if assigned[ti] >= 0 or di in used:
            continue
        assigned[ti] = di
        used.add(di)
    return assigned


def _normalize_hist(hist: np.ndarray) -> np.ndarray:
    total = float(hist.sum())
    return (hist / total).astype(np.float32) if total > 1e-6 else hist.astype(np.float32)


class _ByteTrackMultiTrack:
    """MultiTrack-compatible wrapper around one ByteTrack track.

    Exposes every attribute the node reads (directly or via ``getattr`` in
    ``_seed_single_tracker_from_multitrack_locked`` /
    ``_select_primary_track_locked``) so the single-target seeder works
    without modification.

    The HSV histogram (``hist``) is computed **lazily**: it is only built when
    first accessed (typically during single-target seeding). This avoids the
    per-frame ``calcHist`` cost for tracks that are never seeded — the common
    case in multi-target tracking.
    """

    __slots__ = (
        "p", "id", "state", "box", "_hist", "velocity", "confidence", "cls",
        "age", "hits", "consecutive_hits", "tracked_frames",
        "missed_streak", "lost_frames",
        "last_match_idx", "last_cost", "last_step_hit", "last_inflate",
        "_prev_center", "_bgr", "iff",
    )

    def __init__(self, track_id: int, params: MultiAssocParams) -> None:
        self.p = params
        self.id = int(track_id)
        self.state = TrackerState.INITIALIZING
        self.box: Optional[np.ndarray] = None       # [x, y, w, h] top-left
        self._hist: Optional[np.ndarray] = None
        self.velocity = np.zeros(2, dtype=np.float32)
        self.confidence = 0.0
        self.cls = 0
        self.iff = IffAccumulator(
            window=int(getattr(params, "iff_temporal_window", 30)),
            min_obs=int(getattr(params, "iff_temporal_min_obs", 5)),
            enable=bool(getattr(params, "iff_temporal_enable", False)),
        )
        self.age = 0
        self.hits = 0
        self.consecutive_hits = 0
        self.tracked_frames = 0
        self.missed_streak = 0
        self.lost_frames = 0
        self.last_match_idx = -1
        self.last_cost = float("inf")
        self.last_step_hit = False
        self.last_inflate = 1.0
        self._prev_center: Optional[np.ndarray] = None
        self._bgr: Optional[np.ndarray] = None       # last frame for lazy hist

    @property
    def has_box(self) -> bool:
        return self.box is not None

    @property
    def tracking_candidate_pending(self) -> bool:
        return False

    def current_box_xywh(self) -> Optional[Tuple[float, float, float, float]]:
        if self.box is None:
            return None
        return tuple(float(v) for v in self.box)

    def area(self) -> float:
        if self.box is None:
            return 0.0
        return float(max(0.0, self.box[2]) * max(0.0, self.box[3]))

    @property
    def hist(self) -> Optional[np.ndarray]:
        """Lazily-computed HSV histogram.

        Computed on first access (typically when the node seeds the single
        tracker from this multi-track) and cached. Returns None if no valid
        box / frame is available.
        """
        if self._hist is not None:
            return self._hist
        if self.box is None or self._bgr is None:
            return None
        h = compute_hs_hist(self._bgr, self.current_box_xywh(), self.p)
        if h is not None:
            self._hist = _normalize_hist(h)
        return self._hist

    @hist.setter
    def hist(self, value):
        self._hist = value

    def iff_summary(self) -> Dict[str, object]:
        """Return temporal-IFF summary dict (see IffAccumulator.summary)."""
        return self.iff.summary()

    def _coast_box(self) -> None:
        if self.box is None or not self.p.use_velocity:
            return
        self.box = self.box.copy()
        self.box[0] += self.velocity[0]
        self.box[1] += self.velocity[1]
        self.velocity *= 0.9

    def update_from_result(self, bgr_img: np.ndarray, result: TrackResult,
                           det_idx: int = -1) -> None:
        """Sync from an active ByteTrack TrackResult (matched this frame).

        ``det_idx`` is the index into the original detections list that this
        track was matched against (computed by ``_match_tracks_to_detections``
        in ``step()``).  It is stored in ``last_match_idx`` so the node's
        *bound* mode can feed the correct detection to the single-target
        tracker.
        """
        tlbr = np.asarray(result.tlbr, dtype=np.float32)
        new_box = np.array([tlbr[0], tlbr[1], tlbr[2] - tlbr[0], tlbr[3] - tlbr[1]],
                           dtype=np.float32)
        new_cx, new_cy = new_box[0] + 0.5 * new_box[2], new_box[1] + 0.5 * new_box[3]

        if self._prev_center is not None and self.p.use_velocity:
            instant_v = np.array([new_cx - self._prev_center[0],
                                  new_cy - self._prev_center[1]], dtype=np.float32)
            lr = float(self.p.velocity_lr)
            self.velocity = (1.0 - lr) * self.velocity + lr * instant_v
        self._prev_center = np.array([new_cx, new_cy], dtype=np.float32)

        if self.box is not None and self.p.use_velocity:
            alpha = float(self.p.box_blend_alpha)
            self.box = alpha * new_box + (1.0 - alpha) * self.box
        else:
            self.box = new_box.copy()

        # Invalidate cached hist so the next access recomputes from the
        # current box/frame (matches MultiTrack's per-frame hist update).
        self._bgr = bgr_img
        self._hist = None

        self.confidence = float(result.score)
        self.cls = int(result.class_id) if result.class_id is not None else 0
        self.iff.observe(self.cls)
        self.state = TrackerState.TRACKING
        self.hits += 1
        self.consecutive_hits += 1
        self.tracked_frames += 1
        self.missed_streak = 0
        self.lost_frames = 0
        self.last_step_hit = True
        self.last_inflate = 1.0
        self.last_cost = 0.0
        self.last_match_idx = int(det_idx)

    def mark_missed_step(self) -> bool:
        """Called when absent from this frame's ByteTrack output.

        Directly mirrors ByteTrack's Tracked→Lost transition: any track not
        present in results is immediately LOST. Expires after ``max_lost``
        absent frames (= ByteTrack's ``track_buffer``).

        Returns ``True`` if the track should be kept, ``False`` to expire.
        """
        self.last_step_hit = False
        self.last_match_idx = -1
        self.last_cost = float("inf")
        self.consecutive_hits = 0
        self.missed_streak += 1
        self._coast_box()

        if self.state == TrackerState.TRACKING:
            self.state = TrackerState.LOST
            self.lost_frames = 0

        self.lost_frames += 1
        return self.lost_frames < int(self.p.max_lost_frames)


class MultiAssocTrackerByteTrack:
    """Drop-in ByteTrack-backed replacement for :class:`MultiAssocTracker`.

    Public surface consumed by ``fused_multi_assoc_tracker_node``:
      ``step(bgr_img, detections, image_center=None)``
      ``reset()``
      ``tracks``            (list of _ByteTrackMultiTrack)
      ``track_by_id(tid)``
      ``counts()``
      ``snapshot(selected_track_id=0)``
      ``num_tracks``
    """

    def __init__(self, params: Optional[MultiAssocParams] = None) -> None:
        self.p = params if params is not None else MultiAssocParams()
        self.tracks: List[_ByteTrackMultiTrack] = []
        self._by_id: Dict[int, _ByteTrackMultiTrack] = {}
        self.frame_idx = 0
        min_hits = (int(self.p.init_required_hits) if self.p.init_required_hits > 0
                    else int(self.p.init_confirm_frames))
        self._bt = ByteTrackTracker(
            track_thresh=0.3,
            match_thresh=0.9,
            low_thresh=0.1,
            new_track_thresh=0.62,
            track_buffer=int(self.p.max_lost_frames) if self.p.max_lost_frames > 0 else 30,
            class_aware=False,
            confirm_new_tracks=True,
            min_hits=min_hits,
            birth_radius=60.0,
            fuse_score=False,
        )

    def reset(self) -> None:
        self.tracks.clear()
        self._by_id.clear()
        self._bt.reset()
        self.frame_idx = 0

    @property
    def num_tracks(self) -> int:
        return len(self.tracks)

    def track_by_id(self, track_id: int) -> Optional[_ByteTrackMultiTrack]:
        return self._by_id.get(int(track_id))

    def counts(self) -> Tuple[int, int, int, int]:
        total = len(self.tracks)
        tracking = sum(1 for t in self.tracks if t.state == TrackerState.TRACKING)
        initializing = sum(1 for t in self.tracks if t.state == TrackerState.INITIALIZING)
        lost = sum(1 for t in self.tracks if t.state == TrackerState.LOST)
        return total, tracking, initializing, lost

    def snapshot(self, selected_track_id: int = 0) -> List[Dict[str, object]]:
        out: List[Dict[str, object]] = []
        for track in sorted(self.tracks, key=lambda item: item.id):
            out.append({
                "id": int(track.id),
                "state": int(track.state),
                "state_name": track.state.name,
                "box": track.current_box_xywh(),
                "confidence": float(track.confidence),
                "cls": int(track.cls),
                "iff_cls": int(track.iff.temporal_cls()),
                "iff_conf": float(track.iff.confidence()),
                "age": int(track.age),
                "hits": int(track.hits),
                "tracked_frames": int(track.tracked_frames),
                "missed_streak": int(track.missed_streak),
                "lost_frames": int(track.lost_frames),
                "last_match_idx": int(track.last_match_idx),
                "last_cost": float(track.last_cost),
                "selected": int(int(track.id) == int(selected_track_id)),
            })
        return out

    def step(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
        image_center: Optional[Tuple[float, float]] = None,
    ) -> List[Dict[str, object]]:
        """Advance one frame: feed detections to ByteTrack and sync wrappers."""
        del image_center
        self.frame_idx += 1

        det_list = [
            [float(d.xmin), float(d.ymin), float(d.xmax), float(d.ymax),
             float(d.confidence), int(d.cls)]
            for d in detections
        ]
        results = self._bt.update(bgr_img, det_list)
        seen_ids = {int(r.track_id) for r in results}

        # Map each active ByteTrack result back to its best-matching original
        # detection index so the node's bound-mode single tracker gets fed.
        det_indices = _match_tracks_to_detections(results, detections)

        # Update / create wrappers for active tracks.
        for ri, r in enumerate(results):
            tid = int(r.track_id)
            wrap = self._by_id.get(tid)
            if wrap is None:
                wrap = _ByteTrackMultiTrack(tid, self.p)
                self._by_id[tid] = wrap
            wrap.age += 1
            wrap.update_from_result(bgr_img, r, det_idx=det_indices[ri])

        # Tracks absent from output → coast / mark lost / expire.
        kept: List[_ByteTrackMultiTrack] = []
        for wrap in self.tracks:
            if wrap.id in seen_ids:
                continue
            wrap.age += 1
            if wrap.mark_missed_step():
                kept.append(wrap)

        # Rebuild track list: active first, then coasting/lost (sorted by id).
        self.tracks = [self._by_id[int(r.track_id)] for r in results] + kept

        # Prune expired wrappers from the id map.
        live_ids = {w.id for w in self.tracks}
        for tid in [k for k in self._by_id if k not in live_ids]:
            del self._by_id[tid]

        return self.snapshot()


__all__ = ["MultiAssocTrackerByteTrack", "_ByteTrackMultiTrack"]
