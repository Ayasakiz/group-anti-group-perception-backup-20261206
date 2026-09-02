#!/usr/bin/env python3
"""Multi-target association tracker core.

This module keeps the single-target tracker's detection representation,
histogram appearance model, gates, and costs, then adds a small multi-target
manager around them:

* each target owns an independent track state;
* frame-to-frame association is solved with Hungarian assignment when SciPy is
  available, with an exact small-N fallback when it is not;
* unmatched detections go through a candidate pool before receiving a stable id.

It has no ROS dependency and can be unit-tested offline.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

try:  # SciPy is present on the target machine, but keep a no-dependency fallback.
    from scipy.optimize import linear_sum_assignment as _linear_sum_assignment
except Exception:  # pragma: no cover - exercised only on stripped deployments
    _linear_sum_assignment = None

_HERE = os.path.dirname(os.path.realpath(__file__))
_PKG_DIR = os.path.dirname(_HERE)
_SRC_DIR = os.path.dirname(_PKG_DIR)
_ASSOC_TRACKER_SCRIPTS_DIR = os.path.join(_SRC_DIR, "assoc_tracker_dual", "scripts")
for _path in (_HERE, _ASSOC_TRACKER_SCRIPTS_DIR):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from assoc_tracker_core import (  # noqa: E402
    AssocParams,
    Detection,
    TrackerState,
    _CostBreak,
    bbox_iou_xywh,
    candidate_boxes_are_stable,
    compute_hs_hist,
    hist_distance,
    updated_candidate_velocity,
)

from iff_accumulator import IffAccumulator  # noqa: E402


INF_COST = float("inf")


@dataclass
class MultiAssocParams(AssocParams):
    """Multi-target parameters.

    Most fields come from :class:`AssocParams`; the fields below only control
    multi-target bookkeeping and promotion.
    """

    max_tracks: int = 16
    max_candidates: int = 32
    new_track_iou_thresh: float = 0.3
    candidate_max_idle: int = 6
    candidate_assoc_inflate: float = 1.2
    primary_strategy: str = "confidence"  # confidence / area / oldest

    # Keep the established multi-target defaults while sharing the newer
    # configurable pending-candidate implementation with the single tracker.
    tracking_switch_candidate_dist_ratio: float = 2.0
    tracking_switch_candidate_dist_abs_min: float = 12.0


def _finite_and_allowed(cost: float, cost_threshold: float) -> bool:
    if not math.isfinite(float(cost)):
        return False
    if math.isfinite(float(cost_threshold)) and float(cost) >= float(cost_threshold):
        return False
    return True


def _greedy_assign(
    cost_mat: np.ndarray,
    rows: Sequence[int],
    cols: Sequence[int],
    cost_threshold: float = INF_COST,
) -> Tuple[List[Tuple[int, int, float]], List[int], List[int]]:
    """Small, deterministic fallback for very large fallback matrices."""

    used_rows = set()
    used_cols = set()
    matches: List[Tuple[int, int, float]] = []

    while True:
        best: Optional[Tuple[float, int, int]] = None
        for r in rows:
            if r in used_rows:
                continue
            for c in cols:
                if c in used_cols:
                    continue
                cost = float(cost_mat[r, c])
                if not _finite_and_allowed(cost, cost_threshold):
                    continue
                if best is None or cost < best[0]:
                    best = (cost, r, c)
        if best is None:
            break
        cost, r, c = best
        matches.append((r, c, cost))
        used_rows.add(r)
        used_cols.add(c)

    unmatched_rows = [r for r in rows if r not in used_rows]
    unmatched_cols = [c for c in cols if c not in used_cols]
    return matches, unmatched_rows, unmatched_cols


def _exact_assign_fallback(
    cost_mat: np.ndarray,
    rows: Sequence[int],
    cols: Sequence[int],
    cost_threshold: float = INF_COST,
) -> Tuple[List[Tuple[int, int, float]], List[int], List[int]]:
    """Exact max-cardinality/min-cost assignment for small matrices.

    The objective is lexicographic: maximize the number of finite matches, then
    minimize total cost. This mirrors Hungarian assignment with dummy rows/cols,
    while allowing tracks and detections to remain unmatched.
    """

    rows = list(rows)
    cols = list(cols)
    r_count = len(rows)
    c_count = len(cols)
    if r_count == 0 or c_count == 0:
        return [], rows, cols

    if c_count > 20 or r_count > 40:
        return _greedy_assign(cost_mat, rows, cols, cost_threshold)

    sub = np.asarray(cost_mat[np.ix_(rows, cols)], dtype=np.float64)
    valid = np.isfinite(sub)
    if math.isfinite(float(cost_threshold)):
        valid &= sub < float(cost_threshold)
    if not bool(valid.any()):
        return [], rows, cols

    @lru_cache(maxsize=None)
    def solve(row_pos: int, used_mask: int) -> Tuple[int, float, Tuple[Tuple[int, int], ...]]:
        if row_pos >= r_count:
            return 0, 0.0, ()

        best_count, best_cost, best_pairs = solve(row_pos + 1, used_mask)

        for col_pos in range(c_count):
            bit = 1 << col_pos
            if used_mask & bit:
                continue
            if not bool(valid[row_pos, col_pos]):
                continue
            tail_count, tail_cost, tail_pairs = solve(row_pos + 1, used_mask | bit)
            cand_count = tail_count + 1
            cand_cost = tail_cost + float(sub[row_pos, col_pos])
            if cand_count > best_count or (
                cand_count == best_count and cand_cost < best_cost
            ):
                best_count = cand_count
                best_cost = cand_cost
                best_pairs = ((row_pos, col_pos),) + tail_pairs
        return best_count, best_cost, best_pairs

    _, _, rel_pairs = solve(0, 0)
    matches = [
        (rows[rp], cols[cp], float(cost_mat[rows[rp], cols[cp]]))
        for rp, cp in rel_pairs
    ]
    used_rows = {r for r, _, _ in matches}
    used_cols = {c for _, c, _ in matches}
    unmatched_rows = [r for r in rows if r not in used_rows]
    unmatched_cols = [c for c in cols if c not in used_cols]
    return matches, unmatched_rows, unmatched_cols


def hungarian_assign(
    cost_mat: np.ndarray,
    rows: Sequence[int],
    cols: Sequence[int],
    cost_threshold: float = INF_COST,
) -> Tuple[List[Tuple[int, int, float]], List[int], List[int]]:
    """Return assignment matches plus unmatched row/col indices.

    ``cost_mat`` can contain ``inf`` for gated-out pairs. Returned matches are
    always finite and below ``cost_threshold`` when a finite threshold is given.
    """

    rows = list(rows)
    cols = list(cols)
    if not rows or not cols:
        return [], rows, cols

    sub = np.asarray(cost_mat[np.ix_(rows, cols)], dtype=np.float64)
    valid = np.isfinite(sub)
    if math.isfinite(float(cost_threshold)):
        valid &= sub < float(cost_threshold)
    if not bool(valid.any()):
        return [], rows, cols

    if _linear_sum_assignment is None:
        return _exact_assign_fallback(cost_mat, rows, cols, cost_threshold)

    finite_values = sub[valid]
    invalid_cost = max(1e6, float(np.max(finite_values)) * 1000.0 + 1.0)
    work = np.where(valid, sub, invalid_cost)
    rel_rows, rel_cols = _linear_sum_assignment(work)

    matches: List[Tuple[int, int, float]] = []
    used_rows = set()
    used_cols = set()
    for rp, cp in zip(rel_rows, rel_cols):
        if not bool(valid[rp, cp]):
            continue
        r = rows[int(rp)]
        c = cols[int(cp)]
        cost = float(cost_mat[r, c])
        matches.append((r, c, cost))
        used_rows.add(r)
        used_cols.add(c)

    unmatched_rows = [r for r in rows if r not in used_rows]
    unmatched_cols = [c for c in cols if c not in used_cols]
    return matches, unmatched_rows, unmatched_cols


def _area_log_cost(area_ratio: float, area_ratio_max: float) -> float:
    denom = abs(math.log(max(float(area_ratio_max), 1.000001)))
    return min(1.0, abs(math.log(max(float(area_ratio), 1e-6))) / max(denom, 1e-6))


def _normalize_hist(hist: np.ndarray) -> np.ndarray:
    total = float(hist.sum())
    if total > 1e-6:
        return (hist / total).astype(np.float32)
    return hist.astype(np.float32)


class MultiTrack:
    """One target track with its own state, template, and motion estimate."""

    def __init__(self, params: MultiAssocParams, track_id: int) -> None:
        self.p = params
        self.id = int(track_id)

        self.state = TrackerState.INITIALIZING
        self.box: Optional[np.ndarray] = None
        self.hist: Optional[np.ndarray] = None
        self.velocity = np.zeros(2, dtype=np.float32)
        self.confidence = 0.0
        self.cls = 0
        # 时序 IFF 累积器（纯旁路）：每帧 cls 更新后 observe()，外部读 iff_summary()。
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
        self._init_hit_history: List[bool] = []

        self.last_match_idx = -1
        self.last_cost = INF_COST
        self.last_step_hit = False
        self.last_inflate = 1.0

        self._lost_candidate_box: Optional[np.ndarray] = None
        self._lost_candidate_hits = 0
        self._lost_candidate_velocity = np.zeros(2, dtype=np.float32)
        self._tracking_candidate_box: Optional[np.ndarray] = None
        self._tracking_candidate_hits = 0
        self._tracking_candidate_velocity = np.zeros(2, dtype=np.float32)

    @property
    def has_box(self) -> bool:
        return self.box is not None

    @property
    def tracking_candidate_pending(self) -> bool:
        return self._tracking_candidate_box is not None and self._tracking_candidate_hits > 0

    def current_box_xywh(self) -> Optional[Tuple[float, float, float, float]]:
        if self.box is None:
            return None
        return tuple(float(v) for v in self.box)

    def area(self) -> float:
        if self.box is None:
            return 0.0
        return float(max(0.0, self.box[2]) * max(0.0, self.box[3]))

    def iff_summary(self) -> Dict[str, object]:
        """Return temporal-IFF summary dict (see IffAccumulator.summary)."""
        return self.iff.summary()

    def predicted_box(self) -> Optional[Tuple[float, float, float, float]]:
        if self.box is None:
            return None
        px, py, pw, ph = (float(v) for v in self.box)
        if self.p.use_velocity:
            px += float(self.velocity[0])
            py += float(self.velocity[1])
        return px, py, pw, ph

    def _record_init_frame(self, hit: bool) -> None:
        win = max(1, int(self.p.init_window_size))
        self._init_hit_history.append(bool(hit))
        excess = len(self._init_hit_history) - win
        if excess > 0:
            del self._init_hit_history[:excess]

    def init_window_hits(self) -> int:
        return sum(1 for item in self._init_hit_history if item)

    def _init_graduation_ready(self) -> bool:
        if self.p.init_required_hits > 0:
            return self.init_window_hits() >= int(self.p.init_required_hits)
        return self.consecutive_hits >= int(self.p.init_confirm_frames)

    def _clear_lost_candidate(self) -> None:
        had_candidate = self._lost_candidate_box is not None
        self._lost_candidate_box = None
        self._lost_candidate_hits = 0
        if had_candidate:
            self._lost_candidate_velocity[:] = 0.0

    def _clear_tracking_candidate(self) -> None:
        had_candidate = self._tracking_candidate_box is not None
        self._tracking_candidate_box = None
        self._tracking_candidate_hits = 0
        if had_candidate:
            self._tracking_candidate_velocity[:] = 0.0

    @staticmethod
    def _candidate_stable(
        old_box: Tuple[float, float, float, float],
        new_box: Tuple[float, float, float, float],
        iou_min: float,
        dist_ratio: float = 2.0,
        dist_abs_min: float = 12.0,
    ) -> bool:
        return candidate_boxes_are_stable(
            old_box,
            new_box,
            iou_min,
            dist_ratio,
            dist_abs_min,
        )

    def _note_lost_candidate(self, det: Detection) -> bool:
        confirm_frames = max(1, int(self.p.lost_reacquire_confirm_frames))
        det_box = np.array(det.as_xywh(), dtype=np.float32)
        if confirm_frames <= 1:
            self._lost_candidate_box = det_box
            self._lost_candidate_hits = 1
            self._lost_candidate_velocity[:] = 0.0
            return True

        if self._lost_candidate_box is None:
            self._lost_candidate_box = det_box
            self._lost_candidate_hits = 1
            self._lost_candidate_velocity[:] = 0.0
            return False

        old = tuple(float(value) for value in self._lost_candidate_box)
        new = det.as_xywh()
        if self._candidate_stable(old, new, self.p.lost_reacquire_iou_min):
            self._lost_candidate_hits += 1
            self._lost_candidate_velocity = updated_candidate_velocity(
                self._lost_candidate_velocity,
                old,
                new,
                self.p.velocity_lr,
            )
        else:
            self._lost_candidate_hits = 1
            self._lost_candidate_velocity[:] = 0.0
        self._lost_candidate_box = det_box
        return self._lost_candidate_hits >= confirm_frames

    def _note_tracking_candidate(self, det: Detection) -> bool:
        confirm_frames = max(1, int(self.p.tracking_switch_confirm_frames))
        det_box = np.array(det.as_xywh(), dtype=np.float32)
        if confirm_frames <= 1:
            self._tracking_candidate_box = det_box
            self._tracking_candidate_hits = 1
            self._tracking_candidate_velocity[:] = 0.0
            return True

        if self._tracking_candidate_box is None:
            self._tracking_candidate_box = det_box
            self._tracking_candidate_hits = 1
            self._tracking_candidate_velocity[:] = 0.0
            return False

        old = tuple(float(value) for value in self._tracking_candidate_box)
        new = det.as_xywh()
        if self._candidate_stable(
            old,
            new,
            self.p.tracking_switch_candidate_iou_min,
            self.p.tracking_switch_candidate_dist_ratio,
            self.p.tracking_switch_candidate_dist_abs_min,
        ):
            self._tracking_candidate_hits += 1
            self._tracking_candidate_velocity = updated_candidate_velocity(
                self._tracking_candidate_velocity,
                old,
                new,
                self.p.velocity_lr,
            )
        else:
            self._tracking_candidate_hits = 1
            self._tracking_candidate_velocity[:] = 0.0
        self._tracking_candidate_box = det_box
        return self._tracking_candidate_hits >= confirm_frames

    def _is_tracking_switch_like(self, det: Detection) -> bool:
        if self.box is None:
            return False

        bx, by, bw, bh = (float(value) for value in self.box)
        pred_x, pred_y = bx, by
        if self.p.use_velocity:
            pred_x += float(self.velocity[0])
            pred_y += float(self.velocity[1])

        cur_box = (bx, by, bw, bh)
        pred_box = (pred_x, pred_y, bw, bh)
        det_box = det.as_xywh()
        diag = max(1.0, float(math.hypot(bw, bh)))
        dist_gate = max(
            float(self.p.tracking_switch_dist_abs_min),
            float(self.p.tracking_switch_dist_ratio) * diag,
        )

        cur_cx = bx + 0.5 * bw
        cur_cy = by + 0.5 * bh
        pred_cx = pred_x + 0.5 * bw
        pred_cy = pred_y + 0.5 * bh
        det_cx = det_box[0] + 0.5 * det_box[2]
        det_cy = det_box[1] + 0.5 * det_box[3]
        dist_cur = float(math.hypot(det_cx - cur_cx, det_cy - cur_cy))
        dist_pred = float(math.hypot(det_cx - pred_cx, det_cy - pred_cy))
        iou_cur = bbox_iou_xywh(cur_box, det_box)
        iou_pred = bbox_iou_xywh(pred_box, det_box)
        iou_min = max(0.0, float(self.p.tracking_switch_iou_min))
        return bool(
            dist_cur > dist_gate
            and dist_pred > dist_gate
            and iou_cur < iou_min
            and iou_pred < iou_min
        )

    def prepare_match(self, det: Detection) -> Tuple[bool, bool]:
        """Validate a Hungarian match before it can move the track's box.

        Returns ``(accepted, replace_box)``. Suspicious matches stay consumed for
        this frame so they cannot immediately create a duplicate target id.
        """
        if self.state == TrackerState.LOST:
            return self._note_lost_candidate(det), True

        if self.state == TrackerState.TRACKING:
            if self._is_tracking_switch_like(det):
                return self._note_tracking_candidate(det), True
            self._clear_tracking_candidate()

        return True, False

    def cost_for_det(
        self,
        bgr_img: np.ndarray,
        det: Detection,
        inflate: float,
        det_hist_cache: Optional[Dict[int, Optional[np.ndarray]]] = None,
        det_idx: int = -1,
    ) -> Optional[_CostBreak]:
        if self.box is None or self.hist is None:
            return None

        pred_box = self.predicted_box()
        if pred_box is None:
            return None
        px, py, pw, ph = pred_box
        pcx = px + 0.5 * pw
        pcy = py + 0.5 * ph
        diag = max(1.0, float(math.hypot(pw, ph)))

        gate_dist = max(
            float(self.p.gate_dist_ratio) * float(inflate) * diag,
            float(self.p.gate_dist_abs_min) * float(inflate),
        )
        gate_area_min = float(self.p.gate_area_ratio_min) / max(1e-6, float(inflate))
        gate_area_max = float(self.p.gate_area_ratio_max) * float(inflate)
        gate_hist = min(1.0, float(self.p.gate_hist_dist) * float(inflate))

        if self.state == TrackerState.LOST:
            gate_iou = max(0.0, float(self.p.lost_gate_iou_min))
        else:
            gate_iou = max(0.0, float(self.p.gate_iou_min) / max(1.0, float(inflate)))

        dist = float(math.hypot(det.cx - pcx, det.cy - pcy))
        if dist > gate_dist:
            return None

        area_self = max(1.0, float(self.box[2] * self.box[3]))
        area_ratio = float(det.area) / area_self
        if area_ratio < gate_area_min or area_ratio > gate_area_max:
            return None

        iou = bbox_iou_xywh(pred_box, det.as_xywh())
        if gate_iou > 0.0 and iou < gate_iou:
            return None

        det_hist = _cached_det_hist(bgr_img, det, self.p, det_hist_cache, det_idx)
        if det_hist is None:
            return None
        h_dist = hist_distance(self.hist, det_hist)
        if h_dist > gate_hist:
            return None

        d_cost = dist / max(1e-3, gate_dist)
        s_cost = _area_log_cost(area_ratio, self.p.gate_area_ratio_max)
        h_cost = min(1.0, h_dist / max(1e-3, float(self.p.gate_hist_dist)))
        iou_cost = 1.0 - min(1.0, max(0.0, iou))
        total = (
            float(self.p.w_dist) * d_cost
            + float(self.p.w_area) * s_cost
            + float(self.p.w_hist) * h_cost
            + float(self.p.w_iou) * iou_cost
        )
        return _CostBreak(total, d_cost, s_cost, h_cost, iou_cost)

    def apply_match(
        self,
        bgr_img: np.ndarray,
        det: Detection,
        det_idx: int,
        cost: float,
        inflate: float,
        replace_box: bool = False,
    ) -> None:
        was_lost = self.state == TrackerState.LOST
        candidate_velocity = None
        if was_lost:
            candidate_velocity = self._lost_candidate_velocity.copy()
        elif replace_box:
            candidate_velocity = self._tracking_candidate_velocity.copy()
        self._apply_update(
            bgr_img,
            det,
            cost,
            blend_box=not was_lost and not replace_box,
        )
        if self.p.use_velocity and candidate_velocity is not None:
            self.velocity = candidate_velocity

        self.cls = int(det.cls)
        self.iff.observe(self.cls)
        self.last_match_idx = int(det_idx)
        self.last_cost = float(cost)
        self.last_step_hit = True
        self.last_inflate = float(inflate)
        self.hits += 1
        self.consecutive_hits += 1

        if was_lost:
            self.state = TrackerState.TRACKING
            self.missed_streak = 0
            self.lost_frames = 0
            self._init_hit_history.clear()
        elif self.state == TrackerState.INITIALIZING:
            self._record_init_frame(True)
            if self.hist is not None and self._init_graduation_ready():
                self.state = TrackerState.TRACKING
                self.missed_streak = 0
                self._init_hit_history.clear()
        else:
            self.missed_streak = 0

        self._clear_lost_candidate()
        self._clear_tracking_candidate()

        if self.state == TrackerState.TRACKING:
            self.tracked_frames += 1

    def notify_unmatched(self) -> bool:
        self.last_match_idx = -1
        self.last_cost = INF_COST
        self.last_step_hit = False
        self.consecutive_hits = 0

        if self.state == TrackerState.INITIALIZING:
            self._record_init_frame(False)
            return True

        if self.state == TrackerState.TRACKING:
            self.missed_streak += 1
            self._coast_box()
            if self.missed_streak >= int(self.p.max_missed_tracking):
                self.state = TrackerState.LOST
                self.lost_frames = 0
                self._clear_lost_candidate()
                self._clear_tracking_candidate()
            return True

        self.lost_frames += 1
        self._coast_box()
        return self.lost_frames < int(self.p.max_lost_frames)

    def _apply_update(
        self,
        bgr_img: np.ndarray,
        det: Detection,
        cost: float,
        blend_box: bool = True,
    ) -> None:
        new_box = np.array(det.as_xywh(), dtype=np.float32)
        if blend_box and self.box is not None:
            alpha = float(self.p.box_blend_alpha)
            old = self.box
            old_cx = old[0] + 0.5 * old[2]
            old_cy = old[1] + 0.5 * old[3]
            new_cx = new_box[0] + 0.5 * new_box[2]
            new_cy = new_box[1] + 0.5 * new_box[3]
            instant_v = np.array([new_cx - old_cx, new_cy - old_cy], dtype=np.float32)
            lr = float(self.p.velocity_lr)
            self.velocity = (1.0 - lr) * self.velocity + lr * instant_v
            self.box = alpha * new_box + (1.0 - alpha) * old
        else:
            self.box = new_box
            self.velocity[:] = 0.0

        if cost <= float(self.p.hist_update_cost_th) or self.hist is None:
            det_hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
            if det_hist is not None:
                if self.hist is None:
                    self.hist = det_hist
                else:
                    beta = float(self.p.hist_blend_beta)
                    self.hist = _normalize_hist((1.0 - beta) * self.hist + beta * det_hist)

        self.confidence = float(det.confidence)

    def _coast_box(self) -> None:
        if self.box is None or not self.p.use_velocity:
            return
        self.box[0] += self.velocity[0]
        self.box[1] += self.velocity[1]
        self.velocity *= 0.9


@dataclass
class _Candidate:
    box: np.ndarray
    hist: Optional[np.ndarray]
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2, dtype=np.float32))
    confidence: float = 0.0
    cls: int = 0
    consecutive_hits: int = 1
    idle_frames: int = 0
    hit_history: List[bool] = field(default_factory=lambda: [True])
    iff: Optional[IffAccumulator] = None


def _cached_det_hist(
    bgr_img: np.ndarray,
    det: Detection,
    params: AssocParams,
    det_hist_cache: Optional[Dict[int, Optional[np.ndarray]]],
    det_idx: int,
) -> Optional[np.ndarray]:
    if det_hist_cache is not None and det_idx >= 0 and det_idx in det_hist_cache:
        return det_hist_cache[det_idx]
    det_hist = compute_hs_hist(bgr_img, det.as_xywh(), params)
    if det_hist_cache is not None and det_idx >= 0:
        det_hist_cache[det_idx] = det_hist
    return det_hist


class MultiAssocTracker:
    """Association-based multi-target tracker."""

    def __init__(self, params: Optional[MultiAssocParams] = None) -> None:
        self.p = params if params is not None else MultiAssocParams()
        self.tracks: List[MultiTrack] = []
        self.candidates: List[_Candidate] = []
        self._next_id = 1
        self.frame_idx = 0

    def _make_track(self, track_id: int) -> MultiTrack:
        """Factory hook used by optional association profiles."""
        return MultiTrack(self.p, track_id)

    def reset(self) -> None:
        self.tracks.clear()
        self.candidates.clear()

    @property
    def num_tracks(self) -> int:
        return len(self.tracks)

    def track_by_id(self, track_id: int) -> Optional[MultiTrack]:
        for track in self.tracks:
            if int(track.id) == int(track_id):
                return track
        return None

    def primary_track(
        self,
        selected_track_id: int = 0,
        strict_selected: bool = False,
    ) -> Optional[MultiTrack]:
        if selected_track_id > 0:
            selected = self.track_by_id(selected_track_id)
            if selected is not None and selected.has_box:
                return selected
            if strict_selected:
                return None

        active = [t for t in self.tracks if t.state == TrackerState.TRACKING and t.has_box]
        pool = active if active else [t for t in self.tracks if t.has_box]
        if not pool:
            return None

        strategy = str(self.p.primary_strategy or "confidence").lower()
        if strategy == "area":
            return max(pool, key=lambda t: (t.area(), t.confidence, -t.id))
        if strategy == "oldest":
            return max(pool, key=lambda t: (t.tracked_frames, t.hits, -t.id))
        return max(pool, key=lambda t: (t.confidence, t.hits, -t.id))

    def counts(self) -> Tuple[int, int, int, int]:
        total = len(self.tracks)
        tracking = sum(1 for t in self.tracks if t.state == TrackerState.TRACKING)
        initializing = sum(1 for t in self.tracks if t.state == TrackerState.INITIALIZING)
        lost = sum(1 for t in self.tracks if t.state == TrackerState.LOST)
        return total, tracking, initializing, lost

    def snapshot(self, selected_track_id: int = 0) -> List[Dict[str, object]]:
        out: List[Dict[str, object]] = []
        for track in sorted(self.tracks, key=lambda item: item.id):
            out.append(
                {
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
                }
            )
        return out

    def step(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
        image_center: Optional[Tuple[float, float]] = None,
    ) -> List[Dict[str, object]]:
        del image_center  # kept for API symmetry with AssocTracker.step()
        self.frame_idx += 1
        detections = list(detections)

        for track in self.tracks:
            track.age += 1

        track_count = len(self.tracks)
        det_count = len(detections)
        det_hist_cache: Dict[int, Optional[np.ndarray]] = {}

        matches: List[Tuple[int, int, float]] = []
        unmatched_rows = list(range(track_count))
        unmatched_cols = list(range(det_count))
        track_inflates = np.ones(max(track_count, 1), dtype=np.float32)

        if track_count > 0 and det_count > 0:
            cost_mat = np.full((track_count, det_count), INF_COST, dtype=np.float64)
            for ti, track in enumerate(self.tracks):
                inflate = self._inflate_for_track(track)
                track_inflates[ti] = float(inflate)
                for di, det in enumerate(detections):
                    cost = track.cost_for_det(
                        bgr_img,
                        det,
                        inflate,
                        det_hist_cache=det_hist_cache,
                        det_idx=di,
                    )
                    if cost is not None:
                        cost_mat[ti, di] = float(cost.total)

            matches, unmatched_rows, unmatched_cols = hungarian_assign(
                cost_mat,
                range(track_count),
                range(det_count),
            )

            retry_inflate = float(self.p.miss_retry_inflate)
            if retry_inflate > 1.0 and unmatched_rows and unmatched_cols:
                retry_rows = [
                    row
                    for row in unmatched_rows
                    if self.tracks[row].state == TrackerState.TRACKING
                ]
                if retry_rows:
                    retry_cost_mat = np.full((track_count, det_count), INF_COST, dtype=np.float64)
                    for ti in retry_rows:
                        track = self.tracks[ti]
                        for di in unmatched_cols:
                            cost = track.cost_for_det(
                                bgr_img,
                                detections[di],
                                retry_inflate,
                                det_hist_cache=det_hist_cache,
                                det_idx=di,
                            )
                            if cost is not None:
                                retry_cost_mat[ti, di] = float(cost.total)
                    retry_matches, _, _ = hungarian_assign(
                        retry_cost_mat,
                        retry_rows,
                        unmatched_cols,
                    )
                    if retry_matches:
                        used_retry_rows = {row for row, _, _ in retry_matches}
                        used_retry_cols = {col for _, col, _ in retry_matches}
                        unmatched_rows = [
                            row for row in unmatched_rows if row not in used_retry_rows
                        ]
                        unmatched_cols = [
                            col for col in unmatched_cols if col not in used_retry_cols
                        ]
                        for row, _, _ in retry_matches:
                            track_inflates[row] = retry_inflate
                        matches.extend(retry_matches)

        matched_track_indices = set()
        rejected_track_indices = set()
        matched_det_indices = set()
        for ti, di, cost in matches:
            accepted, replace_box = self.tracks[ti].prepare_match(detections[di])
            if not accepted:
                rejected_track_indices.add(ti)
                continue
            self.tracks[ti].apply_match(
                bgr_img,
                detections[di],
                det_idx=di,
                cost=cost,
                inflate=float(track_inflates[ti]),
                replace_box=replace_box,
            )
            matched_track_indices.add(ti)
            matched_det_indices.add(di)

        kept_tracks: List[MultiTrack] = []
        for ti, track in enumerate(self.tracks):
            if ti in matched_track_indices:
                kept_tracks.append(track)
                continue
            if track.state == TrackerState.LOST and ti not in rejected_track_indices:
                track._clear_lost_candidate()
            if track.notify_unmatched():
                kept_tracks.append(track)
        self.tracks = kept_tracks

        unmatched_dets = [
            (di, detections[di])
            for di in unmatched_cols
            if di not in matched_det_indices
        ]
        self._update_candidate_pool(bgr_img, unmatched_dets, det_hist_cache)
        self._promote_candidates()
        #return self.snapshot()

    def _inflate_for_track(self, track: MultiTrack) -> float:
        if track.state == TrackerState.LOST:
            return float(self.p.lost_gate_inflate)
        if track.state == TrackerState.INITIALIZING:
            return float(self.p.candidate_assoc_inflate)
        return 1.0

    def _candidate_cost(
        self,
        bgr_img: np.ndarray,
        cand: _Candidate,
        det: Detection,
        det_idx: int,
        det_hist_cache: Dict[int, Optional[np.ndarray]],
    ) -> Optional[_CostBreak]:
        if cand.hist is None:
            return None

        inflate = float(self.p.candidate_assoc_inflate)
        px, py, pw, ph = (float(v) for v in cand.box)
        if self.p.use_velocity:
            px += float(cand.velocity[0])
            py += float(cand.velocity[1])
        pred_box = (px, py, pw, ph)
        pcx = px + 0.5 * pw
        pcy = py + 0.5 * ph
        diag = max(1.0, float(math.hypot(pw, ph)))

        gate_dist = max(
            float(self.p.gate_dist_ratio) * inflate * diag,
            float(self.p.gate_dist_abs_min) * inflate,
        )
        gate_area_min = float(self.p.gate_area_ratio_min) / max(1e-6, inflate)
        gate_area_max = float(self.p.gate_area_ratio_max) * inflate
        gate_hist = min(1.0, float(self.p.gate_hist_dist) * inflate)
        gate_iou = max(0.0, float(self.p.gate_iou_min) / max(1.0, inflate))

        dist = float(math.hypot(det.cx - pcx, det.cy - pcy))
        if dist > gate_dist:
            return None

        area_ratio = float(det.area) / max(1.0, float(cand.box[2] * cand.box[3]))
        if area_ratio < gate_area_min or area_ratio > gate_area_max:
            return None

        iou = bbox_iou_xywh(pred_box, det.as_xywh())
        if gate_iou > 0.0 and iou < gate_iou:
            return None

        det_hist = _cached_det_hist(bgr_img, det, self.p, det_hist_cache, det_idx)
        if det_hist is None:
            return None
        h_dist = hist_distance(cand.hist, det_hist)
        if h_dist > gate_hist:
            return None

        d_cost = dist / max(1e-3, gate_dist)
        s_cost = _area_log_cost(area_ratio, self.p.gate_area_ratio_max)
        h_cost = min(1.0, h_dist / max(1e-3, float(self.p.gate_hist_dist)))
        iou_cost = 1.0 - min(1.0, max(0.0, iou))
        total = (
            float(self.p.w_dist) * d_cost
            + float(self.p.w_area) * s_cost
            + float(self.p.w_hist) * h_cost
            + float(self.p.w_iou) * iou_cost
        )
        return _CostBreak(total, d_cost, s_cost, h_cost, iou_cost)

    def _update_candidate_pool(
        self,
        bgr_img: np.ndarray,
        unmatched_dets: Sequence[Tuple[int, Detection]],
        det_hist_cache: Dict[int, Optional[np.ndarray]],
    ) -> None:
        det_indices = [di for di, _ in unmatched_dets]
        det_by_idx = {di: det for di, det in unmatched_dets}
        cand_count = len(self.candidates)

        consumed_slots = set()
        if cand_count > 0 and det_indices:
            cost_mat = np.full((cand_count, len(det_indices)), INF_COST, dtype=np.float64)
            for ci, cand in enumerate(self.candidates):
                for slot, di in enumerate(det_indices):
                    cost = self._candidate_cost(
                        bgr_img,
                        cand,
                        det_by_idx[di],
                        di,
                        det_hist_cache,
                    )
                    if cost is not None:
                        cost_mat[ci, slot] = float(cost.total)

            matches, unmatched_candidates, _ = hungarian_assign(
                cost_mat,
                range(cand_count),
                range(len(det_indices)),
            )
            for ci, slot, _ in matches:
                di = det_indices[slot]
                self._candidate_apply_update(
                    bgr_img,
                    self.candidates[ci],
                    det_by_idx[di],
                    hit=True,
                )
                consumed_slots.add(slot)

            for ci in unmatched_candidates:
                self._candidate_mark_missed(self.candidates[ci])
        else:
            for cand in self.candidates:
                self._candidate_mark_missed(cand)

        new_slots = [slot for slot in range(len(det_indices)) if slot not in consumed_slots]
        max_candidates = max(1, int(self.p.max_candidates))
        for slot in new_slots:
            if len(self.candidates) >= max_candidates:
                break
            di = det_indices[slot]
            det = det_by_idx[di]
            if det.confidence < float(self.p.init_conf_threshold):
                continue
            if self._box_conflicts_with_existing(det.as_xywh()):
                continue
            det_hist = _cached_det_hist(bgr_img, det, self.p, det_hist_cache, di)
            if det_hist is None:
                continue
            cand = _Candidate(
                box=np.array(det.as_xywh(), dtype=np.float32),
                hist=det_hist,
                confidence=float(det.confidence),
                cls=int(det.cls),
                consecutive_hits=1,
                idle_frames=0,
                hit_history=[True],
            )
            cand.iff = IffAccumulator(
                window=int(getattr(self.p, "iff_temporal_window", 30)),
                min_obs=int(getattr(self.p, "iff_temporal_min_obs", 5)),
                enable=bool(getattr(self.p, "iff_temporal_enable", False)),
            )
            cand.iff.observe(int(det.cls))
            self.candidates.append(cand)

        self.candidates = [
            cand
            for cand in self.candidates
            if cand.idle_frames <= int(self.p.candidate_max_idle)
        ]

    def _candidate_apply_update(
        self,
        bgr_img: np.ndarray,
        cand: _Candidate,
        det: Detection,
        hit: bool,
    ) -> None:
        if not hit:
            self._candidate_mark_missed(cand)
            return

        new_box = np.array(det.as_xywh(), dtype=np.float32)
        old = cand.box
        old_cx = old[0] + 0.5 * old[2]
        old_cy = old[1] + 0.5 * old[3]
        new_cx = new_box[0] + 0.5 * new_box[2]
        new_cy = new_box[1] + 0.5 * new_box[3]
        instant_v = np.array([new_cx - old_cx, new_cy - old_cy], dtype=np.float32)
        lr = float(self.p.velocity_lr)
        alpha = float(self.p.box_blend_alpha)
        cand.velocity = (1.0 - lr) * cand.velocity + lr * instant_v
        cand.box = alpha * new_box + (1.0 - alpha) * old

        det_hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
        if det_hist is not None:
            if cand.hist is None:
                cand.hist = det_hist
            else:
                beta = float(self.p.hist_blend_beta)
                cand.hist = _normalize_hist((1.0 - beta) * cand.hist + beta * det_hist)

        cand.confidence = float(det.confidence)
        cand.cls = int(det.cls)
        if getattr(cand, "iff", None) is not None:
            cand.iff.observe(cand.cls)
        cand.consecutive_hits += 1
        cand.idle_frames = 0
        cand.hit_history.append(True)
        self._trim_candidate_history(cand)

    def _candidate_mark_missed(self, cand: _Candidate) -> None:
        if self.p.use_velocity:
            cand.box[0] += cand.velocity[0]
            cand.box[1] += cand.velocity[1]
            cand.velocity *= 0.9
        cand.idle_frames += 1
        cand.consecutive_hits = 0
        cand.hit_history.append(False)
        self._trim_candidate_history(cand)

    def _trim_candidate_history(self, cand: _Candidate) -> None:
        win = max(1, int(self.p.init_window_size))
        excess = len(cand.hit_history) - win
        if excess > 0:
            del cand.hit_history[:excess]

    def _candidate_ready(self, cand: _Candidate) -> bool:
        if cand.hist is None:
            return False
        if self.p.init_required_hits > 0:
            return sum(1 for hit in cand.hit_history if hit) >= int(self.p.init_required_hits)
        return cand.consecutive_hits >= int(self.p.init_confirm_frames)

    def _box_conflicts_with_existing(self, box: Sequence[float]) -> bool:
        threshold = max(0.0, float(self.p.new_track_iou_thresh))
        if threshold <= 0.0:
            return False
        for track in self.tracks:
            track_box = track.current_box_xywh()
            if track_box is None:
                continue
            if bbox_iou_xywh(tuple(float(v) for v in box), track_box) >= threshold:
                return True
        return False

    def _promote_candidates(self) -> None:
        if not self.candidates:
            return

        kept: List[_Candidate] = []
        ordered = sorted(
            self.candidates,
            key=lambda cand: (
                -sum(1 for hit in cand.hit_history if hit),
                -cand.confidence,
            ),
        )
        for cand in ordered:
            if len(self.tracks) >= int(self.p.max_tracks):
                kept.append(cand)
                continue
            if not self._candidate_ready(cand):
                kept.append(cand)
                continue
            cand_box = tuple(float(v) for v in cand.box)
            if self._box_conflicts_with_existing(cand_box):
                continue

            track = self._make_track(self._next_id)
            self._next_id += 1
            track.state = TrackerState.TRACKING
            track.box = cand.box.copy()
            track.hist = None if cand.hist is None else cand.hist.copy()
            track.velocity = cand.velocity.copy()
            track.confidence = float(cand.confidence)
            track.cls = int(cand.cls)
            if getattr(cand, "iff", None) is not None:
                track.iff.merge(cand.iff)
            track.hits = sum(1 for hit in cand.hit_history if hit)
            track.consecutive_hits = int(cand.consecutive_hits)
            track.tracked_frames = 1
            self.tracks.append(track)

        self.candidates = kept


__all__ = [
    "MultiAssocParams",
    "MultiAssocTracker",
    "MultiTrack",
    "Detection",
    "TrackerState",
    "hungarian_assign",
]
