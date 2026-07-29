#!/usr/bin/env python3
"""Optional small-target cost profile for the canonical multi-target tracker."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from assoc_tracker_core import Detection, TrackerState, bbox_iou_xywh, hist_distance
from multi_assoc_tracker_core import (
    MultiAssocParams as _BaseMultiAssocParams,
    MultiAssocTracker as _BaseMultiAssocTracker,
    MultiTrack as _BaseMultiTrack,
    _Candidate,
    _CostBreak,
    _area_log_cost,
    _cached_det_hist,
    hungarian_assign,
)


@dataclass
class MultiAssocParams(_BaseMultiAssocParams):
    """Canonical parameters plus the experimental small-target profile."""

    small_target_adaptive: bool = True
    small_target_area_low: float = 256.0
    small_target_area_high: float = 1600.0


def _clamp01(value: float) -> float:
    return min(1.0, max(0.0, float(value)))


def _appearance_reliability(
    params: MultiAssocParams,
    track_area: float,
    det_area: float,
) -> float:
    if not params.small_target_adaptive:
        return 1.0
    low = max(1.0, float(params.small_target_area_low))
    high = max(low + 1.0, float(params.small_target_area_high))
    return _clamp01((min(float(track_area), float(det_area)) - low) / (high - low))


def _effective_cost_weights(
    params: MultiAssocParams,
    reliability: float,
) -> Tuple[float, float, float, float]:
    reliability = _clamp01(reliability)
    w_hist = float(params.w_hist) * reliability
    w_iou = float(params.w_iou) * reliability
    released = float(params.w_hist) + float(params.w_iou) - w_hist - w_iou
    geom_total = max(1e-6, float(params.w_dist) + float(params.w_area))
    w_dist = float(params.w_dist) + released * float(params.w_dist) / geom_total
    w_area = float(params.w_area) + released * float(params.w_area) / geom_total
    return w_dist, w_area, w_hist, w_iou


class MultiTrack(_BaseMultiTrack):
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
        gate_iou = (
            max(0.0, float(self.p.lost_gate_iou_min))
            if self.state == TrackerState.LOST
            else max(0.0, float(self.p.gate_iou_min) / max(1.0, float(inflate)))
        )

        dist = float(math.hypot(det.cx - pcx, det.cy - pcy))
        if dist > gate_dist:
            return None
        area_self = max(1.0, float(self.box[2] * self.box[3]))
        area_ratio = float(det.area) / area_self
        if area_ratio < gate_area_min or area_ratio > gate_area_max:
            return None

        reliability = _appearance_reliability(self.p, area_self, float(det.area))
        gate_hist += (1.0 - reliability) * (1.0 - gate_hist)
        gate_iou *= reliability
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
        weights = _effective_cost_weights(self.p, reliability)
        total = sum(weight * cost for weight, cost in zip(weights, (d_cost, s_cost, h_cost, iou_cost)))
        return _CostBreak(total, d_cost, s_cost, h_cost, iou_cost)


class MultiAssocTracker(_BaseMultiAssocTracker):
    def __init__(self, params: Optional[MultiAssocParams] = None) -> None:
        super().__init__(params if params is not None else MultiAssocParams())

    def _make_track(self, track_id: int) -> MultiTrack:
        return MultiTrack(self.p, track_id)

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
        px, py, pw, ph = (float(value) for value in cand.box)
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
        cand_area = max(1.0, float(cand.box[2] * cand.box[3]))
        area_ratio = float(det.area) / cand_area
        if area_ratio < gate_area_min or area_ratio > gate_area_max:
            return None

        reliability = _appearance_reliability(self.p, cand_area, float(det.area))
        gate_hist += (1.0 - reliability) * (1.0 - gate_hist)
        gate_iou *= reliability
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
        weights = _effective_cost_weights(self.p, reliability)
        total = sum(weight * cost for weight, cost in zip(weights, (d_cost, s_cost, h_cost, iou_cost)))
        return _CostBreak(total, d_cost, s_cost, h_cost, iou_cost)


__all__ = [
    "MultiAssocParams",
    "MultiAssocTracker",
    "MultiTrack",
    "Detection",
    "TrackerState",
    "hungarian_assign",
]
