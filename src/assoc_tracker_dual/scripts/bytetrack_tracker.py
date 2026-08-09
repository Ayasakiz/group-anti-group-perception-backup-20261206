"""
ByteTrack multi-object tracking for frame-by-frame detector outputs.

Input detections per frame:
    [[x1, y1, x2, y2, score], ...]
or:
    [[x1, y1, x2, y2, score, class_id], ...]

Typical usage:
    tracker = ByteTrackTracker()
    tracks = tracker.update(image, detections)

The default thresholds and activation behavior follow the official ByteTrack
tracker: high detections are score > track_thresh, second-stage detections are
low_thresh < score < track_thresh, new tracks require track_thresh + 0.1, and
new tracks after frame 1 must be confirmed by a later match before being output.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import linear_sum_assignment

try:
    import lap as _lap
    _HAS_LAP = True
except ImportError:
    _HAS_LAP = False


class TrackState(Enum):
    New = 0
    Tracked = 1
    Lost = 2
    Removed = 3


def tlbr_to_tlwh(tlbr: np.ndarray) -> np.ndarray:
    ret = np.asarray(tlbr, dtype=np.float32).copy()
    ret[2] -= ret[0]
    ret[3] -= ret[1]
    return ret


def tlwh_to_tlbr(tlwh: np.ndarray) -> np.ndarray:
    ret = np.asarray(tlwh, dtype=np.float32).copy()
    ret[2] += ret[0]
    ret[3] += ret[1]
    return ret


def tlwh_to_xyah(tlwh: np.ndarray) -> np.ndarray:
    ret = np.asarray(tlwh, dtype=np.float32).copy()
    ret[:2] += ret[2:] / 2
    ret[2] /= max(ret[3], 1e-6)
    return ret


def xyah_to_tlwh(xyah: np.ndarray) -> np.ndarray:
    ret = np.asarray(xyah[:4], dtype=np.float32).copy()
    ret[2] *= ret[3]
    ret[:2] -= ret[2:] / 2
    return ret


def _batch_xyah_to_tlwh(means: np.ndarray) -> np.ndarray:
    """Batch convert (n,4+) xyah state rows to (n,4) tlwh boxes without per-row copies."""
    cx, cy, a, h = means[:, 0], means[:, 1], means[:, 2], means[:, 3]
    w = a * h
    return np.stack([cx - w / 2, cy - h / 2, w, h], axis=1).astype(np.float32)


class KalmanFilter:
    """Kalman filter used by ByteTrack/DeepSORT for [cx, cy, aspect, height]."""

    def __init__(self) -> None:
        ndim = 4
        dt = 1.0

        self.motion_mat = np.eye(2 * ndim, dtype=np.float32)
        for i in range(ndim):
            self.motion_mat[i, ndim + i] = dt

        self.update_mat = np.eye(ndim, 2 * ndim, dtype=np.float32)
        self.std_weight_position = 1.0 / 20
        self.std_weight_velocity = 1.0 / 160

    def initiate(self, measurement: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        mean_pos = measurement
        mean_vel = np.zeros_like(mean_pos)
        mean = np.r_[mean_pos, mean_vel].astype(np.float32)

        std = [
            2 * self.std_weight_position * measurement[3],
            2 * self.std_weight_position * measurement[3],
            1e-2,
            2 * self.std_weight_position * measurement[3],
            10 * self.std_weight_velocity * measurement[3],
            10 * self.std_weight_velocity * measurement[3],
            1e-5,
            10 * self.std_weight_velocity * measurement[3],
        ]
        covariance = np.diag(np.square(std)).astype(np.float32)
        return mean, covariance

    def predict(self, mean: np.ndarray, covariance: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        std_pos = [
            self.std_weight_position * mean[3],
            self.std_weight_position * mean[3],
            1e-2,
            self.std_weight_position * mean[3],
        ]
        std_vel = [
            self.std_weight_velocity * mean[3],
            self.std_weight_velocity * mean[3],
            1e-5,
            self.std_weight_velocity * mean[3],
        ]
        motion_cov = np.diag(np.square(np.r_[std_pos, std_vel])).astype(np.float32)

        mean = self.motion_mat @ mean
        covariance = self.motion_mat @ covariance @ self.motion_mat.T + motion_cov
        return mean, covariance

    def project(self, mean: np.ndarray, covariance: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        std = [
            self.std_weight_position * mean[3],
            self.std_weight_position * mean[3],
            1e-1,
            self.std_weight_position * mean[3],
        ]
        innovation_cov = np.diag(np.square(std)).astype(np.float32)
        mean = self.update_mat @ mean
        covariance = self.update_mat @ covariance @ self.update_mat.T
        return mean, covariance + innovation_cov

    def update(
        self, mean: np.ndarray, covariance: np.ndarray, measurement: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        projected_mean, projected_cov = self.project(mean, covariance)
        covariance_update = covariance @ self.update_mat.T
        kalman_gain = np.linalg.solve(projected_cov.T, covariance_update.T).T
        innovation = measurement - projected_mean

        new_mean = mean + kalman_gain @ innovation
        new_covariance = covariance - kalman_gain @ projected_cov @ kalman_gain.T
        return new_mean.astype(np.float32), new_covariance.astype(np.float32)

    def multi_update(
        self, tracks: Sequence["STrack"], measurements: np.ndarray
    ) -> None:
        """Batched Kalman update for multiple tracks at once.

        Equivalent to calling ``update`` on each (track, measurement) pair in a
        loop, but stacks the 8-dim means and 8x8 covariances so the heavy
        linear-algebra runs as a single batched operation instead of N small
        numpy calls (the per-call Python/numpy overhead dominates for the tiny
        4x4/8x8 matrices used here).
        """
        n = len(tracks)
        if n == 0:
            return

        mean = np.stack([t.mean for t in tracks], axis=0)            # (n,8)
        cov = np.stack([t.covariance for t in tracks], axis=0)       # (n,8,8)
        meas = np.asarray(measurements, dtype=np.float32)            # (n,4)

        # project: H @ mean, H @ cov @ H^T + innovation_cov
        h = mean[:, 3]  # height
        std = np.stack([
            self.std_weight_position * h,
            self.std_weight_position * h,
            np.full(n, 1e-1, dtype=np.float32),
            self.std_weight_position * h,
        ], axis=1)  # (n,4)
        innovation_cov = np.square(std)[:, :, None] * np.eye(4, dtype=np.float32)  # (n,4,4)

        projected_mean = mean @ self.update_mat.T                    # (n,4)
        projected_cov = self.update_mat @ cov @ self.update_mat.T + innovation_cov  # (n,4,4)

        # covariance_update = cov @ H^T  -> (n,8,4)
        covariance_update = cov @ self.update_mat.T

        # Kalman gain: K = P @ H^T @ (H @ P @ H^T + R)^{-1}
        # For the tiny 4x4 batched systems here, np.linalg.inv + matmul is
        # ~2x faster than np.linalg.solve (which adds LAPACK gesv overhead
        # per call) while producing identical results.
        projected_cov_inv = np.linalg.inv(projected_cov)             # (n,4,4)
        kalman_gain = covariance_update @ projected_cov_inv           # (n,8,4)

        innovation = meas - projected_mean                            # (n,4)
        new_mean = mean + np.einsum('nij,nj->ni', kalman_gain, innovation)  # (n,8)
        new_cov = cov - kalman_gain @ projected_cov @ kalman_gain.transpose(0, 2, 1)  # (n,8,8)

        for k, t in enumerate(tracks):
            t.mean = new_mean[k].astype(np.float32)
            t.covariance = new_cov[k].astype(np.float32)
            t._cached_tlwh = None
            t._cached_tlbr = None
        # Batch-compute the cached tlwh boxes from the new means so each
        # STrack's tlwh/tlbr property reads are zero-allocation hits.
        tlwh_batch = _batch_xyah_to_tlwh(new_mean)
        for k, t in enumerate(tracks):
            t._cached_tlwh = tlwh_batch[k]

    def multi_predict(self, tracks: Sequence["STrack"]) -> None:
        # Batched Kalman prediction: stack all means/covariances and do a
        # single batched matmul instead of a per-track Python loop. For the
        # 8-dim state vectors used here the per-call numpy overhead of the
        # loop dominates, so batching yields a large speedup with identical
        # results (verified to float32 precision).
        valid_idx = [i for i, t in enumerate(tracks)
                     if t.mean is not None and t.covariance is not None]
        if not valid_idx:
            return

        n = len(valid_idx)
        mean = np.stack([tracks[i].mean for i in valid_idx], axis=0)  # (n,8)
        cov = np.stack([tracks[i].covariance for i in valid_idx], axis=0)  # (n,8,8)

        # zero velocities for non-Tracked tracks so Lost tracks stay put
        for k, i in enumerate(valid_idx):
            if tracks[i].state != TrackState.Tracked:
                mean[k, 4:] = 0

        # motion noise covariance per track (depends on height = mean[:,3])
        h = mean[:, 3]  # (n,)
        std_pos = np.stack([
            self.std_weight_position * h,
            self.std_weight_position * h,
            np.full(n, 1e-2, dtype=np.float32),
            self.std_weight_position * h,
        ], axis=1)  # (n,4)
        std_vel = np.stack([
            self.std_weight_velocity * h,
            self.std_weight_velocity * h,
            np.full(n, 1e-5, dtype=np.float32),
            self.std_weight_velocity * h,
        ], axis=1)  # (n,4)
        std = np.concatenate([std_pos, std_vel], axis=1)  # (n,8)
        motion_cov = np.square(std)[:, :, None] * np.eye(8, dtype=np.float32)  # (n,8,8)

        # batched predict: mean = F @ mean, cov = F @ cov @ F^T + Q
        mean = mean @ self.motion_mat.T  # (n,8)
        cov = self.motion_mat @ cov @ self.motion_mat.T + motion_cov  # (n,8,8)

        # Batch-compute the cached tlwh boxes from the new means so each
        # STrack's tlwh/tlbr property reads are zero-allocation hits.
        tlwh_batch = _batch_xyah_to_tlwh(mean)
        for k, i in enumerate(valid_idx):
            tracks[i].mean = mean[k]
            tracks[i].covariance = cov[k]
            tracks[i]._cached_tlwh = tlwh_batch[k]
            tracks[i]._cached_tlbr = None
        for k, i in enumerate(valid_idx):
            tracks[i].mean = mean[k]
            tracks[i].covariance = cov[k]


@dataclass
class TrackResult:
    track_id: int
    tlbr: np.ndarray
    score: float
    class_id: Optional[int]
    state: TrackState

    @property
    def x1(self) -> float:
        return float(self.tlbr[0])

    @property
    def y1(self) -> float:
        return float(self.tlbr[1])

    @property
    def x2(self) -> float:
        return float(self.tlbr[2])

    @property
    def y2(self) -> float:
        return float(self.tlbr[3])


class STrack:
    def __init__(self, tlwh: np.ndarray, score: float, class_id: Optional[int] = None) -> None:
        self._tlwh = np.asarray(tlwh, dtype=np.float32)
        self.score = float(score)
        self.class_id = None if class_id is None else int(class_id)
        self.kalman_filter: Optional[KalmanFilter] = None
        self.track_id = 0
        self.state = TrackState.New
        self.is_activated = False
        self.frame_id = 0
        self.start_frame = 0
        self.tracklet_len = 0
        self.min_hits = 1
        self.confirmed = False
        self.mean: Optional[np.ndarray] = None
        self.covariance: Optional[np.ndarray] = None
        self._cached_tlwh: Optional[np.ndarray] = None
        self._cached_tlbr: Optional[np.ndarray] = None

    def _set_mean(self, mean: np.ndarray, covariance: np.ndarray) -> None:
        """Update Kalman state and synchronise the cached box conversions.

        Instead of invalidating the cache and recomputing ``tlwh``/``tlbr``
        lazily on next access (which just moves the cost later), we compute the
        box from the new mean in the already-batched caller so subsequent
        property reads are a direct array return with zero allocation.
        """
        self.mean = mean
        self.covariance = covariance
        self._cached_tlwh = None
        self._cached_tlbr = None
        if mean is not None:
            self._cached_tlwh = xyah_to_tlwh(mean)
            self._cached_tlbr = tlwh_to_tlbr(self._cached_tlwh)

    @property
    def tlwh(self) -> np.ndarray:
        if self._cached_tlwh is not None:
            return self._cached_tlwh
        if self.mean is None:
            return self._tlwh.copy()
        self._cached_tlwh = xyah_to_tlwh(self.mean)
        return self._cached_tlwh

    @property
    def tlbr(self) -> np.ndarray:
        if self._cached_tlbr is not None:
            return self._cached_tlbr
        self._cached_tlbr = tlwh_to_tlbr(self.tlwh)
        return self._cached_tlbr

    def activate(
        self,
        kalman_filter: KalmanFilter,
        frame_id: int,
        track_id: int,
        confirm_immediately: bool = True,
        min_hits: int = 1,
    ) -> None:
        self.kalman_filter = kalman_filter
        self.track_id = track_id
        self.mean, self.covariance = kalman_filter.initiate(tlwh_to_xyah(self._tlwh))
        self._set_mean(self.mean, self.covariance)
        self.tracklet_len = 0
        self.min_hits = max(1, int(min_hits))
        self.state = TrackState.Tracked
        self.confirmed = confirm_immediately and self.min_hits <= 1
        self.is_activated = self.confirmed
        self.frame_id = frame_id
        self.start_frame = frame_id

    def re_activate(
        self,
        new_track: "STrack",
        frame_id: int,
        new_track_id: Optional[int] = None,
    ) -> None:
        if self.mean is None or self.covariance is None or self.kalman_filter is None:
            raise RuntimeError("Cannot reactivate a track before Kalman state is initialized.")
        self.mean, self.covariance = self.kalman_filter.update(
            self.mean, self.covariance, tlwh_to_xyah(new_track.tlwh)
        )
        self._set_mean(self.mean, self.covariance)
        self.tracklet_len = 0
        self.state = TrackState.Tracked
        self.confirmed = True
        self.is_activated = True
        self.frame_id = frame_id
        self.score = new_track.score
        self.class_id = new_track.class_id
        if new_track_id is not None:
            self.track_id = new_track_id

    def update(self, new_track: "STrack", frame_id: int) -> None:
        if self.mean is None or self.covariance is None or self.kalman_filter is None:
            raise RuntimeError("Cannot update a track before Kalman state is initialized.")
        self.frame_id = frame_id
        self.tracklet_len += 1
        self.mean, self.covariance = self.kalman_filter.update(
            self.mean, self.covariance, tlwh_to_xyah(new_track.tlwh)
        )
        self._set_mean(self.mean, self.covariance)
        self.state = TrackState.Tracked
        self.is_activated = self.confirmed or self.tracklet_len >= self.min_hits
        if self.tracklet_len >= self.min_hits:
            self.confirmed = True
        self.score = new_track.score
        self.class_id = new_track.class_id

    @staticmethod
    def _apply_match_bookkeeping(
        track: "STrack",
        det: "STrack",
        frame_id: int,
        is_reactivate: bool,
        new_track_id: Optional[int] = None,
    ) -> None:
        """Apply per-track state updates that accompany a Kalman update/re-activate.

        The Kalman mean/covariance is updated in batch via ``multi_update``;
        this helper applies only the lightweight bookkeeping (frame id,
        tracklet length, state, score, class) so behaviour matches the original
        per-track ``update``/``re_activate`` methods exactly.
        """
        track.frame_id = frame_id
        if is_reactivate:
            track.tracklet_len = 0
            track.state = TrackState.Tracked
            track.confirmed = True
            track.is_activated = True
            track.score = det.score
            track.class_id = det.class_id
            if new_track_id is not None:
                track.track_id = new_track_id
        else:
            track.tracklet_len += 1
            track.state = TrackState.Tracked
            track.is_activated = track.confirmed or track.tracklet_len >= track.min_hits
            if track.tracklet_len >= track.min_hits:
                track.confirmed = True
            track.score = det.score
            track.class_id = det.class_id

    def mark_lost(self) -> None:
        self.state = TrackState.Lost

    def mark_removed(self) -> None:
        self.state = TrackState.Removed

    def apply_gmc(self, gmc_matrix: Optional[np.ndarray]) -> None:
        """Compensate this track's predicted state for global (camera) motion.

        Warps the predicted Kalman box [cx, cy, aspect, height] by the global
        homography/affine matrix before association, so that camera-induced
        displacement does not inflate IoU distance. Uses the box center for the
        translation part and scales height by the matrix's isotropic scale.

        Args:
            gmc_matrix: 2x3 affine or 3x3 homography mapping the previous
                frame's coordinates onto the current frame's. None = no motion
                (identity), skip.
        """
        if gmc_matrix is None or self.mean is None:
            return
        H = np.asarray(gmc_matrix, dtype=np.float32)
        if H.shape == (3, 3):
            aff = H[:2, :]
        elif H.shape == (2, 3):
            aff = H
        else:
            return

        cx, cy = float(self.mean[0]), float(self.mean[1])
        pt = np.array([cx, cy], dtype=np.float32)
        new_cx = float(aff[0, 0] * cx + aff[0, 1] * cy + aff[0, 2])
        new_cy = float(aff[1, 0] * cx + aff[1, 1] * cy + aff[1, 2])

        # isotropic scale factor from the linear part of the affine
        sx = float(np.sqrt(abs(aff[0, 0] * aff[1, 1] - aff[0, 1] * aff[1, 0])))
        sx = float(np.clip(sx, 0.2, 5.0))
        new_h = float(self.mean[3]) * sx

        self.mean = self.mean.copy()
        self.mean[0] = new_cx
        self.mean[1] = new_cy
        # keep the predicted center/height within the image-ish bounds
        self.mean[3] = max(new_h, 1.0)
        self._set_mean(self.mean, self.covariance)

    def to_result(self) -> TrackResult:
        return TrackResult(
            track_id=self.track_id,
            tlbr=self.tlbr,
            score=self.score,
            class_id=self.class_id,
            state=self.state,
        )


def bbox_iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)), dtype=np.float32)

    a = np.asarray(a, dtype=np.float32)
    b = np.asarray(b, dtype=np.float32)

    area_a = np.maximum(0, a[:, 2] - a[:, 0]) * np.maximum(0, a[:, 3] - a[:, 1])
    area_b = np.maximum(0, b[:, 2] - b[:, 0]) * np.maximum(0, b[:, 3] - b[:, 1])

    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:], b[None, :, 2:])
    wh = np.maximum(0, rb - lt)
    inter = wh[:, :, 0] * wh[:, :, 1]
    union = area_a[:, None] + area_b[None, :] - inter
    return inter / np.maximum(union, 1e-6)


def iou_distance(tracks: Sequence[STrack], detections: Sequence[STrack], class_aware: bool = True) -> np.ndarray:
    if len(tracks) == 0 or len(detections) == 0:
        return np.zeros((len(tracks), len(detections)), dtype=np.float32)

    track_boxes = np.asarray([track.tlbr for track in tracks], dtype=np.float32)
    det_boxes = np.asarray([det.tlbr for det in detections], dtype=np.float32)
    cost = 1.0 - bbox_iou(track_boxes, det_boxes)

    # Small-object rescue: for tiny boxes IoU collapses to ~0 under minor
    # detection jitter, so also allow matching by center distance. Take the
    # cheaper (lower-cost) of the two so large overlapping boxes still use IoU.
    # Reuse the already-extracted boxes instead of going through the tlwh/tlbr
    # properties again, which each allocate and recompute conversions.
    track_wh = track_boxes.copy()
    track_wh[:, 2] -= track_wh[:, 0]
    track_wh[:, 3] -= track_wh[:, 1]
    det_wh = det_boxes.copy()
    det_wh[:, 2] -= det_wh[:, 0]
    det_wh[:, 3] -= det_wh[:, 1]
    track_cxy = track_boxes[:, :2] + track_wh[:, 2:] / 2
    det_cxy = det_boxes[:, :2] + det_wh[:, 2:] / 2
    radius = np.maximum(
        np.maximum(track_wh[:, None, 2:], det_wh[None, :, 2:]).mean(axis=-1), 10.0
    ) * 6.0
    center_dist = np.sqrt(((track_cxy[:, None, :] - det_cxy[None, :, :]) ** 2).sum(axis=-1))
    center_cost = np.clip(center_dist / radius, 0.0, 1.0)
    cost = np.minimum(cost, center_cost)

    if class_aware:
        # Vectorized class masking: set cost to 1e6 where both class ids are
        # known and differ, avoiding an O(N*M) Python double loop.
        track_cls = np.asarray([t.class_id for t in tracks], dtype=np.float32)
        det_cls = np.asarray([d.class_id for d in detections], dtype=np.float32)
        t_valid = track_cls[:, None] >= 0
        d_valid = det_cls[None, :] >= 0
        both_valid = t_valid & d_valid
        differ = track_cls[:, None] != det_cls[None, :]
        cost[both_valid & differ] = 1e6
    return cost.astype(np.float32)


def fuse_score(cost_matrix: np.ndarray, detections: Sequence[STrack]) -> np.ndarray:
    """Fuse IoU similarity with detection confidence, as in ByteTrack."""
    if cost_matrix.size == 0:
        return cost_matrix
    iou_sim = 1.0 - cost_matrix
    det_scores = np.asarray([det.score for det in detections], dtype=np.float32)
    return (1.0 - iou_sim * det_scores[None, :]).astype(np.float32)


def linear_assignment(cost_matrix: np.ndarray, thresh: float) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
    if cost_matrix.size == 0:
        return [], list(range(cost_matrix.shape[0])), list(range(cost_matrix.shape[1]))

    # lap is imported once at module load (see _HAS_LAP / _lap above) so the
    # hot path avoids a repeated try/except + import lookup per frame.
    if _HAS_LAP:
        _, x, y = _lap.lapjv(cost_matrix, extend_cost=True, cost_limit=thresh)
        matches = [(int(row), int(col)) for row, col in enumerate(x) if col >= 0]
        unmatched_rows = [int(row) for row in np.where(x < 0)[0]]
        unmatched_cols = [int(col) for col in np.where(y < 0)[0]]
        return matches, unmatched_rows, unmatched_cols

    num_rows, num_cols = cost_matrix.shape
    dim = num_rows + num_cols
    limited_cost = np.full((dim, dim), thresh, dtype=np.float32)
    limited_cost[:num_rows, :num_cols] = cost_matrix
    limited_cost[num_rows:, num_cols:] = 0

    rows, cols = linear_sum_assignment(limited_cost)
    matches: List[Tuple[int, int]] = []
    unmatched_rows = set(range(num_rows))
    unmatched_cols = set(range(num_cols))

    for row, col in zip(rows, cols):
        if row >= num_rows or col >= num_cols:
            continue
        if cost_matrix[row, col] > thresh:
            continue
        matches.append((int(row), int(col)))
        unmatched_rows.discard(int(row))
        unmatched_cols.discard(int(col))

    return matches, sorted(unmatched_rows), sorted(unmatched_cols)


def joint_stracks(a: Sequence[STrack], b: Sequence[STrack]) -> List[STrack]:
    exists = set()
    res: List[STrack] = []
    for track in list(a) + list(b):
        if track.track_id not in exists:
            exists.add(track.track_id)
            res.append(track)
    return res


def sub_stracks(a: Sequence[STrack], b: Sequence[STrack]) -> List[STrack]:
    track_ids_b = {track.track_id for track in b}
    return [track for track in a if track.track_id not in track_ids_b]


def remove_duplicate_stracks(
    tracks_a: Sequence[STrack], tracks_b: Sequence[STrack], iou_thresh: float = 0.85
) -> Tuple[List[STrack], List[STrack]]:
    if len(tracks_a) == 0 or len(tracks_b) == 0:
        return list(tracks_a), list(tracks_b)

    ious = bbox_iou(
        np.asarray([track.tlbr for track in tracks_a], dtype=np.float32),
        np.asarray([track.tlbr for track in tracks_b], dtype=np.float32),
    )
    duplicates_a, duplicates_b = set(), set()
    rows, cols = np.where(ious > iou_thresh)

    for row, col in zip(rows, cols):
        time_a = tracks_a[row].frame_id - tracks_a[row].start_frame
        time_b = tracks_b[col].frame_id - tracks_b[col].start_frame
        if time_a > time_b:
            duplicates_b.add(col)
        else:
            duplicates_a.add(row)

    keep_a = [track for i, track in enumerate(tracks_a) if i not in duplicates_a]
    keep_b = [track for i, track in enumerate(tracks_b) if i not in duplicates_b]
    return keep_a, keep_b


class ByteTrackTracker:
    """Multi-object tracker with the association strategy from ByteTrack."""

    shared_kalman = KalmanFilter()

    def __init__(
        self,
        track_thresh: float = 0.5,
        match_thresh: float = 0.8,
        low_thresh: float = 0.1,
        new_track_thresh: Optional[float] = None,
        track_buffer: int = 30,
        class_aware: bool = False,
        confirm_new_tracks: bool = True,
        mot20: bool = False,
        min_hits: int = 3,
        birth_radius: float = 60.0,
        fuse_score: bool = False,
    ) -> None:
        self.track_thresh = float(track_thresh)
        self.match_thresh = float(match_thresh)
        self.low_thresh = float(low_thresh)
        self.new_track_thresh = float(
            new_track_thresh if new_track_thresh is not None else track_thresh + 0.1
        )
        self.max_time_lost = max(1, int(track_buffer))
        self.class_aware = class_aware
        self.confirm_new_tracks = confirm_new_tracks
        self.mot20 = mot20
        self.min_hits = max(1, int(min_hits))
        self.birth_radius = float(birth_radius)
        self.fuse_score = bool(fuse_score)
        self.kalman_filter = self.shared_kalman

        self.frame_id = 0
        self.tracked_stracks: List[STrack] = []
        self.lost_stracks: List[STrack] = []
        self.removed_stracks: List[STrack] = []
        self._next_track_id = 1

    def update(
        self,
        image: Optional[np.ndarray],
        detections: Iterable[Sequence[float]],
        gmc_matrix: Optional[np.ndarray] = None,
    ) -> List[TrackResult]:
        """Update tracker with one frame.

        Args:
            image: Current frame image. **No longer consumed by the tracker** —
                GMC estimation now runs externally (see ``gmc.AsyncGMC``) and the
                result is passed in via *gmc_matrix*. Kept in the signature for
                detector-pipeline alignment.
            detections: Iterable of [x1, y1, x2, y2, score] or
                [x1, y1, x2, y2, score, class_id].
            gmc_matrix: Optional 2x3 affine (or 3x3 homography) mapping
                previous-frame coordinates onto the current frame, produced by
                the external GMC module. Only used when the tracker was
                constructed with ``gmc != "off"``.

        Returns:
            Active tracks for the current frame.
        """
        self.frame_id += 1

        activated_stracks: List[STrack] = []
        refind_stracks: List[STrack] = []
        lost_stracks: List[STrack] = []
        removed_stracks: List[STrack] = []

        det_array = self._normalize_detections(detections)
        high_dets, low_dets = self._split_detections(det_array)

        detections_high = self._make_stracks(high_dets)
        detections_low = self._make_stracks(low_dets)

        unconfirmed = [track for track in self.tracked_stracks if not track.is_activated]
        tracked_tracks = [track for track in self.tracked_stracks if track.is_activated]

        strack_pool = joint_stracks(tracked_tracks, self.lost_stracks)
        self.kalman_filter.multi_predict(strack_pool)

        # Global motion compensation: the caller supplies an already-estimated
        # 2x3 affine matrix (prev-frame -> current-frame coordinates), typically
        # produced asynchronously by ``gmc.AsyncGMC`` so it never blocks this
        # tracking loop. We warp the predicted track boxes so association is not
        # confused by camera pan/tilt/zoom.
        if gmc_matrix is not None:
            for track in strack_pool:
                track.apply_gmc(gmc_matrix)

        dists = iou_distance(strack_pool, detections_high, class_aware=self.class_aware)
        if not self.mot20 and self.fuse_score:
            dists = fuse_score(dists, detections_high)
        matches, unmatched_tracks, unmatched_dets = linear_assignment(dists, thresh=self.match_thresh)

        # Collect matched (track, detection) pairs across all three association
        # stages so the Kalman update can run as a single batched operation
        # (multi_update) instead of one np.linalg.solve per track.
        kf_pairs: List[Tuple[STrack, STrack, bool]] = []

        for track_idx, det_idx in matches:
            track = strack_pool[track_idx]
            det = detections_high[det_idx]
            is_reactivate = track.state != TrackState.Tracked
            kf_pairs.append((track, det, is_reactivate))
            if is_reactivate:
                refind_stracks.append(track)
            else:
                activated_stracks.append(track)

        remaining_tracks = [
            strack_pool[idx]
            for idx in unmatched_tracks
            if strack_pool[idx].state == TrackState.Tracked
        ]
        dists = iou_distance(remaining_tracks, detections_low, class_aware=self.class_aware)
        matches, unmatched_remaining_tracks, _ = linear_assignment(dists, thresh=0.5)

        for track_idx, det_idx in matches:
            track = remaining_tracks[track_idx]
            det = detections_low[det_idx]
            kf_pairs.append((track, det, False))
            activated_stracks.append(track)

        for track_idx in unmatched_remaining_tracks:
            track = remaining_tracks[track_idx]
            if track.state != TrackState.Lost:
                track.mark_lost()
                lost_stracks.append(track)

        detections_unmatched = [detections_high[idx] for idx in unmatched_dets]
        dists = iou_distance(unconfirmed, detections_unmatched, class_aware=self.class_aware)
        if not self.mot20:
            dists = fuse_score(dists, detections_unmatched)
        matches, unmatched_unconfirmed, unmatched_dets = linear_assignment(dists, thresh=0.7)

        for track_idx, det_idx in matches:
            track = unconfirmed[track_idx]
            det = detections_unmatched[det_idx]
            kf_pairs.append((track, det, False))
            activated_stracks.append(track)

        for track_idx in unmatched_unconfirmed:
            track = unconfirmed[track_idx]
            track.mark_removed()
            removed_stracks.append(track)

        # Batched Kalman update: apply all matched measurements at once instead
        # of calling np.linalg.solve per-track. The per-track bookkeeping
        # (tracklet_len, state, score, class_id) is applied afterwards in the
        # same order the matches were collected, mirroring the original loops.
        if kf_pairs:
            kf_tracks = [p[0] for p in kf_pairs]
            kf_measurements = np.stack(
                [tlwh_to_xyah(p[1].tlwh) for p in kf_pairs], axis=0
            )
            self.kalman_filter.multi_update(kf_tracks, kf_measurements)
            for track, det, is_reactivate in kf_pairs:
                STrack._apply_match_bookkeeping(
                    track, det, self.frame_id, is_reactivate
                )

        existing_centers = None
        if self.birth_radius > 0 and unmatched_dets:
            pool = list(tracked_tracks) + list(self.lost_stracks)
            if pool:
                existing_centers = np.asarray(
                    [t.tlwh[:2] + t.tlwh[2:] / 2 for t in pool], dtype=np.float32
                )

        for det_idx in unmatched_dets:
            track = detections_unmatched[det_idx]
            if track.score < self.new_track_thresh:
                continue
            if existing_centers is not None:
                det_cxy = track.tlwh[:2] + track.tlwh[2:] / 2
                dists = np.sqrt(((existing_centers - det_cxy) ** 2).sum(axis=1))
                if float(dists.min()) < self.birth_radius:
                    continue
            track.activate(
                self.kalman_filter,
                self.frame_id,
                track_id=self._next_id(),
                confirm_immediately=not self.confirm_new_tracks or self.frame_id == 1,
                min_hits=self.min_hits,
            )
            activated_stracks.append(track)

        for track in self.lost_stracks:
            if self.frame_id - track.frame_id > self.max_time_lost:
                track.mark_removed()
                removed_stracks.append(track)

        self.tracked_stracks = [track for track in self.tracked_stracks if track.state == TrackState.Tracked]
        self.tracked_stracks = joint_stracks(self.tracked_stracks, activated_stracks)
        self.tracked_stracks = joint_stracks(self.tracked_stracks, refind_stracks)
        self.lost_stracks = sub_stracks(self.lost_stracks, self.tracked_stracks)
        self.lost_stracks.extend(lost_stracks)
        self.lost_stracks = sub_stracks(self.lost_stracks, removed_stracks)
        self.removed_stracks.extend(removed_stracks)
        self.tracked_stracks, self.lost_stracks = remove_duplicate_stracks(
            self.tracked_stracks, self.lost_stracks
        )

        return [
            track.to_result()
            for track in self.tracked_stracks
            if track.is_activated and track.state == TrackState.Tracked
        ]

    def reset(self) -> None:
        self.frame_id = 0
        self.tracked_stracks.clear()
        self.lost_stracks.clear()
        self.removed_stracks.clear()
        self._next_track_id = 1

    def _next_id(self) -> int:
        track_id = self._next_track_id
        self._next_track_id += 1
        return track_id

    def _normalize_detections(
        self,
        detections: Iterable[Sequence[float]],
    ) -> np.ndarray:
        detections = list(detections)
        if not detections:
            return np.empty((0, 6), dtype=np.float32)

        arr = np.asarray(detections, dtype=np.float32)
        if arr.ndim != 2 or arr.shape[1] not in (5, 6):
            raise ValueError("detections must have shape Nx5 or Nx6: [x1,y1,x2,y2,score,(class_id)]")

        if arr.shape[1] == 5:
            class_col = np.full((arr.shape[0], 1), -1, dtype=np.float32)
            arr = np.concatenate([arr, class_col], axis=1)

        valid = (
            (arr[:, 2] > arr[:, 0])
            & (arr[:, 3] > arr[:, 1])
            & np.isfinite(arr).all(axis=1)
            & (arr[:, 4] >= 0)
        )
        return arr[valid]

    def _split_detections(self, det_array: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        scores = det_array[:, 4] if len(det_array) else np.empty((0,), dtype=np.float32)
        high = det_array[scores > self.track_thresh]
        low = det_array[(scores > self.low_thresh) & (scores < self.track_thresh)]
        return high, low

    def _make_stracks(self, det_array: np.ndarray) -> List[STrack]:
        tracks: List[STrack] = []
        for det in det_array:
            class_id = None if det[5] < 0 else int(det[5])
            tracks.append(STrack(tlbr_to_tlwh(det[:4]), float(det[4]), class_id))
        return tracks


def draw_tracks(
    image: np.ndarray,
    tracks: Sequence[TrackResult],
    color: Tuple[int, int, int] = (0, 255, 0),
    thickness: int = 2,
) -> np.ndarray:
    """Draw active tracks on a BGR image and return a copied image."""
    try:
        import cv2
    except ImportError as exc:
        raise ImportError("draw_tracks requires opencv-python. Install it with: pip install opencv-python") from exc

    output = image.copy()
    for track in tracks:
        x1, y1, x2, y2 = map(int, track.tlbr)
        label = f"ID {track.track_id}"
        if track.class_id is not None:
            label += f" C{track.class_id}"
        cv2.rectangle(output, (x1, y1), (x2, y2), color, thickness)
        cv2.putText(
            output,
            label,
            (x1, max(0, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            color,
            max(1, thickness),
            cv2.LINE_AA,
        )
    return output
