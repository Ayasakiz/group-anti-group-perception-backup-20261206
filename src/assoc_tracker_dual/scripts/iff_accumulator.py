#!/usr/bin/env python3
"""Temporal IFF accumulator.

Sliding-window majority-vote accumulator that smooths the per-frame IFF
classification (drone / baji / ours) stored in ``Detection.cls``.

It is a pure side-channel: tracks call :meth:`observe` right after they update
``self.cls`` from the matched detection; the existing tracking / gating /
state-machine logic is never touched. ``iff_temporal_enable`` defaults to
``False`` so the accumulator stays dormant unless explicitly turned on.

All access happens on the single image-callback thread under the tracker lock,
so no internal locking is needed — that keeps per-frame overhead to a deque
append + a small dict count.

Three IFF classes (mirrors the node's color scheme):

* 0 = drone  (small box, IFF skipped, grey)
* 1 = baji   (敌方, red)
* 2 = ours   (我方, green)
"""
from __future__ import annotations

from collections import deque
from typing import Dict, Optional


CLS_DRONE = 0
CLS_BAJI = 1
CLS_OURS = 2

_IFF_LABELS = {CLS_DRONE: "drone", CLS_BAJI: "baji", CLS_OURS: "ours"}


class IffAccumulator:
    """Sliding-window temporal IFF accumulator (dependency-free).

    Parameters mirror ``AssocParams.iff_temporal_*`` and are captured at
    construction so each track owns an independent accumulator.

    * ``window`` — number of recent frames kept in the vote deque.
    * ``min_obs`` — minimum observations before emitting a non-drone verdict;
      below this the vote is ``CLS_DRONE`` with ``confidence = 0`` so a fresh
      track does not flash red/green on the first frame.
    * ``enable`` — master switch; when ``False``, :meth:`observe` is a no-op
      and :meth:`vote` / :meth:`summary` return the last raw observation (i.e.
      identical to the legacy single-frame behavior).

    No internal locking: every caller (track observe/vote/merge/reset) runs on
    the single image-callback thread under the tracker lock.
    """

    __slots__ = ("_window", "_min_obs", "_enable", "_labels", "_last")

    def __init__(
        self,
        window: int = 30,
        min_obs: int = 5,
        enable: bool = False,
    ) -> None:
        self._window = max(1, int(window))
        self._min_obs = max(1, int(min_obs))
        self._enable = bool(enable)
        self._labels: deque = deque(maxlen=self._window)
        self._last: int = CLS_DRONE

    # -- configuration -----------------------------------------------------

    def configure(
        self,
        window: Optional[int] = None,
        min_obs: Optional[int] = None,
        enable: Optional[bool] = None,
    ) -> None:
        """Update tunables in-place; resizing the deque preserves recent data."""
        if window is not None:
            w = max(1, int(window))
            if w != self._window:
                self._window = w
                self._labels = deque(self._labels, maxlen=w)
        if min_obs is not None:
            self._min_obs = max(1, int(min_obs))
        if enable is not None:
            self._enable = bool(enable)

    @property
    def enabled(self) -> bool:
        return self._enable

    # -- observe -----------------------------------------------------------

    def observe(self, cls: int) -> None:
        """Record one frame's IFF verdict.

        Always safe to call; a no-op when ``enable`` is ``False``. The raw
        label is still cached as ``_last`` so :meth:`vote` can fall back to
        single-frame behavior when temporal mode is off.
        """
        cls = int(cls)
        self._last = cls
        if self._enable:
            self._labels.append(cls)

    # -- query -------------------------------------------------------------

    def vote(self) -> tuple:
        """Return ``(temporal_cls, confidence)``.

        ``confidence`` is the share of the winning class inside the window,
        in ``[0, 1]``. When temporal mode is disabled or too few observations
        have been collected, returns ``(self._last, 0.0)`` so callers can
        transparently fall back to the legacy single-frame verdict.
        """
        if not self._enable or len(self._labels) < self._min_obs:
            return self._last, 0.0
        counts = self._counts()
        best_cls = max(counts, key=lambda c: (counts[c], c))
        confidence = counts[best_cls] / float(sum(counts.values()))
        return best_cls, float(confidence)

    def temporal_cls(self) -> int:
        """Convenience: just the smoothed class id."""
        return self.vote()[0]

    def confidence(self) -> float:
        """Convenience: just the winning-class share."""
        return self.vote()[1]

    def summary(self) -> Dict[str, object]:
        """Full snapshot for debugging / publishing.

        Keys: ``temporal_cls``, ``temporal_label``, ``confidence``,
        ``count``, ``window``, ``counts`` (``{cls: n}``),
        ``raw_last`` (last observed raw label), ``enabled``.
        """
        counts = self._counts()
        total = sum(counts.values())
        if self._enable and total >= self._min_obs:
            best_cls = max(counts, key=lambda c: (counts[c], c))
            confidence = counts[best_cls] / float(total)
        else:
            best_cls = self._last
            confidence = 0.0
        return {
            "temporal_cls": int(best_cls),
            "temporal_label": _IFF_LABELS.get(int(best_cls), "unknown"),
            "confidence": float(confidence),
            "count": int(total),
            "window": int(self._window),
            "counts": {int(k): int(v) for k, v in counts.items()},
            "raw_last": int(self._last),
            "enabled": bool(self._enable),
        }

    # -- lifecycle ---------------------------------------------------------

    def reset(self) -> None:
        """Clear all history (used when a track is reset / re-initialized)."""
        self._labels.clear()
        self._last = CLS_DRONE

    def merge(self, other: "IffAccumulator") -> None:
        """Adopt ``other``'s history (used on track promotion / single-seed)."""
        if other is None:
            return
        other_labels = list(other._labels)
        self._labels = deque(other_labels, maxlen=self._window)
        self._last = other._last

    # -- internals ---------------------------------------------------------

    def _counts(self) -> Dict[int, int]:
        counts: Dict[int, int] = {}
        for label in self._labels:
            counts[label] = counts.get(label, 0) + 1
        return counts


__all__ = ["IffAccumulator", "CLS_DRONE", "CLS_BAJI", "CLS_OURS"]
