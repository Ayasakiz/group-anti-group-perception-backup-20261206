#!/usr/bin/env python3
"""Temporal IFF accumulator (counter-based, skip-frame friendly).

Replaces the original deque-based sliding window with a lightweight O(1)
counter.  Only ``ours`` observations are tracked; ``baji`` observations are
implicitly the remainder.  Frames where IFF was skipped (cls == 0, i.e.
``CLS_DRONE``) are **not** counted — they simply don't participate, so the
accumulator works naturally with skip-frame IFF.

cls values:
* 0 = drone  (IFF skipped / small box — not counted)
* 1 = baji   (敌方, red)
* 2 = ours   (我方, green)
"""
from __future__ import annotations

from typing import Dict, Optional


CLS_DRONE = 0
CLS_BAJI = 1
CLS_OURS = 2

_IFF_LABELS = {CLS_DRONE: "drone", CLS_BAJI: "baji", CLS_OURS: "ours"}


class IffAccumulator:
    """O(1) counter-based temporal IFF accumulator.

    Tracks counts of *valid* IFF observations (cls != 0) within a sliding
    window using exponential decay rather than a deque, giving O(1) memory
    and computation regardless of window size.

    * ``window`` — effective window size in frames (controls decay rate).
    * ``min_obs`` — minimum valid observations before emitting a verdict.
    * ``enable`` — master switch.
    """

    __slots__ = (
        "_window", "_min_obs", "_enable",
        "_ours", "_baji", "_total", "_last",
    )

    def __init__(
        self,
        window: int = 30,
        min_obs: int = 5,
        enable: bool = False,
    ) -> None:
        self._window = max(1, int(window))
        self._min_obs = max(1, int(min_obs))
        self._enable = bool(enable)
        self._ours = 0.0
        self._baji = 0.0
        self._total = 0
        self._last: int = CLS_DRONE

    # -- configuration -----------------------------------------------------

    def configure(
        self,
        window: Optional[int] = None,
        min_obs: Optional[int] = None,
        enable: Optional[bool] = None,
    ) -> None:
        if window is not None:
            self._window = max(1, int(window))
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

        cls == 0 (drone/skipped) is a complete no-op: it is neither counted
        nor decayed, so skip-frame IFF and small-box-skip do not weaken the
        accumulated signal.  Only valid IFF observations (cls != 0) drive
        decay + increment, making the window a true "last N valid verdicts"
        window rather than "last N frames".
        """
        cls = int(cls)
        if cls != CLS_DRONE:
            self._last = cls
        if not self._enable:
            return
        # cls == CLS_DRONE: pure no-op (no decay, no increment)
        if cls == CLS_DRONE:
            return
        # Decay existing counts (exponential sliding window over VALID observations)
        decay = 1.0 - 1.0 / self._window
        self._ours *= decay
        self._baji *= decay
        if cls == CLS_OURS:
            self._ours += 1.0
        elif cls == CLS_BAJI:
            self._baji += 1.0
        self._total = int(self._ours + self._baji)

    # -- query -------------------------------------------------------------

    def vote(self) -> tuple:
        """Return ``(temporal_cls, confidence)``.

        confidence = share of winning class among valid observations.
        Returns ``(self._last, 0.0)`` when disabled or too few observations.
        """
        if not self._enable or self._total < self._min_obs:
            return self._last, 0.0
        valid = self._ours + self._baji
        if valid < 1e-6:
            return self._last, 0.0
        if self._ours >= self._baji:
            return CLS_OURS, float(self._ours / valid)
        return CLS_BAJI, float(self._baji / valid)

    def temporal_cls(self) -> int:
        return self.vote()[0]

    def confidence(self) -> float:
        return self.vote()[1]

    def summary(self) -> Dict[str, object]:
        valid = self._ours + self._baji
        if self._enable and self._total >= self._min_obs and valid >= 1e-6:
            if self._ours >= self._baji:
                best_cls = CLS_OURS
                confidence = float(self._ours / valid)
            else:
                best_cls = CLS_BAJI
                confidence = float(self._baji / valid)
        else:
            best_cls = self._last
            confidence = 0.0
        return {
            "temporal_cls": int(best_cls),
            "temporal_label": _IFF_LABELS.get(int(best_cls), "unknown"),
            "confidence": float(confidence),
            "count": int(self._total),
            "window": int(self._window),
            "counts": {CLS_DRONE: 0, CLS_BAJI: int(round(self._baji)), CLS_OURS: int(round(self._ours))},
            "raw_last": int(self._last),
            "enabled": bool(self._enable),
        }

    # -- lifecycle ---------------------------------------------------------

    def reset(self) -> None:
        self._ours = 0.0
        self._baji = 0.0
        self._total = 0
        self._last = CLS_DRONE

    def merge(self, other: "IffAccumulator") -> None:
        if other is None:
            return
        self._ours = other._ours
        self._baji = other._baji
        self._total = other._total
        self._last = other._last


__all__ = ["IffAccumulator", "CLS_DRONE", "CLS_BAJI", "CLS_OURS"]
