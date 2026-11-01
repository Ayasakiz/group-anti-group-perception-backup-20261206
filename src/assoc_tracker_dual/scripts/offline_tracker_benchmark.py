#!/usr/bin/env python3
"""Compare the Python tracker with an optional C++ binding without ROS.

The benchmark deliberately feeds both implementations the same decoded video
frames and the same detection sequence.  It therefore measures the association
tracker itself instead of YOLO, ROS transport, or RTP encoding.

The C++ module is optional and is loaded with ``--cpp-module``.  The expected
binding contract is intentionally small::

    tracker = module.AssocTracker()
    state, box_xywh, confidence = tracker.step(frame_bgr, detections)

``detections`` is a sequence of ``[xmin, ymin, xmax, ymax, confidence, cls]``
records.  A binding may expose a ``Detection`` class, but the adapter also
accepts plain records and dictionaries.  The output may be a tuple, a dict, or
an object with ``state``, ``box``/``box_xywh`` and ``confidence`` attributes.

With no C++ module the script still runs the Python baseline and is useful for
checking the video/detection fixture and visualization path.
"""

from __future__ import annotations

import argparse
import csv
import importlib
import json
import math
import os
import sys
import time
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

try:
    from assoc_tracker_core import AssocParams, AssocTracker, Detection
except ImportError as exc:  # pragma: no cover - exercised by CLI diagnostics
    raise SystemExit(
        "Cannot import assoc_tracker_core. Run this script from the repository "
        "or add src/assoc_tracker_dual/scripts to PYTHONPATH."
    ) from exc


@dataclass
class StepResult:
    state: int
    box: Optional[Tuple[float, float, float, float]]
    confidence: float


def _tracker_params(values: Optional[Dict[str, Any]]) -> AssocParams:
    """Build AssocParams from a launch-style parameter dictionary."""
    params = AssocParams()
    if not values:
        return params
    aliases = {"hist_s_min": "s_min", "hist_v_min": "v_min", "hist_v_max": "v_max"}
    valid = {item.name: item for item in fields(params)}
    for key, value in values.items():
        name = aliases.get(key, key)
        item = valid.get(name)
        if item is None:
            continue
        default = getattr(params, name)
        if isinstance(default, bool):
            value = str(value).strip().lower() in ("1", "true", "yes", "on") if isinstance(value, str) else bool(value)
        elif isinstance(default, int):
            value = int(value)
        elif isinstance(default, float):
            value = float(value)
        elif isinstance(default, str):
            value = str(value)
        setattr(params, name, value)
    return params


@dataclass
class RunStats:
    name: str
    frames: int = 0
    elapsed: float = 0.0
    step_seconds: List[float] = None  # type: ignore[assignment]
    states: Dict[int, int] = None  # type: ignore[assignment]
    results: List[StepResult] = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        self.step_seconds = []
        self.states = {}
        self.results = []

    @property
    def fps(self) -> float:
        return self.frames / self.elapsed if self.elapsed > 0 else 0.0

    @property
    def step_fps(self) -> float:
        total = sum(self.step_seconds)
        return self.frames / total if total > 0 else 0.0

    @property
    def mean_ms(self) -> float:
        return 1000.0 * sum(self.step_seconds) / max(1, self.frames)

    def percentile_ms(self, percentile: float) -> float:
        if not self.step_seconds:
            return 0.0
        values = np.asarray(self.step_seconds, dtype=np.float64) * 1000.0
        return float(np.percentile(values, percentile))


def _as_box(value: Any) -> Optional[Tuple[float, float, float, float]]:
    if value is None:
        return None
    if isinstance(value, np.ndarray):
        value = value.tolist()
    if hasattr(value, "tolist") and not isinstance(value, (list, tuple)):
        value = value.tolist()
    if isinstance(value, dict):
        keys = ("xmin", "ymin", "xmax", "ymax")
        if all(k in value for k in keys):
            return tuple(float(value[k]) for k in keys)  # type: ignore[return-value]
        for key in ("box_xywh", "box", "bbox"):
            if key in value:
                return _as_box(value[key])
        return None
    if hasattr(value, "box_xywh"):
        return _as_box(getattr(value, "box_xywh"))
    if hasattr(value, "box"):
        return _as_box(getattr(value, "box"))
    try:
        values = [float(v) for v in value]
    except (TypeError, ValueError):
        return None
    if len(values) != 4:
        return None
    # The Python tracker returns xywh.  The C++ adapter contract also uses
    # xywh; normalize to that representation for comparison and drawing.
    return tuple(values)  # type: ignore[return-value]


def _normalize_result(raw: Any) -> StepResult:
    if isinstance(raw, dict):
        state = raw.get("state", raw.get("status", 0))
        box = raw.get("box_xywh", raw.get("box", raw.get("bbox")))
        confidence = raw.get("confidence", raw.get("score", 0.0))
    elif isinstance(raw, (tuple, list)) and len(raw) >= 2:
        state = raw[0]
        box = raw[1]
        confidence = raw[2] if len(raw) > 2 else 0.0
    else:
        state = getattr(raw, "state", getattr(raw, "status", 0))
        box = getattr(raw, "box_xywh", getattr(raw, "box", None))
        confidence = getattr(raw, "confidence", getattr(raw, "score", 0.0))
    if hasattr(state, "value"):
        state = getattr(state, "value")
    try:
        state_value = int(state)
    except (TypeError, ValueError):
        state_value = {"INITIALIZING": 0, "TRACKING": 1, "LOST": 2}.get(
            str(getattr(state, "name", state)).upper(), 0
        )
    return StepResult(
        state=state_value,
        box=_as_box(box),
        confidence=float(confidence),
    )


class PythonAdapter:
    def __init__(self, params: Optional[Dict[str, Any]] = None) -> None:
        self.tracker = AssocTracker(_tracker_params(params))

    def step(self, frame: np.ndarray, detections: Sequence[Sequence[float]]) -> StepResult:
        records = [
            Detection(
                float(d[0]), float(d[1]), float(d[2]), float(d[3]),
                float(d[4]) if len(d) > 4 else 1.0,
                int(d[5]) if len(d) > 5 else 0,
            )
            for d in detections
        ]
        return _normalize_result(self.tracker.step(frame, records))


class CppAdapter:
    def __init__(self, module_name: str, class_name: str = "AssocTracker", params: Optional[Dict[str, Any]] = None) -> None:
        module = importlib.import_module(module_name)
        factory = getattr(module, class_name, None)
        if factory is None:
            factory = getattr(module, "Tracker", None)
        if factory is None:
            raise AttributeError(
                f"{module_name} does not expose {class_name} or Tracker"
            )
        self.module = module
        self.detector_type = getattr(module, "Detection", None)
        self.tracker = factory(params or None)

    def _convert_detection(self, d: Sequence[float]) -> Any:
        if self.detector_type is None:
            return list(d)
        values = [
            float(d[0]), float(d[1]), float(d[2]), float(d[3]),
            float(d[4]) if len(d) > 4 else 1.0,
            int(d[5]) if len(d) > 5 else 0,
        ]
        try:
            return self.detector_type(*values)
        except TypeError:
            try:
                return self.detector_type(values)
            except TypeError:
                return values

    def step(self, frame: np.ndarray, detections: Sequence[Sequence[float]]) -> StepResult:
        records = [self._convert_detection(d) for d in detections]
        return _normalize_result(self.tracker.step(frame, records))


def synthetic_detections(
    frame_index: int,
    width: int,
    height: int,
    profile: str,
    drop_every: int,
) -> List[List[float]]:
    """Create deterministic boxes for tracker-only benchmarking.

    The moving target is deliberately generated in image coordinates so the
    same fixture works with every supplied video.  ``moving_distractor`` adds
    a lower-confidence box and occasional target misses to exercise association
    and LOST handling without requiring a detector runtime.
    """
    scale = max(1.0, min(width, height) / 704.0)
    bw, bh = 78.0 * scale, 50.0 * scale
    cx = width * (0.50 + 0.18 * math.sin(frame_index / 31.0))
    cy = height * (0.50 + 0.12 * math.cos(frame_index / 43.0))
    target = [cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2, 0.92, 0]
    if drop_every > 0 and frame_index > 0 and frame_index % drop_every == 0:
        target = []
    if profile == "single":
        return [target] if target else []

    detections: List[List[float]] = [target] if target else []
    if frame_index % 3 != 0:
        dcx = width * (0.24 + 0.10 * math.cos(frame_index / 17.0))
        dcy = height * (0.68 + 0.08 * math.sin(frame_index / 23.0))
        detections.append([
            dcx - bw * 0.65,
            dcy - bh * 0.65,
            dcx + bw * 0.65,
            dcy + bh * 0.65,
            0.55,
            0,
        ])
    return detections


def load_detection_json(path: Path) -> Dict[int, List[List[float]]]:
    with path.open("r", encoding="utf-8") as handle:
        payload = json.load(handle)
    if isinstance(payload, dict):
        payload = payload.get("frames", payload.get("detections", payload))
    result: Dict[int, List[List[float]]] = {}
    if isinstance(payload, dict):
        items = payload.items()
    else:
        items = enumerate(payload)
    for frame_index, records in items:
        normalized: List[List[float]] = []
        for record in records or []:
            if isinstance(record, dict):
                normalized.append([
                    float(record["xmin"]), float(record["ymin"]),
                    float(record["xmax"]), float(record["ymax"]),
                    float(record.get("confidence", record.get("score", 1.0))),
                    int(record.get("cls", record.get("class_id", 0))),
                ])
            else:
                normalized.append([float(v) for v in record])
        result[int(frame_index)] = normalized
    return result


def draw_result(
    frame: np.ndarray,
    detections: Sequence[Sequence[float]],
    result: StepResult,
    label: str,
) -> np.ndarray:
    output = frame.copy()
    for det in detections:
        x1, y1, x2, y2 = [int(round(v)) for v in det[:4]]
        cv2.rectangle(output, (x1, y1), (x2, y2), (255, 180, 0), 1)
    color = {
        0: (0, 255, 255),  # initializing
        1: (0, 255, 0),    # tracking
        2: (0, 0, 255),    # lost
    }.get(result.state, (255, 255, 255))
    if result.box is not None:
        x, y, w, h = result.box
        x1, y1 = int(round(x)), int(round(y))
        x2, y2 = int(round(x + w)), int(round(y + h))
        cv2.rectangle(output, (x1, y1), (x2, y2), color, 2)
    text = f"{label} state={result.state} conf={result.confidence:.2f}"
    cv2.putText(output, text, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
    return output


def _open_video_writer(path: Path, frame: np.ndarray, fps: float) -> cv2.VideoWriter:
    height, width = frame.shape[:2]
    writer = cv2.VideoWriter(
        str(path), cv2.VideoWriter_fourcc(*"mp4v"), max(1.0, fps), (width, height)
    )
    if not writer.isOpened():
        raise RuntimeError(f"Cannot open output video: {path}")
    return writer


def _compare(py_results: Sequence[StepResult], cpp_results: Sequence[StepResult]) -> Dict[str, Any]:
    count = min(len(py_results), len(cpp_results))
    state_mismatch = 0
    box_count = 0
    abs_values: List[float] = []
    for py, cpp in zip(py_results[:count], cpp_results[:count]):
        state_mismatch += int(py.state != cpp.state)
        if py.box is not None and cpp.box is not None:
            box_count += 1
            abs_values.extend(abs(a - b) for a, b in zip(py.box, cpp.box))
    return {
        "compared_frames": count,
        "state_mismatch_frames": state_mismatch,
        "state_mismatch_rate": state_mismatch / max(1, count),
        "frames_with_both_boxes": box_count,
        "box_mae_px": float(np.mean(abs_values)) if abs_values else None,
        "box_max_abs_px": float(np.max(abs_values)) if abs_values else None,
    }


def _write_csv(path: Path, py_results: Sequence[StepResult], cpp_results: Sequence[StepResult]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "frame", "python_state", "python_box_xywh", "python_confidence",
            "cpp_state", "cpp_box_xywh", "cpp_confidence",
        ])
        for index in range(max(len(py_results), len(cpp_results))):
            py = py_results[index] if index < len(py_results) else None
            cpp = cpp_results[index] if index < len(cpp_results) else None
            writer.writerow([
                index,
                "" if py is None else py.state,
                "" if py is None or py.box is None else list(py.box),
                "" if py is None else py.confidence,
                "" if cpp is None else cpp.state,
                "" if cpp is None or cpp.box is None else list(cpp.box),
                "" if cpp is None else cpp.confidence,
            ])


def run_adapter(
    name: str,
    adapter: Any,
    video_path: Path,
    output_dir: Path,
    max_frames: int,
    profile: str,
    drop_every: int,
    detection_map: Optional[Dict[int, List[List[float]]]],
    source_fps: float,
) -> RunStats:
    capture = cv2.VideoCapture(str(video_path))
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open video: {video_path}")
    stats = RunStats(name=name)
    writer: Optional[cv2.VideoWriter] = None
    started = time.perf_counter()
    try:
        while max_frames <= 0 or stats.frames < max_frames:
            ok, frame = capture.read()
            if not ok:
                break
            h, w = frame.shape[:2]
            detections = (
                detection_map.get(stats.frames, [])
                if detection_map is not None
                else synthetic_detections(stats.frames, w, h, profile, drop_every)
            )
            step_start = time.perf_counter()
            result = adapter.step(frame, detections)
            stats.step_seconds.append(time.perf_counter() - step_start)
            stats.results.append(result)
            stats.states[result.state] = stats.states.get(result.state, 0) + 1
            stats.frames += 1
            overlay = draw_result(frame, detections, result, name)
            if writer is None:
                writer = _open_video_writer(
                    output_dir / f"{name}_overlay.mp4", overlay, source_fps
                )
            writer.write(overlay)
    finally:
        capture.release()
        if writer is not None:
            writer.release()
    stats.elapsed = time.perf_counter() - started
    return stats


def _stats_dict(stats: RunStats) -> Dict[str, Any]:
    return {
        "name": stats.name,
        "frames": stats.frames,
        "elapsed_s": stats.elapsed,
        "loop_fps": stats.fps,
        "tracker_step_fps": stats.step_fps,
        "step_mean_ms": stats.mean_ms,
        "step_p50_ms": stats.percentile_ms(50),
        "step_p95_ms": stats.percentile_ms(95),
        "states": stats.states,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", required=True, type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("tracker_benchmark"))
    parser.add_argument("--cpp-module", default="", help="Optional importable pybind11 module")
    parser.add_argument("--cpp-class", default="AssocTracker")
    parser.add_argument("--detections-json", type=Path, default=None)
    parser.add_argument("--params-json", type=Path, default=None,
                        help="Launch-style tracker parameter JSON shared by Python and C++")
    parser.add_argument("--synthetic-profile", choices=("single", "moving_distractor"), default="moving_distractor")
    parser.add_argument("--drop-every", type=int, default=0, help="Synthetic target miss period; 0 disables misses")
    parser.add_argument("--max-frames", type=int, default=0, help="0 means the entire video")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    video_path = args.video.resolve()
    if not video_path.is_file():
        raise SystemExit(f"Video does not exist: {video_path}")
    args.output_dir.mkdir(parents=True, exist_ok=True)

    capture = cv2.VideoCapture(str(video_path))
    source_fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    capture.release()
    detection_map = load_detection_json(args.detections_json) if args.detections_json else None
    tracker_params = None
    if args.params_json:
        payload = json.loads(args.params_json.read_text(encoding="utf-8"))
        tracker_params = payload.get("params", payload)

    python_stats = run_adapter(
        "python", PythonAdapter(tracker_params), video_path, args.output_dir, args.max_frames,
        args.synthetic_profile, args.drop_every, detection_map, source_fps,
    )
    summary: Dict[str, Any] = {
        "video": str(video_path),
        "source_fps": source_fps,
        "detection_source": str(args.detections_json) if args.detections_json else f"synthetic:{args.synthetic_profile}",
        "python": _stats_dict(python_stats),
    }

    cpp_stats: Optional[RunStats] = None
    if args.cpp_module:
        cpp_stats = run_adapter(
            "cpp", CppAdapter(args.cpp_module, args.cpp_class, tracker_params), video_path,
            args.output_dir, args.max_frames, args.synthetic_profile,
            args.drop_every, detection_map, source_fps,
        )
        summary["cpp"] = _stats_dict(cpp_stats)
        summary["comparison"] = _compare(python_stats.results, cpp_stats.results)
        _write_csv(args.output_dir / "per_frame_comparison.csv", python_stats.results, cpp_stats.results)
    if tracker_params is not None:
        summary["tracker_params"] = tracker_params

    with (args.output_dir / "summary.json").open("w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2, ensure_ascii=True)
    print(json.dumps(summary, indent=2, ensure_ascii=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
