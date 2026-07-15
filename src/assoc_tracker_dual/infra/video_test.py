#!/usr/bin/env python3
"""Generic complete-video test adapter for the callable UAV Infra."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np

try:
    from .uav_infra import UAVDetectionInfra
except ImportError:
    from uav_infra import UAVDetectionInfra


def class_name(names: Any, class_id: int) -> str:
    if isinstance(names, dict):
        return str(names.get(class_id, class_id))
    if isinstance(names, (list, tuple)) and 0 <= class_id < len(names):
        return str(names[class_id])
    return str(class_id)


def draw_result(
    frame: np.ndarray,
    result: Any,
    names: Any,
    strategy_ms: float,
) -> np.ndarray:
    canvas = frame.copy()
    for row in np.asarray(result.detections):
        x1, y1, x2, y2, confidence, cls = row[:6]
        p1 = (int(round(x1)), int(round(y1)))
        p2 = (int(round(x2)), int(round(y2)))
        label = f"{class_name(names, int(cls))} {confidence:.2f}"
        cv2.rectangle(canvas, p1, p2, (0, 255, 0), 2)
        cv2.putText(
            canvas,
            label,
            (p1[0], max(22, p1[1] - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )

    banner_h = 72
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], banner_h), (0, 0, 0), -1)
    line1 = (
        f"UAV infra | {result.mode} | frame {result.frame_index} | "
        f"skip {int(result.skipped)}"
    )
    line2 = (
        f"detections {len(result.detections)} | "
        f"inference {result.inference_ms:.1f} ms | "
        f"strategy {strategy_ms:.1f} ms"
    )
    cv2.putText(
        canvas,
        line1,
        (12, 29),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        line2,
        (12, 61),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (220, 255, 220),
        2,
        cv2.LINE_AA,
    )
    return canvas


def capture_source(source: str) -> int | str:
    """Convert a numeric camera id while preserving paths and stream URLs."""
    return int(source) if source.isdecimal() else source


def run_video_test(
    config_path: Path,
    source: str | Path,
    output: Path,
    max_frames: int = 0,
    output_width: int = 960,
) -> dict[str, Any]:
    source_text = str(source)
    cap = cv2.VideoCapture(capture_source(source_text))
    if not cap.isOpened():
        raise RuntimeError(f"Unable to open video: {source}")

    fps = float(cap.get(cv2.CAP_PROP_FPS) or 30.0)
    source_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    source_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if source_width <= 0 or source_height <= 0:
        raise RuntimeError(f"Invalid video dimensions: {source}")

    output_width = source_width if output_width <= 0 else output_width
    output_height = max(2, round(source_height * output_width / source_width))
    output_height += output_height % 2
    output.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(output),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (output_width, output_height),
    )
    if not writer.isOpened():
        cap.release()
        raise RuntimeError(f"Unable to create video: {output}")

    infra = UAVDetectionInfra.from_yaml(config_path, frame_rate=fps)
    names = infra.class_names
    frames = 0
    inferred_frames = 0
    total_inference_ms = 0.0
    total_dehaze_ms = 0.0
    total_strategy_ms = 0.0
    total_detections = 0

    try:
        while not max_frames or frames < max_frames:
            ok, frame = cap.read()
            if not ok:
                break
            started = time.perf_counter()
            result = infra.process_frame(frame)
            strategy_ms = (time.perf_counter() - started) * 1000.0
            display = draw_result(frame, result, names, strategy_ms)
            if display.shape[:2] != (output_height, output_width):
                display = cv2.resize(
                    display,
                    (output_width, output_height),
                    interpolation=cv2.INTER_AREA,
                )
            writer.write(display)

            frames += 1
            inferred_frames += int(not result.skipped)
            total_inference_ms += result.inference_ms
            total_dehaze_ms += result.dehaze_ms
            total_strategy_ms += strategy_ms
            total_detections += len(result.detections)
    finally:
        writer.release()
        cap.release()

    if frames == 0:
        raise RuntimeError(f"No frames decoded from: {source}")
    metadata = {
        "config": str(config_path.resolve()),
        "source": (
            str(Path(source_text).resolve())
            if "://" not in source_text and not source_text.isdecimal()
            else source_text
        ),
        "output": str(output.resolve()),
        "frames": frames,
        "inferred_frames": inferred_frames,
        "skipped_frames": frames - inferred_frames,
        "skip_rate": round((frames - inferred_frames) / frames, 4),
        "avg_infer_ms_per_video_frame": round(total_inference_ms / frames, 3),
        "avg_infer_ms_per_executed_frame": round(
            total_inference_ms / max(1, inferred_frames),
            3,
        ),
        "avg_strategy_ms_per_frame": round(total_strategy_ms / frames, 3),
        "avg_dehaze_ms_per_frame": round(total_dehaze_ms / frames, 3),
        "avg_detection_count": round(total_detections / frames, 3),
        "infra": infra.describe(),
        "output_bytes": output.stat().st_size,
    }
    output.with_suffix(".json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(json.dumps(metadata, ensure_ascii=False, indent=2), flush=True)
    return metadata


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument(
        "--source",
        required=True,
        help="Video path, numeric camera id, or RTSP/HTTP stream URL.",
    )
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--output-width", type=int, default=960)
    args = parser.parse_args()
    run_video_test(
        args.config,
        args.source,
        args.out,
        max(0, args.max_frames),
        args.output_width,
    )


if __name__ == "__main__":
    main()
