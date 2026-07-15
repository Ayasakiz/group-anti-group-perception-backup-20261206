#!/usr/bin/env python3
"""Minimal live-stream integration without binding Infra to camera or ROS."""

from __future__ import annotations

from pathlib import Path
import sys

import cv2

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from infra import UAVDetectionInfra


def camera_frames(device=0):
    capture = cv2.VideoCapture(device)
    if not capture.isOpened():
        raise RuntimeError(f"Unable to open camera or stream: {device}")
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            yield frame
    finally:
        capture.release()


def publish_result(result):
    # Replace this line with a ROS publisher, gimbal command, or message queue.
    print(result.frame_index, result.mode, result.detections)


CONFIG_PATH = PACKAGE_ROOT / "infra" / "config.yaml"
infra = UAVDetectionInfra.from_yaml(CONFIG_PATH, frame_rate=30)
for _ in infra.process_stream(camera_frames(0), on_result=publish_result):
    pass
