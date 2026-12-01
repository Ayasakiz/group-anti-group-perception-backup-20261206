#!/usr/bin/env python3
"""Synthetic multi-target comparison (3 targets, dropouts, a distractor)."""
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
sys.path.insert(0, str(ROOT / "src/assoc_tracker_dual/scripts"))
sys.path.insert(0, "/tmp")

from assoc_tracker_core import Detection  # noqa: E402
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker  # noqa: E402
from multi_assoc_tracker_cpp import MultiAssocTracker as CppTracker  # noqa: E402

W, H = 320, 240
params = MultiAssocParams()
py = MultiAssocTracker(params)
cpp = CppTracker(vars(params))

COLORS = [(230, 60, 60), (60, 230, 60), (60, 60, 230)]


def scene(t):
    img = np.full((H, W, 3), 45, np.uint8)
    boxes = []
    for k in range(3):
        x = 30 + 90 * k + int(40 * np.sin(0.05 * t + k))
        y = 40 + 30 * k + int(20 * np.cos(0.07 * t + 2 * k))
        cv2.rectangle(img, (x, y), (x + 12, y + 10), COLORS[k], -1)
        if not (k == 1 and 20 <= t % 40 < 24):  # target 1 drops out periodically
            boxes.append((x, y, 12, 10, 0.9, k))
    if t % 17 == 0:  # one-frame distractor far away
        x, y = 260, 200
        img[y:y + 9, x:x + 9] = COLORS[2]
        boxes.append((x, y, 9, 9, 0.4, 2))
    return img, boxes


def dump(tracker):
    return sorted(
        (int(t.id), int(t.state), tuple(round(float(v), 3) for v in t.current_box_xywh()))
        for t in tracker.tracks if t.has_box
    )


bad = 0
for t in range(200):
    img, boxes = scene(t)
    dets = [Detection(xmin=b[0], ymin=b[1], xmax=b[0] + b[2], ymax=b[1] + b[3],
                      confidence=b[4], cls=b[5]) for b in boxes]
    py.step(img, dets, image_center=(W / 2, H / 2))
    cpp.step(img, dets, image_center=(W / 2, H / 2))
    a, b = dump(py), dump(cpp)
    if a != b:
        bad += 1
        if bad <= 5:
            print(f"frame {t}:\n  py ={a}\n  cpp={b}")
print("mismatching frames:", bad, "/ 200")
