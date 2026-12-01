#!/usr/bin/env python3
"""Synthetic step-by-step comparison of the Python and C++ multi trackers."""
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

W, H = 160, 120
params = MultiAssocParams()
py = MultiAssocTracker(params)
cpp = CppTracker(vars(params))


def frame_at(t):
    img = np.full((H, W, 3), 40, np.uint8)
    x = 20 + 2 * t
    y = 30 + (t % 20)
    cv2.rectangle(img, (x, y), (x + 10, y + 8), (240, 240, 240), -1)
    return img, (x, y, 10, 8)


def dump(tracker):
    out = []
    for t in tracker.tracks:
        b = t.current_box_xywh()
        out.append((int(t.id), int(t.state), None if b is None else tuple(round(float(v), 3) for v in b)))
    return out


for t in range(40):
    img, (x, y, w, h) = frame_at(t)
    dets = [Detection(xmin=x, ymin=y, xmax=x + w, ymax=y + h, confidence=0.9, cls=0)]
    py.step(img, dets, image_center=(W / 2, H / 2))
    cpp.step(img, dets, image_center=(W / 2, H / 2))
    a, b = dump(py), dump(cpp)
    if a != b:
        print(f"frame {t}: py={a} cpp={b}")
        if t > 5:
            break
    elif t % 10 == 0:
        print(f"frame {t}: ok {a}")
