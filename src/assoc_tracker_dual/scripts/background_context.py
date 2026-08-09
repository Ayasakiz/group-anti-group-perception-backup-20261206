"""
Background context classifier: sky vs ground clutter.

For each detection box, counts FAST keypoints in a fixed-thickness ring
and classifies by keypoint *density* (kp/pixel).  This removes box-size
bias — larger boxes have larger rings but density stays stable.

The top/bottom strips of the frame are used as sky/ground references
(via fast std comparison) to detect "inverted" scenes where smooth
ground (water/snow) can be confused with sky.

Optimised for speed:
  - Uses the green channel (BGR frame's channel 1) directly — no
    ``cvtColor`` needed if a BGR frame is passed.
  - Per-box FAST on a small ring sub-image only — no full-frame pass.
  - Thin-strip ``meanStdDev`` for references — no expensive Laplacian.
  - Fixed-thickness ring + density normalisation — box-size independent.

Usage:
    from background_context import classify_background, draw_context

    labels = classify_background(frame, detections)   # accepts BGR or gray
    vis = draw_context(frame, frame_gray, detections, labels)

Standalone demo:
    python3 background_context.py --video videos/xxx.mp4
"""
from __future__ import annotations

import numpy as np
import cv2
import os

# --- Parameters (minimal) ----------------------------------------------------
RING_THICKNESS = 40       # fixed ring width around each box (px)
FAST_THRESHOLD = 10        # FAST detector threshold (matches gmc.py)

# Density thresholds (kp/pixel).  Only one pair needed — sky ≈ 0,
# ground ≈ 0.005+, so the gap is large and scene-independent.
DENSITY_SKY = 0.001
DENSITY_GROUND = 0.005

# Inverted-scene guard: when the top strip is far more textured than the
# bottom strip, smooth ground (water/snow) can yield very few keypoints
# just like sky.  In that case, low-density boxes in the lower half are
# reclassified from sky to ground.
INVERT_RATIO = 3.0
INVERT_MIN_STD = 15.0
INVERT_BOX_Y_FRAC = 0.5

# Height of the reference strips (px) sampled from top/bottom.
REF_STRIP = 50

_FAST = cv2.FastFeatureDetector_create(
    threshold=FAST_THRESHOLD, nonmaxSuppression=True
)


# --- Core --------------------------------------------------------------------

def _to_gray(frame):
    """Return a single-channel view of *frame*.

    Accepts either an already-grayscale ``(H, W)`` array or a BGR
    ``(H, W, 3)`` array.  For BGR, extracts the green channel (a zero-copy
    view) instead of ``cvtColor`` — FAST and ``meanStdDev`` produce
    near-identical results on the green channel, saving ~0.5-3 ms.
    """
    if frame.ndim == 3:
        return frame[:, :, 1]
    return frame


def _ring_density(gray, x1, y1, x2, y2, h, w):
    """FAST keypoint density (kp/pixel) in the fixed-thickness ring.

    Copies the ring sub-image, masks the inner box with neutral gray,
    and runs FAST on that small region only.
    """
    t = RING_THICKNESS
    ex1, ey1 = max(0, x1 - t), max(0, y1 - t)
    ex2, ey2 = min(w, x2 + t), min(h, y2 + t)
    ring = gray[ey1:ey2, ex1:ex2].copy()
    cv2.rectangle(
        ring,
        (x1 - ex1, y1 - ey1),
        (x2 - ex1, y2 - ey1),
        128, -1,
    )
    area = max(
        1.0, float((ex2 - ex1) * (ey2 - ey1) - (x2 - x1) * (y2 - y1))
    )
    return len(_FAST.detect(ring, None)) / area


def classify_background(frame, boxes):
    """Classify each detection box's background as sky/ground/mixed.

    Strategy:
      1. Use green channel (zero-copy) — no ``cvtColor``.
      2. Compare std of thin top/bottom strips to detect inverted scenes.
      3. For each box, compute FAST keypoint *density* (kp/px) in a
         fixed-thickness ring — independent of box size.
      4. Classify by density thresholds (sky < 0.001, ground > 0.005).
         Inverted-scene guard reclassifies low-density lower-half boxes
         as ground.

    Args:
        frame: BGR ``(H, W, 3)`` or grayscale ``(H, W)`` uint8.
        boxes: list of ``[x1, y1, x2, y2, ...]`` or ``(N, 4+)`` array.

    Returns:
        list of ``(label: str, density: float)`` for each box.
        label is one of ``"sky"``, ``"ground"``, ``"mixed"``.
    """
    gray = _to_gray(frame)
    h, w = gray.shape

    # Inverted-scene detection via thin-strip std (fast: ~0.15 ms).
    strip = min(REF_STRIP, h // 3)
    _, sd_top = cv2.meanStdDev(gray[:strip, :])
    _, sd_bot = cv2.meanStdDev(gray[h - strip:, :])
    top_std = sd_top[0][0]
    bot_std = sd_bot[0][0]
    inverted = (top_std > bot_std * INVERT_RATIO
                and top_std >= INVERT_MIN_STD)

    results = []
    for box in boxes:
        x1, y1, x2, y2 = int(box[0]), int(box[1]), int(box[2]), int(box[3])
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w, max(x1 + 1, x2)), min(h, max(y1 + 1, y2))
        density = _ring_density(gray, x1, y1, x2, y2, h, w)

        if density < DENSITY_SKY:
            label = "sky"
            if inverted:
                cy = (y1 + y2) / 2.0
                if cy > h * INVERT_BOX_Y_FRAC:
                    label = "ground"
        elif density > DENSITY_GROUND:
            label = "ground"
        else:
            label = "mixed"
        results.append((label, density))
    return results


def draw_context(frame, gray, boxes, labels=None):
    """Draw detection boxes with background context overlay.

    Args:
        frame: BGR frame.
        gray: grayscale of *frame* (or BGR — handled internally).
        boxes: list of ``[x1, y1, x2, y2, ...]``.
        labels: optional pre-computed list from classify_background().

    Returns:
        Annotated BGR frame.
    """
    if labels is None:
        labels = classify_background(gray, boxes)

    vis = frame.copy()
    g = _to_gray(gray)
    h, w = g.shape
    color_map = {
        "sky": (0, 0, 255),      # red
        "ground": (0, 255, 0),   # green
        "mixed": (0, 165, 255),  # orange
    }
    for box, (label, density) in zip(boxes, labels):
        x1, y1, x2, y2 = int(box[0]), int(box[1]), int(box[2]), int(box[3])
        color = color_map.get(label, (255, 255, 255))

        # fixed-thickness ring outline
        ex1 = max(0, x1 - RING_THICKNESS)
        ey1 = max(0, y1 - RING_THICKNESS)
        ex2 = min(w, x2 + RING_THICKNESS)
        ey2 = min(h, y2 + RING_THICKNESS)
        cv2.rectangle(vis, (ex1, ey1), (ex2, ey2), color, 1)

        # detection box
        cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 255, 0), 2)
        cv2.putText(vis, f"{label} d={density:.4f}",
                    (x1, max(y1 - 5, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return vis


# --------------------------------------------------------------------------- #
#  Standalone demo: reuses example.py's YoloDetector for correct detection
# --------------------------------------------------------------------------- #
def _demo():
    import argparse
    import sys
    import time

    ap = argparse.ArgumentParser(
        description="Sky/ground background context classifier")
    ap.add_argument("--video",
                    default="videos/video_long_20260806_144629.mp4")
    ap.add_argument("--output", default="context_output.mp4")
    ap.add_argument("--frames", type=int, default=0,
                    help="max frames (0=all)")
    ap.add_argument("--imshow", action="store_true",
                    help="save frames with detections as PNG for review")
    ap.add_argument("--save-dir", default="context_frames",
                    help="directory to save reviewed frames (default: context_frames)")
    args = ap.parse_args()

    # Import YoloDetector from example.py (same detection pipeline)
    sys.path.insert(0, "/home/ubuntu/test")
    from example import YoloDetector

    detector = YoloDetector()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print(f"Cannot open video: {args.video}")
        sys.exit(1)

    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    print(f"[video] {args.video}  {width}x{height} @ {fps:.1f}fps  frames={total}")

    writer = cv2.VideoWriter(
        args.output, cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height)
    )

    frame_idx = 0
    t0 = time.time()
    sky_count = 0
    ground_count = 0
    mixed_count = 0
    ctx_total_ms = 0.0

    save_dir = None
    if args.imshow:
        save_dir = args.save_dir
        os.makedirs(save_dir, exist_ok=True)
        print(f"[imshow] saving frames with detections to: {save_dir}/")

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame_idx += 1
        if args.frames and frame_idx > args.frames:
            frame_idx -= 1
            break

        # Use the exact same detector as example.py
        detections = detector.detect(frame)
        boxes = [d[:4] for d in detections]

        _tc = time.perf_counter()
        # Pass BGR frame directly — green channel is extracted internally
        labels = classify_background(frame, boxes)
        ctx_total_ms += (time.perf_counter() - _tc) * 1000

        for label, _ in labels:
            if label == "sky":
                sky_count += 1
            elif label == "ground":
                ground_count += 1
            else:
                mixed_count += 1

        vis = draw_context(frame, frame, boxes, labels)
        writer.write(vis)

        if args.imshow and boxes:
            fname = os.path.join(save_dir, f"frame_{frame_idx:06d}.png")
            cv2.imwrite(fname, vis)
            print(f"  [imshow] saved {fname}  ({len(boxes)} boxes)")

        if frame_idx % 30 == 0:
            elapsed = time.time() - t0
            print(f"[progress] frame {frame_idx}/{total}  "
                  f"sky={sky_count} ground={ground_count} mixed={mixed_count}  "
                  f"ctx={ctx_total_ms/max(frame_idx,1):.3f}ms")

    cap.release()
    writer.release()
    elapsed = time.time() - t0
    print(f"\n[done] frames={frame_idx}  elapsed={elapsed:.1f}s")
    print(f"[done] sky={sky_count}  ground={ground_count}  mixed={mixed_count}")
    print(f"[done] avg context classify = {ctx_total_ms/max(frame_idx,1):.3f} ms/frame")
    print(f"[done] saved: {args.output}")
    if args.imshow and save_dir:
        print(f"[done] reviewed frames saved in: {save_dir}/")


if __name__ == "__main__":
    _demo()
