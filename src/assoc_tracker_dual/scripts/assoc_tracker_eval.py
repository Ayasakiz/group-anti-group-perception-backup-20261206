#!/usr/bin/env python3
"""Re-score assoc_tracker_benchmark tracks.csv against stable YOLO detections.

The plain "IoU with any detection" metric is inflated when the tracker output
follows the detection box closely (large box_blend_alpha) and when single-frame
false positives happen to sit near the tracker. This script links detections
across frames, keeps chains that persist for at least --min-chain frames, and
scores tracks only against those stable chains. It also counts how often the
output jumps between different chains, which is the closest offline proxy for
"switched to another target".

Usage::

    assoc_tracker_eval.py --detections-dir output/autotrack/detections \
        --results-dir tmp/assoc_tune/round1 --output tmp/assoc_tune/eval.csv

Reads <results-dir>/<set>/<video>/tracks.csv. No tracking is executed.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from statistics import median


def iou(a, b):
    ax2, ay2 = a[0] + a[2], a[1] + a[3]
    bx2, by2 = b[0] + b[2], b[1] + b[3]
    iw = max(0.0, min(ax2, bx2) - max(a[0], b[0]))
    ih = max(0.0, min(ay2, by2) - max(a[1], b[1]))
    inter = iw * ih
    union = a[2] * a[3] + b[2] * b[3] - inter
    return inter / union if union > 1e-9 else 0.0


def as_xywh(d):
    return [d[0], d[1], d[2] - d[0], d[3] - d[1]]


def link_chains(frames, iou_gate=0.05, dist_gate=24.0, gap=2):
    """Greedy frame-to-frame linking; returns per-detection chain ids."""
    chains = []  # list of dict(id, box, last_frame, length)
    index = {}  # (frame, det_idx) -> chain
    active = []
    for f, dets in enumerate(frames):
        active = [c for c in active if f - c["last_frame"] <= gap + 1]
        used = set()
        for i, d in enumerate(dets):
            b = as_xywh(d)
            best, best_score = None, 1e9
            for c in active:
                if c["id"] in used:
                    continue
                v = iou(c["box"], b)
                dist = ((c["box"][0] + c["box"][2] / 2 - b[0] - b[2] / 2) ** 2 +
                        (c["box"][1] + c["box"][3] / 2 - b[1] - b[3] / 2) ** 2) ** 0.5
                if v < iou_gate and dist > dist_gate:
                    continue
                score = dist - 100 * v
                if score < best_score:
                    best, best_score = c, score
            if best is not None:
                best["box"] = b
                best["last_frame"] = f
                best["length"] += 1
                chain = best
                used.add(best["id"])
            else:
                chain = {"id": len(chains), "box": b, "last_frame": f, "length": 1}
                chains.append(chain)
                active.append(chain)
                used.add(chain["id"])
            index[(f, i)] = chain
    return index, chains


def stable_mask(frames, index, chains, min_chain):
    """Chain id per detection, or None when the chain is shorter than min_chain."""
    long_ids = {c["id"] for c in chains if c["length"] >= min_chain}
    mask = []
    for f, dets in enumerate(frames):
        mask.append([index[(f, i)]["id"] if index[(f, i)]["id"] in long_ids else None
                     for i in range(len(dets))])
    return mask


def score(rows, frames, mask, init_frame, free_only=False):
    rows = [r for r in rows if int(r["frame"]) > init_frame]
    if free_only:
        rows = [r for r in rows if float(r.get("detector_correction", 0)) < 0.5]
    ious, centers, matched_chain = [], [], []
    for r in rows:
        f = int(r["frame"])
        if f >= len(frames):
            continue
        box = [float(r["x"]), float(r["y"]), float(r["w"]), float(r["h"])]
        best, best_d, best_chain = 0.0, float("inf"), None
        for i, d in enumerate(frames[f]):
            if mask[f][i] is None:
                continue
            v = iou(box, as_xywh(d))
            dist = ((box[0] + box[2] / 2 - (d[0] + d[2]) / 2) ** 2 +
                    (box[1] + box[3] / 2 - (d[1] + d[3]) / 2) ** 2) ** 0.5
            if v > best:
                best, best_chain = v, mask[f][i]
            best_d = min(best_d, dist)
        ious.append(best)
        centers.append(best_d)
        matched_chain.append(best_chain if best >= 0.3 else None)
    if not rows:
        return None
    observed = [d for d in centers if d != float("inf")]
    jumps = []
    prev = None
    for r in rows:
        c = (float(r["x"]) + float(r["w"]) / 2, float(r["y"]) + float(r["h"]) / 2)
        if prev is not None:
            jumps.append(((c[0] - prev[0]) ** 2 + (c[1] - prev[1]) ** 2) ** 0.5)
        prev = c
    switches = sum(
        1 for a, b in zip(matched_chain, matched_chain[1:])
        if a is not None and b is not None and a != b
    )
    observed_counts = max(1, len(observed))
    return {
        "switches": switches,
        "frames": len(rows),
        "s_cov": len(observed) / len(rows),
        "s_iou03": sum(v >= 0.3 for v in ious) / len(ious),
        "s_iou01": sum(v >= 0.1 for v in ious) / len(ious),
        "s_c20": sum(d <= 20 for d in centers) / len(centers),
        "s_c40": sum(d <= 40 for d in centers) / len(centers),
        "s_med": median(observed) if observed else float("nan"),
        "s_med_obs": sum(observed) / observed_counts,
        "mean_step_px": sum(jumps) / max(1, len(jumps)),
        "jump30": sum(j > 30 for j in jumps) / max(1, len(jumps)),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--detections-dir", type=Path, required=True)
    p.add_argument("--results-dir", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--min-chain", type=int, default=5)
    p.add_argument("--iou-gate", type=float, default=0.05)
    p.add_argument("--dist-gate", type=float, default=24.0)
    p.add_argument("--free-only", action="store_true",
                   help="drop frames where the tracker was re-anchored to a detection")
    args = p.parse_args()

    cache = {}
    def load(stem):
        if stem not in cache:
            data = json.loads((args.detections_dir / (stem + ".json")).read_text(encoding="utf-8"))
            frames = [[d[:4] for d in dets] for dets in data["frames"]]
            index, chains = link_chains(frames, args.iou_gate, args.dist_gate)
            cache[stem] = (frames, stable_mask(frames, index, chains, args.min_chain))
        return cache[stem]

    results = []
    for set_dir in sorted(p for p in args.results_dir.iterdir() if p.is_dir()):
        for video_dir in sorted(p for p in set_dir.iterdir() if p.is_dir()):
            tracks = video_dir / "tracks.csv"
            cfg = video_dir / "config.json"
            if not tracks.exists() or not cfg.exists():
                continue
            frames, mask = load(video_dir.name)
            init_frame = json.loads(cfg.read_text(encoding="utf-8"))["init_frame"]
            groups = {}
            with tracks.open() as f:
                for row in csv.DictReader(f):
                    groups.setdefault(row.pop("mode"), []).append(row)
            for mode, rows in groups.items():
                m = score(rows, frames, mask, init_frame, args.free_only)
                if m:
                    results.append({"set": set_dir.name, "video": video_dir.name, "mode": mode, **m})

    with args.output.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)

    pooled = {}
    for r in results:
        pooled.setdefault((r["set"], r["mode"]), []).append(r)
    print(f"{'set':18s} {'mode':7s} {'frames':>7s} {'s_iou03':>7s} {'s_iou01':>7s} "
          f"{'s_c20':>6s} {'s_med':>6s} {'jump30':>6s} {'sw':>4s}")
    order = sorted(pooled, key=lambda k: -sum(r["s_iou03"] for r in pooled[k]) / len(pooled[k]))
    for key in order:
        rows = pooled[key]
        n = sum(r["frames"] for r in rows)
        wsum = lambda f: sum(r[f] * r["frames"] for r in rows) / n
        print(f"{key[0]:18s} {key[1]:7s} {n:7d} {wsum('s_iou03'):7.4f} {wsum('s_iou01'):7.4f} "
              f"{wsum('s_c20'):6.4f} {wsum('s_med'):6.1f} {wsum('jump30'):6.4f} "
              f"{sum(r['switches'] for r in rows):4d}")


if __name__ == "__main__":
    main()
