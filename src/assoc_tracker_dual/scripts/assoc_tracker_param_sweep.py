#!/usr/bin/env python3
"""Parameter sweep for the native association tracker (assoc_tracker.cpp).

Runs src/assoc_tracker_benchmark.cpp over every video in a directory, one
process per video, and aggregates tracks.csv. No tracking happens in Python.

Grid file format (JSON), one named entry per parameter set::

    {
      "launch":     {},
      "tuned":      {"params": {"max_lost_frames": 10}, "detection_conf_min": 0.35},
      "no_gating":  {"params": {"gate_hist_dist": 1.0}, "write_overlay": 0}
    }

Each entry may contain ``params`` (AssocParams / launch-style names),
``detection_conf_min`` and ``write_overlay``. Video, detections, output,
init_frame and init_box are filled in here with one deterministic rule so that
every parameter set starts from the same box.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import median


def init_box(data):
    """First frame with a confident, non-border detection; highest conf wins."""
    w = float(data["params"]["img_w"])
    h = float(data["params"]["img_h"])
    for index, dets in enumerate(data["frames"]):
        cands = [d for d in dets if d[4] >= 0.5 and min(d[0], d[1], w - d[2], h - d[3]) >= 16]
        if cands:
            d = max(cands, key=lambda d: d[4])
            return index, [d[0], d[1], d[2] - d[0], d[3] - d[1]]
    raise ValueError("no valid initialization")


def percentile(values, q):
    if not values:
        return float("nan")
    s = sorted(values)
    return s[min(len(s) - 1, int(q * len(s)))]


def metrics(rows, init_frame):
    rows = [r for r in rows if int(r["frame"]) > init_frame]
    if not rows:
        return {"frames": 0}
    observed = [r for r in rows if int(r["det_count"]) > 0]
    frac = lambda f: sum(1 for r in observed if f(r)) / max(1, len(observed))
    centers = [(float(r["x"]) + float(r["w"]) / 2, float(r["y"]) + float(r["h"]) / 2) for r in rows]
    steps = [float(r["step_ms"]) for r in rows]
    jumps = [
        ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5
        for a, b in zip(centers, centers[1:])
    ]
    return {
        "frames": len(rows),
        "iou03": frac(lambda r: float(r["nearest_det_iou"]) >= 0.3),
        "iou01": frac(lambda r: float(r["nearest_det_iou"]) >= 0.1),
        "c20": frac(lambda r: 0 <= float(r["nearest_det_center_px"]) <= 20),
        "c40": frac(lambda r: 0 <= float(r["nearest_det_center_px"]) <= 40),
        "no_det_frames": len(rows) - len(observed),
        "med_center_px": median([float(r["nearest_det_center_px"]) for r in observed]) if observed else float("nan"),
        "mean_step_px": sum(jumps) / max(1, len(jumps)),
        "jump30": sum(1 for j in jumps if j > 30) / max(1, len(jumps)),
        "mean_ms": sum(steps) / len(steps),
        "p95_ms": percentile(steps, 0.95),
    }


def run_one(args, name, entry, video, data, out_root):
    out = (out_root / name / video.stem).resolve()
    out.mkdir(parents=True, exist_ok=True)
    init_frame, box = init_box(data)
    config = {
        "video": str(video.resolve()),
        "detections": str(args.detections_dir.resolve() / (video.stem + ".json")),
        "output": str(out),
        "init_frame": init_frame,
        "init_box": box,
        "max_frames": args.max_frames,
        "write_overlay": 1 if args.overlay else 0,
    }
    if entry.get("params"):
        config["params"] = entry["params"]
    if "detection_conf_min" in entry:
        config["detection_conf_min"] = entry["detection_conf_min"]
    cfg = out / "config.json"
    cfg.write_text(json.dumps(config, indent=2), encoding="utf-8")
    with (out / "run.log").open("w") as log:
        proc = subprocess.run([str(args.binary.resolve()), str(cfg)], stdout=log, stderr=subprocess.STDOUT)
    if proc.returncode != 0:
        raise RuntimeError(f"{name}/{video.stem} failed ({proc.returncode}): {(out / 'run.log').read_text()[-800:]}")
    (out / "summary.json").write_text(
        json.dumps({
            "video": video.name,
            "source_frames": data["source_frames"],
            "initialization_frame": init_frame,
            "initialization_xywh": box,
            "set": name,
            "entry": entry,
            "detections_sha256": hashlib.sha256(
                (args.detections_dir / (video.stem + ".json")).read_bytes()).hexdigest(),
        }, indent=2), encoding="utf-8")
    with (out / "tracks.csv").open() as f:
        rows = list(csv.DictReader(f))
    return {"video": video.name, "init_frame": init_frame, "metrics": metrics(rows, init_frame)}


def pooled(per_video, key):
    if key == "frames":
        return sum(v["metrics"]["frames"] for v in per_video)
    if key in ("iou03", "iou01", "c20", "c40", "med_center_px"):
        total = value = 0.0
        for v in per_video:
            m = v["metrics"]
            w = m["frames"] - m["no_det_frames"]
            if w <= 0:
                continue
            total += w
            value += m[key] * w
        return value / total if total else float("nan")
    total = value = 0.0
    for v in per_video:
        m = v["metrics"]
        total += m["frames"]
        value += m[key] * m["frames"]
    return value / total if total else float("nan")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--binary", type=Path, required=True)
    p.add_argument("--video-dir", type=Path, required=True)
    p.add_argument("--detections-dir", type=Path, required=True)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--grid", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--max-frames", type=int, default=0)
    p.add_argument("--videos", nargs="*")
    p.add_argument("--overlay", action="store_true")
    args = p.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    grid = json.loads(args.grid.read_text(encoding="utf-8"))
    videos = sorted(args.video_dir.glob("*.mp4"), key=lambda x: int(x.stem))
    if args.videos:
        videos = [v for v in videos if v.stem in args.videos]
    cached = {v.stem: json.loads((args.detections_dir / (v.stem + ".json")).read_text(encoding="utf-8")) for v in videos}

    summary = {}
    for name, entry in grid.items():
        print(f"== {name}: {json.dumps(entry, ensure_ascii=False)}", flush=True)
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = [pool.submit(run_one, args, name, entry, v, cached[v.stem], args.output_dir) for v in videos]
            per_video = [f.result() for f in futures]
        summary[name] = {"entry": entry, "videos": per_video,
                         "pooled": {k: pooled(per_video, k) for k in
                                    ("frames", "iou03", "iou01", "c20", "c40", "med_center_px",
                                     "mean_step_px", "jump30", "mean_ms", "p95_ms")}}
        (args.output_dir / "sweep_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        s = summary[name]["pooled"]
        print(f"   iou03={s['iou03']:.4f} iou01={s['iou01']:.4f} c20={s['c20']:.4f} "
              f"med={s['med_center_px']:.1f}px jump30={s['jump30']:.4f} "
              f"fps={1000/s['mean_ms']:.0f}", flush=True)

    with (args.output_dir / "results.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["set", "frames", "iou03", "iou01", "c20", "c40", "med_center_px",
                    "mean_step_px", "jump30", "fps", "p95_ms"])
        for name, data in summary.items():
            s = data["pooled"]
            w.writerow([name, s["frames"], f"{s['iou03']:.5f}", f"{s['iou01']:.5f}",
                        f"{s['c20']:.5f}", f"{s['c40']:.5f}", f"{s['med_center_px']:.2f}",
                        f"{s['mean_step_px']:.2f}", f"{s['jump30']:.5f}",
                        f"{1000/s['mean_ms']:.1f}", f"{s['p95_ms']:.3f}"])


if __name__ == "__main__":
    main()
