#!/usr/bin/env python3
"""Export the local YOLOv10 model to a TensorRT engine on Jetson/NX.

Run this script on the target NX board. TensorRT engines are tied to the
TensorRT/CUDA/GPU platform that builds them.
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
ULTRALYTICS_ROOT = PACKAGE_ROOT / "src" / "ultralytics"
DEFAULT_WEIGHTS = PACKAGE_ROOT / "weights" / "yolov10s.pt"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Export YOLOv10 .pt to TensorRT .engine")
    parser.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS, help="YOLOv10 .pt weight path")
    parser.add_argument("--output", type=Path, default=None, help="Output .engine path")
    parser.add_argument("--imgsz", nargs=2, type=int, default=[704, 1280], metavar=("H", "W"))
    parser.add_argument("--batch", type=int, default=1, help="Static batch size")
    parser.add_argument("--device", default="0", help="CUDA device id, usually 0 on NX")
    parser.add_argument("--precision", choices=("fp32", "fp16", "int8"), default="fp16")
    parser.add_argument("--workspace", type=float, default=2.0, help="TensorRT workspace size in GB")
    parser.add_argument("--dynamic", action="store_true", help="Export dynamic-shape engine")
    parser.add_argument("--simplify", action="store_true", default=True, help="Simplify ONNX before TensorRT build")
    parser.add_argument("--no-simplify", action="store_false", dest="simplify", help="Disable ONNX simplify")
    parser.add_argument("--data", type=Path, default=None, help="Dataset data.yaml, required for INT8")
    parser.add_argument("--fraction", type=float, default=0.2, help="Fraction of calibration data for INT8")
    parser.add_argument("--opset", type=int, default=None, help="Optional ONNX opset")
    parser.add_argument("--verbose", action="store_true", help="Verbose TensorRT export logs")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    weights = args.weights.expanduser().resolve()
    if not weights.exists():
        raise FileNotFoundError(f"weights not found: {weights}")
    if args.precision == "int8" and args.data is None:
        raise ValueError("--data /path/to/data.yaml is required when --precision int8")

    if not ULTRALYTICS_ROOT.exists():
        raise FileNotFoundError(f"Ultralytics source root not found: {ULTRALYTICS_ROOT}")
    sys.path.insert(0, str(ULTRALYTICS_ROOT))

    from ultralytics import YOLO

    h, w = args.imgsz
    export_kwargs = {
        "format": "engine",
        "imgsz": (h, w),
        "batch": args.batch,
        "device": args.device,
        "half": args.precision == "fp16",
        "int8": args.precision == "int8",
        "workspace": args.workspace,
        "dynamic": args.dynamic,
        "simplify": args.simplify,
        "verbose": args.verbose,
    }
    if args.precision == "int8":
        export_kwargs["data"] = str(args.data.expanduser().resolve())
        export_kwargs["fraction"] = args.fraction
    if args.opset is not None:
        export_kwargs["opset"] = args.opset

    print(f"[YOLOv10] weights: {weights}")
    print(f"[YOLOv10] precision: {args.precision}, imgsz: {h}x{w}, batch: {args.batch}")
    engine_path = Path(YOLO(str(weights)).export(**export_kwargs)).resolve()

    output = args.output.expanduser().resolve() if args.output else weights.with_suffix(".engine")
    if output != engine_path:
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(engine_path), str(output))
        engine_path = output

    print(f"[YOLOv10] engine saved: {engine_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
