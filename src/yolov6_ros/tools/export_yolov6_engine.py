#!/usr/bin/env python3
"""Export the local YOLOv6 model to a TensorRT engine on Jetson/NX.

The default path exports:
  yolov6_ros/weights/yolov6s6.pt -> yolov6_ros/weights/yolov6s6_fp16.engine

Run this script on the target NX board. TensorRT engines are tied to the
TensorRT/CUDA/GPU platform that builds them.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
YOLOV6_ROOT = PACKAGE_ROOT / "src" / "YOLOv6"
DEFAULT_WEIGHTS = PACKAGE_ROOT / "weights" / "yolov6s6.pt"
IMAGE_SUFFIXES = {".bmp", ".jpg", ".jpeg", ".png", ".tif", ".tiff", ".dng", ".webp", ".mpo"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Export YOLOv6 .pt to TensorRT .engine")
    parser.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS, help="YOLOv6 .pt weight path")
    parser.add_argument("--onnx", type=Path, default=None, help="Optional output ONNX path")
    parser.add_argument("--output", type=Path, default=None, help="Output .engine path")
    parser.add_argument("--imgsz", nargs=2, type=int, default=[1280, 1280], metavar=("H", "W"))
    parser.add_argument("--batch", type=int, default=1, help="Static batch size for export")
    parser.add_argument("--device", default="0", help="CUDA device id, usually 0 on NX")
    parser.add_argument("--precision", choices=("fp32", "fp16", "int8"), default="fp16")
    parser.add_argument("--workspace", type=int, default=2048, help="TensorRT workspace size in MiB")
    parser.add_argument("--trtexec", type=Path, default=None, help="Path to trtexec")
    parser.add_argument("--simplify", action="store_true", default=True, help="Simplify ONNX")
    parser.add_argument("--no-simplify", action="store_false", dest="simplify", help="Disable ONNX simplify")
    parser.add_argument("--end2end", action="store_true", help="Export ONNX with TensorRT NMS/end2end outputs")
    parser.add_argument("--topk-all", type=int, default=100, help="TopK for end2end export")
    parser.add_argument("--conf-thres", type=float, default=0.25, help="Confidence threshold for end2end export")
    parser.add_argument("--iou-thres", type=float, default=0.65, help="IoU threshold for end2end export")
    parser.add_argument("--data", type=Path, default=None, help="Dataset data.yaml for INT8 calibration")
    parser.add_argument("--calib-img-dir", type=Path, default=None, help="Image directory for YOLOv6 INT8 calibration")
    parser.add_argument("--calib-cache", type=Path, default=None, help="INT8 calibration cache path")
    parser.add_argument("--calib-batch-size", type=int, default=1, help="INT8 calibration batch size")
    parser.add_argument("--num-calib-batch", type=int, default=64, help="Number of INT8 calibration batches")
    parser.add_argument("--verbose", action="store_true", help="Verbose TensorRT build logs")
    return parser.parse_args()


def run(cmd: list[str], cwd: Path) -> None:
    print("+ " + " ".join(cmd))
    subprocess.run(cmd, cwd=str(cwd), check=True)


def find_trtexec(user_path: Path | None) -> str:
    candidates = []
    if user_path is not None:
        candidates.append(user_path.expanduser())
    found = shutil.which("trtexec")
    if found:
        candidates.append(Path(found))
    candidates.extend(
        [
            Path("/usr/src/tensorrt/bin/trtexec"),
            Path("/usr/bin/trtexec"),
        ]
    )
    for candidate in candidates:
        if candidate and candidate.exists():
            return str(candidate)
    raise FileNotFoundError("trtexec not found. Install it with: sudo apt install libnvinfer-bin")


def workspace_arg(trtexec: str, workspace_mib: int) -> str:
    try:
        help_text = subprocess.check_output([trtexec, "--help"], text=True, stderr=subprocess.STDOUT)
    except Exception:
        help_text = ""
    if "--memPoolSize" in help_text:
        return f"--memPoolSize=workspace:{workspace_mib}"
    return f"--workspace={workspace_mib}"


def load_yaml(path: Path) -> dict:
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required for --data. Install with: python3 -m pip install pyyaml") from exc
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"invalid data.yaml: {path}")
    return data


def resolve_dataset_path(data_yaml: Path, value) -> Path:
    if isinstance(value, (list, tuple)):
        if not value:
            raise ValueError("empty dataset path list in data.yaml")
        value = value[0]
    if not isinstance(value, str):
        raise ValueError(f"dataset path must be a string, got: {value!r}")
    path = Path(value).expanduser()
    if path.is_absolute():
        return path
    data = load_yaml(data_yaml)
    root = data.get("path")
    if root:
        root_path = Path(root).expanduser()
        if not root_path.is_absolute():
            root_path = data_yaml.parent / root_path
        return (root_path / path).resolve()
    return (data_yaml.parent / path).resolve()


def image_dir_from_data_yaml(data_yaml: Path) -> Path:
    data_yaml = data_yaml.expanduser().resolve()
    data = load_yaml(data_yaml)
    value = data.get("train") or data.get("val")
    if value is None:
        raise ValueError("data.yaml must contain train or val for YOLOv6 INT8 calibration")
    path = resolve_dataset_path(data_yaml, value)
    if path.is_file():
        raise ValueError("YOLOv6 calibrator expects an image directory, not an image-list file: %s" % path)
    if not path.is_dir():
        raise FileNotFoundError(f"calibration image directory not found: {path}")
    return path


def count_images(path: Path) -> int:
    return sum(1 for p in path.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES)


def main() -> int:
    args = parse_args()
    weights = args.weights.expanduser().resolve()
    if not weights.exists():
        raise FileNotFoundError(f"weights not found: {weights}")
    if not YOLOV6_ROOT.exists():
        raise FileNotFoundError(f"YOLOv6 source root not found: {YOLOV6_ROOT}")

    h, w = args.imgsz
    onnx_path = args.onnx.expanduser().resolve() if args.onnx else weights.with_suffix(".onnx")
    output = (
        args.output.expanduser().resolve()
        if args.output
        else weights.with_name(f"{weights.stem}_{args.precision}.engine")
    )

    export_cmd = [
        sys.executable,
        "deploy/ONNX/export_onnx.py",
        "--weights",
        str(weights),
        "--img-size",
        str(h),
        str(w),
        "--batch-size",
        str(args.batch),
        "--device",
        str(args.device),
    ]
    if args.precision == "fp16":
        export_cmd.append("--half")
    if args.simplify:
        export_cmd.append("--simplify")
    if args.end2end:
        export_cmd.extend(
            [
                "--end2end",
                "--trt-version",
                "8",
                "--topk-all",
                str(args.topk_all),
                "--conf-thres",
                str(args.conf_thres),
                "--iou-thres",
                str(args.iou_thres),
            ]
        )

    print(f"[YOLOv6] weights: {weights}")
    print(f"[YOLOv6] precision: {args.precision}, imgsz: {h}x{w}, batch: {args.batch}")
    run(export_cmd, YOLOV6_ROOT)

    produced_onnx = weights.with_suffix(".onnx")
    if produced_onnx != onnx_path:
        onnx_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(produced_onnx), str(onnx_path))

    if args.precision == "int8":
        calib_img_dir = args.calib_img_dir.expanduser().resolve() if args.calib_img_dir else None
        if calib_img_dir is None:
            if args.data is None:
                raise ValueError("--data or --calib-img-dir is required when --precision int8")
            calib_img_dir = image_dir_from_data_yaml(args.data)
        if not calib_img_dir.is_dir():
            raise FileNotFoundError(f"calibration image directory not found: {calib_img_dir}")
        required = args.calib_batch_size * args.num_calib_batch
        available = count_images(calib_img_dir)
        if available <= required:
            raise ValueError(
                f"{calib_img_dir} has {available} images, but YOLOv6 INT8 calibration needs more than {required}"
            )
        calib_cache = args.calib_cache or output.with_suffix(".cache")
        trt_script = YOLOV6_ROOT / "deploy" / "TensorRT" / "onnx_to_trt.py"
        int8_cmd = [
            sys.executable,
            str(trt_script),
            "--model",
            str(onnx_path),
            "--dtype",
            "int8",
            "--img-size",
            str(h),
            str(w),
            "--batch-size",
            str(args.calib_batch_size),
            "--num-calib-batch",
            str(args.num_calib_batch),
            "--calib-img-dir",
            str(calib_img_dir),
            "--calib-cache",
            str(calib_cache),
        ]
        if args.verbose:
            int8_cmd.append("--verbose")
        run(int8_cmd, YOLOV6_ROOT / "deploy" / "TensorRT")
        produced_engine = onnx_path.with_name(
            f"{onnx_path.stem}-int8-{args.calib_batch_size}-{args.num_calib_batch}-minmax.trt"
        )
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(produced_engine), str(output))
    else:
        trtexec = find_trtexec(args.trtexec)
        trt_cmd = [
            trtexec,
            f"--onnx={onnx_path}",
            f"--saveEngine={output}",
            workspace_arg(trtexec, args.workspace),
        ]
        if args.precision == "fp16":
            trt_cmd.append("--fp16")
        if args.verbose:
            trt_cmd.append("--verbose")
        output.parent.mkdir(parents=True, exist_ok=True)
        run(trt_cmd, YOLOV6_ROOT)

    print(f"[YOLOv6] onnx saved: {onnx_path}")
    print(f"[YOLOv6] engine saved: {output}")
    if args.end2end:
        print("[YOLOv6] note: end2end engine output format differs from normal YOLOv6 output.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
