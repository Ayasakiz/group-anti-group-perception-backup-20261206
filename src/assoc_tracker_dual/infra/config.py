"""Strict configuration loader for the UAV inference infra."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


DEFAULT_MODEL_DIR = Path(__file__).resolve().parent / "UAV_models"
SUPPORTED_MODEL_SUFFIXES = {".pt", ".engine", ".onnx", ".torchscript"}

FEATURE_SWITCHES = (
    "Enable_tile",
    "Enable_ByteTrack",
    "Enable_dehaze",
)

PUBLIC_HYPERPARAMETERS = (
    "Global_model",
    "Local_model",
    "Model_conf",
    "Skip_num",
    "Patience_num",
    "Cali_num",
    "Cali_model",
    "BT_high",
    "BT_low",
)


def _load_yaml(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"YAML root must be a mapping: {path}")
    return data


def _nonnegative_int(value: Any, name: str) -> int:
    parsed = int(value)
    if parsed < 0:
        raise ValueError(f"{name} must be >= 0, got {parsed}")
    return parsed


def _probability(value: Any, name: str) -> float:
    parsed = float(value)
    if not 0.0 <= parsed <= 1.0:
        raise ValueError(f"{name} must be in [0, 1], got {parsed}")
    return parsed


def discover_models(model_dir: str | Path) -> tuple[dict[str, str], dict[str, str]]:
    root = Path(model_dir).resolve()
    if not root.is_dir():
        raise ValueError(f"Model directory does not exist: {root}")

    by_stem: dict[str, str] = {}
    by_filename: dict[str, str] = {}
    for model_path in sorted(root.iterdir(), key=lambda item: item.name.lower()):
        if not model_path.is_file():
            continue
        if model_path.suffix.lower() not in SUPPORTED_MODEL_SUFFIXES:
            continue
        resolved = str(model_path.resolve())
        if model_path.stem in by_stem:
            raise ValueError(
                "Duplicate model stem in UAV_models; use unique filenames: "
                f"{model_path.stem}"
            )
        by_stem[model_path.stem] = resolved
        by_filename[model_path.name] = resolved

    if not by_stem:
        supported = ", ".join(sorted(SUPPORTED_MODEL_SUFFIXES))
        raise ValueError(f"No supported models found in {root}: {supported}")
    return by_stem, by_filename


def _resolve_model(
    name: str,
    by_stem: dict[str, str],
    by_filename: dict[str, str],
) -> str | None:
    return by_stem.get(name) or by_filename.get(name)


def load_config(config_path: str | Path) -> dict[str, Any]:
    path = Path(config_path).resolve()
    raw = _load_yaml(path)
    missing = [
        name
        for name in (*FEATURE_SWITCHES, *PUBLIC_HYPERPARAMETERS)
        if name not in raw
    ]
    if missing:
        raise ValueError("Missing UAV infra parameters: " + ", ".join(missing))

    model_dir = Path(str(raw.get("model_dir", DEFAULT_MODEL_DIR)))
    if not model_dir.is_absolute():
        model_dir = (path.parent / model_dir).resolve()
    registry, filename_registry = discover_models(model_dir)

    enable_tile = bool(raw["Enable_tile"])
    enable_bytetrack = bool(raw["Enable_ByteTrack"])
    global_alias = str(raw["Global_model"]).strip()
    local_alias = str(raw["Local_model"]).strip()
    cali_alias = str(raw["Cali_model"]).strip()
    required = {global_alias}
    if enable_tile:
        required.update({local_alias, cali_alias})
    missing_models = sorted(
        alias
        for alias in required
        if _resolve_model(alias, registry, filename_registry) is None
    )
    if missing_models:
        available = ", ".join(registry)
        raise ValueError(
            f"Models not found in {model_dir}: {missing_models}. "
            f"Available models: {available}"
        )

    model_conf = _probability(raw["Model_conf"], "Model_conf")
    bt_high = _probability(raw["BT_high"], "BT_high")
    bt_low = _probability(raw["BT_low"], "BT_low")
    if bt_low > bt_high:
        raise ValueError("BT_low must be <= BT_high")

    inference = raw.get("inference", {})
    imgsz = [int(value) for value in inference.get("imgsz", [704, 1280])]
    if len(imgsz) != 2 or min(imgsz) <= 0:
        raise ValueError("inference.imgsz must contain two positive integers")

    parameters = {
        "Global_model": global_alias,
        "Local_model": local_alias,
        "Model_conf": model_conf,
        "Skip_num": _nonnegative_int(raw["Skip_num"], "Skip_num"),
        "Patience_num": _nonnegative_int(raw["Patience_num"], "Patience_num"),
        "Cali_num": _nonnegative_int(raw["Cali_num"], "Cali_num"),
        "Cali_model": cali_alias,
        "BT_high": bt_high,
        "BT_low": bt_low,
    }
    return {
        "config_path": str(path),
        "model_dir": str(model_dir),
        "registry": registry,
        "filename_registry": filename_registry,
        "switches": {
            "Enable_tile": enable_tile,
            "Enable_ByteTrack": enable_bytetrack,
            "Enable_dehaze": bool(raw["Enable_dehaze"]),
        },
        "parameters": parameters,
        "global_model": _resolve_model(
            global_alias, registry, filename_registry
        ),
        "local_model": (
            _resolve_model(local_alias, registry, filename_registry)
            if enable_tile
            else None
        ),
        "cali_model": (
            _resolve_model(cali_alias, registry, filename_registry)
            if enable_tile
            else None
        ),
        "imgsz": imgsz,
        "device": str(inference.get("device", "0")),
        "iou": float(inference.get("iou", 0.45)),
        "max_det": int(inference.get("max_det", 50)),
        "roi_interpolation": str(inference.get("roi_interpolation", "linear")),
    }
