"""Callable frame-by-frame UAV detection infra."""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator

import numpy as np
from ultralytics import YOLO

try:
    from .config import FEATURE_SWITCHES, PUBLIC_HYPERPARAMETERS, load_config
    from .dehaze import dark_channel_dehaze
    from .uav_tile_infra import (
        ByteTrackParams,
        FullFrameByteTrackAdapter,
        TileParams,
        UavTileStrategy,
    )
except ImportError:
    from config import FEATURE_SWITCHES, PUBLIC_HYPERPARAMETERS, load_config
    from dehaze import dark_channel_dehaze
    from uav_tile_infra import (
        ByteTrackParams,
        FullFrameByteTrackAdapter,
        TileParams,
        UavTileStrategy,
    )


EMPTY_DET = np.empty((0, 6), dtype=np.float32)


@dataclass(frozen=True)
class FrameResult:
    """One frame's inference result in original-frame coordinates."""

    detections: np.ndarray
    mode: str
    frame_index: int
    inference_ms: float
    dehaze_ms: float
    skipped: bool
    inference_frame: np.ndarray


class _ModelPool:
    def __init__(self) -> None:
        self.models: dict[str, YOLO] = {}

    def get(self, path: str) -> YOLO:
        if path not in self.models:
            self.models[path] = YOLO(path, task="detect")
        return self.models[path]


def _result_to_det(result: Any) -> np.ndarray:
    boxes = getattr(result, "boxes", None)
    if boxes is None or boxes.data is None or len(boxes) == 0:
        return EMPTY_DET.copy()
    return boxes.data.detach().cpu().numpy().astype(np.float32)


def _best_box(det: np.ndarray) -> np.ndarray | None:
    if len(det) == 0:
        return None
    return det[int(np.argmax(det[:, 4])), :4].copy()


def _guidance_to_det(
    guidance: np.ndarray,
    previous: np.ndarray,
    confidence: float,
) -> np.ndarray:
    if guidance is None or len(guidance) == 0:
        return EMPTY_DET.copy()
    rows = []
    for box in np.asarray(guidance, dtype=np.float32):
        score, cls = confidence, 0.0
        if len(previous):
            centers = (previous[:, :2] + previous[:, 2:4]) * 0.5
            center = (box[:2] + box[2:4]) * 0.5
            nearest = int(np.argmin(np.sum((centers - center) ** 2, axis=1)))
            score = float(previous[nearest, 4])
            cls = float(previous[nearest, 5])
        rows.append([*box[:4], score, cls])
    return np.asarray(rows, dtype=np.float32)


class _OptionalByteTrack:
    def __init__(self, config: dict[str, Any], frame_rate: float) -> None:
        params = config["parameters"]
        self.enabled = config["switches"]["Enable_ByteTrack"]
        self.params = ByteTrackParams.from_overrides(
            track_high_thresh=params["BT_high"],
            track_low_thresh=params["BT_low"],
            new_track_thresh=params["BT_high"],
            track_buffer=30,
            match_thresh=0.8,
            fuse_score=True,
        )
        self.adapter = (
            FullFrameByteTrackAdapter(
                self.params,
                frame_rate=frame_rate,
                lost_hold_frames=max(
                    1,
                    params["Patience_num"] + params["Cali_num"],
                ),
            )
            if self.enabled
            else None
        )
        self.previous = EMPTY_DET.copy()

    def update(
        self,
        raw: np.ndarray,
        accepted: np.ndarray,
        frame: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        if not self.enabled:
            self.previous = accepted.copy()
            guidance = accepted[:, :4] if len(accepted) else EMPTY_DET[:, :4]
            return accepted, guidance
        active, guidance = self.adapter.update(raw, frame)
        visible = active if len(active) else accepted
        if not len(visible) and len(guidance):
            visible = _guidance_to_det(
                guidance,
                self.previous,
                self.params.track_high_thresh,
            )
        if len(visible):
            self.previous = visible.copy()
        return visible, guidance

    def skipped(self, frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        if not self.enabled:
            return EMPTY_DET.copy(), EMPTY_DET[:, :4]
        active, guidance = self.adapter.update(EMPTY_DET, frame)
        visible = active
        if not len(visible) and len(guidance):
            visible = _guidance_to_det(
                guidance,
                self.previous,
                self.params.track_high_thresh,
            )
        if len(visible):
            self.previous = visible.copy()
        return visible, guidance


class UAVDetectionInfra:
    """Configurable UAV detector that processes one frame per call."""

    def __init__(self, config_path: str | Path, frame_rate: float = 30.0) -> None:
        self.config_path = Path(config_path).resolve()
        self.config = load_config(self.config_path)
        self.frame_rate = float(frame_rate)
        self._pool = _ModelPool()
        self._initialized = False
        self._frame_index = 0
        self._search_index = 0
        self._transition_step = 0
        self._mode = "SEARCH"
        self._last_target_box: np.ndarray | None = None

    @classmethod
    def from_yaml(
        cls,
        config_path: str | Path,
        frame_rate: float = 30.0,
    ) -> "UAVDetectionInfra":
        return cls(config_path, frame_rate=frame_rate)

    @property
    def switches(self) -> dict[str, bool]:
        return dict(self.config["switches"])

    @property
    def parameters(self) -> dict[str, Any]:
        return dict(self.config["parameters"])

    @property
    def model_registry(self) -> dict[str, str]:
        """Compatibility alias for callers using the old property name."""
        return self.available_models

    @property
    def available_models(self) -> dict[str, str]:
        return dict(self.config["registry"])

    @property
    def selected_models(self) -> dict[str, str | None]:
        return {
            "Global_model": self.config["global_model"],
            "Local_model": self.config["local_model"],
            "Cali_model": self.config["cali_model"],
        }

    @property
    def class_names(self) -> Any:
        self._initialize()
        return self._global_model.names

    def describe(self) -> dict[str, Any]:
        return {
            "switches": self.switches,
            "parameters": self.parameters,
            "selected_models": self.selected_models,
            "available_models": self.available_models,
        }

    def resolve_model(self, name: str) -> str:
        model_path = self.config["registry"].get(name)
        if model_path is None:
            model_path = self.config["filename_registry"].get(name)
        if model_path is None:
            raise KeyError(f"Model not found in UAV_models: {name}")
        return model_path

    def reset(self) -> None:
        self._initialized = False
        self._pool = _ModelPool()
        self._frame_index = 0
        self._search_index = 0
        self._transition_step = 0
        self._mode = "SEARCH"
        self._last_target_box = None

    def _initialize(self) -> None:
        if self._initialized:
            return
        params = self.config["parameters"]
        self._global_model = self._pool.get(self.config["global_model"])
        self._local_model = (
            self._pool.get(self.config["local_model"])
            if self.config["switches"]["Enable_tile"]
            else None
        )
        self._cali_model = (
            self._pool.get(self.config["cali_model"])
            if self.config["switches"]["Enable_tile"]
            else None
        )
        self._strategy = UavTileStrategy(
            tile=TileParams(
                track_low_thresh=params["Model_conf"],
                track_hold_frames=max(
                    1,
                    params["Patience_num"] + params["Cali_num"] + 1,
                ),
            )
        )
        self._tracker = _OptionalByteTrack(self.config, self.frame_rate)
        self._detector_conf = (
            min(params["Model_conf"], params["BT_low"])
            if self.config["switches"]["Enable_ByteTrack"]
            else params["Model_conf"]
        )
        self._initialized = True

    def _predict(self, model: YOLO, frame: np.ndarray) -> tuple[np.ndarray, float]:
        started = time.perf_counter()
        results = model.predict(
            source=frame,
            imgsz=self.config["imgsz"],
            conf=self._detector_conf,
            iou=self.config["iou"],
            max_det=self.config["max_det"],
            device=self.config["device"],
            verbose=False,
            stream=False,
            batch=1,
        )
        if not isinstance(results, list):
            results = list(results)
        return (
            _result_to_det(results[0]),
            (time.perf_counter() - started) * 1000.0,
        )

    def _accepted(self, raw: np.ndarray) -> np.ndarray:
        if not len(raw):
            return raw
        return raw[raw[:, 4] >= self.config["parameters"]["Model_conf"]]

    def _predict_local(
        self,
        model: YOLO,
        frame: np.ndarray,
    ) -> tuple[np.ndarray, float, list[Any]]:
        rois = self._strategy.select_rois(frame.shape)
        crops, rois, shapes = self._strategy.build_inference_crops(
            frame,
            rois,
            resize_mode="fixed",
            target_shape=tuple(self.config["imgsz"]),
            interpolation=self.config["roi_interpolation"],
        )
        restored = []
        elapsed_ms = 0.0
        for crop, roi, shape in zip(crops, rois, shapes):
            det, crop_ms = self._predict(model, crop)
            elapsed_ms += crop_ms
            restored.append(
                self._strategy.restore_crop_detections(
                    det,
                    roi,
                    frame.shape,
                    shape,
                )
            )
        merged = (
            self._strategy.merge_detections(np.concatenate(restored))
            if restored
            else EMPTY_DET.copy()
        )
        return merged, elapsed_ms, rois

    def process_frame(self, frame: np.ndarray) -> FrameResult:
        """Process one BGR frame and return detections in original coordinates."""
        if not isinstance(frame, np.ndarray) or frame.ndim != 3:
            raise ValueError("frame must be a HxWxC numpy array")
        self._initialize()
        params = self.config["parameters"]

        dehaze_ms = 0.0
        inference_frame = frame
        if self.config["switches"]["Enable_dehaze"]:
            started = time.perf_counter()
            inference_frame = dark_channel_dehaze(frame)
            dehaze_ms = (time.perf_counter() - started) * 1000.0

        elapsed_ms = 0.0
        skipped = False
        visible = EMPTY_DET.copy()

        if not self.config["switches"]["Enable_tile"]:
            self._mode = "FULL_FRAME"
            should_infer = (
                self._frame_index % (params["Skip_num"] + 1)
            ) == 0
            if should_infer:
                raw, elapsed_ms = self._predict(
                    self._global_model,
                    inference_frame,
                )
                visible, _ = self._tracker.update(
                    raw,
                    self._accepted(raw),
                    inference_frame,
                )
            else:
                visible, _ = self._tracker.skipped(inference_frame)
                skipped = True

        elif self._mode == "SEARCH":
            should_infer = (
                self._search_index % (params["Skip_num"] + 1)
            ) == 0
            if should_infer:
                raw, elapsed_ms = self._predict(
                    self._global_model,
                    inference_frame,
                )
                accepted = self._accepted(raw)
                visible, _ = self._tracker.update(
                    raw,
                    accepted,
                    inference_frame,
                )
                if len(accepted):
                    self._strategy.update(
                        accepted,
                        self._strategy.build_rois(inference_frame.shape),
                        inference_frame.shape,
                        accepted[:, :4],
                    )
                    self._last_target_box = _best_box(accepted)
                    self._mode = "TRACK"
                    self._search_index = 0
            else:
                visible, _ = self._tracker.skipped(inference_frame)
                skipped = True
            self._search_index += 1

        elif self._mode == "TRACK":
            self._search_index = 0
            raw, elapsed_ms, rois = self._predict_local(
                self._local_model,
                inference_frame,
            )
            accepted = self._accepted(raw)
            visible, _ = self._tracker.update(
                raw,
                accepted,
                inference_frame,
            )
            if len(accepted):
                self._strategy.update(
                    accepted,
                    rois,
                    inference_frame.shape,
                    accepted[:, :4],
                )
                self._last_target_box = _best_box(accepted)
            elif params["Patience_num"] > 0:
                self._mode = "TRANSITION_PATIENCE"
                self._transition_step = 0
            elif params["Cali_num"] > 0:
                self._mode = "TRANSITION_CALI"
                self._transition_step = 0
            else:
                self._return_to_search()

        else:
            self._search_index = 0
            if self._last_target_box is not None:
                self._strategy.previous_boxes = [
                    self._last_target_box.tolist()
                ]
                self._strategy.mark_regions_from_boxes(
                    self._strategy.previous_boxes,
                    self._strategy.build_rois(inference_frame.shape),
                )
            model = (
                self._local_model
                if self._mode == "TRANSITION_PATIENCE"
                else self._cali_model
            )
            raw, elapsed_ms, rois = self._predict_local(
                model,
                inference_frame,
            )
            # Local upsampled xyxy is restored to original-frame xyxy unchanged.
            accepted = self._accepted(raw)
            visible, _ = self._tracker.update(
                raw,
                accepted,
                inference_frame,
            )
            if len(accepted):
                self._strategy.update(
                    accepted,
                    rois,
                    inference_frame.shape,
                    accepted[:, :4],
                )
                self._last_target_box = _best_box(accepted)
                self._mode = "TRACK"
                self._transition_step = 0
            else:
                self._transition_step += 1
                if (
                    self._mode == "TRANSITION_PATIENCE"
                    and self._transition_step >= params["Patience_num"]
                ):
                    if params["Cali_num"] > 0:
                        self._mode = "TRANSITION_CALI"
                        self._transition_step = 0
                    else:
                        self._return_to_search()
                elif (
                    self._mode == "TRANSITION_CALI"
                    and self._transition_step >= params["Cali_num"]
                ):
                    self._return_to_search()

        result = FrameResult(
            detections=visible.copy(),
            mode=self._mode,
            frame_index=self._frame_index,
            inference_ms=elapsed_ms,
            dehaze_ms=dehaze_ms,
            skipped=skipped,
            inference_frame=inference_frame,
        )
        self._frame_index += 1
        return result

    def process_stream(
        self,
        frames: Iterable[np.ndarray],
        on_result: Callable[[FrameResult], None] | None = None,
    ) -> Iterator[FrameResult]:
        """Process a frame iterable and optionally publish each result."""
        for frame in frames:
            result = self.process_frame(frame)
            if on_result is not None:
                on_result(result)
            yield result

    def _return_to_search(self) -> None:
        self._mode = "SEARCH"
        self._search_index = 0
        self._transition_step = 0
        self._last_target_box = None
        self._strategy.reset_marks()
