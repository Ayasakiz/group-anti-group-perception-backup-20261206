from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from infra.config import FEATURE_SWITCHES, PUBLIC_HYPERPARAMETERS, load_config
from infra.dehaze import dark_channel_dehaze
from infra.uav_infra import UAVDetectionInfra
from infra.uav_tile_infra import UavTileStrategy
from infra.video_test import capture_source


BASE_CONFIG = {
    "model_dir": "UAV_models",
    "Enable_tile": True,
    "Enable_ByteTrack": True,
    "Enable_dehaze": False,
    "Global_model": "model_1",
    "Local_model": "model_2",
    "Model_conf": 0.25,
    "Skip_num": 1,
    "Patience_num": 2,
    "Cali_num": 2,
    "Cali_model": "model_3",
    "BT_high": 0.25,
    "BT_low": 0.12,
}


class InfraTests(unittest.TestCase):
    def write_case(self, config):
        temp = tempfile.TemporaryDirectory()
        root = Path(temp.name)
        model_dir = root / "UAV_models"
        model_dir.mkdir()
        for name in (
            "model_1.pt",
            "model_2.engine",
            "model_3.engine",
            "model_8.engine",
        ):
            (model_dir / name).touch()
        path = root / "config.yaml"
        path.write_text(yaml.safe_dump(config), encoding="utf-8")
        return temp, path

    def test_public_parameter_names_are_fixed(self):
        self.assertEqual(
            PUBLIC_HYPERPARAMETERS,
            (
                "Global_model",
                "Local_model",
                "Model_conf",
                "Skip_num",
                "Patience_num",
                "Cali_num",
                "Cali_model",
                "BT_high",
                "BT_low",
            ),
        )
        self.assertEqual(
            FEATURE_SWITCHES,
            ("Enable_tile", "Enable_ByteTrack", "Enable_dehaze"),
        )

    def test_loads_callable_infra_without_loading_models(self):
        temp, path = self.write_case(BASE_CONFIG)
        with temp:
            infra = UAVDetectionInfra.from_yaml(path)
            self.assertEqual(infra.parameters["Global_model"], "model_1")
            self.assertEqual(
                infra.resolve_model("model_8"),
                str((Path(temp.name) / "UAV_models/model_8.engine").resolve()),
            )
            self.assertEqual(
                infra.resolve_model("model_8.engine"),
                str((Path(temp.name) / "UAV_models/model_8.engine").resolve()),
            )

    def test_process_stream_delegates_frames_in_order(self):
        temp, path = self.write_case(BASE_CONFIG)
        with temp:
            infra = UAVDetectionInfra.from_yaml(path)
            seen = []
            published = []

            def fake_process(frame):
                seen.append(int(frame[0, 0, 0]))
                return seen[-1]

            infra.process_frame = fake_process
            frames = [
                np.full((2, 2, 3), value, dtype=np.uint8)
                for value in (3, 5, 8)
            ]
            self.assertEqual(
                list(infra.process_stream(frames, on_result=published.append)),
                [3, 5, 8],
            )
            self.assertEqual(seen, [3, 5, 8])
            self.assertEqual(published, [3, 5, 8])

    def test_rejects_missing_or_misspelled_parameter(self):
        config = dict(BASE_CONFIG)
        config["model_conf"] = config.pop("Model_conf")
        temp, path = self.write_case(config)
        with temp, self.assertRaises(ValueError):
            load_config(path)

    def test_rejects_invalid_bt_threshold_order(self):
        config = dict(BASE_CONFIG)
        config["BT_low"] = 0.30
        temp, path = self.write_case(config)
        with temp, self.assertRaises(ValueError):
            load_config(path)

    def test_zero_transition_lengths_are_valid(self):
        config = dict(BASE_CONFIG)
        config["Patience_num"] = 0
        config["Cali_num"] = 0
        temp, path = self.write_case(config)
        with temp:
            parsed = load_config(path)
        self.assertEqual(parsed["parameters"]["Patience_num"], 0)
        self.assertEqual(parsed["parameters"]["Cali_num"], 0)

    def test_model_directory_has_no_fixed_slot_limit(self):
        config = dict(BASE_CONFIG)
        config["Cali_model"] = "model_8"
        temp, path = self.write_case(config)
        with temp:
            parsed = load_config(path)
        self.assertEqual(
            parsed["cali_model"],
            str((Path(temp.name) / "UAV_models/model_8.engine").resolve()),
        )

    def test_rejects_duplicate_model_stems(self):
        temp, path = self.write_case(BASE_CONFIG)
        with temp:
            (Path(temp.name) / "UAV_models/model_1.engine").touch()
            with self.assertRaisesRegex(ValueError, "Duplicate model stem"):
                load_config(path)

    def test_dark_channel_preserves_frame_contract(self):
        frame = np.full((48, 64, 3), 180, dtype=np.uint8)
        restored = dark_channel_dehaze(frame)
        self.assertEqual(restored.shape, frame.shape)
        self.assertEqual(restored.dtype, np.uint8)

    def test_video_test_accepts_file_camera_and_stream_sources(self):
        self.assertEqual(capture_source("0"), 0)
        self.assertEqual(capture_source("/tmp/input.mp4"), "/tmp/input.mp4")
        self.assertEqual(
            capture_source("rtsp://127.0.0.1/live"),
            "rtsp://127.0.0.1/live",
        )

    def test_local_bbox_maps_to_original_coordinates(self):
        local = np.asarray([[128, 176, 640, 528, 0.9, 0]], dtype=np.float32)
        restored = UavTileStrategy.restore_crop_detections(
            local,
            ("roi", 100, 50, 740, 402),
            full_shape=(704, 1280, 3),
            inference_shape=(704, 1280),
        )
        expected = np.asarray([[164, 138, 420, 314, 0.9, 0]], dtype=np.float32)
        np.testing.assert_allclose(restored, expected, rtol=0, atol=1e-5)


if __name__ == "__main__":
    unittest.main()
