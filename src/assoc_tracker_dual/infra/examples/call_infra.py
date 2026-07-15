#!/usr/bin/env python3
from pathlib import Path
import sys

import numpy as np

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from infra import UAVDetectionInfra


CONFIG_PATH = PACKAGE_ROOT / "infra" / "config.yaml"
infra = UAVDetectionInfra.from_yaml(CONFIG_PATH, frame_rate=30)

# 实际部署时，由相机、ROS 或其他上层程序提供 BGR frame。
frame = np.zeros((704, 1280, 3), dtype=np.uint8)
result = infra.process_frame(frame)

print(result.detections)
print(result.mode, result.skipped, result.inference_ms)
