#!/usr/bin/env python3
"""Compatibility shim for the shared system topic contract.

The canonical topic defaults live in assoc_tracker_dual/scripts/assoc_topics.py.
This module keeps existing rtp_gimbal_bridge imports working.
"""

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_WORKSPACE_SRC = os.path.abspath(os.path.join(_HERE, "..", ".."))
_ASSOC_SCRIPT_CANDIDATES = (
    os.path.join(_WORKSPACE_SRC, "assoc_tracker_dual", "scripts"),
    os.path.abspath(os.path.join(_HERE, "..", "assoc_tracker_dual")),
)
for _path in _ASSOC_SCRIPT_CANDIDATES:
    if os.path.isdir(_path) and _path not in sys.path:
        sys.path.insert(0, _path)

from assoc_topics import (  # noqa: E402,F401
    CameraTopics,
    ControlTopics,
    DetectionStageTopics,
    DEFAULT_TOPICS,
    FlightTopics,
    GimbalTopics,
    RelayTopics,
    RouteTopics,
    SystemTopics,
)
