#!/usr/bin/env python3
"""敌我分类过滤模块：在检测结果进入跟踪前过滤掉敌方(baji)检测框，仅保留己方(ours)。"""

from __future__ import annotations

import os
import sys
import time
from typing import List, Optional, Tuple

import numpy as np

# ── 将 classifier 目录加入 sys.path 以便导入 DroneClassifier ──────────────
_CLASSIFIER_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "classifier",
)
if _CLASSIFIER_DIR not in sys.path:
    sys.path.insert(0, _CLASSIFIER_DIR)

from predict import DroneClassifier  # noqa: E402
from assoc_tracker_core import Detection  # noqa: E402


class ClassifierFilter:
    """惰性加载 DroneClassifier，对检测框进行敌我分类并仅保留\"ours\"（己方）。"""

    def __init__(
        self,
        model_path: str = "/home/ubuntu/catkin_ws/src/classifier/models/drone_classifier_tree.pkl",
        conf_threshold: float = 0.0,
    ) -> None:
        self._model_path = str(model_path)
        self._conf_threshold = float(conf_threshold)
        self._classifier: Optional[DroneClassifier] = None
        self._load_error: Optional[str] = None

    # ------------------------------------------------------------------
    # 公开 API
    # ------------------------------------------------------------------

    @property
    def model_loaded(self) -> bool:
        return self._classifier is not None

    def load(self) -> bool:
        """显式加载模型（也可通过 filter_detections 自动惰性加载）。"""
        if self._classifier is not None:
            return True
        try:
            if not os.path.isfile(self._model_path):
                self._load_error = "model file not found: %s" % self._model_path
                return False
            self._classifier = DroneClassifier(model_path=self._model_path)
            self._load_error = None
            return True
        except Exception as exc:
            self._load_error = "failed to load classifier model (%s): %s" % (
                self._model_path,
                exc,
            )
            return False

    def filter_detections(
        self,
        bgr: np.ndarray,
        detections: List[Detection],
    ) -> Tuple[List[Detection], int]:
        """
        对每个检测框裁剪后分类，仅保留 label == \"ours\" 的检测框。

        Args:
            bgr: BGR 图像 (H, W, 3)
            detections: 检测框列表

        Returns:
            (ours_detections, filtered_count)
            ours_detections: 只包含己方的检测框
            filtered_count: 被过滤的敌方检测框数量
        """
        if not detections:
            return [], 0

        t0 = time.time()

        # 惰性加载
        if self._classifier is None:
            if not self.load():
                # 模型加载失败：保留全部检测，避免漏检
                rospy = self._get_rospy()
                if rospy is not None:
                    rospy.logerr("[ClassifierFilter] %s — keeping all detections", self._load_error)
                return list(detections), 0

        rospy = self._get_rospy()
        img_h, img_w = bgr.shape[:2]
        ours: List[Detection] = []
        filtered = 0

        for det in detections:
            crop = self._extract_crop(bgr, det, img_w, img_h)

            try:
                label, confidence = self._classifier.predict(crop)
            except Exception as exc:
                # 分类异常：保守保留该检测框
                if rospy is not None:
                    rospy.logdebug("[ClassifierFilter] predict failed: %s", exc)
                ours.append(det)
                continue

            if label == "ours":
                ours.append(det)
            else:
                filtered += 1

        elapsed_ms = (time.time() - t0) * 1000.0
        if filtered > 0 and rospy is not None:
            try:
                rospy.loginfo_throttle(
                    1.0,
                    "[ClassifierFilter] filtered %d baji from %d detections, kept %d ours (%.1f ms)",
                    filtered,
                    len(detections),
                    len(ours),
                    elapsed_ms,
                )
            except Exception:
                pass

        return ours, filtered

    # ------------------------------------------------------------------
    # 内部方法
    # ------------------------------------------------------------------

    @staticmethod
    def _extract_crop(
        bgr: np.ndarray,
        det: Detection,
        img_w: int,
        img_h: int,
    ) -> np.ndarray:
        """按检测框精确裁剪（不扩充边界），坐标 clamp 到图像范围内。"""
        xmin = max(0, min(int(det.xmin), img_w - 1))
        ymin = max(0, min(int(det.ymin), img_h - 1))
        xmax = max(xmin + 1, min(int(det.xmax), img_w))
        ymax = max(ymin + 1, min(int(det.ymax), img_h))
        return bgr[ymin:ymax, xmin:xmax]

    @staticmethod
    def _get_rospy():
        """安全获取 rospy 引用（避免在非 ROS 环境 import 失败）。"""
        try:
            import rospy  # noqa: F811
            return rospy
        except ImportError:
            return None
