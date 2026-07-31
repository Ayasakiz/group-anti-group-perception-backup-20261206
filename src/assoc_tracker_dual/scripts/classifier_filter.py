#!/usr/bin/env python3
"""敌我分类过滤模块：对检测框进行敌我分类，仅保留敌方(baji)检测框。

深度学习分类器（0/1/2）模式下，面积 < 300px 的框全部保留（不做分类），
面积 >= 300px 的框才进入分类只保留 baji。
decision_tree（3）模式下，全部分类，仅保留 baji。
"""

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

# 深度学习分类器（0/1/2）模式下不分类直接保留的面积阈值（像素）
_DEEP_SKIP_AREA_THRESH = 300.0

# 使用面积<300跳过逻辑的深度学习分类器类型
_DEEP_TYPES = ("0", "1", "2")


class ClassifierFilter:
    """惰性加载 DroneClassifier，对检测框进行敌我分类。

    - 深度学习分类器 (0/1/2): 面积 < 300 的框全部保留不做分类，>= 300 的仅保留 baji
    - decision_tree (3): 全部分类，仅保留 baji（敌方）
    """

    def __init__(
        self,
        model_path: str = "",
        conf_threshold: float = 0.0,
        classifier_type: str = "0",
    ) -> None:
        self._model_path = str(model_path) if model_path else ""
        self._conf_threshold = float(conf_threshold)
        self._classifier_type = str(classifier_type)
        self._classifier: Optional[DroneClassifier] = None
        self._load_error: Optional[str] = None

    # ------------------------------------------------------------------
    # 公开 API
    # ------------------------------------------------------------------

    @property
    def model_loaded(self) -> bool:
        return self._classifier is not None

    @property
    def classifier_type(self) -> str:
        return self._classifier_type

    def load(self) -> bool:
        """显式加载模型（也可通过 filter_detections 自动惰性加载）。"""
        if self._classifier is not None:
            return True
        try:
            model_path = self._model_path if self._model_path else None
            if model_path is not None and not os.path.isfile(model_path):
                self._load_error = "model file not found: %s" % model_path
                return False
            self._classifier = DroneClassifier(
                model_path=model_path,
                classifier_type=self._classifier_type,
            )
            self._load_error = None
            rospy = self._get_rospy()
            if rospy is not None:
                rospy.loginfo(
                    "[ClassifierFilter] classifier loaded: type=%s path=%s",
                    self._classifier_type,
                    self._model_path,
                )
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
        """对每个检测框裁剪后分类。

        深度学习模式 (0/1/2)：面积 < 300 的框全部保留不分类；
                              面积 >= 300 的框分类后仅保留 baji（敌方）。
        decision_tree 模式 (3)：全部分类，仅保留 baji。

        Args:
            bgr: BGR 图像 (H, W, 3)
            detections: 检测框列表

        Returns:
            (kept_detections, filtered_count)
            kept_detections: 保留的检测框（baji + 小框）
            filtered_count: 被过滤的数量
        """
        if not detections:
            return [], 0

        t0 = time.time()

        # 惰性加载
        if self._classifier is None:
            if not self.load():
                rospy = self._get_rospy()
                if rospy is not None:
                    rospy.logerr(
                        "[ClassifierFilter] %s — keeping all detections",
                        self._load_error,
                    )
                return list(detections), 0

        rospy = self._get_rospy()
        img_h, img_w = bgr.shape[:2]
        kept: List[Detection] = []
        filtered = 0
        small_kept = 0  # 深度学习模式下因面积小被直接保留的
        is_deep = self._classifier_type in _DEEP_TYPES

        for det in detections:
            area = (det.xmax - det.xmin) * (det.ymax - det.ymin)

            # ── 深度学习模式 (0/1/2)：小框全部保留，不做分类 ──
            if is_deep and area < _DEEP_SKIP_AREA_THRESH:
                kept.append(det)
                small_kept += 1
                continue

            crop = self._extract_crop(bgr, det, img_w, img_h)

            try:
                label, confidence = self._classifier.predict(crop)
            except Exception as exc:
                # 分类异常：保守保留
                if rospy is not None:
                    rospy.logdebug("[ClassifierFilter] predict failed: %s", exc)
                kept.append(det)
                continue

            if label == "baji":
                kept.append(det)  # 敌方，保留进入跟踪
            else:
                filtered += 1

        elapsed_ms = (time.time() - t0) * 1000.0
        if (filtered > 0 or small_kept > 0) and rospy is not None:
            try:
                rospy.loginfo_throttle(
                    1.0,
                    "[ClassifierFilter] type=%s: kept %d (small=%d baji=%d) filtered %d ours from %d dets (%.1f ms)",
                    self._classifier_type,
                    len(kept),
                    small_kept,
                    len(kept) - small_kept,
                    filtered,
                    len(detections),
                    elapsed_ms,
                )
            except Exception:
                pass

        return kept, filtered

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
        """按检测框精确裁剪，坐标 clamp 到图像范围内。"""
        xmin = max(0, min(int(det.xmin), img_w - 1))
        ymin = max(0, min(int(det.ymin), img_h - 1))
        xmax = max(xmin + 1, min(int(det.xmax), img_w))
        ymax = max(ymin + 1, min(int(det.ymax), img_h))
        return bgr[ymin:ymax, xmin:xmax]

    @staticmethod
    def _get_rospy():
        """安全获取 rospy 引用。"""
        try:
            import rospy  # noqa: F811
            return rospy
        except ImportError:
            return None
