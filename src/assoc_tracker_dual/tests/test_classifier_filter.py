#!/usr/bin/env python3
"""简单验证 classifier_filter 模块的功能（不需要 ROS 环境）。"""

from __future__ import annotations

import os
import sys

import numpy as np

# ── 路径设置 ──
_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
_MUL_TRACK_SCRIPTS = os.path.join(os.path.dirname(_TESTS_DIR), "scripts")
_SRC_DIR = os.path.dirname(os.path.dirname(_MUL_TRACK_SCRIPTS))
_ASSOC_SCRIPTS = os.path.join(_SRC_DIR, "assoc_tracker_dual", "scripts")
for _p in (_MUL_TRACK_SCRIPTS, _ASSOC_SCRIPTS):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from assoc_tracker_core import Detection
from classifier_filter import ClassifierFilter


def _make_detection(xmin, ymin, xmax, ymax):
    return Detection(xmin=xmin, ymin=ymin, xmax=xmax, ymax=ymax, confidence=0.8, cls=0)


def test_model_loads():
    """验证模型能正常加载"""
    cf = ClassifierFilter()
    ok = cf.load()
    if not ok:
        print("  [FAIL] 模型加载失败: %s" % cf._load_error)
    assert ok, "模型应能正常加载，错误: %s" % (cf._load_error,)
    assert cf.model_loaded is True
    print("  [OK] 模型加载成功")
    return cf


def test_empty_detections(cf):
    """空检测列表应返回空"""
    bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    ours, filtered = cf.filter_detections(bgr, [])
    assert ours == []
    assert filtered == 0
    print("  [OK] 空检测列表正确处理")


def test_all_baji_filtered(cf):
    """生成一些随机 crop 分类，验证过滤功能运行不崩溃"""
    bgr = np.random.randint(0, 255, (480, 640, 3), dtype=np.uint8)
    detections = [
        _make_detection(100, 80, 200, 180),
        _make_detection(300, 50, 400, 150),
        _make_detection(50, 300, 150, 400),
    ]
    ours, filtered = cf.filter_detections(bgr, detections)
    total_after = len(ours) + filtered
    assert total_after == len(detections), (
        "总检测数应保持不变 (%d -> %d)" % (len(detections), total_after)
    )
    print(
        "  [OK] 分类完成: %d detections -> %d ours + %d filtered"
        % (len(detections), len(ours), filtered)
    )


def test_crop_at_boundary(cf):
    """边界裁剪不应崩溃（坐标 clamp）"""
    bgr = np.zeros((100, 100, 3), dtype=np.uint8)
    detections = [
        _make_detection(-10, -5, 50, 50),   # 负坐标
        _make_detection(80, 80, 120, 120),   # 超出边界
        _make_detection(0, 0, 1, 1),          # 极小框 (1x1)
        _make_detection(0, 0, 2, 2),          # 2x2 框
        _make_detection(40, 30, 60, 70),      # 正常框
    ]
    ours, filtered = cf.filter_detections(bgr, detections)
    total_after = len(ours) + filtered
    assert total_after == len(detections), (
        "边界情况总检测数应保持不变 (%d -> %d)" % (len(detections), total_after)
    )
    print(
        "  [OK] 边界裁剪: %d detections -> %d ours + %d filtered"
        % (len(detections), len(ours), filtered)
    )


def test_nonexistent_model():
    """不存在的模型路径应触发 fallback（保留全部检测）"""
    cf = ClassifierFilter(model_path="/tmp/nonexistent_model_12345.pkl")
    bgr = np.random.randint(0, 255, (100, 100, 3), dtype=np.uint8)
    detections = [_make_detection(10, 10, 50, 50)]
    ours, filtered = cf.filter_detections(bgr, detections)
    assert len(ours) == len(detections), (
        "模型加载失败时应保留全部检测"
    )
    assert filtered == 0
    print("  [OK] 模型不存在时保留全部检测")


def main():
    print("=" * 50)
    print("ClassifierFilter 功能测试")
    print("=" * 50)

    cf = test_model_loads()
    test_empty_detections(cf)
    test_all_baji_filtered(cf)
    test_crop_at_boundary(cf)
    test_nonexistent_model()

    print("\n" + "=" * 50)
    print("所有测试通过!")
    print("=" * 50)


if __name__ == "__main__":
    main()
