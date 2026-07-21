"""
推理模块
支持单张图片、批量文件夹、单次调用的敌我分类预测。
"""

import sys
import os
import ctypes
import time
import pickle
import argparse
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

# 在 sklearn 触发前预加载 libgomp，避免 ARM64 TLS 分配错误
# 必须先加载系统 libgomp，再加载 sklearn 捆绑版本
_SYSTEM_LIBGOMP = "/usr/lib/aarch64-linux-gnu/libgomp.so.1"
_SKLEARN_LIBGOMP_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "..", "..", "..", "..",
    ".local", "lib", "python3.8", "site-packages", "scikit_learn.libs",
)
# 自动发现 sklearn 的 libgomp 文件名
_sklearn_libgomp_path = None
if os.path.isdir(_SKLEARN_LIBGOMP_DIR):
    for _f in sorted(os.listdir(_SKLEARN_LIBGOMP_DIR)):
        if "libgomp" in _f and _f.endswith(".so.1.0.0"):
            _sklearn_libgomp_path = os.path.join(_SKLEARN_LIBGOMP_DIR, _f)
            break

try:
    ctypes.CDLL(_SYSTEM_LIBGOMP, mode=ctypes.RTLD_GLOBAL)
    if _sklearn_libgomp_path:
        ctypes.CDLL(_sklearn_libgomp_path, mode=ctypes.RTLD_GLOBAL)
except Exception:
    pass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from features import extract_features, FEATURE_NAMES


MODEL_DIR = Path(__file__).resolve().parent / "models"
MODEL_PATH = MODEL_DIR / "drone_classifier_tree.pkl"


class DroneClassifier:
    """
    无人机敌我分类器。

    用法:
        clf = DroneClassifier()
        label, prob = clf.predict("path/to/drone_patch.jpg")
    """

    def __init__(self, model_path: Optional[str] = None):
        if model_path is None:
            model_path = str(MODEL_PATH)

        with open(model_path, "rb") as f:
            saved = pickle.load(f)

        self._tree = saved["classifier"]
        self._feature_names = saved.get("feature_names", FEATURE_NAMES)
        self._labels = saved.get("labels", ["baji", "ours"])
        self._label_names = {
            0: self._labels[0],  # baji = 敌方
            1: self._labels[1],  # ours = 我方
        }

    def predict(self, image, return_features: bool = False):
        """
        预测单张图片。

        Args:
            image: 图像路径(str) 或 numpy 数组 (H,W) / (H,W,3)
            return_features: 是否同时返回特征字典

        Returns:
            (label: str, confidence: float)  或  (label, confidence, features_dict)
        """
        if isinstance(image, str):
            img = cv2.imread(image)
            if img is None:
                raise FileNotFoundError(f"无法读取图片: {image}")
        elif isinstance(image, np.ndarray):
            img = image
        else:
            raise TypeError("image 必须是 str 路径 或 numpy 数组")

        feats = extract_features(img)
        vec = np.array([[feats[name] for name in self._feature_names]], dtype=np.float64)

        proba = self._tree.predict_proba(vec)[0]
        pred = int(np.argmax(proba))
        label = self._label_names[pred]
        confidence = float(proba[pred])

        if return_features:
            return label, confidence, feats
        return label, confidence

    def predict_batch(self, image_paths: "List[str]", verbose: bool = True):
        """
        批量预测。

        Args:
            image_paths: 图片路径列表
            verbose: 是否打印进度

        Returns:
            list of (path, label, confidence)
        """
        results = []
        total = len(image_paths)
        t0 = time.time()

        for i, p in enumerate(image_paths):
            try:
                label, conf = self.predict(p)
                results.append((p, label, conf))
            except Exception as e:
                results.append((p, "error", 0.0))
                if verbose:
                    print(f"  [WARN] {p}: {e}")

            if verbose and (i + 1) % 100 == 0:
                elapsed = time.time() - t0
                fps = (i + 1) / max(elapsed, 0.001)
                print(f"  进度: {i + 1}/{total}  ({fps:.0f} 张/s)...")

        elapsed = time.time() - t0
        avg_ms = (elapsed / max(total, 1)) * 1000
        if verbose:
            print(f"\n批量推理完成: {total} 张, 耗时 {elapsed:.2f}s, 平均 {avg_ms:.2f}ms/张")
        return results

    def print_summary(self, results: list):
        """打印批量预测汇总统计"""
        labels = [r[1] for r in results if r[1] != "error"]
        if not labels:
            print("没有有效预测结果。")
            return

        baji_count = labels.count("baji")
        ours_count = labels.count("ours")
        errors = len(results) - len(labels)

        print(f"\n{'='*40}")
        print(f"预测汇总:")
        print(f"  敌方(baji): {baji_count} ({baji_count/len(labels)*100:.1f}%)")
        print(f"  我方(ours): {ours_count} ({ours_count/len(labels)*100:.1f}%)")
        if errors:
            print(f"  错误/失败:  {errors}")
        print(f"{'='*40}")


def main():
    parser = argparse.ArgumentParser(description="无人机敌我分类推理")
    sub = parser.add_subparsers(dest="mode")

    # 单张预测
    p_single = sub.add_parser("single", help="单张图片预测")
    p_single.add_argument("path", help="图片路径")
    p_single.add_argument("--model", default=None, help="模型路径（默认使用 training 产物）")
    p_single.add_argument("--features", action="store_true", help="同时输出特征值")

    # 批量预测
    p_batch = sub.add_parser("batch", help="批量预测")
    p_batch.add_argument("dir", help="图片目录")
    p_batch.add_argument("--model", default=None, help="模型路径")
    p_batch.add_argument("--summary-only", action="store_true", help="只显示汇总统计")

    args = parser.parse_args()
    clf = DroneClassifier(args.model)

    if args.mode == "single":
        if args.features:
            label, conf, feats = clf.predict(args.path, return_features=True)
            print(f"\n图片: {args.path}")
            print(f"预测: {label}  置信度: {conf:.4f} ({conf*100:.2f}%)")
            print(f"\n特征值:")
            for k, v in feats.items():
                print(f"  {k:<22s} {v}")
        else:
            label, conf = clf.predict(args.path)
            print(f"\n图片: {args.path}")
            print(f"预测: {label}  置信度: {conf:.4f} ({conf*100:.2f}%)")

    elif args.mode == "batch":
        img_dir = Path(args.dir)
        if not img_dir.is_dir():
            print(f"[ERROR] 目录不存在: {args.dir}")
            sys.exit(1)

        jpg_files = sorted(img_dir.glob("*.jpg")) + sorted(img_dir.glob("*.png"))
        print(f"找到 {len(jpg_files)} 张图片")
        results = clf.predict_batch([str(f) for f in jpg_files])
        clf.print_summary(results)

        if not args.summary_only:
            print(f"\n详细结果 (前20张):")
            for path, label, conf in results[:20]:
                print(f"  {label:>5s} | {conf:.3f} | {Path(path).name}")

    else:
        parser.print_help()


if __name__ == "__main__":
    main()
