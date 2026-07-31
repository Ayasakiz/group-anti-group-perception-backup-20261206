"""
推理模块
支持单张图片、批量文件夹、单次调用的敌我分类预测。

支持四种后端（全数字类型）：
  0: mobilenet_v3_small (PyTorch)
  1: shufflenet_v2_x1_0 (PyTorch)
  2: efficientnet_lite0 (timm)
  3: decision_tree (纯 NumPy)
"""
import sys
import os
import time
import argparse
from pathlib import Path
from typing import Optional, List

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

MODEL_DIR = Path(__file__).resolve().parent / "models"
TREE_MODEL_PATH = MODEL_DIR / "drone_classifier_tree.npz"
MOBILENET_MODEL_PATH = MODEL_DIR.parent / "mobilenetv3_small_pure.pt"
SHUFFLENET_MODEL_PATH = MODEL_DIR.parent / "shufflenetv2_pure.pt"
EFFICIENTNET_MODEL_PATH = MODEL_DIR.parent / "efficientnet_lite0_pure.pt"

# ImageNet 归一化参数
_IMAGENET_MEAN = (0.485, 0.456, 0.406)
_IMAGENET_STD = (0.229, 0.224, 0.225)

# 导入特征提取（仅决策树使用）
from features import extract_features


# ---- 纯 NumPy 决策树推理 ----

class PureTreeClassifier:
    """纯 NumPy 决策树预测器，完全替代 sklearn.tree.DecisionTreeClassifier"""

    def __init__(self, feature, threshold, children_left, children_right, value):
        self._feature = feature
        self._threshold = threshold
        self._left = children_left
        self._right = children_right
        self._value = value

    def predict_proba(self, x: np.ndarray) -> np.ndarray:
        """单样本预测类别概率"""
        node = 0
        while self._feature[node] != -2:  # -2 表示叶子节点
            if x[0, self._feature[node]] <= self._threshold[node]:
                node = self._left[node]
            else:
                node = self._right[node]
        counts = self._value[node][0]
        return counts / counts.sum()


# ---- 通用深度学习分类器（MobileNetV3-Small / ShuffleNetV2 / EfficientNet-Lite0）----

class DeepClassifier:
    """通用 PyTorch 深度学习敌我分类器，惰性加载模型。

    支持架构:
        "0" -> mobilenet_v3_small (torchvision)
        "1" -> shufflenet_v2_x1_0 (torchvision)
        "2" -> tf_efficientnet_lite0 (timm)
    """

    _ARCH_MAP = {
        "0": "mobilenet_v3_small",
        "1": "shufflenet_v2_x1_0",
        "2": "tf_efficientnet_lite0",
    }

    def __init__(
        self,
        model_path: str,
        classifier_type: str,
        device: str = "cuda:0",
    ):
        try:
            import torch
        except ImportError:
            raise ImportError("Deep classifier requires PyTorch (torch).")

        arch = self._ARCH_MAP[classifier_type]

        ckpt = torch.load(model_path, map_location="cpu")
        self._class_to_idx = ckpt["class_to_idx"]  # {'baji': 0, 'ours': 1}
        self._idx_to_class = {v: k for k, v in self._class_to_idx.items()}
        self._labels = list(self._class_to_idx.keys())

        if arch == "tf_efficientnet_lite0":
            try:
                import timm
            except ImportError:
                raise ImportError(
                    "EfficientNet-Lite0 classifier requires timm. Install: pip install timm"
                )
            m = timm.create_model("tf_efficientnet_lite0", pretrained=False, num_classes=2)
        elif arch == "shufflenet_v2_x1_0":
            try:
                import torchvision
            except ImportError:
                raise ImportError("ShuffleNetV2 classifier requires torchvision.")
            m = torchvision.models.shufflenet_v2_x1_0(num_classes=2)
        elif arch == "mobilenet_v3_small":
            try:
                import torchvision
            except ImportError:
                raise ImportError("MobileNet classifier requires torchvision.")
            m = torchvision.models.mobilenet_v3_small(num_classes=2)
        else:
            raise ValueError(f"Unknown architecture: {arch}")

        m.load_state_dict(ckpt["model_state_dict"])
        m.to(device)
        m.eval()
        self._model = m
        self._device = device
        self._arch = arch

        from torchvision import transforms as T

        self._transform = T.Compose([
            T.ToPILImage(),
            T.Resize((64, 64)),
            T.ToTensor(),
            T.Normalize(mean=_IMAGENET_MEAN, std=_IMAGENET_STD),
        ])

    def predict(self, image):
        """
        预测单张 BGR 图片。

        Args:
            image: numpy 数组 (H,W,3) BGR 格式

        Returns:
            (label: str, confidence: float)
        """
        import torch
        import torch.nn.functional as F

        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        tensor = self._transform(rgb).unsqueeze(0).to(self._device)

        # Jetson PyTorch 2.1.0a0 存在间歇性 NaN 问题，重试一次
        for attempt in range(2):
            with torch.no_grad():
                logits = self._model(tensor)
            if not torch.isnan(logits).any():
                probs = F.softmax(logits, dim=1)
                pred_idx = int(torch.argmax(probs, dim=1).item())
                confidence = float(probs[0, pred_idx].item())
                label = self._idx_to_class[pred_idx]
                return label, confidence
            # NaN detected, re-normalize and retry
            rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            tensor = self._transform(rgb).unsqueeze(0).to(self._device)

        # 两次均失败，fallback 到等概率随机
        import random
        label = random.choice(self._labels)
        return label, 0.5


# ---- DroneClassifier 顶层封装 ----

class DroneClassifier:
    """
    无人机敌我分类器。

    用法:
        clf = DroneClassifier()                                   # 默认 mobilenet (0)
        clf = DroneClassifier(classifier_type="0")                # MobileNetV3-Small
        clf = DroneClassifier(classifier_type="1")                # ShuffleNetV2
        clf = DroneClassifier(classifier_type="2")                # EfficientNet-Lite0
        clf = DroneClassifier(classifier_type="3")                # 决策树
        label, conf = clf.predict("path/to/drone_patch.jpg")
    """

    VALID_TYPES = ("0", "1", "2", "3")

    _DEFAULT_PATHS = {
        "0": str(MOBILENET_MODEL_PATH),
        "1": str(SHUFFLENET_MODEL_PATH),
        "2": str(EFFICIENTNET_MODEL_PATH),
        "3": str(TREE_MODEL_PATH),
    }

    _TYPE_NAMES = {
        "0": "mobilenet_v3_small",
        "1": "shufflenet_v2_x1_0",
        "2": "efficientnet_lite0",
        "3": "decision_tree",
    }

    def __init__(
        self,
        model_path: Optional[str] = None,
        classifier_type: str = "0",
        device: str = "cuda:0",
    ):
        if classifier_type not in self.VALID_TYPES:
            raise ValueError(
                f"classifier_type must be one of {self.VALID_TYPES}, got '{classifier_type}'"
            )

        self._type = classifier_type

        if classifier_type in ("0", "1", "2"):
            # 深度学习分类器
            if model_path is None:
                model_path = self._DEFAULT_PATHS[classifier_type]
            self._backend = DeepClassifier(
                model_path=model_path,
                classifier_type=classifier_type,
                device=device,
            )
            self._label_names = {
                i: self._backend._labels[i]
                for i in range(len(self._backend._labels))
            }
            self._feature_names = []
            self._labels = list(self._backend._labels)
        else:
            # 决策树 (3)
            if model_path is None:
                model_path = str(TREE_MODEL_PATH)

            data = np.load(model_path, allow_pickle=True)

            self._backend = PureTreeClassifier(
                feature=data["feature"],
                threshold=data["threshold"],
                children_left=data["children_left"],
                children_right=data["children_right"],
                value=data["value"],
            )
            self._feature_names = data["feature_names"].tolist()
            self._labels = data["labels"].tolist()
            self._version = data.get("version", np.array(["unknown"]))

            self._label_names = {
                0: self._labels[0],
                1: self._labels[1],
            }

    @property
    def classifier_type(self) -> str:
        return self._type

    def predict(self, image, return_features: bool = False):
        """
        预测单张图片。

        Args:
            image: 图像路径(str) 或 numpy 数组 (H,W) / (H,W,3)
            return_features: 是否同时返回特征字典（仅决策树支持）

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

        if self._type in ("0", "1", "2"):
            label, confidence = self._backend.predict(img)
            if return_features:
                return label, confidence, {}
            return label, confidence

        # 决策树 (3)
        feats = extract_features(img)
        vec = np.array([[feats[name] for name in self._feature_names]], dtype=np.float64)

        proba = self._backend.predict_proba(vec)
        pred = int(np.argmax(proba))
        label = self._label_names[pred]
        confidence = float(proba[pred])

        if return_features:
            return label, confidence, feats
        return label, confidence

    def predict_batch(self, image_paths: List[str], verbose: bool = True):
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
    p_single.add_argument("--model", default=None, help="模型路径")
    p_single.add_argument(
        "--classifier-type", default="0",
        choices=("0", "1", "2", "3"),
        help="分类器类型: 0=mobilenet, 1=shufflenetv2, 2=efficientnet_lite0, 3=decision_tree (默认: 0)",
    )
    p_single.add_argument("--features", action="store_true", help="同时输出特征值")

    # 批量预测
    p_batch = sub.add_parser("batch", help="批量预测")
    p_batch.add_argument("dir", help="图片目录")
    p_batch.add_argument("--model", default=None, help="模型路径")
    p_batch.add_argument(
        "--classifier-type", default="0",
        choices=("0", "1", "2", "3"),
        help="分类器类型: 0=mobilenet, 1=shufflenetv2, 2=efficientnet_lite0, 3=decision_tree (默认: 0)",
    )
    p_batch.add_argument("--summary-only", action="store_true", help="只显示汇总统计")

    args = parser.parse_args()
    clf = DroneClassifier(
        model_path=args.model,
        classifier_type=getattr(args, "classifier_type", "0"),
    )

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
