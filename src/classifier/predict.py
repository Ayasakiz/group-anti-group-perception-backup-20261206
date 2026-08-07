# -*- coding: utf-8 -*-
"""
推理模块
支持五种敌我分类预测方式：

  0: mobilenet_v3_small (PyTorch, 纯分类)
  1: noarcface_logits (无ArcFace训练, 分类头直接推理, logits.argmax())
  2: noarcface_embedding (无ArcFace训练, 嵌入头 + 余弦相似度阈值推理, threshold=0.84)
  3: arcface_logits (带ArcFace训练, 分类头直接推理, logits.argmax())
  4: arcface_embedding (带ArcFace训练, 嵌入头 + 余弦相似度阈值推理, threshold=0.84)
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

_MODEL_DIR = Path(__file__).resolve().parent
_BEST_DIR = _MODEL_DIR / "export_best_models"
MOBILENET_MODEL_PATH = _MODEL_DIR / "mobilenetv3_small_pure.pt"
# 类型 1/2: 无 ArcFace 训练
NOARCFACE_ARGMAX_MODEL_PATH = _BEST_DIR / "grid_search_argmax_best" / "model_pure.pt"
NOARCFACE_SIM_MODEL_PATH = _BEST_DIR / "grid_search_sim_best" / "model_pure.pt"
NOARCFACE_CENTER_PATH = _BEST_DIR / "grid_search_sim_best" / "interceptor_center.pt"
# 类型 3/4: 带 ArcFace 训练
ARCFACE_ARGMAX_MODEL_PATH = _BEST_DIR / "grid_search_arcface_argmax_best" / "model_pure.pt"
ARCFACE_SIM_MODEL_PATH = _BEST_DIR / "grid_search_arcface_sim_best" / "model_pure.pt"
ARCFACE_SIM_CENTER_PATH = _BEST_DIR / "grid_search_arcface_sim_best" / "interceptor_center.pt"

# ImageNet 归一化参数
_IMAGENET_MEAN = (0.485, 0.456, 0.406)
_IMAGENET_STD = (0.229, 0.224, 0.225)


# ---- MobileNetV3-Small 纯分类器 ----

class DeepClassifier:
    """MobileNetV3-Small 纯分类器（类型 0）。"""

    def __init__(
        self,
        model_path: str,
        device: str = "cuda:0",
    ):
        try:
            import torch
            import torchvision
        except ImportError:
            raise ImportError("Deep classifier requires PyTorch and torchvision.")

        ckpt = torch.load(model_path, map_location="cpu")
        self._class_to_idx = ckpt["class_to_idx"]  # {'baji': 0, 'ours': 1}
        self._idx_to_class = {v: k for k, v in self._class_to_idx.items()}
        self._labels = list(self._class_to_idx.keys())

        m = torchvision.models.mobilenet_v3_small(num_classes=2)
        m.load_state_dict(ckpt["model_state_dict"])
        m.to(device)
        m.eval()
        self._model = m
        self._device = device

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

        Returns:
            (label: str, confidence: float)
        """
        import torch
        import torch.nn.functional as F

        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        tensor = self._transform(rgb).unsqueeze(0).to(self._device)

        # Jetson PyTorch NaN 重试
        for attempt in range(2):
            with torch.no_grad():
                logits = self._model(tensor)
            if not torch.isnan(logits).any():
                probs = F.softmax(logits, dim=1)
                pred_idx = int(torch.argmax(probs, dim=1).item())
                confidence = float(probs[0, pred_idx].item())
                label = self._idx_to_class[pred_idx]
                return label, confidence
            rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            tensor = self._transform(rgb).unsqueeze(0).to(self._device)

        import random
        label = random.choice(self._labels)
        return label, 0.5


# ---- 度量学习分类器（MobileNetV3-Small + Embedding + FC）----

class MetricClassifier:
    """度量学习分类器（支持带/不带 ArcFace 训练），支持两种推理模式。

    mode="logits" (类型1/3):
        走模型的分类头 fc，logits.argmax() 直接输出类别。

    mode="embedding" (类型2/4):
        走模型的嵌入头 embedding，提取归一化特征向量，
        计算与 ours_center 的余弦相似度，sim >= threshold 判定为 ours，否则为 baji。
    """

    _EMBEDDING_SIM_THRESHOLD = 0.84       # noarcface_embedding (类型2)
    _ARCFACE_SIM_THRESHOLD = 0.9242       # arcface_embedding (类型4)

    def __init__(
        self,
        model_path: str,
        center_path: str,
        mode: str,
        device: str = "cuda:0",
        use_arcface: bool = False,
    ):
        try:
            import torch
            import torch.nn as nn
            import torchvision
        except ImportError:
            raise ImportError("Metric classifier requires PyTorch and torchvision.")

        if mode not in ("logits", "embedding"):
            raise ValueError(f"MetricClassifier mode must be 'logits' or 'embedding', got '{mode}'")

        self._mode = mode
        self._threshold = self._ARCFACE_SIM_THRESHOLD if use_arcface else self._EMBEDDING_SIM_THRESHOLD

        # 加载 checkpoint
        ckpt = torch.load(model_path, map_location="cpu")
        self._class_to_idx = ckpt["class_to_idx"]  # {'baji': 0, 'ours': 1}
        self._idx_to_class = {v: k for k, v in self._class_to_idx.items()}
        self._labels = list(self._class_to_idx.keys())

        # 构建模型：MobileNetV3-Small backbone + embedding head + fc
        backbone = torchvision.models.mobilenet_v3_small()
        self._features = backbone.features  # 输出 576 通道

        # embedding: Linear(576→256) + Hardswish + Dropout + Linear(256→128)
        self._embedding = nn.Sequential(
            nn.Linear(576, 256),
            nn.Hardswish(),
            nn.Dropout(p=0.2),
            nn.Linear(256, 128),
        )
        # fc 分类头: Linear(128→2)
        self._fc = nn.Linear(128, 2, bias=False)

        # 加载权重
        state = ckpt["model_state_dict"]
        self._features.load_state_dict(
            {k[len("features."):]: v for k, v in state.items() if k.startswith("features.")}
        )
        self._embedding.load_state_dict(
            {k[len("embedding."):]: v for k, v in state.items() if k.startswith("embedding.")}
        )
        self._fc.load_state_dict(
            {k[len("fc."):]: v for k, v in state.items() if k.startswith("fc.")}
        )

        self._features.to(device)
        self._embedding.to(device)
        self._fc.to(device)
        self._features.eval()
        self._embedding.eval()
        self._fc.eval()
        self._device = device

        # 加载 ours 中心向量（仅 embedding 模式使用）
        if mode == "embedding":
            center_data = torch.load(center_path, map_location="cpu")
            center = center_data["interceptor_center"]  # (1, 128)
            if center.dim() == 1:
                center = center.unsqueeze(0)
            self._ours_center = nn.functional.normalize(center, p=2, dim=1).to(device)
        else:
            self._ours_center = None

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

        mode="logits":  返回 (label, confidence)，confidence 为 softmax 概率
        mode="embedding": 返回 (label, similarity)，similarity 为与 ours_center 的余弦相似度
        """
        import torch
        import torch.nn.functional as F

        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        tensor = self._transform(rgb).unsqueeze(0).to(self._device)

        # Jetson PyTorch NaN 重试
        for attempt in range(2):
            with torch.no_grad():
                feat_map = self._features(tensor)
                # 全局平均池化
                pooled = F.adaptive_avg_pool2d(feat_map, (1, 1)).view(feat_map.size(0), -1)
                embedding = self._embedding(pooled)
                norm_embedding = F.normalize(embedding, p=2, dim=1)

                if self._mode == "logits":
                    logits = self._fc(norm_embedding)
                else:
                    # embedding 模式：直接算余弦相似度
                    logits = self._fc(norm_embedding)  # 仅用于 NaN 检测
                    sim = F.cosine_similarity(norm_embedding, self._ours_center, dim=1)

            if not torch.isnan(norm_embedding).any():
                if self._mode == "logits":
                    logits = self._fc(norm_embedding)
                    probs = F.softmax(logits, dim=1)
                    pred_idx = int(torch.argmax(probs, dim=1).item())
                    confidence = float(probs[0, pred_idx].item())
                    label = self._idx_to_class[pred_idx]
                else:
                    sim_val = float(sim.item())
                    if sim_val >= self._threshold:
                        label = "ours"
                    else:
                        label = "baji"
                    confidence = sim_val
                return label, confidence

            # NaN detected, retry
            rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            tensor = self._transform(rgb).unsqueeze(0).to(self._device)

        # 两次均失败，fallback
        import random
        label = random.choice(self._labels)
        return label, 0.5


# ---- DroneClassifier 顶层封装 ----

class DroneClassifier:
    """
    无人机敌我分类器。

    用法:
        clf = DroneClassifier(classifier_type="0")    # MobileNetV3-Small 纯分类
        clf = DroneClassifier(classifier_type="1")    # NoArcFace 分类头 (logits)
        clf = DroneClassifier(classifier_type="2")    # NoArcFace 嵌入头+阈值
        clf = DroneClassifier(classifier_type="3")    # ArcFace 分类头 (logits)
        clf = DroneClassifier(classifier_type="4")    # ArcFace 嵌入头+阈值
        label, conf = clf.predict("path/to/drone_patch.jpg")
    """

    VALID_TYPES = ("0", "1", "2", "3", "4")

    _DEFAULT_PATHS = {
        "0": str(MOBILENET_MODEL_PATH),
        "1": str(NOARCFACE_ARGMAX_MODEL_PATH),
        "2": str(NOARCFACE_SIM_MODEL_PATH),
        "3": str(ARCFACE_ARGMAX_MODEL_PATH),
        "4": str(ARCFACE_SIM_MODEL_PATH),
    }

    _DEFAULT_CENTERS = {
        "2": str(NOARCFACE_CENTER_PATH),
        "4": str(ARCFACE_SIM_CENTER_PATH),
    }

    _TYPE_NAMES = {
        "0": "mobilenet_v3_small",
        "1": "noarcface_logits",
        "2": "noarcface_embedding",
        "3": "arcface_logits",
        "4": "arcface_embedding",
    }

    def __init__(
        self,
        model_path: Optional[str] = None,
        classifier_type: str = "0",
        device: str = "cuda:0",
        center_path: Optional[str] = None,
    ):
        if classifier_type not in self.VALID_TYPES:
            raise ValueError(
                f"classifier_type must be one of {self.VALID_TYPES}, got '{classifier_type}'"
            )

        self._type = classifier_type

        if classifier_type == "0":
            # MobileNetV3-Small 纯分类器
            if model_path is None:
                model_path = self._DEFAULT_PATHS[classifier_type]
            self._backend = DeepClassifier(
                model_path=model_path,
                device=device,
            )
        else:
            # 度量学习分类器 (1/2/3/4)
            mode = "logits" if classifier_type in ("1", "3") else "embedding"
            if model_path is None:
                model_path = self._DEFAULT_PATHS[classifier_type]
            if center_path is None:
                center_path = self._DEFAULT_CENTERS.get(
                    classifier_type,
                    str(NOARCFACE_CENTER_PATH),
                )
            self._backend = MetricClassifier(
                model_path=model_path,
                center_path=center_path,
                mode=mode,
                device=device,
                use_arcface=(classifier_type in ("3", "4")),
            )

        self._label_names = {
            i: self._backend._labels[i]
            for i in range(len(self._backend._labels))
        }
        self._feature_names = []
        self._labels = list(self._backend._labels)

    @property
    def classifier_type(self) -> str:
        return self._type

    def predict(self, image, return_features: bool = False):
        """
        预测单张图片。

        Args:
            image: 图像路径(str) 或 numpy 数组 (H,W) / (H,W,3)
            return_features: 是否同时返回特征字典（始终返回空字典）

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

        label, confidence = self._backend.predict(img)
        if return_features:
            return label, confidence, {}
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
        choices=("0", "1", "2", "3", "4"),
        help="分类器类型: 0=mobilenet, 1=noarcface_logits, 2=noarcface_embedding, 3=arcface_logits, 4=arcface_embedding (默认: 0)",
    )
    p_single.add_argument("--features", action="store_true", help="同时输出特征值")

    # 批量预测
    p_batch = sub.add_parser("batch", help="批量预测")
    p_batch.add_argument("dir", help="图片目录")
    p_batch.add_argument("--model", default=None, help="模型路径")
    p_batch.add_argument(
        "--classifier-type", default="0",
        choices=("0", "1", "2", "3", "4"),
        help="分类器类型: 0=mobilenet, 1=noarcface_logits, 2=noarcface_embedding, 3=arcface_logits, 4=arcface_embedding (默认: 0)",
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
