"""
特征提取模块
从无人机裁剪图中提取几何、强度、纹理三类手工特征。
所有特征均不依赖深度学习，CPU 单线程 < 1ms/张。
"""

import cv2
import numpy as np
from typing import Dict, Optional


# 特征名称列表，供下游模块统一使用
FEATURE_NAMES: "List[str]" = [
    # 几何特征
    "aspect_ratio",          # 宽高比
    "area",                  # 像素面积（前景 mask 像素数）
    "compactness",           # 紧凑度 P^2/(4πA)，圆=1，越大越不规则
    "solidity",              # 凸度 = 面积/凸包面积
    "extent",                # 扩展度 = 面积/最小外接矩形面积

    # 强度特征（灰度）
    "intensity_mean",        # 平均灰度
    "intensity_median",      # 中位数灰度
    "intensity_std",         # 灰度标准差
    "intensity_min",         # 最小灰度
    "intensity_max",         # 最大灰度

    # 暗/亮区域占比
    "dark_ratio_50",         # 灰度 < 50 的像素占比
    "dark_ratio_80",         # 灰度 < 80 的像素占比
    "mid_ratio",             # 灰度 80~180 的像素占比
    "bright_ratio",          # 灰度 > 180 的像素占比

    # 纹理特征
    "gradient_mean",         # 梯度均值
    "gradient_std",          # 梯度标准差

    # 形状特征
    "contour_complexity",    # 轮廓点数 / 面积（归一化复杂度）
    "elongation",            # 伸长率（通过 moments 计算）
]


def _extract_foreground_mask(gray: np.ndarray, method: str = "otsu") -> np.ndarray:
    """
    提取前景二值 mask。
    对红外/灰度无人机图像使用 OTSU 自适应阈值。
    """
    if method == "otsu":
        thresh_val, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        # 始终使用白色(255)作为前景
        if np.mean(mask) > 128:
            mask = cv2.bitwise_not(mask)
    else:
        # 简单阈值
        _, mask = cv2.threshold(gray, 100, 255, cv2.THRESH_BINARY)
    return mask


def extract_features(image: np.ndarray) -> Dict[str, float]:
    """
    从一张无人机裁剪图上提取所有手工特征。

    Args:
        image: BGR 或灰度图像 (H, W, 3) 或 (H, W)

    Returns:
        特征字典，key 与 FEATURE_NAMES 一致
    """
    # 统一转灰度
    if image.ndim == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    else:
        gray = image.copy()

    h, w = gray.shape
    features: Dict[str, float] = {}

    # ==================== 几何特征 ====================
    features["aspect_ratio"] = round(w / max(h, 1), 4)

    # 前景 mask
    mask = _extract_foreground_mask(gray)
    fg_area = int(np.sum(mask == 255))
    features["area"] = float(fg_area)

    # 如果前景太小或不存在，补安全默认值
    if fg_area < 4:
        features["compactness"] = 0.0
        features["solidity"] = 0.0
        features["extent"] = 0.0
    else:
        # 紧凑度: P^2 / (4 * pi * A)，单位圆 = 1
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            perimeter = cv2.arcLength(largest, True)
            if perimeter > 0:
                features["compactness"] = round(perimeter * perimeter / (4 * np.pi * max(fg_area, 1)), 4)
            else:
                features["compactness"] = 0.0

            # 凸度
            hull = cv2.convexHull(largest)
            hull_area = cv2.contourArea(hull)
            features["solidity"] = round(fg_area / max(hull_area, 1), 4)

            # 扩展度
            rect = cv2.minAreaRect(largest)
            rect_area = max(rect[1][0] * rect[1][1], 1)
            features["extent"] = round(fg_area / rect_area, 4)
        else:
            features["compactness"] = 0.0
            features["solidity"] = 0.0
            features["extent"] = 0.0

    # ==================== 强度特征 ====================
    fg_pixels = gray[mask == 255]
    if len(fg_pixels) < 4:
        fg_pixels = gray.flatten()

    features["intensity_mean"] = round(float(np.mean(fg_pixels)), 4)
    features["intensity_median"] = round(float(np.median(fg_pixels)), 4)
    features["intensity_std"] = round(float(np.std(fg_pixels)), 4)
    features["intensity_min"] = round(float(np.min(fg_pixels)), 4)
    features["intensity_max"] = round(float(np.max(fg_pixels)), 4)

    # ==================== 暗/亮区域占比 ====================
    total_pixels = float(gray.size)
    features["dark_ratio_50"] = round(np.sum(gray < 50) / total_pixels, 4)
    features["dark_ratio_80"] = round(np.sum(gray < 80) / total_pixels, 4)
    features["mid_ratio"] = round(np.sum((gray >= 80) & (gray <= 180)) / total_pixels, 4)
    features["bright_ratio"] = round(np.sum(gray > 180) / total_pixels, 4)

    # ==================== 纹理特征 ====================
    grad_x = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    grad_y = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    grad_mag = np.sqrt(grad_x ** 2 + grad_y ** 2)
    features["gradient_mean"] = round(float(np.mean(grad_mag)), 4)
    features["gradient_std"] = round(float(np.std(grad_mag)), 4)

    # ==================== 形状特征 ====================
    if fg_area >= 4:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            features["contour_complexity"] = round(len(largest) / max(fg_area, 1), 4)

            # 伸长率（通过二阶矩）
            moments = cv2.moments(largest)
            if moments["mu20"] + moments["mu02"] > 0:
                common = moments["mu20"] + moments["mu02"]
                unique = np.sqrt(4 * moments["mu11"] ** 2 + (moments["mu20"] - moments["mu02"]) ** 2)
                eig1 = (common + unique) / 2
                eig2 = (common - unique) / 2
                if eig1 > 0:
                    features["elongation"] = round(float(np.sqrt(eig1 / max(eig2, 1e-6))), 4)
                else:
                    features["elongation"] = 1.0
            else:
                features["elongation"] = 1.0
        else:
            features["contour_complexity"] = 0.0
            features["elongation"] = 1.0
    else:
        features["contour_complexity"] = 0.0
        features["elongation"] = 1.0

    return features


def extract_features_from_path(img_path: str, verbose: bool = False) -> Optional[Dict[str, float]]:
    """
    从路径读取图像并提取特征。

    Args:
        img_path: 图片路径
        verbose: 是否打印特征值

    Returns:
        特征字典，失败返回 None
    """
    img = cv2.imread(img_path)
    if img is None:
        print(f"[WARN] 无法读取: {img_path}")
        return None
    feats = extract_features(img)
    if verbose:
        print(f"\n--- {img_path}")
        for k, v in feats.items():
            print(f"  {k}: {v}")
    return feats


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1:
        for p in sys.argv[1:]:
            extract_features_from_path(p, verbose=True)
    else:
        print("用法: python features.py <image_path> [image_path...]")
