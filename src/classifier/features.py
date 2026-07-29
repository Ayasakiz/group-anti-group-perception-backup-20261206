"""
纯几何特征模块
使用 8 个特征进行分类:
  - 几何: aspect_ratio, compactness, solidity, extent, elongation, contour_complexity
  - 纹理: gradient_mean, gradient_std (Sobel梯度, 对亮度平移不变)
  - 排除 area 以及所有 intensity_* dark_ratio_* bright_ratio mid_ratio
"""
import cv2
import numpy as np
from typing import Dict, List

# 8个纯几何+纹理特征
GEO_FEATURE_NAMES: List[str] = [
    "aspect_ratio",          # crop 宽/高
    "compactness",           # Canny轮廓紧凑度 P^2/(4piA)
    "solidity",              # Canny轮廓凸度
    "extent",                # Canny轮廓扩展度
    "elongation",            # Canny轮廓伸长率(二阶矩)
    "contour_complexity",    # Canny轮廓复杂度
    "gradient_mean",         # Sobel梯度均值 (亮度平移不变)
    "gradient_std",          # Sobel梯度标准差 (亮度平移不变)
]


def extract_features(image: np.ndarray) -> Dict[str, float]:
    if image.ndim == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    else:
        gray = image.copy()

    h, w = gray.shape
    features: Dict[str, float] = {}

    # ---- crop 尺寸 ---
    features["aspect_ratio"] = round(w / max(h, 1), 4)

    # ---- Canny 边缘 + 轮廓几何 ---
    edges = cv2.Canny(gray, 50, 150)
    contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)

    defaults = {"compactness": 0.0, "solidity": 0.0, "extent": 0.0,
                "elongation": 1.0, "contour_complexity": 0.0}

    if contours and len(contours) > 0:
        largest = max(contours, key=cv2.contourArea)
        cnt_area = cv2.contourArea(largest)
        perimeter = cv2.arcLength(largest, True)

        if cnt_area >= 4 and perimeter > 0:
            features["compactness"] = round(
                perimeter ** 2 / (4 * np.pi * max(cnt_area, 1)), 4)

            hull = cv2.convexHull(largest)
            hull_area = cv2.contourArea(hull)
            features["solidity"] = round(cnt_area / max(hull_area, 1), 4)

            rect = cv2.minAreaRect(largest)
            rect_area = max(rect[1][0] * rect[1][1], 1)
            features["extent"] = round(cnt_area / rect_area, 4)

            features["contour_complexity"] = round(
                len(largest) / max(cnt_area, 1), 4)

            moments = cv2.moments(largest)
            if moments["mu20"] + moments["mu02"] > 0:
                common = moments["mu20"] + moments["mu02"]
                unique_val = np.sqrt(
                    4 * moments["mu11"] ** 2 +
                    (moments["mu20"] - moments["mu02"]) ** 2)
                eig1 = (common + unique_val) / 2
                eig2 = (common - unique_val) / 2
                features["elongation"] = round(
                    float(np.sqrt(eig1 / max(eig2, 1e-6))), 4) if eig1 > 0 else 1.0
            else:
                features["elongation"] = 1.0
        else:
            for k, v in defaults.items():
                features[k] = v
    else:
        for k, v in defaults.items():
            features[k] = v

    # ---- 纹理 (Sobel, 对平移不变) ----
    grad_x = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    grad_y = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    grad_mag = np.sqrt(grad_x ** 2 + grad_y ** 2)
    features["gradient_mean"] = round(float(np.mean(grad_mag)), 4)
    features["gradient_std"] = round(float(np.std(grad_mag)), 4)

    return features
