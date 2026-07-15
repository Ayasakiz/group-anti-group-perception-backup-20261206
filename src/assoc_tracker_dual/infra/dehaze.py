"""Fast dark-channel-prior dehazing for UAV inference frames."""

from __future__ import annotations

import cv2
import numpy as np


def _guided_filter(
    guidance: np.ndarray,
    source: np.ndarray,
    radius: int,
    eps: float,
) -> np.ndarray:
    size = (2 * radius + 1, 2 * radius + 1)
    mean_i = cv2.boxFilter(guidance, cv2.CV_32F, size)
    mean_p = cv2.boxFilter(source, cv2.CV_32F, size)
    corr_i = cv2.boxFilter(guidance * guidance, cv2.CV_32F, size)
    corr_ip = cv2.boxFilter(guidance * source, cv2.CV_32F, size)
    var_i = corr_i - mean_i * mean_i
    cov_ip = corr_ip - mean_i * mean_p
    a = cov_ip / (var_i + eps)
    b = mean_p - a * mean_i
    mean_a = cv2.boxFilter(a, cv2.CV_32F, size)
    mean_b = cv2.boxFilter(b, cv2.CV_32F, size)
    return mean_a * guidance + mean_b


def dark_channel_dehaze(image_bgr: np.ndarray) -> np.ndarray:
    """Dehaze one BGR uint8 frame while preserving its shape."""
    if image_bgr is None or image_bgr.size == 0:
        raise ValueError("image_bgr must be a non-empty image")

    image = image_bgr.astype(np.float32) / 255.0
    height, width = image.shape[:2]
    scale = min(1.0, 640.0 / max(height, width))
    if scale < 1.0:
        small = cv2.resize(
            image,
            (max(2, int(round(width * scale))), max(2, int(round(height * scale)))),
            interpolation=cv2.INTER_AREA,
        )
    else:
        small = image

    dark = np.min(small, axis=2)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15))
    dark = cv2.erode(dark, kernel)

    flat_dark = dark.reshape(-1)
    flat_image = small.reshape(-1, 3)
    top_count = max(1, int(flat_dark.size * 0.001))
    top_indices = np.argpartition(flat_dark, -top_count)[-top_count:]
    atmospheric = flat_image[top_indices].mean(axis=0)
    atmospheric = np.maximum(atmospheric, 1e-3)

    normalized = small / atmospheric.reshape(1, 1, 3)
    transmission = 1.0 - 0.95 * cv2.erode(
        np.min(normalized, axis=2),
        kernel,
    )
    guidance = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    transmission = _guided_filter(guidance, transmission, radius=20, eps=1e-3)
    transmission = np.clip(transmission, 0.10, 1.0)

    if transmission.shape != (height, width):
        transmission = cv2.resize(
            transmission,
            (width, height),
            interpolation=cv2.INTER_LINEAR,
        )
    restored = (image - atmospheric.reshape(1, 1, 3)) / transmission[..., None]
    restored += atmospheric.reshape(1, 1, 3)
    return np.clip(restored * 255.0, 0, 255).astype(np.uint8)
