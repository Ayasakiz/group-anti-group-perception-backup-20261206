#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线视频分类器效果验证脚本。

逐帧运行 YOLO + 敌我分类器，输出带颜色标注的结果视频：
  🟢 绿色框 = ours (己方，保留)
  🔴 红色框 = baji (敌方，被过滤)

用法:
    python test_video_classifier.py -i input.mp4 [-o output.mp4] [--conf 0.3] [--no-classifier]
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

# ── 将 yolov5 和 classifier 目录加入路径 ──────────────────────────────
_SCRIPT_DIR = Path(__file__).resolve().parent
_YOLO_DIR = Path("/home/ubuntu/catkin_ws/src/yolov5_ros/src/yolov5")
if str(_YOLO_DIR) not in sys.path:
    sys.path.insert(0, str(_YOLO_DIR))

from models.common import DetectMultiBackend
from utils.general import non_max_suppression, scale_coords
from utils.augmentations import letterbox
from utils.torch_utils import select_device

# classifier 模块
from predict import DroneClassifier


# ═══════════════════════════════════════════════════════════════════════
# 默认路径
# ═══════════════════════════════════════════════════════════════════════
DEFAULT_ENGINE = "/home/ubuntu/catkin_ws/src/yolov5_ros/yolov5s_best_5.5w.pt"
DEFAULT_DATA_YAML = "/home/ubuntu/catkin_ws/src/yolov5_ros/data.yaml"
DEFAULT_MODEL_PATH = None  # None 时 DroneClassifier 将根据 classifier_type 自动选择默认路径
DEFAULT_INPUT_VIDEO = "/home/ubuntu/catkin_ws/src/classifier/video_long_20260731_105444.mp4"


def load_yolo(engine_path: str, data_yaml: str, imgsz=(704, 1280)):
    """加载 YOLOv5 TensorRT 引擎"""
    device = select_device("0")
    model = DetectMultiBackend(engine_path, device=device, dnn=False, data=data_yaml, fp16=False)
    stride, names = model.stride, model.names
    model.warmup(imgsz=(1, 3, *imgsz))
    print(f"✅ YOLO 加载成功: {engine_path}")
    print(f"   类别: {names}, 推理尺寸: {imgsz}")
    return model, device, stride


def load_classifier(model_path: str, classifier_type: str = "0"):
    """加载敌我分类器"""
    clf = DroneClassifier(model_path=model_path, classifier_type=classifier_type, device="cuda:0")
    print(f"✅ 分类器加载成功 [{classifier_type}]: {model_path}")
    print(f"   标签: {clf._labels}")
    return clf


def process_video(
    input_path: str,
    output_path: str,
    model,
    device,
    stride,
    imgsz=(704, 1280),
    conf_thres: float = 0.3,
    iou_thres: float = 0.45,
    classifier=None,
    show_preview: bool = False,
):
    """逐帧处理视频并输出标注结果"""

    cap = cv2.VideoCapture(input_path)
    if not cap.isOpened():
        print(f"❌ 无法打开视频: {input_path}")
        return

    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    out = cv2.VideoWriter(output_path, fourcc, fps, (width, height))

    print(f"\n📹 输入: {input_path}")
    print(f"   分辨率: {width}x{height}, FPS: {fps:.1f}, 总帧: {total_frames}")
    print(f"🎬 输出: {output_path}")
    if classifier:
        print(f"🔍 分类器: 启用 (ours=保留, baji=过滤)")
    else:
        print(f"🔍 分类器: 禁用 (全部视为 ours)")
    print(f"{'='*60}")

    frame_idx = 0
    total_ours = 0
    total_baji = 0
    t_start = time.time()

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        frame_idx += 1
        orig_h, orig_w = frame.shape[:2]

        # ── YOLO 预处理 ──
        im = letterbox(frame, imgsz[::-1], stride=stride, auto=True)[0]  # letterbox 参数是 (w,h)
        im = im.transpose((2, 0, 1))[::-1]  # HWC→CHW, BGR→RGB
        im = np.ascontiguousarray(im)
        im = torch.from_numpy(im).to(device)
        im = im.float() / 255.0
        if len(im.shape) == 3:
            im = im.unsqueeze(0)

        # ── YOLO 推理 ──
        pred = model(im)
        pred = non_max_suppression(pred, conf_thres, iou_thres, max_det=100)

        # ── 处理检测结果 ──
        frame_ours = 0
        frame_baji = 0

        for det in pred:
            if det is None or len(det) == 0:
                continue

            det[:, :4] = scale_coords(im.shape[2:], det[:, :4], frame.shape).round()

            for *xyxy, conf, cls in det:
                x1, y1, x2, y2 = map(int, xyxy)
                x1 = max(0, x1)
                y1 = max(0, y1)
                x2 = min(orig_w, x2)
                y2 = min(orig_h, y2)

                if x2 <= x1 or y2 <= y1:
                    continue

                # ── 分类器判断 ──
                if classifier is not None:
                    crop = frame[y1:y2, x1:x2]
                    try:
                        label, clf_conf = classifier.predict(crop)
                    except Exception:
                        label = "ours"  # 异常时保守保留
                    if label == "ours":
                        color = (0, 255, 0)  # 绿色
                        text = f"ours {conf:.2f}"
                        frame_ours += 1
                    else:
                        color = (0, 0, 255)  # 红色
                        text = f"baji {conf:.2f}"
                        frame_baji += 1
                else:
                    color = (0, 255, 0)
                    text = f"uav {conf:.2f}"
                    frame_ours += 1

                # 画框
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                cv2.putText(frame, text, (x1, max(y1 - 5, 15)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        total_ours += frame_ours
        total_baji += frame_baji

        # ── 左上角统计 ──
        overlay = frame.copy()
        cv2.rectangle(overlay, (5, 5), (320, 75), (0, 0, 0), -1)
        frame = cv2.addWeighted(overlay, 0.5, frame, 0.5, 0)
        cv2.putText(frame, f"Frame: {frame_idx}/{total_frames}", (15, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.putText(frame, f"Ours (keep): {frame_ours}  |  Baji (filter): {frame_baji}",
                    (15, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

        # ── 写入输出 ──
        out.write(frame)

        if show_preview:
            cv2.imshow("Classifier Test", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

        # 进度
        if frame_idx % 30 == 0:
            elapsed = time.time() - t_start
            fps_proc = frame_idx / max(elapsed, 0.001)
            print(f"  进度: {frame_idx}/{total_frames}  |  {fps_proc:.1f} FPS  |  "
                  f"累计 ours={total_ours} baji={total_baji}")

    # ── 收尾 ──
    cap.release()
    out.release()
    if show_preview:
        cv2.destroyAllWindows()

    elapsed = time.time() - t_start
    print(f"\n{'='*60}")
    print(f"✅ 处理完成!")
    print(f"   总帧数: {frame_idx}")
    print(f"   总耗时: {elapsed:.1f}s  ({frame_idx/elapsed:.1f} FPS)")
    print(f"   己方 ours (保留):  {total_ours}")
    print(f"   敌方 baji (过滤): {total_baji}")
    if total_ours + total_baji > 0:
        print(f"   过滤比例: {total_baji/(total_ours+total_baji)*100:.1f}%")
    print(f"   输出视频: {output_path}")


def main():
    parser = argparse.ArgumentParser(description="离线视频分类器效果验证")
    parser.add_argument("-i", "--input",
                        default=DEFAULT_INPUT_VIDEO,
                        help=f"输入视频路径 (默认: {DEFAULT_INPUT_VIDEO})")
    parser.add_argument("-o", "--output",
                        default=None,
                        help="输出视频路径 (默认: <input>_classified.mp4)")
    parser.add_argument("--conf", type=float, default=0.3,
                        help="YOLO 置信度阈值 (默认: 0.3)")
    parser.add_argument("--no-classifier", action="store_true",
                        help="禁用分类器，所有检测框都视为己方 (用于对比)")
    parser.add_argument("--show", action="store_true",
                        help="实时预览 (需要 GUI)")
    parser.add_argument("--engine", default=DEFAULT_ENGINE,
                        help="YOLO TensorRT 引擎路径")
    parser.add_argument("--model", default=None,
                        help="分类器模型路径 (默认根据 classifier_type 自动选择)")
    parser.add_argument("--classifier-type", default="0",
                        choices=("0", "1", "2", "3", "4"),
                        help="分类器类型: 0=mobilenet, 1=noarcface_logits, 2=noarcface_embedding, 3=arcface_logits, 4=arcface_embedding (默认: 0)")
    args = parser.parse_args()

    input_path = args.input
    if not os.path.isfile(input_path):
        print(f"❌ 输入视频不存在: {input_path}")
        sys.exit(1)

    if args.output:
        output_path = args.output
    else:
        base = os.path.splitext(os.path.basename(input_path))[0]
        suffix = "_classified.mp4"
        output_path = os.path.join(str(_SCRIPT_DIR), base + suffix)

    # 加载模型
    model, device, stride = load_yolo(args.engine, DEFAULT_DATA_YAML)

    clf = None if args.no_classifier else load_classifier(args.model, args.classifier_type)

    # 处理
    process_video(
        input_path=input_path,
        output_path=output_path,
        model=model,
        device=device,
        stride=stride,
        conf_thres=args.conf,
        classifier=clf,
        show_preview=args.show,
    )


if __name__ == "__main__":
    main()
