#!/usr/bin/env python3
"""
视频输入 + 手动框选初始化，无YOLO

功能：
- 从视频文件读取帧
- 首帧或按 'r' 键时，通过 cv2.selectROI 手动框选目标
- 使用 KCF/CSRT 跟踪器 + 卡尔曼滤波（与原有逻辑完全一致）
"""

import argparse
import os
import sys
import time
import cv2
import numpy as np


def sanitize_roi(box, size):
    """与 C++ sanitizeROI 逻辑一致"""
    x, y, w, h = box
    if x < 0:
        x = 0
    if y < 0:
        y = 0
    if x + w > size[0]:
        w = size[0] - x
    if y + h > size[1]:
        h = size[1] - y
    if w < 2:
        w = 2
    if h < 2:
        h = 2
    if x >= size[0] - 1:
        x = size[0] - 3
    if y >= size[1] - 1:
        y = size[1] - 3
    return (x, y, w, h)


def is_valid_box(box):
    """与 C++ isValidBox 逻辑一致"""
    x, y, w, h = box
    return w > 2 and h > 2 and x >= 0 and y >= 0


def parse_init_bbox(s):
    """解析 init_bbox 字符串 "x,y,w,h" """
    try:
        parts = s.split(",")
        if len(parts) != 4:
            return None
        x, y, w, h = float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])
        if w <= 2 or h <= 2:
            return None
        return (x, y, w, h)
    except (ValueError, IndexError):
        return None


class SingleTracker:
    """与 C++ SingleTracker 逻辑一致：卡尔曼滤波 + 跟踪器"""

    def __init__(self):
        self.box = (0, 0, 0, 0)
        self.tracker = None
        self.is_initialized = False
        self.missed_frames = 0
        self.confidence = 0.0
        self._init_kalman()

    def _init_kalman(self):
        """与 C++ initKalmanFilter 一致：8 状态，4 测量"""
        self.kf = cv2.KalmanFilter(8, 4, 0)
        self.kf.transitionMatrix = np.eye(8, dtype=np.float32)
        self.kf.measurementMatrix = np.zeros((4, 8), dtype=np.float32)
        self.kf.measurementMatrix[:4, :4] = np.eye(4, dtype=np.float32)
        self.kf.processNoiseCov = np.eye(8, dtype=np.float32) * 1e-2
        self.kf.measurementNoiseCov = np.eye(4, dtype=np.float32) * 1e-2
        self.kf.errorCovPost = np.eye(8, dtype=np.float32)
        self.kf_meas = np.zeros((4, 1), dtype=np.float32)

    def reset_kalman(self, init_box):
        """与 C++ resetKalman 一致"""
        x, y, w, h = init_box
        self.kf.statePost = np.array(
            [[x], [y], [w], [h], [0], [0], [0], [0]], dtype=np.float32
        )
        self.kf.transitionMatrix = np.eye(8, dtype=np.float32)

    def predict_kf(self, dt):
        """与 C++ predictKF 一致"""
        self.kf.transitionMatrix[0, 4] = dt
        self.kf.transitionMatrix[1, 5] = dt
        self.kf.transitionMatrix[2, 6] = dt
        self.kf.transitionMatrix[3, 7] = dt
        pred = self.kf.predict()
        return (pred[0, 0], pred[1, 0], pred[2, 0], pred[3, 0])

    def correct_kf(self, meas_box):
        """与 C++ correctKF 一致"""
        x, y, w, h = meas_box
        self.kf_meas[0, 0] = x
        self.kf_meas[1, 0] = y
        self.kf_meas[2, 0] = w
        self.kf_meas[3, 0] = h
        est = self.kf.correct(self.kf_meas)
        return (est[0, 0], est[1, 0], est[2, 0], est[3, 0])


def create_tracker(tracker_type):
    """创建 KCF 或 CSRT 跟踪器"""
    t = tracker_type.lower()
    if t == "kcf":
        return cv2.TrackerKCF_create()
    if t == "csrt":
        return cv2.TrackerCSRT_create()
    return cv2.TrackerCSRT_create()


def get_args():
    """从 rospy 或 argparse 获取参数。命令行有 -v/--video_path 时用 argparse（独立运行）"""
    if "--video_path" in sys.argv or "-v" in sys.argv:
        parser = argparse.ArgumentParser(description="Video Manual Track (KCF/CSRT + Kalman)")
        parser.add_argument("--video_path", "-v", required=True, help="视频文件路径")
        parser.add_argument("--init_bbox", "-b", default="", help='无 DISPLAY 时必填 "x,y,w,h"')
        parser.add_argument("--tracker_type", "-t", default="csrt", choices=["kcf", "csrt"])
        parser.add_argument("--use_kalman_filter", action="store_true", default=True, help="是否使用卡尔曼滤波位置")
        parser.add_argument("--no_kalman_filter", action="store_true", help="禁用卡尔曼滤波位置")
        parser.add_argument("--view_image", action="store_true", default=True)
        parser.add_argument("--no_view", action="store_true", help="禁用显示")
        parser.add_argument("--use_gray", action="store_true", default=True)
        parser.add_argument("--no_gray", action="store_true", help="使用彩色")
        parser.add_argument("--max_missed_frames", type=int, default=30)
        parser.add_argument("--processing_width", type=int, default=640)
        args = parser.parse_args()
        args.view_image = args.view_image and not args.no_view
        args.use_gray = args.use_gray and not args.no_gray
        args.use_kalman_filter = args.use_kalman_filter and not args.no_kalman_filter
        return args

    try:
        import rospy
        rospy.init_node("video_manual_track", anonymous=True)
        return type(
            "Args",
            (),
            {
                "video_path": rospy.get_param("~video_path", ""),
                "init_bbox": rospy.get_param("~init_bbox", ""),
                "tracker_type": rospy.get_param("~tracker_type", "csrt"),
                "use_kalman_filter": rospy.get_param("~use_kalman_filter", True),
                "view_image": rospy.get_param("~view_image", True),
                "use_gray": rospy.get_param("~use_gray", True),
                "max_missed_frames": rospy.get_param("~max_missed_frames", 30),
                "processing_width": rospy.get_param("~processing_width", 640),
            },
        )()
    except Exception:
        pass

    print("[ERROR] Use: python video_manual_track.py -v /path/to/video.mp4 [-b x,y,w,h]")
    print("Or run via: roslaunch kcf_csrt_track_dual video_manual_track.launch (need roscore)")
    sys.exit(1)


def run():
    args = get_args()

    view_image = args.view_image
    use_gray = args.use_gray

    # 无 DISPLAY 时自动禁用图形界面
    if not os.environ.get("DISPLAY"):
        view_image = False
        print("[WARN] No DISPLAY. Running headless. Use --init_bbox x,y,w,h")

    if not args.video_path:
        print("[ERROR] Please set --video_path")
        sys.exit(1)

    cap = cv2.VideoCapture(args.video_path)
    if not cap.isOpened():
        print(f"[ERROR] Failed to open video: {args.video_path}")
        sys.exit(1)

    single_tracker = SingleTracker()
    processing_frame_count = 0
    last_time = 0
    dt_default = 0.033

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        current_time = time.time()
        dt = (current_time - last_time) if last_time > 0 else dt_default
        last_time = current_time
        processing_frame_count += 1

        if frame is None or frame.size == 0:
            continue

        h, w = frame.shape[:2]
        scale_factor_x = 1.0
        scale_factor_y = 1.0
        if args.processing_width > 0 and w > args.processing_width:
            scale_factor_x = args.processing_width / w
            scale_factor_y = args.processing_width / h
            new_w = args.processing_width
            new_h = int(h * scale_factor_y)
            img_buffer = cv2.resize(frame, (new_w, new_h))
        else:
            img_buffer = frame.copy()

        if use_gray:
            tracker_frame = cv2.cvtColor(img_buffer, cv2.COLOR_BGR2GRAY)
        else:
            tracker_frame = img_buffer.copy()

        tracker_size = (tracker_frame.shape[1], tracker_frame.shape[0])

        # --- 需要手动初始化 ---
        if not single_tracker.is_initialized:
            init_box = None
            if args.init_bbox:
                init_box = parse_init_bbox(args.init_bbox)
            if init_box is None and os.environ.get("DISPLAY"):
                roi = cv2.selectROI(
                    "Select Target (then press Enter/Space)", frame, False, False
                )
                if roi[2] >= 2 and roi[3] >= 2:
                    init_box = tuple(roi)

            if init_box:
                x, y, w, h = init_box
                init_box = (
                    x * scale_factor_x,
                    y * scale_factor_y,
                    w * scale_factor_x,
                    h * scale_factor_y,
                )
                init_box = sanitize_roi(init_box, tracker_size)

                if is_valid_box(init_box):
                    single_tracker.box = init_box
                    single_tracker.tracker = create_tracker(args.tracker_type)
                    x, y, w, h = init_box
                    roi_int = (int(x), int(y), int(w), int(h))
                    single_tracker.tracker.init(tracker_frame, roi_int)
                    single_tracker.reset_kalman(init_box)
                    single_tracker.is_initialized = True
                    single_tracker.missed_frames = 0
                    print("Manual init success. Tracking started.")
            else:
                if not os.environ.get("DISPLAY"):
                    if processing_frame_count % 150 == 1:
                        print(
                            f"[ERROR] No DISPLAY. Set --init_bbox x,y,w,h (frame size {w}x{h})"
                        )
                else:
                    print("Invalid selection, please try again.")
            continue

        # --- 常规跟踪 ---
        tracker_ok = False
        pred_box = single_tracker.predict_kf(dt)
        roi = single_tracker.box
        x, y, w, h = roi
        roi_int = (int(x), int(y), int(w), int(h))

        update_success = False
        if is_valid_box(roi) and tracker_frame.size > 0:
            try:
                update_success, roi_int = single_tracker.tracker.update(tracker_frame)
                roi = (roi_int[0], roi_int[1], roi_int[2], roi_int[3])
            except cv2.error:
                pass

        if update_success:
            kf_corrected = single_tracker.correct_kf(roi)
            if args.use_kalman_filter:
                single_tracker.box = kf_corrected
            else:
                single_tracker.box = roi
            single_tracker.box = sanitize_roi(single_tracker.box, tracker_size)
            single_tracker.missed_frames = 0
            tracker_ok = True
        else:
            if args.use_kalman_filter:
                single_tracker.box = sanitize_roi(pred_box, tracker_size)
            single_tracker.missed_frames += 1

        if single_tracker.missed_frames > args.max_missed_frames:
            print("Target lost. Press 'r' to re-select, or 'q' to quit.")
            single_tracker.is_initialized = False

        # --- 可视化 ---
        visual_img = frame.copy()
        if single_tracker.is_initialized and tracker_ok:
            x, y, w, h = single_tracker.box
            orig_box = (
                int(x / scale_factor_x),
                int(y / scale_factor_y),
                int(w / scale_factor_x),
                int(h / scale_factor_y),
            )
            cv2.rectangle(visual_img, orig_box, (0, 255, 0), 3)
            cv2.putText(
                visual_img,
                "Tracking",
                (orig_box[0], orig_box[1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
            )

        if view_image and visual_img.size > 0:
            cv2.namedWindow("Video Manual Track", cv2.WINDOW_NORMAL)
            cv2.imshow("Video Manual Track", visual_img)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == ord("Q"):
                break
            if key == ord("r") or key == ord("R"):
                single_tracker.is_initialized = False
                cv2.destroyWindow("Video Manual Track")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    run()
