# video_predict_stage1.py
"""
YOLOv5 视频预测（FPV 稳定版 · Stage 1 · Raw Conf Mode）

修改点：
- 强制显示当前帧的真实置信度（Raw Confidence）
- 区分“真实检测”和“补帧预测”
"""

import argparse
import cv2
import torch
import numpy as np
from pathlib import Path
import sys
from collections import deque
from tqdm import tqdm

# ---------------- 项目路径 ---------------- #
FILE = Path(__file__).resolve()
ROOT = FILE.parent
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))

from models.experimental import attempt_load
from utils.general import check_img_size, non_max_suppression, set_logging, colorstr
from utils.plots import plot_one_box
from utils.torch_utils import select_device


# ---------------- utils ---------------- #
def box_iou(box1, box2):
    xA = max(box1[0], box2[0])
    yA = max(box1[1], box2[1])
    xB = min(box1[2], box2[2])
    yB = min(box1[3], box2[3])
    inter = max(0, xB - xA) * max(0, yB - yA)
    area1 = (box1[2] - box1[0]) * (box1[3] - box1[1])
    area2 = (box2[2] - box2[0]) * (box2[3] - box2[1])
    return inter / (area1 + area2 - inter + 1e-6)


def center_dist(box1, box2):
    cx1 = (box1[0] + box1[2]) / 2
    cy1 = (box1[1] + box1[3]) / 2
    cx2 = (box2[0] + box2[2]) / 2
    cy2 = (box2[1] + box2[3]) / 2
    return ((cx1 - cx2) ** 2 + (cy1 - cy2) ** 2) ** 0.5


# ---------------- Predictor ---------------- #
class VideoPredictor:
    def __init__(self, weights, imgsz, conf_thres, iou_thres,
                 conf_win, conf_avg_thres, iou_track, device):

        set_logging()
        self.device = select_device(device)
        self.half = self.device.type != 'cpu'

        print(f"{colorstr('Loading model:')} {weights}")
        self.model = attempt_load(weights, map_location=self.device)
        self.stride = int(self.model.stride.max())

        self.imgsz = int(check_img_size(imgsz, s=self.stride))
        self.names = self.model.module.names if hasattr(self.model, 'module') else self.model.names

        if self.half:
            self.model.half()

        if self.device.type != 'cpu':
            self.model(torch.zeros(1, 3, self.stride * 20, self.stride * 20)
                       .to(self.device)
                       .type_as(next(self.model.parameters())))

        # ---------- parameters ---------- #
        self.conf_thres = conf_thres
        self.iou_thres = iou_thres

        self.conf_win = conf_win
        self.conf_avg_thres = conf_avg_thres

        self.iou_track = iou_track
        self.max_center_dist = 120        
        self.max_tracks_per_class = 2     

        self.decay = 0.8
        self.max_miss = conf_win * 2
        self.warmup = conf_win

        self.tracks = []

        print(colorstr('Tracking params:'))
        print(f'  IoU track: {self.iou_track}')
        print(f'  Max center dist: {self.max_center_dist}')
        print(f'  Max tracks/class: {self.max_tracks_per_class}')

    # ---------- preprocess ---------- #
    def preprocess(self, img0):
        h0, w0 = img0.shape[:2]
        target_w = self.imgsz
        r = 1.0
        if w0 != target_w:
            r = target_w / w0
            img0 = cv2.resize(img0, (target_w, int(round(h0 * r))))

        img = img0
        h, w = img.shape[:2]
        pad_h = (self.stride - h % self.stride) % self.stride
        pad_w = (self.stride - w % self.stride) % self.stride
        dh, dw = pad_h / 2, pad_w / 2

        img = cv2.copyMakeBorder(
            img,
            int(round(dh - 0.1)), int(round(dh + 0.1)),
            int(round(dw - 0.1)), int(round(dw + 0.1)),
            cv2.BORDER_CONSTANT, value=(114, 114, 114)
        )

        img = img[:, :, ::-1].transpose(2, 0, 1)
        img = torch.from_numpy(np.ascontiguousarray(img)).to(self.device)
        img = img.half() if self.half else img.float()
        img /= 255.0

        return img.unsqueeze(0), (h0, w0), (r, r), (dw, dh)

    # ---------- predict ---------- #
    def predict_frame(self, img):
        with torch.no_grad():
            pred = self.model(img)[0]
            pred = non_max_suppression(pred, self.conf_thres, self.iou_thres)
        return pred[0] if pred[0] is not None else torch.empty(0, 6)

    # ---------- scale back ---------- #
    @staticmethod
    def scale_back(det, shape, ratio, pad):
        if len(det) == 0:
            return det
        det[:, [0, 2]] -= pad[0]
        det[:, [1, 3]] -= pad[1]
        det[:, :4] /= ratio[0]
        h, w = shape
        det[:, [0, 2]].clamp_(0, w)
        det[:, [1, 3]].clamp_(0, h)
        return det.round()

    # ---------- main loop ---------- #
    def process_video(self, source, output, show, save):
        cap = cv2.VideoCapture(str(source))
        w, h = int(cap.get(3)), int(cap.get(4))
        fps = cap.get(5)

        out = None
        if save:
            if output is None:
                src = Path(source)
                output = src.with_name(src.stem + '_detected' + src.suffix)
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            out = cv2.VideoWriter(str(output), fourcc, fps, (w, h))

        pbar = tqdm(desc='Processing', unit='frame')
        frame_idx = 0

        while True:
            ret, frame = cap.read()
            if not ret:
                break
            frame_idx += 1

            img, shape, ratio, pad = self.preprocess(frame)
            det = self.scale_back(self.predict_frame(img), shape, ratio, pad)

            # 1️⃣ track 预处理：先假设所有 track 这一帧都漏检了
            # 这里的 append 只是为了占位，如果匹配到了会被覆盖
            for t in self.tracks:
                t['hist'].append(t['hist'][-1] * self.decay) # 默认衰减
                t['miss'] += 1

            # 2️⃣ 匹配
            for *xyxy, conf, cls in det:
                box = list(map(float, xyxy))
                cls = int(cls)
                conf = float(conf)

                best_t, best_score = None, 0.0
                for t in self.tracks:
                    if t['cls'] != cls:
                        continue
                    iou = box_iou(box, t['box'])
                    dist = center_dist(box, t['box'])

                    if iou > self.iou_track or dist < self.max_center_dist:
                        score = iou - dist * 1e-4
                        if score > best_score:
                            best_score = score
                            best_t = t

                if best_t is not None:
                    # ✅ 匹配成功：更新为当前帧真实数据
                    best_t['box'] = box
                    best_t['hist'][-1] = conf # 覆盖掉刚才的衰减值，写入真实conf
                    best_t['miss'] = 0
                else:
                    # ✅ 新目标
                    same_cls = [t for t in self.tracks if t['cls'] == cls]
                    new_track = {
                        'box': box,
                        'cls': cls,
                        'hist': deque([conf], maxlen=self.conf_win),
                        'miss': 0
                    }
                    if len(same_cls) < self.max_tracks_per_class:
                        self.tracks.append(new_track)
                    else:
                        weakest = min(same_cls, key=lambda t: max(t['hist']))
                        if conf > max(weakest['hist']):
                            self.tracks.remove(weakest)
                            self.tracks.append(new_track)

            # 3️⃣ 绘制 & 清理 (核心修改部分)
            alive = []
            for t in self.tracks:
                if t['miss'] > self.max_miss:
                    continue
                
                # 判断是否是当前帧检测到的
                is_real_detection = (t['miss'] == 0)
                
                # 获取当前帧的置信度
                current_raw_conf = t['hist'][-1]

                # 只有在 warm-up 期间或者平均置信度足够高时才显示
                avg_conf = sum(t['hist']) / len(t['hist'])
                if frame_idx <= self.warmup or avg_conf >= self.conf_avg_thres:
                    
                    if is_real_detection:
                        # ✅ 情况A：真实检测到
                        # 显示：绿色框，真实置信度
                        label = f"{self.names[t['cls']]} {current_raw_conf:.2f}"
                        box_color = (0, 255, 0) # Green
                    else:
                        # ✅ 情况B：漏检补帧
                        # 显示：红色框，标记 (Pred)，显示衰减后的值或者上一帧的值
                        # 这里显示衰减值，让你明确看到分数在下降
                        label = f"{self.names[t['cls']]} (Pred) {current_raw_conf:.2f}"
                        box_color = (0, 0, 255) # Red

                    plot_one_box(t['box'], frame, label=label,
                                 color=box_color, line_thickness=2)
                
                alive.append(t)
            self.tracks = alive

            if show:
                cv2.imshow('YOLOv5', frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
            if save:
                out.write(frame)

            pbar.update(1)

        cap.release()
        if out:
            out.release()
        cv2.destroyAllWindows()
        pbar.close()


# ---------------- args ---------------- #
def parse_opt():
    parser = argparse.ArgumentParser()
    parser.add_argument('--weights', type=str, required=True)
    parser.add_argument('--source', type=str, required=True)
    parser.add_argument('--output', type=str, default=None)
    parser.add_argument('--imgsz', type=int, default=1920)
    parser.add_argument('--conf-thres', type=float, default=0.4)
    parser.add_argument('--iou-thres', type=float, default=0.45)
    parser.add_argument('--conf-win', type=int, default=5)
    parser.add_argument('--conf-avg-thres', type=float, default=0.25)
    parser.add_argument('--iou-track', type=float, default=0.2)
    parser.add_argument('--device', default='cuda:0')
    parser.add_argument('--no-show', action='store_true')
    parser.add_argument('--no-save', action='store_true')
    return parser.parse_args()


def main(opt):
    predictor = VideoPredictor(
        opt.weights, opt.imgsz,
        opt.conf_thres, opt.iou_thres,
        opt.conf_win, opt.conf_avg_thres,
        opt.iou_track, opt.device
    )
    predictor.process_video(
        opt.source, opt.output,
        show=not opt.no_show,
        save=not opt.no_save
    )


if __name__ == '__main__':
    main(parse_opt())

'''
python predict.py \
  --weights /home/datang/xy/tph-yolov5/runs/train/tphv5l_lizheng3/weights/best.pt \
  --source /home/datang/xy/datasets/lizheng_nolabel/复杂背景_楼宇_视频_251210/可见光_复杂背景_楼宇_251210_FPV.mp4 \
  --imgsz 1920 \
  --conf-thres 0.4 \
  --conf-win 5 \
  --conf-avg-thres 0.25 \
  --iou-track 0.1 \
  --no-show \
  --device 2
'''