# video_predict.py
"""
YOLOv5视频预测脚本
用法: python video_predict.py --weights best.pt --source input_video.mp4

需求变更：
- 当输入视频本身是 1920x1080 且参数 imgsz=1920 时：
  尽量不对画面进行缩放（不resize），按原始 1920x1080 推理；
  但由于YOLOv5通常要求输入尺寸为stride(一般32)的倍数，
  1080不是32的倍数，因此会做“最小padding”到1088（不改变比例、不缩放）。
- 不实时显示视频时用 --no-show，只保存结果。
"""

import argparse
import cv2
import torch
import numpy as np
from pathlib import Path
import sys

# 添加项目根目录到Python路径
FILE = Path(__file__).resolve()
ROOT = FILE.parent  # 项目根目录
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))

from models.experimental import attempt_load
from utils.general import (
    check_img_size, non_max_suppression,
    set_logging, colorstr
)
from utils.plots import plot_one_box
from utils.torch_utils import select_device, time_sync


class VideoPredictor:
    def __init__(self, weights, imgsz=640, conf_thres=0.25, iou_thres=0.45, device=''):
        """
        初始化视频预测器

        Args:
            weights: 模型权重路径
            imgsz: 推理尺寸（本脚本约定：当为int时，代表“目标宽度target_w”）
            conf_thres: 置信度阈值
            iou_thres: NMS IoU阈值
            device: 设备 ('cuda' 或 'cpu' 或 '0' 等)
        """
        set_logging()
        self.device = select_device(device)
        self.half = self.device.type != 'cpu'

        # 加载模型
        print(f"{colorstr('Loading model:')} {weights}")
        self.model = attempt_load(weights, map_location=self.device)
        self.stride = int(self.model.stride.max())

        # imgsz 用作“目标宽度”，但也要做基本合法性检查（stride倍数等）
        # 注意：check_img_size 接受 int，通常用于方形推理；这里仍用它做对齐检查
        self.imgsz = int(check_img_size(imgsz, s=self.stride))

        # 类别名称
        self.names = self.model.module.names if hasattr(self.model, 'module') else self.model.names

        if self.half:
            self.model.half()

        # 热身
        if self.device.type != 'cpu':
            # 用一个stride对齐的方形张量热身即可
            self.model(
                torch.zeros(1, 3, self.stride * 20, self.stride * 20)
                .to(self.device)
                .type_as(next(self.model.parameters()))
            )

        self.conf_thres = conf_thres
        self.iou_thres = iou_thres

        print(f"{colorstr('Model loaded:')} {weights}")
        print(f"{colorstr('Device:')} {self.device}")
        print(f"{colorstr('Stride:')} {self.stride}")
        print(f"{colorstr('Target width (imgsz):')} {self.imgsz}")
        print(f"{colorstr('Classes:')} {self.names}")

    def preprocess(self, img0):
        """
        预处理：尽量不resize（不缩放），仅做stride对齐的padding。

        约定：
        - imgsz 表示“目标宽度 target_w”
        - 若输入宽 w0 == target_w：不resize（r=1）
        - 若输入宽 w0 != target_w：按比例缩放到 target_w（避免拉伸），r=target_w/w0
        - 之后仅padding到stride倍数（最小padding）

        Returns:
            img: (1,3,h,w) tensor (padding后的尺寸，stride对齐)
            img0_shape: (h0,w0)
            ratio: (r,r)
            pad: (dw,dh)  (左右、上下各自的一半padding，浮点数)
        """
        h0, w0 = img0.shape[:2]
        img0_shape = (h0, w0)

        target_w = int(self.imgsz)

        # 1) 尽量不缩放：宽度匹配时完全不resize
        if w0 == target_w:
            img = img0
            r = 1.0
        else:
            r = target_w / w0
            new_w = target_w
            new_h = int(round(h0 * r))
            img = cv2.resize(img0, (new_w, new_h), interpolation=cv2.INTER_LINEAR)

        h, w = img.shape[:2]

        # 2) stride对齐 padding（不缩放，只补齐）
        pad_h = (self.stride - h % self.stride) % self.stride
        pad_w = (self.stride - w % self.stride) % self.stride

        dh = pad_h / 2
        dw = pad_w / 2

        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))

        if pad_h or pad_w:
            img = cv2.copyMakeBorder(
                img, top, bottom, left, right,
                cv2.BORDER_CONSTANT, value=(114, 114, 114)
            )

        # BGR->RGB, HWC->CHW
        img = img[:, :, ::-1].transpose(2, 0, 1)
        img = np.ascontiguousarray(img)

        # to tensor
        img = torch.from_numpy(img).to(self.device)
        img = img.half() if self.half else img.float()
        img /= 255.0
        if img.ndimension() == 3:
            img = img.unsqueeze(0)

        ratio = (r, r)
        pad = (dw, dh)
        return img, img0_shape, ratio, pad

    def predict_frame(self, img):
        """
        对单帧进行预测
        Returns:
            detections: tensor [x1, y1, x2, y2, conf, cls] (在预处理后的图像坐标系)
        """
        with torch.no_grad():
            pred = self.model(img, augment=False)[0]
            pred = non_max_suppression(
                pred,
                self.conf_thres,
                self.iou_thres,
                classes=None,
                agnostic=False
            )
        return pred[0] if pred[0] is not None else torch.empty(0, 6)

    @staticmethod
    def _scale_coords_back(detections, img0_shape, ratio, pad):
        """
        将检测框从(缩放+padding)坐标系映射回原图坐标系
        detections: Nx6 tensor
        img0_shape: (h0,w0)
        ratio: (r,r)
        pad: (dw,dh)
        """
        if detections is None or len(detections) == 0:
            return detections

        det = detections.clone()

        # 去padding
        det[:, [0, 2]] -= pad[0]
        det[:, [1, 3]] -= pad[1]

        # 还原缩放
        det[:, :4] /= ratio[0]

        # clip
        h0, w0 = img0_shape
        det[:, 0].clamp_(0, w0)
        det[:, 2].clamp_(0, w0)
        det[:, 1].clamp_(0, h0)
        det[:, 3].clamp_(0, h0)

        det[:, :4] = det[:, :4].round()
        return det

    def process_video(self, source, output_path=None, show_video=True, save_video=True):
        """
        处理整个视频
        """
        print(f"{colorstr('Opening video:')} {source}")
        cap = cv2.VideoCapture(str(source))
        if not cap.isOpened():
            raise ValueError(f"无法打开视频文件: {source}")

        width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps_in = cap.get(cv2.CAP_PROP_FPS)
        total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

        print(f"视频信息: {width}x{height}, FPS: {fps_in:.2f}, 总帧数: {total_frames}")

        # 输出视频
        out = None
        if save_video:
            if output_path is None:
                source_path = Path(source)
                output_path = source_path.parent / f"{source_path.stem}_detected{source_path.suffix}"

            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            out = cv2.VideoWriter(str(output_path), fourcc, fps_in, (width, height))
            if not out.isOpened():
                raise ValueError(f"无法创建输出视频: {output_path}")
            print(f"{colorstr('Saving to:')} {output_path}")

        frame_count = 0
        total_time = 0.0
        fps_list = []

        print(f"{colorstr('Processing video...')}")

        while True:
            ret, frame = cap.read()
            if not ret:
                break

            frame_count += 1
            print(f"\r处理帧: {frame_count}/{total_frames}", end="")

            start_time = time_sync()

            # 预处理（尽量不resize，仅stride padding）
            img, img0_shape, ratio, pad = self.preprocess(frame)

            # 推理
            detections = self.predict_frame(img)

            # 映射回原图坐标
            det0 = self._scale_coords_back(detections, img0_shape, ratio, pad)

            # 画框
            if det0 is not None and len(det0) > 0:
                for *xyxy, conf, cls in reversed(det0):
                    print(f"Debug -Raw Conf = {conf}")
                    label = f'{self.names[int(cls)]} {conf:.2f}'
                    plot_one_box(xyxy, frame, label=label, color=(0, 255, 0), line_thickness=2)

            infer_time = time_sync() - start_time
            total_time += infer_time
            current_fps = (1.0 / infer_time) if infer_time > 0 else 0.0
            fps_list.append(current_fps)

            # 叠加文字（写在原始frame上）
            cv2.putText(
                frame, f'FPS: {current_fps:.1f}', (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2
            )
            cv2.putText(
                frame, f'Detections: {len(det0) if det0 is not None else 0}', (10, 70),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2
            )

            # 显示
            if show_video:
                cv2.imshow('YOLOv5 Detection', frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    print("\n用户中断")
                    break

            # 保存
            if save_video and out is not None:
                out.write(frame)

        print(f"\n{colorstr('Processing complete!')}")

        cap.release()
        if out is not None:
            out.release()
        if show_video:
            cv2.destroyAllWindows()

        avg_fps = frame_count / total_time if total_time > 0 else 0.0

        print(f"\n{colorstr('Statistics:')}")
        print(f"  总帧数: {frame_count}")
        print(f"  总时间: {total_time:.2f}s")
        print(f"  平均FPS: {avg_fps:.2f}")
        print(f"  最大FPS: {max(fps_list):.2f}" if fps_list else "  最大FPS: N/A")
        print(f"  最小FPS: {min(fps_list):.2f}" if fps_list else "  最小FPS: N/A")

        if save_video:
            print(f"  输出保存到: {output_path}")

        return avg_fps


def parse_opt():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--weights', type=str,
        default='runs/train/v5l3-lizheng/weights/best.pt',
        help='模型权重路径'
    )
    parser.add_argument('--source', type=str, required=True, help='输入视频路径')
    parser.add_argument('--output', type=str, default=None, help='输出视频路径（默认自动生成）')

    # 这里 imgsz 表示“目标宽度target_w”，不是方形边长
    parser.add_argument('--imgsz', '--img', '--img-size', type=int, default=1920, help='目标宽度(像素)，尽量不缩放，仅stride padding')

    parser.add_argument('--conf-thres', type=float, default=0.5, help='置信度阈值')
    parser.add_argument('--iou-thres', type=float, default=0.45, help='NMS IoU阈值')
    parser.add_argument('--device', default='cuda:0,1,2,3,4', help="设备: cuda device, i.e. 0 or 0,1,2,3 or cpu")
    parser.add_argument('--no-show', action='store_true', help='不显示实时视频')
    parser.add_argument('--no-save', action='store_true', help='不保存输出视频')
    parser.add_argument('--name', default='lizheng_nolabel', help='实验结果保存名称(保留字段)')
    return parser.parse_args()


def main(opt):
    print(colorstr('YOLOv5 Video Predictor:') + f'\n{opt}')

    predictor = VideoPredictor(
        weights=opt.weights,
        imgsz=opt.imgsz,
        conf_thres=opt.conf_thres,
        iou_thres=opt.iou_thres,
        device=opt.device
    )

    try:
        fps = predictor.process_video(
            source=opt.source,
            output_path=opt.output,
            show_video=not opt.no_show,
            save_video=not opt.no_save
        )
        print(f"\n{colorstr('green', 'bold', 'Success:')} 视频处理完成!")
        return fps
    except Exception as e:
        print(f"\n{colorstr('red', 'bold', 'Error:')} {e}")
        return 0.0


if __name__ == "__main__":
    opt = parse_opt()
    main(opt)

# 示例：
'''
python predict_old.py --weights /home/datang/xy/tph-yolov5/runs/train/tphv5l_lizheng3/weights/best.pt --source /home/datang/xy/datasets/lizheng_nolabel/复杂背景_楼宇_视频_251210/可见光_复杂背景_楼宇_251210_FPV.mp4 --no-show  

'''