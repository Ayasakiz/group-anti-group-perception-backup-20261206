#!/usr/bin/env python3
"""Lightweight association-based single-target tracker.

轻量级单目标跟踪器（以数据关联为核心）。

设计要点
--------
本跟踪器不维护任何复杂的运动模型 / 粒子滤波 / 深度特征，内部只保留：

    * 一个目标框（xywh，浮点像素坐标，相对原图）
    * 目标框"内框"的 HSV H-S 二维直方图（归一化），作为外观模板
    * 一个简单的像素/帧速度估计（常速度模型）

每来一帧，YOLO 送进来 <=N 个候选框，跟踪器做三件事：

    1. 用 (距离、面积比、直方图距离) 三条硬门对候选做 hard-reject；
    2. 对剩下的候选用加权成本排序，选最小的那个；
    3. 用 EMA 平滑地更新目标框；直方图模板只有在匹配足够可信时才更新。

与 KCF/CSRT 系列最大的区别：
    * 不需要在整幅图上搜索；所有匹配都在"YOLO 已经给出的候选集"里做，
      所以每帧成本正比于候选数（通常 <=10），实际耗时 <1 ms/帧；
    * 没有隐藏在 OpenCV 对象里的状态，所有字段都可 pickle / 可单测；
    * 与 ROS 无耦合，既能在 ROS 节点里用，也能在 test_video.py 离线用。
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from enum import IntEnum
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, TypeVar

import cv2
import numpy as np

from iff_accumulator import IffAccumulator


class TrackerState(IntEnum):
    """Matches kcf_csrt_track_dual::TrackerState so camera_manager can read it.

    跟踪器状态机。数值与 C++ 侧 ``kcf_csrt_track_dual::TrackerState`` 保持一致，
    camera_manager 可直接当 int 读。

    * ``INITIALIZING``：尚未锁定目标。等待连续多帧高置信度检测后再进 TRACKING。
    * ``TRACKING``：正常跟踪。每帧都期望 YOLO 能给出至少一个可匹配候选。
    * ``LOST``：连续 N 帧关联失败后进入；门控自动放宽，尝试在更大范围内回钩。
    """

    INITIALIZING = 0
    TRACKING = 1
    LOST = 2


def tracking_measurement_is_valid(
    state: TrackerState,
    last_step_hit: bool,
    missed_streak: int,
    miss_stop_frames: int,
    switch_pending: bool = False,
) -> bool:
    """Whether the current box is still safe to use as a control measurement."""
    if state != TrackerState.TRACKING:
        return False
    if switch_pending:
        return False
    if last_step_hit:
        return True
    return int(missed_streak) < max(1, int(miss_stop_frames))


@dataclass
class Detection:
    """YOLO detection expressed in source image pixels.

    一条 YOLO 检测，坐标单位是原图像素，不做 letterbox 反变换以外的额外处理。
    """

    xmin: float
    ymin: float
    xmax: float
    ymax: float
    confidence: float = 1.0
    cls: int = 0

    @property
    def cx(self) -> float:
        return 0.5 * (self.xmin + self.xmax)

    @property
    def cy(self) -> float:
        return 0.5 * (self.ymin + self.ymax)

    @property
    def w(self) -> float:
        # 防止 YOLO 偶发给出 w<=0 的退化框，裁到至少 1 像素。
        return max(1.0, self.xmax - self.xmin)

    @property
    def h(self) -> float:
        return max(1.0, self.ymax - self.ymin)

    @property
    def area(self) -> float:
        return self.w * self.h

    def as_xywh(self) -> Tuple[float, float, float, float]:
        """转成 (x, y, w, h)，和 OpenCV / ROS 里常用的 ``xywh`` 一致。"""
        return (self.xmin, self.ymin, self.w, self.h)


@dataclass
class AssocParams:
    """All tunables exposed to the ROS layer via rosparam.

    所有可调参数。ROS 层通过 rosparam 注入，离线脚本通过构造函数传入。
    分组含义：

    * 直方图（Histogram）：外观模板的计算方式；
    * 硬门（Gating）：用于在成本计算之前 hard-reject 明显不匹配的候选；
    * 加权成本（Weighted cost）：在通过门控的候选里挑最优；
    * 模板更新（Template update）：目标框 / 直方图的 EMA 学习率；
    * 状态机（State machine）：INIT↔TRACKING↔LOST 的切换阈值；
    * 初始化策略（Init）：第一次挑哪个候选、用多高的置信度门槛；
    * 运动模型（Motion model）：常速度外推的开关与学习率。
    """

    # Histogram --------------------------------------------------------------
    # H-S 二维直方图，忽略 V 通道以提升对光照变化的鲁棒性。
    hist_h_bins: int = 16
    hist_s_bins: int = 16
    hist_inner_ratio: float = 0.7  # 内缩比例，避免目标框边缘的背景像素污染模板
    s_min: int = 20                # 饱和度过低（近灰）像素被 mask 掉
    v_min: int = 20                # 亮度过低（近黑）像素被 mask 掉
    v_max: int = 240               # 亮度过高（近白）像素被 mask 掉

    # Gating (hard reject before cost) ---------------------------------------
    # 三条硬门：任一条不过，该候选直接剔除，不参与后续打分。
    gate_dist_ratio: float = 2.5   # 距离门 = ratio * 目标对角线长度
    gate_dist_abs_min: float = 60.0  # 距离门像素下限；小目标时防止门退化到 <40px，
                                     # 让稍大一点的位移就跟不上。
    gate_area_ratio_min: float = 0.3   # 新框面积不能小于旧框的 30%
    gate_area_ratio_max: float = 3.5   # 也不能大于 350%
    gate_iou_min: float = 0.0      # 小目标快速抖动时 IoU 很容易归零；跨目标远跳
                                    # 由 tracking_switch_* 的连续确认来拦截。
    gate_hist_dist: float = 0.85   # Bhattacharyya 距离上限；0=一模一样，1=完全不同。
                                    # 2026-04-21 由 0.7 调到 0.85：雾霾场景下目标色相
                                    # 和背景接近时，0.7 会把真候选砍掉造成偶发 miss；
                                    # 3 段切片扫参显示 0.85 把 miss 帧从 (6,6,0) 全消
                                    # 到 0，且无 LOST/锁错副作用。

    # Weighted cost ----------------------------------------------------------
    # 通过门控后的候选按加权成本排序。三项权重和不必严格等于 1，
    # 只要保持相对关系即可。
    w_dist: float = 0.5
    w_area: float = 0.2
    w_hist: float = 0.3
    w_iou: float = 0.25            # IoU 成本权重；越大越偏向和预测框重叠的候选

    # Template update --------------------------------------------------------
    # 目标框用 EMA 融合：new = a*det + (1-a)*old；a 越大越跟随检测，越容易抖。
    box_blend_alpha: float = 0.7
    # 直方图 EMA 学习率，很小；只有在关联成本非常低（可信匹配）时才更新模板，
    # 否则一旦被"近似但不同"的物体匹配几次，模板会被污染。
    hist_blend_beta: float = 0.08
    hist_update_cost_th: float = 0.35

    # State machine ----------------------------------------------------------
    init_confirm_frames: int = 4    # INIT->TRACKING 需要连续 N 次关联成功；
                                    # 从 2 调到 4，避免被短暂幻影锁死。
                                    # 仅在 init_required_hits<=0（关闭滑窗机制）时生效，
                                    # 用于向后兼容老逻辑。
    # 滑窗初始化（sliding-window init）：与 init_confirm_frames 并列的另一种晋级判据。
    # 设计动机：连续 N 帧的硬要求对偶发漏检过于敏感（雾霾、目标快速穿越遮挡时常常
    # 把连续计数清零），导致初始化反复重来。滑窗判据更宽松——"过去 init_window_size
    # 帧里只要累计 init_required_hits 帧成功捕获就晋级"，对偶发漏检鲁棒。
    #
    #   * init_required_hits > 0 时启用滑窗，并取代 init_confirm_frames 作为唯一判据；
    #   * init_required_hits <= 0 时关闭滑窗，回退到老的"连续命中"逻辑（向后兼容）。
    init_window_size: int = 12      # 滑窗长度（帧）
    init_required_hits: int = 6     # 滑窗内累计命中达到该值则晋级 TRACKING；0=关闭滑窗
    max_missed_tracking: int = 12   # TRACKING->LOST：连续 N 帧没关联上就丢目标
    max_lost_frames: int = 40       # LOST->INIT（reset）：超时放弃旧模板
    lost_gate_inflate: float = 1.25  # LOST 状态下三条门都放宽这么多倍
    lost_gate_iou_min: float = 0.0  # LOST 回钩默认不强制 IoU，避免目标短暂丢失后无法找回。
    lost_reacquire_confirm_frames: int = 8  # LOST 回钩需连续稳定 N 帧，避免单帧误检硬跳目标
    lost_reacquire_iou_min: float = 0.05  # LOST 候选之间的稳定性 IoU，下限可设很小适配小目标
    miss_retry_inflate: float = 1.25  # TRACKING 状态下严格门全拒时，用这个倍数
                                     # 再试一次；还不过才记 miss。
                                     # 小目标 + 单帧大位移时非常有用。
                                     # 2026-06-24 针对多无人机视频开头和 40-50s，
                                     # 从 1.6 收到 1.25：宁可短暂 miss，也不让软门
                                     # 把相邻目标接进来。
    tracking_switch_confirm_frames: int = 12
                                    # TRACKING 中如果候选相对当前/预测位置像是跨目标跳变，
                                    # 先作为 pending 候选观察，连续稳定 N 帧后才接受。
    tracking_switch_dist_ratio: float = 1.4
                                    # 疑似切目标距离阈值 = max(abs_min, ratio * 目标对角线)。
    tracking_switch_dist_abs_min: float = 35.0
                                    # 小目标场景下的切目标确认绝对距离阈值。
    tracking_switch_iou_min: float = 0.01
                                    # 与当前/预测框几乎无重叠且距离又大时才认为是跳变。
    tracking_switch_candidate_iou_min: float = 0.03
                                    # pending 候选之间的稳定 IoU；小目标允许用中心距离兜底。
    tracking_switch_candidate_dist_ratio: float = 6.0
                                    # pending 候选允许的帧间中心位移 = ratio * 较大框对角线。
                                    # 该门只用于已挂起的快速候选，不放宽普通多目标关联。
    tracking_switch_candidate_dist_abs_min: float = 120.0
                                    # 小目标快速运动时 pending 候选帧间位移的像素下限。
    tracking_far_candidate_enable: bool = False
                                    # 主门拒绝后，是否允许唯一高置信度检测建立远跳候选。
    tracking_far_candidate_conf_min: float = 0.5
                                    # 远跳候选最低置信度；普通主门关联仍使用 YOLO 阈值。
    tracking_far_candidate_hist_dist: float = 0.95
                                    # 远跳候选相对旧模板的最大直方图距离。

    # Initial target selection when in INITIALIZING --------------------------
    init_strategy: str = "confidence"   # "confidence" 按置信度挑 / "center" 挑离图心最近
    init_conf_threshold: float = 0.3    # INIT 阶段单独的 conf 阈值（高于 YOLO 通用阈值），
                                        # 防止在雾霾 / 复杂背景下被低 conf 幻影锁住。
                                        # 设为 0 可关闭此限制。
    init_candidate_max_missed: int = 2  # INIT 候选最多允许连续丢几帧；0=一丢就清掉
                                        # seed，避免无人机出画后旧黄框一直悬挂。

    # Motion model (simple constant velocity for gating center prediction) ---
    use_velocity: bool = False
    velocity_lr: float = 0.3        # 速度 EMA 学习率：越大对新位移越敏感

    # Temporal IFF (时序敌我识别) --------------------------------------------
    # 纯旁路滑窗累积器：在 track.cls 每帧更新后调用 observe()，多数投票输出
    # 稳定的敌我判定，消除单帧 IFF 抖动。不影响任何匹配/门控/状态机逻辑。
    # 关闭（默认）时 observe() 是 no-op，vote() 回退到最近一帧的原始 cls。
    iff_temporal_enable: bool = False
    iff_temporal_window: int = 30   # 滑窗长度（帧）
    iff_temporal_min_obs: int = 5   # 达到该观测数才输出非 drone 判定


_ParamsT = TypeVar("_ParamsT", bound=AssocParams)
_ROS_PARAM_ALIASES = {
    "s_min": "hist_s_min",
    "v_min": "hist_v_min",
    "v_max": "hist_v_max",
}


def _coerce_param_value(value: Any, default: Any) -> Any:
    if isinstance(default, bool):
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)
    if isinstance(default, int):
        return int(value)
    if isinstance(default, float):
        return float(value)
    if isinstance(default, str):
        return str(value)
    return value


def load_tracker_params(
    get_param: Callable[[str, Any], Any],
    params: _ParamsT,
    prefix: str = "~",
) -> _ParamsT:
    """Load the shared single- and multi-target ROS parameter contract."""
    for item in fields(params):
        default = getattr(params, item.name)
        ros_name = _ROS_PARAM_ALIASES.get(item.name, item.name)
        value = get_param("%s%s" % (prefix, ros_name), default)
        setattr(params, item.name, _coerce_param_value(value, default))
    return params


# ---------------------------------------------------------------------------
# Feature extraction / 特征提取
# ---------------------------------------------------------------------------

def compute_hs_hist(
    bgr_img: np.ndarray,
    bbox_xywh: Tuple[float, float, float, float],
    params: AssocParams,
) -> Optional[np.ndarray]:
    """Return normalized HSV H-S histogram of the inner ROI, or None if invalid.

    计算 bbox 内框的 HSV H-S 二维直方图并 L1 归一化。返回 None 表示 ROI 无效
    （目标框过小 / 越界 / ROI 空）。
    """

    H, W = bgr_img.shape[:2]
    x, y, w, h = bbox_xywh
    if w <= 2 or h <= 2:
        # 太小的框直方图不可靠（采样像素太少），直接弃用。
        return None

    # 向内收缩到 inner box，避免目标边缘的背景像素"灌进"直方图把模板带偏。
    r = params.hist_inner_ratio
    cx, cy = x + 0.5 * w, y + 0.5 * h
    iw, ih = max(2.0, w * r), max(2.0, h * r)
    x0 = int(round(cx - 0.5 * iw))
    y0 = int(round(cy - 0.5 * ih))
    x1 = int(round(cx + 0.5 * iw))
    y1 = int(round(cy + 0.5 * ih))

    # 裁到图像范围内；保证 x1>x0, y1>y0，不然切片会返回空数组。
    x0 = max(0, min(W - 1, x0))
    y0 = max(0, min(H - 1, y0))
    x1 = max(x0 + 1, min(W, x1))
    y1 = max(y0 + 1, min(H, y1))

    roi = bgr_img[y0:y1, x0:x1]
    if roi.size == 0:
        return None

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    # 通过 mask 屏蔽掉近灰 / 过暗 / 过亮的像素——这些像素的色相 (H) 对噪声极敏感，
    # 会让直方图在不同帧之间剧烈抖动。
    s = hsv[..., 1]
    v = hsv[..., 2]
    mask = ((s >= params.s_min) & (v >= params.v_min) & (v <= params.v_max)).astype(np.uint8) * 255

    if int(np.count_nonzero(mask)) < 50:
        # 极端情况（目标就是灰的，比如雾霾背景下的无人机）：可靠像素太少，
        # 退回到"不 mask"，避免直接得到全零直方图。
        mask = None

    hist = cv2.calcHist(
        [hsv], [0, 1], mask,
        [params.hist_h_bins, params.hist_s_bins],
        [0, 180, 0, 256],
    )
    # L1 归一化：让不同尺寸 ROI 的直方图可以直接做 Bhattacharyya 比较。
    cv2.normalize(hist, hist, alpha=1.0, norm_type=cv2.NORM_L1)
    return hist.astype(np.float32)


def hist_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Bhattacharyya distance in [0, 1]. 0 = identical, 1 = disjoint.

    Bhattacharyya 距离，范围 [0, 1]：0=完全一样，1=完全不相交。
    """

    return float(cv2.compareHist(a, b, cv2.HISTCMP_BHATTACHARYYA))


def bbox_iou_xywh(
    a: Tuple[float, float, float, float],
    b: Tuple[float, float, float, float],
) -> float:
    """IoU for two boxes in (x, y, w, h)."""

    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ax2 = ax + max(0.0, aw)
    ay2 = ay + max(0.0, ah)
    bx2 = bx + max(0.0, bw)
    by2 = by + max(0.0, bh)

    ix1 = max(ax, bx)
    iy1 = max(ay, by)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, aw) * max(0.0, ah)
    area_b = max(0.0, bw) * max(0.0, bh)
    union = area_a + area_b - inter
    if union <= 1e-6:
        return 0.0
    return float(inter / union)


def candidate_boxes_are_stable(
    old_box: Tuple[float, float, float, float],
    new_box: Tuple[float, float, float, float],
    iou_min: float,
    dist_ratio: float = 2.0,
    dist_abs_min: float = 12.0,
) -> bool:
    """Shared continuity gate for pending single- and multi-target candidates."""
    iou = bbox_iou_xywh(old_box, new_box)
    old_cx = old_box[0] + 0.5 * old_box[2]
    old_cy = old_box[1] + 0.5 * old_box[3]
    new_cx = new_box[0] + 0.5 * new_box[2]
    new_cy = new_box[1] + 0.5 * new_box[3]
    center_dist = float(np.hypot(new_cx - old_cx, new_cy - old_cy))
    old_diag = float(np.hypot(old_box[2], old_box[3]))
    new_diag = float(np.hypot(new_box[2], new_box[3]))
    max_center_step = max(
        float(dist_abs_min),
        float(dist_ratio) * max(old_diag, new_diag),
    )
    old_area = max(1.0, old_box[2] * old_box[3])
    new_area = max(1.0, new_box[2] * new_box[3])
    area_ratio = new_area / old_area
    area_ok = 0.4 <= area_ratio <= 2.5
    min_iou = max(0.0, float(iou_min))
    iou_ok = (iou > 0.0) if min_iou <= 0.0 else (iou >= min_iou)
    return bool(iou_ok or (area_ok and center_dist <= max_center_step))


def updated_candidate_velocity(
    previous_velocity: np.ndarray,
    old_box: Tuple[float, float, float, float],
    new_box: Tuple[float, float, float, float],
    velocity_lr: float,
) -> np.ndarray:
    """Update the motion estimate carried by a pending candidate trajectory."""
    old_center = np.array(
        [old_box[0] + 0.5 * old_box[2], old_box[1] + 0.5 * old_box[3]],
        dtype=np.float32,
    )
    new_center = np.array(
        [new_box[0] + 0.5 * new_box[2], new_box[1] + 0.5 * new_box[3]],
        dtype=np.float32,
    )
    lr = min(1.0, max(0.0, float(velocity_lr)))
    return (1.0 - lr) * previous_velocity + lr * (new_center - old_center)


# ---------------------------------------------------------------------------
# Tracker / 跟踪器主体
# ---------------------------------------------------------------------------

@dataclass
class _CostBreak:
    """单条候选的成本分解，便于调试 / 记录 / 绘制。

    * total：加权总成本（越小越好）
    * d / s / h / iou：距离 / 面积 / 直方图 / IoU 四项归一化后的子成本
    """

    total: float
    d: float
    s: float
    h: float
    iou: float


class AssocTracker:
    """Single-target association tracker, driven by per-frame detections.

    单目标关联跟踪器。每帧由 YOLO 的检测集合驱动，不做图像搜索。
    """

    def __init__(self, params: Optional[AssocParams] = None) -> None:
        # 参数集；默认值见 AssocParams。
        self.p = params if params is not None else AssocParams()

        # ---- 核心状态 -------------------------------------------------------
        self.state = TrackerState.INITIALIZING
        self.box: Optional[np.ndarray] = None          # [x, y, w, h] float
        self.hist: Optional[np.ndarray] = None          # 当前外观模板
        self.velocity = np.zeros(2, dtype=np.float32)   # [vx, vy] 像素/帧
        self.confidence: float = 0.0                    # 最近一次关联到的 YOLO 置信度

        # ---- 计数器 ---------------------------------------------------------
        self.consecutive_hits: int = 0   # INIT 阶段累计关联成功次数（连续）
        self.init_missed_streak: int = 0  # INIT seed 连续无检测/无有效候选次数
        self.missed_streak: int = 0      # TRACKING 阶段连续 miss 帧数
        self.lost_frames: int = 0        # LOST 阶段累计帧数

        # ---- INIT 滑动窗口 --------------------------------------------------
        # 记录最近 init_window_size 帧的命中情况（True=本帧成功捕获到目标）。
        # 仅在 INIT 状态下推进；reset() / 晋级 TRACKING / 落入 LOST 时一并清空。
        # 用 list 而非 deque，是为了在运行时改动 init_window_size 后仍能正确裁剪长度。
        self._init_hit_history: List[bool] = []

        # ---- LOST 回钩确认 --------------------------------------------------
        # LOST 状态下不再"一帧匹配就硬替换 box"，而是先把候选记为 pending；
        # 候选连续稳定若干帧后才恢复 TRACKING，避免小目标多候选时跳到旁边误检。
        self._lost_candidate_box: Optional[np.ndarray] = None
        self._lost_candidate_hits: int = 0
        self._lost_candidate_velocity = np.zeros(2, dtype=np.float32)

        # ---- TRACKING 防切目标确认 ------------------------------------------
        # 正常跟踪中，若某个检测框突然远离当前全局轨迹，先挂起观察几帧；
        # 连续看到同一个候选后再切过去，避免多无人机时被单帧检测抖动带走。
        self._tracking_candidate_box: Optional[np.ndarray] = None
        self._tracking_candidate_hits: int = 0
        self._tracking_candidate_velocity = np.zeros(2, dtype=np.float32)

        # ---- 调试 / 可视化用的"上一步"信息 ---------------------------------
        # 上一次成功关联到的 detection 下标，用于画叠加层
        self.last_match_idx: int = -1
        # 上一次关联的加权成本
        self.last_cost: float = float("inf")
        # 本次 step() 是否"命中"；供外部做逐帧 miss 日志
        self.last_step_hit: bool = False
        # 本次成功关联时使用的 inflate（1.0=严格门命中，>1.0=软重试命中）
        self.last_inflate: float = 1.0
        # 时序 IFF 累积器（纯旁路）：每帧 cls 更新后 observe()，外部读 iff_summary()。
        self.iff = IffAccumulator(
            window=int(getattr(self.p, "iff_temporal_window", 30)),
            min_obs=int(getattr(self.p, "iff_temporal_min_obs", 5)),
            enable=bool(getattr(self.p, "iff_temporal_enable", False)),
        )

    # ------------------------------------------------------------------ api

    def reset(self) -> None:
        """重置到初始状态；调用后会回到 INITIALIZING 并清空模板。"""
        self.state = TrackerState.INITIALIZING
        self.box = None
        self.hist = None
        self.velocity[:] = 0.0
        self.confidence = 0.0
        self.consecutive_hits = 0
        self.init_missed_streak = 0
        self.missed_streak = 0
        self.lost_frames = 0
        self.last_match_idx = -1
        self.last_cost = float("inf")
        self.last_step_hit = False
        self.last_inflate = 1.0
        self._init_hit_history.clear()
        self._clear_lost_candidate()
        self._clear_tracking_candidate()
        self.iff.reset()

    @property
    def has_box(self) -> bool:
        return self.box is not None

    def iff_summary(self) -> Dict[str, object]:
        """Return temporal-IFF summary dict (see IffAccumulator.summary)."""
        return self.iff.summary()

    @property
    def tracking_candidate_pending(self) -> bool:
        return self._tracking_candidate_box is not None and self._tracking_candidate_hits > 0

    def current_box_xywh(self) -> Optional[Tuple[float, float, float, float]]:
        if self.box is None:
            return None
        return tuple(float(v) for v in self.box)

    def current_box_center(self) -> Optional[Tuple[float, float]]:
        if self.box is None:
            return None
        return (float(self.box[0] + 0.5 * self.box[2]),
                float(self.box[1] + 0.5 * self.box[3]))

    # ---- INIT 滑动窗口的内部小工具 -------------------------------------
    # 这一组方法只在 INIT 状态下被 _step_init 调用；TRACKING/LOST 不写入。

    def _record_init_frame(self, hit: bool) -> None:
        """把本帧的"是否命中"压入滑动窗口，并按 init_window_size 截断。"""
        win = max(1, int(self.p.init_window_size))
        self._init_hit_history.append(bool(hit))
        excess = len(self._init_hit_history) - win
        if excess > 0:
            # 切片删除最旧的几帧；用 del + 切片避免重新分配整个列表。
            del self._init_hit_history[:excess]

    def init_window_hits(self) -> int:
        """当前滑动窗口里累计的命中帧数；可被节点/可视化层读取。"""
        return sum(1 for h in self._init_hit_history if h)

    def init_window_len(self) -> int:
        """当前滑动窗口里已积累的帧数（最多 init_window_size）。"""
        return len(self._init_hit_history)

    def _init_graduation_ready(self) -> bool:
        """判断当前 INIT 是否满足"可晋级"的次数条件（不含 hist/box 完整性检查）。

        * 启用滑窗（init_required_hits > 0）：滑窗命中数 >= 阈值即可，允许中间漏检；
        * 未启用滑窗：沿用老的"连续命中 N 次"逻辑，保证向后兼容。
        """
        if self.p.init_required_hits > 0:
            return self.init_window_hits() >= int(self.p.init_required_hits)
        return self.consecutive_hits >= int(self.p.init_confirm_frames)

    def _clear_lost_candidate(self) -> None:
        self._lost_candidate_box = None
        self._lost_candidate_hits = 0
        self._lost_candidate_velocity[:] = 0.0

    def _clear_tracking_candidate(self) -> None:
        self._tracking_candidate_box = None
        self._tracking_candidate_hits = 0
        self._tracking_candidate_velocity[:] = 0.0

    def _note_lost_candidate(self, det: Detection, allow_far_motion: bool = False) -> bool:
        """Return True when a LOST candidate is stable enough to reacquire."""
        confirm_frames = max(1, int(self.p.lost_reacquire_confirm_frames))
        det_box = np.array(det.as_xywh(), dtype=np.float32)
        if confirm_frames <= 1:
            self._lost_candidate_box = det_box
            self._lost_candidate_hits = 1
            self._lost_candidate_velocity[:] = 0.0
            return True

        if self._lost_candidate_box is None:
            self._lost_candidate_box = det_box
            self._lost_candidate_hits = 1
            self._lost_candidate_velocity[:] = 0.0
            return False

        old = tuple(float(v) for v in self._lost_candidate_box)
        new = det.as_xywh()
        same_candidate = self._candidate_stable(
            old,
            new,
            self.p.lost_reacquire_iou_min,
            (
                self.p.tracking_switch_candidate_dist_ratio
                if allow_far_motion
                else 2.0
            ),
            (
                self.p.tracking_switch_candidate_dist_abs_min
                if allow_far_motion
                else 12.0
            ),
        )
        if same_candidate:
            self._lost_candidate_hits += 1
            self._lost_candidate_velocity = self._updated_candidate_velocity(
                self._lost_candidate_velocity,
                old,
                new,
            )
        else:
            self._lost_candidate_hits = 1
            self._lost_candidate_velocity[:] = 0.0

        self._lost_candidate_box = det_box
        return self._lost_candidate_hits >= confirm_frames

    def _candidate_stable(
        self,
        old_box: Tuple[float, float, float, float],
        new_box: Tuple[float, float, float, float],
        iou_min: float,
        dist_ratio: float,
        dist_abs_min: float,
    ) -> bool:
        """Whether two pending candidate boxes likely describe the same object."""
        return candidate_boxes_are_stable(
            old_box,
            new_box,
            iou_min,
            dist_ratio,
            dist_abs_min,
        )

    def _updated_candidate_velocity(
        self,
        previous_velocity: np.ndarray,
        old_box: Tuple[float, float, float, float],
        new_box: Tuple[float, float, float, float],
    ) -> np.ndarray:
        return updated_candidate_velocity(
            previous_velocity,
            old_box,
            new_box,
            self.p.velocity_lr,
        )

    def _far_candidate_is_plausible(
        self,
        bgr_img: np.ndarray,
        det: Detection,
        reference: np.ndarray,
    ) -> bool:
        if self.box is None or self.hist is None:
            return False
        if det.confidence < float(self.p.tracking_far_candidate_conf_min):
            return False

        ref = tuple(float(v) for v in reference)
        ref_area = max(1.0, ref[2] * ref[3])
        area_ratio = det.area / ref_area
        if not (0.4 <= area_ratio <= 2.5):
            return False

        det_hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
        if det_hist is None:
            return False
        return bool(
            hist_distance(self.hist, det_hist)
            <= float(self.p.tracking_far_candidate_hist_dist)
        )

    def _select_far_candidate(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
        pending_box: Optional[np.ndarray],
    ) -> int:
        """Return the sole plausible detection when normal position gates fail.

        This path is intentionally restricted to one high-confidence detection.
        It lets a fast camera/target motion build a pending trajectory without
        widening normal multi-target association to hundreds of pixels.
        """
        if not self.p.tracking_far_candidate_enable or len(detections) != 1:
            return -1
        det = detections[0]
        reference = pending_box if pending_box is not None else self.box
        if reference is None or not self._far_candidate_is_plausible(
            bgr_img,
            det,
            reference,
        ):
            return -1
        return 0

    def _note_tracking_candidate(self, det: Detection) -> bool:
        """Return True when a suspicious TRACKING candidate is stable enough."""
        confirm_frames = max(1, int(self.p.tracking_switch_confirm_frames))
        det_box = np.array(det.as_xywh(), dtype=np.float32)
        if confirm_frames <= 1:
            self._tracking_candidate_box = det_box
            self._tracking_candidate_hits = 1
            self._tracking_candidate_velocity[:] = 0.0
            return True

        if self._tracking_candidate_box is None:
            self._tracking_candidate_box = det_box
            self._tracking_candidate_hits = 1
            self._tracking_candidate_velocity[:] = 0.0
            return False

        old = tuple(float(v) for v in self._tracking_candidate_box)
        new = det.as_xywh()
        if self._candidate_stable(
            old,
            new,
            self.p.tracking_switch_candidate_iou_min,
            self.p.tracking_switch_candidate_dist_ratio,
            self.p.tracking_switch_candidate_dist_abs_min,
        ):
            self._tracking_candidate_hits += 1
            self._tracking_candidate_velocity = self._updated_candidate_velocity(
                self._tracking_candidate_velocity,
                old,
                new,
            )
        else:
            self._tracking_candidate_hits = 1
            self._tracking_candidate_velocity[:] = 0.0

        self._tracking_candidate_box = det_box
        return self._tracking_candidate_hits >= confirm_frames

    def _find_stable_tracking_candidate(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
    ) -> int:
        """Match a pending switch candidate against its previous observation.

        A fast target can leave the gate around the frozen main track before the
        switch confirmation counter completes.  Once a suspicious candidate has
        been seeded, continue its confirmation against the previous pending box
        so genuine image-plane motion does not look like a fresh ID switch on
        every frame.
        """
        if self._tracking_candidate_box is None or not detections:
            return -1

        old = tuple(float(v) for v in self._tracking_candidate_box)
        old_cx = old[0] + 0.5 * old[2]
        old_cy = old[1] + 0.5 * old[3]
        old_diag = max(1.0, float(np.hypot(old[2], old[3])))
        old_area = max(1.0, old[2] * old[3])

        plausible = []
        for idx, det in enumerate(detections):
            new = det.as_xywh()
            if not self._candidate_stable(
                old,
                new,
                self.p.tracking_switch_candidate_iou_min,
                self.p.tracking_switch_candidate_dist_ratio,
                self.p.tracking_switch_candidate_dist_abs_min,
            ):
                continue
            if not self._far_candidate_is_plausible(
                bgr_img,
                det,
                self._tracking_candidate_box,
            ):
                continue

            center_dist = float(np.hypot(det.cx - old_cx, det.cy - old_cy))
            area_ratio = max(1e-6, det.area / old_area)
            score = center_dist / old_diag + 0.25 * abs(float(np.log(area_ratio)))
            plausible.append((score, idx))

        # Ambiguous frames break confirmation instead of selecting a nearby ID.
        if len(plausible) != 1:
            return -1
        return int(plausible[0][1])

    def _install_tracking_candidate(
        self,
        bgr_img: np.ndarray,
        det: Detection,
        det_idx: int,
        used_inflate: float,
    ) -> None:
        """Hard-install a confirmed fast-motion candidate."""
        candidate_velocity = self._tracking_candidate_velocity.copy()
        self._apply_update(bgr_img, det, float("inf"), blend_box=False)
        if self.p.use_velocity:
            self.velocity = candidate_velocity
        self.missed_streak = 0
        self._clear_lost_candidate()
        self._clear_tracking_candidate()
        self.last_match_idx = int(det_idx)
        self.last_cost = float("inf")
        self.last_step_hit = True
        self.last_inflate = float(used_inflate)

    def _is_tracking_switch_like(self, det: Detection) -> bool:
        """Detect large, low-overlap jumps that are likely ID switches."""
        return False
        if self.box is None:
            return False

        bx, by, bw, bh = (float(v) for v in self.box)
        pred_x, pred_y = bx, by
        if self.p.use_velocity:
            pred_x += float(self.velocity[0])
            pred_y += float(self.velocity[1])

        cur_box = (bx, by, bw, bh)
        pred_box = (pred_x, pred_y, bw, bh)
        det_box = det.as_xywh()
        diag = max(1.0, float(np.hypot(bw, bh)))
        dist_gate = max(
            float(self.p.tracking_switch_dist_abs_min),
            float(self.p.tracking_switch_dist_ratio) * diag,
        )

        cur_cx = bx + 0.5 * bw
        cur_cy = by + 0.5 * bh
        pred_cx = pred_x + 0.5 * bw
        pred_cy = pred_y + 0.5 * bh
        det_cx = det_box[0] + 0.5 * det_box[2]
        det_cy = det_box[1] + 0.5 * det_box[3]
        dist_cur = float(np.hypot(det_cx - cur_cx, det_cy - cur_cy))
        dist_pred = float(np.hypot(det_cx - pred_cx, det_cy - pred_cy))
        iou_cur = bbox_iou_xywh(cur_box, det_box)
        iou_pred = bbox_iou_xywh(pred_box, det_box)
        iou_min = max(0.0, float(self.p.tracking_switch_iou_min))

        far_from_track = dist_cur > dist_gate and dist_pred > dist_gate
        little_overlap = iou_cur < iou_min and iou_pred < iou_min
        return bool(far_from_track and little_overlap)

    # ----------------------------------------------------------------- step

    def step(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
        image_center: Optional[Tuple[float, float]] = None,
    ) -> Tuple[TrackerState, Optional[Tuple[float, float, float, float]], float]:
        """Advance one frame.

        主入口：推进一帧。根据当前状态派发到对应的 ``_step_*`` 实现。

        :param bgr_img: 原图 BGR
        :param detections: 本帧所有 YOLO 候选（已做过 conf / iou 阈值）
        :param image_center: 图像中心，用于 INIT 的 "center" 策略；可为 None
        :returns: (state, box_xywh, confidence)。state 可能在本帧发生跳转；
                  box_xywh 在未初始化时返回 None。
        """

        # 每帧开始先把"命中"状态位复位，各 _step_* 里根据结果再写回。
        self.last_step_hit = False
        self.last_inflate = 1.0

        if self.state == TrackerState.INITIALIZING:
            self._step_init(bgr_img, detections, image_center)
        elif self.state == TrackerState.TRACKING:
            self._step_tracking(bgr_img, detections)
        else:  # LOST
            self._step_lost(bgr_img, detections)

        box = self.current_box_xywh()
        return self.state, box, self.confidence

    # --------------------------------------------------------- init / pick

    def _pick_initial(
        self,
        detections: Sequence[Detection],
        image_center: Optional[Tuple[float, float]],
    ) -> Optional[int]:
        """在 INIT 阶段决定"先相信哪一条检测"。

        * 先用 ``init_conf_threshold`` 过滤低置信度候选（雾霾 / 云 / 纹理误检）；
        * 再按 ``init_strategy`` 挑一个：
            - ``"confidence"``：置信度最大者；
            - ``"center"``：距离图像中心最近者（适合"目标必然在画面中心"的场景）。
        """
        if not detections:
            return None

        # INIT 专用 conf 门槛，避免锁到短暂的高噪声检测。
        thr = self.p.init_conf_threshold
        candidates = [i for i, d in enumerate(detections) if d.confidence >= thr]
        if not candidates:
            return None

        if self.p.init_strategy == "center" and image_center is not None:
            cx0, cy0 = image_center
            return min(
                candidates,
                key=lambda i: (detections[i].cx - cx0) ** 2
                              + (detections[i].cy - cy0) ** 2,
            )
        # 默认：置信度最大
        return max(candidates, key=lambda i: detections[i].confidence)

    def _step_init(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
        image_center: Optional[Tuple[float, float]],
    ) -> None:
        """INITIALIZING：达成晋级条件后切到 TRACKING。

        晋级条件由 ``_init_graduation_ready()`` 决定，二选一：

          * **滑动窗口**（默认，``init_required_hits>0``）：最近
            ``init_window_size`` 帧里累计 ``init_required_hits`` 帧成功捕获即可，
            允许中间偶发漏检。
          * **连续命中**（``init_required_hits<=0`` 时启用）：沿用老逻辑，需连续
            ``init_confirm_frames`` 帧关联成功。

        其余行为保持不变：
          * 第一次只 seed 一个候选（不做关联），建起 box/hist 原型；
          * 后续帧用软一点的门控（inflate=1.2）和上一帧 box 关联；
          * 如果新一帧的"最高 conf 候选"和旧 seed 门控失败，就把 seed 换成新候选；
          * 滑窗在所有分支结束前都会被记录一次（命中/漏检），保证统计完整。
        """
        # hit_recorded 用于保证 _step_init 退出前**一定**会往滑窗里压一帧记录，
        # 避免有的分支漏写导致窗口和实际帧数对不上。
        hit_recorded = False

        try:
            if not detections:
                self._note_init_miss()
                self._record_init_frame(False)
                hit_recorded = True
                return

            idx = self._pick_initial(detections, image_center)
            if idx is None:
                self._note_init_miss()
                self._record_init_frame(False)
                hit_recorded = True
                return
            det = detections[idx]

            if self.box is None:
                # 第一次接受：直接建起原型 box + hist，不做关联。
                self.box = np.array(det.as_xywh(), dtype=np.float32)
                self.hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
                self.confidence = float(det.confidence)
                self.iff.observe(int(det.cls))
                self.consecutive_hits = 1
                self.init_missed_streak = 0
                self.last_match_idx = idx
                self.last_cost = 0.0
                self.last_step_hit = True
                # 这是本帧的"命中"，先压入滑窗再判晋级，保证 init_required_hits==1
                # 或 init_confirm_frames<=1 的极端配置能立刻起效。
                self._record_init_frame(True)
                hit_recorded = True
                if self.hist is not None and self._init_graduation_ready():
                    self.state = TrackerState.TRACKING
                    self.missed_streak = 0
                    self._init_hit_history.clear()
                    self._clear_lost_candidate()
                    self._clear_tracking_candidate()
                return

            # 后续 INIT 帧：先用 inflate=1.2 的软门试一下和当前 seed 的关联。
            best_idx, cost = self._associate(
                bgr_img, detections, inflate=1.2,
            )
            if best_idx < 0:
                # seed 不一致：直接换成本帧挑出来的候选，重新计数。
                # 这样能在 INIT 阶段快速摆脱一次性误检。
                # 注意：这里必须清空滑窗历史。多目标画面里，如果 A 目标命中了几帧、
                # seed 又换成 B 目标，不能把 A/B 的命中混在一起凑够晋级次数。
                self.box = np.array(det.as_xywh(), dtype=np.float32)
                self.hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
                self.consecutive_hits = 1
                self.init_missed_streak = 0
                self.last_match_idx = idx
                self.last_step_hit = False
                self._init_hit_history.clear()
                self._clear_tracking_candidate()
                self._record_init_frame(True)
                hit_recorded = True
                return

            # 关联成功：EMA 更新 box/hist，累加 consecutive_hits。
            det = detections[best_idx]
            self._apply_update(bgr_img, det, cost.total)
            self.consecutive_hits += 1
            self.init_missed_streak = 0
            self.last_match_idx = best_idx
            self.last_cost = cost.total
            self.last_step_hit = True
            self._record_init_frame(True)
            hit_recorded = True
            if self.hist is not None and self._init_graduation_ready():
                # 晋级 TRACKING：滑窗已经完成它的使命，清空避免下一次 INIT 沾上旧数据。
                self.state = TrackerState.TRACKING
                self.missed_streak = 0
                self._init_hit_history.clear()
                self._clear_lost_candidate()
                self._clear_tracking_candidate()
        finally:
            # 兜底：万一上方有异常未走到 record 分支，这里补一个 miss，避免窗口
            # 长度漂移。正常流程下 hit_recorded 一定为 True，这条路径不会触发。
            if not hit_recorded:
                self._record_init_frame(False)

    def _note_init_miss(self) -> None:
        """Clear stale INIT seed after too many frames without a valid candidate.

        注：本方法只更新连续相关的计数器和 seed 失效逻辑；不直接写滑窗，
        滑窗由调用方 ``_step_init`` 统一记录，避免双重写入。
        """
        self.last_match_idx = -1
        self.last_cost = float("inf")
        self.last_step_hit = False
        if self.box is None:
            self.consecutive_hits = 0
            self.init_missed_streak = 0
            return
        self.init_missed_streak += 1
        if self.init_missed_streak > self.p.init_candidate_max_missed:
            self.box = None
            self.hist = None
            self.confidence = 0.0
            self.consecutive_hits = 0
            self.init_missed_streak = 0
            self._init_hit_history.clear()
            self._clear_tracking_candidate()

    # ------------------------------------------------------------- tracking

    def _step_tracking(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
    ) -> None:
        """TRACKING：先严格门关联，失败则用 ``miss_retry_inflate`` 软门再试一次。

        软门重试是为了吃掉"检测还在，但因为单帧大位移 / 颜色瞬变被门拒"这类
        常见毛刺；如果连软门都过不了，才记 miss。
        """
        best_idx, cost = self._associate(bgr_img, detections, inflate=1.0)
        used_inflate = 1.0
        if best_idx < 0 and detections and self.p.miss_retry_inflate > 1.0:
            # 严格门拒了所有候选，但检测非空——最后再尝试一次软门。
            best_idx, cost = self._associate(
                bgr_img, detections, inflate=self.p.miss_retry_inflate,
            )
            used_inflate = self.p.miss_retry_inflate

        had_pending = self.tracking_candidate_pending
        pending_idx = self._find_stable_tracking_candidate(bgr_img, detections)
        if had_pending and pending_idx < 0:
            # Confirmation is consecutive: a blank, implausible or ambiguous
            # frame invalidates the old pending trajectory.
            self._clear_tracking_candidate()
        if pending_idx >= 0 and (
            best_idx < 0 or self._is_tracking_switch_like(detections[best_idx])
        ):
            det = detections[pending_idx]
            if not self._note_tracking_candidate(det):
                self._record_tracking_miss(float("inf"), used_inflate)
                return
            self._install_tracking_candidate(
                bgr_img,
                det,
                pending_idx,
                used_inflate,
            )
            return

        if best_idx < 0:
            far_idx = self._select_far_candidate(
                bgr_img,
                detections,
                self._tracking_candidate_box,
            )
            if far_idx >= 0:
                det = detections[far_idx]
                if not self._note_tracking_candidate(det):
                    self._record_tracking_miss(float("inf"), used_inflate)
                    return
                self._install_tracking_candidate(
                    bgr_img,
                    det,
                    far_idx,
                    used_inflate,
                )
                return
            self._clear_tracking_candidate()
            self._record_tracking_miss(float("inf"), used_inflate)
            return

        # 关联成功：EMA 更新 box/hist，重置 miss 计数。
        det = detections[best_idx]
        confirmed_switch = False
        if self._is_tracking_switch_like(det):
            reference = self.box
            if reference is None or not self._far_candidate_is_plausible(
                bgr_img,
                det,
                reference,
            ):
                self._clear_tracking_candidate()
                self._record_tracking_miss(cost.total, used_inflate)
                return
            confirmed = self._note_tracking_candidate(det)
            if not confirmed:
                # 可疑远跳先不更新模板和位置；沿旧轨迹滑行并计一次 miss。
                self._record_tracking_miss(cost.total, used_inflate)
                return
            confirmed_switch = True
        else:
            self._clear_tracking_candidate()

        self._apply_update(bgr_img, det, cost.total, blend_box=not confirmed_switch)
        self.missed_streak = 0
        self._clear_lost_candidate()
        self._clear_tracking_candidate()
        self.last_match_idx = best_idx
        self.last_cost = cost.total
        self.last_step_hit = True
        self.last_inflate = used_inflate

    def _record_tracking_miss(self, cost: float, used_inflate: float) -> None:
        """Record one TRACKING miss while retaining the identity template."""
        self.missed_streak += 1
        self._coast_box()
        self.last_match_idx = -1
        self.last_cost = float(cost)
        self.last_step_hit = False
        self.last_inflate = float(used_inflate)
        if self.missed_streak >= self.p.max_missed_tracking:
            self.state = TrackerState.LOST
            self.lost_frames = 0
            self._clear_lost_candidate()
            self._clear_tracking_candidate()

    # ----------------------------------------------------------------- lost

    def _step_lost(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
    ) -> None:
        """LOST：门控放宽到 ``lost_gate_inflate``，尝试回钩。

        * 关联到候选后先进入 pending；候选需连续稳定
          ``lost_reacquire_confirm_frames`` 帧，才硬替换 box 并回到 TRACKING；
        * ``max_lost_frames`` 超时没回钩则彻底放弃，调用 ``reset()`` 回 INIT。
        """
        self.lost_frames += 1
        best_idx, cost = self._associate(
            bgr_img, detections, inflate=self.p.lost_gate_inflate,
        )
        far_candidate = False
        if best_idx < 0:
            best_idx = self._select_far_candidate(
                bgr_img,
                detections,
                self._lost_candidate_box,
            )
            if best_idx >= 0:
                cost = _CostBreak(float("inf"), 0.0, 0.0, 0.0, 0.0)
                far_candidate = True
        if best_idx >= 0:
            det = detections[best_idx]
            confirmed = self._note_lost_candidate(
                det,
                allow_far_motion=far_candidate,
            )
            if not confirmed:
                self.last_match_idx = -1
                self.last_cost = cost.total
                self.last_step_hit = False
                self.last_inflate = self.p.lost_gate_inflate
                if self.lost_frames >= self.p.max_lost_frames:
                    self.reset()
                return

            # blend_box=False：直接以新框覆盖，否则 EMA 会保留 LOST 期间的漂移。
            candidate_velocity = self._lost_candidate_velocity.copy()
            self._apply_update(bgr_img, det, cost.total, blend_box=False)
            if self.p.use_velocity:
                self.velocity = candidate_velocity
            self.state = TrackerState.TRACKING
            self.missed_streak = 0
            self.lost_frames = 0
            self._clear_lost_candidate()
            self._clear_tracking_candidate()
            self.last_match_idx = best_idx
            self.last_cost = cost.total
            self.last_step_hit = True
            self.last_inflate = self.p.lost_gate_inflate
            return

        # LOST 继续：复位 last_match_idx，避免可视化带入陈旧下标。
        self.last_match_idx = -1
        self.last_cost = float("inf")
        self.last_step_hit = False
        self.last_inflate = self.p.lost_gate_inflate
        self._clear_lost_candidate()
        self._clear_tracking_candidate()
        if self.lost_frames >= self.p.max_lost_frames:
            # 超时：放弃旧模板，回到 INITIALIZING 等待新目标。
            self.reset()

    # ------------------------------------------------------- association

    def _associate(
        self,
        bgr_img: np.ndarray,
        detections: Sequence[Detection],
        inflate: float,
    ) -> Tuple[int, _CostBreak]:
        """Return (best_idx, cost). best_idx = -1 if nothing passed gates.

        核心关联函数。流程：

          1. 用速度模型预测出本帧的 center；
          2. 依据 ``inflate`` 计算三条门控阈值（距离 / 面积 / 直方图）；
          3. 对每条候选依次做三条硬门检查，全过才计算加权成本；
          4. 返回成本最小的那条下标；如果全被门拒，返回 -1。

        三条门的设计理由：
          * 距离门：防止吸到远离当前位置的目标；对小目标会退化，所以加 ``abs_min`` 下限；
          * 面积门：防止新框突然放大 / 缩小到另一个物体；
          * 直方图门：防止吸到外观完全不同的物体。
        """

        if not detections or self.box is None or self.hist is None:
            return -1, _CostBreak(float("inf"), 0.0, 0.0, 0.0, 0.0)

        # 预测中心：常速度模型；use_velocity=False 时就是"上一帧的中心"。
        px, py, pw, ph = self.box
        if self.p.use_velocity:
            px = px + self.velocity[0]
            py = py + self.velocity[1]
        pcx = px + 0.5 * pw
        pcy = py + 0.5 * ph
        pred_box = (float(px), float(py), float(pw), float(ph))
        diag = float(np.hypot(pw, ph))
        if diag < 1.0:
            diag = 1.0

        # 距离门：正常按对角线的倍数，但设一个像素绝对下限，防止小目标把门缩成几十像素。
        gate_dist = max(
            self.p.gate_dist_ratio * inflate * diag,
            self.p.gate_dist_abs_min * inflate,
        )
        # 面积门：inflate>1 时同时放宽上下限，等价于"门口变宽两倍"。
        gate_area_min = self.p.gate_area_ratio_min / inflate
        gate_area_max = self.p.gate_area_ratio_max * inflate
        # 直方图门：Bhattacharyya 距离天然 <=1，所以 inflate 后也要 clamp 回 1。
        gate_hist = min(1.0, self.p.gate_hist_dist * inflate)
        if self.state == TrackerState.LOST:
            gate_iou = max(0.0, float(self.p.lost_gate_iou_min))
        else:
            gate_iou = max(0.0, float(self.p.gate_iou_min) / max(1.0, inflate))

        best_i = -1
        best_break = _CostBreak(float("inf"), 0.0, 0.0, 0.0, 0.0)
        area_self = max(1.0, pw * ph)

        for i, det in enumerate(detections):
            # ---- 距离门 -----------------------------------------------------
            dx = det.cx - pcx
            dy = det.cy - pcy
            dist = float(np.hypot(dx, dy))
            if dist > gate_dist:
                continue

            # ---- 面积门 -----------------------------------------------------
            area_ratio = det.area / area_self
            if area_ratio < gate_area_min or area_ratio > gate_area_max:
                continue

            # ---- IoU 门 -----------------------------------------------------
            # 小目标场景里，两个候选可能颜色和尺寸都相近；只靠距离软门会偶发
            # 从一个小框跳到另一个完全不重叠的小框。要求与预测框至少有一点
            # 重叠，可以挡住这种 ID switch，同时 LOST 回钩仍可关闭该约束。
            iou = bbox_iou_xywh(pred_box, det.as_xywh())
            if gate_iou > 0.0 and iou < gate_iou:
                continue

            # ---- 直方图门 ---------------------------------------------------
            # 直方图计算相对较贵，放最后一步；前几条门把明显不对的先剔掉。
            det_hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
            if det_hist is None:
                continue
            h_dist = hist_distance(self.hist, det_hist)
            if h_dist > gate_hist:
                continue

            # ---- 加权成本 ---------------------------------------------------
            # 三项全归一化到 [0, 1] 左右，权重和即总成本的量级。
            d_cost = dist / max(1e-3, gate_dist)              # 按实际生效的距离门归一化
            s_cost = abs(float(np.log(area_ratio))) / float(np.log(self.p.gate_area_ratio_max))
            s_cost = min(1.0, s_cost)
            h_cost = min(1.0, h_dist / max(1e-3, self.p.gate_hist_dist))
            iou_cost = 1.0 - min(1.0, max(0.0, iou))

            total = (
                self.p.w_dist * d_cost
                + self.p.w_area * s_cost
                + self.p.w_hist * h_cost
                + self.p.w_iou * iou_cost
            )
            if total < best_break.total:
                best_break = _CostBreak(total, d_cost, s_cost, h_cost, iou_cost)
                best_i = i

        return best_i, best_break

    # ---------------------------------------------------------- updates

    def _apply_update(
        self,
        bgr_img: np.ndarray,
        det: Detection,
        cost: float,
        blend_box: bool = True,
    ) -> None:
        """关联成功后更新 box / 速度 / 直方图。

        :param blend_box: True = EMA 平滑融合；False = 直接硬替换（从 LOST 回钩时用）。
        :param cost: 本次关联的加权成本；只有 <=``hist_update_cost_th`` 才允许
                     更新直方图模板，避免模板被"勉强匹配"带偏。
        """
        new_box = np.array(det.as_xywh(), dtype=np.float32)
        if blend_box and self.box is not None:
            a = float(self.p.box_blend_alpha)
            old = self.box
            # 在覆盖 box 之前先把这一帧的瞬时速度喂进速度 EMA。
            old_cx = old[0] + 0.5 * old[2]
            old_cy = old[1] + 0.5 * old[3]
            new_cx = new_box[0] + 0.5 * new_box[2]
            new_cy = new_box[1] + 0.5 * new_box[3]
            instant_v = np.array([new_cx - old_cx, new_cy - old_cy], dtype=np.float32)
            lr = float(self.p.velocity_lr)
            self.velocity = (1.0 - lr) * self.velocity + lr * instant_v
            # box 按 (x, y, w, h) 整体 EMA；不拆成 center+size 以保持实现简洁。
            fused = a * new_box + (1.0 - a) * old
            self.box = fused
        else:
            # 硬替换（LOST 回钩）：不信任历史位置，速度清零重新起。
            self.box = new_box
            self.velocity[:] = 0.0

        # 直方图模板仅在"成本足够小"时才学习；否则保留旧模板，防止漂移。
        if cost <= self.p.hist_update_cost_th:
            det_hist = compute_hs_hist(bgr_img, det.as_xywh(), self.p)
            if det_hist is not None:
                if self.hist is None:
                    self.hist = det_hist
                else:
                    b = float(self.p.hist_blend_beta)
                    self.hist = (1.0 - b) * self.hist + b * det_hist
                    # EMA 之后重新 L1 归一化，保持是个有效的概率分布。
                    s = float(self.hist.sum())
                    if s > 1e-6:
                        self.hist = (self.hist / s).astype(np.float32)

        self.confidence = float(det.confidence)
        self.iff.observe(int(det.cls))

    def _coast_box(self) -> None:
        """Advance the box by current velocity estimate (no detection this frame).

        本帧没关联上时的"滑行"：按当前速度把 box 往前推一格。
        每次还乘一个 0.9 的衰减，避免在 miss 长时间持续时速度永不衰减、
        box 一直飞出去。
        """

        if self.box is None or not self.p.use_velocity:
            return
        self.box[0] += self.velocity[0]
        self.box[1] += self.velocity[1]
        self.velocity *= 0.9
