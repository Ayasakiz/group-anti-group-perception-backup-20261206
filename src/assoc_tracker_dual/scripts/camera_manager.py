#!/usr/bin/env python3
import math
import os
import sys

import rospy
from geometry_msgs.msg import Quaternion
from std_msgs.msg import Float32, Float32MultiArray, Bool, Empty, Int32, String

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from assoc_topics import DEFAULT_TOPICS
from target_error_frame_lock import TargetErrorFrameLocker

# 跟踪器状态常量（与 C++ TrackerState 枚举一致）
TRACKER_INIT     = 0
TRACKER_TRACKING = 1
TRACKER_LOST     = 2

STATE_NAMES = {TRACKER_INIT: "INIT", TRACKER_TRACKING: "TRACKING", TRACKER_LOST: "LOST"}
VALID_CAMERA_MODES = ("short", "long", "auto")
# CameraManager 对外发布的整体目标状态，不区分长焦/短焦。
TARGET_LOST = 0
TARGET_FOUND = 1
TARGET_TRACKING = 2
TARGET_LOCKED = 3
TARGET_STATE_NAMES = {
    TARGET_LOST: "LOST",
    TARGET_FOUND: "FOUND",
    TARGET_TRACKING: "TRACKING",
    TARGET_LOCKED: "LOCKED",
}


def normalize_camera_mode(value, default="auto"):
    mode = str(value).strip().lower()
    aliases = {
        "s": "short",
        "short_only": "short",
        "short-only": "short",
        "wide": "short",
        "l": "long",
        "long_only": "long",
        "long-only": "long",
        "tele": "long",
        "telephoto": "long",
        "switch": "auto",
        "dual": "auto",
        "automatic": "auto",
    }
    mode = aliases.get(mode, mode)
    return mode if mode in VALID_CAMERA_MODES else default


def normalize_gimbal_control_mode(value, default=""):
    mode = str(value).strip().lower()
    aliases = {
        "key": "keyboard",
        "keys": "keyboard",
        "manual": "keyboard",
        "head": "heading",
        "course": "heading",
        "yaw_heading": "heading",
        "seeker": "heading",
        "pointing": "heading",
        "seeker_pointing": "heading",
    }
    mode = aliases.get(mode, mode)
    return mode if mode in ("target", "keyboard", "heading") else default


def param_bool(name, default=False):
    value = rospy.get_param(name, default)
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


class CameraManager:
    """
    双相机切换状态机：管理短焦/长焦相机之间的平滑切换。

    状态流程:
        SHORT_ONLY(0) ─(短焦目标短边持续 < 阈值且连续变小)─> HANDOVER_TO_LONG(1)
        HANDOVER_TO_LONG(1) ─(长焦确认跟踪)─> LONG_ONLY(2)
        LONG_ONLY(2) ─(长焦目标长边持续 > 阈值)─> HANDOVER_TO_SHORT(3)
        HANDOVER_TO_SHORT(3) ─(短焦确认跟踪)─> SHORT_ONLY(0)
    """

    def __init__(self):
        rospy.init_node('camera_manager_node')
        topics = DEFAULT_TOPICS

        # ════════════════════════════════════════════════════════════════
        #  核心参数
        # ════════════════════════════════════════════════════════════════

        # 长焦与短焦的光学变焦倍率。用于面积匹配：
        #   expected_area_long = area_short * zoom_ratio^2
        # 该值必须与实际镜头倍率一致，否则 handover 面积校验会持续失败。
        self.ZOOM_RATIO = rospy.get_param('~zoom_ratio', 3.5)

        # 面积匹配容差（相对值）。判定两相机是否跟踪同一目标时，
        # 允许长焦面积偏离理论值的比例。0.2 表示 ±20%。
        # 值越小越严格，防误切但也更容易因抖动导致匹配失败。
        self.MATCH_TOLERANCE = rospy.get_param('~match_tolerance', 0.2)

        # handover 确认帧数：新相机连续多少帧满足匹配条件后才确认切换。
        # 值越大越稳健（防抖动误判），但切换延迟越长。
        self.SWITCH_FRAMES = rospy.get_param('~switch_frames', 15)

        # 短焦→长焦切换阈值（原始图像像素）。
        # 当短焦跟踪框短边 < 此值时，说明目标较远/较小，应切长焦放大。
        self.AREA_THRESH_TO_LONG = rospy.get_param('~area_thresh_to_long', 400)

        # 长焦→短焦切换阈值（原始图像像素）。
        # 当长焦跟踪框长边 > 此值时，说明目标较近/较大，应切短焦扩大视野。
        self.AREA_THRESH_TO_SHORT = rospy.get_param('~area_thresh_to_short', 10000)

        # 尺寸条件确认帧数：短边/长边条件需连续满足多少帧才触发 handover。
        # 防止框尺寸瞬间波动误触发。
        self.SWITCH_AREA_CONFIRM_FRAMES = rospy.get_param('~switch_area_confirm_frames', 5)

        # 短焦→长焦趋势确认：短焦目标短边需要连续变小多少帧，才允许触发 S->L。
        # 只影响 SHORT_ONLY -> HANDOVER_TO_LONG 的触发门槛，不影响 handover 确认和 L->S。
        self.S2L_SHRINK_CONFIRM_FRAMES = max(
            1, int(rospy.get_param('~s2l_shrink_confirm_frames', 5))
        )
        # 每帧短边至少减小多少像素才算“变小”。0 表示只要当前短边小于上一帧就计数。
        self.S2L_SHRINK_MIN_DELTA_PX = max(
            0.0, float(rospy.get_param('~s2l_shrink_min_delta_px', 0.0))
        )

        # handover 总超时（秒）：进入 handover 状态后，若超过此时间
        # 仍未完成确认，则放弃并回退。
        self.HANDOVER_TIMEOUT_SEC = rospy.get_param('~handover_short_timeout_sec', 5.0)

        # 活跃超时（秒）：若超过此时间未收到某相机的 tracking_rect 消息，
        # 认为该相机不活跃（可能被禁用或崩溃），状态强制设为 INIT。
        self.ACTIVE_TIMEOUT = rospy.get_param('~active_timeout', 0.5)

        # handover 失败后的冷却期（秒）：防止 handover 失败后立即重触发，
        # 导致两相机反复开关形成振荡。
        self.COOLDOWN_SEC = rospy.get_param('~cooldown_sec', 3.0)

        # handover 期间新跟踪器持续非 TRACKING 的容忍时间（秒）。
        # 新相机被唤醒后需要时间初始化（YOLO 检测 → 跟踪器初始化），
        # 若超过此时间仍未进入 TRACKING，则放弃 handover。
        self.HANDOVER_LOST_TIMEOUT = rospy.get_param('~handover_lost_timeout_sec', 3.0)

        # 两路都处于 INIT 持续多久后发送云台归中（秒）。
        self.BOTH_LOST_HOME_DELAY_SEC = rospy.get_param('~both_lost_home_delay_sec', 1.5)
        # 云台归中指令最小间隔（秒），防止重复触发。
        self.HOME_CMD_COOLDOWN_SEC = rospy.get_param('~home_cmd_cooldown_sec', 3.0)

        # LONG_ONLY 状态下长焦异常（LOST/INIT）后的长焦优先重检时间（秒）。
        # 在这段时间内仅保持长焦开启，先尝试由长焦自行找回目标；
        # 超时后再启动短焦作为后备搜索，避免过早切换。
        self.LONG_LOST_FALLBACK_SEC = rospy.get_param('~long_lost_fallback_sec', 2.0)

        # ════════════════════════════════════════════════════════════════
        #  空间位置匹配参数（用于 handover 校验同一目标）
        # ════════════════════════════════════════════════════════════════

        # tracking_rect 图像尺寸兜底值（像素）。
        # 新版 tracker 会把本帧图像宽高追加到 tracking_rect 后两项，manager 会优先使用动态尺寸。
        # 这里仅用于兼容旧版只发布 6 项 tracking_rect 的节点。
        self.IMG_W = rospy.get_param('~image_width', 1920)
        self.IMG_H = rospy.get_param('~image_height', 1080)

        # 基于当前活动路由的 tracking_rect 估算无人机斜线距离（米）。
        # 图像尺寸优先来自 tracking_rect[6:8]；FOV 使用真实镜头视场角。
        self.uav_distance_topic = rospy.get_param('~uav_distance_topic', '/control/uav_distance')
        self.UAV_REAL_SIZE_M = float(rospy.get_param('~uav_real_size', 0.45))
        self.SHORT_FOV_X_DEG = float(rospy.get_param('~short_fov_x_deg', 42.2))
        self.SHORT_FOV_Y_DEG = float(rospy.get_param('~short_fov_y_deg', 24.5))
        self.LONG_FOV_X_DEG = float(rospy.get_param('~long_fov_x_deg', 12.7))
        self.LONG_FOV_Y_DEG = float(rospy.get_param('~long_fov_y_deg', 7.1))
        self.UAV_DISTANCE_INVALID_VALUE = float(
            rospy.get_param('~uav_distance_invalid_value', -1.0)
        )
        self.UAV_DISTANCE_ROUND_DIGITS = int(
            rospy.get_param('~uav_distance_round_digits', 2)
        )

        # 位置容差（归一化值）。handover 时检查新相机的目标中心是否
        # 在图像中心附近。0.2 表示目标中心距离图像中心不超过 20% 的图像尺寸。
        # 假设双相机共轴，云台正在跟踪目标 → 两相机的目标都应在画面中心附近。
        self.POSITION_TOLERANCE = rospy.get_param('~position_tolerance', 0.2)

        # 短焦→长焦时的中心距离阈值（像素）。
        # 当双相机不共轴时，允许长焦目标中心与短焦目标中心存在固定偏差；
        # 若该偏差连续满足阈值，则也允许完成 S->L 切换。
        # 设为 0 可关闭该附加判定，退回原来的“长焦目标靠近画面中心”逻辑。
        self.S2L_CENTER_DIST_THRESH_PX = rospy.get_param('~s2l_center_dist_thresh_px', 160.0)

        # 长焦→短焦时仍保留“短焦目标大致靠近画面中心”的约束，但显著放宽。
        # 0.50 表示短焦目标中心只要仍在画面内就可通过，用于缓解近距离非同轴导致
        # L->S handover 一直无法确认的问题。
        self.L2S_POSITION_TOLERANCE = rospy.get_param('~l2s_position_tolerance', 0.50)

        # 初始相机选择：'short' 或 'long'
        self.initial_camera = rospy.get_param('~initial_camera', 'short')
        self.tracking_enabled = rospy.get_param('~initial_tracking_enable', True)
        self.tracking_enable_topic = rospy.get_param(
            '~tracking_enable_topic', topics.control.tracking_enable
        )
        self.tracking_state_topic = rospy.get_param(
            '~tracking_state_topic', topics.control.tracking_state
        )
        self.active_route_topic = rospy.get_param(
            '~active_route_topic', topics.control.active_route
        )
        self.camera_mode_topic = rospy.get_param(
            '~camera_mode_topic', topics.control.camera_mode
        )
        self.camera_mode_state_topic = rospy.get_param(
            '~camera_mode_state_topic', topics.control.camera_mode_state
        )
        self.area_thresh_to_short_topic = rospy.get_param(
            '~area_thresh_to_short_topic', topics.control.area_thresh_to_short
        )
        self.area_thresh_to_short_state_topic = rospy.get_param(
            '~area_thresh_to_short_state_topic', topics.control.area_thresh_to_short_state
        )
        self.target_state_topic = rospy.get_param(
            '~target_state_topic', topics.control.target_state
        )
        self.TARGET_TRACKING_CONFIRM_FRAMES = max(
            1, int(rospy.get_param('~target_tracking_confirm_frames', 3))
        )
        self.TARGET_LOCK_ERROR_THRESH_PX = float(
            rospy.get_param('~target_lock_error_thresh_px', 30.0)
        )
        self.TARGET_LOCK_CONFIRM_FRAMES = max(
            1, int(rospy.get_param('~target_lock_confirm_frames', 5))
        )
        self.TARGET_LOST_CONFIRM_FRAMES = max(
            1, int(rospy.get_param('~target_lost_confirm_frames', 10))
        )
        self.TARGET_ERROR_W = float(rospy.get_param('~target_error_width', 1920.0))
        self.TARGET_ERROR_H = float(rospy.get_param('~target_error_height', 1080.0))
        self.target_error_frame_locker = TargetErrorFrameLocker.from_ros_params(
            rospy,
            log_func=lambda *args, **kwargs: None,
            log_label="[Manager] Target error",
        )
        self.forward_nontracking_target_error = param_bool(
            '~forward_nontracking_target_error', False
        )
        self.forward_lost_target_error = param_bool(
            '~forward_lost_target_error', True
        )
        self.gimbal_control_mode_topic = rospy.get_param(
            '~gimbal_control_mode_topic', topics.control.gimbal_control_mode
        )
        self.gimbal_control_mode_command_topic = rospy.get_param(
            '~gimbal_control_mode_command_topic',
            topics.control.gimbal_control_mode_command,
        )
        self.gimbal_control_mode_state_topic = rospy.get_param(
            '~gimbal_control_mode_state_topic', topics.control.gimbal_control_mode_state
        )
        self.gimbal_auto_switch_topic = rospy.get_param(
            '~gimbal_auto_switch_topic', topics.control.gimbal_auto_switch
        )
        self.gimbal_auto_switch_state_topic = rospy.get_param(
            '~gimbal_auto_switch_state_topic', topics.control.gimbal_auto_switch_state
        )
        self.gimbal_auto_switch_enabled = param_bool(
            '~initial_gimbal_auto_switch', False
        )
        self.initial_gimbal_control_mode = normalize_gimbal_control_mode(
            rospy.get_param('~initial_gimbal_control_mode', 'target'),
            default='target',
        )
        self.target_state_lost_value = int(
            rospy.get_param('~target_state_lost_value', TARGET_LOST)
        )
        self.target_state_target_min_value = int(
            rospy.get_param('~target_state_target_min_value', TARGET_TRACKING)
        )
        self.servo_stop_on_target_lost = param_bool(
            '~servo_stop_on_target_lost', True
        )
        self.servo_stop_topic = rospy.get_param(
            '~servo_stop_topic', topics.control.servo_stop
        )
        self.detector_enable_topic_short = rospy.get_param(
            '~detector_enable_topic_short', topics.short.detector_enable
        )
        self.detector_enable_topic_long = rospy.get_param(
            '~detector_enable_topic_long', topics.long.detector_enable
        )
        self.tracker_enable_topic_short = rospy.get_param(
            '~tracker_enable_topic_short', topics.short.tracker_enable
        )
        self.tracker_enable_topic_long = rospy.get_param(
            '~tracker_enable_topic_long', topics.long.tracker_enable
        )
        self.tracking_rect_topic_short = rospy.get_param(
            '~tracking_rect_topic_short', topics.short.tracking_rect
        )
        self.tracking_rect_topic_long = rospy.get_param(
            '~tracking_rect_topic_long', topics.long.tracking_rect
        )
        self.target_error_topic_short = rospy.get_param(
            '~target_error_topic_short', topics.short.target_error_internal
        )
        self.target_error_topic_long = rospy.get_param(
            '~target_error_topic_long', topics.long.target_error_internal
        )
        self.final_target_error_topic = rospy.get_param(
            '~final_target_error_topic', topics.gimbal.target_error
        )
        self.final_target_error_camera_type = int(
            rospy.get_param('~final_target_error_camera_type', -1)
        )
        self.gimbal_home_topic = rospy.get_param(
            '~gimbal_home_topic', topics.gimbal.home
        )
        self.camera_mode = normalize_camera_mode(
            rospy.get_param('~initial_camera_mode', 'auto')
        )

        # ════════════════════════════════════════════════════════════════
        #  状态机变量
        # ════════════════════════════════════════════════════════════════

        # 0: SHORT_ONLY, 1: HANDOVER_TO_LONG, 2: LONG_ONLY, 3: HANDOVER_TO_SHORT
        if self.camera_mode == 'long':
            self.state = 2
        elif self.camera_mode == 'short':
            self.state = 0
        else:
            self.state = 2 if self.initial_camera == 'long' else 0
        self.match_counter = 0
        self.short_to_long_confirm_count = 0
        self.long_to_short_confirm_count = 0
        self.s2l_shrink_confirm_count = 0
        self.s2l_prev_short_side = None
        self.s2l_last_short_seq = -1

        # 跟踪器数据
        self.short_box   = None
        self.long_box    = None
        self.short_state = TRACKER_INIT
        self.long_state  = TRACKER_INIT
        self.last_short_ts = rospy.Time(0)
        self.last_long_ts  = rospy.Time(0)
        self.short_seq = 0
        self.long_seq = 0
        self.short_img_wh = None
        self.long_img_wh = None

        # 过渡/冷却计时
        self.handover_enter_ts         = rospy.Time(0)
        self.new_tracker_last_tracking = rospy.Time(0)
        self.cooldown_until            = rospy.Time(0)

        # LONG_ONLY 下长焦 LOST 开始时间，用于 LONG_LOST_FALLBACK_SEC 计时
        self.long_lost_ts = None
        self.both_lost_since = None
        self.last_home_cmd_ts = rospy.Time(0)
        self.last_published_active_route = None
        self.last_forwarded_target_error_state = {0: None, 1: None}

        self.target_state = TARGET_LOST
        self.target_tracking_count = 0
        self.target_lock_count = 0
        self.target_lost_count = self.TARGET_LOST_CONFIRM_FRAMES
        self.last_target_eval_camera = None
        self.last_target_eval_seq = -1
        self.last_gimbal_mode_command = None
        self.latest_gimbal_control_mode_state = ""
        self.last_published_gimbal_auto_switch_state = None

        # ════════════════════════════════════════════════════════════════
        #  ROS 接口
        # ════════════════════════════════════════════════════════════════

        self.pub_tracker_enable_short = rospy.Publisher(
            self.tracker_enable_topic_short, Bool, queue_size=1, latch=True
        )
        self.pub_tracker_enable_long = rospy.Publisher(
            self.tracker_enable_topic_long, Bool, queue_size=1, latch=True
        )
        self.pub_detector_enable_short = rospy.Publisher(
            self.detector_enable_topic_short, Bool, queue_size=1, latch=True
        )
        self.pub_detector_enable_long = rospy.Publisher(
            self.detector_enable_topic_long, Bool, queue_size=1, latch=True
        )
        self.pub_final_error = rospy.Publisher(
            self.final_target_error_topic, Quaternion, queue_size=10
        )
        self.pub_gimbal_home = rospy.Publisher(
            self.gimbal_home_topic, Empty, queue_size=1, latch=False
        )
        self.pub_servo_stop   = rospy.Publisher(self.servo_stop_topic, Empty, queue_size=1, latch=False)
        self.pub_tracking_state = rospy.Publisher(
            self.tracking_state_topic, Bool, queue_size=1, latch=True
        )
        self.pub_active_route = rospy.Publisher(
            self.active_route_topic, Int32, queue_size=1, latch=True
        )
        self.pub_camera_mode_state = rospy.Publisher(
            self.camera_mode_state_topic, String, queue_size=1, latch=True
        )
        self.pub_area_thresh_to_short_state = rospy.Publisher(
            self.area_thresh_to_short_state_topic, Float32, queue_size=1, latch=True
        )
        self.pub_target_state = rospy.Publisher(
            self.target_state_topic, Int32, queue_size=1, latch=True
        )
        self.pub_gimbal_control_mode = rospy.Publisher(
            self.gimbal_control_mode_command_topic, String, queue_size=1, latch=True
        )
        self.pub_gimbal_auto_switch_state = rospy.Publisher(
            self.gimbal_auto_switch_state_topic, Bool, queue_size=1, latch=True
        )
        self.pub_uav_distance = rospy.Publisher(
            self.uav_distance_topic, Float32, queue_size=1
        )

        rospy.Subscriber(self.tracking_rect_topic_short, Float32MultiArray, self.cb_short_box)
        rospy.Subscriber(self.tracking_rect_topic_long, Float32MultiArray, self.cb_long_box)
        rospy.Subscriber(self.target_error_topic_short, Quaternion, self.cb_short_err)
        rospy.Subscriber(self.target_error_topic_long, Quaternion, self.cb_long_err)
        rospy.Subscriber(self.tracking_enable_topic, Bool, self.cb_tracking_enable)
        rospy.Subscriber(self.camera_mode_topic, String, self.cb_camera_mode)
        rospy.Subscriber(self.area_thresh_to_short_topic, Float32, self.cb_area_thresh_to_short)
        rospy.Subscriber(
            self.gimbal_control_mode_topic,
            String,
            self.cb_gimbal_control_mode_request,
        )
        rospy.Subscriber(
            self.gimbal_control_mode_state_topic,
            String,
            self.cb_gimbal_control_mode_state,
        )
        rospy.Subscriber(self.gimbal_auto_switch_topic, Bool, self.cb_gimbal_auto_switch)

        rospy.sleep(1.0)
        self.publish_tracking_state()
        self.publish_camera_mode_state()
        self.publish_area_thresh_to_short_state()
        self.publish_active_route()
        self.publish_target_state(force=True)
        self.publish_gimbal_auto_switch_state(force=True)
        self.forward_gimbal_control_mode_request(
            self.initial_gimbal_control_mode,
            force=True,
            disable_auto_switch=False,
        )
        self.apply_gimbal_auto_switch(force=True)
        self.publish_uav_distance()
        self.apply_current_state(force=True)

        rospy.Timer(rospy.Duration(0.033), self.loop)

    # ── 工具函数 ──────────────────────────────────────────────────────────────

    def final_target_error_msg(self, msg):
        out = msg
        if 0 <= self.final_target_error_camera_type <= 3:
            out = Quaternion()
            out.x = float(msg.x)
            out.y = float(msg.y)
            out.z = float(msg.z)
            out.w = float(self.final_target_error_camera_type)
        return out

    def route_enable_for_state(self):
        if self.camera_mode == 'short':
            return True, False
        if self.camera_mode == 'long':
            return False, True

        if self.state in [0, 1]:
            short = True
        else:
            short = (self.state == 3)

        if self.state in [2, 3]:
            long = True
        else:
            long = (self.state == 1)
        return short, long

    def set_tracker_state(self, short, long):
        self.pub_tracker_enable_short.publish(Bool(data=short))
        self.pub_tracker_enable_long.publish(Bool(data=long))

    def set_detector_state(self, short, long):
        self.pub_detector_enable_short.publish(Bool(data=short))
        self.pub_detector_enable_long.publish(Bool(data=long))

    def set_camera_state(self, short, long):
        # tracking on 时 tracker / detector 路由保持一致；tracking off 时
        # tracker 全关，但 detector 仍按当前活动路保持，用于显示检测框。
        self.set_detector_state(short, long)
        if not self.tracking_enabled:
            short = False
            long = False
        self.set_tracker_state(short, long)
        # Auto 模式下状态机直接调用 set_camera_state() 完成切换；
        # 这里同步发布 active 路由，确保地面端 UI 绿框跟随状态机更新。
        self.publish_active_route()

    def publish_tracking_state(self):
        self.pub_tracking_state.publish(Bool(data=self.tracking_enabled))

    def publish_camera_mode_state(self):
        self.pub_camera_mode_state.publish(String(data=self.camera_mode))

    def publish_area_thresh_to_short_state(self):
        self.pub_area_thresh_to_short_state.publish(Float32(data=float(self.AREA_THRESH_TO_SHORT)))

    def publish_target_state(self, force=False):
        self.pub_target_state.publish(Int32(data=int(self.target_state)))

    def publish_gimbal_auto_switch_state(self, force=False):
        enabled = bool(self.gimbal_auto_switch_enabled)
        if not force and self.last_published_gimbal_auto_switch_state == enabled:
            return
        self.last_published_gimbal_auto_switch_state = enabled
        self.pub_gimbal_auto_switch_state.publish(Bool(data=enabled))

    def publish_gimbal_control_mode(self, mode, force=False):
        mode = str(mode).strip().lower()
        if mode not in ("target", "keyboard", "heading"):
            return
        if not force and self.last_gimbal_mode_command == mode:
            return
        self.last_gimbal_mode_command = mode
        self.pub_gimbal_control_mode.publish(String(data=mode))

    def forward_gimbal_control_mode_request(self, mode, force=False, disable_auto_switch=False):
        mode = normalize_gimbal_control_mode(mode)
        if not mode:
            return
        if disable_auto_switch and self.gimbal_auto_switch_enabled:
            self.gimbal_auto_switch_enabled = False
            self.publish_gimbal_auto_switch_state(force=True)
        if mode == "keyboard":
            self.latest_gimbal_control_mode_state = "keyboard"
        elif self.latest_gimbal_control_mode_state == "keyboard":
            self.latest_gimbal_control_mode_state = mode
        self.publish_gimbal_control_mode(mode, force=force)
        if mode != "keyboard" and self.gimbal_auto_switch_enabled:
            self.apply_gimbal_auto_switch(force=True)

    def apply_gimbal_auto_switch(self, force=False):
        self.publish_gimbal_auto_switch_state()
        if not self.gimbal_auto_switch_enabled:
            return
        if self.latest_gimbal_control_mode_state == "keyboard":
            return

        state = int(self.target_state)
        if state == self.target_state_lost_value:
            self.publish_gimbal_control_mode("heading", force=force)
        elif state >= self.target_state_target_min_value:
            self.publish_gimbal_control_mode("target", force=force)

    def handle_target_state_change(self, old_state, new_state):
        self.apply_gimbal_auto_switch()
        if (
            old_state == self.target_state_lost_value
            and new_state >= self.target_state_target_min_value
            and not self.gimbal_auto_switch_enabled
            and self.latest_gimbal_control_mode_state == "target"
        ):
            self.publish_gimbal_control_mode("target", force=True)
        if (
            new_state == self.target_state_lost_value
            and old_state != new_state
            and self.tracking_enabled
            and self.servo_stop_on_target_lost
            and not self.gimbal_auto_switch_enabled
        ):
            self.pub_servo_stop.publish(Empty())

    def active_camera_type(self):
        if self.camera_mode == 'short':
            return 0
        if self.camera_mode == 'long':
            return 1
        return 0 if self.state in [0, 1] else 1

    def publish_active_route(self):
        active = int(self.active_camera_type())
        if self.last_published_active_route == active:
            return
        self.last_published_active_route = active
        self.last_forwarded_target_error_state[active] = None
        self.pub_active_route.publish(Int32(data=active))

    def camera_fov_deg(self, active):
        if int(active) == 1:
            return self.LONG_FOV_X_DEG, self.LONG_FOV_Y_DEG
        return self.SHORT_FOV_X_DEG, self.SHORT_FOV_Y_DEG

    def image_size_for_route(self, active):
        img_wh = self.long_img_wh if int(active) == 1 else self.short_img_wh
        if img_wh is not None:
            return img_wh
        return float(self.IMG_W), float(self.IMG_H)

    def tracking_rect_image_size(self, data):
        if len(data) < 8:
            return None
        try:
            img_w = float(data[6])
            img_h = float(data[7])
        except (TypeError, ValueError):
            return None
        if not math.isfinite(img_w) or not math.isfinite(img_h):
            return None
        if img_w <= 0.0 or img_h <= 0.0:
            return None
        return img_w, img_h

    def tracking_rect_measurement_valid(self, data):
        """Read the optional fused-tracker control-validity flag."""
        if len(data) < 9:
            return True
        try:
            # Single-target fused output has validity at index 8. Multi-target
            # output keeps its established target_id at 8 and appends validity.
            index = 9 if len(data) >= 10 else 8
            return float(data[index]) >= 0.5
        except (TypeError, ValueError, OverflowError):
            return False

    def estimate_uav_distance(self, box, active):
        if box is None or len(box) < 4:
            return None
        img_w, img_h = self.image_size_for_route(active)
        if img_w <= 0 or img_h <= 0 or self.UAV_REAL_SIZE_M <= 0:
            return None

        x, y, box_w, box_h = [float(v) for v in box[:4]]
        if box_w <= 0.0 or box_h <= 0.0:
            return None

        fov_x_deg, fov_y_deg = self.camera_fov_deg(active)
        if fov_x_deg <= 0.0 or fov_y_deg <= 0.0 or fov_x_deg >= 180.0 or fov_y_deg >= 180.0:
            return None

        f_pixel_x = img_w / (2.0 * math.tan(math.radians(fov_x_deg / 2.0)))
        f_pixel_y = img_h / (2.0 * math.tan(math.radians(fov_y_deg / 2.0)))

        if box_w >= box_h:
            depth_z = (self.UAV_REAL_SIZE_M * f_pixel_x) / box_w
        else:
            depth_z = (self.UAV_REAL_SIZE_M * f_pixel_y) / box_h

        x_center = x + box_w * 0.5
        y_center = y + box_h * 0.5
        dx = x_center - img_w * 0.5
        dy = y_center - img_h * 0.5
        distance = depth_z * math.sqrt(1.0 + (dx / f_pixel_x) ** 2 + (dy / f_pixel_y) ** 2)
        if not math.isfinite(distance):
            return None
        return round(distance, self.UAV_DISTANCE_ROUND_DIGITS)

    def publish_uav_distance(self):
        active, tracker_state, box, ts, _ = self.current_target_snapshot()
        distance = None
        if (
            self.tracking_enabled
            and tracker_state == TRACKER_TRACKING
            and self.is_active(ts)
        ):
            distance = self.estimate_uav_distance(box, active)
        if distance is None:
            distance = self.UAV_DISTANCE_INVALID_VALUE
        self.pub_uav_distance.publish(Float32(data=float(distance)))

    def reset_transition_state(self):
        self.match_counter = 0
        self.short_to_long_confirm_count = 0
        self.long_to_short_confirm_count = 0
        self.reset_s2l_shrink_state()
        self.handover_enter_ts = rospy.Time(0)
        self.new_tracker_last_tracking = rospy.Time(0)
        self.cooldown_until = rospy.Time(0)
        self.long_lost_ts = None
        self.both_lost_since = None

    def reset_target_state_counters(self):
        self.target_tracking_count = 0
        self.target_lock_count = 0
        self.target_lost_count = 0

    def reset_target_error_frame_lock(self):
        self.target_error_frame_locker.reset()

    def set_target_state(self, state):
        old_state = int(self.target_state)
        self.target_state = int(state)
        self.publish_target_state()
        if old_state != self.target_state:
            self.handle_target_state_change(old_state, self.target_state)

    def current_target_snapshot(self):
        active = self.active_camera_type()
        if active == 0:
            return active, self.short_state, self.short_box, self.last_short_ts, self.short_seq
        return active, self.long_state, self.long_box, self.last_long_ts, self.long_seq

    def target_error_from_box(self, box, active=None):
        if active is None:
            active = self.active_camera_type()
        img_w, img_h = self.image_size_for_route(active)
        cx, cy = self.box_center(box)
        scale_x = self.TARGET_ERROR_W / img_w if img_w else 1.0
        scale_y = self.TARGET_ERROR_H / img_h if img_h else 1.0
        return (cx - img_w * 0.5) * scale_x, (cy - img_h * 0.5) * scale_y

    def is_target_locked(self, box, active=None):
        err_x, err_y = self.target_error_from_box(box, active)
        return math.hypot(err_x, err_y) <= self.TARGET_LOCK_ERROR_THRESH_PX

    def update_target_state(self):
        if not self.tracking_enabled:
            self.reset_target_state_counters()
            self.target_lost_count = self.TARGET_LOST_CONFIRM_FRAMES
            self.last_target_eval_camera = None
            self.last_target_eval_seq = -1
            self.reset_target_error_frame_lock()
            self.set_target_state(TARGET_LOST)
            self.publish_uav_distance()
            return

        active, tracker_state, box, ts, seq = self.current_target_snapshot()
        if active != self.last_target_eval_camera:
            self.reset_target_state_counters()
            self.last_target_eval_camera = active
            self.last_target_eval_seq = -1

        if not self.is_active(ts):
            self.reset_target_state_counters()
            self.target_lost_count = self.TARGET_LOST_CONFIRM_FRAMES
            self.last_target_eval_seq = seq
            self.reset_target_error_frame_lock()
            self.set_target_state(TARGET_LOST)
            self.publish_uav_distance()
            return

        if seq == self.last_target_eval_seq:
            self.publish_target_state()
            self.publish_uav_distance()
            return
        self.last_target_eval_seq = seq

        has_track = tracker_state == TRACKER_TRACKING and box is not None and len(box) >= 4
        if has_track:
            self.target_lost_count = 0
            self.target_tracking_count += 1
            if self.is_target_locked(box, active):
                self.target_lock_count += 1
            else:
                self.target_lock_count = 0

            if self.target_lock_count >= self.TARGET_LOCK_CONFIRM_FRAMES:
                self.set_target_state(TARGET_LOCKED)
            elif self.target_tracking_count >= self.TARGET_TRACKING_CONFIRM_FRAMES:
                self.set_target_state(TARGET_TRACKING)
            else:
                self.set_target_state(TARGET_FOUND)
            self.publish_uav_distance()
            return

        self.target_tracking_count = 0
        self.target_lock_count = 0
        self.target_lost_count += 1
        self.reset_target_error_frame_lock()
        if self.target_lost_count >= self.TARGET_LOST_CONFIRM_FRAMES:
            self.set_target_state(TARGET_LOST)
        else:
            self.set_target_state(TARGET_FOUND)
        self.publish_uav_distance()

    def set_camera_mode(self, mode):
        mode = normalize_camera_mode(mode, default=self.camera_mode)
        if mode == self.camera_mode:
            self.publish_camera_mode_state()
            self.publish_active_route()
            self.apply_current_state()
            return

        self.camera_mode = mode
        self.reset_transition_state()
        self.reset_target_error_frame_lock()
        if self.camera_mode == 'short':
            self.state = 0
            self.long_box = None
            self.long_state = TRACKER_INIT
            self.last_long_ts = rospy.Time(0)
        elif self.camera_mode == 'long':
            self.state = 2
            self.short_box = None
            self.short_state = TRACKER_INIT
            self.last_short_ts = rospy.Time(0)
        elif self.state not in [0, 2]:
            self.state = 2 if self.initial_camera == 'long' else 0

        self.publish_camera_mode_state()
        self.publish_active_route()
        self.apply_current_state(force=True)

    def apply_current_state(self, force=False):
        short, long = self.route_enable_for_state()
        if not self.tracking_enabled:
            self.set_camera_state(short, long)
            self.publish_active_route()
            self.update_target_state()
            if force:
                self.pub_servo_stop.publish(Empty())
            return

        self.set_camera_state(short, long)
        self.publish_active_route()
        self.update_target_state()

    def cb_tracking_enable(self, msg):
        new_state = bool(msg.data)
        if self.tracking_enabled == new_state:
            self.publish_tracking_state()
            return

        self.tracking_enabled = new_state
        self.publish_tracking_state()
        self.publish_active_route()
        self.reset_target_error_frame_lock()
        self.update_target_state()
        if self.tracking_enabled:
            self.apply_current_state(force=True)
        else:
            self.apply_current_state(force=False)
            self.pub_servo_stop.publish(Empty())

    def cb_camera_mode(self, msg):
        self.set_camera_mode(msg.data)

    def cb_gimbal_control_mode_request(self, msg):
        self.forward_gimbal_control_mode_request(
            msg.data,
            force=True,
            disable_auto_switch=True,
        )

    def cb_gimbal_control_mode_state(self, msg):
        mode = normalize_gimbal_control_mode(msg.data)
        if mode and mode != self.latest_gimbal_control_mode_state:
            if mode != self.last_gimbal_mode_command:
                self.last_gimbal_mode_command = None
            self.latest_gimbal_control_mode_state = mode

    def cb_area_thresh_to_short(self, msg):
        value = float(msg.data)
        if not math.isfinite(value):
            rospy.logwarn("[Manager] Ignored non-finite L->S threshold: %s", value)
            self.publish_area_thresh_to_short_state()
            return

        value = max(0.0, value)
        self.AREA_THRESH_TO_SHORT = value
        self.long_to_short_confirm_count = 0
        self.publish_area_thresh_to_short_state()

    def cb_gimbal_auto_switch(self, msg):
        enabled = bool(msg.data)
        if self.gimbal_auto_switch_enabled == enabled:
            self.publish_gimbal_auto_switch_state(force=True)
            if enabled:
                self.apply_gimbal_auto_switch(force=True)
            return

        self.gimbal_auto_switch_enabled = enabled
        self.publish_gimbal_auto_switch_state(force=True)
        self.apply_gimbal_auto_switch(force=True)

    def is_active(self, ts):
        return (rospy.Time.now() - ts).to_sec() < self.ACTIVE_TIMEOUT

    def is_handover_timeout(self):
        return (rospy.Time.now() - self.handover_enter_ts).to_sec() > self.HANDOVER_TIMEOUT_SEC

    def is_in_cooldown(self):
        return rospy.Time.now() < self.cooldown_until

    def start_cooldown(self):
        self.cooldown_until = rospy.Time.now() + rospy.Duration(self.COOLDOWN_SEC)

    def enter_handover(self):
        self.match_counter             = 0
        self.handover_enter_ts         = rospy.Time.now()
        self.new_tracker_last_tracking = rospy.Time.now()

    def box_area(self, box):
        return box[2] * box[3]
        #return max(box[2], box[3])

    def box_short_side(self, box):
        return max(box[2], box[3])

    def box_long_side(self, box):
        return max(box[2], box[3])

    def box_center(self, box):
        return box[0] + box[2] / 2.0, box[1] + box[3] / 2.0

    def center_distance(self, box_a, box_b):
        ax, ay = self.box_center(box_a)
        bx, by = self.box_center(box_b)
        return math.hypot(bx - ax, by - ay)

    def match_size(self, box_src, box_dst, ratio):
        """面积匹配：检查 dst 面积是否接近 src * ratio^2"""
        area_src = self.box_area(box_src)
        area_dst = self.box_area(box_dst)
        expected = area_src * (ratio ** 2)
        return abs(area_dst - expected) / (expected + 1e-5) < self.MATCH_TOLERANCE

    def is_near_center(self, box, tolerance=None, active=None):
        """检查目标是否大致位于画面中心附近（假设双相机共轴）"""
        if tolerance is None:
            tolerance = self.POSITION_TOLERANCE
        if active is None:
            active = self.active_camera_type()
        img_w, img_h = self.image_size_for_route(active)
        if img_w <= 0.0 or img_h <= 0.0:
            return False
        cx, cy = self.box_center(box)
        return (abs(cx / img_w - 0.5) < tolerance and
                abs(cy / img_h - 0.5) < tolerance)

    def is_s2l_center_close(self, short_box, long_box):
        """短焦→长焦时，允许使用双框中心距离替代严格共轴中心判定。"""
        if self.S2L_CENTER_DIST_THRESH_PX <= 0:
            return False
        return self.center_distance(short_box, long_box) <= self.S2L_CENTER_DIST_THRESH_PX

    def is_same_target(self, box_src, box_dst, ratio, position_tolerance=None, dst_active=None):
        """综合尺寸匹配 + 位置校验，判断两相机是否跟踪同一目标"""
        if not self.match_size(box_src, box_dst, ratio):
            return False
        if not self.is_near_center(box_dst, position_tolerance, active=dst_active):
            return False
        return True

    def update_match_counter(self, matched):
        if matched:
            self.match_counter += 1
        else:
            self.match_counter = 0
        return self.match_counter >= self.SWITCH_FRAMES

    def reset_s2l_shrink_state(self):
        self.s2l_shrink_confirm_count = 0
        self.s2l_prev_short_side = None
        self.s2l_last_short_seq = -1

    def update_s2l_shrink_counter(self, short_side):
        if self.short_seq == self.s2l_last_short_seq:
            return self.s2l_shrink_confirm_count

        self.s2l_last_short_seq = self.short_seq
        if self.s2l_prev_short_side is None:
            self.s2l_shrink_confirm_count = 0
        elif (short_side < self.s2l_prev_short_side if self.S2L_SHRINK_MIN_DELTA_PX <= 0.0
              else (self.s2l_prev_short_side - short_side) >= self.S2L_SHRINK_MIN_DELTA_PX):
            self.s2l_shrink_confirm_count += 1
        else:
            self.s2l_shrink_confirm_count = 0

        self.s2l_prev_short_side = short_side
        return self.s2l_shrink_confirm_count

    # ── 话题回调 ──────────────────────────────────────────────────────────────

    def cb_short_box(self, msg):
        self.short_box     = list(msg.data)
        self.last_short_ts = rospy.Time.now()
        self.short_seq += 1
        self.short_img_wh = self.tracking_rect_image_size(msg.data)
        if len(msg.data) >= 6:
            self.short_state = int(msg.data[5])
        else:
            self.short_state = TRACKER_TRACKING
        if (
            self.short_state == TRACKER_TRACKING
            and not self.tracking_rect_measurement_valid(msg.data)
        ):
            self.short_state = TRACKER_LOST

    def cb_long_box(self, msg):
        self.long_box     = list(msg.data)
        self.last_long_ts = rospy.Time.now()
        self.long_seq += 1
        self.long_img_wh = self.tracking_rect_image_size(msg.data)
        if len(msg.data) >= 6:
            self.long_state = int(msg.data[5])
        else:
            self.long_state = TRACKER_TRACKING
        if (
            self.long_state == TRACKER_TRACKING
            and not self.tracking_rect_measurement_valid(msg.data)
        ):
            self.long_state = TRACKER_LOST

    def cb_short_err(self, msg):
        if self.state in [0, 1]:
            self.publish_final_target_error(msg, 0)

    def cb_long_err(self, msg):
        if self.state in [2, 3]:
            self.publish_final_target_error(msg, 1)

    def publish_final_target_error(self, msg, route):
        try:
            target_error_state = int(round(float(msg.z)))
        except (TypeError, ValueError, OverflowError):
            target_error_state = 1

        route = int(route)
        previous_state = self.last_forwarded_target_error_state.get(route)
        self.last_forwarded_target_error_state[route] = target_error_state

        if target_error_state == 1:
            if not (self.forward_lost_target_error or self.forward_nontracking_target_error):
                return
            # One stop notification per loss transition is enough.  Repeating
            # STOP_TRACKING at the image rate only adds serial traffic.
            if previous_state == 1:
                return
            self.reset_target_error_frame_lock()
            self.pub_final_error.publish(self.final_target_error_msg(msg))
            return

        if target_error_state != 0 and not self.forward_nontracking_target_error:
            return

        out = self.target_error_frame_locker.apply(
            msg,
            route=route,
            tracking_enabled=self.tracking_enabled,
        )
        self.pub_final_error.publish(self.final_target_error_msg(out))

    # ── 主循环 ────────────────────────────────────────────────────────────────

    def loop(self, event):
        if not self.tracking_enabled:
            self.update_target_state()
            return

        if self.camera_mode != 'auto':
            # self.apply_current_state()
            self.update_target_state()
            return

        if not self.is_active(self.last_short_ts):
            self.short_state = TRACKER_INIT
            self.short_box = None
        if not self.is_active(self.last_long_ts):
            self.long_state = TRACKER_INIT
            self.long_box = None

        if   self.state == 0: self._state_short_only()
        elif self.state == 1: self._state_handover_to_long()
        elif self.state == 2: self._state_long_only()
        elif self.state == 3: self._state_handover_to_short()

        self.update_target_state()

        #self._check_and_send_gimbal_home()

    def _check_and_send_gimbal_home(self):
        now = rospy.Time.now()
        both_lost = (self.short_state == TRACKER_INIT and self.long_state == TRACKER_INIT)
        if not both_lost:
            self.both_lost_since = None
            return

        if self.both_lost_since is None:
            self.both_lost_since = now
            return

        lost_dur = (now - self.both_lost_since).to_sec()
        cooldown_dur = (now - self.last_home_cmd_ts).to_sec()
        if lost_dur >= self.BOTH_LOST_HOME_DELAY_SEC and cooldown_dur >= self.HOME_CMD_COOLDOWN_SEC:
            self.pub_gimbal_home.publish(Empty())
            self.last_home_cmd_ts = now

    # ── 状态 0: 仅短焦 ───────────────────────────────────────────────────────

    def _state_short_only(self):
        if self.is_in_cooldown() or self.short_state != TRACKER_TRACKING:
            self.short_to_long_confirm_count = 0
            self.reset_s2l_shrink_state()
            return

        if not self.short_box:
            self.short_to_long_confirm_count = 0
            self.reset_s2l_shrink_state()
            return

        short_side = self.box_short_side(self.short_box)
        shrink_count = self.update_s2l_shrink_counter(short_side)
        if short_side < self.AREA_THRESH_TO_LONG:
            self.short_to_long_confirm_count += 1
            if (self.short_to_long_confirm_count >= self.SWITCH_AREA_CONFIRM_FRAMES and
                    shrink_count >= self.S2L_SHRINK_CONFIRM_FRAMES):
                area_confirm_count = self.short_to_long_confirm_count
                self.short_to_long_confirm_count = 0
                self.reset_s2l_shrink_state()
                self.state = 1
                self.enter_handover()
                self.set_camera_state(True, True)
        else:
            self.short_to_long_confirm_count = 0

    # ── 状态 1: 过渡到长焦 ───────────────────────────────────────────────────

    def _state_handover_to_long(self):
        # 超时 → 放弃，回退短焦 + 冷却
        if self.is_handover_timeout():
            self.state = 0
            self.set_camera_state(True, False)
            self.start_cooldown()
            return

        # 短焦丢失到 INIT → 放弃 + 冷却（防止 INIT 后短边仍小立刻重触发）
        if self.short_state == TRACKER_INIT:
            self.state = 0
            self.set_camera_state(True, False)
            self.match_counter = 0
            self.start_cooldown()
            return

        if self.long_state == TRACKER_TRACKING:
            self.new_tracker_last_tracking = rospy.Time.now()
            if self.short_state == TRACKER_TRACKING and self.short_box and self.long_box:
                # 双方都在 TRACKING：
                # 先保证长短焦尺寸匹配，再允许“长焦靠近画面中心”或
                # “长短焦中心距离足够近”两种方式中的任意一种完成确认。
                size_ok = self.match_size(self.short_box, self.long_box, self.ZOOM_RATIO)
                near_center_ok = self.is_near_center(self.long_box, active=1)
                center_dist_ok = self.is_s2l_center_close(self.short_box, self.long_box)
                matched = size_ok and (near_center_ok or center_dist_ok)
            elif self.long_box:
                # 短焦暂时 LOST 但长焦在跟踪 → 至少校验长焦目标在画面中心
                matched = self.is_near_center(self.long_box, active=1)
            else:
                matched = False
            if self.update_match_counter(matched):
                self.state = 2
                self.set_camera_state(False, True)
        else:
            lost_dur = (rospy.Time.now() - self.new_tracker_last_tracking).to_sec()
            if lost_dur > self.HANDOVER_LOST_TIMEOUT:
                self.state = 0
                self.set_camera_state(True, False)
                self.start_cooldown()

    # ── 状态 2: 仅长焦 ───────────────────────────────────────────────────────

    def _state_long_only(self):
        # 长焦异常（LOST/INIT）：
        # 1) 先给长焦一段重检窗口（仅长焦开启）
        # 2) 超时后再启动短焦后备搜索
        if self.long_state in [TRACKER_LOST, TRACKER_INIT]:
            if self.long_lost_ts is None:
                self.long_lost_ts = rospy.Time.now()
            lost_dur = (rospy.Time.now() - self.long_lost_ts).to_sec()
            if lost_dur <= self.LONG_LOST_FALLBACK_SEC:
                # 长焦优先重检阶段：确保只开长焦，不进入短焦搜索
                self.set_camera_state(False, True)
                self.long_to_short_confirm_count = 0
                return

            if not self.is_in_cooldown():
                self.long_lost_ts = None
                self.state = 3
                self.enter_handover()
                self.set_camera_state(True, True)
            self.long_to_short_confirm_count = 0
            return

        # TRACKING → 重置 LOST 计时
        self.long_lost_ts = None

        if self.is_in_cooldown():
            self.long_to_short_confirm_count = 0
            return

        if self.long_box and self.box_long_side(self.long_box) > self.AREA_THRESH_TO_SHORT:
            self.long_to_short_confirm_count += 1
            if self.long_to_short_confirm_count >= self.SWITCH_AREA_CONFIRM_FRAMES:
                self.long_to_short_confirm_count = 0
                self.state = 3
                self.enter_handover()
                self.set_camera_state(True, True)
        else:
            self.long_to_short_confirm_count = 0

    # ── 状态 3: 过渡到短焦 ───────────────────────────────────────────────────

    def _state_handover_to_short(self):
        # 超时 → 回退到仍然存活的相机 + 冷却
        if self.is_handover_timeout():
            if self.long_state in [TRACKER_TRACKING, TRACKER_LOST]:
                self.state = 2
                self.set_camera_state(False, True)
                self.start_cooldown()
            else:
                self.state = 0
                self.set_camera_state(True, False)
                self.start_cooldown()
            return

        if self.short_state == TRACKER_TRACKING:
            self.new_tracker_last_tracking = rospy.Time.now()
            if self.long_state == TRACKER_TRACKING and self.short_box and self.long_box:
                # 双方都在 TRACKING → 做尺寸校验 + 放宽后的短焦位置校验
                matched = self.is_same_target(
                    self.long_box,
                    self.short_box,
                    1.0 / self.ZOOM_RATIO,
                    self.L2S_POSITION_TOLERANCE,
                    dst_active=0,
                )
            elif self.short_box:
                # 长焦暂时 LOST 但短焦在跟踪 → 至少通过放宽后的短焦中心校验
                matched = self.is_near_center(self.short_box, self.L2S_POSITION_TOLERANCE, active=0)
            else:
                matched = False
            if self.update_match_counter(matched):
                self.state = 0
                self.set_camera_state(True, False)
        else:
            lost_dur = (rospy.Time.now() - self.new_tracker_last_tracking).to_sec()
            if lost_dur > self.HANDOVER_LOST_TIMEOUT:
                if self.long_state in [TRACKER_TRACKING, TRACKER_LOST]:
                    self.state = 2
                    self.set_camera_state(False, True)
                    self.start_cooldown()
                else:
                    self.state = 0
                    self.set_camera_state(True, False)
                    self.start_cooldown()


if __name__ == '__main__':
    CameraManager()
    rospy.spin()
