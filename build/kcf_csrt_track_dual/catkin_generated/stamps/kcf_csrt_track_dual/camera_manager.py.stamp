#!/usr/bin/env python3
import math

import rospy
from geometry_msgs.msg import Point, Quaternion
from std_msgs.msg import Float32, Float32MultiArray, Bool, Empty, Int32, String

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

        # 相机图像的原始分辨率（像素）。
        # 必须与跟踪器发布的 tracking_rect 坐标系一致（原始图像尺寸）。
        # 用于归一化目标中心位置，判断新相机的目标是否在画面中心附近。
        self.IMG_W = rospy.get_param('~image_width', 1920)
        self.IMG_H = rospy.get_param('~image_height', 1080)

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
            '~tracking_enable_topic', '/control/tracking_enable'
        )
        self.tracking_state_topic = rospy.get_param(
            '~tracking_state_topic', '/control/tracking_enabled_state'
        )
        self.active_route_topic = rospy.get_param(
            '~active_route_topic', '/control/active_camera_type'
        )
        self.camera_mode_topic = rospy.get_param(
            '~camera_mode_topic', '/control/camera_mode'
        )
        self.camera_mode_state_topic = rospy.get_param(
            '~camera_mode_state_topic', '/control/camera_mode_state'
        )
        self.area_thresh_to_short_topic = rospy.get_param(
            '~area_thresh_to_short_topic', '/control/area_thresh_to_short'
        )
        self.area_thresh_to_short_state_topic = rospy.get_param(
            '~area_thresh_to_short_state_topic', '/control/area_thresh_to_short_state'
        )
        self.target_state_topic = rospy.get_param(
            '~target_state_topic', '/control/target_state'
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
        self.servo_stop_topic = rospy.get_param(
            '~servo_stop_topic', '/control/servo_stop'
        )
        self.detector_enable_topic_short = rospy.get_param(
            '~detector_enable_topic_short', '/tracker_short/detector_enable'
        )
        self.detector_enable_topic_long = rospy.get_param(
            '~detector_enable_topic_long', '/tracker_long/detector_enable'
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

        # 过渡/冷却计时
        self.handover_enter_ts         = rospy.Time(0)
        self.new_tracker_last_tracking = rospy.Time(0)
        self.cooldown_until            = rospy.Time(0)

        # LONG_ONLY 下长焦 LOST 开始时间，用于 LONG_LOST_FALLBACK_SEC 计时
        self.long_lost_ts = None
        self.both_lost_since = None
        self.last_home_cmd_ts = rospy.Time(0)
        self.last_published_active_route = None
        self.target_state = TARGET_LOST
        self.last_published_target_state = None
        self.target_tracking_count = 0
        self.target_lock_count = 0
        self.target_lost_count = self.TARGET_LOST_CONFIRM_FRAMES
        self.last_target_eval_camera = None
        self.last_target_eval_seq = -1

        # ════════════════════════════════════════════════════════════════
        #  ROS 接口
        # ════════════════════════════════════════════════════════════════

        self.pub_tracker_enable_short = rospy.Publisher('/tracker_short/enable', Bool, queue_size=1, latch=True)
        self.pub_tracker_enable_long  = rospy.Publisher('/tracker_long/enable',  Bool, queue_size=1, latch=True)
        self.pub_detector_enable_short = rospy.Publisher(
            self.detector_enable_topic_short, Bool, queue_size=1, latch=True
        )
        self.pub_detector_enable_long = rospy.Publisher(
            self.detector_enable_topic_long, Bool, queue_size=1, latch=True
        )
        self.pub_final_error  = rospy.Publisher('/gimbal/target_error',  Quaternion, queue_size=10)
        self.pub_gimbal_home  = rospy.Publisher('/gimbal/home', Empty, queue_size=1, latch=False)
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

        rospy.Subscriber('/tracker_short/tracking_rect',         Float32MultiArray, self.cb_short_box)
        rospy.Subscriber('/tracker_long/tracking_rect',          Float32MultiArray, self.cb_long_box)
        rospy.Subscriber('/tracker_short/target_error_internal', Quaternion,             self.cb_short_err)
        rospy.Subscriber('/tracker_long/target_error_internal',  Quaternion,             self.cb_long_err)
        rospy.Subscriber(self.tracking_enable_topic, Bool, self.cb_tracking_enable)
        rospy.Subscriber(self.camera_mode_topic, String, self.cb_camera_mode)
        rospy.Subscriber(self.area_thresh_to_short_topic, Float32, self.cb_area_thresh_to_short)

        rospy.sleep(1.0)
        self.publish_tracking_state()
        self.publish_camera_mode_state()
        self.publish_area_thresh_to_short_state()
        self.publish_active_route()
        self.publish_target_state(force=True)
        self.apply_current_state(force=True)
        rospy.loginfo(
            "Camera Manager Started. Initial: %s, mode: %s, tracking: %s",
            self.initial_camera.upper(),
            self.camera_mode.upper(),
            "ENABLED" if self.tracking_enabled else "DISABLED",
        )

        rospy.Timer(rospy.Duration(0.033), self.loop)

    # ── 工具函数 ──────────────────────────────────────────────────────────────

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
        if not force and self.last_published_target_state == self.target_state:
            return
        self.last_published_target_state = self.target_state
        self.pub_target_state.publish(Int32(data=int(self.target_state)))
        rospy.loginfo(
            "[Manager] Target state -> %s (%d)",
            TARGET_STATE_NAMES.get(self.target_state, "UNKNOWN"),
            self.target_state,
        )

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
        self.pub_active_route.publish(Int32(data=active))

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

    def set_target_state(self, state):
        self.target_state = int(state)
        self.publish_target_state()

    def current_target_snapshot(self):
        active = self.active_camera_type()
        if active == 0:
            return active, self.short_state, self.short_box, self.last_short_ts, self.short_seq
        return active, self.long_state, self.long_box, self.last_long_ts, self.long_seq

    def target_error_from_box(self, box):
        cx, cy = self.box_center(box)
        scale_x = self.TARGET_ERROR_W / float(self.IMG_W) if self.IMG_W else 1.0
        scale_y = self.TARGET_ERROR_H / float(self.IMG_H) if self.IMG_H else 1.0
        return (cx - self.IMG_W * 0.5) * scale_x, (cy - self.IMG_H * 0.5) * scale_y

    def is_target_locked(self, box):
        err_x, err_y = self.target_error_from_box(box)
        return math.hypot(err_x, err_y) <= self.TARGET_LOCK_ERROR_THRESH_PX

    def update_target_state(self):
        if not self.tracking_enabled:
            self.reset_target_state_counters()
            self.target_lost_count = self.TARGET_LOST_CONFIRM_FRAMES
            self.last_target_eval_camera = None
            self.last_target_eval_seq = -1
            self.set_target_state(TARGET_LOST)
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
            self.set_target_state(TARGET_LOST)
            return

        if seq == self.last_target_eval_seq:
            self.publish_target_state()
            return
        self.last_target_eval_seq = seq

        has_track = tracker_state == TRACKER_TRACKING and box is not None and len(box) >= 4
        if has_track:
            self.target_lost_count = 0
            self.target_tracking_count += 1
            if self.is_target_locked(box):
                self.target_lock_count += 1
            else:
                self.target_lock_count = 0

            if self.target_lock_count >= self.TARGET_LOCK_CONFIRM_FRAMES:
                self.set_target_state(TARGET_LOCKED)
            elif self.target_tracking_count >= self.TARGET_TRACKING_CONFIRM_FRAMES:
                self.set_target_state(TARGET_TRACKING)
            else:
                self.set_target_state(TARGET_FOUND)
            return

        self.target_tracking_count = 0
        self.target_lock_count = 0
        self.target_lost_count += 1
        if self.target_lost_count >= self.TARGET_LOST_CONFIRM_FRAMES:
            self.set_target_state(TARGET_LOST)
        else:
            self.set_target_state(TARGET_FOUND)

    def set_camera_mode(self, mode):
        mode = normalize_camera_mode(mode, default=self.camera_mode)
        if mode == self.camera_mode:
            self.publish_camera_mode_state()
            self.publish_active_route()
            self.apply_current_state()
            return

        self.camera_mode = mode
        self.reset_transition_state()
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
        rospy.loginfo("[Manager] Camera mode -> %s", self.camera_mode.upper())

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
        self.update_target_state()
        if self.tracking_enabled:
            rospy.loginfo("[Manager] Tracking enabled.")
            self.apply_current_state(force=True)
        else:
            rospy.logwarn(
                "[Manager] Tracking disabled. Turning tracker routes off, keeping detector route policy, "
                "and stopping servo."
            )
            self.apply_current_state(force=False)
            self.pub_servo_stop.publish(Empty())

    def cb_camera_mode(self, msg):
        self.set_camera_mode(msg.data)

    def cb_area_thresh_to_short(self, msg):
        value = float(msg.data)
        if not math.isfinite(value):
            rospy.logwarn("[Manager] Ignored non-finite L->S threshold: %s", value)
            self.publish_area_thresh_to_short_state()
            return

        value = max(0.0, value)
        old_value = float(self.AREA_THRESH_TO_SHORT)
        self.AREA_THRESH_TO_SHORT = value
        self.long_to_short_confirm_count = 0
        self.publish_area_thresh_to_short_state()
        rospy.loginfo("[Manager] L->S threshold %.1f -> %.1f", old_value, value)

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
        return min(box[2], box[3])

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

    def is_near_center(self, box, tolerance=None):
        """检查目标是否大致位于画面中心附近（假设双相机共轴）"""
        if tolerance is None:
            tolerance = self.POSITION_TOLERANCE
        cx, cy = self.box_center(box)
        return (abs(cx / self.IMG_W - 0.5) < tolerance and
                abs(cy / self.IMG_H - 0.5) < tolerance)

    def is_s2l_center_close(self, short_box, long_box):
        """短焦→长焦时，允许使用双框中心距离替代严格共轴中心判定。"""
        if self.S2L_CENTER_DIST_THRESH_PX <= 0:
            return False
        return self.center_distance(short_box, long_box) <= self.S2L_CENTER_DIST_THRESH_PX

    def is_same_target(self, box_src, box_dst, ratio, position_tolerance=None):
        """综合尺寸匹配 + 位置校验，判断两相机是否跟踪同一目标"""
        if not self.match_size(box_src, box_dst, ratio):
            return False
        if not self.is_near_center(box_dst, position_tolerance):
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
        if len(msg.data) >= 6:
            self.short_state = int(msg.data[5])
        else:
            self.short_state = TRACKER_TRACKING

    def cb_long_box(self, msg):
        self.long_box     = list(msg.data)
        self.last_long_ts = rospy.Time.now()
        self.long_seq += 1
        if len(msg.data) >= 6:
            self.long_state = int(msg.data[5])
        else:
            self.long_state = TRACKER_TRACKING

    def cb_short_err(self, msg):
        if self.state in [0, 1]:
            self.pub_final_error.publish(msg)

    def cb_long_err(self, msg):
        if self.state in [2, 3]:
            self.pub_final_error.publish(msg)

    # ── 主循环 ────────────────────────────────────────────────────────────────

    def loop(self, event):
        if not self.tracking_enabled:
            self.update_target_state()
            return

        if self.camera_mode != 'auto':
            self.apply_current_state()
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
            rospy.logwarn("[Manager] Both trackers INIT for %.1fs, sent gimbal home.", lost_dur)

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
                rospy.loginfo(
                    "[S->L] Trigger: short_side=%.0f < %.0f for %d/%d frames and shrinking %d/%d frames, handover start",
                    short_side,
                    self.AREA_THRESH_TO_LONG,
                    area_confirm_count,
                    self.SWITCH_AREA_CONFIRM_FRAMES,
                    shrink_count,
                    self.S2L_SHRINK_CONFIRM_FRAMES,
                )
        else:
            self.short_to_long_confirm_count = 0

    # ── 状态 1: 过渡到长焦 ───────────────────────────────────────────────────

    def _state_handover_to_long(self):
        # 超时 → 放弃，回退短焦 + 冷却
        if self.is_handover_timeout():
            self.state = 0
            self.set_camera_state(True, False)
            self.start_cooldown()
            rospy.logwarn("[S->L] Timeout (%.1fs). Fallback SHORT, cooldown %.1fs.",
                          self.HANDOVER_TIMEOUT_SEC, self.COOLDOWN_SEC)
            return

        # 短焦丢失到 INIT → 放弃 + 冷却（防止 INIT 后短边仍小立刻重触发）
        if self.short_state == TRACKER_INIT:
            self.state = 0
            self.set_camera_state(True, False)
            self.match_counter = 0
            self.start_cooldown()
            rospy.logwarn("[S->L] SHORT lost during handover, abort. Cooldown %.1fs.", self.COOLDOWN_SEC)
            return

        if self.long_state == TRACKER_TRACKING:
            self.new_tracker_last_tracking = rospy.Time.now()
            if self.short_state == TRACKER_TRACKING and self.short_box and self.long_box:
                # 双方都在 TRACKING：
                # 先保证长短焦尺寸匹配，再允许“长焦靠近画面中心”或
                # “长短焦中心距离足够近”两种方式中的任意一种完成确认。
                size_ok = self.match_size(self.short_box, self.long_box, self.ZOOM_RATIO)
                near_center_ok = self.is_near_center(self.long_box)
                center_dist_ok = self.is_s2l_center_close(self.short_box, self.long_box)
                matched = size_ok and (near_center_ok or center_dist_ok)
            elif self.long_box:
                # 短焦暂时 LOST 但长焦在跟踪 → 至少校验长焦目标在画面中心
                matched = self.is_near_center(self.long_box)
            else:
                matched = False
            if self.update_match_counter(matched):
                self.state = 2
                self.set_camera_state(False, True)
                rospy.loginfo("[S->L] Confirmed: LONG MODE Active. (%d matched frames)", self.SWITCH_FRAMES)
        else:
            lost_dur = (rospy.Time.now() - self.new_tracker_last_tracking).to_sec()
            if lost_dur > self.HANDOVER_LOST_TIMEOUT:
                self.state = 0
                self.set_camera_state(True, False)
                self.start_cooldown()
                rospy.logwarn("[S->L] LONG stuck %s for %.1fs. Abort, cooldown %.1fs.",
                              STATE_NAMES.get(self.long_state, "?"), lost_dur, self.COOLDOWN_SEC)

    # ── 状态 2: 仅长焦 ───────────────────────────────────────────────────────

    def _state_long_only(self):
        # 长焦异常（LOST/INIT）：
        # 1) 先给长焦一段重检窗口（仅长焦开启）
        # 2) 超时后再启动短焦后备搜索
        if self.long_state in [TRACKER_LOST, TRACKER_INIT]:
            if self.long_lost_ts is None:
                self.long_lost_ts = rospy.Time.now()
                rospy.logwarn("[L] LONG entered %s. Keep LONG-only reacquire for up to %.1fs.",
                              STATE_NAMES.get(self.long_state, "?"), self.LONG_LOST_FALLBACK_SEC)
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
                rospy.logwarn("[L] LONG still %s for %.1fs. Starting fallback handover to SHORT.",
                              STATE_NAMES.get(self.long_state, "?"), lost_dur)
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
                rospy.loginfo("[L->S] Trigger: long_side=%.0f > %.0f, handover start",
                              self.box_long_side(self.long_box), self.AREA_THRESH_TO_SHORT)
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
                rospy.logwarn("[L->S] Timeout. LONG alive, stay LONG. Cooldown %.1fs.", self.COOLDOWN_SEC)
            else:
                self.state = 0
                self.set_camera_state(True, False)
                self.start_cooldown()
                rospy.logwarn("[L->S] Timeout. Both lost! Fallback SHORT. Cooldown %.1fs.", self.COOLDOWN_SEC)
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
                )
            elif self.short_box:
                # 长焦暂时 LOST 但短焦在跟踪 → 至少通过放宽后的短焦中心校验
                matched = self.is_near_center(self.short_box, self.L2S_POSITION_TOLERANCE)
            else:
                matched = False
            if self.update_match_counter(matched):
                self.state = 0
                self.set_camera_state(True, False)
                rospy.loginfo("[L->S] Confirmed: SHORT MODE Active. (%d matched frames)", self.SWITCH_FRAMES)
        else:
            lost_dur = (rospy.Time.now() - self.new_tracker_last_tracking).to_sec()
            if lost_dur > self.HANDOVER_LOST_TIMEOUT:
                if self.long_state in [TRACKER_TRACKING, TRACKER_LOST]:
                    self.state = 2
                    self.set_camera_state(False, True)
                    self.start_cooldown()
                    rospy.logwarn("[L->S] SHORT stuck %s for %.1fs. Back to LONG. Cooldown %.1fs.",
                                  STATE_NAMES.get(self.short_state, "?"), lost_dur, self.COOLDOWN_SEC)
                else:
                    self.state = 0
                    self.set_camera_state(True, False)
                    self.start_cooldown()
                    rospy.logwarn("[L->S] Both lost. Fallback SHORT. Cooldown %.1fs.", self.COOLDOWN_SEC)


if __name__ == '__main__':
    CameraManager()
    rospy.spin()
