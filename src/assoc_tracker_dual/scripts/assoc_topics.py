#!/usr/bin/env python3
"""System topic contract shared by tracker, gimbal, and RTP bridge nodes.

The intent is to keep external interfaces stable while keeping route-local
implementation details under /tracker_short and /tracker_long.
"""

from dataclasses import dataclass, field


@dataclass(frozen=True)
class CameraTopics:
    # 短焦相机原始图像输入。
    short_image_raw: str = "/camera0/camera_node/image_raw"
    # 长焦相机原始图像输入。
    long_image_raw: str = "/camera1/camera_node/image_raw"


@dataclass(frozen=True)
class RelayTopics:
    # 短焦原始图像中继输出。
    short_image_raw: str = "/relay/camera0/image_raw"
    # 长焦原始图像中继输出。
    long_image_raw: str = "/relay/camera1/image_raw"


@dataclass(frozen=True)
class FlightTopics:
    # 云台当前姿态角反馈。
    frame_angles: str = "/flight/frame_angles_p"
    # 兼容旧命名，仅用于迁移期 remap 或诊断。
    legacy_frame_angles: str = "/flight/frame_angles"
    # 云台姿态角速度/视线角速度反馈。
    dframe_angles: str = "/flight/dframe_angles"


@dataclass(frozen=True)
class GimbalTopics:
    # 云台速度控制指令。
    cmd_vel: str = "/gimbal/cmd_vel"
    # 云台归中指令。
    home: str = "/gimbal/home"
    # 送给云台闭环的最终目标脱靶量。
    target_error: str = "/gimbal/target_error"


@dataclass(frozen=True)
class ControlTopics:
    # 云台伺服使能控制。
    servo_enable: str = "/control/servo_enable"
    # 伺服停止指令。
    servo_stop: str = "/control/servo_stop"
    # 云台伺服使能状态回传。
    servo_state: str = "/control/servo_enabled_state"
    # 全局跟踪使能控制。
    tracking_enable: str = "/control/tracking_enable"
    # 全局跟踪使能状态回传。
    tracking_state: str = "/control/tracking_enabled_state"
    # 当前实际生效的相机路由。
    active_route: str = "/control/active_camera_type"
    # 长短焦模式控制，支持 short/long/auto。
    camera_mode: str = "/control/camera_mode"
    # 长短焦模式状态回传。
    camera_mode_state: str = "/control/camera_mode_state"
    # 长焦切短焦阈值的在线调整入口。
    area_thresh_to_short: str = "/control/area_thresh_to_short"
    # 长焦切短焦阈值状态回传。
    area_thresh_to_short_state: str = "/control/area_thresh_to_short_state"
    # 全局目标状态，0=丢失，1=发现，2=跟踪，3=锁定。
    target_state: str = "/control/target_state"
    # 全局检测使能控制。
    detection_enable: str = "/control/detection_enable"
    # 全局检测使能状态回传。
    detection_state: str = "/control/detection_enabled_state"
    # 帧日志开关控制。
    frame_logging_enable: str = "/control/frame_logging_enable"
    # 帧日志开关状态回传。
    frame_logging_state: str = "/control/frame_logging_enabled_state"
    # 视频录制开关控制。
    video_recording_enable: str = "/control/video_recording_enable"
    # 视频录制开关状态回传。
    video_recording_state: str = "/control/video_recording_enabled_state"
    # 云台控制模式外部请求，支持 target/keyboard/heading，由 camera_manager 接管。
    gimbal_control_mode: str = "/control/gimbal_control_mode"
    # camera_manager 转发给伺服控制节点的内部云台模式命令。
    gimbal_control_mode_command: str = "/control/gimbal_control_mode_cmd"
    # 云台控制模式状态回传。
    gimbal_control_mode_state: str = "/control/gimbal_control_mode_state"
    # 云台 target/heading 自动切换开关。
    gimbal_auto_switch: str = "/control/gimbal_auto_switch"
    # 云台 target/heading 自动切换开关状态回传。
    gimbal_auto_switch_state: str = "/control/gimbal_auto_switch_state"
    # 云台跟踪环参数设置。
    tracking_loop_params: str = "/control/gimbal_tracking_loop_params"
    # 云台跟踪环参数状态回传。
    tracking_loop_params_state: str = "/control/gimbal_tracking_loop_params_state"
    # 当前估计的无人机/目标距离。
    uav_distance: str = "/control/uav_distance"


@dataclass(frozen=True)
class RouteTopics:
    # 路由名称，short 或 long。
    name: str
    # 该路由的相机原始图像输入。
    image_raw: str
    # 该路由 YOLO 检测框输出。
    detections: str
    # 该路由 tracker 使能控制。
    tracker_enable: str
    # 该路由 detector 使能控制。
    detector_enable: str
    # 该路由 detector 使能状态回传。
    detector_state: str
    # 该路由主目标跟踪框输出。
    tracking_rect: str
    # 该路由内部目标脱靶量输出。
    target_error_internal: str
    # 该路由叠加结果图输出。
    result_image: str
    # 该路由跟踪帧率输出。
    tracking_fps: str
    # tracker 私有命名空间下的使能话题名。
    local_enable: str = "enable"
    # tracker 私有命名空间下的跟踪框话题名。
    local_tracking_rect: str = "tracking_rect"
    # tracker 私有命名空间下的内部脱靶量话题名。
    local_target_error_internal: str = "target_error_internal"
    # tracker 私有命名空间下的结果图话题名。
    local_result_image: str = "result_image"
    # tracker 私有命名空间下的结果帧率话题名。
    local_result_fps: str = "result_fps"
    # tracker 私有命名空间下的检测路由使能话题名。
    local_detector_enable: str = "detector_enable"
    # tracker 私有命名空间下的检测路由状态话题名。
    local_detector_state: str = "detection_enabled_state"


@dataclass(frozen=True)
class DetectionStageTopics:
    # 短焦高分辨率检测使能控制。
    short_high_enable: str = "/tracker_short/detector_enable_high"
    # 短焦低分辨率/ROI 检测使能控制。
    short_low_enable: str = "/tracker_short/detector_enable_low"
    # 长焦高分辨率检测使能控制。
    long_high_enable: str = "/tracker_long/detector_enable_high"
    # 长焦低分辨率/ROI 检测使能控制。
    long_low_enable: str = "/tracker_long/detector_enable_low"
    # 短焦高分辨率检测输出。
    short_high: str = "/yolov5/detections0_high"
    # 短焦低分辨率/ROI 检测输出。
    short_low: str = "/yolov5/detections0_low"
    # 长焦高分辨率检测输出。
    long_high: str = "/yolov5/detections1_high"
    # 长焦低分辨率/ROI 检测输出。
    long_low: str = "/yolov5/detections1_low"
    # 短焦低分辨率 ROI 图像输出。
    short_roi_image: str = "/tracker_short/low_roi_image"
    # 长焦低分辨率 ROI 图像输出。
    long_roi_image: str = "/tracker_long/low_roi_image"
    # 短焦低分辨率 ROI 元信息输出。
    short_roi_meta: str = "/tracker_short/low_roi_meta"
    # 长焦低分辨率 ROI 元信息输出。
    long_roi_meta: str = "/tracker_long/low_roi_meta"


@dataclass(frozen=True)
class SystemTopics:
    # 相机输入话题组。
    cameras: CameraTopics = field(default_factory=CameraTopics)
    # 原始图像中继话题组。
    relay: RelayTopics = field(default_factory=RelayTopics)
    # 飞控/云台姿态反馈话题组。
    flight: FlightTopics = field(default_factory=FlightTopics)
    # 云台控制话题组。
    gimbal: GimbalTopics = field(default_factory=GimbalTopics)
    # 地面站和状态机控制话题组。
    control: ControlTopics = field(default_factory=ControlTopics)
    # 短焦路由话题组。
    short: RouteTopics = field(
        default_factory=lambda: RouteTopics(
            name="short",
            image_raw=CameraTopics.short_image_raw,
            detections="/yolov5/detections0",
            tracker_enable="/tracker_short/enable",
            detector_enable="/tracker_short/detector_enable",
            detector_state="/tracker_short/detection_enabled_state",
            tracking_rect="/tracker_short/tracking_rect",
            target_error_internal="/tracker_short/target_error_internal",
            result_image="/tracker_short/result_image",
            tracking_fps="/tracker_short/tracking_fps",
        )
    )
    # 长焦路由话题组。
    long: RouteTopics = field(
        default_factory=lambda: RouteTopics(
            name="long",
            image_raw=CameraTopics.long_image_raw,
            detections="/yolov5/detections1",
            tracker_enable="/tracker_long/enable",
            detector_enable="/tracker_long/detector_enable",
            detector_state="/tracker_long/detection_enabled_state",
            tracking_rect="/tracker_long/tracking_rect",
            target_error_internal="/tracker_long/target_error_internal",
            result_image="/tracker_long/result_image",
            tracking_fps="/tracker_long/tracking_fps",
        )
    )
    # 两阶段检测专用话题组。
    detection_stage: DetectionStageTopics = field(default_factory=DetectionStageTopics)


DEFAULT_TOPICS = SystemTopics()
