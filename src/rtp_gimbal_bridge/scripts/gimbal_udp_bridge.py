#!/usr/bin/env python3

import json
import os
import socket
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Quaternion, Twist, Vector3
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, Int32, Int32MultiArray, String

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from rtp_topics import DEFAULT_TOPICS


VALID_CAMERA_MODES = ("short", "long", "auto")
VALID_GIMBAL_CONTROL_MODES = ("target", "keyboard", "heading")
TRACKER_STATE_UNKNOWN = -1
TRACKER_STATE_INIT = 0
TRACKER_STATE_TRACKING = 1
TRACKER_STATE_LOST = 2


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


def normalize_gimbal_control_mode(value, default="target"):
    mode = str(value).strip().lower()
    aliases = {
        "track": "target",
        "tracking": "target",
        "target_error": "target",
        "error": "target",
        "los": "target",
        "manual": "keyboard",
        "key": "keyboard",
        "keys": "keyboard",
        "kb": "keyboard",
        "head": "heading",
        "course": "heading",
        "yaw_heading": "heading",
        "seeker": "heading",
        "pointing": "heading",
        "seeker_pointing": "heading",
    }
    mode = aliases.get(mode, mode)
    return mode if mode in VALID_GIMBAL_CONTROL_MODES else default


def get_bool_param(name, default):
    value = rospy.get_param(name, default)
    return parse_bool_value(value, default)


def parse_bool_value(value, default=False):
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("1", "true", "yes", "on", "enable", "enabled"):
            return True
        if normalized in ("0", "false", "no", "off", "disable", "disabled"):
            return False
    return bool(default)


def normalize_target_route(value, default="active"):
    route = str(value).strip().lower()
    aliases = {
        "s": "short",
        "short_only": "short",
        "short-only": "short",
        "wide": "short",
        "0": "short",
        "l": "long",
        "long_only": "long",
        "long-only": "long",
        "tele": "long",
        "telephoto": "long",
        "1": "long",
        "current": "active",
        "selected": "active",
        "camera": "active",
        "all": "both",
        "global": "both",
    }
    route = aliases.get(route, route)
    return route if route in ("short", "long", "active", "both") else default


def new_tracker_status():
    return {
        "state": TRACKER_STATE_UNKNOWN,
        "state_frames": 0,
        "init_frames": 0,
        "tracking_frames": 0,
        "lost_frames": 0,
        "x": 0.0,
        "y": 0.0,
        "w": 0.0,
        "h": 0.0,
        "conf": 0.0,
        "area": 0.0,
        "last_rect_time": 0.0,
        "err_x": 0.0,
        "err_y": 0.0,
        "err_mag": 0.0,
        "err_lost": 1,
        "err_camera_type": -1,
        "last_error_time": 0.0,
    }


def new_axis_status():
    return {
        "valid": False,
        "x": 0.0,
        "y": 0.0,
        "z": 0.0,
        "last_time": 0.0,
    }


def new_scalar_status():
    return {
        "valid": False,
        "value": 0.0,
        "last_time": 0.0,
    }


def new_tracking_loop_param_set(lens_id=0, p=0, i=0, d=0, integral_limit=50, output_limit=100):
    return {
        "lens_id": int(lens_id),
        "p": int(p),
        "i": int(i),
        "d": int(d),
        "integral_limit": int(integral_limit),
        "output_limit": int(output_limit),
    }


def new_tracking_loop_params():
    return {
        "short": new_tracking_loop_param_set(0),
        "long": new_tracking_loop_param_set(1),
    }


def clamp_int(value, min_value, max_value):
    try:
        parsed = int(round(float(value)))
    except (TypeError, ValueError):
        parsed = int(min_value)
    return max(int(min_value), min(parsed, int(max_value)))


def normalize_tracking_loop_group(value, default="short"):
    group = str(value).strip().lower()
    aliases = {
        "s": "short",
        "short_lens": "short",
        "wide": "short",
        "0": "short",
        "l": "long",
        "long_lens": "long",
        "tele": "long",
        "telephoto": "long",
        "1": "long",
    }
    group = aliases.get(group, group)
    return group if group in ("short", "long") else default


def normalize_tracking_loop_param_set(values, current=None):
    current = current or new_tracking_loop_param_set()
    values = values if isinstance(values, dict) else {}
    return {
        "lens_id": clamp_int(values.get("lens_id", current.get("lens_id", 0)), 0, 3),
        "p": clamp_int(values.get("p", current.get("p", 0)), 0, 10000),
        "i": clamp_int(values.get("i", current.get("i", 0)), 0, 10000),
        "d": clamp_int(values.get("d", current.get("d", 0)), 0, 10000),
        "integral_limit": clamp_int(
            values.get("integral_limit", current.get("integral_limit", 50)),
            0,
            100,
        ),
        "output_limit": clamp_int(
            values.get("output_limit", current.get("output_limit", 100)),
            0,
            100,
        ),
    }


def tracking_loop_group_index(group):
    return 1 if normalize_tracking_loop_group(group) == "long" else 0


def tracking_loop_group_from_index(index):
    return "long" if int(index) == 1 else "short"


def extract_tracking_loop_param_values(payload):
    values = {}
    aliases = {
        "lens_id": ("lens_id", "lens", "camera", "camera_id"),
        "p": ("p", "kp"),
        "i": ("i", "ki"),
        "d": ("d", "kd"),
        "integral_limit": ("integral_limit", "integral", "i_limit", "il"),
        "output_limit": ("output_limit", "output", "o_limit", "ol"),
    }
    for target, keys in aliases.items():
        for key in keys:
            if key in payload:
                values[target] = payload[key]
                break
    return values


class GimbalUdpBridge:
    def __init__(self):
        rospy.init_node("gimbal_udp_bridge", anonymous=False)
        topics = DEFAULT_TOPICS

        self.bind_host = rospy.get_param("~bind_host", "0.0.0.0")
        self.bind_port = int(rospy.get_param("~bind_port", 6000))
        self.command_timeout_sec = float(rospy.get_param("~command_timeout_sec", 0.0))
        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", topics.gimbal.cmd_vel)
        self.home_topic = rospy.get_param("~home_topic", topics.gimbal.home)
        self.servo_enable_topic = rospy.get_param("~servo_enable_topic", topics.control.servo_enable)
        self.servo_stop_topic = rospy.get_param("~servo_stop_topic", topics.control.servo_stop)
        self.servo_state_topic = rospy.get_param("~servo_state_topic", topics.control.servo_state)
        self.tracking_enable_topic = rospy.get_param("~tracking_enable_topic", topics.control.tracking_enable)
        self.tracking_state_topic = rospy.get_param("~tracking_state_topic", topics.control.tracking_state)
        self.detection_enable_topic = rospy.get_param("~detection_enable_topic", topics.control.detection_enable)
        self.detection_state_topic = rospy.get_param("~detection_state_topic", topics.control.detection_state)
        self.frame_logging_enable_topic = rospy.get_param("~frame_logging_enable_topic", topics.control.frame_logging_enable)
        self.frame_logging_state_topic = rospy.get_param("~frame_logging_state_topic", topics.control.frame_logging_state)
        self.video_recording_enable_topic = rospy.get_param("~video_recording_enable_topic", topics.control.video_recording_enable)
        self.video_recording_state_topic = rospy.get_param("~video_recording_state_topic", topics.control.video_recording_state)
        self.camera_mode_topic = rospy.get_param("~camera_mode_topic", topics.control.camera_mode)
        self.camera_mode_state_topic = rospy.get_param("~camera_mode_state_topic", topics.control.camera_mode_state)
        self.area_thresh_to_short_topic = rospy.get_param(
            "~area_thresh_to_short_topic",
            topics.control.area_thresh_to_short,
        )
        self.area_thresh_to_short_state_topic = rospy.get_param(
            "~area_thresh_to_short_state_topic",
            topics.control.area_thresh_to_short_state,
        )
        self.gimbal_control_mode_topic = rospy.get_param(
            "~gimbal_control_mode_topic", topics.control.gimbal_control_mode
        )
        self.gimbal_control_mode_state_topic = rospy.get_param(
            "~gimbal_control_mode_state_topic",
            topics.control.gimbal_control_mode_state,
        )
        self.gimbal_auto_switch_topic = rospy.get_param(
            "~gimbal_auto_switch_topic",
            topics.control.gimbal_auto_switch,
        )
        self.gimbal_auto_switch_state_topic = rospy.get_param(
            "~gimbal_auto_switch_state_topic",
            topics.control.gimbal_auto_switch_state,
        )
        self.tracking_loop_params_topic = rospy.get_param(
            "~tracking_loop_params_topic",
            topics.control.tracking_loop_params,
        )
        self.tracking_loop_params_state_topic = rospy.get_param(
            "~tracking_loop_params_state_topic",
            topics.control.tracking_loop_params_state,
        )
        self.active_route_topic = rospy.get_param("~active_route_topic", topics.control.active_route)
        self.short_target_error_topic = rospy.get_param("~short_target_error_topic", topics.short.target_error_internal)
        self.long_target_error_topic = rospy.get_param("~long_target_error_topic", topics.long.target_error_internal)
        self.short_tracking_rect_topic = rospy.get_param("~short_tracking_rect_topic", topics.short.tracking_rect)
        self.long_tracking_rect_topic = rospy.get_param("~long_tracking_rect_topic", topics.long.tracking_rect)
        self.short_selected_target_id_topic = rospy.get_param(
            "~short_selected_target_id_topic",
            getattr(topics.short, "selected_target_id", "/tracker_short/selected_target_id"),
        )
        self.long_selected_target_id_topic = rospy.get_param(
            "~long_selected_target_id_topic",
            getattr(topics.long, "selected_target_id", "/tracker_long/selected_target_id"),
        )
        self.short_selected_target_id_state_topic = rospy.get_param(
            "~short_selected_target_id_state_topic",
            getattr(
                topics.short,
                "selected_target_id_state",
                "/tracker_short/selected_target_id_state",
            ),
        )
        self.long_selected_target_id_state_topic = rospy.get_param(
            "~long_selected_target_id_state_topic",
            getattr(
                topics.long,
                "selected_target_id_state",
                "/tracker_long/selected_target_id_state",
            ),
        )
        self.short_auto_select_target_topic = rospy.get_param(
            "~short_auto_select_target_topic",
            "/tracker_short/auto_select_target",
        )
        self.long_auto_select_target_topic = rospy.get_param(
            "~long_auto_select_target_topic",
            "/tracker_long/auto_select_target",
        )
        self.short_auto_select_target_state_topic = rospy.get_param(
            "~short_auto_select_target_state_topic",
            "/tracker_short/auto_select_target_state",
        )
        self.long_auto_select_target_state_topic = rospy.get_param(
            "~long_auto_select_target_state_topic",
            "/tracker_long/auto_select_target_state",
        )
        self.short_reset_multi_select_topic = rospy.get_param(
            "~short_reset_multi_select_topic",
            "/tracker_short/reset_multi_select",
        )
        self.long_reset_multi_select_topic = rospy.get_param(
            "~long_reset_multi_select_topic",
            "/tracker_long/reset_multi_select",
        )
        self.los_rate_topic = rospy.get_param("~los_rate_topic", topics.flight.dframe_angles)
        self.frame_angle_topic = rospy.get_param("~frame_angle_topic", topics.flight.frame_angles)
        self.uav_distance_topic = rospy.get_param("~uav_distance_topic", topics.control.uav_distance)
        self.max_packet_size = int(rospy.get_param("~max_packet_size", 2048))

        self.state_lock = threading.Lock()
        self.last_motion_at = None
        self.last_yaw = 0.0
        self.last_pitch = 0.0
        self.servo_enabled = get_bool_param("~initial_servo_enable", False)
        self.tracking_enabled = get_bool_param("~initial_tracking_enable", False)
        self.detection_enabled = get_bool_param("~initial_detection_enable", False)
        self.frame_logging_enabled = get_bool_param("~initial_frame_logging_enable", True)
        self.video_recording_enabled = get_bool_param("~initial_video_recording_enable", False)
        self.initial_camera_mode = normalize_camera_mode(
            rospy.get_param("~initial_camera_mode", "auto")
        )
        self.camera_mode = self.initial_camera_mode
        self.initial_camera_mode_confirmed = False
        self.initial_camera_mode_retry_deadline = time.monotonic() + float(
            rospy.get_param("~initial_camera_mode_retry_sec", 5.0)
        )
        self.area_thresh_to_short = float(rospy.get_param("~initial_area_thresh_to_short", 200.0))
        self.gimbal_control_mode = normalize_gimbal_control_mode(
            rospy.get_param("~initial_gimbal_control_mode", "target")
        )
        self.gimbal_auto_switch_enabled = get_bool_param("~initial_gimbal_auto_switch", False)
        self.auto_select_target = get_bool_param("~initial_auto_select_target", True)
        self.route_auto_select_target = {
            "short": self.auto_select_target,
            "long": self.auto_select_target,
        }
        self.selected_target_id = 0
        self.selected_target_route = "both"
        self.selected_target_routes = ["short", "long"]
        self.selected_target_cmd_id = 0
        self.selected_target_cmd_route = "both"
        self.selected_target_cmd_routes = ["short", "long"]
        self.pending_selected_target_id = 0
        self.pending_selected_target_deadline = 0.0
        self.route_selected_target_id_state = {
            "short": 0,
            "long": 0,
        }
        self.tracking_loop_params = {
            "short": new_tracking_loop_param_set(
                rospy.get_param("~initial_tracking_loop_short_lens_id", 0),
                rospy.get_param("~initial_tracking_loop_short_p", 0),
                rospy.get_param("~initial_tracking_loop_short_i", 0),
                rospy.get_param("~initial_tracking_loop_short_d", 0),
                rospy.get_param("~initial_tracking_loop_short_integral_limit", 50),
                rospy.get_param("~initial_tracking_loop_short_output_limit", 100),
            ),
            "long": new_tracking_loop_param_set(
                rospy.get_param("~initial_tracking_loop_long_lens_id", 1),
                rospy.get_param("~initial_tracking_loop_long_p", 0),
                rospy.get_param("~initial_tracking_loop_long_i", 0),
                rospy.get_param("~initial_tracking_loop_long_d", 0),
                rospy.get_param("~initial_tracking_loop_long_integral_limit", 50),
                rospy.get_param("~initial_tracking_loop_long_output_limit", 100),
            ),
        }
        self.active_camera_type = -1
        self.short_error_fps = 0.0
        self.long_error_fps = 0.0
        self.tracker_status = {
            "short": new_tracker_status(),
            "long": new_tracker_status(),
        }
        self.gimbal_status = {
            "los_rate": new_axis_status(),
            "frame_angle": new_axis_status(),
        }
        self.uav_distance = new_scalar_status()
        self._error_fps_track = {
            "short": {"start": 0.0, "count": 0},
            "long": {"start": 0.0, "count": 0},
        }

        self.cmd_vel_pub = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=10)
        self.home_pub = rospy.Publisher(self.home_topic, Empty, queue_size=1)
        self.servo_enable_pub = rospy.Publisher(self.servo_enable_topic, Bool, queue_size=1, latch=True)
        self.servo_stop_pub = rospy.Publisher(self.servo_stop_topic, Empty, queue_size=1)
        self.tracking_enable_pub = rospy.Publisher(self.tracking_enable_topic, Bool, queue_size=1, latch=True)
        self.detection_enable_pub = rospy.Publisher(self.detection_enable_topic, Bool, queue_size=1, latch=True)
        self.frame_logging_enable_pub = rospy.Publisher(self.frame_logging_enable_topic, Bool, queue_size=1, latch=True)
        self.video_recording_enable_pub = rospy.Publisher(self.video_recording_enable_topic, Bool, queue_size=1, latch=True)
        self.camera_mode_pub = rospy.Publisher(self.camera_mode_topic, String, queue_size=1, latch=True)
        self.area_thresh_to_short_pub = rospy.Publisher(
            self.area_thresh_to_short_topic,
            Float32,
            queue_size=1,
            latch=False,
        )
        self.gimbal_control_mode_pub = rospy.Publisher(
            self.gimbal_control_mode_topic,
            String,
            queue_size=1,
            latch=True,
        )
        self.gimbal_auto_switch_pub = rospy.Publisher(
            self.gimbal_auto_switch_topic,
            Bool,
            queue_size=1,
            latch=True,
        )
        self.short_auto_select_target_pub = rospy.Publisher(
            self.short_auto_select_target_topic,
            Bool,
            queue_size=1,
            latch=True,
        )
        self.long_auto_select_target_pub = rospy.Publisher(
            self.long_auto_select_target_topic,
            Bool,
            queue_size=1,
            latch=True,
        )
        self.short_selected_target_id_pub = rospy.Publisher(
            self.short_selected_target_id_topic,
            Int32,
            queue_size=1,
        )
        self.long_selected_target_id_pub = rospy.Publisher(
            self.long_selected_target_id_topic,
            Int32,
            queue_size=1,
        )
        self.short_reset_multi_select_pub = rospy.Publisher(
            self.short_reset_multi_select_topic,
            Bool,
            queue_size=1,
        )
        self.long_reset_multi_select_pub = rospy.Publisher(
            self.long_reset_multi_select_topic,
            Bool,
            queue_size=1,
        )
        self.tracking_loop_params_pub = rospy.Publisher(
            self.tracking_loop_params_topic,
            Int32MultiArray,
            queue_size=1,
            latch=False,
        )
        self.servo_state_sub = rospy.Subscriber(self.servo_state_topic, Bool, self._servo_state_cb)
        self.tracking_state_sub = rospy.Subscriber(self.tracking_state_topic, Bool, self._tracking_state_cb)
        self.detection_state_sub = rospy.Subscriber(self.detection_state_topic, Bool, self._detection_state_cb)
        self.frame_logging_state_sub = rospy.Subscriber(self.frame_logging_state_topic, Bool, self._frame_logging_state_cb)
        self.video_recording_state_sub = rospy.Subscriber(self.video_recording_state_topic, Bool, self._video_recording_state_cb)
        self.camera_mode_state_sub = rospy.Subscriber(self.camera_mode_state_topic, String, self._camera_mode_state_cb)
        self.area_thresh_to_short_state_sub = rospy.Subscriber(
            self.area_thresh_to_short_state_topic,
            Float32,
            self._area_thresh_to_short_state_cb,
        )
        self.gimbal_control_mode_state_sub = rospy.Subscriber(
            self.gimbal_control_mode_state_topic,
            String,
            self._gimbal_control_mode_state_cb,
        )
        self.gimbal_auto_switch_state_sub = rospy.Subscriber(
            self.gimbal_auto_switch_state_topic,
            Bool,
            self._gimbal_auto_switch_state_cb,
        )
        self.short_auto_select_target_state_sub = rospy.Subscriber(
            self.short_auto_select_target_state_topic,
            Bool,
            lambda msg: self._auto_select_target_state_cb("short", msg),
        )
        self.long_auto_select_target_state_sub = rospy.Subscriber(
            self.long_auto_select_target_state_topic,
            Bool,
            lambda msg: self._auto_select_target_state_cb("long", msg),
        )
        self.short_selected_target_id_state_sub = rospy.Subscriber(
            self.short_selected_target_id_state_topic,
            Int32,
            lambda msg: self._selected_target_id_state_cb("short", msg),
        )
        self.long_selected_target_id_state_sub = rospy.Subscriber(
            self.long_selected_target_id_state_topic,
            Int32,
            lambda msg: self._selected_target_id_state_cb("long", msg),
        )
        self.tracking_loop_params_state_sub = rospy.Subscriber(
            self.tracking_loop_params_state_topic,
            Int32MultiArray,
            self._tracking_loop_params_state_cb,
        )
        self.active_route_sub = rospy.Subscriber(self.active_route_topic, Int32, self._active_route_cb)
        self.short_error_sub = rospy.Subscriber(
            self.short_target_error_topic, Quaternion, self._short_error_cb, queue_size=10
        )
        self.long_error_sub = rospy.Subscriber(
            self.long_target_error_topic, Quaternion, self._long_error_cb, queue_size=10
        )
        self.short_tracking_rect_sub = rospy.Subscriber(
            self.short_tracking_rect_topic, Float32MultiArray, self._short_tracking_rect_cb, queue_size=10
        )
        self.long_tracking_rect_sub = rospy.Subscriber(
            self.long_tracking_rect_topic, Float32MultiArray, self._long_tracking_rect_cb, queue_size=10
        )
        self.los_rate_sub = None
        self.frame_angle_sub = None
        self.uav_distance_sub = None
        if self.los_rate_topic:
            self.los_rate_sub = rospy.Subscriber(
                self.los_rate_topic, Vector3, self._los_rate_cb, queue_size=10
            )
        if self.frame_angle_topic:
            self.frame_angle_sub = rospy.Subscriber(
                self.frame_angle_topic, Vector3, self._frame_angle_cb, queue_size=10
            )
        if self.uav_distance_topic:
            self.uav_distance_sub = rospy.Subscriber(
                self.uav_distance_topic, Float32, self._uav_distance_cb, queue_size=10
            )
        self._publish_initial_control_state()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.bind_host, self.bind_port))
        self.sock.settimeout(0.5)

        self.recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self.recv_thread.start()
        self.watchdog = rospy.Timer(rospy.Duration(0.05), self._watchdog_cb)
        self.initial_camera_mode_retry_timer = rospy.Timer(
            rospy.Duration(0.2), self._initial_camera_mode_retry_cb
        )
        self.selected_target_watchdog = rospy.Timer(
            rospy.Duration(0.05),
            self._selected_target_watchdog_cb,
        )

        rospy.on_shutdown(self._shutdown)
        rospy.loginfo(
            "gimbal_udp_bridge listening on udp://%s:%d -> %s / %s",
            self.bind_host,
            self.bind_port,
            self.cmd_vel_topic,
            self.home_topic,
        )
        rospy.loginfo(
            "accepted commands: JSON {'cmd':'vel','yaw':100,'pitch':0}, "
            "{'cmd':'stop'}, {'cmd':'home'}, {'cmd':'servo','enable':true}, "
            "{'cmd':'track','enable':false}, {'cmd':'detect','enable':true}, "
            "{'cmd':'log','enable':true}, {'cmd':'record','enable':true}, "
            "{'cmd':'camera_mode','mode':'auto'}, "
            "{'cmd':'l2s_threshold','value':200}, "
            "{'cmd':'tracking_loop_params','group':'short','p':2400,'i':1300,'d':50}, "
            "{'cmd':'gimbal_mode','mode':'target|keyboard|heading'}, "
            "{'cmd':'gimbal_auto','enable':true}, "
            "{'cmd':'auto_select_target','enable':true}, "
            "{'cmd':'selected_target_id','id':3,'route':'active'}, "
            "{'cmd':'reset_multi_select','route':'both'}, {'cmd':'status'}"
        )

    def _publish_initial_control_state(self):
        self.servo_enable_pub.publish(Bool(data=self.servo_enabled))
        self.tracking_enable_pub.publish(Bool(data=self.tracking_enabled))
        self.detection_enable_pub.publish(Bool(data=self.detection_enabled))
        self.frame_logging_enable_pub.publish(Bool(data=self.frame_logging_enabled))
        self.video_recording_enable_pub.publish(Bool(data=self.video_recording_enabled))
        self.camera_mode_pub.publish(String(data=self.initial_camera_mode))
        self.gimbal_control_mode_pub.publish(String(data=self.gimbal_control_mode))
        self.gimbal_auto_switch_pub.publish(Bool(data=self.gimbal_auto_switch_enabled))
        self._publish_auto_select_target(self.auto_select_target)
        if int(self.selected_target_id) > 0:
            self._publish_selected_target_id(self.selected_target_id, self.selected_target_route)

    def _set_gimbal_control_mode(self, mode):
        mode = normalize_gimbal_control_mode(mode)
        self.gimbal_control_mode_pub.publish(String(data=mode))
        with self.state_lock:
            self.gimbal_control_mode = mode
            self.last_motion_at = None
            self.last_yaw = 0.0
            self.last_pitch = 0.0
        return mode

    def _effective_auto_select_target_locked(self):
        if self.active_camera_type == 0:
            return bool(self.route_auto_select_target["short"])
        if self.active_camera_type == 1:
            return bool(self.route_auto_select_target["long"])
        return bool(
            self.route_auto_select_target["short"]
            and self.route_auto_select_target["long"]
        )

    def _publish_auto_select_target(self, enabled):
        enabled = bool(enabled)
        self.short_auto_select_target_pub.publish(Bool(data=enabled))
        self.long_auto_select_target_pub.publish(Bool(data=enabled))
        with self.state_lock:
            self.route_auto_select_target["short"] = enabled
            self.route_auto_select_target["long"] = enabled
            self.auto_select_target = enabled

    def _routes_for_target_command(self, route):
        route = normalize_target_route(route)
        if route == "short":
            return ["short"]
        if route == "long":
            return ["long"]
        if route == "both":
            return ["short", "long"]
        with self.state_lock:
            active_camera_type = int(self.active_camera_type)
        if active_camera_type == 0:
            return ["short"]
        if active_camera_type == 1:
            return ["long"]
        return ["short", "long"]

    def _publish_selected_target_id(self, target_id, route="active"):
        target_id = int(target_id)
        if target_id <= 0:
            raise ValueError("selected_target_id requires a positive id; use reset_multi_select")
        route = normalize_target_route(route)
        routes = self._routes_for_target_command(route)
        for key in routes:
            if key == "short":
                self.short_selected_target_id_pub.publish(Int32(data=target_id))
            else:
                self.long_selected_target_id_pub.publish(Int32(data=target_id))
        with self.state_lock:
            self.selected_target_cmd_id = target_id
            self.selected_target_cmd_route = route
            self.selected_target_cmd_routes = list(routes)
            if target_id > 0:
                self.pending_selected_target_id = target_id
                self.pending_selected_target_deadline = time.time() + 0.5
        return routes

    def _publish_reset_multi_select(self, route="both"):
        route = normalize_target_route(route)
        routes = self._routes_for_target_command(route)
        for key in routes:
            if key == "short":
                self.short_reset_multi_select_pub.publish(Bool(data=True))
            else:
                self.long_reset_multi_select_pub.publish(Bool(data=True))
        with self.state_lock:
            self.selected_target_id = 0
            self.selected_target_route = route
            self.selected_target_routes = list(routes)
            self.selected_target_cmd_id = 0
            self.selected_target_cmd_route = route
            self.selected_target_cmd_routes = list(routes)
            self.pending_selected_target_id = 0
            self.pending_selected_target_deadline = 0.0
            for key in routes:
                self.route_selected_target_id_state[key] = 0
        return routes

    def _servo_state_cb(self, msg):
        with self.state_lock:
            self.servo_enabled = bool(msg.data)

    def _tracking_state_cb(self, msg):
        with self.state_lock:
            self.tracking_enabled = bool(msg.data)

    def _detection_state_cb(self, msg):
        with self.state_lock:
            self.detection_enabled = bool(msg.data)

    def _frame_logging_state_cb(self, msg):
        with self.state_lock:
            self.frame_logging_enabled = bool(msg.data)

    def _video_recording_state_cb(self, msg):
        with self.state_lock:
            self.video_recording_enabled = bool(msg.data)

    def _camera_mode_state_cb(self, msg):
        mode = normalize_camera_mode(msg.data, default=self.camera_mode)
        with self.state_lock:
            self.camera_mode = mode
            if mode == self.initial_camera_mode:
                self.initial_camera_mode_confirmed = True

    def _initial_camera_mode_retry_cb(self, _event):
        with self.state_lock:
            if self.initial_camera_mode_confirmed:
                return
            if time.monotonic() >= self.initial_camera_mode_retry_deadline:
                self.initial_camera_mode_confirmed = True
                rospy.logwarn(
                    "initial camera mode %s was not confirmed before timeout",
                    self.initial_camera_mode,
                )
                return
            mode = self.initial_camera_mode
        self.camera_mode_pub.publish(String(data=mode))

    def _area_thresh_to_short_state_cb(self, msg):
        with self.state_lock:
            self.area_thresh_to_short = max(0.0, float(msg.data))

    def _gimbal_control_mode_state_cb(self, msg):
        mode = normalize_gimbal_control_mode(msg.data, default=self.gimbal_control_mode)
        with self.state_lock:
            self.gimbal_control_mode = mode

    def _gimbal_auto_switch_state_cb(self, msg):
        enabled = bool(msg.data)
        with self.state_lock:
            self.gimbal_auto_switch_enabled = enabled

    def _auto_select_target_state_cb(self, key, msg):
        enabled = bool(msg.data)
        with self.state_lock:
            self.route_auto_select_target[key] = enabled
            self.auto_select_target = self._effective_auto_select_target_locked()

    def _selected_target_id_state_cb(self, key, msg):
        target_id = max(0, int(msg.data))
        with self.state_lock:
            self.route_selected_target_id_state[key] = target_id
            self._sync_selected_target_state_locked()
            pending_id = int(self.pending_selected_target_id)
            if pending_id > 0 and int(self.selected_target_id) == pending_id:
                self.pending_selected_target_id = 0
                self.pending_selected_target_deadline = 0.0

    def _selected_target_watchdog_cb(self, _event):
        invalid_action = None
        with self.state_lock:
            pending_id = int(self.pending_selected_target_id)
            if pending_id <= 0 or time.time() < float(self.pending_selected_target_deadline):
                return
            self.pending_selected_target_id = 0
            self.pending_selected_target_deadline = 0.0
            if int(self.selected_target_id) <= 0:
                invalid_action = (
                    pending_id,
                    "auto" if self._effective_auto_select_target_locked() else "heading",
                )
        if invalid_action is not None:
            ignored_id, fallback = invalid_action
            if fallback == "auto":
                self.gimbal_auto_switch_pub.publish(Bool(data=True))
                with self.state_lock:
                    self.gimbal_auto_switch_enabled = True
            else:
                self.gimbal_auto_switch_pub.publish(Bool(data=False))
                with self.state_lock:
                    self.gimbal_auto_switch_enabled = False
                self._set_gimbal_control_mode("heading")
            rospy.logwarn(
                "ignored invalid selected target id -> %d, fallback=%s",
                ignored_id,
                fallback,
            )

    def _effective_selected_target_id_locked(self):
        if self.active_camera_type == 0:
            return int(self.route_selected_target_id_state["short"])
        if self.active_camera_type == 1:
            return int(self.route_selected_target_id_state["long"])
        short_id = int(self.route_selected_target_id_state["short"])
        long_id = int(self.route_selected_target_id_state["long"])
        if short_id > 0 and short_id == long_id:
            return short_id
        if short_id > 0 and long_id <= 0:
            return short_id
        if long_id > 0 and short_id <= 0:
            return long_id
        return 0

    def _sync_selected_target_state_locked(self):
        short_id = int(self.route_selected_target_id_state["short"])
        long_id = int(self.route_selected_target_id_state["long"])
        selected_id = self._effective_selected_target_id_locked()
        if selected_id <= 0:
            self.selected_target_id = 0
            self.selected_target_route = self.selected_target_cmd_route
            self.selected_target_routes = list(self.selected_target_cmd_routes)
            return

        if self.active_camera_type == 0:
            route, routes = "short", ["short"]
        elif self.active_camera_type == 1:
            route, routes = "long", ["long"]
        elif short_id > 0 and long_id > 0 and short_id == long_id:
            route, routes = "both", ["short", "long"]
        elif short_id > 0:
            route, routes = "short", ["short"]
        else:
            route, routes = "long", ["long"]

        self.selected_target_id = selected_id
        self.selected_target_route = route
        self.selected_target_routes = routes

    def _tracking_loop_params_state_cb(self, msg):
        data = list(msg.data)
        if len(data) < 7:
            return

        with self.state_lock:
            for offset in range(0, len(data) - 6, 7):
                group = tracking_loop_group_from_index(data[offset])
                current = self.tracking_loop_params.get(group, new_tracking_loop_param_set())
                self.tracking_loop_params[group] = normalize_tracking_loop_param_set(
                    {
                        "lens_id": data[offset + 1],
                        "p": data[offset + 2],
                        "i": data[offset + 3],
                        "d": data[offset + 4],
                        "integral_limit": data[offset + 5],
                        "output_limit": data[offset + 6],
                    },
                    current,
                )

    def _active_route_cb(self, msg):
        with self.state_lock:
            self.active_camera_type = int(msg.data)
            self.auto_select_target = self._effective_auto_select_target_locked()
            self._sync_selected_target_state_locked()

    def _update_error_fps(self, key):
        now = time.time()
        with self.state_lock:
            window = self._error_fps_track[key]
            if window["start"] <= 0.0:
                window["start"] = now
                window["count"] = 1
                return
            window["count"] += 1
            elapsed = now - window["start"]
            if elapsed < 0.5:
                return
            fps = window["count"] / elapsed
            if key == "short":
                self.short_error_fps = fps
            else:
                self.long_error_fps = fps
            window["start"] = now
            window["count"] = 0

    def _short_error_cb(self, msg):
        self._update_error_status("short", msg)

    def _long_error_cb(self, msg):
        self._update_error_status("long", msg)

    def _update_tracking_rect(self, key, msg):
        data = list(msg.data)
        now = time.time()
        if len(data) >= 6:
            x, y, w, h, conf, state = data[:6]
        elif len(data) >= 5:
            x, y, w, h, conf = data[:5]
            state = TRACKER_STATE_TRACKING
        else:
            return

        state = int(state)
        w = max(float(w), 0.0)
        h = max(float(h), 0.0)

        with self.state_lock:
            status = self.tracker_status[key]
            if status["state"] == state:
                status["state_frames"] += 1
            else:
                status["state"] = state
                status["state_frames"] = 1

            if state == TRACKER_STATE_INIT:
                status["init_frames"] += 1
            elif state == TRACKER_STATE_TRACKING:
                status["tracking_frames"] += 1
            elif state == TRACKER_STATE_LOST:
                status["lost_frames"] += 1

            status["x"] = float(x)
            status["y"] = float(y)
            status["w"] = w
            status["h"] = h
            status["conf"] = float(conf)
            status["area"] = w * h
            status["last_rect_time"] = now

    def _short_tracking_rect_cb(self, msg):
        self._update_tracking_rect("short", msg)

    def _long_tracking_rect_cb(self, msg):
        self._update_tracking_rect("long", msg)

    def _update_axis_status(self, key, msg):
        now = time.time()
        with self.state_lock:
            status = self.gimbal_status[key]
            status["valid"] = True
            status["x"] = float(msg.x)
            status["y"] = float(msg.y)
            status["z"] = float(msg.z)
            status["last_time"] = now

    def _los_rate_cb(self, msg):
        self._update_axis_status("los_rate", msg)

    def _frame_angle_cb(self, msg):
        self._update_axis_status("frame_angle", msg)

    def _uav_distance_cb(self, msg):
        now = time.time()
        with self.state_lock:
            self.uav_distance["valid"] = True
            self.uav_distance["value"] = float(msg.data)
            self.uav_distance["last_time"] = now

    def _update_error_status(self, key, msg):
        self._update_error_fps(key)
        err_x = float(msg.x)
        err_y = float(msg.y)
        err_lost = int(round(float(msg.z)))
        err_camera_type = int(round(float(msg.w)))
        with self.state_lock:
            status = self.tracker_status[key]
            status["err_x"] = err_x
            status["err_y"] = err_y
            status["err_mag"] = (err_x * err_x + err_y * err_y) ** 0.5
            status["err_lost"] = err_lost
            status["err_camera_type"] = err_camera_type
            status["last_error_time"] = time.time()

    def _build_status_payload(self):
        with self.state_lock:
            now = time.time()
            short_tracker = dict(self.tracker_status["short"])
            long_tracker = dict(self.tracker_status["long"])
            los_rate = dict(self.gimbal_status["los_rate"])
            frame_angle = dict(self.gimbal_status["frame_angle"])
            uav_distance = dict(self.uav_distance)
            tracking_loop_params = {
                "short": dict(self.tracking_loop_params["short"]),
                "long": dict(self.tracking_loop_params["long"]),
            }
            selected_target_routes = list(self.selected_target_routes)
            short_selected_target_id = int(self.route_selected_target_id_state["short"])
            long_selected_target_id = int(self.route_selected_target_id_state["long"])
            auto_select_target = self._effective_auto_select_target_locked()
            for tracker in (short_tracker, long_tracker):
                last_rect_time = tracker.get("last_rect_time", 0.0)
                last_error_time = tracker.get("last_error_time", 0.0)
                tracker["rect_age"] = now - last_rect_time if last_rect_time > 0.0 else -1.0
                tracker["error_age"] = now - last_error_time if last_error_time > 0.0 else -1.0
            for axis_status in (los_rate, frame_angle):
                last_time = axis_status.get("last_time", 0.0)
                axis_status["age"] = now - last_time if last_time > 0.0 else -1.0
            last_distance_time = uav_distance.get("last_time", 0.0)
            uav_distance["age"] = now - last_distance_time if last_distance_time > 0.0 else -1.0
            return {
                "type": "status",
                "servo_enabled": self.servo_enabled,
                "tracking_enabled": self.tracking_enabled,
                "detection_enabled": self.detection_enabled,
                "frame_logging_enabled": self.frame_logging_enabled,
                "video_recording_enabled": self.video_recording_enabled,
                "camera_mode": self.camera_mode,
                "area_thresh_to_short": self.area_thresh_to_short,
                "gimbal_control_mode": self.gimbal_control_mode,
                "gimbal_auto_switch": self.gimbal_auto_switch_enabled,
                "auto_select_target": auto_select_target,
                "short_auto_select_target": bool(self.route_auto_select_target["short"]),
                "long_auto_select_target": bool(self.route_auto_select_target["long"]),
                "selected_target_id": int(self.selected_target_id),
                "selected_target_route": self.selected_target_route,
                "selected_target_routes": selected_target_routes,
                "short_selected_target_id": short_selected_target_id,
                "long_selected_target_id": long_selected_target_id,
                "tracking_loop_params": tracking_loop_params,
                "active_camera_type": self.active_camera_type,
                "short_error_fps": self.short_error_fps,
                "long_error_fps": self.long_error_fps,
                "short_tracker": short_tracker,
                "long_tracker": long_tracker,
                "los_rate": los_rate,
                "frame_angle": frame_angle,
                "uav_distance": uav_distance,
                "yaw": self.last_yaw,
                "pitch": self.last_pitch,
            }
    
    def _reply(self, addr, payload):
        try:
            self.sock.sendto(json.dumps(payload).encode("utf-8"), addr)
        except OSError:
            pass

    def _recv_loop(self):
        while not rospy.is_shutdown():
            try:
                data, addr = self.sock.recvfrom(self.max_packet_size)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                command = self._parse_command(data)
                if command is None:
                    continue
                self._dispatch(command, addr)
            except Exception as exc:
                rospy.logwarn_throttle(2.0, "gimbal udp parse failed: %s", exc)

    def _parse_command(self, data):
        text = data.decode("utf-8", errors="ignore").strip()
        if not text:
            return None

        if text.startswith("{"):
            payload = json.loads(text)
            cmd = str(payload.get("cmd", "")).strip().lower()
            if cmd in ("vel", "speed", "move"):
                return {
                    "cmd": "vel",
                    "yaw": float(payload.get("yaw", 0.0)),
                    "pitch": float(payload.get("pitch", 0.0)),
                }
            if cmd in ("stop", "brake"):
                return {"cmd": "vel", "yaw": 0.0, "pitch": 0.0}
            if cmd in ("home", "center", "centre"):
                return {"cmd": "home"}
            if cmd == "servo":
                return {"cmd": "servo", "enable": bool(payload.get("enable", True))}
            if cmd in ("track", "tracking"):
                return {"cmd": "track", "enable": bool(payload.get("enable", True))}
            if cmd in ("detect", "detection"):
                return {"cmd": "detect", "enable": bool(payload.get("enable", True))}
            if cmd in ("log", "logging", "frame_log"):
                return {"cmd": "log", "enable": bool(payload.get("enable", True))}
            if cmd in ("record", "video_record", "recording"):
                return {"cmd": "record", "enable": bool(payload.get("enable", True))}
            if cmd in ("camera_mode", "camera", "mode"):
                return {"cmd": "camera_mode", "mode": normalize_camera_mode(payload.get("mode", payload.get("camera", "")))}
            if cmd in ("l2s_threshold", "area_thresh_to_short", "long_to_short_threshold"):
                return {"cmd": "l2s_threshold", "value": float(payload.get("value", payload.get("threshold", 0.0)))}
            if cmd in ("gimbal_mode", "gimbal_control_mode", "control_mode", "control"):
                raw_mode = str(payload.get("mode", payload.get("control", ""))).strip().lower()
                if raw_mode in ("auto", "automatic", "switch"):
                    return {"cmd": "gimbal_auto", "enable": True}
                return {
                    "cmd": "gimbal_mode",
                    "mode": normalize_gimbal_control_mode(raw_mode),
                }
            if cmd in ("gimbal_auto", "gimbal_auto_switch", "auto_switch"):
                return {
                    "cmd": "gimbal_auto",
                    "enable": parse_bool_value(payload.get("enable", payload.get("enabled", True)), True),
                }
            if cmd in ("auto_select_target", "auto_select", "auto_track", "autopick"):
                return {
                    "cmd": "auto_select_target",
                    "enable": parse_bool_value(payload.get("enable", payload.get("enabled", True)), True),
                }
            if cmd in ("selected_target_id", "select_target", "target_id"):
                raw_id = payload.get("id", payload.get("target_id", payload.get("value", 0)))
                route = normalize_target_route(payload.get("route", payload.get("camera", "active")))
                target_id = int(raw_id)
                if target_id <= 0:
                    raise ValueError("selected_target_id requires a positive id; use reset_multi_select")
                return {"cmd": "selected_target_id", "id": target_id, "route": route}
            if cmd in ("reset_multi_select", "reset_target_select", "multi_select_reset", "reset_autopick"):
                route = normalize_target_route(payload.get("route", payload.get("camera", "both")))
                return {"cmd": "reset_multi_select", "route": route}
            if cmd in ("tracking_loop_params", "tracking_loop", "pid", "gimbal_pid"):
                group = normalize_tracking_loop_group(payload.get("group", payload.get("lens_group", "short")))
                return {
                    "cmd": "tracking_loop_params",
                    "group": group,
                    "values": extract_tracking_loop_param_values(payload),
                }
            if cmd == "status":
                return {"cmd": "status"}
            raise ValueError("unsupported json cmd")

        parts = text.replace(",", " ").split()
        if not parts:
            return None

        cmd = parts[0].lower()
        if cmd == "vel" and len(parts) >= 3:
            return {"cmd": "vel", "yaw": float(parts[1]), "pitch": float(parts[2])}
        if cmd in ("stop", "brake"):
            return {"cmd": "vel", "yaw": 0.0, "pitch": 0.0}
        if cmd in ("home", "center", "centre"):
            return {"cmd": "home"}
        if cmd == "servo" and len(parts) >= 2:
            return {"cmd": "servo", "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled")}
        if cmd in ("track", "tracking") and len(parts) >= 2:
            return {"cmd": "track", "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled")}
        if cmd in ("detect", "detection") and len(parts) >= 2:
            return {"cmd": "detect", "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled")}
        if cmd in ("log", "logging", "frame_log") and len(parts) >= 2:
            return {"cmd": "log", "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled")}
        if cmd in ("record", "video_record", "recording") and len(parts) >= 2:
            return {"cmd": "record", "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled")}
        if cmd in ("camera_mode", "camera", "mode") and len(parts) >= 2:
            return {"cmd": "camera_mode", "mode": normalize_camera_mode(parts[1])}
        if cmd in ("l2s_threshold", "area_thresh_to_short", "long_to_short_threshold") and len(parts) >= 2:
            return {"cmd": "l2s_threshold", "value": float(parts[1])}
        if cmd in ("gimbal_mode", "gimbal_control_mode", "control_mode", "control") and len(parts) >= 2:
            if parts[1].lower() in ("auto", "automatic", "switch"):
                return {"cmd": "gimbal_auto", "enable": True}
            return {"cmd": "gimbal_mode", "mode": normalize_gimbal_control_mode(parts[1])}
        if cmd in ("gimbal_auto", "gimbal_auto_switch", "auto_switch") and len(parts) >= 2:
            return {"cmd": "gimbal_auto", "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled")}
        if cmd in ("auto_select_target", "auto_select", "auto_track", "autopick") and len(parts) >= 2:
            return {
                "cmd": "auto_select_target",
                "enable": parts[1].lower() in ("on", "1", "true", "enable", "enabled"),
            }
        if cmd in ("selected_target_id", "select_target", "target_id") and len(parts) >= 2:
            if len(parts) >= 3 and normalize_target_route(parts[1], default="") in ("short", "long", "active", "both"):
                route = normalize_target_route(parts[1])
                target_id = int(parts[2])
            else:
                route = "active"
                target_id = int(parts[1])
            if target_id <= 0:
                raise ValueError("selected_target_id requires a positive id; use reset_multi_select")
            return {"cmd": "selected_target_id", "id": target_id, "route": route}
        if cmd in ("reset_multi_select", "reset_target_select", "multi_select_reset", "reset_autopick"):
            route = normalize_target_route(parts[1], default="both") if len(parts) >= 2 else "both"
            return {"cmd": "reset_multi_select", "route": route}
        if cmd in ("tracking_loop_params", "tracking_loop", "pid", "gimbal_pid") and len(parts) >= 8:
            return {
                "cmd": "tracking_loop_params",
                "group": normalize_tracking_loop_group(parts[1]),
                "values": {
                    "lens_id": parts[2],
                    "p": parts[3],
                    "i": parts[4],
                    "d": parts[5],
                    "integral_limit": parts[6],
                    "output_limit": parts[7],
                },
            }
        if cmd == "status":
            return {"cmd": "status"}

        raise ValueError("unsupported text cmd")

    def _dispatch(self, command, addr):
        if command["cmd"] == "status":
            self._reply(addr, self._build_status_payload())
            return

        if command["cmd"] == "home":
            with self.state_lock:
                self.last_motion_at = None
                self.last_yaw = 0.0
                self.last_pitch = 0.0
            self.home_pub.publish(Empty())
            self._reply(addr, {"type": "ack", "cmd": "home"})
            rospy.loginfo_throttle(1.0, "gimbal HOME from %s:%d", addr[0], addr[1])
            return

        if command["cmd"] == "servo":
            enabled = bool(command["enable"])
            self.servo_enable_pub.publish(Bool(data=enabled))
            if not enabled:
                self.servo_stop_pub.publish(Empty())
            with self.state_lock:
                self.servo_enabled = enabled
            self._reply(addr, {"type": "ack", "cmd": "servo", "enable": enabled})
            rospy.loginfo("servo control -> %s from %s:%d", enabled, addr[0], addr[1])
            return

        if command["cmd"] == "track":
            enabled = bool(command["enable"])
            self.tracking_enable_pub.publish(Bool(data=enabled))
            if not enabled:
                self.servo_stop_pub.publish(Empty())
            with self.state_lock:
                self.tracking_enabled = enabled
            self._reply(addr, {"type": "ack", "cmd": "track", "enable": enabled})
            rospy.loginfo("tracking control -> %s from %s:%d", enabled, addr[0], addr[1])
            return

        if command["cmd"] == "detect":
            enabled = bool(command["enable"])
            self.detection_enable_pub.publish(Bool(data=enabled))
            with self.state_lock:
                self.detection_enabled = enabled
            self._reply(addr, {"type": "ack", "cmd": "detect", "enable": enabled})
            rospy.loginfo("detection control -> %s from %s:%d", enabled, addr[0], addr[1])
            return

        if command["cmd"] == "log":
            enabled = bool(command["enable"])
            self.frame_logging_enable_pub.publish(Bool(data=enabled))
            with self.state_lock:
                self.frame_logging_enabled = enabled
            self._reply(addr, {"type": "ack", "cmd": "log", "enable": enabled})
            rospy.loginfo("frame logging control -> %s from %s:%d", enabled, addr[0], addr[1])
            return

        if command["cmd"] == "record":
            enabled = bool(command["enable"])
            self.video_recording_enable_pub.publish(Bool(data=enabled))
            with self.state_lock:
                self.video_recording_enabled = enabled
            self._reply(addr, {"type": "ack", "cmd": "record", "enable": enabled})
            rospy.loginfo("video recording control -> %s from %s:%d", enabled, addr[0], addr[1])
            return

        if command["cmd"] == "camera_mode":
            mode = normalize_camera_mode(command["mode"])
            self.camera_mode_pub.publish(String(data=mode))
            with self.state_lock:
                self.camera_mode = mode
                self.initial_camera_mode_confirmed = True
            self._reply(addr, {"type": "ack", "cmd": "camera_mode", "mode": mode})
            rospy.loginfo("camera mode control -> %s from %s:%d", mode, addr[0], addr[1])
            return

        if command["cmd"] == "l2s_threshold":
            value = max(0.0, float(command["value"]))
            self.area_thresh_to_short_pub.publish(Float32(data=value))
            with self.state_lock:
                self.area_thresh_to_short = value
            self._reply(addr, {"type": "ack", "cmd": "l2s_threshold", "value": value})
            rospy.loginfo("L->S threshold control -> %.1f from %s:%d", value, addr[0], addr[1])
            return

        if command["cmd"] == "gimbal_mode":
            mode = normalize_gimbal_control_mode(command["mode"])
            self._set_gimbal_control_mode(mode)
            self._reply(addr, {"type": "ack", "cmd": "gimbal_mode", "mode": mode})
            rospy.loginfo("gimbal control mode -> %s from %s:%d", mode, addr[0], addr[1])
            return

        if command["cmd"] == "gimbal_auto":
            enabled = bool(command["enable"])
            self.gimbal_auto_switch_pub.publish(Bool(data=enabled))
            with self.state_lock:
                self.gimbal_auto_switch_enabled = enabled
            self._reply(addr, {"type": "ack", "cmd": "gimbal_auto", "enable": enabled})
            rospy.loginfo("gimbal target/heading auto switch -> %s from %s:%d", enabled, addr[0], addr[1])
            return

        if command["cmd"] == "auto_select_target":
            enabled = bool(command["enable"])
            self._publish_auto_select_target(enabled)
            mode_forced = False
            if enabled:
                self.gimbal_auto_switch_pub.publish(Bool(data=True))
                with self.state_lock:
                    self.gimbal_auto_switch_enabled = True
                    mode = self.gimbal_control_mode
            else:
                self.gimbal_auto_switch_pub.publish(Bool(data=False))
                with self.state_lock:
                    self.gimbal_auto_switch_enabled = False
                mode = self._set_gimbal_control_mode("heading")
                mode_forced = True
            self._reply(
                addr,
                {
                    "type": "ack",
                    "cmd": "auto_select_target",
                    "enable": enabled,
                    "gimbal_control_mode": mode,
                    "gimbal_auto_switch": enabled,
                    "gimbal_mode_forced": mode_forced,
                },
            )
            rospy.loginfo(
                "multi-target auto select -> %s, gimbal auto switch -> %s, gimbal mode -> %s%s from %s:%d",
                enabled,
                enabled,
                mode,
                " forced" if mode_forced else " decided by target_state",
                addr[0],
                addr[1],
            )
            return

        if command["cmd"] == "selected_target_id":
            target_id = int(command["id"])
            if target_id <= 0:
                self._reply(
                    addr,
                    {
                        "type": "error",
                        "cmd": "selected_target_id",
                        "error": "selected_target_id requires a positive id; use reset_multi_select",
                    },
                )
                rospy.logwarn(
                    "ignored non-positive selected target id -> %d from %s:%d",
                    target_id,
                    addr[0],
                    addr[1],
                )
                return
            route = normalize_target_route(command.get("route", "active"))
            routes = self._publish_selected_target_id(target_id, route)
            with self.state_lock:
                auto_enabled = self._effective_auto_select_target_locked()
                mode = self.gimbal_control_mode
            mode_forced = False
            auto_switch_enabled = False
            self.gimbal_auto_switch_pub.publish(Bool(data=False))
            with self.state_lock:
                self.gimbal_auto_switch_enabled = False
            mode = self._set_gimbal_control_mode("target")
            mode_forced = True
            with self.state_lock:
                selected_target_id = int(self.selected_target_id)
                selected_target_route = self.selected_target_route
                selected_target_routes = list(self.selected_target_routes)
            self._reply(
                addr,
                {
                    "type": "ack",
                    "cmd": "selected_target_id",
                    "id": target_id,
                    "requested_target_id": target_id,
                    "route": route,
                    "routes": routes,
                    "selected_target_id": selected_target_id,
                    "selected_target_route": selected_target_route,
                    "selected_target_routes": selected_target_routes,
                    "gimbal_control_mode": mode,
                    "gimbal_auto_switch": auto_switch_enabled,
                    "gimbal_mode_forced": mode_forced,
                },
            )
            rospy.loginfo(
                "selected target id -> %d route=%s resolved=%s, gimbal mode -> %s%s from %s:%d",
                target_id,
                route,
                ",".join(routes),
                mode,
                " forced" if mode_forced else " left to auto-switch",
                addr[0],
                addr[1],
            )
            return

        if command["cmd"] == "reset_multi_select":
            route = normalize_target_route(command.get("route", "both"))
            routes = self._publish_reset_multi_select(route)
            with self.state_lock:
                auto_enabled = self._effective_auto_select_target_locked()
                mode = self.gimbal_control_mode
            mode_forced = False
            if auto_enabled:
                self.gimbal_auto_switch_pub.publish(Bool(data=True))
                with self.state_lock:
                    self.gimbal_auto_switch_enabled = True
            else:
                self.gimbal_auto_switch_pub.publish(Bool(data=False))
                with self.state_lock:
                    self.gimbal_auto_switch_enabled = False
                mode = self._set_gimbal_control_mode("heading")
                mode_forced = True
            self._reply(
                addr,
                {
                    "type": "ack",
                    "cmd": "reset_multi_select",
                    "route": route,
                    "routes": routes,
                    "selected_target_id": 0,
                    "selected_target_route": route,
                    "selected_target_routes": routes,
                    "gimbal_control_mode": mode,
                    "gimbal_auto_switch": auto_enabled,
                    "gimbal_mode_forced": mode_forced,
                },
            )
            rospy.loginfo(
                "reset to multi-target selection route=%s resolved=%s, gimbal mode -> %s%s from %s:%d",
                route,
                ",".join(routes),
                mode,
                " forced" if mode_forced else " left to auto-switch",
                addr[0],
                addr[1],
            )
            return

        if command["cmd"] == "tracking_loop_params":
            group = normalize_tracking_loop_group(command.get("group", "short"))
            with self.state_lock:
                current = dict(self.tracking_loop_params[group])
                params = normalize_tracking_loop_param_set(command.get("values", {}), current)
                self.tracking_loop_params[group] = dict(params)

            msg = Int32MultiArray()
            msg.data = [
                tracking_loop_group_index(group),
                params["lens_id"],
                params["p"],
                params["i"],
                params["d"],
                params["integral_limit"],
                params["output_limit"],
            ]
            self.tracking_loop_params_pub.publish(msg)
            self._reply(
                addr,
                {
                    "type": "ack",
                    "cmd": "tracking_loop_params",
                    "group": group,
                    "params": dict(params),
                },
            )
            rospy.loginfo(
                "tracking loop params -> %s lens=%d P=%d I=%d D=%d IL=%d OL=%d from %s:%d",
                group,
                params["lens_id"],
                params["p"],
                params["i"],
                params["d"],
                params["integral_limit"],
                params["output_limit"],
                addr[0],
                addr[1],
            )
            return

        twist = Twist()
        twist.angular.z = command["yaw"]
        twist.angular.y = command["pitch"]
        self.cmd_vel_pub.publish(twist)

        with self.state_lock:
            if twist.angular.z == 0.0 and twist.angular.y == 0.0:
                self.last_motion_at = None
            else:
                self.last_motion_at = rospy.get_time()
            self.last_yaw = twist.angular.z
            self.last_pitch = twist.angular.y

        rospy.loginfo_throttle(
            1.0,
            "gimbal VEL from %s:%d yaw=%.1f pitch=%.1f",
            addr[0],
            addr[1],
            twist.angular.z,
            twist.angular.y,
        )

    def _watchdog_cb(self, _event):
        if self.command_timeout_sec <= 0.0:
            return

        with self.state_lock:
            if self.last_motion_at is None:
                return
            if self.last_yaw == 0.0 and self.last_pitch == 0.0:
                self.last_motion_at = None
                return
            expired = (rospy.get_time() - self.last_motion_at) >= self.command_timeout_sec
            if not expired:
                return
            self.last_motion_at = None
            self.last_yaw = 0.0
            self.last_pitch = 0.0

        self.cmd_vel_pub.publish(Twist())
        rospy.logwarn_throttle(
            1.0,
            "gimbal command timeout %.2fs -> auto STOP",
            self.command_timeout_sec,
        )

    def _shutdown(self):
        try:
            self.watchdog.shutdown()
        except Exception:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


if __name__ == "__main__":
    GimbalUdpBridge()
    rospy.spin()
