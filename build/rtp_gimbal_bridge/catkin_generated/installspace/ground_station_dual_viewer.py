#!/usr/bin/env python3

import argparse
from collections import deque
import json
import os
import socket
import threading
import time
from datetime import datetime

import cv2
import numpy as np
from pynput import keyboard


DEFAULT_SPEED = 150
SPEED_STEP = 50
DEFAULT_TARGET_HOST = "192.168.50.111"
DEFAULT_TARGET_PORT = 6000
DEFAULT_REFRESH_HZ = 10.0
DEFAULT_STATUS_PERIOD_SEC = 1.0
BURST_COUNT = 3
BURST_INTERVAL_SEC = 0.02
CONTROL_BURST_COUNT = 3
CONTROL_BURST_INTERVAL_SEC = 0.03
BUTTON_HEIGHT = 38
BUTTON_WIDTH = 220
BUTTON_GAP = 6
SIDEBAR_WIDTH = 360
VALID_CAMERA_MODES = ("short", "long", "auto")
VALID_RECORD_SOURCES = ("active", "short", "long")
VALID_GIMBAL_CONTROL_MODES = ("target", "keyboard", "heading")
VALID_TARGET_ROUTES = ("active", "short", "long", "both")
VALID_TRACKING_LOOP_GROUPS = ("short", "long")
VALID_TRACKING_LOOP_FIELDS = ("p", "i", "d")
TRACKING_LOOP_FIELD_LABELS = {
    "p": "P",
    "i": "I",
    "d": "D",
}
TRACKING_LOOP_STEP_VALUES = (-100, -10, 10, 100)
TRACKER_STATE_UNKNOWN = -1
TRACKER_STATE_INIT = 0
TRACKER_STATE_TRACKING = 1
TRACKER_STATE_LOST = 2
TRACKER_STATE_NAMES = {
    TRACKER_STATE_UNKNOWN: "NO DATA",
    TRACKER_STATE_INIT: "INIT",
    TRACKER_STATE_TRACKING: "TRACKING",
    TRACKER_STATE_LOST: "LOST",
}
TRACKER_STATE_COLORS = {
    TRACKER_STATE_UNKNOWN: (170, 170, 170),
    TRACKER_STATE_INIT: (0, 220, 255),
    TRACKER_STATE_TRACKING: (0, 220, 0),
    TRACKER_STATE_LOST: (0, 0, 255),
}


def default_tracker_status():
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
        "rect_age": -1.0,
        "err_x": 0.0,
        "err_y": 0.0,
        "err_mag": 0.0,
        "err_lost": 1,
        "err_camera_type": -1,
        "last_error_time": 0.0,
        "error_age": -1.0,
    }


def default_axis_status():
    return {
        "valid": False,
        "x": 0.0,
        "y": 0.0,
        "z": 0.0,
        "last_time": 0.0,
        "age": -1.0,
    }


def default_scalar_status():
    return {
        "valid": False,
        "value": 0.0,
        "last_time": 0.0,
        "age": -1.0,
    }


def default_tracking_loop_param_set(lens_id=0, p=0, i=0, d=0, integral_limit=50, output_limit=100):
    return {
        "lens_id": int(lens_id),
        "p": int(p),
        "i": int(i),
        "d": int(d),
        "integral_limit": int(integral_limit),
        "output_limit": int(output_limit),
    }


def default_tracking_loop_params():
    return {
        "short": default_tracking_loop_param_set(0),
        "long": default_tracking_loop_param_set(1),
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


def normalize_record_source(value, default="active"):
    source = str(value).strip().lower()
    aliases = {
        "a": "active",
        "auto": "active",
        "current": "active",
        "s": "short",
        "short_only": "short",
        "short-only": "short",
        "wide": "short",
        "l": "long",
        "long_only": "long",
        "long-only": "long",
        "tele": "long",
        "telephoto": "long",
    }
    source = aliases.get(source, source)
    return source if source in VALID_RECORD_SOURCES else default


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


def next_record_source(source):
    source = normalize_record_source(source)
    idx = VALID_RECORD_SOURCES.index(source)
    return VALID_RECORD_SOURCES[(idx + 1) % len(VALID_RECORD_SOURCES)]


def record_source_text(source):
    return normalize_record_source(source).upper()


def normalize_target_route(value, default="active"):
    route = str(value).strip().lower()
    aliases = {
        "a": "active",
        "current": "active",
        "selected": "active",
        "camera": "active",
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
        "all": "both",
        "global": "both",
    }
    route = aliases.get(route, route)
    return route if route in VALID_TARGET_ROUTES else default


def target_route_text(route):
    return normalize_target_route(route).upper()


def safe_float(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return float(default)


def safe_int(value, default=0):
    try:
        return int(value)
    except (TypeError, ValueError):
        return int(default)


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
    return group if group in VALID_TRACKING_LOOP_GROUPS else default


def normalize_tracking_loop_field(value, default="p"):
    field = str(value).strip().lower()
    aliases = {
        "kp": "p",
        "ki": "i",
        "kd": "d",
        "integral": "integral_limit",
        "i_limit": "integral_limit",
        "il": "integral_limit",
        "output": "output_limit",
        "o_limit": "output_limit",
        "ol": "output_limit",
    }
    field = aliases.get(field, field)
    return field if field in VALID_TRACKING_LOOP_FIELDS else default


def normalize_tracking_loop_param_set(values, current=None):
    current = current or default_tracking_loop_param_set()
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


def merge_tracking_loop_params(current, incoming):
    merged = dict(current) if isinstance(current, dict) else default_tracking_loop_params()
    if not isinstance(incoming, dict):
        return merged

    for group in VALID_TRACKING_LOOP_GROUPS:
        if group in incoming:
            merged[group] = normalize_tracking_loop_param_set(
                incoming[group],
                merged.get(group, default_tracking_loop_param_set(1 if group == "long" else 0)),
            )
    return merged


def tracking_loop_field_bounds(field):
    field = normalize_tracking_loop_field(field)
    if field in ("integral_limit", "output_limit"):
        return 0, 100
    return 0, 10000


def merge_tracker_status(current, incoming):
    merged = dict(current) if isinstance(current, dict) else default_tracker_status()
    if not isinstance(incoming, dict):
        return merged

    int_fields = {
        "state",
        "state_frames",
        "init_frames",
        "tracking_frames",
        "lost_frames",
        "err_lost",
        "err_camera_type",
    }
    for key, value in incoming.items():
        if key in int_fields:
            merged[key] = safe_int(value, merged.get(key, 0))
        elif key in merged:
            merged[key] = safe_float(value, merged.get(key, 0.0))
    return merged


def merge_axis_status(current, incoming):
    merged = dict(current) if isinstance(current, dict) else default_axis_status()
    if not isinstance(incoming, dict):
        return merged

    if "valid" in incoming:
        merged["valid"] = bool(incoming["valid"])
    for key in ("x", "y", "z", "last_time", "age"):
        if key in incoming:
            merged[key] = safe_float(incoming[key], merged.get(key, 0.0))
    return merged


def merge_scalar_status(current, incoming):
    merged = dict(current) if isinstance(current, dict) else default_scalar_status()
    if not isinstance(incoming, dict):
        return merged

    if "valid" in incoming:
        merged["valid"] = bool(incoming["valid"])
    for key in ("value", "last_time", "age"):
        if key in incoming:
            merged[key] = safe_float(incoming[key], merged.get(key, 0.0))
    return merged


def build_gst_pipeline(port, latency_ms, decoder):
    caps = "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"
    return (
        f'tcpserversrc host=0.0.0.0 port={port} '
        f'! application/x-rtp-stream ! rtpstreamdepay ! {caps} '
        f"! rtpjitterbuffer latency={latency_ms} drop-on-latency=true "
        f"! rtph264depay ! {decoder} ! videoconvert "
        f"! appsink sync=false drop=true max-buffers=1"
    )


class StreamReceiver:
    def __init__(self, name, port, latency_ms, decoder):
        self.name = name
        self.port = port
        self.latency_ms = latency_ms
        self.decoder = decoder

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._worker, daemon=True)

        self.frame = None
        self.frame_id = 0
        self.last_ok_time = 0.0
        self.error_text = "Initializing"

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)

    def snapshot(self):
        with self.lock:
            if self.frame is None:
                return None, self.frame_id, self.last_ok_time, self.error_text
            return self.frame.copy(), self.frame_id, self.last_ok_time, self.error_text

    def _worker(self):
        while not self.stop_event.is_set():
            pipeline = build_gst_pipeline(self.port, self.latency_ms, self.decoder)
            cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

            if not cap.isOpened():
                with self.lock:
                    self.error_text = f"Open failed on TCP {self.port}"
                time.sleep(1.0)
                continue

            with self.lock:
                self.error_text = f"Receiving TCP {self.port}"

            while not self.stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    with self.lock:
                        self.error_text = f"Disconnected on TCP {self.port}"
                    break

                with self.lock:
                    self.frame = frame
                    self.frame_id += 1
                    self.last_ok_time = time.time()
                    self.error_text = f"Receiving TCP {self.port}"

            cap.release()
            time.sleep(0.5)


class LocalStreamRecorder:
    def __init__(self, videos_dir, fps, max_queue=120):
        self.videos_dir = os.path.abspath(os.path.expanduser(videos_dir))
        self.fps = max(float(fps), 1.0)
        self.max_queue = max(int(max_queue), 1)

        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.queue = deque()
        self.writer = None
        self.thread = None
        self.running = False
        self.frame_size = None
        self.filepath = None
        self.source_name = None
        self.dropped_frames = 0

    def is_recording(self):
        with self.lock:
            return self.writer is not None and self.running

    def current_file(self):
        with self.lock:
            return self.filepath

    def start(self, first_frame, source_name):
        if first_frame is None:
            return False, "No frame available"

        if self.is_recording():
            return True, self.current_file()

        os.makedirs(self.videos_dir, exist_ok=True)
        source_name = normalize_record_source(source_name, default="active")
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filepath = os.path.join(self.videos_dir, f"ground_station_{source_name}_{timestamp}.mp4")

        height, width = first_frame.shape[:2]
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(filepath, fourcc, self.fps, (width, height))
        if not writer.isOpened():
            writer.release()
            return False, f"Failed to open writer: {filepath}"

        with self.cond:
            self.queue.clear()
            self.writer = writer
            self.running = True
            self.frame_size = (width, height)
            self.filepath = filepath
            self.source_name = source_name
            self.dropped_frames = 0
            self.thread = threading.Thread(target=self._worker_loop, daemon=True)
            self.thread.start()

        self.push(first_frame)
        return True, filepath

    def push(self, frame):
        if frame is None:
            return

        with self.lock:
            recording = self.writer is not None and self.running
            frame_size = self.frame_size
        if not recording or frame_size is None:
            return

        frame = self._prepare_frame(frame, frame_size)
        with self.cond:
            if self.writer is None or not self.running:
                return
            if len(self.queue) >= self.max_queue:
                self.queue.popleft()
                self.dropped_frames += 1
            self.queue.append(frame)
            self.cond.notify()

    def stop(self):
        with self.lock:
            thread = self.thread
            filepath = self.filepath

        with self.cond:
            self.running = False
            self.cond.notify_all()

        if thread is not None and thread.is_alive():
            thread.join()

        with self.cond:
            writer = self.writer
            dropped_frames = self.dropped_frames
            self.writer = None
            self.thread = None
            self.frame_size = None
            self.filepath = None
            self.source_name = None
            self.queue.clear()
            self.dropped_frames = 0

        if writer is not None:
            writer.release()
        if dropped_frames > 0:
            print(f"Local recording dropped {dropped_frames} old frames while encoding")
        return filepath

    @staticmethod
    def _prepare_frame(frame, frame_size):
        width, height = frame_size
        if frame.shape[1] != width or frame.shape[0] != height:
            frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_LINEAR)
        if not frame.flags["C_CONTIGUOUS"]:
            frame = np.ascontiguousarray(frame)
        return frame.copy()

    def _worker_loop(self):
        while True:
            with self.cond:
                while not self.queue and self.running:
                    self.cond.wait()
                if not self.queue and not self.running:
                    break
                frame = self.queue.popleft()

            try:
                self.writer.write(frame)
            except Exception as exc:
                print(f"Local recording write error: {exc}")


class NxControlClient:
    def __init__(self, host, port, status_period_sec=DEFAULT_STATUS_PERIOD_SEC):
        self.host = host
        self.port = port
        self.status_period_sec = max(float(status_period_sec), 0.2)

        self.lock = threading.Lock()
        self.stop_event = threading.Event()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.2)

        self.state = {
            "servo_enabled": False,
            "tracking_enabled": False,
            "detection_enabled": False,
            "frame_logging_enabled": False,
            "video_recording_enabled": False,
            "camera_mode": "auto",
            "gimbal_control_mode": "heading",
            "gimbal_auto_switch": True,
            "auto_select_target": True,
            "short_auto_select_target": True,
            "long_auto_select_target": True,
            "selected_target_id": 0,
            "selected_target_route": "active",
            "selected_target_routes": [],
            "short_selected_target_id": 0,
            "long_selected_target_id": 0,
            "area_thresh_to_short": 200.0,
            "tracking_loop_params": default_tracking_loop_params(),
            "active_camera_type": -1,
            "short_error_fps": 0.0,
            "long_error_fps": 0.0,
            "short_tracker": default_tracker_status(),
            "long_tracker": default_tracker_status(),
            "los_rate": default_axis_status(),
            "frame_angle": default_axis_status(),
            "uav_distance": default_scalar_status(),
            "last_status_time": 0.0,
            "last_error": "",
        }

        self.recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self.status_thread = threading.Thread(target=self._status_loop, daemon=True)

    def start(self):
        self.recv_thread.start()
        self.status_thread.start()
        self.request_status()

    def stop(self):
        self.stop_event.set()
        self.recv_thread.join(timeout=1.0)
        self.status_thread.join(timeout=1.0)
        self.sock.close()

    def snapshot(self):
        with self.lock:
            snapshot = dict(self.state)
            snapshot["short_tracker"] = dict(self.state["short_tracker"])
            snapshot["long_tracker"] = dict(self.state["long_tracker"])
            snapshot["los_rate"] = dict(self.state["los_rate"])
            snapshot["frame_angle"] = dict(self.state["frame_angle"])
            snapshot["uav_distance"] = dict(self.state["uav_distance"])
            snapshot["selected_target_routes"] = list(self.state["selected_target_routes"])
            snapshot["tracking_loop_params"] = {
                "short": dict(self.state["tracking_loop_params"]["short"]),
                "long": dict(self.state["tracking_loop_params"]["long"]),
            }
            return snapshot

    def request_status(self):
        self._send_json({"cmd": "status"})

    def toggle_servo(self):
        with self.lock:
            new_value = not self.state["servo_enabled"]
            self.state["servo_enabled"] = new_value
        self._send_json({"cmd": "servo", "enable": new_value})
        return new_value

    def toggle_tracking(self):
        with self.lock:
            new_value = not self.state["tracking_enabled"]
            self.state["tracking_enabled"] = new_value
        self._send_json({"cmd": "track", "enable": new_value})
        return new_value

    def toggle_detection(self):
        with self.lock:
            new_value = not self.state["detection_enabled"]
            self.state["detection_enabled"] = new_value
        self._send_json({"cmd": "detect", "enable": new_value})
        return new_value

    def toggle_video_recording(self):
        with self.lock:
            new_value = not self.state["video_recording_enabled"]
            self.state["video_recording_enabled"] = new_value
        self._send_json_burst({"cmd": "record", "enable": new_value})
        return new_value

    def set_camera_mode(self, mode):
        mode = normalize_camera_mode(mode)
        with self.lock:
            self.state["camera_mode"] = mode
        self._send_json_burst({"cmd": "camera_mode", "mode": mode})
        return mode

    def set_gimbal_control_mode(self, mode):
        mode = normalize_gimbal_control_mode(mode)
        with self.lock:
            self.state["gimbal_control_mode"] = mode
        self._send_json_burst({"cmd": "gimbal_mode", "mode": mode})
        return mode

    def set_gimbal_auto_switch(self, enabled):
        enabled = bool(enabled)
        with self.lock:
            self.state["gimbal_auto_switch"] = enabled
        self._send_json_burst({"cmd": "gimbal_auto", "enable": enabled})
        return enabled

    def toggle_gimbal_auto_switch(self):
        with self.lock:
            current = bool(self.state.get("gimbal_auto_switch", False))
        return self.set_gimbal_auto_switch(not current)

    def set_auto_select_target(self, enabled):
        enabled = bool(enabled)
        with self.lock:
            gimbal_mode = normalize_gimbal_control_mode(
                self.state.get("gimbal_control_mode", "target")
            )
            gimbal_auto_switch = bool(self.state.get("gimbal_auto_switch", False))
            self.state["auto_select_target"] = enabled
            self.state["short_auto_select_target"] = enabled
            self.state["long_auto_select_target"] = enabled
        self._send_json_burst({"cmd": "auto_select_target", "enable": enabled})

        # The remote bridge couples AutoPick to the gimbal auto/mode controls.
        # Restore both values so this button only changes target selection.
        self.set_gimbal_control_mode(gimbal_mode)
        self.set_gimbal_auto_switch(gimbal_auto_switch)
        return enabled

    def toggle_auto_select_target(self):
        with self.lock:
            current = bool(self.state.get("auto_select_target", True))
        return self.set_auto_select_target(not current)

    def set_selected_target_id(self, target_id, route="active", force=False):
        target_id = int(target_id)
        if target_id <= 0:
            raise ValueError("selected target id must be positive; use reset_multi_select")
        route = normalize_target_route(route)
        with self.lock:
            # Same id + same route is already the current selection; keep local
            # state in sync, but avoid re-sending the UDP burst.
            same_selection = (
                int(self.state.get("selected_target_id", 0)) == target_id
                and normalize_target_route(self.state.get("selected_target_route", "active"))
                == route
            )
            self.state["selected_target_id"] = target_id
            self.state["selected_target_route"] = route
            if target_id > 0:
                self.state["gimbal_control_mode"] = "target"
                self.state["gimbal_auto_switch"] = False
        if same_selection and not force:
            return target_id, route
        self._send_json_burst({"cmd": "selected_target_id", "id": target_id, "route": route})
        return target_id, route

    def reset_multi_select(self, route="both"):
        route = normalize_target_route(route)
        with self.lock:
            gimbal_mode = normalize_gimbal_control_mode(
                self.state.get("gimbal_control_mode", "target")
            )
            gimbal_auto_switch = bool(self.state.get("gimbal_auto_switch", False))
            self.state["selected_target_id"] = 0
            self.state["selected_target_route"] = route
            if route == "short":
                routes = ["short"]
            elif route == "long":
                routes = ["long"]
            else:
                routes = ["short", "long"]
            self.state["selected_target_routes"] = list(routes)
            for key in routes:
                self.state[f"{key}_selected_target_id"] = 0
        self._send_json_burst({"cmd": "reset_multi_select", "route": route})

        # Resetting target selection must not change the gimbal control row.
        self.set_gimbal_control_mode(gimbal_mode)
        self.set_gimbal_auto_switch(gimbal_auto_switch)
        return route, routes

    def adjust_l2s_threshold(self, delta):
        with self.lock:
            current = safe_float(self.state.get("area_thresh_to_short", 0.0), 0.0)
            new_value = max(0.0, current + float(delta))
            self.state["area_thresh_to_short"] = new_value
        self._send_json_burst({"cmd": "l2s_threshold", "value": new_value})
        return new_value

    def adjust_tracking_loop_param(self, group, field, delta):
        group = normalize_tracking_loop_group(group)
        field = normalize_tracking_loop_field(field)
        min_value, max_value = tracking_loop_field_bounds(field)
        with self.lock:
            params = normalize_tracking_loop_param_set(
                self.state["tracking_loop_params"].get(group, {}),
                default_tracking_loop_param_set(1 if group == "long" else 0),
            )
            params[field] = clamp_int(params.get(field, 0) + int(delta), min_value, max_value)
            self.state["tracking_loop_params"][group] = dict(params)

        payload = {"cmd": "tracking_loop_params", "group": group}
        payload.update(params)
        self._send_json_burst(payload)
        return dict(params)

    def _send_json(self, payload):
        try:
            data = json.dumps(payload).encode("utf-8")
            self.sock.sendto(data, (self.host, self.port))
        except OSError as exc:
            with self.lock:
                self.state["last_error"] = str(exc)

    def _send_json_burst(self, payload, repeat=CONTROL_BURST_COUNT, interval_sec=CONTROL_BURST_INTERVAL_SEC):
        for idx in range(max(int(repeat), 1)):
            self._send_json(payload)
            if idx + 1 < repeat:
                time.sleep(max(float(interval_sec), 0.0))

    def _status_loop(self):
        while not self.stop_event.is_set():
            self.request_status()
            time.sleep(self.status_period_sec)

    def _recv_loop(self):
        while not self.stop_event.is_set():
            try:
                data, _addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue

            with self.lock:
                if "servo_enabled" in payload:
                    self.state["servo_enabled"] = bool(payload["servo_enabled"])
                if "tracking_enabled" in payload:
                    self.state["tracking_enabled"] = bool(payload["tracking_enabled"])
                if "detection_enabled" in payload:
                    self.state["detection_enabled"] = bool(payload["detection_enabled"])
                if "frame_logging_enabled" in payload:
                    self.state["frame_logging_enabled"] = bool(payload["frame_logging_enabled"])
                if "video_recording_enabled" in payload:
                    self.state["video_recording_enabled"] = bool(payload["video_recording_enabled"])
                if "camera_mode" in payload:
                    self.state["camera_mode"] = normalize_camera_mode(
                        payload["camera_mode"],
                        default=self.state["camera_mode"],
                    )
                if "area_thresh_to_short" in payload:
                    self.state["area_thresh_to_short"] = max(
                        0.0,
                        safe_float(payload["area_thresh_to_short"], self.state["area_thresh_to_short"]),
                    )
                if "gimbal_control_mode" in payload:
                    self.state["gimbal_control_mode"] = normalize_gimbal_control_mode(
                        payload["gimbal_control_mode"],
                        default=self.state["gimbal_control_mode"],
                    )
                if "gimbal_auto_switch" in payload:
                    self.state["gimbal_auto_switch"] = bool(payload["gimbal_auto_switch"])
                if "auto_select_target" in payload:
                    self.state["auto_select_target"] = bool(payload["auto_select_target"])
                if "short_auto_select_target" in payload:
                    self.state["short_auto_select_target"] = bool(payload["short_auto_select_target"])
                if "long_auto_select_target" in payload:
                    self.state["long_auto_select_target"] = bool(payload["long_auto_select_target"])
                if "selected_target_id" in payload:
                    self.state["selected_target_id"] = max(
                        0,
                        safe_int(payload["selected_target_id"], self.state["selected_target_id"]),
                    )
                if "selected_target_route" in payload:
                    self.state["selected_target_route"] = normalize_target_route(
                        payload["selected_target_route"],
                        default=self.state["selected_target_route"],
                    )
                if "selected_target_routes" in payload and isinstance(payload["selected_target_routes"], list):
                    self.state["selected_target_routes"] = [
                        normalize_target_route(route)
                        for route in payload["selected_target_routes"]
                        if normalize_target_route(route) in ("short", "long")
                    ]
                if "short_selected_target_id" in payload:
                    self.state["short_selected_target_id"] = max(
                        0,
                        safe_int(payload["short_selected_target_id"], self.state["short_selected_target_id"]),
                    )
                if "long_selected_target_id" in payload:
                    self.state["long_selected_target_id"] = max(
                        0,
                        safe_int(payload["long_selected_target_id"], self.state["long_selected_target_id"]),
                    )
                if "tracking_loop_params" in payload:
                    self.state["tracking_loop_params"] = merge_tracking_loop_params(
                        self.state["tracking_loop_params"],
                        payload["tracking_loop_params"],
                    )
                if payload.get("cmd") == "l2s_threshold" and "value" in payload:
                    self.state["area_thresh_to_short"] = max(
                        0.0,
                        safe_float(payload["value"], self.state["area_thresh_to_short"]),
                    )
                if payload.get("cmd") == "camera_mode" and "mode" in payload:
                    self.state["camera_mode"] = normalize_camera_mode(
                        payload["mode"],
                        default=self.state["camera_mode"],
                    )
                if payload.get("cmd") == "gimbal_mode" and "mode" in payload:
                    self.state["gimbal_control_mode"] = normalize_gimbal_control_mode(
                        payload["mode"],
                        default=self.state["gimbal_control_mode"],
                    )
                if payload.get("cmd") == "gimbal_auto" and "enable" in payload:
                    self.state["gimbal_auto_switch"] = bool(payload["enable"])
                if payload.get("cmd") == "auto_select_target" and "enable" in payload:
                    enabled = bool(payload["enable"])
                    self.state["auto_select_target"] = enabled
                    self.state["short_auto_select_target"] = enabled
                    self.state["long_auto_select_target"] = enabled
                    if "gimbal_auto_switch" in payload:
                        self.state["gimbal_auto_switch"] = bool(payload["gimbal_auto_switch"])
                    if "gimbal_control_mode" in payload:
                        self.state["gimbal_control_mode"] = normalize_gimbal_control_mode(
                            payload["gimbal_control_mode"],
                            default=self.state["gimbal_control_mode"],
                        )
                if (
                    payload.get("cmd") == "selected_target_id"
                    and "id" in payload
                    and "selected_target_id" not in payload
                ):
                    self.state["selected_target_id"] = max(
                        0,
                        safe_int(payload["id"], self.state["selected_target_id"]),
                    )
                if payload.get("cmd") == "selected_target_id" and "route" in payload:
                    self.state["selected_target_route"] = normalize_target_route(
                        payload["route"],
                        default=self.state["selected_target_route"],
                    )
                if payload.get("cmd") == "selected_target_id" and isinstance(payload.get("routes"), list):
                    self.state["selected_target_routes"] = [
                        normalize_target_route(route)
                        for route in payload["routes"]
                        if normalize_target_route(route) in ("short", "long")
                    ]
                if payload.get("cmd") == "selected_target_id" and "gimbal_auto_switch" in payload:
                    self.state["gimbal_auto_switch"] = bool(payload["gimbal_auto_switch"])
                if payload.get("cmd") == "selected_target_id" and "gimbal_control_mode" in payload:
                    self.state["gimbal_control_mode"] = normalize_gimbal_control_mode(
                        payload["gimbal_control_mode"],
                        default=self.state["gimbal_control_mode"],
                    )
                if payload.get("cmd") == "reset_multi_select":
                    self.state["selected_target_id"] = 0
                    self.state["selected_target_route"] = normalize_target_route(
                        payload.get("selected_target_route", payload.get("route", "both")),
                        default="both",
                    )
                    if isinstance(payload.get("selected_target_routes"), list):
                        self.state["selected_target_routes"] = [
                            normalize_target_route(route)
                            for route in payload["selected_target_routes"]
                            if normalize_target_route(route) in ("short", "long")
                        ]
                    elif isinstance(payload.get("routes"), list):
                        self.state["selected_target_routes"] = [
                            normalize_target_route(route)
                            for route in payload["routes"]
                            if normalize_target_route(route) in ("short", "long")
                        ]
                    for key in self.state["selected_target_routes"]:
                        self.state[f"{key}_selected_target_id"] = 0
                    if "gimbal_auto_switch" in payload:
                        self.state["gimbal_auto_switch"] = bool(payload["gimbal_auto_switch"])
                    if "gimbal_control_mode" in payload:
                        self.state["gimbal_control_mode"] = normalize_gimbal_control_mode(
                            payload["gimbal_control_mode"],
                            default=self.state["gimbal_control_mode"],
                        )
                if payload.get("cmd") == "tracking_loop_params" and "params" in payload:
                    group = normalize_tracking_loop_group(payload.get("group", "short"))
                    current = self.state["tracking_loop_params"].get(
                        group,
                        default_tracking_loop_param_set(1 if group == "long" else 0),
                    )
                    self.state["tracking_loop_params"][group] = normalize_tracking_loop_param_set(
                        payload["params"],
                        current,
                    )
                if "active_camera_type" in payload:
                    self.state["active_camera_type"] = int(payload["active_camera_type"])
                if "short_error_fps" in payload:
                    self.state["short_error_fps"] = float(payload["short_error_fps"])
                if "long_error_fps" in payload:
                    self.state["long_error_fps"] = float(payload["long_error_fps"])
                if "short_tracker" in payload:
                    self.state["short_tracker"] = merge_tracker_status(
                        self.state["short_tracker"],
                        payload["short_tracker"],
                    )
                if "long_tracker" in payload:
                    self.state["long_tracker"] = merge_tracker_status(
                        self.state["long_tracker"],
                        payload["long_tracker"],
                    )
                if "los_rate" in payload:
                    self.state["los_rate"] = merge_axis_status(
                        self.state["los_rate"],
                        payload["los_rate"],
                    )
                if "frame_angle" in payload:
                    self.state["frame_angle"] = merge_axis_status(
                        self.state["frame_angle"],
                        payload["frame_angle"],
                    )
                if "uav_distance" in payload:
                    self.state["uav_distance"] = merge_scalar_status(
                        self.state["uav_distance"],
                        payload["uav_distance"],
                    )
                self.state["last_status_time"] = time.time()
                self.state["last_error"] = ""


class GimbalUdpController:
    def __init__(self, host, port, refresh_hz):
        self.host = host
        self.port = port
        self.refresh_hz = max(float(refresh_hz), 1.0)

        self.current_speed = float(DEFAULT_SPEED)
        self.yaw_vel = 0.0
        self.pitch_vel = 0.0
        self.enabled = False

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.listener = None
        self.repeat_thread = threading.Thread(target=self._repeat_loop, daemon=True)

    def start(self):
        self.listener = keyboard.Listener(
            on_press=self._on_press,
            on_release=self._on_release,
        )
        self.listener.start()
        self.repeat_thread.start()

    def stop(self):
        self.stop_event.set()
        try:
            self.stop_motion()
        except OSError:
            pass

        if self.listener is not None:
            self.listener.stop()
            self.listener.join(timeout=1.0)

        self.repeat_thread.join(timeout=1.0)
        self.sock.close()

    def snapshot(self):
        with self.lock:
            return {
                "host": self.host,
                "port": self.port,
                "speed": self.current_speed,
                "yaw_vel": self.yaw_vel,
                "pitch_vel": self.pitch_vel,
                "enabled": self.enabled,
            }

    def _send_packet(self, text):
        self.sock.sendto(text.encode("utf-8"), (self.host, self.port))

    def _publish_velocity(self, repeat=1):
        with self.lock:
            packet = f"VEL {self.yaw_vel:g} {self.pitch_vel:g}"

        for idx in range(max(int(repeat), 1)):
            self._send_packet(packet)
            if idx + 1 < repeat:
                time.sleep(BURST_INTERVAL_SEC)

    def _send_home(self, repeat=BURST_COUNT):
        for idx in range(max(int(repeat), 1)):
            self._send_packet("HOME")
            if idx + 1 < repeat:
                time.sleep(BURST_INTERVAL_SEC)

    def send_home(self, repeat=BURST_COUNT):
        self.stop_motion(repeat=repeat)
        self._send_home(repeat=repeat)

    def stop_motion(self, repeat=BURST_COUNT):
        with self.lock:
            self.yaw_vel = 0.0
            self.pitch_vel = 0.0
        self._publish_velocity(repeat=repeat)

    def set_enabled(self, enabled):
        enabled = bool(enabled)
        should_stop = False
        with self.lock:
            if self.enabled == enabled:
                return
            self.enabled = enabled
            if not enabled:
                self.yaw_vel = 0.0
                self.pitch_vel = 0.0
                should_stop = True
        if should_stop:
            self._publish_velocity(repeat=BURST_COUNT)

    def is_enabled(self):
        with self.lock:
            return self.enabled

    def change_speed(self, delta):
        with self.lock:
            self.current_speed += delta
            if self.current_speed < 10.0:
                self.current_speed = 10.0
            if self.current_speed > 3000.0:
                self.current_speed = 3000.0
            speed_deg = self.current_speed / 10.0
        print(f"Current speed: {speed_deg:.1f} deg/s")

    def _on_press(self, key):
        if not self.is_enabled():
            return
        try:
            if key == keyboard.Key.left:
                with self.lock:
                    self.yaw_vel = -self.current_speed
                self._publish_velocity()
            elif key == keyboard.Key.right:
                with self.lock:
                    self.yaw_vel = self.current_speed
                self._publish_velocity()
            elif key == keyboard.Key.up:
                with self.lock:
                    self.pitch_vel = self.current_speed
                self._publish_velocity()
            elif key == keyboard.Key.down:
                with self.lock:
                    self.pitch_vel = -self.current_speed
                self._publish_velocity()
            elif key == keyboard.Key.space:
                self.stop_motion()
                self._send_home()
                print(">>> HOME sent <<<")
            elif hasattr(key, "char") and key.char:
                if key.char == "+":
                    self.change_speed(SPEED_STEP)
                elif key.char == "-":
                    self.change_speed(-SPEED_STEP)
        except AttributeError:
            pass

    def _on_release(self, key):
        if not self.is_enabled():
            if key == keyboard.Key.esc:
                self.stop_event.set()
                return False
            return
        if key in [keyboard.Key.up, keyboard.Key.down]:
            with self.lock:
                self.pitch_vel = 0.0
            self._publish_velocity(repeat=BURST_COUNT)
        elif key in [keyboard.Key.left, keyboard.Key.right]:
            with self.lock:
                self.yaw_vel = 0.0
            self._publish_velocity(repeat=BURST_COUNT)
        elif key == keyboard.Key.esc:
            self.stop_event.set()
            return False

    def _repeat_loop(self):
        period = 1.0 / self.refresh_hz
        while not self.stop_event.is_set():
            with self.lock:
                moving = self.enabled and (self.yaw_vel != 0.0 or self.pitch_vel != 0.0)
            if moving:
                try:
                    self._publish_velocity()
                except OSError:
                    return
                time.sleep(period)
            else:
                time.sleep(0.02)


def fit_to_height(image, target_height):
    src_h, src_w = image.shape[:2]
    if src_h == target_height:
        return image
    target_width = max(1, int(round(src_w * target_height / float(src_h))))
    return cv2.resize(image, (target_width, target_height), interpolation=cv2.INTER_LINEAR)


def placeholder_frame(title, width, height, message):
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    canvas[:] = (24, 24, 24)

    cv2.putText(canvas, title, (24, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 220, 255), 2)
    cv2.putText(canvas, message, (24, 92), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (220, 220, 220), 2)
    return canvas


def annotate(image, title, port, frame_id, err_fps, last_ok_time, stale_after_sec):
    age = time.time() - last_ok_time if last_ok_time > 0 else 1e9
    is_stale = age > stale_after_sec
    status = f"{title} err fps {safe_float(err_fps, 0.0):.1f}"
    color = (0, 0, 255) if is_stale else (0, 255, 0)

    cv2.putText(image, status, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1)
    return image


def draw_stream_border(image, active=False):
    border_color = (80, 220, 80) if active else (130, 130, 130)
    border_thickness = 4 if active else 2
    h, w = image.shape[:2]
    cv2.rectangle(image, (2, 2), (w - 3, h - 3), border_color, border_thickness)
    return image


def tracker_panel_line_values(tracker, err_fps):
    return (
        f"conf {safe_float(tracker.get('conf', 0.0)):.2f} | "
        f"box {safe_float(tracker.get('w', 0.0)):.0f}x{safe_float(tracker.get('h', 0.0)):.0f}",
        (
            f"err {safe_float(tracker.get('err_x', 0.0)):.0f},"
            f"{safe_float(tracker.get('err_y', 0.0)):.0f} "
            f"mag {safe_float(tracker.get('err_mag', 0.0)):.0f} | "
            f"lost {safe_int(tracker.get('err_lost', 1))} | "
            f"err fps {safe_float(err_fps, 0.0):.1f}"
        ),
    )


def tracker_info_panel(width, label, tracker, active=False, err_fps=0.0):
    panel_h = 78
    panel = np.zeros((panel_h, width, 3), dtype=np.uint8)
    panel[:] = (20, 20, 20)
    state = safe_int(tracker.get("state", TRACKER_STATE_UNKNOWN), TRACKER_STATE_UNKNOWN)
    state_color = tracker_state_color(state)
    border_color = (80, 220, 80) if active else (70, 70, 70)
    cv2.rectangle(panel, (0, 0), (width - 1, panel_h - 1), border_color, 2)

    header = f"{label} {'ACTIVE' if active else 'STANDBY'}"
    detail, err = tracker_panel_line_values(tracker, err_fps)
    put_fit_text(panel, header, (12, 25), width - 24, 0.72, state_color, 2)
    put_fit_text(panel, detail, (12, 50), width - 24, 0.62, (235, 235, 235), 2)
    put_fit_text(panel, err, (12, 70), width - 24, 0.58, (220, 220, 220), 1)
    return panel


def bool_text(value):
    return "ON" if value else "OFF"


def active_camera_text(value):
    try:
        camera_type = int(value)
    except (TypeError, ValueError):
        return "N/A"
    if camera_type == 0:
        return "SHORT"
    if camera_type == 1:
        return "LONG"
    return "N/A"


def effective_active_camera_type(nx_state):
    active_type = safe_int(nx_state.get("active_camera_type", -1), -1)
    if active_type in (0, 1):
        return active_type

    mode = normalize_camera_mode(nx_state.get("camera_mode", "auto"))
    if mode == "short":
        return 0
    if mode == "long":
        return 1

    short_tracker = nx_state.get("short_tracker", default_tracker_status())
    long_tracker = nx_state.get("long_tracker", default_tracker_status())
    candidates = []
    for camera_type, tracker in ((0, short_tracker), (1, long_tracker)):
        state = safe_int(tracker.get("state", TRACKER_STATE_UNKNOWN), TRACKER_STATE_UNKNOWN)
        rect_age = safe_float(tracker.get("rect_age", -1.0), -1.0)
        error_age = safe_float(tracker.get("error_age", -1.0), -1.0)
        err_lost = safe_int(tracker.get("err_lost", 1), 1)
        fresh_rect = rect_age >= 0.0 and rect_age <= 1.5
        fresh_error = error_age >= 0.0 and error_age <= 1.5
        if state == TRACKER_STATE_TRACKING and fresh_rect:
            candidates.append((0, rect_age, camera_type))
        elif err_lost == 0 and fresh_error:
            candidates.append((1, error_age, camera_type))

    if candidates:
        candidates.sort()
        return candidates[0][2]
    return -1


def tracker_state_text(value):
    return TRACKER_STATE_NAMES.get(safe_int(value, TRACKER_STATE_UNKNOWN), "UNKNOWN")


def tracker_state_color(value):
    return TRACKER_STATE_COLORS.get(safe_int(value, TRACKER_STATE_UNKNOWN), (170, 170, 170))


def valid_age_text(age):
    age = safe_float(age, -1.0)
    return f"{age:.1f}s" if age >= 0.0 else "N/A"


def axis_status_text(label, status, unit):
    if not isinstance(status, dict) or not status.get("valid", False):
        return f"{label} N/A"
    x = safe_float(status.get("x", 0.0), 0.0)
    y = safe_float(status.get("y", 0.0), 0.0)
    z = safe_float(status.get("z", 0.0), 0.0)
    age = safe_float(status.get("age", -1.0), -1.0)
    return f"{label} X {x:.2f} Y {y:.2f} Z {z:.2f} {unit} age {valid_age_text(age)}"


def axis_compact_text(label, status):
    if not isinstance(status, dict) or not status.get("valid", False):
        return f"{label}(N/A)"
    x = safe_float(status.get("x", 0.0), 0.0)
    y = safe_float(status.get("y", 0.0), 0.0)
    z = safe_float(status.get("z", 0.0), 0.0)
    return f"{label}({x:.2f},{y:.2f},{z:.2f})"


def axis_status_color(status, stale_after_sec=1.0):
    if not isinstance(status, dict) or not status.get("valid", False):
        return (170, 170, 170)
    age = safe_float(status.get("age", -1.0), -1.0)
    if age < 0.0 or age > stale_after_sec:
        return (0, 0, 255)
    return (80, 220, 80)


def scalar_status_text(label, status, unit):
    if not isinstance(status, dict) or not status.get("valid", False):
        return f"{label} N/A"
    value = safe_float(status.get("value", 0.0), 0.0)
    age = safe_float(status.get("age", -1.0), -1.0)
    if value < 0.0:
        return f"{label} N/A age {valid_age_text(age)}"
    return f"{label} {value:.2f} {unit} age {valid_age_text(age)}"


def scalar_compact_text(label, status):
    if not isinstance(status, dict) or not status.get("valid", False):
        return f"{label}(N/A)"
    value = safe_float(status.get("value", 0.0), 0.0)
    if value < 0.0:
        return f"{label}(N/A)"
    return f"{label}({value:.2f})"


def scalar_status_color(status, stale_after_sec=1.0):
    if not isinstance(status, dict) or not status.get("valid", False):
        return (170, 170, 170)
    value = safe_float(status.get("value", 0.0), 0.0)
    if value < 0.0:
        return (170, 170, 170)
    age = safe_float(status.get("age", -1.0), -1.0)
    if age < 0.0 or age > stale_after_sec:
        return (0, 0, 255)
    return (80, 220, 80)


def put_status_text(canvas, text, origin, max_width, scale, color, thickness=1):
    font = cv2.FONT_HERSHEY_SIMPLEX
    text_width = cv2.getTextSize(text, font, scale, thickness)[0][0]
    if text_width > max_width and text_width > 0:
        scale = max(0.32, scale * float(max_width) / float(text_width))
    shadow_origin = (origin[0] + 1, origin[1] + 1)
    cv2.putText(canvas, text, shadow_origin, font, scale, (0, 0, 0), thickness + 1)
    cv2.putText(canvas, text, origin, font, scale, color, thickness)


def draw_top_left_status(canvas, nx_state, color):
    dframe_status = nx_state.get("los_rate", default_axis_status())
    frame_status = nx_state.get("frame_angle", default_axis_status())
    distance_status = nx_state.get("uav_distance", default_scalar_status())
    rows = [
        axis_compact_text("df", dframe_status),
        axis_compact_text("f", frame_status),
        scalar_compact_text("d", distance_status),
    ]
    x = 12
    y0 = 46
    line_step = 18
    max_width = max(1, canvas.shape[1] - x - 12)
    for idx, text in enumerate(rows):
        put_status_text(canvas, text, (x, y0 + idx * line_step), max_width, 0.50, color, 1)


def tracker_compact_text(label, tracker):
    state = tracker_state_text(tracker.get("state", TRACKER_STATE_UNKNOWN))
    if state == "TRACKING":
        state = "TRK"
    return f"{label} {state} state {safe_int(tracker.get('state_frames', 0))}f"


def draw_panel_line(canvas, text, x, y, color=(230, 230, 230), scale=0.58, thickness=1):
    cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness)


def put_fit_text(canvas, text, origin, max_width, scale, color, thickness):
    font = cv2.FONT_HERSHEY_SIMPLEX
    text_width = cv2.getTextSize(text, font, scale, thickness)[0][0]
    if text_width > max_width and text_width > 0:
        scale = max(0.34, scale * float(max_width) / float(text_width))
    cv2.putText(canvas, text, origin, font, scale, color, thickness)


def button_fill(active=False, accent=False):
    if accent:
        return (40, 90, 180)
    return (36, 130, 36) if active else (70, 70, 70)


def button_border(active=False, accent=False):
    if accent:
        return (90, 180, 255)
    return (80, 220, 80) if active else (160, 160, 160)


def build_camera_mode_button_specs(nx_state):
    mode = normalize_camera_mode(nx_state.get("camera_mode", "auto"))
    return [
        {
            "action": "mode_short",
            "label": "Short",
            "active": mode == "short",
            "accent": mode == "short",
        },
        {
            "action": "mode_long",
            "label": "Long",
            "active": mode == "long",
            "accent": mode == "long",
        },
        {
            "action": "mode_auto",
            "label": "Auto",
            "active": mode == "auto",
            "accent": mode == "auto",
        },
    ]


def build_gimbal_control_mode_button_specs(nx_state):
    mode = normalize_gimbal_control_mode(nx_state.get("gimbal_control_mode", "target"))
    auto_enabled = bool(nx_state.get("gimbal_auto_switch", False))
    return [
        {
            "action": "gimbal_mode_target",
            "label": "Target",
            "active": mode == "target",
            "accent": mode == "target",
        },
        {
            "action": "gimbal_mode_keyboard",
            "label": "Keyboard",
            "active": mode == "keyboard",
            "accent": mode == "keyboard",
        },
        {
            "action": "gimbal_mode_heading",
            "label": "Heading",
            "active": mode == "heading",
            "accent": mode == "heading",
        },
        {
            "action": "gimbal_mode_auto",
            "label": "Auto",
            "active": auto_enabled,
            "accent": auto_enabled,
        },
    ]


def build_l2s_threshold_button_specs():
    return [
        {"action": "l2s_minus_10", "label": "-10", "active": False, "accent": False, "delta": -10.0},
        {"action": "l2s_minus_1", "label": "-1", "active": False, "accent": False, "delta": -1.0},
        {"action": "l2s_plus_1", "label": "+1", "active": False, "accent": False, "delta": 1.0},
        {"action": "l2s_plus_10", "label": "+10", "active": False, "accent": False, "delta": 10.0},
    ]


def build_tracking_loop_group_specs(selected_group):
    selected_group = normalize_tracking_loop_group(selected_group)
    return [
        {
            "action": "pid_group_short",
            "label": "PID S",
            "active": selected_group == "short",
            "accent": selected_group == "short",
        },
        {
            "action": "pid_group_long",
            "label": "PID L",
            "active": selected_group == "long",
            "accent": selected_group == "long",
        },
    ]


def build_tracking_loop_field_specs(selected_field):
    selected_field = normalize_tracking_loop_field(selected_field)
    specs = []
    for field in VALID_TRACKING_LOOP_FIELDS:
        specs.append(
            {
                "action": f"pid_field_{field}",
                "label": TRACKING_LOOP_FIELD_LABELS[field],
                "active": selected_field == field,
                "accent": selected_field == field,
                "field": field,
            }
        )
    return specs


def build_tracking_loop_step_specs(group, field):
    group = normalize_tracking_loop_group(group)
    field = normalize_tracking_loop_field(field)
    return [
        {
            "action": "pid_adjust",
            "label": f"{step:+d}",
            "active": False,
            "accent": False,
            "group": group,
            "field": field,
            "delta": step,
        }
        for step in TRACKING_LOOP_STEP_VALUES
    ]


def build_target_route_button_specs(selected_route):
    selected_route = normalize_target_route(selected_route)
    return [
        {
            "action": "target_route_active",
            "label": "Active",
            "active": selected_route == "active",
            "accent": selected_route == "active",
            "route": "active",
        },
        {
            "action": "target_route_short",
            "label": "Short",
            "active": selected_route == "short",
            "accent": selected_route == "short",
            "route": "short",
        },
        {
            "action": "target_route_long",
            "label": "Long",
            "active": selected_route == "long",
            "accent": selected_route == "long",
            "route": "long",
        },
        {
            "action": "target_route_both",
            "label": "Both",
            "active": selected_route == "both",
            "accent": selected_route == "both",
            "route": "both",
        },
    ]


def target_id_input_text(target_id_input):
    if target_id_input.get("active", False):
        value = target_id_input.get("text", "")
        return value if value else "_"
    return ""


def build_button_specs(nx_state, recording, record_source):
    buttons = [
        {
            "action": "servo",
            "label": f"Servo {bool_text(nx_state['servo_enabled'])}",
            "active": nx_state["servo_enabled"],
            "accent": False,
        },
        {
            "action": "track",
            "label": f"Track {bool_text(nx_state['tracking_enabled'])}",
            "active": nx_state["tracking_enabled"],
            "accent": False,
        },
        {
            "action": "detect",
            "label": f"Detect {bool_text(nx_state['detection_enabled'])}",
            "active": nx_state["detection_enabled"],
            "accent": False,
        },
        {
            "action": "auto_select_target",
            "label": f"AutoPick {bool_text(nx_state.get('auto_select_target', True))}",
            "active": bool(nx_state.get("auto_select_target", True)),
            "accent": bool(nx_state.get("auto_select_target", True)),
        },
        {
            "action": "nx_record",
            "label": f"NX Record {bool_text(nx_state['video_recording_enabled'])}",
            "active": nx_state["video_recording_enabled"],
            "accent": nx_state["video_recording_enabled"],
        },
        {
            "action": "record_source",
            "label": f"Rec Src {record_source_text(record_source)}",
            "active": False,
            "accent": False,
        },
        {
            "action": "viewer_record",
            "label": "Local Rec ON" if recording else "Local Rec OFF",
            "active": recording,
            "accent": recording,
        },
        {
            "action": "status",
            "label": "Refresh",
            "active": False,
            "accent": False,
        },
    ]
    return buttons


def draw_l2s_threshold_controls(canvas, left, top, value, specs):
    text = f"L2S Th {value:.0f}"
    cv2.putText(canvas, text, (left + 16, top + 17),
                cv2.FONT_HERSHEY_SIMPLEX, 0.58, (230, 230, 230), 2)
    return draw_mode_buttons(canvas, left, top + 24, specs)


def draw_tracking_loop_controls(canvas, left, top, nx_state, selected_group, selected_field):
    selected_group = normalize_tracking_loop_group(selected_group)
    selected_field = normalize_tracking_loop_field(selected_field)
    params_by_group = merge_tracking_loop_params(
        default_tracking_loop_params(),
        nx_state.get("tracking_loop_params", {}),
    )
    params = params_by_group[selected_group]
    title = (
        f"{selected_group.upper()} PID L{params['lens_id']} "
        f"P{params['p']} I{params['i']} D{params['d']}"
    )
    put_fit_text(canvas, title, (left + 16, top + 17), BUTTON_WIDTH, 0.48, (230, 230, 230), 1)

    buttons = []
    group_specs = build_tracking_loop_group_specs(selected_group)
    buttons.extend(draw_mode_buttons(canvas, left, top + 24, group_specs))

    field_top = top + 24 + BUTTON_HEIGHT + BUTTON_GAP
    field_specs = build_tracking_loop_field_specs(selected_field)
    buttons.extend(draw_mode_buttons(canvas, left, field_top, field_specs))

    value = safe_int(params.get(selected_field, 0), 0)
    min_value, max_value = tracking_loop_field_bounds(selected_field)
    field_label = TRACKING_LOOP_FIELD_LABELS[selected_field]
    value_text = f"{field_label} {value}  ({min_value}-{max_value})"
    value_top = field_top + BUTTON_HEIGHT + BUTTON_GAP
    put_fit_text(canvas, value_text, (left + 16, value_top + 17), BUTTON_WIDTH, 0.50, (230, 230, 230), 1)

    step_specs = build_tracking_loop_step_specs(selected_group, selected_field)
    buttons.extend(draw_mode_buttons(canvas, left, value_top + 24, step_specs))
    return buttons


def draw_target_id_controls(canvas, left, top, nx_state, target_id_input, selected_route):
    selected_id = safe_int(nx_state.get("selected_target_id", 0), 0)
    state_route = normalize_target_route(nx_state.get("selected_target_route", selected_route))
    short_state_id = safe_int(nx_state.get("short_selected_target_id", 0), 0)
    long_state_id = safe_int(nx_state.get("long_selected_target_id", 0), 0)
    selected_route = normalize_target_route(
        target_id_input.get("route", selected_route) if target_id_input.get("active", False) else selected_route
    )
    input_active = bool(target_id_input.get("active", False))
    input_text = target_id_input_text(target_id_input)
    current_text = str(selected_id) if selected_id > 0 else "AUTO"
    title = f"Cmd ID {current_text}  {target_route_text(state_route)}"
    if input_active:
        title = f"Input ID {input_text}  {target_route_text(selected_route)}"
    put_fit_text(canvas, title, (left + 16, top + 17), BUTTON_WIDTH, 0.50, (230, 230, 230), 1)
    state_text = f"State S:{short_state_id if short_state_id > 0 else '-'} L:{long_state_id if long_state_id > 0 else '-'}"
    put_fit_text(canvas, state_text, (left + 16, top + 37), BUTTON_WIDTH, 0.45, (190, 210, 230), 1)

    route_top = top + 44
    buttons = draw_mode_buttons(canvas, left, route_top, build_target_route_button_specs(selected_route))

    action_top = route_top + BUTTON_HEIGHT + BUTTON_GAP
    action_specs = [
        {
            "action": "target_select",
            "label": "Enter" if input_active else "Select",
            "active": input_active,
            "accent": input_active,
        },
        {
            "action": "target_reset_multi",
            "label": "Multi",
            "active": False,
            "accent": True,
        },
    ]
    buttons.extend(draw_mode_buttons(canvas, left, action_top, action_specs))
    return buttons


def draw_mode_buttons(canvas, left, top, specs):
    x = left + 16
    gap = 8
    group_width = SIDEBAR_WIDTH - 32
    button_w = (group_width - gap * (len(specs) - 1)) // len(specs)
    buttons = []
    for spec in specs:
        label = spec["label"]
        rect = (x, top, x + button_w, top + BUTTON_HEIGHT)
        cv2.rectangle(canvas, (rect[0], rect[1]), (rect[2], rect[3]),
                      button_fill(spec["active"], spec["accent"]), -1)
        cv2.rectangle(canvas, (rect[0], rect[1]), (rect[2], rect[3]),
                      button_border(spec["active"], spec["accent"]), 2)
        scale = 0.55
        text_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0]
        max_text_w = max(1, button_w - 8)
        if text_size[0] > max_text_w:
            scale = max(0.42, scale * float(max_text_w) / float(text_size[0]))
            text_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0]
        text_x = rect[0] + max(4, (rect[2] - rect[0] - text_size[0]) // 2)
        text_y = rect[1] + 27
        cv2.putText(canvas, label, (text_x, text_y),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, (245, 245, 245), 2)
        button = {"action": spec["action"], "rect": rect}
        if "delta" in spec:
            button["delta"] = spec["delta"]
        if "group" in spec:
            button["group"] = spec["group"]
        if "field" in spec:
            button["field"] = spec["field"]
        if "route" in spec:
            button["route"] = spec["route"]
        buttons.append(button)
        x = rect[2] + gap
    return buttons


def draw_buttons(canvas, left, top, specs):
    x = left + 16
    y = top
    buttons = []
    for spec in specs:
        label = spec["label"]
        text_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)[0]
        button_w = BUTTON_WIDTH
        rect = (x, y, x + button_w, y + BUTTON_HEIGHT)
        cv2.rectangle(canvas, (rect[0], rect[1]), (rect[2], rect[3]),
                      button_fill(spec["active"], spec["accent"]), -1)
        cv2.rectangle(canvas, (rect[0], rect[1]), (rect[2], rect[3]),
                      button_border(spec["active"], spec["accent"]), 2)
        text_x = rect[0] + max(10, (rect[2] - rect[0] - text_size[0]) // 2)
        text_y = rect[1] + 27
        cv2.putText(canvas, label, (text_x, text_y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (245, 245, 245), 2)
        buttons.append({"action": spec["action"], "rect": rect})
        y = rect[3] + BUTTON_GAP
    return buttons


def draw_control_overlay(
    image,
    control_state,
    nx_state,
    recording=False,
    record_source="active",
    pid_group="short",
    pid_field="p",
    target_id_input=None,
    target_route="active",
):
    target_id_input = target_id_input or {"active": False, "text": "", "route": target_route}
    lines = []

    dframe_status = nx_state.get("los_rate", default_axis_status())
    lines.append(axis_status_text("DFRAME", dframe_status, "deg"))
    if recording:
        lines.append(f"[LOCAL REC {record_source_text(record_source)}]")
    if nx_state["last_error"]:
        lines.append(f"Control error: {nx_state['last_error']}")

    mode_specs = build_camera_mode_button_specs(nx_state)
    gimbal_mode_specs = build_gimbal_control_mode_button_specs(nx_state)
    l2s_threshold_specs = build_l2s_threshold_button_specs()
    button_specs = build_button_specs(nx_state, recording, record_source)
    min_sidebar_height = 980
    separator_w = 12
    output_height = max(image.shape[0], min_sidebar_height)
    output = np.zeros((output_height, image.shape[1] + separator_w + SIDEBAR_WIDTH, 3), dtype=np.uint8)
    output[: image.shape[0], : image.shape[1], :] = image
    if output_height > image.shape[0]:
        output[image.shape[0]:, : image.shape[1], :] = 18
    output[:, image.shape[1] : image.shape[1] + separator_w, :] = 32
    sidebar_left = image.shape[1] + separator_w
    output[:, sidebar_left:, :] = (18, 18, 18)

    line_y0 = 22
    line_step = 20
    for idx, text in enumerate(lines):
        y = line_y0 + idx * line_step
        color = axis_status_color(dframe_status) if idx == 0 else (230, 230, 230)
        cv2.putText(output, text, (sidebar_left + 16, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.54, color, 1)

    tracker_summary_top = line_y0 + len(lines) * line_step + (8 if lines else 0)
    active_type = effective_active_camera_type(nx_state)
    short_tracker = nx_state.get("short_tracker", default_tracker_status())
    long_tracker = nx_state.get("long_tracker", default_tracker_status())
    short_color = (80, 220, 80) if active_type == 0 else tracker_state_color(short_tracker.get("state", -1))
    long_color = (80, 220, 80) if active_type == 1 else tracker_state_color(long_tracker.get("state", -1))
    draw_panel_line(output, tracker_compact_text("SHORT", short_tracker), sidebar_left + 16, tracker_summary_top, short_color, 0.62, 2)
    draw_panel_line(output, tracker_compact_text("LONG", long_tracker), sidebar_left + 16, tracker_summary_top + 26, long_color, 0.62, 2)

    button_top = tracker_summary_top + 44
    buttons = draw_mode_buttons(output, sidebar_left, button_top, mode_specs)
    gimbal_mode_top = button_top + BUTTON_HEIGHT + BUTTON_GAP
    buttons.extend(draw_mode_buttons(output, sidebar_left, gimbal_mode_top, gimbal_mode_specs))
    l2s_top = gimbal_mode_top + BUTTON_HEIGHT + BUTTON_GAP
    buttons.extend(draw_l2s_threshold_controls(
        output,
        sidebar_left,
        l2s_top,
        safe_float(nx_state.get("area_thresh_to_short", 0.0), 0.0),
        l2s_threshold_specs,
    ))
    pid_top = l2s_top + 24 + BUTTON_HEIGHT + BUTTON_GAP
    buttons.extend(draw_tracking_loop_controls(output, sidebar_left, pid_top, nx_state, pid_group, pid_field))
    pid_controls_h = 24 + BUTTON_HEIGHT + BUTTON_GAP + BUTTON_HEIGHT + BUTTON_GAP + 24 + BUTTON_HEIGHT
    target_top = pid_top + pid_controls_h + BUTTON_GAP
    buttons.extend(draw_target_id_controls(
        output,
        sidebar_left,
        target_top,
        nx_state,
        target_id_input,
        target_route,
    ))
    target_controls_h = 44 + BUTTON_HEIGHT + BUTTON_GAP + BUTTON_HEIGHT
    buttons.extend(draw_buttons(output, sidebar_left, target_top + target_controls_h + BUTTON_GAP, button_specs))
    return output, buttons


def compose_view(short_data, long_data, short_port, long_port, display_height, stale_after_sec, nx_state):
    short_frame, short_id, short_time, short_error = short_data
    long_frame, long_id, long_time, long_error = long_data
    active_type = effective_active_camera_type(nx_state)
    short_tracker = nx_state.get("short_tracker", default_tracker_status())
    long_tracker = nx_state.get("long_tracker", default_tracker_status())
    short_error_fps = safe_float(nx_state.get("short_error_fps", 0.0), 0.0)
    long_error_fps = safe_float(nx_state.get("long_error_fps", 0.0), 0.0)
    short_age = time.time() - short_time if short_time > 0 else 1e9
    short_status_color = (0, 0, 255) if short_age > stale_after_sec else (0, 255, 0)

    if short_frame is None:
        short_view = placeholder_frame("SHORT", 640, display_height, short_error)
    else:
        short_view = annotate(
            fit_to_height(short_frame, display_height),
            "SHORT",
            short_port,
            short_id,
            short_error_fps,
            short_time,
            stale_after_sec,
        )
    short_view = draw_stream_border(short_view, active=active_type == 0)
    short_panel = tracker_info_panel(
        short_view.shape[1],
        "SHORT",
        short_tracker,
        active=active_type == 0,
        err_fps=short_error_fps,
    )
    short_view = np.vstack([short_view, short_panel])

    if long_frame is None:
        long_view = placeholder_frame("LONG", 640, display_height, long_error)
    else:
        long_view = annotate(
            fit_to_height(long_frame, display_height),
            "LONG",
            long_port,
            long_id,
            long_error_fps,
            long_time,
            stale_after_sec,
        )
    long_view = draw_stream_border(long_view, active=active_type == 1)
    long_panel = tracker_info_panel(
        long_view.shape[1],
        "LONG",
        long_tracker,
        active=active_type == 1,
        err_fps=long_error_fps,
    )
    long_view = np.vstack([long_view, long_panel])

    separator = np.full((short_view.shape[0], 12, 3), 32, dtype=np.uint8)
    combined = np.hstack([short_view, separator, long_view])
    draw_top_left_status(combined, nx_state, short_status_color)
    return combined


def resolve_active_record_source(short_data, long_data, nx_state):
    short_frame, _short_id, short_time, _short_error = short_data
    long_frame, _long_id, long_time, _long_error = long_data

    active_type = effective_active_camera_type(nx_state)
    if active_type == 0:
        return "short"
    if active_type == 1:
        return "long"

    mode = normalize_camera_mode(nx_state.get("camera_mode", "auto"))
    if mode in ("short", "long"):
        return mode

    if short_frame is not None and long_frame is not None:
        return "short" if short_time >= long_time else "long"
    if short_frame is not None:
        return "short"
    if long_frame is not None:
        return "long"
    return "short"


def select_record_frame(short_data, long_data, nx_state, record_source):
    record_source = normalize_record_source(record_source)
    actual_source = (
        resolve_active_record_source(short_data, long_data, nx_state)
        if record_source == "active"
        else record_source
    )

    if actual_source == "short":
        frame, frame_id = short_data[0], short_data[1]
    else:
        frame, frame_id = long_data[0], long_data[1]

    return frame, frame_id, actual_source


def parse_args():
    parser = argparse.ArgumentParser(description="Receive and view short/long TCP H264 streams.")
    parser.add_argument("--short-port", type=int, default=5600, help="TCP port for short stream")
    parser.add_argument("--long-port", type=int, default=5601, help="TCP port for long stream")
    parser.add_argument("--latency-ms", type=int, default=50, help="RTP jitterbuffer latency")
    parser.add_argument("--decoder", default="avdec_h264", help="GStreamer decoder element")
    parser.add_argument("--display-height", type=int, default=540, help="Display height per stream")
    parser.add_argument("--stale-after-sec", type=float, default=1.0, help="Mark stream stale after this age")
    parser.add_argument("--window-name", default="Dual TCP Viewer", help="OpenCV window title")
    parser.add_argument("--gimbal-host", default=DEFAULT_TARGET_HOST, help="NX IP for gimbal UDP control")
    parser.add_argument("--gimbal-port", type=int, default=DEFAULT_TARGET_PORT, help="NX UDP port for gimbal control")
    parser.add_argument("--gimbal-refresh-hz", type=float, default=DEFAULT_REFRESH_HZ, help="Refresh rate while holding a control key")
    parser.add_argument("--status-period-sec", type=float, default=DEFAULT_STATUS_PERIOD_SEC, help="Poll NX status over UDP")
    parser.add_argument("--record", action="store_true", help="Compatibility flag; local recording button is always shown")
    parser.add_argument("--record-source", default="active", choices=VALID_RECORD_SOURCES, help="Initial local recording source")
    parser.add_argument("--record-fps", type=float, default=20.0, help="Local recording output FPS")
    parser.add_argument("--record-queue", type=int, default=120, help="Max queued frames for local recording encoder")
    parser.add_argument(
        "--videos-dir",
        default="~/ground_station_videos",
        help="Ground-station local directory to save recorded videos",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    short_rx = StreamReceiver("SHORT", args.short_port, args.latency_ms, args.decoder)
    long_rx = StreamReceiver("LONG", args.long_port, args.latency_ms, args.decoder)
    gimbal = GimbalUdpController(args.gimbal_host, args.gimbal_port, args.gimbal_refresh_hz)
    nx_control = NxControlClient(args.gimbal_host, args.gimbal_port, args.status_period_sec)
    local_recorder = LocalStreamRecorder(args.videos_dir, args.record_fps, args.record_queue)

    short_rx.start()
    long_rx.start()
    gimbal.start()
    nx_control.start()

    cv2.namedWindow(args.window_name, cv2.WINDOW_NORMAL)
    ui_state = {
        "buttons": [],
        "record_toggle_requested": False,
        "record_source": normalize_record_source(args.record_source),
        "pid_group": "short",
        "pid_field": "p",
        "target_route": "active",
        "target_id_input": {
            "active": False,
            "text": "",
            "route": "active",
        },
    }

    def start_target_id_input():
        target_id = safe_int(nx_control.snapshot().get("selected_target_id", 0), 0)
        route = normalize_target_route(ui_state.get("target_route", "active"))
        ui_state["target_id_input"] = {
            "active": True,
            "text": str(target_id) if target_id > 0 else "",
            "route": route,
        }

    def cancel_target_id_input():
        ui_state["target_id_input"]["active"] = False
        ui_state["target_id_input"]["text"] = ""

    def submit_target_id_input():
        target_input = ui_state["target_id_input"]
        text = target_input.get("text", "").strip()
        if not text:
            print(">>> Target ID input empty; enter a positive ID or use Multi <<<")
            return
        target_id = max(0, safe_int(text, 0))
        if target_id <= 0:
            print(">>> Target ID must be positive; use Multi to reset selection mode <<<")
            return
        route = normalize_target_route(target_input.get("route", ui_state["target_route"]))
        ui_state["target_route"] = route
        target_input["active"] = False
        target_input["text"] = ""
        nx_control.set_selected_target_id(target_id, route)
        gimbal.set_enabled(False)
        print(f">>> Selected target ID {target_id} route={target_route_text(route)} <<<")

    def handle_target_id_key(key):
        target_input = ui_state["target_id_input"]
        if not target_input.get("active", False):
            return False
        if key in (13, 10):
            submit_target_id_input()
            return True
        if key == 27:
            cancel_target_id_input()
            print(">>> Target ID input cancelled <<<")
            return True
        if key in (8, 127):
            target_input["text"] = target_input.get("text", "")[:-1]
            return True
        if ord("0") <= key <= ord("9"):
            text = target_input.get("text", "")
            if len(text) < 6:
                target_input["text"] = text + chr(key)
            return True
        return True

    def on_mouse(event, x, y, _flags, _param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        for button in ui_state["buttons"]:
            x1, y1, x2, y2 = button["rect"]
            if x1 <= x <= x2 and y1 <= y <= y2:
                action = button["action"]
                if action == "servo":
                    new_state = nx_control.toggle_servo()
                    print(f">>> Servo {'ON' if new_state else 'OFF'} <<<")
                elif action == "track":
                    new_state = nx_control.toggle_tracking()
                    print(f">>> Tracking {'ON' if new_state else 'OFF'} <<<")
                elif action == "detect":
                    new_state = nx_control.toggle_detection()
                    print(f">>> Detection {'ON' if new_state else 'OFF'} <<<")
                elif action == "auto_select_target":
                    gimbal.set_enabled(False)
                    enabled = nx_control.toggle_auto_select_target()
                    cancel_target_id_input()
                    if enabled:
                        print(">>> AutoPick ON: allow highest-confidence selection <<<")
                    else:
                        print(">>> AutoPick OFF: manual target selection only <<<")
                elif action == "nx_record":
                    new_state = nx_control.toggle_video_recording()
                    print(f">>> NX recording {'ON' if new_state else 'OFF'} <<<")
                elif action == "record_source":
                    ui_state["record_source"] = next_record_source(ui_state["record_source"])
                    print(f">>> Local record source {record_source_text(ui_state['record_source'])} <<<")
                elif action == "mode_short":
                    mode = nx_control.set_camera_mode("short")
                    print(f">>> Camera mode {mode.upper()} <<<")
                elif action == "mode_long":
                    mode = nx_control.set_camera_mode("long")
                    print(f">>> Camera mode {mode.upper()} <<<")
                elif action == "mode_auto":
                    mode = nx_control.set_camera_mode("auto")
                    print(f">>> Camera mode {mode.upper()} <<<")
                elif action == "gimbal_mode_target":
                    gimbal.set_enabled(False)
                    mode = nx_control.set_gimbal_control_mode("target")
                    print(f">>> Gimbal control {mode.upper()} <<<")
                elif action == "gimbal_mode_keyboard":
                    mode = nx_control.set_gimbal_control_mode("keyboard")
                    gimbal.set_enabled(True)
                    print(f">>> Gimbal control {mode.upper()} <<<")
                elif action == "gimbal_mode_heading":
                    gimbal.set_enabled(False)
                    mode = nx_control.set_gimbal_control_mode("heading")
                    print(f">>> Gimbal control {mode.upper()} <<<")
                elif action == "gimbal_mode_auto":
                    enabled = nx_control.toggle_gimbal_auto_switch()
                    print(f">>> Gimbal Auto Switch {'ON' if enabled else 'OFF'} <<<")
                elif action.startswith("l2s_"):
                    delta = safe_float(button.get("delta", 0.0), 0.0)
                    value = nx_control.adjust_l2s_threshold(delta)
                    print(f">>> L->S threshold {value:.0f} <<<")
                elif action == "pid_group_short":
                    ui_state["pid_group"] = "short"
                    print(">>> PID group SHORT <<<")
                elif action == "pid_group_long":
                    ui_state["pid_group"] = "long"
                    print(">>> PID group LONG <<<")
                elif action.startswith("pid_field_"):
                    field = normalize_tracking_loop_field(button.get("field", action[10:]))
                    ui_state["pid_field"] = field
                    print(f">>> PID field {TRACKING_LOOP_FIELD_LABELS[field]} <<<")
                elif action == "pid_adjust":
                    group = normalize_tracking_loop_group(button.get("group", ui_state["pid_group"]))
                    field = normalize_tracking_loop_field(button.get("field", ui_state["pid_field"]))
                    delta = safe_int(button.get("delta", 0), 0)
                    params = nx_control.adjust_tracking_loop_param(group, field, delta)
                    ui_state["pid_group"] = group
                    ui_state["pid_field"] = field
                    print(
                        f">>> {group.upper()} PID {TRACKING_LOOP_FIELD_LABELS[field]} "
                        f"{params[field]} <<<"
                    )
                elif action.startswith("target_route_"):
                    route = normalize_target_route(button.get("route", action.split("_")[-1]))
                    ui_state["target_route"] = route
                    ui_state["target_id_input"]["route"] = route
                    print(f">>> Target route {target_route_text(route)} <<<")
                elif action == "target_select":
                    if ui_state["target_id_input"].get("active", False):
                        submit_target_id_input()
                    else:
                        gimbal.set_enabled(False)
                        start_target_id_input()
                        print(">>> Enter target ID digits, Enter to send, Esc to cancel <<<")
                elif action == "target_reset_multi":
                    route = "both"
                    ui_state["target_route"] = route
                    cancel_target_id_input()
                    nx_control.reset_multi_select(route)
                    gimbal.set_enabled(False)
                    print(f">>> Reset to multi-target selection route={target_route_text(route)} <<<")
                elif action == "status":
                    nx_control.request_status()
                    print(">>> Status requested <<<")
                elif action == "viewer_record":
                    ui_state["record_toggle_requested"] = True
                break

    cv2.setMouseCallback(args.window_name, on_mouse)
    print("-" * 60)
    print("Dual video viewer with NX control started")
    print(f"Video ports: short={args.short_port}, long={args.long_port}")
    print(f"NX control: udp://{args.gimbal_host}:{args.gimbal_port}")
    print("Move: arrow keys in Keyboard gimbal mode")
    print("Speed: + / -")
    print("Home: space")
    print("Switches: click buttons on the right panel")
    print(f"Local recordings: {local_recorder.videos_dir}")
    print("Quit: q / Esc")
    print("-" * 60)
    last_record_key = None

    try:
        while not gimbal.stop_event.is_set():
            short_data = short_rx.snapshot()
            long_data = long_rx.snapshot()
            nx_snapshot = nx_control.snapshot()
            gimbal.set_enabled(
                normalize_gimbal_control_mode(nx_snapshot.get("gimbal_control_mode", "target")) == "keyboard"
            )
            record_source = ui_state["record_source"]
            record_frame, record_frame_id, actual_record_source = select_record_frame(
                short_data,
                long_data,
                nx_snapshot,
                record_source,
            )

            if ui_state["record_toggle_requested"]:
                ui_state["record_toggle_requested"] = False
                if local_recorder.is_recording():
                    saved_file = local_recorder.stop()
                    last_record_key = None
                    print(f">>> Local recording finished: {saved_file} <<<")
                elif record_frame is None:
                    print(f">>> Local recording not started: no {actual_record_source.upper()} frame <<<")
                else:
                    try:
                        ok, message = local_recorder.start(record_frame, actual_record_source)
                    except OSError as exc:
                        ok, message = False, str(exc)
                    if ok:
                        last_record_key = (actual_record_source, record_frame_id)
                        print(f">>> Local recording started: {message} <<<")
                    else:
                        last_record_key = None
                        print(f">>> Local recording failed: {message} <<<")

            if local_recorder.is_recording() and record_frame is not None:
                record_key = (actual_record_source, record_frame_id)
                if record_key != last_record_key:
                    local_recorder.push(record_frame)
                    last_record_key = record_key

            frame = compose_view(
                short_data,
                long_data,
                args.short_port,
                args.long_port,
                args.display_height,
                args.stale_after_sec,
                nx_snapshot,
            )

            frame, buttons = draw_control_overlay(
                frame,
                gimbal.snapshot(),
                nx_snapshot,
                recording=local_recorder.is_recording(),
                record_source=record_source,
                pid_group=ui_state["pid_group"],
                pid_field=ui_state["pid_field"],
                target_id_input=ui_state["target_id_input"],
                target_route=ui_state["target_route"],
            )
            ui_state["buttons"] = buttons
            cv2.imshow(args.window_name, frame)

            key = cv2.waitKey(1) & 0xFF
            if handle_target_id_key(key):
                continue
            if key in (27, ord("q")):
                break
    finally:
        if local_recorder.is_recording():
            saved_file = local_recorder.stop()
            print(f">>> Local recording finished: {saved_file} <<<")

        nx_control.stop()
        gimbal.stop()
        short_rx.stop()
        long_rx.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
