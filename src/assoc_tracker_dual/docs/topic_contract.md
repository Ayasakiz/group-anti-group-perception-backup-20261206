# Topic Contract

This package owns the shared ROS topic defaults used by `assoc_tracker_dual`,
`gimbal_control`, and `rtp_gimbal_bridge`. The canonical Python definition is
`scripts/assoc_topics.py`.

## External Interfaces

Stable inputs from hardware or upstream systems:

- `/camera0/camera_node/image_raw`: short/wide camera image.
- `/camera1/camera_node/image_raw`: long/tele camera image.
- `/flight/dframe_angles`: line-of-sight or frame angular-rate feedback.
- `/flight/frame_angles_p`: frame-angle feedback. `/flight/frame_angles` is a
  legacy alias only.
- `/ego/state`: aircraft attitude for gimbal heading geo guidance.
- `/flight/aircraft_lla_deg_m`: aircraft longitude, latitude, and altitude for
  gimbal heading geo guidance (`Vector3Stamped`: x=longitude, y=latitude,
  z=MSL altitude).
- `/target/state`: target longitude, latitude, and altitude for gimbal heading
  geo guidance.

Stable control and status topics:

- `/control/servo_enable`, `/control/servo_stop`,
  `/control/servo_enabled_state`.
- `/control/tracking_enable`, `/control/tracking_enabled_state`.
- `/control/detection_enable`, `/control/detection_enabled_state`.
- `/control/camera_mode`, `/control/camera_mode_state`,
  `/control/active_camera_type`.
- `/control/target_state`, `/control/uav_distance`.
- `/control/gimbal_control_mode`: external gimbal mode request to
  `camera_manager`.
- `/control/gimbal_control_mode_cmd`: internal manager-to-servo gimbal mode
  command.
- `/control/gimbal_control_mode_state`.
- `/control/gimbal_auto_switch`, `/control/gimbal_auto_switch_state`.
- `/control/gimbal_tracking_loop_params`,
  `/control/gimbal_tracking_loop_params_state`.
- `/control/frame_logging_enable`, `/control/frame_logging_enabled_state`.
- `/control/video_recording_enable`, `/control/video_recording_enabled_state`.

Stable gimbal command topics:

- `/gimbal/target_error`: final target error consumed by `gimbal_control`.
  Message type is `geometry_msgs/Quaternion`.
- `/gimbal/cmd_vel`: manual gimbal velocity command.
- `/gimbal/home`: gimbal home command.

## Route-Local Interfaces

Short route topics live under `/tracker_short`; long route topics live under
`/tracker_long`.

- `enable`: tracker enable.
- `detector_enable`: route-local detector enable, normally owned by
  `camera_manager`.
- `detection_enabled_state`: route-local detector state.
- `tracking_rect`: tracker box/state output.
- `target_error_internal`: route-local target error. `camera_manager` selects
  one route and republishes tracking-state errors to `/gimbal/target_error`.
  Lost/init internal errors are filtered by default; manager's `target_state`
  counter owns the resulting stop or target/heading switch behavior.
- `result_image`: route-local overlay/debug image.
- `result_fps`: route-local result-output FPS.

Two-stage route-local topics use the same namespace:

- `detector_enable_high`, `detector_enable_low`.
- `detection_high_enabled_state`, `detection_low_enabled_state`.
- `detection_stage`.

## Ownership Rules

- `camera_manager` owns `/gimbal/target_error`,
  `/control/tracking_enabled_state`, `/control/active_camera_type`,
  `/control/camera_mode_state`, `/control/area_thresh_to_short_state`,
  `/control/target_state`, `/control/uav_distance`,
  `/control/gimbal_auto_switch_state`, and all publication to the internal
  `/control/gimbal_control_mode_cmd` servo command topic.
- `gimbal_control` owns servo state, gimbal mode state, and tracking-loop
  parameter state. Its legacy target-state auto-switch path should stay disabled
  when `camera_manager` is running.
- Tracker nodes may keep algorithm-local hit/miss/lost counters required by
  `AssocTracker.step()`, but system-level target found/tracking/locked/lost
  counting is owned by `camera_manager`.
- `rtp_gimbal_bridge` translates UDP commands into `/control/*` and
  `/gimbal/*` command topics, and subscribes to state topics for UDP feedback.
- Tracker and detector nodes should publish route-local state by default. A
  global state topic may be configured for single-route launches, but dual-route
  launches must avoid multiple publishers on the same global state topic.
