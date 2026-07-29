# 多目标丢失后的短焦搜索与长焦持续跟踪

本功能全部放在新增文件中，原有 `mul_track`、`assoc_tracker_dual` 和
`camera_manager.py` 均未修改。

## 行为

状态机只包含两个状态：

```text
long_tracking
    长焦持续跟踪
    | 长焦连续丢失或长焦话题超时
    v
short_search
    短焦全画面搜索
    | 短焦同一目标连续稳定
    v
long_tracking
```

- 默认从长焦开始。
- 长焦处于 `TRACKING` 时一直保持长焦，不使用目标尺寸触发长焦到短焦切换。
- 长焦丢失需同时满足连续帧数和持续时间，避免单帧抖动误切换。
- 切入长焦后有初始化宽限期，宽限期内的 `INITIALIZING/LOST` 不会立即切回短焦。
- 默认读取 `/tracker_short/tracks` 和 `/tracker_long/tracks`。它按 `mul_track`
  每条轨迹 13 个字段解析，只要该路仍有任意 `TRACKING` 轨迹，就不判定整路丢失。
- 短焦稳定确认默认要求同一个正数目标 ID，防止多个目标之间跳转时误切长焦。

新增节点只发布 `/control/camera_mode`。相机路由、检测器/跟踪器使能、活动路由、
云台脱靶量转发仍由现有 `camera_manager.py` 负责，所以不要同时启动其他会持续发布
`/control/camera_mode` 的自动策略节点。

## 启动

已有双路 `mul_track` 和一个 `camera_manager` 正在运行时，只叠加策略节点：

```bash
roslaunch assoc_tracker_dual short_long_recovery.launch
```

从相机、两路检测器、两路多目标跟踪器开始启动完整链路：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker_short_long_recovery.launch
```

短焦和长焦使用不同模型时：

```bash
roslaunch assoc_tracker_dual multi_assoc_tracker_short_long_recovery.launch \
  short_yolo_weights:=/path/to/short.engine \
  long_yolo_weights:=/path/to/long.engine
```

## 关键参数

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `status_source` | `tracks` | 状态来源；兼容旧节点时可改为 `tracking_rect` |
| `short_stable_frames` | `10` | 短焦切长焦前连续稳定帧数 |
| `short_stable_sec` | `0.5` | 短焦切长焦前最短稳定时间 |
| `long_lost_confirm_frames` | `5` | 长焦切短焦前连续丢失帧数 |
| `long_lost_confirm_sec` | `0.3` | 长焦切短焦前最短丢失时间 |
| `long_startup_grace_sec` | `2.0` | 切入长焦后的初始化宽限期 |
| `route_timeout_sec` | `1.0` | 长焦输出静默多久后切短焦 |
| `require_same_short_target` | `true` | 稳定期间要求短焦目标 ID 不变 |
| `command_republish_sec` | `1.0` | 重新确认当前固定焦段的周期 |

示例：要求短焦稳定 20 帧且至少 1 秒后再切长焦：

```bash
roslaunch assoc_tracker_dual short_long_recovery.launch \
  short_stable_frames:=20 short_stable_sec:=1.0
```

## 运行状态

```text
/control/short_long_recovery_state
  disabled       策略或全局跟踪未开启
  short_search   短焦搜索
  long_tracking  长焦持续跟踪

/control/short_long_recovery_transition_reason
  最近一次切换原因
```

临时关闭/开启本策略：

```bash
rostopic pub -1 /control/short_long_recovery_enable std_msgs/Bool "data: false"
rostopic pub -1 /control/short_long_recovery_enable std_msgs/Bool "data: true"
```

关闭策略只释放焦段控制权，不会擅自改变当前相机模式。
