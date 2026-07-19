# 多目标短焦搜索/长焦跟踪自启脚本

新增脚本：

```bash
/home/ubuntu/catkin_ws/1280_multi_assoc_tracker_short_long_recovery_autostart.sh
```

它启动以下窗口：

1. 1280x704 双相机输入。
2. `mul_track/multi_assoc_tracker_short_long_recovery.launch`，包含短焦/长焦检测器、多目标跟踪器、`camera_manager` 和短焦搜索恢复策略。
3. 双路视频桥接。
4. 1280 云台跟踪控制。

脚本使用独立的 tmux session：

```text
detect1280_short_long_recovery
```

不会改动或复用原来的 `detect1280` session。为了避免全局 ROS 话题和节点名冲突，如果检测到旧的 `detect1280` session 正在运行，新脚本会退出并提示先停止旧链路。

手动运行：

```bash
chmod +x /home/ubuntu/catkin_ws/1280_multi_assoc_tracker_short_long_recovery_autostart.sh
/home/ubuntu/catkin_ws/1280_multi_assoc_tracker_short_long_recovery_autostart.sh
```

查看窗口：

```bash
tmux attach -t detect1280_short_long_recovery
```

退出整套新链路：

```bash
tmux kill-session -t detect1280_short_long_recovery
```

脚本默认使用与现有 1280 链路相同的模型和视频目标地址。如需更换短焦/长焦模型，修改脚本顶部的 `SHORT_WEIGHTS`、`LONG_WEIGHTS`；如需更换视频目标地址，修改 `RESULT_HOST`。

如果要配置 systemd 开机启动，应新建独立 service，`ExecStart` 指向这个新脚本，不要覆盖原有 `detect1280.service`。
