# 1280 检测链路开机自启教程

本文档说明如何把 `/home/ubuntu/catkin_ws/1280_detect.sh` 这一套 ROS 检测链路改成开机自启，并说明程序报错、查看日志、关闭单个程序、重启单个程序的方法。

推荐方式是 `systemd + tmux`：

- `systemd` 负责开机自动启动。
- `tmux` 负责把 camera、tracker、video、gimbal_control 分成多个后台窗口，方便单独查看和控制。
- 不依赖 `gnome-terminal`，所以不需要进入图形桌面也能启动。

## 1. 安装 tmux

```bash
sudo apt update
sudo apt install -y tmux
```

## 2. 创建自启脚本

新建文件：

```bash
nano /home/ubuntu/catkin_ws/1280_detect_autostart.sh
```

写入下面内容：

```bash
#!/bin/bash
set -e

SESSION="detect1280"
WORKSPACE="/home/ubuntu/catkin_ws"
ENV_SETUP="source /opt/ros/noetic/setup.bash; source ${WORKSPACE}/devel/setup.bash; cd ${WORKSPACE}"

if ! command -v tmux >/dev/null 2>&1; then
    echo "tmux is not installed. Run: sudo apt install tmux"
    exit 1
fi

if tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "tmux session '${SESSION}' already exists."
    exit 0
fi

run_window() {
    local name="$1"
    local command="$2"

    tmux new-window -t "${SESSION}" -n "${name}" \
        "bash -lc '${ENV_SETUP}; echo [${name}] starting; ${command}; rc=\$?; echo; echo [${name}] exited with code \$rc; exec bash'"
}

tmux new-session -d -s "${SESSION}" -n camera \
    "bash -lc '${ENV_SETUP}; echo [camera] starting; roslaunch src/PLD80A-mipi/launch/dual_camera.launch width:=1280 height:=704; rc=\$?; echo; echo [camera] exited with code \$rc; exec bash'"

sleep 4

run_window "tracker" "roslaunch assoc_tracker_dual assoc_dual_tracker_fused.launch \
yolo_pkg:=yolov5_ros \
yolo_weights:=/home/ubuntu/catkin_ws/src/yolov5_ros/xiaobaji_yolov5s_best_2k_1280_int8.engine \
yolo_infer_w:=1280 \
yolo_infer_h:=704 \
area_thresh_to_long:=10 \
area_thresh_to_short:=50 \
publish_result_image:=false \
stream_result_h264:=true \
result_stream_host:=192.168.1.82 \
target_selection_enabled:=true"

run_window "video" "roslaunch rtp_gimbal_bridge dual_stream_gimbal_bridge.launch target_host:=192.168.1.82"

run_window "gimbal_control" "roslaunch gimbal_control 1280_gimbal_tracking.launch"

tmux list-windows -t "${SESSION}"
```

加执行权限：

```bash
chmod +x /home/ubuntu/catkin_ws/1280_detect_autostart.sh
```

先手动测试一次：

```bash
/home/ubuntu/catkin_ws/1280_detect_autostart.sh
```

进入 tmux 查看：

```bash
tmux attach -t detect1280
```

退出查看但不关闭程序：

```text
Ctrl-b 然后按 d
```

如果测试时想关闭整套程序：

```bash
tmux kill-session -t detect1280
```

## 3. 创建 systemd 服务

新建服务文件：

```bash
sudo nano /etc/systemd/system/detect1280.service
```

写入：

```ini
[Unit]
Description=1280 detect ROS pipeline
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
User=ubuntu
WorkingDirectory=/home/ubuntu/catkin_ws
Environment=HOME=/home/ubuntu
ExecStart=/home/ubuntu/catkin_ws/1280_detect_autostart.sh
ExecStop=/bin/bash -lc '/usr/bin/tmux has-session -t detect1280 2>/dev/null && /usr/bin/tmux kill-session -t detect1280 || true'
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
```

加载并启动：

```bash
sudo systemctl daemon-reload
sudo systemctl enable detect1280.service
sudo systemctl start detect1280.service
```

查看服务状态：

```bash
systemctl status detect1280.service --no-pager
```

查看 tmux 会话：

```bash
tmux attach -t detect1280
```

## 4. 开机后怎么查看程序报错

进入 tmux：

```bash
tmux attach -t detect1280
```

常用按键：

```text
Ctrl-b w    选择窗口
Ctrl-b n    下一个窗口
Ctrl-b p    上一个窗口
Ctrl-b d    退出 tmux 查看，但不关闭程序
```

窗口名称：

- `camera`：相机节点
- `tracker`：检测/跟踪节点
- `video`：视频回传节点
- `gimbal_control`：云台控制节点

脚本里每个窗口都带了：

```bash
exec bash
```

所以某个程序报错退出后，窗口不会立刻消失，报错信息会留在窗口里。

systemd 服务本身的日志：

```bash
journalctl -u detect1280.service -f
```

ROS 节点日志：

```bash
ls -lt ~/.ros/log
ls -lt ~/.ros/log/latest
```

## 5. 关闭其中一个程序

先进入 tmux：

```bash
tmux attach -t detect1280
```

按 `Ctrl-b w` 选择对应窗口，然后在该窗口里按：

```text
Ctrl-c
```

这只会停止当前窗口里的程序，不会关闭其他窗口。

也可以不用进入 tmux，直接从命令行停止某个窗口里的程序：

```bash
tmux send-keys -t detect1280:tracker C-c
tmux send-keys -t detect1280:video C-c
tmux send-keys -t detect1280:gimbal_control C-c
tmux send-keys -t detect1280:camera C-c
```

如果想连窗口一起删掉：

```bash
tmux kill-window -t detect1280:tracker
```

## 6. 重启其中一个程序

如果只是按了 `Ctrl-c`，窗口还在 shell 里，直接在对应窗口重新输入命令即可。

例如重启云台控制：

```bash
source /opt/ros/noetic/setup.bash
source /home/ubuntu/catkin_ws/devel/setup.bash
cd /home/ubuntu/catkin_ws
roslaunch gimbal_control 1280_gimbal_tracking.launch
```

也可以不用进入 tmux，直接发送命令到某个窗口。比如重启 `gimbal_control`：

```bash
tmux send-keys -t detect1280:gimbal_control C-c
tmux send-keys -t detect1280:gimbal_control "source /opt/ros/noetic/setup.bash; source /home/ubuntu/catkin_ws/devel/setup.bash; cd /home/ubuntu/catkin_ws; roslaunch gimbal_control 1280_gimbal_tracking.launch" C-m
```

如果某个窗口已经被删掉了，可以重新建一个窗口：

```bash
tmux new-window -t detect1280 -n gimbal_control \
"bash -lc 'source /opt/ros/noetic/setup.bash; source /home/ubuntu/catkin_ws/devel/setup.bash; cd /home/ubuntu/catkin_ws; roslaunch gimbal_control 1280_gimbal_tracking.launch; rc=\$?; echo; echo [gimbal_control] exited with code \$rc; exec bash'"
```

## 7. 关闭整套自启程序

临时关闭当前正在运行的程序：

```bash
sudo systemctl stop detect1280.service
```

或者直接杀掉 tmux 会话：

```bash
tmux kill-session -t detect1280
```

以后开机不再自启：

```bash
sudo systemctl disable detect1280.service
```

重新启用开机自启：

```bash
sudo systemctl enable detect1280.service
```

## 8. 修改脚本后如何生效

如果只改了：

```bash
/home/ubuntu/catkin_ws/1280_detect_autostart.sh
```

重启服务即可：

```bash
sudo systemctl restart detect1280.service
```

如果改了：

```bash
/etc/systemd/system/detect1280.service
```

需要重新加载 systemd：

```bash
sudo systemctl daemon-reload
sudo systemctl restart detect1280.service
```

## 9. 常见问题

### 9.1 开机后没有 detect1280 会话

检查服务状态：

```bash
systemctl status detect1280.service --no-pager
journalctl -u detect1280.service -n 100 --no-pager
```

手动运行脚本排查：

```bash
/home/ubuntu/catkin_ws/1280_detect_autostart.sh
```

### 9.2 提示找不到 roslaunch 或找不到包

通常是 ROS 环境没有 source。确认脚本里有：

```bash
source /opt/ros/noetic/setup.bash
source /home/ubuntu/catkin_ws/devel/setup.bash
```

并确认工作区编译过：

```bash
cd /home/ubuntu/catkin_ws
catkin_make
```

### 9.3 串口或相机打不开

检查设备是否存在：

```bash
ls -l /dev/ttyUSB*
ls -l /dev/ttyTHS*
```

检查是否被别的进程占用：

```bash
lsof /dev/ttyUSB0
lsof /dev/ttyTHS0
```

### 9.4 网络回传到地面站失败

当前脚本里地面站地址是：

```text
192.168.1.82
```

检查网络：

```bash
ping 192.168.1.82
```

如果地面站 IP 改了，需要同时修改：

- `result_stream_host:=192.168.1.82`
- `target_host:=192.168.1.82`

### 9.5 想保留原来的 gnome-terminal 脚本

可以保留 `/home/ubuntu/catkin_ws/1280_detect.sh` 不动。

开机自启使用：

```bash
/home/ubuntu/catkin_ws/1280_detect_autostart.sh
```

手动桌面调试仍然可以继续使用：

```bash
/home/ubuntu/catkin_ws/1280_detect.sh
```
