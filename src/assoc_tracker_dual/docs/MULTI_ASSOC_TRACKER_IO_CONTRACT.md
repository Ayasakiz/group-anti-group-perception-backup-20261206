# multi_assoc_tracker 长焦目标选择对接格式

本文只描述决策选择目标程序与长焦多目标跟踪节点对接需要用到的输入/输出格式。

当前约定：多目标只使用长焦镜头，对接话题固定使用：

```text
/tracker_long/...
```

启动 `multi_assoc_tracker.launch` 时应使用长焦：

```text
single_camera:=long
```

## 决策程序读取的输出

### 1. 完整多目标列表

决策程序推荐订阅这个话题，用它获取当前所有目标 ID 和状态。

```text
topic: /tracker_long/tracks
type : std_msgs/Float32MultiArray
```

`data` 是一维 float 数组，每 13 个数表示一个目标：

```text
[id, x, y, w, h, confidence, state, age, hits, missed, selected, error_x, error_y]
```

字段含义：

```text
id          目标 ID。选择目标时发布的就是这个 ID。
x           目标框左上角 x，像素坐标。
y           目标框左上角 y，像素坐标。
w           目标框宽度，像素。
h           目标框高度，像素。
confidence  当前目标置信度。
state       跟踪状态：0=INITIALIZING，1=TRACKING，2=LOST。
age         track 存活帧数。
hits        成功匹配次数。
missed      连续未匹配次数；LOST 状态下表示 lost 帧数。
selected    是否为当前选中输出目标：1=选中，0=未选中。
error_x     目标中心相对画面中心的横向脱靶量。
error_y     目标中心相对画面中心的纵向脱靶量。
```

发布前会检查当前跟踪链：至少一个目标满足
`age >= multi_target_publish_min_age_frames`，且该目标在当前帧没有 miss，
才会发布 `tracks`、`track_count`、`targets` 和 `target_count`。默认
门限为 5 帧，设置为 `0` 可关闭该门控。门限使用总存活帧数 `age`，不要求
连续命中达到该帧数。

解析方式：

```text
目标数量 = len(msg.data) / 13
第 i 个目标 = msg.data[i*13 : i*13+13]
```

示例：

```text
data:
[
  3, 520, 260, 38, 31, 0.82, 1, 45, 39, 0, 0, -120.5, -18.0,
  5, 810, 300, 24, 20, 0.64, 1, 18, 14, 0, 0,  169.0,  22.0
]
```

表示当前有两个目标：

```text
ID=3，TRACKING，置信度 0.82
ID=5，TRACKING，置信度 0.64
```

### 2. 简化目标列表

如果决策程序只需要 ID、框、置信度、状态和脱靶量，也可以订阅这个话题。

```text
topic: /tracker_long/targets
type : std_msgs/Float32MultiArray
```

`data` 是一维 float 数组，每 9 个数表示一个目标：

```text
[id, x, y, w, h, confidence, state, error_x, error_y]
```

解析方式：

```text
目标数量 = len(msg.data) / 9
第 i 个目标 = msg.data[i*9 : i*9+9]
```

### 3. 当前实际选中的目标 ID

```text
topic: /tracker_long/selected_target_id_state
type : std_msgs/Int32
```

字段含义：

```text
data = 0    当前没有有效选中目标输出
data > 0    当前实际正在输出该 ID 的目标
```

### 4. 当前输出给云台的单目标框

这个是兼容旧单目标流程的输出，只表示当前选中的一个目标，不表示全部目标。

```text
topic: /tracker_long/tracking_rect
type : std_msgs/Float32MultiArray
```

格式：

```text
[x, y, w, h, conf, state, image_width, image_height, target_id, measurement_valid]
```

字段含义：

```text
x,y,w,h       当前选中目标框，xywh 像素坐标。
conf          当前选中目标置信度。
state         0=INITIALIZING，1=TRACKING，2=LOST。
image_width   tracker 处理图像宽度。
image_height  tracker 处理图像高度。
target_id     当前输出的目标 ID。
```

### 5. 当前输出给云台的目标误差

```text
topic: /tracker_long/target_error_internal
type : geometry_msgs/Quaternion
```

格式：

```text
x   目标中心相对画面中心的横向误差
y   目标中心相对画面中心的纵向误差
z   tracker 状态：0=TRACKING，1=LOST/无候选框，2=INITIALIZING/有候选框
w   camera_type：1=long
```

如果 launch 使用 `use_manager:=true`，最终给云台控制侧使用的
`/gimbal/target_error` 由 `camera_manager.py` 转发生成。默认连续转发三种状态；
云台在 `target` 模式下使用 `z=0/2` 的脱靶量，收到 `z=1` 时停止跟随。

## 决策程序发送的输入

### 选择目标 ID

决策程序选出目标后，向长焦 tracker 发布目标 ID。

```text
topic: /tracker_long/selected_target_id
type : std_msgs/Int32
data : 要选择的目标 ID，必须 > 0
```

示例：选择长焦 3 号目标。

```bash
rostopic pub -1 /tracker_long/selected_target_id std_msgs/Int32 "data: 3"
```

有效 ID 被 tracker 接受后默认只切换跟踪目标，不直接改变云台模式。这样
`camera_manager.py` 可以继续按地面站的 Auto 状态在 `heading`/`target` 间切换，
而 `keyboard` 不会被后台决策覆盖。若决策程序确实需要由 ID 命令直接请求
`target`，可在 launch 中设置
`switch_gimbal_to_target_on_external_selection:=true`。

建议决策程序只选择 `tracks` 中 `state=1` 的目标，即 `TRACKING` 状态目标。

## Python 订阅和发布示例

下面示例订阅 `/tracker_long/tracks`，选择置信度最高的 `TRACKING` 目标，并发布到 `/tracker_long/selected_target_id`。

```python
#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float32MultiArray, Int32

TRACK_FIELDS = 13
select_pub = None


def tracks_cb(msg):
    data = list(msg.data)
    tracks = []

    for offset in range(0, len(data), TRACK_FIELDS):
        row = data[offset:offset + TRACK_FIELDS]
        if len(row) < TRACK_FIELDS:
            continue

        tracks.append({
            "id": int(row[0]),
            "x": row[1],
            "y": row[2],
            "w": row[3],
            "h": row[4],
            "confidence": row[5],
            "state": int(row[6]),
            "age": row[7],
            "hits": row[8],
            "missed": row[9],
            "selected": int(row[10]),
            "error_x": row[11],
            "error_y": row[12],
        })

    candidates = [track for track in tracks if track["state"] == 1]
    if not candidates:
        return

    best = max(candidates, key=lambda track: track["confidence"])
    select_pub.publish(Int32(data=best["id"]))


if __name__ == "__main__":
    rospy.init_node("target_decision_node")

    select_pub = rospy.Publisher(
        "/tracker_long/selected_target_id",
        Int32,
        queue_size=1,
    )
    rospy.Subscriber(
        "/tracker_long/tracks",
        Float32MultiArray,
        tracks_cb,
        queue_size=1,
    )

    rospy.spin()
```

## 对接流程

决策程序的基本流程：

```text
1. 订阅 /tracker_long/tracks。
2. 从 tracks 中筛选 state=1 的目标。
3. 根据自己的策略选择一个 id。
4. 发布 std_msgs/Int32 到 /tracker_long/selected_target_id。
5. 订阅 /tracker_long/selected_target_id_state 确认 tracker 当前实际输出的目标 ID。
```

如果程序运行在 NX 上，推荐直接使用 ROS 话题对接。
