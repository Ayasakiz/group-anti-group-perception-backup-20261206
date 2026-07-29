#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rospy
from std_msgs.msg import Float32MultiArray, Int32

# 对接契约见 MULTI_ASSOC_TRACKER_IO_CONTRACT.md
TRACK_FIELDS = 13
TRACKING_STATE = 1


class TargetAllocatorNode:
    def __init__(self):
        # 当前锁定的目标 ID，0 表示尚未锁定任何目标
        self.locked_id = 0

        self.select_pub = rospy.Publisher("/tracker_long/selected_target_id", Int32, queue_size=1)
        rospy.Subscriber("/tracker_short/tracks", Float32MultiArray, self.tracks_cb, queue_size=1)
        rospy.Subscriber("/tracker_short/selected_target_id_state", Int32, self.selected_state_cb, queue_size=1)

    def selected_state_cb(self, msg):
        # 闭环确认：tracker 实际输出的目标 ID 应与本节点选择的一致
        actual_id = int(msg.data)
        if self.locked_id > 0 and actual_id != self.locked_id:
            rospy.logwarn_throttle(2.0, "选择目标 %d 未生效，tracker 当前实际输出目标 %d", self.locked_id, actual_id)

    @staticmethod
    def parse_tracks(msg):
        data = msg.data
        tracks = []

        for offset in range(0, len(data), TRACK_FIELDS):
            row = data[offset:offset + TRACK_FIELDS]
            if len(row) < TRACK_FIELDS:
                continue

            error_x, error_y = row[11], row[12]
            tracks.append({
                "id": int(row[0]),
                "x": row[1], "y": row[2], "w": row[3], "h": row[4],
                "confidence": row[5],
                "state": int(row[6]),
                "age": row[7], "hits": row[8], "missed": row[9],
                "selected": int(row[10]),
                "error_x": error_x, "error_y": error_y,
                "error_norm": math.hypot(error_x, error_y),
            })

        return tracks

    def tracks_cb(self, msg):
        # 首次选中后由 tracker 负责持续跟踪和重捕获。不要在每帧重新
        # 分配，否则会反复触发 tracker 的外部选择回调。
        if self.locked_id > 0:
            return

        tracks = self.parse_tracks(msg)
        if not tracks:
            # 视野内没有目标，保持已有选择，等待目标重新出现
            return

        # 只用当前帧确实命中的 TRACKING 目标作为单目标跟踪种子。
        candidates = [
            track for track in tracks
            if track["id"] > 0
            and track["state"] == TRACKING_STATE
            and track["missed"] <= 0
        ]
        if not candidates:
            return

        # 脱靶量欧式范数越小，目标越接近画面中心，取最小的作为锁定目标
        best = min(candidates, key=lambda t: t["error_norm"])
        self.select_target(best["id"])

    def select_target(self, target_id):
        target_id = int(target_id)
        if target_id <= 0 or target_id == self.locked_id:
            return False

        rospy.loginfo("锁定选中目标: %d -> %d", self.locked_id, target_id)
        self.locked_id = target_id
        self.select_pub.publish(Int32(data=target_id))
        return True


if __name__ == "__main__":
    rospy.init_node("target_allocator_node")
    TargetAllocatorNode()
    rospy.spin()
