#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Interactively set gimbal pitch/yaw zero offsets through ROS."""

import argparse
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

try:
    import rospy
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rospy = None
    Float64MultiArray = None


DEFAULT_REQUEST_TOPIC = "/control/gimbal_frame_zero_offset_request"
DEFAULT_RESPONSE_TOPIC = "/control/gimbal_frame_zero_offset_response"
DEFAULT_CONFIG_PATH = Path(__file__).resolve().with_name("frame_zero_offset.json")
MIN_OFFSET_DEGREES = -327.68
MAX_OFFSET_DEGREES = 327.67


class FrameZeroOffsetClient:
    def __init__(self, request_topic, response_topic):
        self.condition = threading.Condition()
        self.responses = {}
        self.next_request_id = 1
        self.publisher = rospy.Publisher(request_topic, Float64MultiArray, queue_size=1)
        self.subscriber = rospy.Subscriber(
            response_topic, Float64MultiArray, self._response_callback, queue_size=10)

    def _response_callback(self, message):
        if len(message.data) < 5:
            return
        request_id = int(round(message.data[0]))
        response = {
            "success": message.data[1] > 0.5,
            "roll": message.data[2],
            "pitch": message.data[3],
            "yaw": message.data[4],
        }
        with self.condition:
            self.responses[request_id] = response
            self.condition.notify_all()

    def wait_for_node(self, timeout):
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.publisher.get_num_connections() > 0:
                return True
            time.sleep(0.05)
        return False

    def request(self, operation, timeout, pitch=0.0, yaw=0.0):
        with self.condition:
            request_id = self.next_request_id
            self.next_request_id += 1

        message = Float64MultiArray()
        message.data = [float(request_id), float(operation), float(pitch), float(yaw)]
        self.publisher.publish(message)

        deadline = time.monotonic() + timeout
        with self.condition:
            while request_id not in self.responses:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or rospy.is_shutdown():
                    return None
                self.condition.wait(remaining)
            return self.responses.pop(request_id)


def normalize_offsets(pitch, yaw):
    pitch = float(pitch)
    yaw = float(yaw)
    if not math.isfinite(pitch) or not math.isfinite(yaw):
        raise ValueError("俯仰和偏航必须是有限数字")
    if not MIN_OFFSET_DEGREES <= pitch <= MAX_OFFSET_DEGREES:
        raise ValueError("俯仰范围必须是 [{:.2f}, {:.2f}] 度".format(
            MIN_OFFSET_DEGREES, MAX_OFFSET_DEGREES))
    if not MIN_OFFSET_DEGREES <= yaw <= MAX_OFFSET_DEGREES:
        raise ValueError("偏航范围必须是 [{:.2f}, {:.2f}] 度".format(
            MIN_OFFSET_DEGREES, MAX_OFFSET_DEGREES))
    return {
        "pitch": round(pitch, 2),
        "yaw": round(yaw, 2),
    }


def load_saved_offsets(config_path):
    path = Path(config_path)
    try:
        with path.open("r", encoding="utf-8") as config_file:
            data = json.load(config_file)
        return normalize_offsets(data["pitch_deg"], data["yaw_deg"])
    except FileNotFoundError:
        return None
    except (KeyError, TypeError, ValueError, json.JSONDecodeError, OSError) as exc:
        print("配置文件读取失败，将忽略 {}：{}".format(path, exc), file=sys.stderr)
        return None


def save_offsets(config_path, offsets):
    path = Path(config_path)
    temporary_path = path.with_name(path.name + ".tmp")
    data = {
        "pitch_deg": offsets["pitch"],
        "yaw_deg": offsets["yaw"],
        "unit": "degree",
    }
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with temporary_path.open("w", encoding="utf-8") as config_file:
            json.dump(data, config_file, ensure_ascii=False, indent=2)
            config_file.write("\n")
        os.replace(str(temporary_path), str(path))
        return True
    except OSError as exc:
        print("配置文件保存失败 {}：{}".format(path, exc), file=sys.stderr)
        return False


def print_offsets(label, response):
    print("{}：roll={:.2f} deg，pitch={:.2f} deg，yaw={:.2f} deg".format(
        label, response["roll"], response["pitch"], response["yaw"]))


def read_current_offsets(client, timeout):
    response = client.request(operation=0, timeout=timeout)
    if response is None:
        print("读取超时：没有收到 gimbal_tracking_node 的响应。", file=sys.stderr)
        return False
    if not response["success"]:
        print("读取失败：节点没有收到有效的吊舱 0xB2 反馈。", file=sys.stderr)
        return False
    print_offsets("当前零位偏差", response)
    return True


def set_pitch_yaw_offsets(client, pitch, yaw, timeout):
    try:
        offsets = normalize_offsets(pitch, yaw)
    except (TypeError, ValueError) as exc:
        print("输入错误：{}。".format(exc), file=sys.stderr)
        return False

    pitch = offsets["pitch"]
    yaw = offsets["yaw"]
    print("请求设置：pitch={:.2f} deg，yaw={:.2f} deg，横滚不修改".format(pitch, yaw))
    response = client.request(operation=1, timeout=timeout, pitch=pitch, yaw=yaw)
    if response is None:
        print("设置超时：没有收到 gimbal_tracking_node 的响应。", file=sys.stderr)
        return False

    print_offsets("设置后回读", response)
    if not response["success"]:
        print("FAIL：零位设置未确认，或 FLASH 参数保存失败。", file=sys.stderr)
        return False

    print("PASS：俯仰和偏航设置成功，横滚未修改，参数已保存到 FLASH。")
    return True


def print_help():
    print("\n交互命令：")
    print("  <俯仰角> <偏航角>  同时设置俯仰和偏航，单位为度")
    print("  read                 读取当前三个轴的零位偏差")
    print("  help                 显示帮助")
    print("  quit                 退出程序")
    print("示例：-0.50 1.20\n")


def interactive_loop(client, timeout, config_path, saved_offsets):
    print_help()
    if saved_offsets is not None:
        print("已加载文件初值：pitch={:.2f} deg，yaw={:.2f} deg".format(
            saved_offsets["pitch"], saved_offsets["yaw"]))
        print("配置文件：{}".format(config_path))
        print("正在自动发送文件初值……")
        if not set_pitch_yaw_offsets(
                client, saved_offsets["pitch"], saved_offsets["yaw"], timeout):
            print("自动应用文件初值失败，可以在终端中重新输入。", file=sys.stderr)
    else:
        print("未找到已保存初值，请输入需要设置的俯仰和偏航偏差。")

    while not rospy.is_shutdown():
        try:
            if saved_offsets is None:
                prompt = "\n请输入俯仰和偏航偏差（度），或 read/help/quit > "
            else:
                prompt = ("\n请输入俯仰和偏航偏差（度）；直接回车使用 "
                          "{:.2f} {:.2f}；或 read/help/quit > ").format(
                              saved_offsets["pitch"], saved_offsets["yaw"])
            command = input(prompt).strip()
        except (EOFError, KeyboardInterrupt):
            print("\n退出程序。")
            return 0

        if not command:
            if saved_offsets is None:
                continue
            pitch = saved_offsets["pitch"]
            yaw = saved_offsets["yaw"]
            if set_pitch_yaw_offsets(client, pitch, yaw, timeout):
                save_offsets(config_path, saved_offsets)
            continue
        normalized = command.lower()
        if normalized in ("quit", "exit", "q"):
            print("退出程序。")
            return 0
        if normalized in ("read", "r"):
            read_current_offsets(client, timeout)
            continue
        if normalized in ("help", "h", "?"):
            print_help()
            continue

        values = command.replace(",", " ").split()
        if len(values) != 2:
            print("输入格式错误，请输入两个数字，例如：-0.50 1.20", file=sys.stderr)
            continue
        try:
            pitch = float(values[0])
            yaw = float(values[1])
        except ValueError:
            print("输入格式错误，俯仰和偏航必须是数字。", file=sys.stderr)
            continue
        if set_pitch_yaw_offsets(client, pitch, yaw, timeout):
            saved_offsets = normalize_offsets(pitch, yaw)
            if save_offsets(config_path, saved_offsets):
                print("已保存为下次启动初值：{}".format(config_path))

    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Interactively set gimbal pitch/yaw zero offsets through gimbal_tracking_node.")
    parser.add_argument("--request-topic", default=DEFAULT_REQUEST_TOPIC,
                        help="ROS request topic (default: %(default)s)")
    parser.add_argument("--response-topic", default=DEFAULT_RESPONSE_TOPIC,
                        help="ROS response topic (default: %(default)s)")
    parser.add_argument("--timeout", type=float, default=3.0,
                        help="seconds to wait for each node response (default: %(default)s)")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG_PATH),
                        help="saved offset JSON path (default: %(default)s)")
    args = parser.parse_args()

    if rospy is None:
        print("缺少 rospy/std_msgs，请在 ROS Noetic 环境中运行。", file=sys.stderr)
        return 2
    if args.timeout <= 0:
        parser.error("--timeout must be greater than zero")

    try:
        rospy.init_node("frame_zero_offset_terminal", anonymous=True, disable_signals=True)
    except rospy.ROSException as exc:
        print("ROS 初始化失败：{}".format(exc), file=sys.stderr)
        return 2

    client = FrameZeroOffsetClient(args.request_topic, args.response_topic)
    saved_offsets = load_saved_offsets(args.config)
    print("等待 gimbal_tracking_node 的零位偏差接口……")
    if not client.wait_for_node(args.timeout):
        print("未找到请求话题订阅者：{}".format(args.request_topic), file=sys.stderr)
        print("请重新编译并重启 gimbal_tracking_node，然后再次运行本脚本。", file=sys.stderr)
        return 2

    print("已连接到 gimbal_tracking_node；脚本不会直接打开吊舱串口。")
    return interactive_loop(client, args.timeout, args.config, saved_offsets)


if __name__ == "__main__":
    sys.exit(main())
