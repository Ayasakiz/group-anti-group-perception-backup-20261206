#!/usr/bin/env python3
"""将吊舱当前位置设为零位，并保存参数到 FLASH。"""

import argparse
import sys
import time

import serial


SYNC_BYTES = (0xEB, 0x90)
FRAME_LENGTH = 16

COMMANDS = (
    ("设置当前位置为零位", 0xB1),
    ("保存 FLASH 参数", 0xA0),
)


def build_command_frame(command: int) -> bytes:
    """构造 16 字节 EB 90 控制帧。"""
    frame = bytearray(FRAME_LENGTH)
    frame[0], frame[1] = SYNC_BYTES
    frame[2] = command
    frame[-1] = sum(frame[:-1]) & 0xFF
    return bytes(frame)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="依次发送设置当前零位、保存 FLASH 参数指令"
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyTHS1",
        help="串口设备，默认：/dev/ttyTHS1",
    )
    parser.add_argument(
        "--baudrate",
        type=int,
        default=115200,
        help="串口波特率，默认：115200",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=1.0,
        help="相邻指令间隔秒数，默认：1.0",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只显示待发送帧，不打开串口",
    )
    return parser.parse_args()


def send_sequence(port: serial.Serial, interval: float) -> None:
    for index, (name, command) in enumerate(COMMANDS):
        frame = build_command_frame(command)
        written = port.write(frame)
        port.flush()
        if written != len(frame):
            raise serial.SerialTimeoutException(
                f"{name}指令发送不完整：{written}/{len(frame)} 字节"
            )

        print(f"已发送 {name} (0x{command:02X}): {frame.hex(' ').upper()}")
        if index < len(COMMANDS) - 1:
            time.sleep(interval)


def main() -> int:
    args = parse_args()
    if args.interval < 0:
        print("错误：--interval 不能小于 0", file=sys.stderr)
        return 2

    if args.dry_run:
        for name, command in COMMANDS:
            frame = build_command_frame(command)
            print(f"{name} (0x{command:02X}): {frame.hex(' ').upper()}")
        return 0

    try:
        with serial.Serial(
            port=args.port,
            baudrate=args.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
            write_timeout=1.0,
        ) as port:
            print(f"串口已打开：{args.port} @ {args.baudrate}")
            send_sequence(port, args.interval)
    except (serial.SerialException, OSError) as error:
        print(f"串口操作失败：{error}", file=sys.stderr)
        return 1

    print("零位设置及 FLASH 保存指令已全部发送。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
