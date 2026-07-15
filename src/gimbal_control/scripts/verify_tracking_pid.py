#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Read back gimbal tracking-loop PID parameters (0xB3) and compare them with
gimbal_tracking.launch short/long settings.
"""

import argparse
import sys
import time
import xml.etree.ElementTree as ET

try:
    import serial
except ImportError:
    serial = None


SYNC = bytes([0xEB, 0x90])
FEEDBACK_SYNC = 0xEE
FRAME_LEN = 16
FEEDBACK_TRACKING_LOOP_LEN = 14
CMD_TRACKING_LOOP_PARAMS = 0xB3


def clamp(value, min_value, max_value):
    return max(min_value, min(value, max_value))


def checksum(frame):
    return sum(frame[:FRAME_LEN - 1]) & 0xFF


def u16_le(frame, offset):
    return frame[offset] | (frame[offset + 1] << 8)


def set_u16_le(frame, offset, value):
    frame[offset] = value & 0xFF
    frame[offset + 1] = (value >> 8) & 0xFF


def build_tracking_loop_frame(set_params, lens_id, p, i, d, integral_limit, output_limit):
    frame = bytearray(FRAME_LEN)
    frame[0:2] = SYNC
    frame[2] = CMD_TRACKING_LOOP_PARAMS
    frame[3] = 1 if set_params else 0
    frame[4] = clamp(lens_id, 0, 3)
    set_u16_le(frame, 5, clamp(p, 0, 10000))
    set_u16_le(frame, 7, clamp(i, 0, 10000))
    set_u16_le(frame, 9, clamp(d, 0, 10000))
    frame[11] = clamp(integral_limit, 0, 100)
    frame[12] = clamp(output_limit, 0, 100)
    frame[15] = checksum(frame)
    return bytes(frame)


def parse_tracking_loop_frame(frame):
    if len(frame) != FRAME_LEN:
        raise ValueError("bad frame length")
    if frame[0:2] != SYNC:
        raise ValueError("bad sync")
    if frame[15] != checksum(frame):
        raise ValueError("bad checksum")
    if frame[2] != CMD_TRACKING_LOOP_PARAMS:
        raise ValueError("not a 0xB3 frame")

    return {
        "set_flag": frame[3],
        "lens_id": frame[4],
        "p": u16_le(frame, 5),
        "i": u16_le(frame, 7),
        "d": u16_le(frame, 9),
        "integral_limit": frame[11],
        "output_limit": frame[12],
    }


def parse_tracking_loop_feedback(frame):
    if len(frame) != FEEDBACK_TRACKING_LOOP_LEN:
        raise ValueError("bad feedback frame length")
    if frame[0] != FEEDBACK_SYNC:
        raise ValueError("bad feedback sync")
    if frame[2] != CMD_TRACKING_LOOP_PARAMS:
        raise ValueError("not a 0xB3 feedback frame")
    if frame[-1] != (sum(frame[:-1]) & 0xFF):
        raise ValueError("bad feedback checksum")

    return {
        "feedback_type": frame[3],
        "lens_id": frame[4],
        "p": u16_le(frame, 5),
        "i": u16_le(frame, 7),
        "d": u16_le(frame, 9),
        "integral_limit": frame[11],
        "output_limit": frame[12],
    }


def read_b3_response(port, expected_lens_id, timeout):
    deadline = time.monotonic() + timeout
    buffer = bytearray()
    raw_rx = bytearray()
    seen_frames = []

    while time.monotonic() < deadline:
        chunk = port.read(max(1, port.in_waiting or 1))
        if chunk:
            buffer.extend(chunk)
            raw_rx.extend(chunk)

        while buffer:
            eb_index = buffer.find(SYNC)
            ee_index = buffer.find(bytes([FEEDBACK_SYNC]))
            candidates = [idx for idx in (eb_index, ee_index) if idx >= 0]
            if not candidates:
                del buffer[:-1]
                break

            sync_index = min(candidates)
            if sync_index > 0:
                del buffer[:sync_index]

            if buffer.startswith(SYNC):
                if len(buffer) < FRAME_LEN:
                    break
                frame = bytes(buffer[:FRAME_LEN])
                del buffer[:FRAME_LEN]
                seen_frames.append(frame)

                try:
                    params = parse_tracking_loop_frame(frame)
                except ValueError:
                    continue

                if params["lens_id"] == expected_lens_id:
                    return params, frame, seen_frames, bytes(raw_rx)
                continue

            if len(buffer) < FEEDBACK_TRACKING_LOOP_LEN:
                break
            if len(buffer) >= 3 and buffer[2] == CMD_TRACKING_LOOP_PARAMS:
                frame = bytes(buffer[:FEEDBACK_TRACKING_LOOP_LEN])
                del buffer[:FEEDBACK_TRACKING_LOOP_LEN]
                seen_frames.append(frame)

                try:
                    params = parse_tracking_loop_feedback(frame)
                except ValueError:
                    continue

                if params["lens_id"] == expected_lens_id:
                    return params, frame, seen_frames, bytes(raw_rx)
                continue

            del buffer[0]

    return None, None, seen_frames, bytes(raw_rx)


def load_launch_defaults(path):
    root = ET.parse(path).getroot()
    values = {}
    for arg in root.findall("arg"):
        name = arg.get("name")
        default = arg.get("default")
        if name and default is not None:
            values[name] = default.strip()
    return values


def get_int(values, name):
    try:
        return int(values[name])
    except KeyError:
        raise KeyError("missing launch arg: {}".format(name))


def expected_group(values, prefix):
    return {
        "lens_id": clamp(get_int(values, "{}_lens_id".format(prefix)), 0, 3),
        "p": clamp(get_int(values, "{}_p".format(prefix)), 0, 10000),
        "i": clamp(get_int(values, "{}_i".format(prefix)), 0, 10000),
        "d": clamp(get_int(values, "{}_d".format(prefix)), 0, 10000),
        "integral_limit": clamp(get_int(values, "{}_integral_limit".format(prefix)), 0, 100),
        "output_limit": clamp(get_int(values, "{}_output_limit".format(prefix)), 0, 100),
    }


def print_frame(label, frame):
    print("{} frame: {}".format(label, " ".join("{:02X}".format(b) for b in frame)))


def print_bytes(label, data):
    if not data:
        print("{}: <empty>".format(label))
        return
    print("{}: {}".format(label, " ".join("{:02X}".format(b) for b in data)))


def compare(label, expected, actual):
    keys = ["lens_id", "p", "i", "d", "integral_limit", "output_limit"]
    mismatches = []
    print("\n{} readback:".format(label))
    for key in keys:
        ok = expected[key] == actual[key]
        status = "OK" if ok else "FAIL"
        print("  {:15s} expected={:<5d} actual={:<5d} {}".format(
            key, expected[key], actual[key], status))
        if not ok:
            mismatches.append(key)
    return not mismatches


def diagnose_missing_response(label, expected_lens_id, seen_frames, raw_rx, verbose):
    print("\n{}: no 0xB3 readback for lens_id={}".format(label, expected_lens_id))
    if not verbose:
        print("  Run again with --verbose to show raw received bytes.")
        return
    if not raw_rx:
        print("  RX: no bytes received")
        return
    print_bytes("  RX raw", raw_rx)
    if not seen_frames:
        print("  RX: bytes received, but no EB 90 16-byte frames were found")
        return
    for index, frame in enumerate(seen_frames, 1):
        print_frame("  RX frame {}".format(index), frame)
        try:
            if frame.startswith(SYNC):
                params = parse_tracking_loop_frame(frame)
            else:
                params = parse_tracking_loop_feedback(frame)
            print("    parsed 0xB3: lens_id={}, P={}, I={}, D={}, integral_limit={}, output_limit={}".format(
                params["lens_id"], params["p"], params["i"], params["d"],
                params["integral_limit"], params["output_limit"]))
        except ValueError as exc:
            print("    ignored: {}".format(exc))


def transact(port, label, expected, write_then_read, timeout, retries, verbose):
    if write_then_read:
        set_frame = build_tracking_loop_frame(
            True,
            expected["lens_id"],
            expected["p"],
            expected["i"],
            expected["d"],
            expected["integral_limit"],
            expected["output_limit"],
        )
        if verbose:
            print_frame("{} set".format(label), set_frame)
        port.reset_input_buffer()
        port.write(set_frame)
        port.flush()
        params, frame, seen_frames, raw_rx = read_b3_response(port, expected["lens_id"], timeout)
        if params is None:
            print("\n{}: no feedback after set command".format(label))
            diagnose_missing_response(label, expected["lens_id"], seen_frames, raw_rx, verbose)
            return False
        if verbose:
            print_frame("{} set feedback".format(label), frame)
        time.sleep(0.05)

    read_frame = build_tracking_loop_frame(False, expected["lens_id"], 0, 0, 0, 0, 0)
    if verbose:
        print_frame("{} read".format(label), read_frame)

    last_seen_frames = []
    last_raw_rx = b""
    for attempt in range(1, retries + 1):
        port.reset_input_buffer()
        port.write(read_frame)
        port.flush()

        params, frame, seen_frames, raw_rx = read_b3_response(port, expected["lens_id"], timeout)
        if params is not None:
            if verbose:
                print_frame("{} read feedback".format(label), frame)
            return compare(label, expected, params)

        last_seen_frames = seen_frames
        last_raw_rx = raw_rx
        if verbose and attempt < retries:
            print("{}: no matching response on attempt {}/{}".format(label, attempt, retries))
        time.sleep(0.05)

    diagnose_missing_response(label, expected["lens_id"], last_seen_frames, last_raw_rx, verbose)
    return False


def main():
    parser = argparse.ArgumentParser(
        description="Verify gimbal 0xB3 tracking-loop PID parameters against launch defaults.")
    parser.add_argument("--launch", default="src/gimbal_control/launch/gimbal_tracking.launch",
                        help="launch file to read expected short/long PID values from")
    parser.add_argument("--port", default=None,
                        help="serial port; defaults to serial_port in launch")
    parser.add_argument("--baudrate", type=int, default=None,
                        help="baudrate; defaults to baudrate in launch")
    parser.add_argument("--timeout", type=float, default=1.0,
                        help="seconds to wait for each feedback frame")
    parser.add_argument("--retries", type=int, default=3,
                        help="read attempts for each short/long parameter group")
    parser.add_argument("--write-then-read", action="store_true",
                        help="write launch PID values first, then read back and compare")
    parser.add_argument("--verbose", action="store_true",
                        help="print raw TX/RX frames")
    args = parser.parse_args()

    if serial is None:
        print("Missing Python dependency: pyserial. Install python3-serial or pyserial first.",
              file=sys.stderr)
        return 2

    values = load_launch_defaults(args.launch)
    port_name = args.port or values.get("serial_port", "/dev/ttyUSB0")
    baudrate = args.baudrate or int(values.get("baudrate", "115200"))
    short_expected = expected_group(values, "tracking_loop_short")
    long_expected = expected_group(values, "tracking_loop_long")

    print("Serial: {} @ {}".format(port_name, baudrate))
    print("Mode: {}".format("write then read" if args.write_then_read else "read only"))

    try:
        with serial.Serial(port_name, baudrate, timeout=0.05) as port:
            short_ok = transact(port, "short", short_expected,
                                args.write_then_read, args.timeout, args.retries, args.verbose)
            long_ok = transact(port, "long", long_expected,
                               args.write_then_read, args.timeout, args.retries, args.verbose)
    except serial.SerialException as exc:
        print("Serial error: {}".format(exc), file=sys.stderr)
        if "device reports readiness to read but returned no data" in str(exc):
            print("\nPossible causes:", file=sys.stderr)
            print("  1. gimbal_tracking_node or another process is using {}".format(port_name),
                  file=sys.stderr)
            print("  2. The USB serial device was unplugged or reset", file=sys.stderr)
            print("  3. The wrong serial device was selected", file=sys.stderr)
            print("\nCheck with:", file=sys.stderr)
            print("  lsof {}".format(port_name), file=sys.stderr)
            print("  rosnode list | grep gimbal", file=sys.stderr)
            print("\nStop the tracking node before running this script, or use --port for the correct device.",
                  file=sys.stderr)
        return 2

    if short_ok and long_ok:
        print("\nPASS: short and long PID parameters match launch settings.")
        return 0

    print("\nFAIL: PID readback does not match launch settings.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
