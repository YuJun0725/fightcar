#!/usr/bin/env python3
"""前光电测试：首次触发先停车，再复核；确认后短退并检查后光电。
源自板端 drop_copy.py，整理时仅重命名并补充说明，动作逻辑保留。
"""
import time
from pathlib import Path

from fightcar.control.drive import drive_output
from fightcar.edge_stop import load as load_edge_config, stop_and_drain
from fightcar.models import WheelCommand
from uptech import UpTech


FRONT_LEFT = 2
FRONT_RIGHT = 1
FRONT_ON_PLATFORM = 0
FRONT_AT_EDGE = 1

FORWARD = WheelCommand(300, 300)
REVERSE = WheelCommand(-120, -120)

FORWARD_TIMEOUT = 5.0
REVERSE_SECONDS = 0.4
POLL_SECONDS = 0.05
EDGE_CONFIRM_READS = 3


def read_level(up, channel):
    level = up.ADC_IO_GetInputLevel(channel)
    if level not in (0, 1):
        raise RuntimeError(f"IO{channel} 读数异常：{level!r}")
    return level


def read_front(up):
    return read_level(up, FRONT_LEFT), read_level(up, FRONT_RIGHT)


def confirm_front_edge(up, initial_left, initial_right):
    left_confirmed = initial_left == FRONT_AT_EDGE
    right_confirmed = initial_right == FRONT_AT_EDGE

    for _ in range(EDGE_CONFIRM_READS):
        time.sleep(POLL_SECONDS)
        left, right = read_front(up)

        left_confirmed = left_confirmed and left == FRONT_AT_EDGE
        right_confirmed = right_confirmed and right == FRONT_AT_EDGE

        if not (left_confirmed or right_confirmed):
            return False

    return True


def run(up, config, apply):
    left, right = read_front(up)
    print(f"起步读数：左前 IO2={left}，右前 IO1={right}", flush=True)
    if (left, right) != (FRONT_ON_PLATFORM, FRONT_ON_PLATFORM):
        print("两路前光电都为 0 才能起步，当前保持停车。", flush=True)
        return

    deadline = time.monotonic() + FORWARD_TIMEOUT
    try:
        while time.monotonic() < deadline:
            left, right = read_front(up)
            if FRONT_AT_EDGE in (left, right):
                break

            apply(FORWARD)
            time.sleep(POLL_SECONDS)
        else:
            print("前进超时，停车结束。", flush=True)
            return
    finally:
        stop_and_drain(apply, time.monotonic, time.sleep)

    print(f"前光电触发：IO2={left}，IO1={right}，已发送停车指令。", flush=True)

    if not confirm_front_edge(up, left, right):
        print("触边复核未通过，保持停车。", flush=True)
        return

    print("触边复核通过，开始短距离后退。", flush=True)
    rear_photo = config["rear_photo"]
    rear_channels = (rear_photo["left_io"], rear_photo["right_io"])

    deadline = time.monotonic() + REVERSE_SECONDS
    try:
        while time.monotonic() < deadline:
            rear_levels = tuple(read_level(up, channel) for channel in rear_channels)
            if rear_photo["active_level"] in rear_levels:
                print("后光电触发，结束后退。", flush=True)
                break

            apply(REVERSE)
            time.sleep(POLL_SECONDS)
    finally:
        stop_and_drain(apply, time.monotonic, time.sleep)

    print("测试结束，已发送停车指令。", flush=True)


def main():
    config_path = Path(__file__).resolve().parent / "config" / "edge_stop.json"
    config = load_edge_config(config_path, backward=True)
    config["drive"]["reverse"] = not config["drive"]["reverse"]

    rear_photo = config["rear_photo"]
    channels = (FRONT_LEFT, FRONT_RIGHT, rear_photo["left_io"], rear_photo["right_io"])

    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        raise RuntimeError(f"打开 ADC/IO 失败：{status}")

    try:
        for channel in channels:
            status = up.ADC_IO_SetIOMode(channel, 0)
            if isinstance(status, int) and status < 0:
                raise RuntimeError(f"设置 IO{channel} 为输入失败：{status}")

        with drive_output(up, config) as apply:
            input("按回车开始低速测试，Ctrl+C 退出：")
            run(up, config, apply)
    finally:
        up.ADC_IO_Close()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n已退出。")