#!/usr/bin/env python3
import time
from pathlib import Path

from fightcar.control.drive import drive_output
from fightcar.edge_stop import load as load_edge_config, stop_and_drain
from fightcar.models import WheelCommand
from uptech import UpTech


REAR_LEFT = 6
REAR_RIGHT = 4
FRONT_LEFT = 2
FRONT_RIGHT = 1

ON_PLATFORM = 0
AT_EDGE = 1
FORWARD = WheelCommand(300, 300)
BACKWARD = WheelCommand(-300, -300)
BACKWARD_TIMEOUT = 5.0
FORWARD_SECONDS = 0.4
POLL_SECONDS = 0.01


def read_pair(up, left_channel, right_channel):
    levels = (
        up.ADC_IO_GetInputLevel(left_channel),
        up.ADC_IO_GetInputLevel(right_channel),
    )
    if any(level not in (ON_PLATFORM, AT_EDGE) for level in levels):
        raise RuntimeError(f"IO{left_channel}/IO{right_channel} 读数异常：{levels}")
    return levels


def run(up, apply):
    left, right = read_pair(up, REAR_LEFT, REAR_RIGHT)
    print(f"起步读数：左后 IO6={left}，右后 IO4={right}", flush=True)
    if (left, right) != (ON_PLATFORM, ON_PLATFORM):
        print("左右后光电都为 0 才能开始倒车，当前保持停车。", flush=True)
        return

    deadline = time.monotonic() + BACKWARD_TIMEOUT
    while time.monotonic() < deadline:
        left, right = read_pair(up, REAR_LEFT, REAR_RIGHT)
        if AT_EDGE in (left, right):
            break
        apply(BACKWARD)
        time.sleep(POLL_SECONDS)
    else:
        stop_and_drain(apply, time.monotonic, time.sleep)
        print("倒车超时，已发送停车指令。", flush=True)
        return

    stop_and_drain(apply, time.monotonic, time.sleep)
    print(f"后方触边：IO6={left}，IO4={right}，已发送停车指令。", flush=True)

    deadline = time.monotonic() + FORWARD_SECONDS
    while time.monotonic() < deadline:
        left, right = read_pair(up, FRONT_LEFT, FRONT_RIGHT)
        if AT_EDGE in (left, right):
            stop_and_drain(apply, time.monotonic, time.sleep)
            print(f"前方触边：IO2={left}，IO1={right}，已发送停车指令。", flush=True)
            return
        apply(FORWARD)
        time.sleep(POLL_SECONDS)

    stop_and_drain(apply, time.monotonic, time.sleep)
    print("前移结束，已发送停车指令。", flush=True)


def main():
    config_path = Path(__file__).resolve().parent / "config" / "edge_stop.json"
    config = load_edge_config(config_path, backward=True)
    config["drive"]["reverse"] = not config["drive"]["reverse"]

    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        raise RuntimeError(f"打开 ADC/IO 失败：{status}")

    try:
        for channel in (REAR_LEFT, REAR_RIGHT, FRONT_LEFT, FRONT_RIGHT):
            status = up.ADC_IO_SetIOMode(channel, 0)
            if isinstance(status, int) and status < 0:
                raise RuntimeError(f"设置 IO{channel} 为输入失败：{status}")

        with drive_output(up, config) as apply:
            input("按回车开始低速倒车测试，Ctrl+C 退出：")
            run(up, apply)
    finally:
        up.ADC_IO_Close()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n已退出。")