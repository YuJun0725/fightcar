#!/usr/bin/env python3
"""前光电测试：运动中确认触边后停车，再定时后退；不检查后光电。
源自板端 drop.py，整理时仅重命名并补充说明，动作逻辑保留。
"""
import time
from pathlib import Path

from fightcar.control.drive import drive_output
from fightcar.edge_stop import load as load_edge_config, stop_and_drain
from fightcar.models import WheelCommand
from fightcar.photo_confirmation import EdgeConfirmation, read_batch
from uptech import UpTech


FRONT_LEFT = 2
FRONT_RIGHT = 1
FRONT_ON_PLATFORM = 0
FRONT_AT_EDGE = 1
FRONT_CONFIRM_MS = 20

FORWARD = WheelCommand(300, 300)
REVERSE = WheelCommand(-120, -120)
FORWARD_TIMEOUT = 5.0
REVERSE_SECONDS = 0.4
POLL_SECONDS = 0.05


def read_front(up):
    return read_batch(up, (FRONT_LEFT, FRONT_RIGHT))


def run(up, config, apply):
    left, right = read_front(up)
    print(f"起步读数：左前 IO2={left}，右前 IO1={right}", flush=True)
    if (left, right) != (FRONT_ON_PLATFORM, FRONT_ON_PLATFORM):
        print("两路前光电都为 0 才能起步，当前保持停车。", flush=True)
        return

    confirmation = EdgeConfirmation((FRONT_LEFT, FRONT_RIGHT), FRONT_AT_EDGE, FRONT_CONFIRM_MS)
    deadline = time.monotonic() + FORWARD_TIMEOUT
    while time.monotonic() < deadline:
        left, right = read_front(up)
        if confirmation.update((left, right), time.monotonic()):
            break
        apply(FORWARD)
        time.sleep(POLL_SECONDS)
    else:
        stop_and_drain(apply, time.monotonic, time.sleep)
        print("前进超时，已发送停车指令。", flush=True)
        return

    stop_and_drain(apply, time.monotonic, time.sleep)
    print(f"前方触边：IO2={left}，IO1={right}，已发送停车指令。", flush=True)

    deadline = time.monotonic() + REVERSE_SECONDS
    while time.monotonic() < deadline:
        apply(REVERSE)
        time.sleep(POLL_SECONDS)

    stop_and_drain(apply, time.monotonic, time.sleep)
    print("测试结束，已发送停车指令。", flush=True)


def main():
    config_path = Path(__file__).resolve().parent / "config" / "edge_stop.json"
    config = load_edge_config(config_path)
    config["drive"]["reverse"] = not config["drive"]["reverse"]

    channels = (FRONT_LEFT, FRONT_RIGHT)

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
            print("后方触边检查已关闭，短退按时长结束。", flush=True)
            input("按回车开始低速测试，Ctrl+C 退出：")
            run(up, config, apply)
    finally:
        up.ADC_IO_Close()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n已退出。")