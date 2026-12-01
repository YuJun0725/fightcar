#!/usr/bin/env python3
import curses
import time
from pathlib import Path

from fightcar.control.drive import drive_output
from fightcar.edge_stop import load as load_edge_config, stop_and_drain
from fightcar.models import WheelCommand
from uptech import UpTech


FRONT = (2, 1)  # 左前、右前
REAR = (6, 4)   # 左后、右后

SPEED = 300
ESCAPE_SECONDS = 0.4
KEY_TIMEOUT = 0.65
POLL_SECONDS = 0.01

STOP = WheelCommand()
FORWARD = WheelCommand(SPEED, SPEED)
BACKWARD = WheelCommand(-SPEED, -SPEED)


def read_pair(up, channels):
    values = tuple(up.ADC_IO_GetInputLevel(channel) for channel in channels)
    if any(value not in (0, 1) for value in values):
        raise RuntimeError(f"IO{channels} 读数异常：{values}")
    return values


def stop_car(apply):
    stop_and_drain(apply, time.monotonic, time.sleep)


def draw(screen, front, rear, status):
    screen.erase()
    lines = (
        "W: Forward   S: Reverse   Space: Stop   Q: Quit",
        f"Front  L(IO2)={front[0]}  R(IO1)={front[1]}",
        f"Rear   L(IO6)={rear[0]}  R(IO4)={rear[1]}",
        f"Status: {status}",
    )
    height, width = screen.getmaxyx()
    for row, line in enumerate(lines[:height]):
        screen.addnstr(row, 0, line, max(0, width - 1))
    screen.refresh()


def control(screen, up, apply):
    screen.nodelay(True)

    direction = 0
    escape_direction = 0
    escape_until = 0.0
    release_until = 0.0
    last_key_at = 0.0
    status = "Stopped"
    last_display = None

    while True:
        now = time.monotonic()
        key = screen.getch()
        if key in (ord("q"), ord("Q")):
            return

        front = read_pair(up, FRONT)
        rear = read_pair(up, REAR)
        move_key = {
            ord("w"): 1, ord("W"): 1,
            ord("s"): -1, ord("S"): -1,
        }.get(key, 0)

        if key == ord(" "):
            stop_car(apply)
            direction = 0
            escape_direction = 0
            release_until = time.monotonic() + KEY_TIMEOUT
            status = "Stopped"

        elif escape_direction:
            blocked = 1 in (front if escape_direction > 0 else rear)
            if blocked or now >= escape_until:
                stop_car(apply)
                escape_direction = 0
                release_until = time.monotonic() + KEY_TIMEOUT
                status = "Escape blocked" if blocked else "Escape complete"
            else:
                apply(FORWARD if escape_direction > 0 else BACKWARD)

        elif now < release_until:
            # 按住原来的键时，忽略系统自动重复的按键。
            if move_key:
                release_until = now + KEY_TIMEOUT

        else:
            if move_key:
                direction = move_key
                last_key_at = now
            elif direction and now - last_key_at >= KEY_TIMEOUT:
                direction = 0
                status = "Stopped"

            if direction and 1 in (front if direction > 0 else rear):
                stop_car(apply)
                opposite_edge = 1 in (rear if direction > 0 else front)

                if opposite_edge:
                    release_until = time.monotonic() + KEY_TIMEOUT
                    status = "Both ends at edge"
                else:
                    escape_direction = -direction
                    escape_until = time.monotonic() + ESCAPE_SECONDS
                    status = "Front edge: reversing" if direction > 0 else "Rear edge: moving forward"

                direction = 0
            elif direction > 0:
                apply(FORWARD)
                status = "Forward"
            elif direction < 0:
                apply(BACKWARD)
                status = "Reverse"
            else:
                apply(STOP)

        display = (front, rear, status)
        if display != last_display or key == curses.KEY_RESIZE:
            draw(screen, front, rear, status)
            last_display = display

        time.sleep(POLL_SECONDS)


def main():
    config_path = Path(__file__).resolve().parent / "config" / "edge_stop.json"
    config = load_edge_config(config_path, backward=True)
    config["drive"]["reverse"] = not config["drive"]["reverse"]

    up = UpTech()
    result = up.ADC_IO_Open()
    if isinstance(result, int) and result < 0:
        raise RuntimeError(f"打开 ADC/IO 失败：{result}")

    try:
        for channel in FRONT + REAR:
            result = up.ADC_IO_SetIOMode(channel, 0)
            if isinstance(result, int) and result < 0:
                raise RuntimeError(f"设置 IO{channel} 为输入失败：{result}")

        with drive_output(up, config) as apply:
            curses.wrapper(control, up, apply)
    finally:
        up.ADC_IO_Close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已退出。")