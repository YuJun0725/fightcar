#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ubuntu 终端键盘控制：W/上前进，S/下后退，空格停车，Q退出。

沿用 p_wheel_combat/p_wheel_combat/motion_controller.py 的底盘映射：
左电机 ID=1，右电机 ID=2，右侧速度取反。需要控制器自带的 libuptech.so。
"""

import argparse
import signal
import sys
import time


VERSION = "2.0"
COMMAND_GAP = 0.05  # 两条总线指令之间留50毫秒
REFRESH_INTERVAL = 0.1  # 每轮两路发送结束后，至少等100毫秒再重发
KEY_TIMEOUT = 0.6


class MotorCar:
    def __init__(self, up, left_id=1, right_id=2, reverse=False):
        self.up = up
        self.left_id = left_id
        self.right_id = right_id
        self.sign = -1 if reverse else 1
        self.bus_started = False

    def open(self):
        self.bus_started = True
        self.up.CDS_Open()
        time.sleep(0.2)
        self.stop()
        for motor_id in (self.left_id, self.right_id):
            self.up.CDS_SetMode(motor_id, 1)  # 1 为电机模式
            time.sleep(0.1)
            self.send_speed(motor_id, 0)
        time.sleep(0.5)

    def send_speed(self, motor_id, speed):
        try:
            self.up.CDS_SetSpeed(motor_id, speed)
        finally:
            time.sleep(COMMAND_GAP)

    def move(self, speed):
        speed *= -self.sign
        self.send_speed(self.left_id, speed)
        self.send_speed(self.right_id, -speed)

    def stop(self):
        # 两路停车各发两遍；即使一侧出错，也继续尝试另一侧。
        errors = []
        for _ in range(2):
            for motor_id in (self.left_id, self.right_id):
                try:
                    self.send_speed(motor_id, 0)
                except Exception as exc:
                    errors.append("ID {}: {}".format(motor_id, exc))
        if errors:
            raise RuntimeError("停车指令发送失败：" + "; ".join(errors))

    def close(self):
        if self.bus_started:
            try:
                self.stop()
            finally:
                self.up.CDS_Close()
                self.bus_started = False


def draw(screen, speed, state):
    # 使用英文显示，兼容没有中文字体的 Ubuntu/SSH 终端。
    lines = [
        "Keyboard motor control v{} (paced TX)".format(VERSION),
        "Hold W / UP: forward    Hold S / DOWN: backward",
        "SPACE: stop             Q / Ctrl+C: quit",
        "Speed: {}    State: {}".format(speed, state),
        "Release key: stop after about 0.6 seconds.",
    ]
    import curses
    screen.erase()
    height, width = screen.getmaxyx()
    for row, line in enumerate(lines[:max(0, height - 1)]):
        if width > 1:
            try:
                screen.addnstr(row, 0, line, width - 1)
            except curses.error:
                pass
    screen.refresh()


def control(screen, car, speed):
    import curses
    screen.keypad(True)
    screen.timeout(20)
    direction = 0
    last_key_time = 0.0
    last_send_time = float("-inf")
    draw(screen, speed, "STOPPED")

    while True:
        key = screen.getch()
        if key in (ord("q"), ord("Q"), 3):
            return

        now = time.monotonic()
        new_direction = direction
        if key in (ord("w"), ord("W"), curses.KEY_UP):
            new_direction = 1
            last_key_time = now
        elif key in (ord("s"), ord("S"), curses.KEY_DOWN):
            new_direction = -1
            last_key_time = now
        elif key == ord(" "):
            new_direction = 0
        elif direction and now - last_key_time >= KEY_TIMEOUT:
            new_direction = 0

        if new_direction != direction:
            # 换向先停车，避免直接从正转切到反转。
            car.stop()
            if direction and new_direction:
                time.sleep(0.1)
            direction = new_direction
            last_send_time = float("-inf")
            draw(screen, speed, {0: "STOPPED", 1: "FORWARD", -1: "BACKWARD"}[direction])

        # 保持运动时定时重发两路速度，避免一次漏收后某侧一直不转。
        # 只有方向键更新时间戳；定时重发不会延长松键停车的等待时间。
        if direction and time.monotonic() - last_send_time >= REFRESH_INTERVAL:
            car.move(direction * speed)
            last_send_time = time.monotonic()


def on_signal(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", action="version", version="keyboard_car " + VERSION)
    parser.add_argument("--speed", type=int, default=400, help="测试速度，1~1023，默认200")
    parser.add_argument("--left-id", type=int, default=1, help="左侧驱动器ID，默认1")
    parser.add_argument("--right-id", type=int, default=2, help="右侧驱动器ID，默认2")
    parser.add_argument("--reverse", action="store_true", help="整体反转前后方向")
    args = parser.parse_args()
    if not 1 <= args.speed <= 1023:
        parser.error("--speed 必须在1~1023之间")
    if not all(1 <= motor_id <= 253 for motor_id in (args.left_id, args.right_id)):
        parser.error("电机ID必须在1~253之间")
    if args.left_id == args.right_id:
        parser.error("左右电机ID不能相同")
    if not sys.platform.startswith("linux"):
        print("请在小车的 Ubuntu/Linux 控制器上运行本程序。", file=sys.stderr)
        return 1
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        print("请在Ubuntu终端或SSH终端中运行，不要使用编辑器的输出窗口。", file=sys.stderr)
        return 1

    try:
        import curses
        from uptech import UpTech
    except (ImportError, OSError) as exc:
        print("无法加载控制器环境：{}".format(exc), file=sys.stderr)
        print("请将程序放在uptech.py同目录，并使用安装了libuptech.so的小车控制器。", file=sys.stderr)
        return 1

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)

    car = MotorCar(UpTech(), args.left_id, args.right_id, args.reverse)
    result = 0
    try:
        car.open()
        curses.wrapper(control, car, args.speed)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print("运行出错：{}".format(exc), file=sys.stderr)
        result = 1
    finally:
        try:
            car.close()
        except Exception as exc:
            print("退出清理出错：{}".format(exc), file=sys.stderr)
            result = 1
    print("程序已退出，已尝试发送停车指令。")
    return result


if __name__ == "__main__":
    sys.exit(main())
