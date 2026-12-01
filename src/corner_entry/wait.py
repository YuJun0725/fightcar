#!/usr/bin/env python3
import argparse
from pathlib import Path

from fightcar import align_test as align
from fightcar import climb_after_align as climb
from fightcar import corner_entry as corner
from fightcar.models import WheelCommand


FORWARD_SECONDS = 2.0
REVERSE_SECONDS = 4.0
ALIGN_IO_LEVEL = 1


def find_alignment(nav, read_io, spin, cfg, phase):
    nav.phase = phase
    while True:
        pair = corner.pair(nav.sample(), cfg)
        level = read_io()
        if level not in (0, 1):
            raise ValueError(f"IO5 读数无效：{level!r}")

        if pair is not None and abs(pair[1]) <= cfg["equal_cm"] and level == ALIGN_IO_LEVEL:
            nav.stop()
            nav.sleep(climb.TURNAROUND_SETTLE_S)
            print(f"对正停车，ADC1/2 距离差 {pair[1]:+.2f} cm，IO5={level}。", flush=True)
            return

        nav.apply(spin)
        nav.sleep(align.PERIOD_S)


def drive_for(nav, speed, seconds, phase):
    nav.phase = phase
    wheels = WheelCommand(speed, speed)
    send_deadline = nav.clock() + 1.0
    stop_at = None
    while stop_at is None or nav.clock() < stop_at:
        nav.sample()
        if stop_at is not None and nav.clock() >= stop_at:
            break

        ready = nav.apply(wheels)
        now = nav.clock()
        if stop_at is None:
            if ready:
                stop_at = now + seconds
            elif now >= send_deadline:
                raise TimeoutError(f"{phase}轮速发送超时")

        delay = align.PERIOD_S if stop_at is None else min(
            align.PERIOD_S, max(0, stop_at - now)
        )
        nav.sleep(delay)

    nav.stop()
    nav.sleep(climb.TURNAROUND_SETTLE_S)


def run(nav, read_io, cfg, turn_speed, forward_speed, reverse_speed):
    nav.deadline = nav.clock() + cfg["timeout_s"]
    spin = WheelCommand(turn_speed, -turn_speed)
    try:
        find_alignment(nav, read_io, spin, cfg, "第一次自转")
        drive_for(nav, forward_speed, FORWARD_SECONDS, "第一次前进")

        nav.phase = "停车检查 ADC6"
        rear = nav.sample()["rear"]
        status = nav.last_frame.range_status["rear"]
        if corner.finite(rear):
            print(f"ADC6={rear:.2f} cm，流程结束，保持停车。", flush=True)
            return
        if status not in ("标定范围外", "已确认远值"):
            raise ValueError(f"ADC6 无法判断是否超出测量范围：{status}")

        print(f"ADC6 {status}，后退 {REVERSE_SECONDS:g} 秒后重新对正。", flush=True)
        drive_for(nav, -reverse_speed, REVERSE_SECONDS, "后退")
        find_alignment(nav, read_io, spin, cfg, "第二次自转")
        drive_for(nav, forward_speed, FORWARD_SECONDS, "第二次前进")
        print("流程结束，停车。", flush=True)
    finally:
        nav.stop()


def speed_value(text):
    try:
        value = int(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError("速度须为 1 到 512 的整数") from error
    if not 1 <= value <= 512:
        raise argparse.ArgumentTypeError("速度须为 1 到 512 的整数")
    return value


def main():
    parser = argparse.ArgumentParser(description="用 ADC1、ADC2 和 IO5 对正，并按 ADC6 选择路线")
    parser.add_argument("--config-dir", type=Path, default=Path(__file__).resolve().parent / "config")
    parser.add_argument("--turn-speed", type=speed_value, help="自转控制值，默认读取配置的 turn_speed")
    parser.add_argument("--forward-speed", "--wall-speed", type=speed_value, default=450,
                        help="两次前进的控制值，默认 350")
    parser.add_argument("--reverse-speed", type=speed_value, help="后退控制值，默认读取配置的 forward_speed")
    parser.add_argument("--turn", choices=("positive", "negative"), default="negative")
    args = parser.parse_args()

    alignment = align.load(args.config_dir / "align_test.json")
    ascent = climb.load(args.config_dir / "climb_after_align.json")
    cfg = corner.load(args.config_dir / "corner_entry.json", alignment, ascent)
    if (cfg["adc"]["low_left"], cfg["adc"]["low_right"], cfg["adc"]["rear"]) != (1, 2, 6):
        raise ValueError("配置中的 ADC 通道须对应左 1、右 2、车尾 6")
    if alignment["rear_photo_io"] != 5:
        raise ValueError("配置中的光电输入须为 IO5")
    corner.require_distance_origins(cfg, alignment)

    from uptech import UpTech

    up = UpTech()
    with align.sensor_inputs(up, alignment):
        read = corner.range_reader(up, cfg, alignment, ascent)

        def read_io():
            return up.ADC_IO_GetInputLevel(alignment["rear_photo_io"])

        turn_speed = args.turn_speed if args.turn_speed is not None else cfg["turn_speed"]
        reverse_speed = args.reverse_speed if args.reverse_speed is not None else cfg["forward_speed"]
        print(f"ADC1/2 标定距离差容许 ±{cfg['equal_cm']:g} cm，IO5 须为 {ALIGN_IO_LEVEL}。", flush=True)
        print(f"轮速控制值：自转 {turn_speed}，前进 {args.forward_speed}，后退 {reverse_speed}。", flush=True)
        input("按回车开始实车测试，Ctrl+C 退出：")
        climb.require_below(lambda: read().gray, ascent)
        sign = climb.straight_command_sign(alignment, ascent)
        if args.turn == "negative":
            turn_speed = -turn_speed

        with align.drive_output(up, alignment) as apply:
            def apply_chassis(wheels):
                return apply(WheelCommand(sign * wheels.left, sign * wheels.right))

            nav = corner.Navigator(cfg, ascent, read, apply_chassis)
            run(nav, read_io, cfg, turn_speed, args.forward_speed, reverse_speed)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n试车已退出。")
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        raise SystemExit(f"测试结束：{error}")
