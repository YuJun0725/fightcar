#!/usr/bin/env python3
import argparse
import math
import time
from collections import deque
from pathlib import Path
from statistics import median

import fightcar
from fightcar import align_test as align
from fightcar import climb_after_align as climb
from fightcar import corner_entry as corner
from fightcar.models import WheelCommand


ROOT = Path(__file__).resolve().parent
fightcar.__path__.append(str(ROOT.parent / "fightcar"))
from corner_simple_adc3_wall_observe import adc_report, camera_panel
ALIGN_TOLERANCE_CM = 4.0
FORWARD_SECONDS = 2.0
CORNER_REVERSE_SECONDS = 3.0


def positive_cm(text):
    try:
        distance = float(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError("请输入厘米数") from error
    if not math.isfinite(distance) or distance <= 0:
        raise argparse.ArgumentTypeError("距离必须大于 0")
    return distance


def near(distance, limit):
    return corner.finite(distance) and distance <= limit


def front_difference(cm, cfg):
    return cm["low_right"] - cm["low_left"] - cfg["pair_bias_cm"]


def front_is_near(cm, args):
    return (
        near(cm["low_left"], args.front_near_cm)
        and near(cm["low_right"], args.front_near_cm)
        and near(cm["high"], args.high_near_cm)
    )


def matches_front(cm, cfg, args):
    return front_is_near(cm, args) and abs(front_difference(cm, cfg)) <= ALIGN_TOLERANCE_CM


def find_front(nav, wheels, cfg, args, recheck):
    while True:
        cm = nav.sample()
        if matches_front(cm, cfg, args):
            nav.stop()
            nav.sleep(climb.TURNAROUND_SETTLE_S)
            cm = recheck(nav, "第二次对正")
            if matches_front(cm, cfg, args):
                return cm

        nav.apply(wheels)
        nav.sleep(align.PERIOD_S)


def classify_start(cm, args, read):
    rear = cm["rear"]
    if rear is None:
        frame = read()
        rear = frame.cm["rear"]
        if rear is None:
            if frame.range_status["rear"] == "标定范围外":
                return True, "标定范围外"
            raise ValueError("ADC6 距离未知，无法判断是否走角落路线")

    rear_text = f"{rear:.2f} cm" if math.isfinite(rear) else "已确认远值"
    return rear > args.rear_near_cm, rear_text


def describe_front(cm, cfg):
    return (
        f"ADC1={cm['low_left']:.2f} cm，ADC2={cm['low_right']:.2f} cm，"
        f"ADC5={cm['high']:.2f} cm，左右差={front_difference(cm, cfg):+.2f} cm"
    )


def drive_to_wall(nav, speed):
    wheels = WheelCommand(speed, speed)
    send_deadline = nav.clock() + 1.0
    stop_at = None

    while stop_at is None or nav.clock() < stop_at:
        nav.sample()
        ready = nav.apply(wheels)
        now = nav.clock()
        if stop_at is None:
            if ready:
                stop_at = now + FORWARD_SECONDS
            elif now >= send_deadline:
                raise TimeoutError("靠墙前进轮速发送超时")
        nav.sleep(align.PERIOD_S)

    nav.stop()
    nav.sleep(climb.TURNAROUND_SETTLE_S)


def reverse_onto_platform(nav, speed, duration_s):
    wheels = WheelCommand(-speed, -speed)
    send_deadline = min(nav.deadline - duration_s, nav.clock() + 1.0)

    while nav.clock() < send_deadline:
        if nav.apply(wheels):
            stop_at = nav.clock() + duration_s
            if stop_at > nav.deadline:
                raise TimeoutError("流程剩余时间不足，结束倒车")
            break
        nav.sleep(max(0.0, min(align.PERIOD_S, send_deadline - nav.clock())))
    else:
        raise TimeoutError("倒车轮速发送超时或流程剩余时间不足")

    now = nav.clock()
    while now < stop_at:
        nav.sleep(min(align.PERIOD_S, stop_at - now))
        now = nav.clock()
        if now < stop_at:
            nav.apply(wheels)
            now = nav.clock()

    nav.stop()


def corner_nudge(nav, speed, seconds, rear_clearance):
    """确认静止时车尾余量，再执行短退并逐帧监测。"""
    confirmed = 0
    check_until = nav.clock() + 0.6
    try:
        while nav.clock() < check_until:
            rear = nav.sample()["rear"]
            if rear is not None and rear <= rear_clearance:
                raise ValueError(f"首次短退前：ADC6={rear:.1f} cm，需大于 {rear_clearance:g} cm")
            confirmed = confirmed + 1 if rear is not None else 0
            if confirmed >= 3:
                break
            nav.sleep(align.PERIOD_S)
        else:
            raise ValueError("首次短退前：ADC6 未连续三次确认车尾余量，保持停车")

        wheels = WheelCommand(-speed, -speed)
        started = None
        requested = nav.clock()
        while started is None or nav.clock() - started < seconds:
            rear = nav.sample()["rear"]
            if rear is None:
                raise ValueError("首退阶段：ADC6 距离未知，停止发送倒车指令")
            if rear <= rear_clearance:
                raise ValueError(f"首退阶段：ADC6={rear:.1f} cm，车尾余量不足")
            if nav.apply(wheels) and started is None:
                started = nav.clock()
                print("首次短退：车尾余量通过，已发送短退轮速。", flush=True)
            if started is None and nav.clock() - requested >= 1:
                raise TimeoutError("首次短退轮速发送超时")
            nav.sleep(align.PERIOD_S)
    finally:
        nav.stop()


def accept_front_majority(frames, settled, band_cm):
    """Allow three consistent finite distances for the three front sensors."""
    if len(frames) != 5:
        return
    for name in ("low_left", "low_right", "high"):
        if settled[name] is not None:
            continue
        known = [f.cm[name] for f in frames if corner.finite(f.cm[name])]
        if len(known) >= 3:
            center = median(known)
            if sum(abs(value - center) <= band_cm for value in known) >= 3:
                settled[name] = center


def first_alignment(nav, wheels, cfg, args, recheck, visual):
    nudged = False
    while True:
        nav.stop()
        nav.sleep(climb.TURNAROUND_SETTLE_S)
        settled_at = nav.clock()
        cm = recheck(nav, "首次短退后找直边" if nudged else "首次对正")
        until = min(nav.deadline, nav.clock() + 3)
        kind = visual(settled_at)
        while kind is None and nav.clock() < until:
            nav.sleep(align.PERIOD_S)
            kind = visual(settled_at)
        if kind is None:
            raise TimeoutError("停稳后未取得连续一致的新画面，已停车")
        if kind == "直边" and matches_front(cm, cfg, args):
            return cm, nudged
        if kind == "角点" and not nudged:
            print("首次对着内角，先短退，再转向寻找单条直边。", flush=True)
            corner_nudge(nav, min(cfg["turn_speed"], cfg["forward_speed"]),
                         args.nudge_seconds, args.nudge_rear_cm)
            nudged = True
        # 包括刚短退完的情况：必须实际转过，再采一批新图像和距离。
        nav.pulse(wheels, cfg["turn_pulse_s"])


def run(args, cfg, alignment, ascent, read, apply, recheck, visual):
    sign = climb.straight_command_sign(alignment, ascent)

    def nav_apply(wheels):
        return apply(WheelCommand(sign * wheels.left, sign * wheels.right))

    nav = corner.Navigator(cfg, ascent, read, nav_apply)
    nav.deadline = nav.clock() + cfg["timeout_s"]
    turn_speed = cfg["turn_speed"] if args.turn == "positive" else -cfg["turn_speed"]
    turn_wheels = WheelCommand(turn_speed, -turn_speed)
    reverse_speed = cfg["forward_speed"]
    backward = WheelCommand(-reverse_speed, -reverse_speed)

    try:
        print(
            f"第一次自转：ADC1、2 上限 {args.front_near_cm:g} cm，"
            f"ADC5 上限 {args.high_near_cm:g} cm。"
            f"左右差容许 ±{ALIGN_TOLERANCE_CM:g} cm。",
            flush=True,
        )
        cm, nudged = first_alignment(nav, turn_wheels, cfg, args, recheck, visual)
        if nudged:
            is_corner, rear_text = True, "首次遇内角，保留角落路线"
        else:
            is_corner, rear_text = classify_start(cm, args, read)
        kind = "角落" if is_corner else "直边"
        print(f"确认{kind}：{describe_front(cm, cfg)}，ADC6={rear_text}。", flush=True)

        print(f"第一次低速靠墙 {FORWARD_SECONDS:g} 秒，控制值 {args.wall_speed}。", flush=True)
        drive_to_wall(nav, args.wall_speed)

        if is_corner:
            print(f"角落倒车：控制值 {reverse_speed}，{CORNER_REVERSE_SECONDS:g} 秒。", flush=True)
            nav.pulse(backward, CORNER_REVERSE_SECONDS)

            print("第二次找方向：用 ADC1、ADC2、ADC5 判断。", flush=True)
            cm = find_front(nav, turn_wheels, cfg, args, recheck)
            print(f"第二次进范围：{describe_front(cm, cfg)}。", flush=True)
            print(f"第二次低速靠墙 {FORWARD_SECONDS:g} 秒，控制值 {args.wall_speed}。", flush=True)
            drive_to_wall(nav, args.wall_speed)

        print(
            f"靠墙停车后快速倒车上台，控制值 {args.climb_speed}，"
            f"持续 {args.climb_seconds:g} 秒。",
            flush=True,
        )
        reverse_onto_platform(nav, args.climb_speed, args.climb_seconds)
        print("定时倒车结束，已停车。", flush=True)
    finally:
        nav.stop()


def main():
    parser = argparse.ArgumentParser(description="用围栏测距对正、靠墙停车，再倒车上台")
    parser.add_argument("--hardware", action="store_true", help="执行上台；默认仅观察")
    parser.add_argument("--port", type=int, default=8082, help="本机观察网页端口")
    parser.add_argument("--nudge-seconds", type=positive_cm, default=.20,
                        help="首次遇角短退时间（秒），与原角落路线的后退时间独立")
    parser.add_argument("--nudge-rear-cm", type=positive_cm, default=15.,
                        help="短退时车尾需保留的测距余量（厘米）")
    parser.add_argument(
        "--front-near-cm", type=positive_cm, default=35.0,         ##############
        help="ADC1、ADC2 到围栏的近距上限，默认 25 cm",
    )
    parser.add_argument(
        "--high-near-cm", type=positive_cm, default=35.0,          ###############
        help="ADC5 到围栏的近距上限，默认 25 cm",
    )
    parser.add_argument(
        "--rear-near-cm", type=positive_cm, default=40.0,
        help="首次摆正后 ADC6 判断直边的上限，默认 40 cm",
    )
    parser.add_argument("--turn-speed", type=int, default=400,
                        help="自转控制值，默认 400")
    parser.add_argument("--wall-speed", type=int, default=400,
                        help="靠墙前进控制值，默认 400")
    parser.add_argument("--climb-speed", type=int, default=1000,
                        help="倒车上台控制值，默认 450")
    parser.add_argument("--climb-seconds", "--climb-timeout-s", type=float, default=1.56,
                        help="倒车上台持续时间，默认 %(default)g 秒")
    parser.add_argument("--turn", choices=("positive", "negative"), default="negative",
                        help="起始自转方向，默认 negative")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.nudge_seconds > 1:
        parser.error("端口须为1～65535，首次短退时间须大于0且不超过1秒")
    for flag, speed in (("--turn-speed", args.turn_speed), ("--wall-speed", args.wall_speed),
                        ("--climb-speed", args.climb_speed)):
        if not 1 <= speed <= 1200:
            parser.error(f"{flag} 必须在 1 到 512 之间")
    if not math.isfinite(args.climb_seconds) or args.climb_seconds <= 0:
        parser.error("--climb-seconds 必须是大于 0 的有限数字")

    config_dir = ROOT / "config"
    alignment = align.load(config_dir / "align_test.json")
    ascent = climb.load(config_dir / "climb_after_align.json")
    cfg = corner.load(config_dir / "corner_entry.json", alignment, ascent)
    cfg["turn_speed"] = args.turn_speed
    corner.require_distance_origins(cfg, alignment)

    from uptech import UpTech

    up = UpTech()
    with align.sensor_inputs(up, alignment), camera_panel(ROOT.parent, args.port) as (panel, visual):
        read_ranges = corner.range_reader(up, cfg, alignment, ascent)
        window = deque(maxlen=align.CURVE_WINDOW)

        def read():
            frame = read_ranges()
            window.append(frame)
            return frame

        def recheck(nav, phase):
            first = matches_front(nav.sample(), cfg, args)
            window.clear()
            cm = nav.still()
            accept_front_majority(window, cm, cfg["stable_band_cm"])
            passed = matches_front(cm, cfg, args)
            panel.log(f"{phase} ｜ 初读{'通过' if first else '未通过'}，"
                      f"复读{'通过' if passed else '未通过'} ｜ "
                      + adc_report(window, cm, cfg, alignment))
            return cm

        if not args.hardware:
            nav = corner.Navigator(cfg, ascent, read, None, log=lambda *_args: None)
            nav.deadline = math.inf
            print(f"只观察：127.0.0.1:{args.port}，手动摆车，Ctrl+C 退出", flush=True)
            while True:
                time.sleep(climb.TURNAROUND_SETTLE_S)
                kind = visual(0) or "等待新画面"
                recheck(nav, f"只观察：{kind}")

        def read_visual(after):
            kind = visual(after)
            if kind is not None:
                state = panel.snapshot()
                angle = state["angle"]
                detail = state["reason"]
                if angle is not None:
                    detail += f"；图像线角 {angle:+.2f}°"
                elif kind == "待确认":
                    detail += "；当前无有效线角"
                print(f"首次对正 ｜ 视觉判定：{kind} ｜ {detail}", flush=True)
            return kind

        input("按回车开始实车测试，Ctrl+C 退出：")
        with align.drive_output(up, alignment) as apply:
            run(args, cfg, alignment, ascent, read, apply, recheck, read_visual)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n试车已退出。")
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        raise SystemExit(f"测试结束：{error}")
