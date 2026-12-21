"""实车专项：曲线摆正 → 拉开助跑距离 → 车尾先冲台 → 灰度复核。"""

import argparse
from collections import deque
import json
from pathlib import Path
import signal
from statistics import median
import time

from fightcar.align_test import (
    CURVE_WINDOW, PERIOD_S, STOP, RearAlignmentCurve, converter, drive_output,
    interrupt, load as load_alignment, number, sensor_inputs, sensor_reader,
    spin_until_aligned,
)
from fightcar.models import WheelCommand


MOTION_SAMPLE_LIMIT_S = 0.20
TURNAROUND_SETTLE_S = 0.15


def load(path, *, retreat_override=None, climb_speed_override=None):
    config = json.loads(path.read_text(encoding="utf-8-sig"))
    config.setdefault("retreat_cm", 0)
    config.setdefault("retreat_speed", 180)
    config.setdefault("retreat_timeout_s", 2.0)
    config.setdefault("retreat_front_min_cm", 15.0)
    if retreat_override is not None:
        config["retreat_cm"] = retreat_override
    if climb_speed_override is not None:
        config["climb_speed"] = climb_speed_override
    for key, upper in (("gray_channels", 9), ("gray_on", 65535), ("gray_off", 65535)):
        values = config[key]
        if not isinstance(values, list) or len(values) != 2 or any(
                type(value) is not int or not 0 <= value <= upper for value in values):
            raise ValueError(f"{key} 须填写前、后两个 0～{upper} 的整数")
    if len(set(config["gray_channels"])) != 2:
        raise ValueError("前后灰度通道须不同")
    if any(low >= high for low, high in zip(config["gray_off"], config["gray_on"])):
        raise ValueError("每路台下阈值须低于台上阈值")
    for key, upper in (("retreat_speed", 512), ("climb_speed", 1023)):
        if type(config[key]) is not int:
            raise ValueError(f"{key} 须为整数")
        number(config[key], key, 1, upper)
    if "drive_reverse" in config and type(config["drive_reverse"]) is not bool:
        raise ValueError("drive_reverse 须为 true 或 false")
    number(config["retreat_cm"], "retreat_cm", 0, 50)
    if (config["retreat_cm"] or config["climb_speed"] > 512) and "drive_reverse" not in config:
        raise ValueError("助跑或高速冲台需要在登台配置填写实测 drive_reverse")
    number(config["retreat_timeout_s"], "retreat_timeout_s", 0.3, 5)
    number(config["retreat_front_min_cm"], "retreat_front_min_cm", 10, 50)
    number(config["climb_timeout_s"], "climb_timeout_s", 0.5, 12)
    number(config["confirm_s"], "confirm_s", 0.05, 2)
    number(config["verify_timeout_s"], "verify_timeout_s", config["confirm_s"] + 0.1, 5)
    return config


def gray_state(gray, config):
    above = tuple(value >= limit for value, limit in zip(gray, config["gray_on"]))
    if all(above):
        return "台上候选"
    if all(value <= limit for value, limit in zip(gray, config["gray_off"])):
        return "台下"
    if any(above):
        return "单路高灰度"
    return "过渡区"


def validate_gray(gray):
    if not isinstance(gray, (tuple, list)) or len(gray) != 2 or any(
            type(value) is not int or not 0 <= value <= 65535 for value in gray):
        raise ValueError("前后灰度 ADC 数据无效")


def sample_gray(read, clock):
    started = clock()
    gray = read()
    validate_gray(gray)
    duration = clock() - started
    if duration > MOTION_SAMPLE_LIMIT_S:
        raise TimeoutError(f"单次灰度采样过慢：{duration:.3f} 秒")
    return gray


def require_below(read_gray, config, clock=time.monotonic, sleep=time.sleep):
    for _ in range(3):
        gray = sample_gray(read_gray, clock)
        if gray_state(gray, config) != "台下":
            raise ValueError(f"起步前未确认两路灰度在台下：前 {gray[0]}，后 {gray[1]}")
        sleep(PERIOD_S)


def retreat_for_runup(read, apply, config, *, clock=time.monotonic, sleep=time.sleep, log=print):
    """后测距达到目标增量后停稳复核；前方余量或台下状态异常即结束。"""
    window = deque(maxlen=CURVE_WINDOW)
    forward = WheelCommand(config["retreat_speed"], config["retreat_speed"])

    def sample():
        cycle = clock()
        front, rear, gray = read()
        if clock() - cycle > MOTION_SAMPLE_LIMIT_S:
            raise TimeoutError("拉开距离时的传感器采样过慢")
        if front is None or rear is None:
            raise ValueError("拉开距离时前后测距超出标定范围")
        number(front, "前测距 cm", 0.1, 500)
        number(rear, "后测距 cm", 0.1, 500)
        if front <= config["retreat_front_min_cm"]:
            raise ValueError(f"车头前方余量不足（{front:.1f} cm），停止助跑准备")
        validate_gray(gray)
        if gray_state(gray, config) != "台下":
            raise ValueError("拉开距离时未确认两路灰度在台下")
        window.append(rear)

    try:
        for _ in range(CURVE_WINDOW):
            sample()
            sleep(PERIOD_S)
        initial = median(window)
        target = initial + config["retreat_cm"]
        log(f"拉开助跑距离 {config['retreat_cm']:g} cm，后距从 {initial:.1f} 增到 {target:.1f} cm")
        deadline = clock() + config["retreat_timeout_s"]
        verify_deadline = stopped_since = None
        while True:
            cycle = clock()
            sample()
            now = clock()
            rear = median(window)
            if verify_deadline is None:
                if now >= deadline:
                    raise TimeoutError(f"拉开助跑距离超时（后距变化 {rear - initial:+.1f} cm）")
                if rear < initial - 3:
                    raise ValueError("后距在缩短，拉开助跑距离的方向异常")
                if rear >= target:
                    verify_deadline = now + config["verify_timeout_s"]
            if verify_deadline is None:
                apply(forward)
            else:
                stopped = apply(STOP)
                now = clock()
                if now >= verify_deadline:
                    raise TimeoutError("助跑前未确认停车")
                if stopped:
                    if stopped_since is None:
                        stopped_since = now
                    elif now - stopped_since >= TURNAROUND_SETTLE_S:
                        if rear < target:
                            raise ValueError(f"停车后助跑距离不足（后距变化 {rear - initial:+.1f} cm）")
                        log(f"停车复核通过，后距增加 {rear - initial:.1f} cm")
                        return
                else:
                    stopped_since = None
            sleep(max(0.0, PERIOD_S - (clock() - cycle)))
    finally:
        apply(STOP)


def climb_backwards(read_gray, apply, config, *, clock=time.monotonic, sleep=time.sleep, log=print):
    """倒车至双路达到阈值，停车指令发完后再确认；触发后不再恢复倒车。"""
    require_below(read_gray, config, clock, sleep)
    speed = config["climb_speed"]
    reverse = WheelCommand(-speed, -speed)
    deadline = clock() + config["climb_timeout_s"]
    verify_deadline = good_since = None
    last_state, next_log = None, 0.0
    log(f"开始车尾先冲台，轮速控制值 {speed}，倒车上限 {config['climb_timeout_s']:g} 秒")
    while True:
        cycle = clock()
        gray = sample_gray(read_gray, clock)
        now = clock()
        state = gray_state(gray, config)
        request_stop = verify_deadline is None and state == "台上候选"
        if verify_deadline is None:
            if now >= deadline:
                apply(STOP)
                raise TimeoutError("倒车超时，未同时检测到两路台上灰度")
            if request_stop:
                verify_deadline = now + config["verify_timeout_s"]

        if verify_deadline is None:
            apply(reverse)
        else:
            stopped = apply(STOP)
            if request_stop:
                log("两路达到台上阈值，停车复核")
            now = clock()
            if now >= verify_deadline:
                raise TimeoutError("已执行停车，双路灰度未能稳定确认上台")
            if stopped and state == "台上候选":
                good_since = now if good_since is None else good_since
                if now - good_since >= config["confirm_s"]:
                    return gray
            else:
                good_since = None

        if state != last_state or now >= next_log:
            log(f"前灰度 {gray[0]}，后灰度 {gray[1]} · {state}")
            last_state, next_log = state, now + 0.25
        sleep(max(0.0, PERIOD_S - (clock() - cycle)))


def straight_command_sign(alignment, config):
    align_reverse = alignment["drive"]["reverse"]
    return -1 if config.get("drive_reverse", align_reverse) != align_reverse else 1


def run(read_gray, read_alignment, apply, alignment, config, curve, *, read_retreat=None,
        clock=time.monotonic, sleep=time.sleep, log=print):
    retreat_cm = config.get("retreat_cm", 0)
    if retreat_cm and read_retreat is None:
        raise ValueError("拉开助跑距离前须提供前后测距")
    if read_alignment is not None:
        require_below(read_gray, config, clock, sleep)
        result = spin_until_aligned(
            read_alignment, apply, (-curve.tolerance, curve.tolerance),
            alignment["spin_speed"], alignment["timeout_s"], clock=clock, sleep=sleep, curve=curve,
        )
        log(f"摆正参考复核通过，距离和偏差 {result.difference:+.1f} cm")
    sign = straight_command_sign(alignment, config)

    def apply_straight(wheels):
        return apply(WheelCommand(sign * wheels.left, sign * wheels.right))

    if retreat_cm:
        retreat_for_runup(read_retreat, apply_straight, config, clock=clock, sleep=sleep, log=log)
    return climb_backwards(read_gray, apply_straight, config, clock=clock, sleep=sleep, log=log)


def simulate(alignment, config, curve, climb_only):
    """用预设测距和灰度读数检验各阶段交接。"""
    now, moved, motion, reverse_at = 0.0, 0.0, 0, None
    sign = straight_command_sign(alignment, config)
    read_alignment = None
    if not climb_only:
        front = alignment["rear_alignment_curve"]["points"][1][0]
        rear = curve.reference(front) - front

        def read_alignment():
            delta = 4 if now < 0.22 else 0
            return curve.read(front, rear + delta, 1)

    def read_gray():
        elapsed = 0 if reverse_at is None else now - reverse_at
        low, high = config["gray_off"], config["gray_on"]
        if elapsed < 0.45:
            return low[0], high[1] if elapsed >= 0.25 else low[1]
        return tuple(high)

    def read_retreat():
        front_start = max(50, config["retreat_front_min_cm"] + config["retreat_cm"] + 5)
        return front_start - moved, 20 + moved, read_gray()

    def apply(wheels):
        nonlocal motion, reverse_at
        motion = sign * wheels.left if wheels.left == wheels.right else 0
        if motion < 0 and reverse_at is None:
            reverse_at = now
        return True

    def advance(delay):
        nonlocal now, moved
        now += delay
        if motion > 0:
            moved += 30 * delay

    print("模拟输入")
    return run(read_gray, read_alignment, apply, alignment, config, curve,
               read_retreat=read_retreat, clock=lambda: now, sleep=advance)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/climb_after_align.json"))
    parser.add_argument("--align-config", type=Path, default=Path("config/align_test.json"))
    parser.add_argument("--hardware", action="store_true", help="执行实车摆正、拉开距离和车尾冲台")
    parser.add_argument("--retreat-cm", type=float, help="本次拉开的助跑距离，0 表示原位置冲台")
    parser.add_argument("--climb-speed", type=int, help="本次冲台控制值，范围 1～1023")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--climb-only", action="store_true", help="车尾已手动对准台阶，从助跑准备开始")
    modes.add_argument("--measure", action="store_true", help="只读前后灰度，供阈值实测")
    args = parser.parse_args()
    if args.measure and not args.hardware:
        parser.error("--measure 需要 --hardware")
    try:
        alignment = load_alignment(args.align_config)
        config = load(args.config, retreat_override=args.retreat_cm, climb_speed_override=args.climb_speed)
        if set(config["gray_channels"]) & {alignment["front_adc"], alignment["rear_adc"]}:
            raise ValueError("灰度通道不能与前后测距通道重复")
        curve = None
        front = rear = None
        needs_alignment = not (args.climb_only or args.measure)
        needs_retreat = not args.measure and config["retreat_cm"] > 0
        if needs_alignment:
            curve = RearAlignmentCurve(alignment.get("rear_alignment_curve"))
        if needs_alignment or needs_retreat:
            front = converter(alignment["front_calibration"], "前测距")
            rear = converter(alignment["rear_calibration"], "后测距")
            if front is None or rear is None:
                raise ValueError("自动摆正或拉开助跑距离需要前后测距标定")

        if not args.hardware:
            gray = simulate(alignment, config, curve, args.climb_only)
        else:
            from uptech import UpTech

            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            up = UpTech()
            with sensor_inputs(up, alignment) as read_range:
                channels = config["gray_channels"]

                def get_gray(adc):
                    return adc[channels[0]], adc[channels[1]]

                def read_gray():
                    return get_gray(up.ADC_Get_All_Channel())

                def read_retreat():
                    adc = up.ADC_Get_All_Channel()
                    return front(adc[alignment["front_adc"]]), rear(adc[alignment["rear_adc"]]), get_gray(adc)

                if args.measure:
                    while True:
                        gray = sample_gray(read_gray, time.monotonic)
                        print(f"ADC{channels[0]}={gray[0]}  ADC{channels[1]}={gray[1]} · {gray_state(gray, config)}",
                              flush=True)
                        time.sleep(0.25)

                # 打开轮控前确认台下，摆正后再检查助跑和冲台的起步条件。
                require_below(read_gray, config)
                read_alignment = None if args.climb_only else sensor_reader(
                    read_range, front, rear, alignment["rear_photo_io"], curve)
                with drive_output(up, alignment) as apply:
                    gray = run(read_gray, read_alignment, apply, alignment, config, curve,
                               read_retreat=read_retreat if needs_retreat else None,
                               log=lambda line: print(line, flush=True))
        print(f"上台灰度复核通过，前灰度 {gray[0]}、后灰度 {gray[1]}，停车指令已发完")
        return 0
    except KeyboardInterrupt:
        print("已中断")
        return 130
    except (OSError, ValueError, KeyError, TypeError, IndexError, RuntimeError, ImportError) as error:
        print(f"上台专项结束 · {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
