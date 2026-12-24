#!/usr/bin/env python3
import argparse
import math
from pathlib import Path
import signal
from statistics import median
import time

import fightcar
from fightcar import align_test as align
from fightcar import climb_after_align as climb
from fightcar import corner_entry as corner
from fightcar.models import WheelCommand


ROOT = Path(__file__).resolve().parent
fightcar.__path__.append(str(ROOT.parent / "fightcar"))
from corner_simple_adc3_wall_observe import CORNER, EDGE, adc_report, camera_panel, adc5_far


TURN_SETTLE_S = .06
# 7 次原始值取中位数，严格大于各自门槛才触发移位。
ADC3_SIDE_THRESHOLD = 34
ADC4_SIDE_THRESHOLD = 355
ADC3_INDEX = corner.NAMES.index("left")
ADC4_INDEX = corner.NAMES.index("right")
# 实车直边抵墙时，车尾到台面有 44～47 cm 的间隙。
REAR_NEAR_CM = 55.
REAR_HYSTERESIS_CM = 4.
REAR_STABLE_BAND_CM = 3.
REAR_SAMPLES = 7
REAR_VOTES = 6
# ADC5 在 11 cm 时为 715，实测抵墙为 791～834。近端越界仅判近，不换算厘米。
ADC5_INDEX = corner.NAMES.index("high")
ADC5_NEAR_ENDPOINT = 715
ADC5_NEAR_MAX = 850
BEYOND_NEAR = "近（超出近端标定）"
UNCONFIRMED = "近距未确认"


class CameraLost(RuntimeError):
    pass


def near(value, limit):
    return corner.finite(value) and value <= limit


def front_status(frames, args):
    """只用 ADC5 判前方远近，停车采样允许一帧跳值。"""
    if len(frames) < 3:
        return UNCONFIRMED
    required = len(frames) - 1
    far = 0
    calibrated = 0
    beyond = 0
    for frame in frames:
        distance = frame.cm["high"]
        if adc5_far(frame.raw[ADC5_INDEX], distance, args.high_near_cm):
            far += 1
        elif near(distance, args.high_near_cm):
            calibrated += 1
        elif distance is None and frame.raw:
            raw = frame.raw[ADC5_INDEX]
            if ADC5_NEAR_ENDPOINT < raw <= ADC5_NEAR_MAX:
                beyond += 1
    if calibrated >= required:
        return "近"
    if calibrated + beyond >= required:
        return BEYOND_NEAR
    if far >= required:
        return "远"
    return UNCONFIRMED


def angle_pulse(error, args):
    """按图像偏差超过容差的部分估算时间，停车后用新画面复测。"""
    extra = max(0., abs(error) - args.angle_tolerance_deg)
    return args.fine_turn_s + extra * args.turn_s_per_deg


def view_status(sight, front, args, control):
    if sight.kind != EDGE:
        return sight.kind
    error = sight.angle - control["target_angle_deg"]
    if front == "远":
        return f"远距普通搜索，单步 {args.turn_pulse_s:g} 秒"
    if front in ("近", BEYOND_NEAR) and abs(error) <= args.angle_tolerance_deg:
        return "围栏已对正"
    action = "搜索" if front == UNCONFIRMED else "修正"
    return f"{action}，预计单步 {angle_pulse(error, args):.3f} 秒"


def rear_route(frames, threshold):
    """侧面任一路超门槛都移位。只有两侧都未触发且车尾稳定近才直接抵墙。"""
    left = median(f.raw[ADC3_INDEX] for f in frames)
    right = median(f.raw[ADC4_INDEX] for f in frames)
    left_near = left > ADC3_SIDE_THRESHOLD
    right_near = right > ADC4_SIDE_THRESHOLD
    sides = f"原始中位数 ADC3={left} ADC4={right}"

    if left_near and not right_near:
        return -1, f"{sides}，ADC3>{ADC3_SIDE_THRESHOLD}，逆时针"
    if right_near and not left_near:
        return 1, f"{sides}，ADC4>{ADC4_SIDE_THRESHOLD}，顺时针"

    if left_near and right_near:
        reason = "两侧都超过门槛"
    else:
        close = [f.cm["rear"] for f in frames
                 if near(f.cm["rear"], threshold - REAR_HYSTERESIS_CM)]
        if len(close) >= REAR_VOTES:
            center = median(close)
            if sum(abs(d - center) <= REAR_STABLE_BAND_CM for d in close) >= REAR_VOTES:
                return 0, f"{sides}，两侧未触发且 ADC6 稳定近，直接前进抵墙"
        reason = "ADC6未稳定判近"

    # 两侧都触发，或仅 ADC6 要求移位时，沿用原来的原始值大小比较。
    direction = (left < right) - (left > right)
    action = {-1: "逆时针", 1: "顺时针", 0: "两侧相等，需复测"}[direction]
    return direction or None, f"{sides}，{reason}，{action}"


def check_deadline(nav):
    if nav.clock() >= nav.deadline:
        raise TimeoutError(f"上台流程超时，当前阶段：{nav.phase}")


def samples(nav, count):
    frames = []
    for _ in range(count):
        cycle = nav.clock()
        nav.sample()
        frames.append(nav.last_frame)
        if len(frames) < count:
            nav.sleep(max(0., align.PERIOD_S - (nav.clock() - cycle)))
    return frames


def wait_view(nav, visual, after):
    """停车时等待一批新画面。正常取帧但画面无证据时允许继续找边。"""
    started = nav.clock()
    camera_deadline = min(nav.deadline, started + 5.)
    online_since = None
    while True:
        check_deadline(nav)
        sight = visual(after)
        now = nav.clock()
        if sight.online:
            if online_since is None:
                online_since = now
            if sight.sampled or now - online_since >= .45:
                return sight
        else:
            online_since = None
        if now >= camera_deadline:
            raise CameraLost(f"{nav.phase}相机画面等待超时，已停车。{sight.reason}")
        nav.sleep(align.PERIOD_S)


def move(nav, wheels, seconds, visual, keep_moving=None, *, full_time=False):
    """以两路轮速发送完成时开始计时，任何提前退出都先停车。"""
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("无效运动时间")
    if seconds == 0:
        nav.stop()
        return
    requested = nav.clock()
    start_by = requested + 1.
    if full_time:
        start_by = min(start_by, nav.deadline - seconds)
    stop_at = None
    try:
        while True:
            cycle = nav.clock()
            check_deadline(nav)
            deadline = start_by if stop_at is None else stop_at
            if cycle >= deadline:
                if stop_at is None:
                    raise TimeoutError(f"{nav.phase}轮速发送超时或流程剩余时间不足")
                return
            sight = visual()
            if not sight.online:
                raise CameraLost(f"{nav.phase}相机失去新画面，已停车。{sight.reason}")
            if keep_moving is not None and not keep_moving(sight):
                return
            if keep_moving is not None:
                sight = visual()
                if not sight.online:
                    raise CameraLost(f"{nav.phase}相机失去新画面，已停车。{sight.reason}")
            if nav.clock() >= deadline:
                continue
            if nav.apply(wheels) and stop_at is None:
                stop_at = nav.clock() + seconds
                if full_time and stop_at > nav.deadline:
                    raise TimeoutError("流程剩余时间不足，停止倒车")
            next_at = min(cycle + align.PERIOD_S, start_by if stop_at is None else stop_at)
            nav.sleep(max(0., next_at - nav.clock()))
    finally:
        nav.stop()


def read_rear_route(nav, args, panel):
    nav.phase = "ADC6 路线判断"
    for _ in range(2):
        frames = samples(nav, REAR_SAMPLES)
        direction, status = rear_route(frames, args.rear_near_cm)
        panel.log(status + " ｜ " + adc_report(frames, nav.cfg, args.high_near_cm))
        if direction is not None:
            return direction
    raise ValueError("ADC3 和 ADC4 连续两组相等，无法选择移位方向，已停车")


def reposition(nav, args, panel, visual, direction):
    def turn(phase, speed, seconds):
        nav.phase = phase
        panel.log(f"{phase}，左轮 {speed:+d}，右轮 {-speed:+d}，{seconds:g} 秒")
        move(nav, WheelCommand(speed, -speed), seconds, visual)

    spin = direction * args.turn_speed
    turn("边角转向", spin, args.side_turn_s)
    nav.phase = "边角前进"
    speed = args.wall_speed
    panel.log(f"边角前进，轮速 {speed}，{args.side_forward_s:g} 秒")
    move(nav, WheelCommand(speed, speed), args.side_forward_s, visual)
    # 先抵消移位时的转向，停车后再用相机修正剩余偏差。
    turn("边角反向回转", -spin, args.side_return_s)


def seek_wall(nav, args, panel, visual, control, *, second=False):
    phase = "第二次找围栏" if second else "第一次找围栏"
    scan_sign = 1 if args.turn == "positive" else -1
    correction_sign = control["turn_sign"] * (-1 if args.flip_vision_turn else 1)
    target = control["target_angle_deg"]
    tolerance = args.angle_tolerance_deg
    nudged = False
    previous_error = None
    worsening = 0
    started_turn = False
    tracking = False
    missed = 0
    nav.stop()
    while True:
        nav.phase = phase
        sight = wait_view(nav, visual, nav.clock() + TURN_SETTLE_S)
        pulse = args.turn_pulse_s
        # 小步只缩短时间，搜索和微调共用转速。
        speed = args.turn_speed
        fine = args.fine_turn_s
        if sight.kind == CORNER and not nudged:
            panel.log(f"{phase}检测到内角，短退后转向寻找单条围栏")
            nav.phase = "内角短退"
            reverse = min(nav.cfg["forward_speed"], args.turn_speed)
            move(nav, WheelCommand(-reverse, -reverse), args.nudge_seconds, visual)
            nudged = True
            previous_error, worsening = None, 0
            tracking = False
            missed = 0
            continue
        elif sight.kind == EDGE:
            frames = samples(nav, 5)
            front = front_status(frames, args)
            error = sight.angle - target
            missed = 0
            if front in ("近", BEYOND_NEAR) and abs(error) <= tolerance:
                panel.log(f"{phase}完成，图像角度 {sight.angle:+.1f}°，ADC5{front} ｜ "
                          + adc_report(frames, nav.cfg, args.high_near_cm))
                return

            if front == "远":
                # 远处边线不参与选向和角度计时。
                tracking = False
                previous_error, worsening = None, 0
                pulse = args.turn_pulse_s
                action = "远距普通搜索"
            else:
                # 每轮只在首次转动前选方向。漏检、角点短退和重连都不重新选向。
                tracking = True
                direction = correction_sign * (1 if error > 0 else -1)
                if not started_turn and abs(error) > tolerance:
                    scan_sign = direction
                    panel.log(f"{phase} 按偏差 {error:+.1f}° 选定转向 {scan_sign:+d}")
                pulse = angle_pulse(error, args)
                if direction != scan_sign and abs(error) > tolerance:
                    # 可能跨过了台面边缘。即使 ADC5 短暂判近也不能据此结束找墙。
                    pulse = fine
                    previous_error, worsening = None, 0
                    action = "偏差变号，沿原方向继续搜索"
                elif front == UNCONFIRMED:
                    previous_error, worsening = None, 0
                    action = "搜索"
                else:
                    if previous_error is not None and abs(error) > abs(previous_error) + 2:
                        worsening += 1
                        if worsening >= 2:
                            raise ValueError(f"{phase}视觉修正后偏差连续增大，请核对相机画面和转向符号")
                    else:
                        worsening = 0
                    previous_error = error
                    action = "修正"
            panel.log(f"{phase} 偏差 {error:+.1f}°，{action} {speed * scan_sign:+d}，"
                      f"{pulse:.3f} 秒，ADC5{front} ｜ " + adc_report(frames, nav.cfg, args.high_near_cm))
        else:
            previous_error, worsening = None, 0
            # 转后偶尔漏检，先停车再取一批，避免紧接着盲转一个大步。
            missed += 1
            if tracking and missed == 1:
                continue
            if tracking:
                pulse = fine
            if missed >= 3:
                tracking = False
            panel.log(f"{phase} {sight.reason or sight.kind}，搜索 {speed * scan_sign:+d}，{pulse:.3f} 秒")
        speed *= scan_sign
        if not started_turn:
            panel.log(f"{phase} 本轮固定旋转方向 {speed:+d}")
            started_turn = True
        nav.phase = phase
        try:
            move(nav, WheelCommand(speed, -speed), pulse, visual)
        except CameraLost as error:
            # 短转可在恢复后重新看图。直线运动的相机故障会结束流程。
            panel.log(str(error))
            previous_error, worsening = None, 0


def drive_to_wall(nav, args, panel, visual, control):
    nav.phase = "低速贴围栏"
    target = control["target_angle_deg"]
    adjust_limit = max(8., args.angle_tolerance_deg * 2)

    def approach(sight):
        if sight.kind == CORNER or (sight.kind == EDGE and abs(sight.angle - target) > adjust_limit):
            raise ValueError("靠墙时围栏方向发生变化，已停车")
        return True

    panel.log(f"准备前进抵墙，左右轮目标 {args.wall_speed}，持续 {args.wall_seconds:g} 秒")
    move(nav, WheelCommand(args.wall_speed, args.wall_speed), args.wall_seconds, visual, approach)
    panel.log("前进计时结束，已发送停车指令")
    nav.sleep(climb.TURNAROUND_SETTLE_S)


def run(args, cfg, alignment, ascent, read, apply, panel, visual, control, *, wall_climb_only=False):
    sign = climb.straight_command_sign(alignment, ascent)

    def nav_apply(wheels):
        return apply(WheelCommand(sign * wheels.left, sign * wheels.right))

    nav = corner.Navigator(cfg, ascent, read, nav_apply, log=lambda *_: None)
    nav.deadline = nav.clock() + cfg["timeout_s"]
    threshold = cfg["climb_front_adc_threshold"]
    try:
        while True:
            if wall_climb_only:
                nav.stop()
                wait_view(nav, visual, nav.clock())
            else:
                seek_wall(nav, args, panel, visual, control)
                direction = read_rear_route(nav, args, panel)
                if direction:
                    reposition(nav, args, panel, visual, direction)
                    panel.log("边角移位结束，重新找围栏")
                    seek_wall(nav, args, panel, visual, control, second=True)

            drive_to_wall(nav, args, panel, visual, control)
            nav.phase = "倒车上台"
            panel.log(f"开始倒车上台，控制值 {args.climb_speed}，持续 {args.climb_seconds:g} 秒")
            move(nav, WheelCommand(-args.climb_speed, -args.climb_speed), args.climb_seconds,
                 visual, full_time=True)

            # move 已发完两轮零速。用同一次 ADC 采样的三路原始值复核。
            nav.phase = "冲台后前测距复核"
            check_deadline(nav)
            raw = read().raw
            front = {cfg["adc"][name]: raw[corner.NAMES.index(name)]
                     for name in ("low_left", "low_right", "high")}
            readings = " ".join(f"ADC{channel}={value}" for channel, value in front.items())
            panel.log(f"定时倒车结束，已停车 · 前测距 {readings} · 阈值 {threshold}")
            if not all(value > threshold for value in front.values()):
                return
            panel.log("冲台未成功 · 前测距三路均高于阈值 · 重新执行完整自动上台")
            wall_climb_only = False
    finally:
        nav.stop()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="摄像头对正围栏，低速靠墙后倒车上台")
    parser.add_argument("--hardware", action="store_true", help="执行上台，默认仅观察")
    parser.add_argument("--port", type=int, default=8082, help="本机观察网页端口")
    parser.add_argument("--camera", help="覆盖摄像头编号或设备路径")
    parser.add_argument("--target-angle-deg", type=float, help="车头正对时的图像参考角度")
    parser.add_argument("--angle-tolerance-deg", type=float, default=2.,
                        help="视觉对正角度容差，默认 2°")
    parser.add_argument("--flip-vision-turn", action="store_true", help="反转视觉修正方向")
    parser.add_argument("--nudge-seconds", type=float, default=.30,
                        help="识别到内角后的短退时间，默认 0.3 秒")
    parser.add_argument("--high-near-cm", "--front-near-cm", type=float, default=53.5,
                        help="ADC5 近距上限，默认 %(default)g cm，按当前标定约为原始值 134")
    parser.add_argument("--rear-near-cm", type=float, default=REAR_NEAR_CM,
                        help="ADC6 近距基准，默认 %(default)g cm，减去 4 cm 后判近")
    parser.add_argument("--turn-speed", type=int, default=400,
                        help="搜索和微调共用的自转控制值，默认 400")
    parser.add_argument("--turn-pulse-s", type=float, default=.5,
                        help="单次搜索时间，默认 %(default)g 秒")
    parser.add_argument("--fine-turn-s", type=float, default=.05,
                        help="单次微调时间，默认 %(default)g 秒")
    parser.add_argument("--turn-s-per-deg", type=float, default=.060,
                        help="每超出容差 1 度增加的秒数，默认 %(default)g")
    parser.add_argument("--side-turn-s", type=float, default=.8,
                        help="边角首次转向时间，默认 %(default)g 秒")
    parser.add_argument("--side-return-s", type=float, default=.5,
                        help="边角反向回转时间，默认 %(default)g 秒")
    parser.add_argument("--side-forward-s", type=float, default=.8,
                        help="边角移位前进时间，默认 %(default)g 秒")
    parser.add_argument("--wall-speed", type=int, default=700,
                        help="靠墙前进控制值，默认 700")
    parser.add_argument("--wall-seconds", type=float, default=.5,
                        help="单次靠墙前进时间，默认 %(default)g 秒")
    parser.add_argument("--climb-speed", type=int, default=1000,
                        help="倒车上台控制值，默认 1000")
    parser.add_argument("--climb-seconds", "--climb-timeout-s", type=float, default=1.56,
                        help="倒车上台持续时间，默认 %(default)g 秒")
    parser.add_argument("--turn", choices=("positive", "negative"), default="negative",
                        help="没有明确边线时的搜索旋转方向，默认 negative")
    args = parser.parse_args(argv)
    bounds = (
        ("port", 1, 65535), ("target_angle_deg", -30, 30), ("angle_tolerance_deg", .5, 10),
        ("high_near_cm", 1, 200), ("rear_near_cm", 5, 200),
    )
    try:
        for name, lo, hi in bounds:
            value = getattr(args, name)
            if value is not None:
                align.number(value, "--" + name.replace("_", "-"), lo, hi)
    except ValueError as error:
        parser.error(str(error))

    # 不对运动参数设置试车区间。方向由程序决定，轮速沿用驱动层的校验。
    from fightcar.control.safety import validate_command
    from fightcar.models import Command
    for name, value in vars(args).items():
        option = "--" + name.replace("_", "-")
        if name.endswith("_speed"):
            if value < 0:
                parser.error(f"{option} 请填写速度大小，方向由程序决定")
            try:
                validate_command(Command(wheels=WheelCommand(value, value)))
            except ValueError as error:
                parser.error(f"{option} {error}")
        elif name.endswith(("_seconds", "_s")) or name == "turn_s_per_deg":
            if not math.isfinite(value) or value < 0:
                parser.error(f"{option} 时间须为有限非负数")

    return args


def load_entry_config():
    config_dir = ROOT / "config"
    alignment = align.load(config_dir / "align_test.json")
    ascent = climb.load(config_dir / "climb_after_align.json")
    cfg = corner.load(config_dir / "corner_entry.json", alignment, ascent)
    corner.require_distance_origins(cfg, alignment)
    if tuple(cfg["adc"][name] for name in ("left", "right", "high", "rear")) != (3, 4, 5, 6):
        raise ValueError("请核对上台配置，左、右、前高、车尾应为 ADC3、4、5、6")
    threshold = cfg.setdefault("climb_front_adc_threshold", 300)
    if type(threshold) is not int or not 0 <= threshold <= 65535:
        raise ValueError("climb_front_adc_threshold 须为 0～65535 的整数")
    return cfg, alignment, ascent


def main():
    args = parse_args()
    cfg, alignment, ascent = load_entry_config()
    from uptech import UpTech

    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), align.interrupt)
    up = UpTech()
    with align.sensor_inputs(up, alignment), camera_panel(
            ROOT.parent, args.port, args.camera, args.target_angle_deg) as (panel, visual, control):
        read = corner.range_reader(up, cfg, alignment, ascent)
        panel.log(f"围栏识别 v19（ADC5近距 {args.high_near_cm:g}cm，轮速 {args.turn_speed}，搜索 {args.turn_pulse_s:g}s，微调 {args.fine_turn_s:g}s，每度 {args.turn_s_per_deg:g}s） 本机预览 http://127.0.0.1:{args.port} ，Ctrl+C 退出")
        if not args.hardware:
            nav = corner.Navigator(cfg, ascent, read, None, log=lambda *_: None)
            nav.deadline = math.inf
            while True:
                time.sleep(.45)
                frames = samples(nav, REAR_SAMPLES)
                sight = visual()
                angle = f" {sight.angle:+.1f}°" if sight.angle is not None else ""
                # 预览和实车都用最近 5 次前向采样。后方仍用 7 次。
                front = front_status(frames[-5:], args)
                status = view_status(sight, front, args, control)
                _, rear = rear_route(frames, args.rear_near_cm)
                panel.log(f"{status}{angle} ｜ {sight.reason} ｜ ADC5{front}，{rear} ｜ "
                          + adc_report(frames, cfg, args.high_near_cm))

        input("按回车开始实车测试，Ctrl+C 退出：")
        with align.drive_output(up, alignment) as apply:
            run(args, cfg, alignment, ascent, read, apply, panel, visual, control)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n试车已退出。")
    except (OSError, RuntimeError, ValueError, KeyError, ImportError) as error:
        raise SystemExit(f"测试结束：{error}")
