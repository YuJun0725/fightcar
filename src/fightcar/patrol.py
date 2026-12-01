"""台上巡逻专项：直行，检测到前方触边后短倒车、转向，再继续直行。"""

import argparse
import json
import math
from pathlib import Path
import signal
import time

from fightcar.control.drive import drive_output
from fightcar.edge_stop import (
    PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, gray_inputs, interrupt,
    load as load_edge_config, photo_edge, photo_input, sample_pair, stop_and_drain,
)
from fightcar.models import WheelCommand


STOP_SETTLE_S = 0.12


def load_config(path, edge, *, backoff_override=None, turn_override=None):
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    cfg.setdefault("backoff_speed", 180)
    cfg.setdefault("backoff_s", 0.3)
    if backoff_override is not None:
        cfg["backoff_s"] = backoff_override
    if turn_override is not None:
        cfg["turn_s"] = turn_override
    for key, low, high in (
        ("front_edge_threshold", edge["edge_threshold"] + 1, 65534),
        ("front_arm_threshold", 1, 65535),
        ("backoff_speed", 1, 512),
        ("turn_speed", 1, 512),
    ):
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError(f"{key} 须为 {low}～{high} 的整数")
    if cfg["front_arm_threshold"] <= cfg["front_edge_threshold"]:
        raise ValueError("巡逻起步灰度阈值须高于深色台边阈值")
    for key, upper in (("backoff_s", 2), ("turn_s", 4)):
        duration = cfg[key]
        if type(duration) not in (int, float) or not math.isfinite(duration) or not 0.1 <= duration <= upper:
            raise ValueError(f"{key} 须在 0.1～{upper} 秒之间")
    return cfg


def run_patrol(cfg, edge, read_gray, read_photo, apply, *, read_front_photo=None,
               clock=time.monotonic, sleep=time.sleep, log=print, turn_limit=None):
    """每轮先读传感器，再发送当期命令。倒车和转动从两路指令发完开始计时。"""
    speed, backoff_speed, turn_speed = edge["speed"], cfg["backoff_speed"], cfg["turn_speed"]
    rear_photo = edge["rear_photo"]
    front_photo = edge["front_photo"] if read_front_photo is not None else None
    hard_edge = edge["edge_threshold"]
    front_edge, front_arm = cfg["front_edge_threshold"], cfg["front_arm_threshold"]
    if front_photo is not None:
        front_arm = edge["arm_threshold"]
    commands = {"clear": STOP, "straight": WheelCommand(speed, speed), "brake": STOP,
                "backoff": WheelCommand(-backoff_speed, -backoff_speed), "backoff_stop": STOP,
                "turn": WheelCommand(turn_speed, -turn_speed), "turn_stop": STOP}
    labels = {"clear": "停车确认台面", "straight": "直行巡逻",
              "brake": "检测到前方触边，停车",
              "backoff": "短距离倒车", "backoff_stop": "倒车后停车",
              "turn": "原地逆时针转向，暂停后方触边检测", "turn_stop": "转向后停车"}
    phase, entered, applied_at = "clear", clock(), None
    clear_since, last_logged = None, None
    turns = 0
    try:
        while True:
            cycle = clock()
            check_rear = phase not in ("turn", "turn_stop")
            front, rear = sample_pair(read_gray, clock, "灰度 ADC", 65535)
            if front <= hard_edge or (check_rear and rear <= hard_edge):
                return f"灰度低于安全范围（前 {front}，后 {rear}，阈值 {hard_edge}）"
            if check_rear:
                reason = photo_edge(read_photo, rear_photo, clock, "后")
                if reason is not None:
                    return reason

            front_reason = photo_edge(read_front_photo, front_photo, clock, "前") if front_photo else None
            if front_reason and phase in ("clear", "turn", "turn_stop"):
                return front_reason

            now = clock()
            elapsed = 0 if applied_at is None else now - applied_at
            next_phase = phase
            front_triggered = bool(front_reason) if front_photo is not None else front <= front_edge
            if phase == "straight" and front_triggered:
                next_phase = "brake"
            elif phase == "brake" and elapsed >= STOP_SETTLE_S:
                next_phase = "backoff"
            elif phase == "backoff" and elapsed >= cfg["backoff_s"]:
                next_phase = "backoff_stop"
            elif phase == "backoff_stop" and elapsed >= STOP_SETTLE_S:
                if front_reason:
                    return f"倒车后仍靠近台边 · {front_reason}"
                if front < front_arm:
                    return f"倒车后仍靠近台边（前 ADC{edge['front_adc']}={front}），结束巡逻"
                next_phase = "turn"
            elif phase == "turn" and elapsed >= cfg["turn_s"]:
                turns += 1
                next_phase = "turn_stop"
            elif phase == "turn_stop" and elapsed >= STOP_SETTLE_S:
                next_phase = "clear"
            elif phase == "clear":
                if applied_at is not None and front >= front_arm and rear >= edge["arm_threshold"]:
                    if clear_since is None:
                        clear_since = now
                    elif now - clear_since >= edge["arm_confirm_s"]:
                        if turn_limit is not None and turns >= turn_limit:
                            return None
                        next_phase = "straight"
                else:
                    clear_since = None
                if next_phase == "clear" and now - entered >= STOP_TIMEOUT_S + edge["arm_confirm_s"]:
                    return f"台面灰度未稳定达标（前 {front}，后 {rear}），结束巡逻"

            if next_phase != phase:
                phase, entered, applied_at = next_phase, now, None
                clear_since = None
            if apply(commands[phase]):
                if applied_at is None:
                    applied_at = clock()
            elif applied_at is None and clock() - entered >= STOP_TIMEOUT_S:
                return f"{labels[phase]}时，两路轮控指令未在时限内发完"
            if phase != last_logged:
                log(f"{labels[phase]} · 前 ADC{edge['front_adc']}={front}，后 ADC{edge['rear_adc']}={rear}")
                if phase == "brake" and front_reason:
                    log(front_reason)
                last_logged = phase
            sleep(max(0, PERIOD_S - (clock() - cycle)))
    except SensorReadError as error:
        return str(error)
    finally:
        stop_and_drain(apply, clock, sleep)


def simulate(cfg, edge):
    now, changed_at, command, dark = 0.0, 0.0, STOP, False
    safe_photo = 1 - edge["rear_photo"]["active_level"]
    front_photo = edge.get("front_photo")

    def apply(wheels):
        nonlocal command, changed_at
        if wheels != command:
            command, changed_at = wheels, now
        return True

    def read_gray():
        nonlocal dark
        if command.left > 0 and command.right > 0 and now - changed_at >= 0.4:
            dark = True
        if command.left < 0 and command.right < 0 and now - changed_at >= 0.8 * cfg["backoff_s"]:
            dark = False
        front = cfg["front_edge_threshold"] if dark and not front_photo else cfg["front_arm_threshold"]
        return front, edge["arm_threshold"]

    def read_front_photo():
        active = front_photo["active_level"]
        return (active if dark else 1 - active), 1 - active

    def advance(delay):
        nonlocal now
        now += delay

    return run_patrol(cfg, edge, read_gray, lambda: (safe_photo, safe_photo), apply,
                      read_front_photo=read_front_photo if front_photo else None,
                      clock=lambda: now, sleep=advance, turn_limit=3)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/patrol.json"))
    parser.add_argument("--edge-config", type=Path, default=Path("config/edge_stop.json"))
    parser.add_argument("--speed", type=int, help="本次直行的驱动控制值")
    parser.add_argument("--backoff-s", type=float, help="本次每次触边倒车的时长，单位秒")
    parser.add_argument("--turn-s", type=float, help="本次每次原地转动的时长，单位秒")
    parser.add_argument("--hardware", action="store_true", help="控制实车；默认模拟三次触边")
    args = parser.parse_args(argv)
    try:
        edge = load_edge_config(args.edge_config, speed_override=args.speed, backward=True)
        cfg = load_config(args.config, edge, backoff_override=args.backoff_s, turn_override=args.turn_s)
        print(f"直行控制值 {edge['speed']}，倒车 {cfg['backoff_speed']} × {cfg['backoff_s']:g} 秒，"
              f"转向 {cfg['turn_speed']} × {cfg['turn_s']:g} 秒")
        if args.hardware:
            from uptech import UpTech
            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            up = UpTech()
            with gray_inputs(up, edge) as read_gray:
                read_photo = photo_input(up, edge["rear_photo"])
                front_photo = edge.get("front_photo")
                read_front_photo = photo_input(up, front_photo) if front_photo else None
                with drive_output(up, edge) as apply:
                    reason = run_patrol(cfg, edge, read_gray, read_photo, apply,
                                        read_front_photo=read_front_photo,
                                        log=lambda line: print(line, flush=True))
        else:
            print("模拟输入")
            reason = simulate(cfg, edge)
        if reason is not None:
            print(f"停车指令已发完 · {reason}")
            return 1
        print("模拟完成三轮 · 停车指令已发完")
        return 0
    except KeyboardInterrupt:
        print("已退出巡逻")
        return 130
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError) as error:
        print(f"巡逻结束 · {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
