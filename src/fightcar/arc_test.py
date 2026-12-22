"""手动输入有符号偏角，使用比赛靠近阶段的差速走一段弧线。"""

import argparse
from contextlib import nullcontext
import math
from pathlib import Path
import signal
import time

from board.motor_control import motor_commands
from fightcar import approach_test as approach
from fightcar.control.drive import drive_output
from fightcar.edge_stop import PERIOD_S, STOP_TIMEOUT_S, interrupt, load, stop_and_drain


def run_arc(wheels, seconds, apply, *, clock=time.monotonic, sleep=time.sleep):
    """两路轮速发完后开始计时，到时发送零速。"""
    deadline = clock() + STOP_TIMEOUT_S
    started = False
    try:
        while clock() < deadline:
            ready = apply(wheels)
            if ready and not started:
                started = True
                deadline = clock() + seconds
            sleep(max(0.0, min(PERIOD_S, deadline - clock())))
        if not started:
            raise TimeoutError("两路轮速指令未在时限内发完")
    finally:
        stop_and_drain(apply, clock, sleep)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true", help="在平地驱动实车，默认模拟显示指令")
    parser.add_argument("--speed", type=int, help="基础前进控制值，默认使用靠近配置")
    parser.add_argument("--seconds", type=float, default=1.0, help="每段运行秒数，默认 %(default)g")
    parser.add_argument("--approach-config", type=Path, default=Path("config/approach_test.json"))
    parser.add_argument("--edge-config", type=Path, default=Path("config/edge_stop.json"),
                        help="读取比赛使用的底盘映射")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds 须为大于 0 的有限数值")

    try:
        motion = approach.load_config(args.approach_config, speed_override=args.speed)
        motion["steer_in_steps"] = True  # 与比赛推块的差速档位一致。
        config = load(args.edge_config)
        drive = config["drive"]
        ids = drive["left_id"], drive["right_id"]
        output = nullcontext()
        if args.hardware:
            from uptech import UpTech

            for signum in (signal.SIGHUP, signal.SIGTERM):
                signal.signal(signum, interrupt)
            output = drive_output(UpTech(), config)

        mode = "平地实车测试" if args.hardware else "模拟显示"
        print(f"{mode} · 基础控制值 {motion['forward_speed']} · 每段 {args.seconds:g} 秒", flush=True)
        with output as apply:
            while True:
                try:
                    text = input("输入偏角（度），q 退出 > ").strip()
                except EOFError:
                    return 0
                if text.lower() == "q":
                    return 0
                try:
                    angle = float(text)
                except ValueError:
                    angle = math.nan
                if not math.isfinite(angle):
                    print("请输入有限的角度数值，例如 +10 或 -10。", flush=True)
                    continue

                _, wheels = approach.steer_forward(angle, motion)
                commands = motor_commands(ids, (wheels.left, wheels.right), drive["reverse"])
                targets = " / ".join(f"ID{motor_id} {value:+d}" for motor_id, value in commands)
                print(f"偏角 {angle:+g}° · 轮速请求 左{wheels.left:+d} 右{wheels.right:+d}"
                      f" · 驱动器 {targets}", flush=True)
                if apply is not None:
                    run_arc(wheels, args.seconds, apply)
                    print("停车指令已发完", flush=True)
    except KeyboardInterrupt:
        print("\n已退出", flush=True)
        return 130
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, ImportError) as error:
        print(f"差速弧线调试结束 · {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
