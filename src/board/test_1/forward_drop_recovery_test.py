"""从台上持续直行，确认掉台后停车，再执行一次 v19 重登。"""

import argparse
import logging
from pathlib import Path
import signal
import subprocess
import sys


def forward_until_drop(up, config):
    from board.drop_detection_and_recovery import PlatformState, sensor_input, wait_for_drop
    from fightcar.control.drive import drive_output
    from fightcar.follow_log import MotorTrace
    from fightcar.launch_test import uart_counters
    from fightcar.models import WheelCommand

    state = PlatformState()
    speed = config["speed"]
    wheels = WheelCommand(speed, speed)
    logger = logging.Logger(__name__, logging.INFO)
    logger.addHandler(logging.StreamHandler(sys.stdout))
    motor_trace = MotorTrace(up, config["drive"], logger)

    def report(adc7, adc8, rear, front):
        print(f"ADC7={adc7} ADC8={adc8} · 后 IO4/6={rear} 前 IO1/2={front}", flush=True)

    uart_before = None
    try:
        with sensor_input(up) as read, drive_output(motor_trace, config) as apply:
            apply_with_trace = motor_trace.wrap_apply(apply)
            uart_before = uart_counters()
            print(f"从台上直行 · 控制值 {speed} · 确认掉台后停车并执行 v19 重登 · Ctrl+C 退出", flush=True)
            # 返回前 drive_output 先发零速并关闭串口，随后关闭 ADC/IO。
            return wait_for_drop(read, state, report, drive_tick=lambda: apply_with_trace(wheels))
    finally:
        if uart_before is not None:
            uart_after = uart_counters()
            if uart_after is not None:
                print(f"ttyS0 直行及停车 · 发送 {uart_after[0] - uart_before[0]:+d} 字节"
                      f" · 接收 {uart_after[1] - uart_before[1]:+d} 字节", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-dir", type=Path, default=Path("/home/bcsh/hsy/ceshi"))
    parser.add_argument("--speed", type=int, default=450, help="直行控制值，默认 %(default)s")
    parser.add_argument("--vision-port", type=int, default=8080, help="v19 使用的相机预览端口，默认 %(default)s")
    args = parser.parse_args()
    if not 1 <= args.vision_port <= 65535:
        parser.error("视觉端口须为 1～65535")
    root = args.project_dir.resolve()
    source_root = root / "src" if (root / "src/fightcar").is_dir() else root

    try:
        sys.path.insert(0, str(source_root))
        from fightcar.edge_stop import interrupt, load as load_drive_config
        from fightcar.match_run import load_config, prepare_v19_entry
        from uptech import UpTech

        match_path = root / "config/match_run.json"
        push_path = root / "config/push_test.json"
        match = load_config(match_path)
        enter = prepare_v19_entry(source_root, match_path, push_path, match, args.vision_port)
        config = load_drive_config(root / "config/edge_stop.json", speed_override=args.speed)
        config["drive"]["reverse"] = False  # 沿用触边检测程序验证过的前进方向。

        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupt)

        reason = forward_until_drop(UpTech(), config)
        print(f"确认掉台 · {reason} · 零速指令已发完，开始 v19 重登", flush=True)
        result = enter(full_route=True)
        if result == 0:
            print("角位登台完成且后光电检查通过 · 本次试验结束", flush=True)
            return 0
        print(f"角位登台未成功（退出码 {result}）", flush=True)
        return 1
    except KeyboardInterrupt:
        print("\n已停止试验", flush=True)
        return 130
    except (OSError, RuntimeError, ValueError, KeyError, ImportError, subprocess.TimeoutExpired) as error:
        print(f"直行掉台试验结束 · {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
