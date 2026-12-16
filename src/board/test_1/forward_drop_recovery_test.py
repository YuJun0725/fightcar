"""从台上持续直行，确认掉台后停车，再尝试一次角位登台。"""

import argparse
import json
import logging
from pathlib import Path
import signal
import subprocess
import sys
import time

from drop_detection_and_recovery import PlatformState, SAMPLE_INTERVAL_S, sensor_input


def forward_until_drop(up, config):
    from fightcar.control.drive import drive_output
    from fightcar.edge_stop import MAX_SAMPLE_S, PERIOD_S, SensorReadError
    from fightcar.follow_log import MotorTrace
    from fightcar.launch_test import uart_counters
    from fightcar.models import WheelCommand

    state = PlatformState()
    speed = config["speed"]
    wheels = WheelCommand(speed, speed)
    logger = logging.Logger(__name__, logging.INFO)
    logger.addHandler(logging.StreamHandler(sys.stdout))
    motor_trace = MotorTrace(up, config["drive"], logger)

    uart_before = None
    try:
        with sensor_input(up) as read, drive_output(motor_trace, config) as apply:
            apply_with_trace = motor_trace.wrap_apply(apply)
            uart_before = uart_counters()
            next_sample = time.monotonic()
            print(f"从台上直行 · 控制值 {speed} · 确认掉台后停车并尝试登台 · Ctrl+C 退出", flush=True)
            while True:
                now = time.monotonic()
                if now >= next_sample:
                    adc7, adc8, rear, front = read()
                    sampled_at = time.monotonic()
                    if sampled_at - now > MAX_SAMPLE_S:
                        raise SensorReadError("掉台传感器采样超时")
                    if any(type(value) is not int or not 0 <= value <= 65535 for value in (adc7, adc8)):
                        raise SensorReadError(f"灰度读数无效 · ADC7={adc7} ADC8={adc8}")
                    dropped = state.update(sampled_at, adc7, adc8, rear, front)
                    print(f"ADC7={adc7} ADC8={adc8} · 后 IO4/6={rear} 前 IO1/2={front}", flush=True)
                    if dropped:
                        # drive_output 先发完零速并关闭串口，随后 sensor_input 关闭 ADC/IO。
                        return state.drop_reason
                    next_sample = max(now + SAMPLE_INTERVAL_S, sampled_at)
                apply_with_trace(wheels)
                time.sleep(max(0.0, min(PERIOD_S, next_sample - time.monotonic())))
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
    args = parser.parse_args()
    root = args.project_dir.resolve()

    try:
        sys.path.insert(0, str(root))
        from board.motor_control import stop
        from fightcar.edge_stop import interrupt, load as load_drive_config
        from fightcar.match_run import load_config, run_process

        match_path = root / "config/match_run.json"
        push_path = root / "config/push_test.json"
        match = load_config(match_path)
        entry_dir = (root / match["entry_dir"]).resolve()
        entry = entry_dir / "entry_for_match.py"
        for path in (entry, entry_dir / "corner_simple_copy.py", push_path):
            if not path.is_file():
                raise FileNotFoundError(f"缺少登台所需文件 {path}")
        entry_drive = json.loads((entry_dir / "config/align_test.json").read_text(encoding="utf-8-sig"))["drive"]
        entry_ids = (entry_drive["left_id"], entry_drive["right_id"])
        config = load_drive_config(root / "config/edge_stop.json", speed_override=args.speed)
        config["drive"]["reverse"] = False  # 沿用触边检测程序验证过的前进方向。

        from uptech import UpTech

        up = UpTech()

        def stop_after_abort():
            up.CDS_Open()
            try:
                stop(up, entry_ids)
            finally:
                up.CDS_Close()

        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupt)

        reason = forward_until_drop(up, config)
        print(f"确认掉台 · {reason} · 零速指令已发完，开始角位登台", flush=True)
        command = [sys.executable, "-u", str(entry), "--config", str(match_path), "--push-config", str(push_path)]
        result = run_process(command, entry_dir, match["entry_timeout_s"], stop_after_abort)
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
