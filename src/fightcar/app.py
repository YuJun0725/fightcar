"""程序入口：默认演示，--hardware 才打开真实总线。Python 3.8+。"""

import argparse
import logging
from pathlib import Path
import signal
import sys
import time

from fightcar.behaviors.climb import ClimbBehavior
from fightcar.config import load_config
from fightcar.control.safety import validate_command, validate_snapshot
from fightcar.perception.platform import PlatformPerception

LOG = logging.getLogger("fightcar")


def run(config, hardware, clock=time.monotonic, sleep=time.sleep):
    """唯一主循环及指令出口；clock/sleep 可注入以离线测试。"""
    behavior = None
    result = 1
    try:
        hardware.open()
        started = clock()
        behavior = ClimbBehavior(config, started)
        perception = PlatformPerception(config)
        LOG.info("distance_filter=%s", perception.distance_filter.options)
        previous_state, last_telemetry = None, float("-inf")
        while True:
            cycle = clock()
            if cycle - started >= config["runtime"]["max_run_s"]:
                raise TimeoutError("任务总时长超限")
            if hasattr(hardware, "set_state"):
                hardware.set_state(behavior.state, cycle)
            snapshot = hardware.read()
            now = clock()
            validate_snapshot(snapshot, now, config)
            if now - started >= config["runtime"]["max_run_s"]:
                raise TimeoutError("采集期间任务总时长超限")
            observation = perception.observe(snapshot)
            command = behavior.tick(observation, now)
            validate_command(command)
            outputs_ready = hardware.apply(command)
            if outputs_ready:
                behavior.mark_applied(clock())
            if behavior.state != previous_state:
                LOG.info("state=%s direction=%s reason=%s", behavior.state,
                         behavior.direction, behavior.reason)
                previous_state = behavior.state
            if now - last_telemetry >= config["runtime"]["telemetry_s"]:
                distance_raw = tuple(snapshot.adc[ch] for ch in config["sensors"]["distance_channels"])
                LOG.info("sensors adc=%s io=%s distance_raw=%s distance_used=%s "
                         "platform=%s candidates=%s walls=%s "
                         "aligned=%s wheels=(%s,%s) outputs_ready=%s", snapshot.adc, snapshot.io,
                         distance_raw, observation.distance_adc,
                         observation.platform, observation.candidates, observation.walls,
                         observation.aligned, command.wheels.left, command.wheels.right, outputs_ready)
                last_telemetry = now
            if behavior.done and outputs_ready:
                result = 0 if behavior.state == "complete" else 1
                break
            sleep(max(0.0, config["runtime"]["period_s"] - (clock() - cycle)))
    except KeyboardInterrupt:
        LOG.warning("收到退出信号，停车并关闭硬件")
        result = 130
    except Exception as error:
        if behavior is not None:
            behavior.fail(str(error), clock())
        LOG.error("任务停止：%s", error)
        result = 1
    finally:
        try:
            hardware.close()  # close 必须先逐路尝试停车；失败仍关闭总线
        except Exception as error:
            LOG.error("退出清理失败：%s", error)
            result = 1
    return result


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if '--sim3d' in argv:
        if '--hardware' in argv or '--simulate' in argv:
            raise SystemExit('--sim3d 不能与 --hardware/--simulate 同时使用')
        argv.remove('--sim3d')
        try:
            from simulation.__main__ import main as simulation_main
        except ImportError as error:
            raise SystemExit('3D 仿真仅在电脑完整项目中运行；请使用启动3D仿真.cmd') from error
        return simulation_main(argv)
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--simulate", action="store_true", help="脚本化流程演示（默认）")
    mode.add_argument("--hardware", action="store_true", help="实际采集并驱动轮电机和支撑爪")
    mode.add_argument("--sim3d", action="store_true", help="电脑端3D运动学仿真；--sim3d --help 查看选项")
    parser.add_argument("--config", type=Path, help="机器人配置；默认定位项目 config/robot.json")
    parser.add_argument("--task", choices=("climb", "approach", "follow", "push", "mission"), default="climb",
                        help="climb登台；approach靠近；follow持续跟随；push推行；mission从登台开始组合")
    parser.add_argument("--vision-config", type=Path, help="靠近任务的视觉配置，默认config/vision.json")
    parser.add_argument("--approach-scenario", choices=("found", "lost", "edge", "photo-edge", "no-target"),
                        default="found", help="靠近任务模拟场景")
    parser.add_argument("--scenario", choices=("front", "rear", "left", "right", "corner",
                                               "blocked", "failed-climb"), default="left",
                        help="仅模拟：初始方向或故障场景，默认 left")
    parser.add_argument("--log-file", type=Path, help="同时将状态和原始采样日志写入文件")
    args = parser.parse_args(argv)
    source = None
    try:
        config = load_config(args.config)
        if args.task == 'push':
            from fightcar.config import push_config, validate_config
            config['push_block'] = dict(push_config(config), enabled=True)
            validate_config(config)
        if args.task in ("approach", "follow", "push", "mission") and args.hardware:
            from fightcar.approach import camera_source
            source = camera_source(config, args.vision_config)
    except (OSError, ValueError, ImportError, RuntimeError) as error:
        parser.error(str(error))
    handlers = [logging.StreamHandler()]
    if args.log_file:
        args.log_file.parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(str(args.log_file), encoding="utf-8"))
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=handlers)
    if args.hardware:
        from fightcar.hardware.uptech_adapter import UpTechHardware
        hardware = UpTechHardware(config)
        LOG.info("真实硬件模式；使用配置 %s", args.config or "config/robot.json")
    else:
        from fightcar.hardware.simulated import SimulatedHardware
        hardware = SimulatedHardware(config, scenario=args.scenario)
        LOG.info("模拟场景 %s：脚本演示状态转换，不代表实车登台验证", args.scenario)
    if args.task in ("approach", "follow", "push", "mission"):
        from fightcar.approach import SimulatedPositions, run as run_approach
        if not args.hardware:
            from fightcar.config import approach_config
            config["approach_block"] = approach_config(config)
            if not config["approach_block"]["target_ids"]:
                config["approach_block"]["target_ids"] = ["block:demo"]
            hardware.on_platform = args.task in ('approach', 'follow', 'push')
            source = SimulatedPositions(config, hardware, args.approach_scenario, follow=args.task == 'follow')
        LOG.info("视觉任务：灰度确认在台上后启动；距离是相机到方块中心的水平前方距离")
    signals = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, "SIGHUP"):
        signals.append(signal.SIGHUP)
    previous = {sig: signal.signal(sig, _interrupt) for sig in signals}
    try:
        if args.task in ('mission', 'push'):
            from fightcar.mission import run as run_mission
            return run_mission(config, hardware, source, start_on_platform=args.task == 'push')
        if args.task == "approach":
            return run_approach(config, hardware, source)
        if args.task == 'follow':
            from fightcar.follow import run as run_follow
            return run_follow(config, hardware, source)
        return run(config, hardware)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
