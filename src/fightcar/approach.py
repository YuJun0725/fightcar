"""靠近方块任务运行器：相机后台更新，主线程独占传感器和电机总线。"""

import logging
import math
import time
from types import SimpleNamespace

from fightcar.behaviors.approach_block import ApproachBlockBehavior
from fightcar.behaviors.avoid_edge import EdgeAvoidance
from fightcar.config import approach_config, edge_photo_config, push_config, follow_config
from fightcar.models import Command, PositionFrame
from fightcar.control.safety import validate_command, validate_snapshot
from fightcar.perception.edge import EdgeGuard, photo_edges, EDGE_CORNERS
from fightcar.perception.target import level_position

LOG = logging.getLogger("fightcar")


def camera_source(config, path=None):
    """真实模式在打开电机之前检查标定、中心偏移和可跟踪身份。"""
    if edge_photo_config(config["sensors"]) is None:
        raise ValueError("请先填写 sensors.edge_photo 的四角光电通道和触发电平")
    from fightcar.vision.config import load_config, multi_tag_fusion_config, TAG_COUNTS
    cfg = load_config(path)
    targets = approach_config(config)["target_ids"]
    if not targets:
        raise ValueError("先填写 robot.json 的 approach_block.target_ids，示例 block:block_a")
    if cfg["camera"]["calibration"] is None or cfg["tag_size_m"] is None:
        raise ValueError("靠近任务需要实测相机标定和标签尺寸，请先填写 vision.json")
    fusion = multi_tag_fusion_config(cfg)
    mapped = {tag["id"] for b in fusion["blocks"] for tag in b["tags"]} if fusion["enabled"] else set()
    blocks = {"block:" + b["block_id"] for b in fusion["blocks"]} if fusion["enabled"] else set()
    for target in targets:
        if target in blocks:
            continue
        parts = target.split(":")
        if (len(parts) != 3 or parts[0] != "tag" or parts[1] != cfg["family"]
                or not parts[2].isdecimal() or int(parts[2]) in mapped
                or int(parts[2]) >= TAG_COUNTS[cfg["family"]]
                or cfg["block_center_offset_m"] is None):
            raise ValueError("目标 {} 缺少有效方块中心映射/偏移".format(target))
    from fightcar.vision.stream import CameraPositions
    return CameraPositions(cfg)


class ApproachTask:
    """单轮视觉调度；靠近、跟随和组合任务共用相同的保护优先级。"""
    def __init__(self, config, source, now, clock=time.monotonic, *, behavior_factory=ApproachBlockBehavior):
        if edge_photo_config(config["sensors"]) is None:
            raise ValueError("靠近任务缺少 sensors.edge_photo 配置")
        self.config, self.source, self.started, self.clock = config, source, now, clock
        self.behavior = behavior_factory(config, now)
        self.guard, self.avoidance = EdgeGuard(config), EdgeAvoidance(config)
        self.allowed, self.edge_command, self.hits = False, None, (False,)*4

    def tick(self, snapshot, now):
        allowed = self.guard.update(snapshot, now)
        hits = photo_edges(snapshot, self.config["sensors"])
        edge_command = None
        if self.guard.reason:
            command = self.behavior.fail(self.guard.reason, now)
        elif self.behavior.done:
            command = Command()
            if any(hits) and self.behavior.state == "complete":
                command = self.behavior.fail("停车期间检测到光电边缘风险", now)
        elif not allowed:
            command = Command()  # 未确认在台上前，车轮和爪均不动作
            if any(hits):
                command = self.behavior.fail("启动时光电已触边，停车检查初始位置", now)
        else:
            edge_command = self.avoidance.tick(hits, now)
            if edge_command is not None:
                command = edge_command
                if self.avoidance.state == "fault":
                    command = self.behavior.fail(self.avoidance.reason, now)
                elif self.avoidance.finished:
                    self.behavior.resume_after_edge(now)
            else:
                # 先处理边缘，再获取视觉；避边过程中无需等待或消费相机结果。
                frame = self.source.latest()
                now = self.clock()
                validate_snapshot(snapshot, now, self.config)
                if now - self.started >= self.config["runtime"]["max_run_s"]:
                    raise TimeoutError("读取视觉结果期间任务总时长超限")
                command = self.behavior.tick(frame, now)
        self.allowed, self.edge_command, self.hits = allowed, edge_command, hits
        return command

    def mark_applied(self, now):
        if self.allowed:
            owner = self.avoidance if self.edge_command is not None else self.behavior
            owner.mark_applied(now)


def run(config, hardware, source, clock=time.monotonic, sleep=time.sleep, *,
        behavior_factory=ApproachBlockBehavior, task_name='approach'):
    behavior = None
    result = 1
    label = '跟随' if task_name == 'follow' else '靠近'
    try:
        if edge_photo_config(config["sensors"]) is None:
            raise ValueError("靠近任务缺少 sensors.edge_photo 配置，拒绝启动")
        source.start()
        hardware.open()
        started = clock()
        task = ApproachTask(config, source, started, clock, behavior_factory=behavior_factory)
        behavior, avoidance = task.behavior, task.avoidance
        previous, last_log = None, float("-inf")
        while True:
            cycle = clock()
            if cycle - started >= config["runtime"]["max_run_s"]:
                raise TimeoutError(label + "任务总时长超限")
            if hasattr(hardware, "set_state"):
                hardware.set_state(behavior.state, cycle)
            if hasattr(source, "set_state"):
                source.set_state(behavior.state, cycle)
            snapshot = hardware.read()
            now = clock()
            validate_snapshot(snapshot, now, config)
            if now - started >= config["runtime"]["max_run_s"]:
                raise TimeoutError("采集期间任务总时长超限")
            command = task.tick(snapshot, now)
            allowed, hits, edge_command = task.allowed, task.hits, task.edge_command
            validate_command(command)
            ready = hardware.apply(command)
            if ready:
                task.mark_applied(clock())
            state_key = (behavior.state, avoidance.state, hits)
            if state_key != previous or now - last_log >= config["runtime"]["telemetry_s"]:
                LOG.info("task=%s state=%s target=%s reason=%s gray=%s edge_ready=%s "
                         "wheels=(%s,%s) outputs_ready=%s", task_name, behavior.state, behavior.target_id,
                         behavior.reason, tuple(snapshot.adc[ch] for ch in config["sensors"]["gray_channels"]),
                         allowed, command.wheels.left, command.wheels.right, ready)
                LOG.info("edge_photo=%s avoidance=%s reason=%s",
                         tuple(name for name, hit in zip(EDGE_CORNERS, hits) if hit),
                         avoidance.state, avoidance.reason)
                previous, last_log = state_key, now
            if behavior.done and ready:
                result = 0 if behavior.state == "complete" else 1
                break
            sleep(max(0.0, config["runtime"]["period_s"] - (clock() - cycle)))
    except KeyboardInterrupt:
        LOG.warning("%s任务中断，停车", label)
        result = 130
    except Exception as error:
        LOG.error("%s任务停止：%s", label, error)
        result = 1
    finally:
        # 先停电机，再等待相机线程释放，避免相机阻塞拖延停车。
        for resource in (hardware, source):
            try:
                resource.close()
            except Exception as error:
                LOG.error("退出清理失败：%s", error)
                result = 1
    return result


class SimulatedPositions:
    """脚本演示，不计算真实车辆动力学，不需要 OpenCV。"""
    def __init__(self, config, hardware, scenario="found", clock=time.monotonic, *, follow=False):
        self.cfg = approach_config(config)
        self.follow = follow_config(config) if follow else None
        self.created = clock()
        self.hardware, self.scenario, self.clock = hardware, scenario, clock
        self.state, self.since = None, 0.0
        self.edge_started = None

    def start(self):
        pass

    def close(self):
        pass

    def set_state(self, state, now):
        if state != self.state:
            self.state, self.since = state, now
        if self.scenario == "photo-edge":
            if state == "approach" and self.edge_started is None:
                self.edge_started = now
            triggered = self.edge_started is not None and now - self.edge_started < 0.5
            self.hardware.edge_hits = (triggered, False, False, False)
        # 仅旧脚本演示使用；3D World 的采样始终由几何位置产生。
        if state == 'pushing' and now - self.since > 1.0:
            self.hardware.edge_hits = (True, True, False, False)
        elif state == 'retreat' and now - self.since > 0.3:
            self.hardware.edge_hits = (False,) * 4

    def latest(self):
        now = self.clock()
        elapsed = now - self.since
        empty = self.scenario == "no-target" or self.state == "search" and elapsed < 0.3
        if self.scenario == "lost" and self.state in ("approach", "follow", "hold", "backoff", "lost"):
            empty = True
        if self.scenario == "edge" and self.state in ("approach", "follow", "hold", "backoff"):
            self.hardware.on_platform = False
        if empty:
            return PositionFrame(now, ())
        z, x = 1.0, 0.0
        if self.follow:
            # 仅脚本演示：位置随时间变化，不代表运动学仿真或真实反馈。
            t = now - self.created
            z, x = self.follow['distance_m'] + .18*math.sin(t*.5), .04*math.sin(t*.3)
        elif self.state == "align":
            x = max(0.0, 0.25 - elapsed * 0.5)
        elif self.state == "approach":
            z = max(self.cfg["stop_distance_m"] - 0.01, 1.0 - elapsed * 0.4)
        elif self.state in ('prepare_push', 'close_in', 'pushing'):
            contact = push_config(self.hardware.config)['contact_distance_m']
            z = (contact if self.state == 'pushing' else
                 max(contact, self.cfg['stop_distance_m'] - elapsed * 0.15))
        position = level_position((x, 0.0, z), -self.cfg['camera_pitch_deg'])
        p = SimpleNamespace(target_id=self.cfg["target_ids"][0], kind="block",
                            position_m=position, raw_position_m=position)
        return PositionFrame(now, (p,))
