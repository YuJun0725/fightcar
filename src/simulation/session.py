"""调用原 app.run / approach.run，注入虚拟硬件、相机及仿真时钟。"""

from collections import deque
from copy import deepcopy
import json
import logging
import math
from pathlib import Path
import threading
import time

from fightcar.models import Command
from .hardware import SimulationHardware
from .vision import VirtualPositions
from .world import World


class Session:
    def __init__(self, cfg, robot, scenario='mission', task=None, realtime=False, renderer=None,
                 *, randomize=None, seed=None, climb_angle=None):
        if climb_angle is not None:
            from .config import angled_config
            cfg = angled_config(cfg, scenario, climb_angle)
        self.cfg, self.robot = cfg, robot
        self.scenario_name = scenario
        self.world = World(cfg, robot, scenario, randomize=randomize, seed=seed)
        self.task = task or self.world.scenario['task']
        self.realtime, self.speed, self.paused = realtime, 1.0, False
        self.cancel = threading.Event()
        self.finished = threading.Event()
        self.result = None
        self.push_report = {}
        self.phase = 'ready'
        self.avoidance = 'idle'
        self.states, self.messages = [], deque(maxlen=7)
        self.state_poses = []  # 独立验证位置与角度，不进入比赛行为。
        self.command, self.ready, self.snapshot = Command(), False, self.world.snapshot()
        self.hardware = SimulationHardware(robot, self.world, self)
        self.drive_speed_changes = [{'time_s': 0.0, 'percent': 100}]
        self.source = VirtualPositions(self.world, renderer)
        self.thread = None

    def set_drive_speed(self, percent):
        """只更新仿真轮速目标倍率；下一轮 apply 经原总线调度发送。"""
        if (type(percent) not in (int, float) or not math.isfinite(percent)
                or not 50 <= percent <= 300):
            raise ValueError('小车速度必须在 50%～300% 之间')
        percent = round(percent)
        if percent != self.hardware.drive_speed_percent:
            self.hardware.drive_speed_percent = percent
            self.drive_speed_changes.append({'time_s': round(self.world.now, 6), 'percent': percent})

    def sleep(self, delay):
        delay = max(delay, 1e-6)
        while self.paused and not self.cancel.is_set():
            self.cancel.wait(.03)
        if self.cancel.is_set():
            raise KeyboardInterrupt
        if self.realtime:
            # 等待时不推进模拟时间；暂停不会消耗行为超时或动作时长。
            end = time.monotonic()+delay/self.speed
            while time.monotonic() < end:
                if self.cancel.wait(min(.01, max(0.0, end-time.monotonic()))):
                    raise KeyboardInterrupt
                if self.paused:
                    return self.sleep(delay)
        self.world.advance(delay)

    def toggle_target_motion(self):
        with self.world.lock:
            motion = self.world.target_motion
            if motion:
                motion.paused = not motion.paused
                motion.clear_input()

    def set_target_mode(self, mode):
        with self.world.lock:
            if self.world.target_motion:
                self.world.target_motion.set_mode(mode)

    def set_target_speed(self, speed):
        if type(speed) not in (int, float) or not math.isfinite(speed) or not .01 <= speed <= .20:
            raise ValueError('手动目标速度须在0.01～0.20m/s之间')
        with self.world.lock:
            if self.world.target_motion:
                self.world.target_motion.manual_speed = speed

    def set_target_input(self, *, direction=None, goal=None):
        """界面只写目标意图，实际位移由World按仿真时间和碰撞规则执行。"""
        values = direction if direction is not None else goal
        if (not isinstance(values, (tuple, list)) or len(values) != 2 or direction is not None and goal is not None
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
            raise ValueError('目标输入需要两个有限坐标或方向分量')
        with self.world.lock:
            motion = self.world.target_motion
            if motion is None or motion.mode != 'manual' or motion.paused or self.paused or self.finished.is_set():
                return
            if direction is not None:
                length = max(1.0, math.hypot(*direction))
                motion.direction, motion.goal = tuple(v/length for v in direction), None
            else:
                limit = self.world.target_limit()
                motion.direction, motion.goal = (0.0, 0.0), tuple(max(-limit, min(limit, v)) for v in goal)

    def clear_target_input(self):
        with self.world.lock:
            if self.world.target_motion:
                self.world.target_motion.clear_input()

    def run(self):
        from fightcar.app import run as climb
        from fightcar.approach import run as approach
        from fightcar.follow import run as follow
        from fightcar.mission import run as mission
        session = self
        class Messages(logging.Handler):
            def emit(self, record):
                if threading.current_thread() is session.thread or session.thread is None:
                    msg = record.getMessage()
                    if 'avoidance=' in msg:
                        session.avoidance = msg.split('avoidance=',1)[1].split()[0]
                    elif ' edge=' in msg:
                        session.avoidance = msg.split(' edge=',1)[1].split(' reason=',1)[0] or 'idle'
                    if 'state=' in msg or '停止' in msg or 'avoidance=' in msg:
                        session.messages.append(msg)
        handler = Messages()
        logger = logging.getLogger('fightcar')
        logger.addHandler(handler)
        try:
            self.result = 0
            if self.task in ('mission', 'push'):
                from .config import merge
                robot = merge(self.robot, {'push_block': {'enabled': True}}) if self.task == 'push' else self.robot
                self.result = mission(robot, self.hardware, self.source, lambda: self.world.now, self.sleep,
                                      start_on_platform=self.task == 'push', on_report=self.push_report.update)
            if self.task == 'climb':
                self.phase = 'climb'
                self.result = climb(self.robot, self.hardware, lambda: self.world.now, self.sleep)
            if self.task == 'approach':
                self.phase = 'approach'
                self.hardware.state = None
                self.result = approach(self.robot, self.hardware, self.source, lambda: self.world.now, self.sleep)
            if self.task == 'follow':
                self.phase = 'follow'
                self.result = follow(self.robot, self.hardware, self.source, lambda: self.world.now, self.sleep)
            self.phase = 'complete' if self.result == 0 else ('stopped' if self.result == 130 else 'fault')
        except BaseException as error:
            self.result, self.phase = 1, 'fault'
            self.messages.append(str(error))
            logger.exception('仿真运行失败')
        finally:
            try:
                self.hardware.close()
            finally:
                logger.removeHandler(handler)
                self.finished.set()
        return self.result

    def start(self):
        self.thread = threading.Thread(target=self.run, name='fightcar-simulation', daemon=True)
        self.thread.start()

    def stop(self):
        self.clear_target_input()
        self.cancel.set()
        if self.thread is not None:
            self.thread.join(timeout=3)
            if self.thread.is_alive():
                raise RuntimeError('仿真线程尚未退出')

    def summary(self):
        w = self.world.view()
        motion = self.world.target_motion
        return {'result': self.result, 'task': self.task, 'phase': self.phase,
                'scenario': self.scenario_name, 'vision_mode': 'rendered' if self.source.renderer else 'ideal',
                'simulation_time_s': round(w['time'], 3), 'position_m': [w['x'], w['y'], w['base']],
                'drive_speed_percent': self.hardware.drive_speed_percent, 'playback_speed': self.speed,
                'drive_speed_changes': list(self.drive_speed_changes),
                'heading_deg': math.degrees(w['yaw']), 'fell': w['fell'],
                'layout': {'mode': 'random' if self.world.randomized else 'fixed',
                           'seed': self.world.layout_seed,
                           'initial_blocks': deepcopy(self.world.initial_block_poses)},
                'push_report': self.push_report,
                'target_motion': (dict(elapsed_s=motion.elapsed, travel_m=motion.travel_m,
                                       paused=motion.paused, blocked=motion.blocked, mode=motion.mode,
                                       manual_speed_m_s=motion.manual_speed, direction=motion.direction,
                                       goal=motion.goal, rejoining=motion.rejoining,
                                       block_reason=motion.block_reason) if motion else None),
                'blocks': w['blocks'],
                'dropped_blocks': [b['id'] for b in w['blocks'] if b['dropped']],
                'final_wheels': w['wheels'], 'samples': self.world.samples,
                'camera_frames': self.source.frames, 'detected_frames': self.source.detected_frames,
                'states': self.states, 'state_poses': deepcopy(self.state_poses), 'messages': list(self.messages),
                'simulation_config': self.cfg, 'robot_config': self.robot}

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.summary(), ensure_ascii=False, indent=2), encoding='utf-8')
