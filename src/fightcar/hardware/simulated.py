"""用于状态机演示的脚本传感器序列，不模拟车辆动力学或执行成功率。"""

import time

from fightcar.models import Command, SensorSnapshot
from fightcar.control.safety import validate_command
from fightcar.config import edge_photo_config


SCENARIOS = ("front", "rear", "left", "right", "corner", "failed-climb", "blocked")


class SimulatedHardware:
    def __init__(self, config, scenario="left", clock=time.monotonic):
        if scenario not in SCENARIOS:
            raise ValueError("未知模拟场景: " + str(scenario))
        self.config = config
        self.scenario = scenario
        self.clock = clock
        self.opened = False
        self.state = ""
        self.state_since = 0.0
        self.aligned = scenario in ("front", "rear", "failed-climb")
        self.on_platform = False
        self.last_command = Command()
        self.pose = None
        self.history = []
        self.edge_hits = (False,) * 4

    def open(self):
        if self.opened:
            raise RuntimeError("模拟硬件已打开")
        self.opened = True

    def set_state(self, state, now):
        if state != self.state:
            self.state, self.state_since = state, now

    def read(self):
        if not self.opened:
            raise RuntimeError("模拟硬件尚未打开")
        now = self.clock()
        sensors = self.config["sensors"]
        elapsed = now - self.state_since
        if self.state == "align" and elapsed >= 0.6 and self.scenario != "blocked":
            self.aligned = True
        if (self.state == "lift_trailing" and elapsed >= 0.5
                and self.scenario not in ("failed-climb", "blocked")):
            self.on_platform = True

        adc, io = [0] * 10, [1 - sensors["photo_active_level"]] * 8
        # 下部光电见台阶，上部测距见对侧围栏，使用与参考程序相同的几何假设。
        stage_directions = {"front": (0,), "rear": (2,), "left": (3,), "right": (1,),
                            "corner": (0, 3), "failed-climb": (0,), "blocked": ()}
        directions = stage_directions[self.scenario]
        if self.aligned and self.scenario != "rear":
            directions = (0,)
        walls = set(range(4)) if self.scenario == "blocked" else {
            (direction + 2) % 4 for direction in directions}
        for direction in directions:
            io[sensors["photo_channels"][direction]] = sensors["photo_active_level"]
        edge = edge_photo_config(sensors)
        if edge is not None:
            for ch, hit in zip(edge["channels"], self.edge_hits):
                io[ch] = edge["active_level"] if hit else 1 - edge["active_level"]
        for direction, channel in enumerate(sensors["distance_channels"]):
            threshold = sensors["wall_thresholds"][direction]
            adc[channel] = min(65535, threshold + 100) if direction in walls else max(0, threshold - 100)
        for index, channel in enumerate(sensors["gray_channels"]):
            adc[channel] = (min(65535, max(2200, sensors["gray_on"][index] + 100))
                            if self.on_platform else max(0, sensors["gray_off"][index] - 100))
        return SensorSnapshot(timestamp=now, adc=tuple(adc), io=tuple(io))

    def apply(self, command):
        if not self.opened:
            raise RuntimeError("模拟硬件尚未打开")
        validate_command(command)
        if command != self.last_command:
            self.history.append((self.clock(), command))
        self.last_command = command
        if command.support is not None:
            self.pose = command.support
        return True  # 脚本演示立即完成发送；真实调度由假厂商接口测试覆盖

    def stop(self):
        if self.opened:
            self.apply(Command())

    def close(self):
        self.stop()
        self.opened = False
