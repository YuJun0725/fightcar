"""虚拟厂商接口 + 原有控制层。运动只使用总线已经发送的数值。"""

from fightcar.control.bus import BusScheduler
import math
from fightcar.control.drive import DriveController
from fightcar.control.support import SupportController
from fightcar.hardware.uptech_adapter import UpTechHardware
from fightcar.models import Command, WheelCommand


class VirtualBoard:
    def __init__(self, world):
        self.world, self.writes = world, []

    def CDS_SetSpeed(self, device, speed):
        with self.world.lock:
            self.world.raw_speeds[device] = speed
            self.writes.append((self.world.now, 'speed', device, speed))

    def CDS_SetAngle(self, device, angle, speed):
        with self.world.lock:
            self.world.servos[device] = angle
            self.writes.append((self.world.now, 'angle', device, angle))


class SimulationHardware(UpTechHardware):
    """沿用真实适配器 apply 的验证/发送/ready语义；只替换 I/O 与初始化清理。"""
    def __init__(self, config, world, observer=None):
        super().__init__(config, factory=lambda: VirtualBoard(world), clock=lambda: world.now)
        self.world, self.observer = world, observer
        self.history = []
        self.sample_times = []
        self.state = None
        self.drive_speed_percent = 100
        self.up = self.factory()

    def open(self):
        if self.opened:
            raise RuntimeError('仿真硬件已打开')
        self.bus = BusScheduler(self.up, self.config['support']['command_gap_s'], self.clock)
        self.drive = DriveController(self.up, self.config['drive'], self.bus)
        self.support = SupportController(self.config['support'], self.bus)
        self.opened, self.output_failed = True, False
        self.stop()

    def read(self):
        self._require_open()
        snap = self.world.snapshot()
        self.sample_times.append(snap.timestamp)
        if self.observer:
            self.observer.snapshot = snap
        return snap

    def apply(self, command):
        values = (command.wheels.left, command.wheels.right)
        # 非法输入原样交给真实适配器校验/停车，不能被缩放或限幅掩盖。
        if all(type(v) is int and -1023 <= v <= 1023 for v in values):
            factor = min(self.drive_speed_percent/100, 1023/max(1, *(abs(v) for v in values)))
            command = Command(WheelCommand(*(round(v*factor) for v in values)), command.support)
        ready = super().apply(command)
        if not self.history or command != self.history[-1][1]:
            self.history.append((self.clock(), command))
        if self.observer:
            self.observer.command, self.observer.ready = command, ready
        return ready

    def set_state(self, state, now):
        # 只记日志/显示；World 不接收 state，不靠状态表制造传感器输出。
        if state != self.state:
            self.state = state
            if self.observer:
                self.observer.states.append((now, self.observer.phase, state))
                self.observer.state_poses.append(dict(time_s=now, phase=self.observer.phase, state=state,
                    xy_m=[self.world.x, self.world.y], heading_deg=math.degrees(self.world.yaw)))

    def set_phase(self, phase):
        if self.observer and self.observer.phase != phase:
            self.observer.phase = phase
            self.state = None

    def stop(self):
        if self.bus is None:
            return
        self.bus.replace('support', ())
        self.bus.request_stop(self.drive.ids)
        while self.bus.stops:
            wait = max(0.0, self.bus.next_send_at-self.clock())
            if wait:
                self.world.advance(wait)
            self.bus.pump()
        self.drive.target = Command().wheels

    def close(self):
        if not self.opened:
            return
        try:
            self.stop()
        finally:
            self.opened = False
