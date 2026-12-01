"""厂商接口的唯一适配层；仅在 open 时加载 Linux 动态库。"""

import importlib.util
import logging
from pathlib import Path
import time

from fightcar.models import SensorSnapshot
from fightcar.control.drive import DriveController
from fightcar.control.bus import BusScheduler
from fightcar.control.safety import validate_command
from fightcar.control.support import SupportController
from fightcar.config import edge_photo_config


LOG = logging.getLogger(__name__)


def _real_factory():
    source = Path(__file__).resolve().parents[2]
    # 旧板端为平铺目录；优先使用已有的配套包装层。
    path = source / "uptech.py"
    if not path.is_file():
        path = source / "board" / "uptech.py"
    spec = importlib.util.spec_from_file_location("_fightcar_uptech", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.UpTech()


class UpTechHardware:
    def __init__(self, config, factory=None, clock=time.monotonic):
        self.config = config
        self.factory = factory or _real_factory
        self.clock = clock
        self.up = None
        self.drive = None
        self.support = None
        self.bus = None
        self.output_failed = False
        self.opened = False
        self._cds_attempted = False
        self._adc_attempted = False

    def open(self):
        if self.opened:
            raise RuntimeError("硬件已打开")
        try:
            self.up = self.factory()
            self.bus = BusScheduler(self.up, self.config["support"]["command_gap_s"], self.clock)
            self.drive = DriveController(self.up, self.config["drive"], self.bus)
            self.support = SupportController(self.config["support"], self.bus)
            self._cds_attempted = True
            self.up.CDS_Open()
            self.drive.stop()
            for motor_id in self.drive.ids:
                self.up.CDS_SetMode(motor_id, 1)
                time.sleep(max(0.1, self.bus.gap_s))
            for servo_id in self.config["support"]["ids"]:
                self.up.CDS_SetMode(servo_id, 0)
                time.sleep(self.bus.gap_s)
            self._adc_attempted = True
            self.up.ADC_IO_Open()
            channels = set(self.config["sensors"]["photo_channels"])
            edge = edge_photo_config(self.config["sensors"])
            if edge is not None:
                channels.update(edge["channels"])
            for channel in sorted(channels):
                self.up.ADC_IO_SetIOMode(channel, 0)
            self.opened = True
            self.output_failed = False
        except BaseException:
            try:
                self.close()
            except Exception:
                LOG.exception("初始化失败后的硬件清理也失败")
            raise

    def read(self):
        self._require_open()
        timestamp = self.clock()
        adc = tuple(self.up.ADC_Get_All_Channel())
        io = tuple(self.up.ADC_IO_GetAllInputLevel())
        return SensorSnapshot(timestamp=timestamp, adc=adc, io=io)

    def apply(self, command):
        """更新最新目标并尝试发送一条；全部目标已发出时返回 True。"""
        self._require_open()
        if self.output_failed:
            raise RuntimeError("此前输出失败，请关闭并重新初始化硬件")
        try:
            validate_command(command)
            self.drive.request(command.wheels)
            self.support.request(command.support)
            self.bus.pump()
            return self.drive.ready and self.support.ready
        except BaseException:
            self.output_failed = True
            try:
                self.stop()
            except Exception:
                LOG.exception("输出失败后的停车也失败")
            raise

    def stop(self):
        """同步清理停车；正常控制循环应使用 apply(Command())。"""
        if self.drive is not None and self._cds_attempted:
            self.drive.stop()

    def close(self):
        errors = []
        try:
            self.stop()
        except Exception as error:
            errors.append("停车: " + str(error))
        # 无论上一项是否失败，都尝试释放其余模块。不改变爪姿态。
        for flag, method in (("_adc_attempted", "ADC_IO_Close"),
                             ("_cds_attempted", "CDS_Close")):
            if getattr(self, flag):
                try:
                    getattr(self.up, method)()
                except Exception as error:
                    errors.append(method + ": " + str(error))
                finally:
                    setattr(self, flag, False)
        self.opened = False
        if errors:
            raise RuntimeError("硬件关闭未全部完成: " + "; ".join(errors))

    def _require_open(self):
        if not self.opened:
            raise RuntimeError("硬件尚未打开")
