"""前光电批读与逐路短跳变确认，不控制电机。"""
import math
import time

from fightcar.edge_stop import SensorReadError


def read_batch(up, channels):
    start = time.monotonic()
    try:
        values = up.ADC_IO_GetAllInputLevel()
        levels = tuple(values[channel] for channel in channels)
    except Exception as error:
        raise SensorReadError(f"批量读取光电失败：{error}") from error
    if any(type(v) is not int or v not in (0, 1) for v in levels):
        raise SensorReadError(f"光电数据无效：{levels}")
    if time.monotonic() - start > .2:
        raise SensorReadError("批量读取光电超时")
    return levels


class EdgeConfirmation:
    def __init__(self, channels, active=1, confirm_ms=20, log=print):
        if type(confirm_ms) not in (int, float) or not math.isfinite(confirm_ms) or not 1 <= confirm_ms <= 100:
            raise ValueError("front_confirm_ms 须为1～100毫秒")
        self.channels, self.active, self.seconds, self.log = channels, active, confirm_ms / 1000, log
        self.since = [None] * len(channels)
        self.last_sample = None
        self.last_log = -math.inf
        self.rejected = 0

    def update(self, levels, now):
        if self.last_sample is not None and now - self.last_sample > .1:
            self.since = [None] * len(self.channels)
            if self.active in levels:
                self.log("光电采样间隔超过100ms且当前触发，保守停车")
                self.last_sample = now
                return True
        self.last_sample = now
        hit = False
        for i, (channel, level) in enumerate(zip(self.channels, levels)):
            if level != self.active:
                if self.since[i] is not None:
                    self.rejected += 1
                    if now - self.last_log >= .5:
                        self.log(f"IO{channel}未确认跳变已恢复；累计过滤{self.rejected}次")
                        self.last_log = now
                self.since[i] = None
            elif self.since[i] is None:
                self.since[i] = now
            elif now - self.since[i] >= self.seconds:
                self.log(f"IO{channel}确认触边：连续采样为{self.active}，跨度{(now-self.since[i])*1000:.0f}ms")
                hit = True
        return hit
