"""扫描对面围栏的测距峰值，细调与台边的朝向。

适用前提：外围栏与台边平行，ADC 在工作区间随距离减小而升高。
只使用传感器观测与发送完成时间，不读取角度真值或估算电机转过几度。
"""

import math

from fightcar.config import climb_alignment_config
from fightcar.models import Command, WheelCommand


class PlatformAligner:
    def __init__(self, config, direction, turn, now):
        self.cfg = climb_alignment_config(config)
        self.direction, self.turn, self.started = direction, turn, now
        self.channel = 2 if direction == 'front' else 0
        self.state, self.next_state = 'settle', 'scan_first'
        self.applied_at = None
        self.peak, self.first_low, self.seek_start = 0.0, None, None
        self.seen_aligned = False
        self.command = Command()
        self.reason = '停车后采集围栏测距'

    def mark_applied(self, now):
        if self.applied_at is None:
            self.applied_at = now

    def fail(self, reason):
        self.state, self.reason, self.command = 'fault', reason, Command()
        return self.command

    def _stop(self, following):
        self.state, self.next_state, self.applied_at = 'settle', following, None
        self.command = Command()
        return self.command

    def tick(self, observation, now):
        if self.state in ('complete', 'fault'):
            return Command()
        if now-self.started >= self.cfg['timeout_s']:
            return self.fail('围栏测距精调超时')
        values = observation.distance_adc
        if len(values) != 4 or any(not math.isfinite(v) or v < 0 for v in values):
            return self.fail('围栏测距无有效 ADC，停止精调')
        value = values[self.channel]
        aligned = observation.aligned == self.direction
        if self.state == 'settle':
            if self.applied_at is None or now-self.applied_at < self.cfg['settle_s']:
                return Command()
            following = self.next_state
            if following in ('scan_first', 'complete') and not aligned:
                return self.fail('精调停车后对台信号不满足条件')
            if following == 'scan_second':
                self.first_low = value
            if following == 'seek_peak':
                if self.peak-max(self.first_low, value) < self.cfg['min_span_adc']:
                    return self.fail('未测到围栏两侧的有效峰值，停止登台')
                self.seek_start = value
            if following == 'complete':
                if value < self.peak-max(self.cfg['min_span_adc'], self.peak*self.cfg['drop_ratio']):
                    return self.fail('停车后围栏测距偏离峰值，停止登台')
                self.state, self.reason = 'complete', '围栏测距峰值确认，完成精调'
                return Command()
            self.state, self.applied_at = following, None
            self.peak = value
            self.seen_aligned = aligned
        self.seen_aligned |= aligned
        if aligned:
            self.peak = max(self.peak, value)
        if self.state == 'seek_peak':
            if not aligned:
                return self.fail('寻峰过程中对台信号丢失')
            # 起步的两轮发送有先后，微小平移也会改变 ADC；先确认明显上升，
            # 再检测峰后下降，避免将起步瞬间的小下降误认作峰值。
            if (self.peak-self.seek_start >= self.cfg['min_span_adc']
                    and self.peak-value >= self.cfg['peak_drop_adc']):
                return self._stop('complete')
            speed, turn = self.cfg['seek_speed'], self.turn
            self.reason = '慢速寻找围栏最近方向'
        else:
            if self.seen_aligned and (not aligned or self.peak-value >= max(self.cfg['min_span_adc'], self.peak*self.cfg['drop_ratio'])):
                return self._stop('scan_second' if self.state == 'scan_first' else 'seek_peak')
            speed = self.cfg['scan_speed']
            turn = self.turn if self.state == 'scan_first' else -self.turn
            self.reason = '扫描围栏测距峰值的两侧'
        self.command = Command(WheelCommand(-turn*speed, turn*speed))
        return self.command
