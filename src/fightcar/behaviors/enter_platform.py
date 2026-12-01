"""登台后清出台边；只允许已知登台方向后方的光电仍在边缘。"""

from fightcar.models import Command, WheelCommand
from fightcar.perception.edge import photo_edges


class EnterPlatformBehavior:
    def __init__(self, config, direction, now):
        self.cfg, self.direction = config, direction
        self.started, self.margin_since, self.applied_at = now, None, None
        self.state, self.reason = 'stow', '停车收爪，再清出台边'

    @property
    def done(self):
        return self.state in ('complete', 'fault')

    def mark_applied(self, now):
        if self.applied_at is None:
            self.applied_at = now

    def fail(self, reason):
        self.state, self.reason = 'fault', reason
        return Command()

    def tick(self, snapshot, now):
        if self.done:
            return Command()
        cfg = self.cfg
        sensors, options = cfg['sensors'], cfg.get('platform_entry', {})
        if now-self.started >= options.get('timeout_s', 4.0):
            return self.fail('登台后清出台边超时')
        if any(snapshot.adc[ch] <= threshold for ch, threshold in
               zip(sensors['gray_channels'], sensors['gray_off'])):
            return self.fail('清出台边时灰度失去台面，停车')
        hits = photo_edges(snapshot, sensors)
        # 向前登台时仅允许后角仍未清边；倒车登台时仅允许前角。
        unsafe = hits[:2] if self.direction == 'front' else hits[2:]
        if any(unsafe):
            return self.fail('清出台边的行驶方向存在边缘风险')
        if self.state == 'stow':
            if self.applied_at is None or now-self.applied_at < cfg['climb']['prepare_s']:
                return Command(support='stowed')
            self.state, self.applied_at = 'advance', None
        speed = options.get('speed', 120) * (1 if self.direction == 'front' else -1)
        moving = Command(WheelCommand(speed, speed))
        if not any(hits):
            if self.state == 'advance':
                if options.get('clearance_s', 0.0) > 0:
                    # 已发完直行目标且四角离边后才计时；不读取几何位置。
                    if self.margin_since is None and self.applied_at is not None:
                        self.margin_since = now
                    if self.margin_since is None or now-self.margin_since < options['clearance_s']:
                        self.reason = '继续驶入台内，为转向留出空间'
                        return moving
                self.state, self.applied_at = 'clear', None
                return Command()
            if self.applied_at is not None and now-self.applied_at >= sensors['confirm_s']:
                self.state, self.reason = 'complete', '四角均已清出台边，停车交给视觉任务'
            return Command()
        if self.state == 'clear':
            self.state, self.applied_at = 'advance', None
        self.margin_since = None
        self.reason = '沿登台方向低速驶入台内'
        return moving
