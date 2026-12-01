"""锁定同一方块，持续保持距离；只消费视觉位置，不读取仿真轨迹。"""

from fightcar.behaviors.approach_block import ApproachBlockBehavior
from fightcar.config import follow_config
from fightcar.models import Command, WheelCommand


class FollowBlockBehavior(ApproachBlockBehavior):
    """复用搜索/确认/失视/避边恢复，只替换到达后的距离控制策略。"""
    def __init__(self, config, now=0.0):
        super().__init__(config, now)
        self.cfg = follow_config(config)
        self.motion = 0

    def _drive_to_target(self, z, raw_z, angle, now):
        cfg = self.cfg
        if min(z, raw_z) <= cfg['min_distance_m']:
            return self.fail('目标过近，停车检查间距', now)
        if abs(angle) > cfg['align_exit_deg'] and self.state != 'align':
            self.state, self.align_count = 'align', 0
        turn = (0 if abs(angle) <= cfg['turn_deadband_deg'] else
                max(-cfg['turn_speed'], min(cfg['turn_speed'], cfg['turn_gain'] * angle)))
        if self.state == 'align':
            self.motion = 0
            self.align_count = self.align_count + 1 if abs(angle) <= cfg['align_enter_deg'] else 0
            if self.align_count < cfg['aligned_frames']:
                self.command = Command(WheelCommand(round(turn), round(-turn)))
                self.reason = '跟随前重新对准同一目标'
                return self.command

        error = z - cfg['distance_m']
        band = cfg['deadband_m']
        # 停车后须离开较宽的区间才重新起步，减少距离噪声引发的前后抖动。
        if abs(error) <= band:
            self.motion = 0
        elif error > band + cfg['resume_margin_m']:
            self.motion = 1
        elif error < -band - cfg['resume_margin_m']:
            self.motion = -1
        elif self.motion * error <= 0:
            self.motion = 0
        # 原始距离已进入停止带时，不能被滤波滞后拉着继续走。
        if ((self.motion > 0 and raw_z <= cfg['distance_m'] + band)
                or (self.motion < 0 and raw_z >= cfg['distance_m'] - band)):
            self.motion = 0
        forward = 0
        if self.motion:
            maximum = cfg['forward_speed'] if self.motion > 0 else cfg['reverse_speed']
            forward = self.motion * min(maximum, max(cfg['min_speed'], cfg['distance_gain'] * abs(error)))
            # 倒车时同样按目标偏角转头；左右轮均保持倒转，避免方向突变。
            turn = max(-abs(forward), min(abs(forward), turn))
        self.state = {1: 'follow', 0: 'hold', -1: 'backoff'}[self.motion]
        left, right = forward + turn, forward - turn
        scale = max(1.0, abs(left) / 1023, abs(right) / 1023)
        self.command = Command(WheelCommand(round(left / scale), round(right / scale)))
        self.reason = '目标={} 距离={:.3f}m 设定={:.2f}m 偏角={:.1f}度'.format(
            self.target_id, z, cfg['distance_m'], angle)
        return self.command
