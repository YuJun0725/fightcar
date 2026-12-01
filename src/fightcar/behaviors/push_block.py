"""同一方块低速接近/推行，前触边后停车退回；不宣称已确认推落。

没有电机/相机调用。接触由视觉距离估计，丢失即停；灰度保护在 PushTask。
"""

import math

from fightcar.config import approach_config, push_config, push_contact_bounds
from fightcar.models import Command, WheelCommand
from fightcar.perception.target import level_position


class PushBlockBehavior:
    def __init__(self, config, target_id, now):
        self.cfg, self.vision = push_config(config), approach_config(config)
        self.contact_near, self.contact_enter, self.contact_release = push_contact_bounds(self.cfg)
        if target_id not in self.vision['target_ids']:
            raise ValueError('推行只能接收已锁定且在名单内的方块')
        self.target_id, self.started = target_id, now
        self.state, self.reason = 'prepare_push', '交接停车，等待同一方块的新图像'
        self.outcome = 'pending'
        self.command = Command()
        self.applied_at = self.last_stamp = None
        self.last_seen = now
        self.contact_count = 0
        self.edge_started = self.clear_since = None
        self.edge_mask = 0

    @property
    def done(self):
        return self.state in ('complete', 'fault')

    @property
    def needs_vision(self):
        return self.state in ('prepare_push', 'close_in', 'pushing')

    def _enter(self, state, reason):
        self.state, self.reason = state, reason
        self.applied_at, self.command = None, Command()

    def mark_applied(self, now):
        if self.applied_at is None:
            self.applied_at = now

    def fail(self, reason, now):
        self._enter('fault', reason)
        self.outcome = 'aborted'
        return self.command

    def _missing(self, now, reason):
        self.command, self.contact_count, self.reason = Command(), 0, reason
        if now - self.last_seen >= self.vision['lost_timeout_s']:
            return self.fail('同一目标丢失超时，终止推行；不能据此判断推落', now)
        return self.command

    def tick(self, frame, hits, now):
        cfg = self.cfg
        mask = sum(1 << i for i, hit in enumerate(hits) if hit)
        if self.done:
            # 停车发送期间仍检查风险，不允许把新的风险当正常完成。
            if mask and self.state == 'complete':
                return self.fail('结束停车期间再次触边', now)
            return Command()
        if mask & 12:
            return self.fail('推行/退回时侧后方触边，停车检查', now)
        if self.needs_vision and mask:
            # 前角/前双光电直接抢占视觉；先完成停车，再退回，不继续追块。
            recent = now - self.last_seen <= self.vision['max_frame_age_s']
            self.outcome = ('edge_reached_unverified' if self.state == 'pushing' and recent
                            else 'aborted_before_edge')
            self.edge_mask, self.edge_started = mask, now
            self._enter('edge_stop', '前方触边，结束本次推行，先停车再退回')
            return self.command
        if self.edge_started is not None:
            if now - self.edge_started >= cfg['retreat_timeout_s']:
                return self.fail('退回超时，停车或光电恢复未完成', now)
            # 停车发完前，另一只前探头也越边仍是同一前方风险，退回方向不变。
            if self.state == 'edge_stop':
                self.edge_mask |= mask
            elif mask & ~self.edge_mask:
                return self.fail('退回时出现新的危险角，停车', now)
            if self.state == 'edge_stop':
                if self.applied_at is None:
                    return Command()
                self._enter('retreat', '低速直退，保持采样并检查后方')
            if self.state == 'retreat':
                if self.applied_at is None or now - self.applied_at < cfg['retreat_s']:
                    self.command = Command(WheelCommand(-cfg['retreat_speed'], -cfg['retreat_speed']))
                    return self.command
                self._enter('clear', '退回结束，停车确认四角恢复')
                return self.command
            if mask:
                return self.fail('退回后仍触边，停止检查', now)
            if self.applied_at is None:
                return Command()
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since >= cfg['clear_s']:
                if self.outcome != 'edge_reached_unverified':
                    return self.fail('到边缘前未保持有效推行，已退回并结束', now)
                self._enter('complete', '本次推行与退回完成；方块是否推落尚未确认')
            return Command()
        if now - self.started >= cfg['timeout_s']:
            return self.fail('接近/推行超时，停车', now)
        if self.state == 'prepare_push':
            if self.applied_at is None:
                return Command()
            self._enter('close_in', '低速接近同一方块')
        if (frame is None or not math.isfinite(frame.timestamp) or frame.timestamp < self.started
                or not 0 <= now - frame.timestamp <= self.vision['max_frame_age_s']):
            return self._missing(now, '视觉无效或过期，立即停车')
        if self.last_stamp is not None and frame.timestamp < self.last_stamp:
            return self.fail('视觉时间戳倒退', now)
        if frame.timestamp == self.last_stamp:
            return self.command
        self.last_stamp = frame.timestamp
        matches = [p for p in frame.positions if p.target_id == self.target_id and p.kind == 'block']
        if len(matches) > 1:
            return self.fail('目标身份重复，停止推行', now)
        if not matches:
            return self._missing(now, '锁定方块不可见，停车等待，禁止盲推')
        p = matches[0]
        if (len(p.position_m) != 3 or len(p.raw_position_m) != 3
                or not all(math.isfinite(v) for v in tuple(p.position_m) + tuple(p.raw_position_m))):
            return self._missing(now, '目标坐标无效，停车')
        value = level_position(p.position_m, self.vision['camera_pitch_deg'])
        raw = level_position(p.raw_position_m, self.vision['camera_pitch_deg'])
        x, _, z = value
        if z <= 0 or raw[2] <= 0:
            return self._missing(now, '目标不在前方，停车')
        angle = math.degrees(math.atan2(x, z))
        raw_angle = math.degrees(math.atan2(raw[0], raw[2]))
        if max(abs(x), abs(raw[0])) > cfg['max_lateral_m'] or max(abs(angle), abs(raw_angle)) > cfg['max_angle_deg']:
            return self.fail('方块偏离推行通道，终止本次尝试', now)
        if min(z, raw[2]) < self.contact_near:
            return self.fail('估计距离异常过近，停车检查几何参数', now)
        self.last_seen = now
        in_contact = max(z, raw[2]) <= self.contact_enter
        if self.state == 'pushing' and max(z, raw[2]) > self.contact_release:
            return self.fail('方块脱离预计接触范围，停止推行', now)
        if self.state == 'close_in':
            self.contact_count = self.contact_count + 1 if in_contact else 0
            if self.contact_count >= cfg['contact_frames']:
                self.state = 'pushing'
        speed = cfg['push_speed'] if self.state == 'pushing' else cfg['close_speed']
        # 中心有偏差时降低前进基值并作小幅差速修正，不需要先绕到某个面前。
        deviation = max(abs(angle), abs(raw_angle))
        slow = min(speed, cfg['close_speed'])
        speed -= (speed - slow) * deviation / cfg['max_angle_deg']
        if self.state == 'pushing' and not in_contact:
            speed = slow  # 脱离余量内保留接触状态、降速，避免距离抖动导致反复切换。
        error = math.copysign(max(0.0, abs(angle) - cfg['steer_deadband_deg']), angle)
        turn = max(-cfg['turn_speed'], min(cfg['turn_speed'], cfg['turn_gain'] * error))
        scale = max(1.0, (speed + abs(turn)) / 1023)
        self.command = Command(WheelCommand(round((speed + turn)/scale), round((speed - turn)/scale)))
        self.reason = '{} {} 距离={:.3f}m 偏角={:.1f}°（接触为视觉估计）'.format(
            '推行' if self.state == 'pushing' else '接近', self.target_id, z, angle)
        return self.command
