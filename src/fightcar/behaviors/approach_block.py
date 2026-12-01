"""发现、锁定、对准和靠近方块；只产生 Command，不操作相机或硬件。"""

import math
from fightcar.config import approach_config
from fightcar.models import Command, WheelCommand
from fightcar.perception.target import level_position


class ApproachBlockBehavior:
    def __init__(self, config, now=0.0):
        self.cfg = approach_config(config)
        self.prepare_s = config["climb"]["prepare_s"]
        self.state, self.reason = "initialize", "停车并收起支撑爪"
        self.started = now
        self.applied_at = None
        self.target_id = None
        self.candidate_id, self.lock_count, self.align_count = None, 0, 0
        self.last_stamp = None
        self.last_seen = now
        self.command = Command()
        self.not_before = float("-inf")

    @property
    def done(self):
        return self.state in ("complete", "fault")

    def mark_applied(self, now):
        if self.state == "initialize" and self.applied_at is None:
            self.applied_at = now

    def fail(self, reason, now):
        self.state, self.reason, self.command = "fault", reason, Command()
        return self.command

    def resume_after_edge(self, now):
        """保留锁定身份，清掉旧轮速/确认计数，只接受避边结束后采集的图像。"""
        if self.done:
            return
        if self.state == "initialize":
            self.applied_at = None
        else:
            self.state = "align" if self.target_id is not None else "search"
        self.command = Command()
        self.candidate_id, self.lock_count, self.align_count = None, 0, 0
        self.last_stamp = None
        self.started = self.last_seen = self.not_before = now
        self.reason = "避边结束，等待新图像重新确认同一目标"

    def _missing(self, now, reason):
        self.command = Command()
        self.align_count = 0
        if self.target_id is not None:
            self.state, self.reason = "lost", reason
            if now - self.last_seen >= self.cfg["lost_timeout_s"]:
                return self.fail("锁定目标丢失超时，不自动更换目标", now)
        else:
            self.candidate_id, self.lock_count = None, 0
            self.reason = reason
        return self.command

    def tick(self, frame, now):
        if self.done:
            return Command()
        if self.state == "initialize":
            if self.applied_at is None or now - self.applied_at < self.prepare_s:
                return Command(support="stowed")
            self.state, self.started = "search", now
        cfg = self.cfg
        if self.target_id is None and now - self.started >= cfg["search_timeout_s"]:
            return self.fail("搜索超时，未确认允许靠近的方块", now)
        if (frame is None or not math.isfinite(frame.timestamp) or frame.timestamp < self.not_before
                or not 0 <= now - frame.timestamp <= cfg["max_frame_age_s"]):
            return self._missing(now, "视觉数据尚未到达或已过期，停车")
        if self.last_stamp is not None and frame.timestamp < self.last_stamp:
            return self.fail("视觉时间戳倒退", now)
        if frame.timestamp == self.last_stamp:
            return self.command  # 一帧只累计一次确认次数
        self.last_stamp = frame.timestamp
        valid = {}
        for p in frame.positions:
            if p.target_id not in cfg["target_ids"] or p.kind != "block":
                continue
            if p.target_id in valid:
                return self.fail("重复目标身份，不能确定方块", now)
            if (len(p.position_m) != 3 or len(p.raw_position_m) != 3
                    or not all(math.isfinite(v) for v in p.position_m + p.raw_position_m)
                    or p.position_m[2] <= 0 or p.raw_position_m[2] <= 0):
                continue
            valid[p.target_id] = p
        if self.target_id is None:
            if not valid:
                self.candidate_id, self.lock_count = None, 0
                self.state, self.reason = "search", "原地左转搜索允许的方块"
                self.command = Command(WheelCommand(-cfg["search_speed"], cfg["search_speed"]))
                return self.command
            # 候选仍可见时保持候选，防止两个相近目标在确认期间来回切换。
            candidate = valid.get(self.candidate_id) or min(
                valid.values(), key=lambda p: (p.position_m[2], p.target_id))
            self.lock_count = self.lock_count + 1 if candidate.target_id == self.candidate_id else 1
            self.candidate_id = candidate.target_id
            self.state, self.reason, self.command = "confirm", "停车确认同一方块", Command()
            if self.lock_count < cfg["lock_frames"]:
                return self.command
            self.target_id = candidate.target_id
            self.state = "align"
        target = valid.get(self.target_id)
        if target is None:
            return self._missing(now, "锁定目标不可见，停车等待同一目标")
        self.last_seen = now
        if self.state == "lost":
            self.state = "align"
        x, _, z = level_position(target.position_m, cfg['camera_pitch_deg'])
        raw = level_position(target.raw_position_m, cfg['camera_pitch_deg'])
        if z <= 0 or raw[2] <= 0:
            return self._missing(now, '目标不在车头前方，停车')
        angle = math.degrees(math.atan2(x, z))
        return self._drive_to_target(z, raw[2], angle, now)

    def _drive_to_target(self, z, raw_z, angle, now):
        """距离策略可替换；搜索、身份锁定和失视停车由 tick 共用。"""
        cfg = self.cfg
        # 原值也参与近距离停车，防止平滑滞后让车辆继续前冲。
        if min(z, raw_z) <= cfg["stop_distance_m"]:
            if abs(angle) > cfg["align_exit_deg"]:
                return self.fail("方块已近但偏角过大，停止重新检查", now)
            self.state, self.reason, self.command = "complete", "到达设定距离，停车", Command()
            return self.command
        if self.state == "approach" and abs(angle) > cfg["align_exit_deg"]:
            self.state, self.align_count = "align", 0
        if self.state != "approach":
            self.state = "align"
            self.align_count = self.align_count + 1 if abs(angle) <= cfg["align_enter_deg"] else 0
            if self.align_count >= cfg["aligned_frames"]:
                self.state = "approach"
            elif abs(angle) <= cfg["align_enter_deg"]:
                self.command = Command()
                self.reason = "停车确认水平对准"
                return self.command
        turn = max(-cfg["turn_speed"], min(cfg["turn_speed"], cfg["turn_gain"] * angle))
        forward = 0
        if self.state == "approach":
            forward = min(cfg["forward_speed"], max(cfg["min_forward_speed"],
                          cfg["forward_gain"] * (z - cfg["stop_distance_m"])))
            turn = max(-forward, min(forward, turn))
        # x向右：左轮更快；共享硬件层负责电机实际安装方向。
        left, right = forward + turn, forward - turn
        scale = max(1.0, abs(left) / 1023, abs(right) / 1023)
        self.command = Command(WheelCommand(round(left / scale), round(right / scale)))
        self.reason = "目标={} 前方距离={:.3f}m 偏角={:.1f}度".format(self.target_id, z, angle)
        return self.command
