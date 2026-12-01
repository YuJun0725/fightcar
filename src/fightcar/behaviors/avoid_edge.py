"""老师四角光电避边方向的非阻塞实现；未知组合停车，不执行卡台攀爬。"""

from fightcar.config import edge_avoidance_config
from fightcar.models import Command, WheelCommand

# 位：左前1、右前2、右后4、左后8。
PLANS = {1: ("back", "right"), 2: ("back", "left"),
         4: ("forward", "left"), 8: ("forward", "right"),
         3: ("back", "right"), 12: ("forward",),
         9: ("right", "forward"), 6: ("left", "forward")}


class EdgeAvoidance:
    def __init__(self, config):
        self.cfg = edge_avoidance_config(config)
        self.state = "idle"
        self.reason = "边缘光电正常"
        self.origin = 0
        self.attempts = 0
        self.applied_at = None
        self.started = 0.0
        self.clear_since = None
        self.index = 0
        self.plan = ()
        self.finished = False

    @property
    def active(self):
        return self.state != "idle"

    def _enter(self, state):
        self.state, self.applied_at, self.clear_since = state, None, None

    def fail(self, reason):
        self._enter("fault")
        self.reason = reason
        return Command()

    def mark_applied(self, now):
        if self.active and self.applied_at is None:
            self.applied_at = now

    def tick(self, hits, now):
        self.finished = False
        mask = sum(1 << i for i, hit in enumerate(hits) if hit)
        if self.state == "fault":
            return Command()
        if self.state == "idle":
            if not mask:
                return None  # 本轮由靠近行为控制
            self.attempts += 1
            if mask not in PLANS:
                return self.fail("对角/多角光电触发，方向不明确，停车检查")
            if self.attempts > self.cfg["max_attempts"]:
                return self.fail("光电避边次数超限，停止追踪")
            self.origin, self.plan, self.index, self.started = mask, PLANS[mask], 0, now
            self.reason = "光电触边，先停车再避让：" + ",".join(self.plan)
            self._enter("stop")
            return Command()
        if now - self.started >= self.cfg["timeout_s"]:
            return self.fail("光电避边超时，边缘未恢复或指令未发完")
        if mask & ~self.origin or (self.index > 0 and mask):
            return self.fail("避边中出现新的危险方向，停车检查")
        if self.state == "stop":
            if self.applied_at is None:
                return Command()
            self._enter("move")
        if self.state == "move":
            action = self.plan[self.index]
            duration = self.cfg[{"back": "retreat_s", "forward": "advance_s",
                                 "left": "turn_s", "right": "turn_s"}[action]]
            if self.applied_at is not None and now - self.applied_at >= duration:
                self._enter("settle")
                return Command()
            speed, turn = self.cfg["speed"], self.cfg["turn_speed"]
            wheels = {"back": (-speed, -speed), "forward": (speed, speed),
                      "left": (-turn, turn), "right": (turn, -turn)}[action]
            self.reason = "光电避边动作：" + action
            return Command(WheelCommand(*wheels))
        # 每个动作后停车；光电全部恢复并稳定后，才可进入下一动作或交回控制权。
        if self.applied_at is None or mask:
            self.clear_since = None
            return Command()
        if self.clear_since is None:
            self.clear_since = now
        if now - self.clear_since < self.cfg["clear_s"]:
            return Command()
        self.index += 1
        if self.index < len(self.plan):
            self._enter("stop")
            return Command()  # 停车属于stop阶段，下一轮发新动作后才能开始动作计时
        self._enter("idle")
        self.finished = True
        self.reason = "光电恢复稳定，重新确认目标"
        return Command()
