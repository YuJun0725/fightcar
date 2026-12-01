"""推行单轮调度：灰度保护 > 光电停车/退回 > 同一方块视觉控制。"""

import time

from fightcar.behaviors.push_block import PushBlockBehavior
from fightcar.control.safety import validate_snapshot
from fightcar.models import Command
from fightcar.perception.edge import EdgeGuard, photo_edges


class PushTask:
    def __init__(self, config, source, target_id, now, clock=time.monotonic, guard=None):
        self.config, self.source, self.clock = config, source, clock
        self.behavior = PushBlockBehavior(config, target_id, now)
        self.guard = guard if guard is not None else EdgeGuard(config)
        self.allowed = False

    def tick(self, snapshot, now):
        self.allowed = self.guard.update(snapshot, now)
        hits = photo_edges(snapshot, self.config['sensors'])
        if self.guard.reason:
            return self.behavior.fail(self.guard.reason, now)
        if not self.allowed:
            if any(hits):
                return self.behavior.fail('推行开始前已触边，停车检查', now)
            return Command()
        frame = None
        if not any(hits) and self.behavior.needs_vision:
            frame = self.source.latest()
            now = self.clock()
            validate_snapshot(snapshot, now, self.config)
        return self.behavior.tick(frame, hits, now)

    def mark_applied(self, now):
        if self.allowed:
            self.behavior.mark_applied(now)
