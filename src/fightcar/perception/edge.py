"""四角光电触发解码及前后灰度锁存保护；避让动作由独立行为生成。"""

from fightcar.config import edge_photo_config

EDGE_CORNERS = ("front_left", "front_right", "rear_right", "rear_left")


def photo_edges(snapshot, sensors):
    cfg = edge_photo_config(sensors)
    if cfg is None:
        raise ValueError("靠近任务必须配置 sensors.edge_photo 的四角通道和触发电平")
    return tuple(snapshot.io[ch] == cfg["active_level"] for ch in cfg["channels"])


class EdgeGuard:
    def __init__(self, config):
        self.cfg = config["sensors"]
        self.ready = False
        self.since = None
        self.reason = None

    def update(self, snapshot, now):
        values = tuple(snapshot.adc[ch] for ch in self.cfg["gray_channels"])
        if self.reason:
            return False
        if not self.ready:
            if all(v >= t for v, t in zip(values, self.cfg["gray_on"])):
                if self.since is None:
                    self.since = now
                self.ready = now - self.since >= self.cfg["confirm_s"]
            else:
                self.since = None
        elif any(v <= t for v, t in zip(values, self.cfg["gray_off"])):
            self.reason = "灰度触发边缘风险，锁存停车：{}".format(values)
        return self.ready and self.reason is None
