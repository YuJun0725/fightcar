"""基于老师示例的高低传感器组合；没有角度或位置的精确测量。"""

from fightcar.models import DIRECTIONS, Observation
from fightcar.perception.filters import DistanceFilter


class PlatformPerception:
    def __init__(self, config):
        self.config = config["sensors"]
        self.gray_high = [False, False]
        self.distance_filter = DistanceFilter(self.config)

    def observe(self, snapshot):
        cfg = self.config
        for index, channel in enumerate(cfg["gray_channels"]):
            value = snapshot.adc[channel]
            if value >= cfg["gray_on"][index]:
                self.gray_high[index] = True
            elif value <= cfg["gray_off"][index]:
                self.gray_high[index] = False
        count = sum(self.gray_high)
        platform = ("below", "partial", "on")[count]
        photo = tuple(snapshot.io[channel] == cfg["photo_active_level"]
                      for channel in cfg["photo_channels"])
        distance_adc = self.distance_filter.update(
            tuple(snapshot.adc[channel] for channel in cfg["distance_channels"]), snapshot.timestamp)
        wall = tuple(value >= threshold for value, threshold
                     in zip(distance_adc, cfg["wall_thresholds"]))
        candidates = tuple(direction for i, direction in enumerate(DIRECTIONS)
                           if photo[i] and not wall[i])
        # 前后对称：前进端看到低台阶，侧面光电清空，另一端看到外围栏。
        # 两相邻光电仍触发时不能开始登台；不能由此保证绝对垂直台边。
        aligned = None
        if not photo[1] and not photo[3] and not wall[1] and not wall[3]:
            if "front" in candidates and wall[2]:
                aligned = "front"
            elif "rear" in candidates and wall[0]:
                aligned = "rear"
        return Observation(platform, candidates,
                           tuple(d for d, detected in zip(DIRECTIONS, wall) if detected),
                           aligned, distance_adc)
