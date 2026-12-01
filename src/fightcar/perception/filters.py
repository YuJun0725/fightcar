"""四路测距 ADC 的实时因果滤波；不等待新样本，不修改原始快照。"""

from collections import deque
from statistics import mean, median

from fightcar.config import distance_filter_config


class DistanceFilter:
    def __init__(self, sensors):
        self.options = distance_filter_config(sensors)
        self.history = [deque(maxlen=self.options["window"]) for _ in range(4)]
        self.smoothed = [None] * 4
        self.last_stamp = None

    def reset(self):
        for history in self.history:
            history.clear()
        self.smoothed = [None] * 4
        self.last_stamp = None

    def update(self, values, timestamp):
        """values 顺序为前右后左。窗口未满时使用已有样本，首帧直接输出。"""
        if len(values) != 4:
            raise ValueError("测距滤波需要前右后左四路数据")
        if self.last_stamp is not None:
            elapsed = timestamp - self.last_stamp
            if elapsed <= 0 or elapsed > self.options["reset_after_s"]:
                self.reset()  # 长采样空档后不混入旧状态；同时间帧也不重复累计。
        self.last_stamp = timestamp
        method = self.options["method"]
        if method == "none":
            return tuple(values)
        result = []
        for index, value in enumerate(values):
            if method == "ema":
                previous = self.smoothed[index]
                alpha = self.options["alpha"]
                filtered = value if previous is None else alpha * value + (1 - alpha) * previous
                self.smoothed[index] = filtered
            else:
                self.history[index].append(value)
                function = median if method == "median" else mean
                filtered = function(self.history[index])
            result.append(filtered)
        return tuple(result)
