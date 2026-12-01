"""双前低位测距对照，只读 ADC 并显示各自的厘米数及距离差。"""

import argparse
from collections import deque
import math
from pathlib import Path
from statistics import median
import sys
import time

# 同时支持 python -m 和直接执行这个文件。
if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fightcar import corner_entry as corner


def default_config():
    parent = Path(__file__).resolve().parents[1]
    deployed = parent / "config/corner_entry.json"
    return deployed if deployed.is_file() else parent.parent / "config/corner_entry.json"


def centimeters(value, status):
    if value is None:
        return status
    if math.isinf(value):
        return "远"
    return f"{value:.2f}cm"


class FrontDistances:
    def __init__(self, config, window):
        self.config = config
        self.samples = deque(maxlen=window)

    def update(self, frame):
        left, right = frame.cm["low_left"], frame.cm["low_right"]
        paired = corner.finite(left) and corner.finite(right)
        if paired:
            self.samples.append((left, right))
        else:
            self.samples.clear()
        fields = []
        for index, name in enumerate(("low_left", "low_right")):
            label = "左前" if name == "low_left" else "右前"
            value = frame.cm[name]
            raw = frame.raw[corner.NAMES.index(name)]
            channel = self.config["adc"][name]
            fields.append(f"{label} ADC{channel}={raw:4d}  "
                          f"即时={centimeters(value, frame.range_status[name])}")
        if paired:
            left, right = (median(values) for values in zip(*self.samples))
            delta = right - left
            verdict = "差值在容差内" if abs(delta) <= self.config["equal_cm"] else "差值超出容差"
            fields.append(f"中值 左={left:.2f}cm 右={right:.2f}cm  "
                          f"右减左={delta:+.2f}cm  {verdict}  配对帧={len(self.samples)}")
        else:
            fields.append("距离差待有效双路读数")
        return " | ".join(fields)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=default_config())
    parser.add_argument("--window", type=int, default=5, help="同步中值窗口，默认5帧；1为即时值")
    parser.add_argument("--samples", type=int, help="读指定帧数后退出，默认连续显示")
    args = parser.parse_args(argv)
    if not 1 <= args.window <= 31 or args.window % 2 == 0:
        parser.error("--window 须为 1～31 的奇数")
    if args.samples is not None and args.samples < 1:
        parser.error("--samples 须为正整数")
    up = None
    try:
        directory = args.config.resolve().parent
        alignment = corner.align.load(directory / "align_test.json")
        ascent = corner.climb.load(directory / "climb_after_align.json")
        cfg = corner.load(args.config, alignment, ascent)
        # 只输出绝对距离已定义的表，以免把车尾间隙显示成探头物距。
        corner.require_distance_origins(cfg, alignment)
        display = FrontDistances(cfg, args.window)
        from uptech import UpTech
        up = UpTech()
        read = corner.range_reader(up, cfg, alignment, ascent)
        status = up.ADC_IO_Open()
        if isinstance(status, int) and status < 0:
            raise OSError(f"ADC/IO 打开失败，返回 {status}")
        print(f"双前距离对照 · 配置 {args.config.resolve()} · 容差 ±{cfg['equal_cm']:g}cm", flush=True)
        print(f"显示即时距离与最近 {args.window} 帧中值 · Ctrl+C 退出", flush=True)
        for name, label in (("low_left", "左前"), ("low_right", "右前")):
            spec = cfg["calibration_overrides"].get(name, alignment["front_calibration"])
            if spec.get("distance_reference") == "rear_gap_cm":
                offset = spec["distance_offset_cm"]
                positions = [p[1] for p in spec["points"]]
                print(f"{label}参考表范围 {offset - max(positions):g}～{offset - min(positions):g}cm"
                      f" · 总间隙基准 {offset:g}cm", flush=True)
        time.sleep(.2)
        count = 0
        while args.samples is None or count < args.samples:
            started = time.monotonic()
            frame = read()
            print(display.update(frame), flush=True)
            count += 1
            time.sleep(max(0, .05 - (time.monotonic() - started)))
        return 0
    except KeyboardInterrupt:
        print("测距对照已退出", flush=True)
        return 130
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError, IndexError) as error:
        print(f"测距对照结束 · {error}", flush=True)
        return 1
    finally:
        if up is not None:
            up.ADC_IO_Close()


if __name__ == "__main__":
    raise SystemExit(main())
