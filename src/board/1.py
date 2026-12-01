#!/usr/bin/env python3
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from statistics import median

from uptech import UpTech


CHANNELS = (1, 2, 5)
POINT_COUNT = 10
STEP_CM = 2
SAMPLES_PER_POINT = 31
SAMPLE_INTERVAL_S = 0.02


def read_start_distance():
    while True:
        try:
            distance = float(input("输入第 1 个点的实测距离（cm）："))
        except ValueError:
            print("请输入数字，例如 10。")
            continue

        if math.isfinite(distance) and distance > 0:
            return distance

        print("请输入大于 0 的有限距离。")


def sample_point(up):
    readings = {channel: [] for channel in CHANNELS}

    for _ in range(SAMPLES_PER_POINT):
        for channel in CHANNELS:
            value = up.ADC_Get_Channel(channel)
            if not isinstance(value, int) or value < 0:
                raise RuntimeError(f"ADC{channel} 读数异常：{value!r}")
            readings[channel].append(value)

        time.sleep(SAMPLE_INTERVAL_S)

    return [median(readings[channel]) for channel in CHANNELS]


def main():
    start_cm = read_start_distance()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output_path = Path(__file__).resolve().parent / f"adc_calibration_{stamp}.csv"

    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        raise RuntimeError(f"打开 ADC/IO 失败：{status}")

    try:
        with output_path.open("x", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow(["point", "distance_cm", *[f"ADC{ch}" for ch in CHANNELS]])
            file.flush()
            print(f"保存路径：{output_path}", flush=True)

            for index in range(POINT_COUNT):
                distance_cm = start_cm + index * STEP_CM
                input(
                    f"\n第 {index + 1}/{POINT_COUNT} 个点："
                    f"把目标放在 {distance_cm:g} cm，放稳后按回车采样。"
                )

                values = sample_point(up)
                writer.writerow([index + 1, distance_cm, *values])
                file.flush()

                summary = "  ".join(
                    f"ADC{channel}={value}"
                    for channel, value in zip(CHANNELS, values)
                )
                print(f"{distance_cm:g} cm  {summary}", flush=True)

        print(f"\n标定完成，已保存 {POINT_COUNT} 个点：{output_path}")
    finally:
        up.ADC_IO_Close()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n采样已结束，已写入的标定点保留在 CSV 中。")