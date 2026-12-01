#!/usr/bin/env python3
import time

from uptech import UpTech


def main():
    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        raise RuntimeError(f"打开 ADC/IO 接口失败，返回值 {status}")

    try:
        while True:
            values = [up.ADC_Get_Channel(channel) for channel in range(9)]
            print(
                "  ".join(f"ADC{channel}={value:>5}" for channel, value in enumerate(values)),
                flush=True,
            )
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n已停止读取 ADC")
    finally:
        up.ADC_IO_Close()


if __name__ == "__main__":
    main()