"""实时记录 ADC7 和 ADC8 的原始读数到 CSV。"""

import csv
from datetime import datetime
from pathlib import Path
import sys
import time

from monitor_gray import CHANNELS, SAMPLE_INTERVAL_S


OUTPUT_DIR = Path(__file__).resolve().parent


def main():
    from uptech import UpTech

    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        print(f"打开 ADC/IO 失败 · 返回值 {status}", file=sys.stderr, flush=True)
        return 1

    path = OUTPUT_DIR / datetime.now().strftime("gray_adc_%Y%m%d_%H%M%S_%f.csv")
    count = 0
    try:
        with path.open("x", encoding="utf-8", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(("timestamp", "elapsed_s", "adc7", "adc8"))
            output.flush()
            print(f"正在记录到 {path} · Ctrl+C 结束并保存", flush=True)
            start = time.monotonic()
            while True:
                adc = up.ADC_Get_All_Channel()
                elapsed = time.monotonic() - start
                timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
                adc7, adc8 = (adc[channel] for channel in CHANNELS)
                writer.writerow((timestamp, f"{elapsed:.3f}", adc7, adc8))
                output.flush()
                count += 1
                print(f"{elapsed:8.3f}s  ADC7={adc7}  ADC8={adc8}", flush=True)
                time.sleep(SAMPLE_INTERVAL_S)
    except KeyboardInterrupt:
        print(f"\n已保存 {count} 条记录 · {path}", flush=True)
    except OSError as error:
        print(f"记录结束 · {error}", file=sys.stderr, flush=True)
        return 1
    finally:
        up.ADC_IO_Close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
