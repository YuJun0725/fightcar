"""只读监测 ADC7、ADC8，并按 5 秒窗口汇总原始读数。"""

from statistics import mean, pstdev
import time


CHANNELS = (7, 8)
SAMPLE_INTERVAL_S = 0.2
WINDOW_S = 5.0


def main():
    from uptech import UpTech

    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        print(f"打开 ADC/IO 失败 · 返回值 {status}", flush=True)
        return 1

    try:
        print("实时读取 ADC7、ADC8 · 每 5 秒汇总均值和总体标准差 · Ctrl+C 退出", flush=True)
        front_samples, rear_samples = [], []
        window_end = time.monotonic() + WINDOW_S
        while True:
            adc = up.ADC_Get_All_Channel()
            front, rear = adc[CHANNELS[0]], adc[CHANNELS[1]]
            sampled_at = time.monotonic()
            while sampled_at >= window_end:
                if front_samples:
                    print(
                        f"5 秒统计 · {len(front_samples)} 个样本"
                        f" · ADC7 均值 {mean(front_samples):.2f}，标准差 {pstdev(front_samples):.2f}"
                        f" · ADC8 均值 {mean(rear_samples):.2f}，标准差 {pstdev(rear_samples):.2f}",
                        flush=True,
                    )
                else:
                    print("5 秒统计 · 无样本", flush=True)
                front_samples.clear()
                rear_samples.clear()
                window_end += WINDOW_S

            front_samples.append(front)
            rear_samples.append(rear)
            print(f"{time.strftime('%H:%M:%S')}  ADC7={front}  ADC8={rear}", flush=True)
            time.sleep(min(SAMPLE_INTERVAL_S, max(0.0, window_end - time.monotonic())))
    except KeyboardInterrupt:
        print("\n已停止监测", flush=True)
    finally:
        up.ADC_IO_Close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
