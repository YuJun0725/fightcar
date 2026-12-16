"""读取车底 ADC7、ADC8 并实时显示台面状态。"""

import time


ADC7_THRESHOLD = 600
ADC8_THRESHOLD = 450
SAMPLE_INTERVAL_S = 0.2


def platform_state(adc7, adc8):
    if adc7 > ADC7_THRESHOLD and adc8 > ADC8_THRESHOLD:
        return "台上"
    if adc7 < ADC7_THRESHOLD and adc8 < ADC8_THRESHOLD:
        return "台下"
    return "状态不确定"


def main():
    from uptech import UpTech

    up = UpTech()
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        print(f"打开 ADC/IO 失败 · 返回值 {status}", flush=True)
        return 1

    try:
        print(f"台面监测 · ADC7 阈值 {ADC7_THRESHOLD} · ADC8 阈值 {ADC8_THRESHOLD} · Ctrl+C 退出", flush=True)
        while True:
            adc = up.ADC_Get_All_Channel()
            adc7, adc8 = adc[7], adc[8]
            state = platform_state(adc7, adc8)
            print(f"{time.strftime('%H:%M:%S')}  ADC7={adc7}  ADC8={adc8}  {state}", flush=True)
            time.sleep(SAMPLE_INTERVAL_S)
    except KeyboardInterrupt:
        print("\n已停止监测", flush=True)
    finally:
        up.ADC_IO_Close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
