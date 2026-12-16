import time
import csv
from datetime import datetime
from uptech import UpTech

ADC_CHANNEL = 8
SAMPLE_INTERVAL = 0.05  # 目标采样间隔 50 ms

# 根据启动时间自动命名文件
filename = "ir_sensor_{}.csv".format(
    datetime.now().strftime("%Y%m%d_%H%M%S")
)

up = UpTech()
up.ADC_IO_Open()

start_time = time.time()

try:
    with open(filename, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "timestamp",
            "elapsed_time_s",
            "adc_channel",
            "adc_value"
        ])

        print("开始记录红外传感器数据，按 Ctrl+C 结束")
        print("保存文件：{}".format(filename))

        while True:
            timestamp = datetime.now().isoformat(
                timespec="milliseconds"
            )
            elapsed = time.time() - start_time
            adc_value = up.ADC_Get_Channel(ADC_CHANNEL)

            writer.writerow([
                timestamp,
                "{:.3f}".format(elapsed),
                ADC_CHANNEL,
                adc_value
            ])

            f.flush()

            print("{} | {:.3f}s | ADC{}={}".format(
                timestamp, elapsed, ADC_CHANNEL, adc_value
            ))

            time.sleep(SAMPLE_INTERVAL)

except KeyboardInterrupt:
    print("\n采集结束")
finally:
    print("数据已保存至：{}".format(filename))import time
import csv
from datetime import datetime
from uptech import UpTech
ADC_CHANNEL = 8
SAMPLE_INTERVAL = 0.05  # 采样间隔 50 ms，约 20 Hz

filename = "ir_sensor_data.csv"

up = UpTech()
up.ADC_IO_Open()

start_time = time.time()

try:
    with open(filename, "w", newline="") as f:
        writer = csv.writer(f)

        # 表头
        writer.writerow([
            "timestamp",
            "elapsed_time_s",
            "adc_channel",
            "adc_value"
        ])

        print("开始记录红外传感器数据，按 Ctrl+C 结束")
        print("保存文件：{}".format(filename))

        while True:
            timestamp = datetime.now().isoformat(
                timespec="milliseconds"
            )
            elapsed = time.time() - start_time

            adc_value = up.ADC_Get_Channel(ADC_CHANNEL)

            writer.writerow([
                timestamp,
                "{:.3f}".format(elapsed),
                ADC_CHANNEL,
                adc_value
            ])

            # 定期刷新，避免意外退出时丢失太多数据
            f.flush()

            print(
                "{} | elapsed={:.3f}s | ADC{}={}".format(
                    timestamp, elapsed, ADC_CHANNEL, adc_value
                )
            )

            time.sleep(SAMPLE_INTERVAL)

except KeyboardInterrupt:
    print("\n采集结束")

finally:
    print("数据文件：{}".format(filename))
