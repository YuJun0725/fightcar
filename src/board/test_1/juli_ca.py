
import time
from uptech import UpTech

up = UpTech()
up.ADC_IO_Open()

# 修改成传感器实际连接的 ADC 通道
ADC_CHANNEL = 0

# 标定距离：10、20、30……80 cm
DISTANCES = list(range(10, 81, 10))

# 每个标定点采集次数
SAMPLES = 20

results = []

print("===== 红外距离传感器标定 =====")
print("测量范围：10~80 cm")
print("每隔 10 cm 标定一次")
print("请保持传感器和目标物体正对，避免晃动。\n")

try:
    for distance in DISTANCES:
        input("请将物体放在 {} cm 处，稳定后按回车开始采集...".format(distance))

        values = []

        # 等待传感器读数稳定
        time.sleep(0.5)

        for _ in range(SAMPLES):
            value = up.ADC_Get_Channel(ADC_CHANNEL)
            values.append(float(value))
            time.sleep(0.05)

        avg = sum(values) / len(values)
        minimum = min(values)
        maximum = max(values)

        results.append((distance, avg))

        print(
            "距离={} cm | 平均ADC={:.3f} | 最小值={:.3f} | 最大值={:.3f}\n".format(
                distance, avg, minimum, maximum
            )
        )

    print("\n===== 标定结果汇总 =====")
    print("距离(cm), ADC平均值")

    for distance, avg in results:
        print("{}, {:.3f}".format(distance, avg))

except KeyboardInterrupt:
    print("\n用户中止标定，已完成的数据如下：")
    for distance, avg in results:
        print("{} cm -> {:.3f}".format(distance, avg))

print("\n标定结束")
