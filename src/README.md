# 项目源码

小车当前使用的程序，按运行平台分为开发板端和 Windows 端。

| 文件或目录 | 功能 |
|---|---|
| [board/](<board/README.md>) | 鲁班猫 Ubuntu 程序：运动计算、键盘控制、电机服务、传感器采集和厂商接口。 |
| [desktop/](<desktop/README.md>) | Windows 上位机：小车操作，以及独立的传感器实验、绘图和数据分析。 |

运动计算与方向映射集中在 `board/keyboard_car.py`，服务端复用这些函数。

## 视觉测试

[相机启动、双类检测和方块续跟](fightcar/vision/README.md) · [识别并靠近小车](fightcar/CAR_APPROACH_TEST.md)

### 纯视觉推块（仅限开阔平地）

在鲁班猫上先开启带 `--block-fusion` 的 8085 相机服务。进入 `~/hsy/ceshi` 后运行

```bash
sudo python3 -m fightcar.push_test --hardware --yolo-bridge --vision-only --speed 400 --push-speed 400 --push-s 0.5
```

`--vision-only` 跳过 ADC/IO 初始化、光电和台面判断。搜不到目标时仍会巡逻前进。对准后通过 AprilTag 复核，再直推指定秒数，默认 0.5 秒，单轮停车且不后退。直推期间画面过期会停车。去掉 `--hardware` 可模拟。恢复原有触边模式时同时去掉 `--vision-only` 和 `--push-s`。

巡逻中画面过期会停车。收到停稳后采集的新画面才恢复剩余动作，等待上限由 config/push_test.json 中的 patrol_frame_wait_s 控制，默认 1.5 秒。
