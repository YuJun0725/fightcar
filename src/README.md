# 项目源码

小车当前使用的程序，按运行平台分为开发板端和 Windows 端。

| 文件或目录 | 功能 |
|---|---|
| [fightcar/](fightcar/vision/README.md) | 台上调度、视觉、车框跟踪与触边保护 |
| [board/](board/README.md) | 鲁班猫上的底盘、键盘控制、传感器采集与厂商接口 |
| [desktop/](desktop/README.md) | Windows 上位机和传感器实验工具 |

## 台上程序分工

| 修改内容 | 主要文件 |
|---|---|
| 启动参数、运行模式 | [push_test.py](fightcar/push_test.py) |
| 相机采集、双类推理、融合 | [car_preview.py](fightcar/vision/car_preview.py) · [block_bridge.py](fightcar/vision/block_bridge.py) |
| 视觉帧读取、方块选择 | [approach_test.py](fightcar/approach_test.py) · [target_selection.py](fightcar/target_selection.py) |
| 搜索、跟车、推块、守边切换及提前停转 | [match_push.py](fightcar/match_push.py) |
| 车框关联、连续纠偏、近距推车 | [approach_car.py](fightcar/behaviors/approach_car.py) |
| 底盘控制权、触边复核及掉台检测 | [match_platform.py](fightcar/match_platform.py) · [edge_detection_and_recovery.py](fightcar/edge_detection_and_recovery.py) · [drop_detection_and_recovery.py](board/drop_detection_and_recovery.py) |
| 轮速指令、总线调度和方向映射 | [drive.py](fightcar/control/drive.py) · [bus.py](fightcar/control/bus.py) · [motor_control.py](board/motor_control.py) |

台上流程由 `match_platform.py` 先检查掉台与触边，控制权空闲时再执行 `match_push.py` 的任务。完整赛程可从 `match_run` 一次启动，使用 `--yolo-bridge --smooth-car` 启用融合和连续跟车。单独测试台上动作使用 `push_test`。[比赛入口](fightcar/match_run.py) · [运行命令](fightcar/vision/README.md)

## 视觉测试

[相机启动、双类检测和方块续跟](fightcar/vision/README.md) · [识别并靠近小车](fightcar/CAR_APPROACH_TEST.md)

### 纯视觉推块（仅限开阔平地）

在鲁班猫上先开启带 `--block-fusion` 的 8085 相机服务。进入 `~/hsy/ceshi` 后运行

```bash
sudo python3 -m fightcar.push_test --hardware --yolo-bridge --vision-only --speed 400 --push-speed 400 --push-s 0.5
```

`--vision-only` 跳过 ADC/IO 初始化、光电和台面判断。搜不到目标时仍会巡逻前进。对准后通过 AprilTag 复核，再直推指定秒数，默认 0.5 秒，单轮停车且不后退。直推期间画面过期会停车。去掉 `--hardware` 可模拟。恢复原有触边模式时同时去掉 `--vision-only` 和 `--push-s`。

巡逻中画面过期会停车。收到停稳后采集的新画面才恢复剩余动作，等待上限由 config/push_test.json 中的 patrol_frame_wait_s 控制，默认 1.5 秒。
