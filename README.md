# FightCar 格斗小车

基于鲁班猫 Ubuntu 开发板的四轮格斗小车。比赛程序用 YOLO 识别车和方块，用 AprilTag 确认方块身份和位置，并结合光电、灰度传感器处理触边。项目也保留键盘遥控、Windows 上位机和传感器实验。

## 从哪里开始

| 要做什么 | 入口 |
|---|---|
| 在台上测试连续跟车、推车和推块 | [相机启动、比赛命令、调参和日志](src/fightcar/vision/README.md) |
| 只看识别结果和建议轮速 | [独立跟车测试](src/fightcar/CAR_APPROACH_TEST.md)中的 `--observe` |
| 查找行为代码或传感器保护逻辑 | [程序分工](src/README.md) |
| 核对板端配置或同步代码 | [配置索引](config/README.md) · [部署工具](tools/README.md) |
| 手动开车 | [SSH 键盘控制](#方式一ssh-键盘控制) · [Windows 上位机](#方式二windows-上位机控制) |

**实车调试**　台上测试使用 `push_test --match-protection`。独立的 `car_approach_test --hardware` 和纯视觉推块没有防掉台保护，仅限平地。每次只运行一个电机控制程序。

## 小车组成

| 部分 | 说明 |
|---|---|
| 主控 | 鲁班猫开发板，运行 Ubuntu 和 Python 控制程序 |
| 底盘 | 四个电机，左右两侧各两个电机 |
| 驱动 | 两个驱动器，每个负责一侧电机；软件默认左侧 ID 1、右侧 ID 2 |
| 操作端 | Windows 电脑，通过 SSH 终端或图形上位机控制 |
| 硬件接口 | 板端厂商库 `libuptech.so` 及 Python 接口 |

小车通过左右两侧的速度差实现转向。当前采用开环控制，没有接入轮速反馈；程序中的速度是驱动控制值，不能直接当作 RPM。电机完整型号和驱动器实物型号仍待确认，参考资料中的驱动器说明为 BDMC1203。

## 控制功能

目前程序提供以下功能：

- 前进、后退和停车。
- 原地向左、向右旋转，旋转速度可独立设置。
- 按设定半径向前转弯，可调整轮距和转弯半径。
- 运行中调整行驶速度、旋转速度和转弯参数。
- 松键超时、换向、断线和程序退出时请求停车。
- 在电脑上使用模拟模式体验上位机操作。

转弯半径由左右轮控制值估算，实际轨迹会受轮距、地面摩擦和电机差异影响。

## 使用前准备

实车控制需要开发板已安装配套厂商库，并能通过 SSH 登录。连接参数保存在 [config/board.json](config/board.json)，当前为 `bcsh@192.168.3.88`，板端代码目录为 `~/hsy/ceshi`。

以下遥控命令按板端四个脚本已放入该目录编写；若复制的是整个项目，请先进入项目的 `src/board/`。首次测试应架空车轮，键盘控制、上位机服务和单路电机测试每次只运行一个。

## 方式一：SSH 键盘控制

在 Windows 终端连接开发板：

```powershell
ssh bcsh@192.168.3.88
```

进入板端程序目录并启动：

```bash
cd ~/hsy/ceshi
sudo python3 keyboard_car.py --speed 300 --spin-speed 200
```

按住动作键控制小车，按键含义如下：

| 按键 | 功能 |
|---|---|
| W / S 或 ↑ / ↓ | 前进 / 后退 |
| A / D 或 ← / → | 原地左旋 / 右旋 |
| J / L | 按设定半径向前左转 / 右转 |
| 空格 | 停车 |
| + / - | 增大 / 减小行驶速度 |
| R / F | 增大 / 减小旋转速度 |
| [ / ] | 减小 / 增大转弯半径 |
| Q 或 Ctrl+C | 退出并尝试停车 |

终端模式约 0.6 秒没有收到动作按键后请求停车。行驶和旋转速度范围均为 1～1023；默认轮距 0.30 m、半径 0.50 m 为示例值，使用时应按实际小车调整。

## 方式二：Windows 上位机控制

1. 在 Windows 终端建立 SSH 隧道：

   ```powershell
   ssh -L 8765:127.0.0.1:8765 bcsh@192.168.3.88
   ```

2. 在该 SSH 终端中启动板端服务，保持终端打开：

   ```bash
   cd ~/hsy/ceshi
   sudo python3 motor_server.py
   ```

3. 在 Windows 另一个终端进入项目根目录，启动上位机：

   ```powershell
   py -3 src/desktop/windows_client.py
   ```

也可双击 `src/desktop/启动上位机.cmd`。在窗口中连接 `127.0.0.1:8765`，即可操作方向按钮，实时设置行驶速度、旋转速度、轮距和半径。上位机通过 SSH 隧道发送指令，由开发板计算左右轮控制值并调用电机接口。

## 电脑模拟

在项目根目录打开两个 Windows 终端，分别运行：

```powershell
py -3 src/board/motor_server.py --simulate
```

```powershell
py -3 src/desktop/windows_client.py
```

上位机连接 `127.0.0.1:8765`，可检查操作界面和指令通信。模拟模式不加载电机库，也不控制真实电机。

## 传感器实验软件

独立实验上位机支持光电开关、距离和灰度传感器的多通道采集、实时曲线、静态点统计、运动标记、距离标定、历史对比及 CSV/PNG 保存。实验类型对应[传感器测试方案](tests/传感器测试方案.md)中的十二项测试。

电脑上体验模拟采集：

```powershell
py -3 -m pip install -r src/desktop/requirements.txt
py -3 src/desktop/sensor_client.py --simulate
```

实物采集使用独立的 `sensor_server.py` 与 SSH 隧道端口 8766；轨道由用户手动操作，软件计算的位置会标明“估计”。部署及操作步骤见 [Windows 上位机说明](src/desktop/README.md)。默认实验记录在按需生成的 `measurements/`，不提交 Git。

## 相关说明

- [传感器测试方案](tests/传感器测试方案.md)：光电开关、距离和灰度传感器的测试、标定与数据分析。
- [程序总览](src/README.md)：鲁班猫程序与 Windows 上位机的分工。
- [连接配置](config/README.md)：开发板地址、SSH 端口和代码目录。
- [开发工具](tools/README.md)：代码同步、快照与打包工具。
- [参考资料](reference/README.md)：实验指导、接线资料、驱动器手册和老师示例。
