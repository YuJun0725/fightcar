# FightCar 格斗小车

鲁班猫 Ubuntu 实车控制、Windows 调试工具与 3D 运动学仿真项目。

## 当前主线

```text
鲁班猫相机 → web_preview → 本机 HTTP 目标接口
                              ↓
match_run → corner_entry/entry_for_match → platform_entry → 登台后检查后光电
    └────────────────────────────────────────────────────→ push_test
                                                              ├─ approach_test：搜索、对准、靠近
                                                              ├─ target_selection：多块选择、锁定
                                                              └─ push_cycles / patrol_search：下一轮与无目标换位
```

识别、位置计算和电机控制都在鲁班猫上。Windows 通过 SSH 转发查看预览，不承担识别计算。`app.py` 是另行保留的旧分层框架，也是仿真使用的入口；它与当前 `match_run` 专项主线不同。

## 文件夹分工

```text
fightcar/
├── src/
│   ├── fightcar/          当前搜块推块、视觉、共用控制/保护和旧分层框架
│   ├── board/             键盘/电机/传感器诊断与独立试验
│   │   └── corner_entry/  隔离的现场摆正登台程序、依赖及标定
│   ├── desktop/           Windows 上位机、相机预览、标定和采集工具
│   └── simulation/        电脑端 3D 运动学仿真
├── config/                通用参数、相机参数、电脑端 SSH 设置
├── tools/                 电脑端备份/同步/打包工具
├── tests/
│   ├── src/               自动化测试
│   └── log/               实验数据、曲线与 LaTeX 报告
├── reference/             老师/厂商资料、比赛规则
│   └── board_baseline/    板端独有改动与实测参数的只读对照，不部署
├── stepmotor_control/     线性滑台/步进电机实验工具
├── measurements/          原始快照、实测记录、相机照片及备份，不进 Git
├── LOCAL_CHANGES.md       本轮保留/删除/改名清单及下次板端同步步骤
└── .venv-vision/ .venv-sim/ 本机运行环境，不进 Git、不部署
```

完整文件用途见 [源码索引](src/README.md)、[板端工具](src/board/README.md)、[隔离登台环境](src/board/corner_entry/README.md)、[电脑端工具](src/desktop/README.md)。

## 常用入口

| 用途 | 本地源码 | 参数 |
|---|---|---|
| 摆正登台→搜块推块 | [match_run.py](src/fightcar/match_run.py) | config/match_run.json；台上阶段还读取推块/靠近/光电配置 |
| 实际摆正、角落移位、倒车登台 | [platform_entry.py](src/board/corner_entry/platform_entry.py) | 组合入口传入参数及隔离目录 config/ |
| 搜块靠近、推行、恢复、循环 | [push_test.py](src/fightcar/push_test.py) | config/push_test.json、approach_test.json、edge_stop.json |
| 独立搜块靠近 | [approach_test.py](src/fightcar/approach_test.py) | config/approach_test.json |
| 相机识别、网页预览 | [web_preview.py](src/fightcar/vision/web_preview.py) | config/vision.json |
| 视觉围栏摆正试验 | [wall_align_test.py](src/fightcar/wall_align_test.py) | config/wall_align_test.json |
| 前光电先确认再停 | [edge_confirm_first.py](src/board/edge_confirm_first.py) | 原 drop.py，常量及 edge_stop.json |
| 前光电先停再复核 | [edge_stop_first.py](src/board/edge_stop_first.py) | 原 drop_copy.py，常量及 edge_stop.json |
| 固定出发位冲台 | [launch_enter.py](src/board/launch_enter.py)、[launch_sensor.py](src/board/launch_sensor.py) | 共用 fightcar/launch_test.py；不被 match_run 调用 |
| 最早前后测距曲线摆正 | [align_test.py](src/fightcar/align_test.py) | config/align_test.json；隔离目录也有现场副本 |
| 键盘遥控 | [keyboard_car.py](src/board/keyboard_car.py) | --speed、--spin-speed 等命令行参数 |
| Windows 相机与标定 | [电脑端说明](src/desktop/README.md) | 双击对应 .cmd |
| 3D 仿真 | [仿真说明](src/simulation/README.md) | config/simulation.json；复用旧 app 框架 |

## 搜索模式统一切换

`push_test`、`approach_test`、`match_run` 都支持 `--search-mode step`（分段转停）或 `--search-mode continuous`（连续自转）。省略时读取 approach_test.json 的 search_mode，当前通用配置是 step。命令行仅覆盖本次运行，不写回文件。

板端更新到本轮版本后，常用命令如下。相机服务与运动程序分别占一个终端：

```bash
cd ~/hsy/ceshi
.venv-vision/bin/python -m fightcar.vision.web_preview --camera 0
```

```bash
cd ~/hsy/ceshi
# 从台下摆正登台，再推块
sudo python3 -m fightcar.match_run --hardware --speed 400 --push-speed 400 --search-mode step
# 已在台上，独立循环推块，连续搜索
sudo python3 -m fightcar.push_test --hardware --loop --speed 400 --push-speed 400 --search-mode continuous
```

`match_run` 默认从台下开始，登台期间不读后 IO4/IO6；停车后确认后光电再进入推块。已在台上使用 `--start-on-platform`。两路后光电检测到近处表面不等于绝对证明已登台，出发区也可能出现相同电平。

## 电脑验证与部署

在 Windows 项目根目录先运行流程模拟：

```powershell
$env:PYTHONPATH = "src"
py -3 -B -m fightcar.match_run
```

3D 仿真双击 [启动3D仿真.cmd](src/desktop/启动3D仿真.cmd)。两个实验边缘脚本和 launch_enter/launch_sensor 默认会访问真实硬件，不用于电脑流程模拟。

同步按明确清单选目标，默认 motor 是旧遥控，不是比赛组合流程：

```powershell
py -3 tools/board_dev.py deploy --target match --dry-run
py -3 tools/board_dev.py deploy --target vision --dry-run
py -3 tools/board_dev.py deploy --target diagnostics --dry-run
```

`--dry-run` 不联网、不控制电机。实际部署前见 [LOCAL_CHANGES.md](LOCAL_CHANGES.md)。当前板端尚未应用本轮改名和清理；本地通用源码/配置与现场版本存在已记录差异，不能整目录覆盖。

同步不上传桌面、仿真、测试、照片、原始记录或参考资料。已有不同的标定、厂商接口、主轮向/发送器和隔离登台依赖会保留并列为 preserved，随后按现场版本合并。工具不会自动删除板端旧文件。

## 其他说明

- 左右两组电机由驱动器 ID 1、2 控制。速度是开环控制值，不是实测 RPM；当前未接入编码器反馈。
- 当前实车没有支撑爪舵机，旧框架/仿真保留的支撑爪功能不能直接作为本车配置使用。
- [实机只读对照](reference/board_baseline/README.md) 保留现场不同的轮向、调度、跟随和视觉版本，供下次连接比较；完整原始快照位于 measurements/board_snapshots/，不进入 Git。
- 整理版位于 GitHub 的 `cleanup/20261201` 分支，尚未合并队友的 main；未部署或启动真实相机、电机。Git 版本对比与保留/删除清单见 LOCAL_CHANGES.md。
