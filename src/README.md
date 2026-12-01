# 项目源码

`simulation/` 是电脑端3D运动学仿真，入口为 `python -m simulation` 或 `python -m fightcar.app --sim3d`。启动脚本在 `desktop/启动3D仿真.cmd`，配置在 `config/simulation.json`；这一目录及可选3D依赖不上传开发板。[说明](simulation/README.md)

小车程序按自主比赛、原有板端调试和 Windows 上位机分开。

| 文件或目录 | 功能 |
|---|---|
| [fightcar/](fightcar/README.md) | 比赛包。近期实车组合入口 `match_run.py`；早期分层框架与仿真入口 `app.py`。两套流程和配置需区分。 |
| [fightcar/follow.py](fightcar/follow.py) | 独立持续跟随入口；`behaviors/follow_block.py`保持距离，共用原视觉主循环及灰度/四角保护。随competition同步，仿真复用同一代码。 |
| [fightcar/vision/](fightcar/vision/README.md) | AprilTag 识别和相机坐标估计，供独立测试及可选靠近任务使用。 |
| [fightcar/target_selection.py](fightcar/target_selection.py) | 实车推块的最近方块选择与编号锁定；丢失后不自动换到其他同ID块。 |
| [fightcar/push_cycles.py](fightcar/push_cycles.py) | 推块外层循环：完成退回后确认台内、转向，并使用新画面重新选块。 |
| [fightcar/patrol_search.py](fightcar/patrol_search.py) | 搜索无目标时短移换位，巡逻前进和转向检查前光电并处理触边。 |
| [board/](<board/README.md>) | 板端共享电机模块、厂商接口，以及键盘控制、电机服务和传感器采集入口。 |
| [desktop/](<desktop/README.md>) | 电脑端上位机、传感器实验、相机预览与标定；全部不上传鲁班猫。 |

运动计算、安装方向映射和停车发送集中在 [board/motor_control.py](board/motor_control.py)。键盘入口、遥控服务与比赛控制层都直接使用它，比赛程序与遥控服务均不导入键盘入口。共享模块不依赖界面、比赛行为或厂商动态库，硬件对象由调用者提供。后续自主行为放在 `fightcar/behaviors/`。

## 实车专项测试入口

`push_test`、`approach_test`、`match_run` 均支持 `--search-mode step`（分段）或 `--search-mode continuous`（连续）；省略时读取 `config/approach_test.json.search_mode`。统一使用原入口，不再单独部署连续版。

独立围栏视觉摆正：`fightcar.wall_align_test`，配置 `config/wall_align_test.json`，部署目标 `wall_align`。自己占用摄像头，只使用图像边线角度；默认观察，`--hardware` 才原地转动。算法在 `vision/wall_line.py`，不读取灰度、光电或测距。

组合入口为 `python3 -m fightcar.match_run --hardware --speed 300 --push-speed 300`。默认按台下出发，调用隔离目录中现有 `platform_entry.py`，登台期间不读后光电；登台停车后确认 IO6/IO4 再进入循环推块。只有显式 `--start-on-platform` 才跳过登台。没有灰度判断；先保持相机预览运行。`match_run --hardware --measure`只读后光电，检测到近处表面不等于已在台上。

`platform_entry.py` 已从板端原 corner_simple_copy.py 的校验快照整理到本地 src/board/corner_entry，仅改名并增加说明。部署到隔离 corner_entry/，隔离依赖、方向映射和标定也已按原目录恢复；同步时保留已有不同的现场版本，不能用通用同名依赖直接覆盖。板端改名及入口更新尚待同步。

| 入口 | 运行位置 | 用途 |
|---|---|---|
| [board/sensor_server.py](board/sensor_server.py) | 鲁班猫 | 为电脑上的采集工具提供实时 ADC 和 IO。 |
| [board/edge_confirm_first.py](board/edge_confirm_first.py) | 鲁班猫 | 原 drop.py，前光电先确认后停车的独立测试；本地已整理，板端待重命名。 |
| [board/edge_stop_first.py](board/edge_stop_first.py) | 鲁班猫 | 原 drop_copy.py，先停车再复核、后退检查后光电的独立测试；本地已整理，板端待重命名。 |
| [desktop/sensor_status.py](desktop/sensor_status.py) | Windows | 检查传感器通道，按场景保存三秒原始读数。 |
| [desktop/gray_radius.py](desktop/gray_radius.py) | Windows | 手推测台面灰度，按尺量半径记录前、后灰度。 |
| [fightcar/align_test.py](fightcar/align_test.py) | 鲁班猫 | 台下摆正专项。`--measure` 看读数，`--survey` 分组测距，`--curve` 按标定曲线摆正。配套参数在 [config/align_test.json](../config/align_test.json)。 |
| [fightcar/match_run.py](fightcar/match_run.py) | 鲁班猫 | 后光电状态判定、原摆正登台与视觉推块的组合入口；配置match_run.json。 |
| [board/corner_entry/entry_for_match.py](board/corner_entry/entry_for_match.py) | 鲁班猫corner_entry目录 | 调用原platform_entry.run并用后光电确认登台结果，保持隔离轮向/标定。 |
| [board/corner_entry/platform_entry.py](board/corner_entry/platform_entry.py) | 鲁班猫 corner_entry/ | 当前测距定位、摆正和倒车登台动作，原名 corner_simple_copy.py。 |
| [fightcar/climb_after_align.py](fightcar/climb_after_align.py) | 鲁班猫 | 实车专项串联曲线摆正、拉开助跑距离、车尾先冲台和灰度停车确认。登台参数见 [config/climb_after_align.json](../config/climb_after_align.json)。 |
| [fightcar/corner_entry.py](fightcar/corner_entry.py) | 鲁班猫 | 六路测距判断直边、尖角和外围墙，沿边移位后复用车尾摆正和登台。 |
| [fightcar/distance_check.py](fightcar/distance_check.py) | 鲁班猫 | 只读对照双前低位 ADC、换算距离、中值距离及两路距离差。 |
| [fightcar/edge_stop.py](fightcar/edge_stop.py) | 鲁班猫 | 默认触边锁存停车，`--reverse` 倒车时用两只后光电。前进时可用 `--recover` 进入倒车转向流程。 |
| [fightcar/patrol.py](fightcar/patrol.py) | 鲁班猫 | 台上循环直行，读到深色台边后停车、短倒车、转向，再继续巡逻。 |
| [fightcar/approach_test.py](fightcar/approach_test.py) | 鲁班猫 | 读取正在运行的相机预览，逆时针搜索 ID 0、对准并靠近，在距方块中心 50 cm 时停车。 |
| [fightcar/selective_push_test.py](fightcar/selective_push_test.py) | 鲁班猫 | 独立台上偏边短推试验，只选择0并检查邻近1/2；不接入比赛入口，默认仅示例规划。 |
| [fightcar/push_test.py](fightcar/push_test.py) | 鲁班猫 | 独立实车推块：搜块靠近、停稳复核后直推，前 IO2/IO1 任一路触边停车并短退；全程不判断灰度。 |
| [fightcar/vision/web_preview.py](fightcar/vision/web_preview.py) | 鲁班猫采集、Windows 浏览器查看 | 采集/识别双线程预览，保留最新帧，显示AprilTag和中心距离，可下载标定原图。 |
| [desktop/camera_calibration.py](desktop/camera_calibration.py) | Windows | 棋盘格标定，可直接采集或导入鲁班猫的原始照片。 |

实验数据按用途放在 `measurements/sensor_channel_map/`、`measurements/gray_radius/` 和 `measurements/alignment/`。专项入口和使用方法见 [Windows 工具](desktop/README.md)及 [鲁班猫调试](board/README.md)。

## 哪些代码部署到鲁班猫

同步按 [tools/board_dev.py](../tools/board_dev.py) 中明确列出的文件进行，不递归复制源码目录。新增运行依赖时，需要同时更新清单和部署测试。

| 同步目标 | 板端用途及范围 |
|---|---|
| `competition` | 自主比赛主程序、硬件/感知/控制/行为模块，共享电机接口及 `config/robot.json`；不带独立视觉和旧遥控入口 |
| `vision` | 独立 AprilTag 识别、浏览器预览、位姿计算、配置读取、`config/vision.json` 及视觉依赖清单 |
| `match` | 推块依赖及组合入口、两份同源平台状态模块、隔离登台衔接脚本；含完整隔离登台运行依赖；保留已有不同的现场版本 |
| `selective_test` | 独立偏边短推入口、保守几何模块、配置及共享轮控/IO；相机服务独立运行 |
| `motor`（默认） | 键盘控制、遥控服务、单路电机诊断和共享电机接口，按旧布局平铺 |
| `sensor` | 传感器采集服务及厂商接口 |
| `align` | 台下摆正专项、共享轮控依赖和 `config/align_test.json`，用于独立实车测试 |
| `auto_climb` | 摆正后倒车上台入口、摆正和轮控依赖，以及两份专项配置 |
| `corner_entry` | `auto_climb` 清单，加六路定位入口与独立配置 |
| `edge_stop` / `patrol` | 前进、倒车防掉台与台上巡逻专项，带共享轮控、灰度和光电接口以及两份参数 |
| `approach_test` | 靠近专项、共用轮控和防掉台参数。相机端使用 `vision` 目标。 |
| `push_test` | `approach_test` 依赖，加实车推块入口、光电确认、目标选择与 `config/push_test.json`；相机仍由 `vision` 独立运行。 |
| `diagnostics` | 独立光电/启动试验、ADC/IO检查、日志与共用接口；不带旧删除入口 |
| `wall_align` | 独立视觉围栏摆正、图像边线检测与相机采集依赖；自己占用相机。 |

`desktop/`、根目录 `tools/`、`tests/`、`reference/`、`measurements/`、虚拟环境和缓存均不随代码部署。`config/board.json` 供电脑端连接工具使用。通过 `--dry-run` 可以查看本次上传文件，操作方法见[开发工具说明](../tools/README.md)。

