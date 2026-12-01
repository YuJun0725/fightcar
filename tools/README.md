# 电脑端工具

在电脑上检查、同步和打包项目。

| 文件或目录 | 功能 |
|---|---|
| [board_dev.py](<board_dev.py>) | 通过 SSH 检查板端目录（check）、拉取脚本快照（pull）、备份并部署代码（deploy）或打开终端（shell）；`--dry-run` 仅做离线预览。 |
| [build_release.py](<build_release.py>) | 检查 Python 语法和 JSON，生成键盘控制、上位机、比赛和独立视觉 ZIP 包。 |

## 同步范围

登台源码现位于 `src/board/corner_entry/`，match 使用明确清单恢复完整隔离环境。diagnostics 目标包含独立光电试验、ADC/IO检查、前方标定采集、回车/光电启动冲台及日志；不会包含已决定删除的入口。

部署新增保留规则：主 board/motor_control.py、fightcar/control/drive.py，以及已有不同的隔离登台依赖/标定不会直接覆盖。需查看 preserved 并结合 [现场版本对照](../reference/board_baseline/README.md) 手动合并。连接后先按 [同步清单](../LOCAL_CHANGES.md) 核对，不自动删除远端文件。

搜索模式已并入原入口：`push_test`、`approach_test`、`match_run` 支持 `--search-mode step/continuous`，默认读取 `config/approach_test.json.search_mode`。不再有独立 `push_continuous` 部署目标或 ZIP。同步不会自动删除板端旧文件；更新原入口并核对现场配置后，再清理旧连续入口和两份连续配置，保留原始快照。

`--target wall_align`：独立围栏视觉摆正入口、直线检测、最新帧采集器、共享轮控、wall_align_test.json及相机配置，共14文件。保留板端已有标定和测试配置；`build_release.py`另生成 `fightcar_wall_align_ubuntu.zip`。

相机预览双线程实现新增 `fightcar/vision/capture.py`，须与web_preview.py/html一同更新；它已纳入vision目标（删除独立测试入口后为14文件）和视觉部署包，不需要额外安装第三方依赖。本地预览已接入此采集器，已取回的板端预览仍是另一版本，部署前先核对。

`board_dev.py` 使用显式文件清单，本地选择、板端写入检查和板端打包共用同一套目标清单。不会把整个项目或整个 `fightcar/` 目录递归上传。新增模块需要明确加入对应清单，避免开发工具或实验代码混入。

| `--target` | 上传到鲁班猫的内容 | 何时使用 |
|---|---|---|
| `selective_test` | 独立ID0偏边试推、几何检查、示例尺寸配置及共享轮控/IO | 台上实验，不接比赛主流程；--observe只显示方案，--hardware短推一次 |
| `match` | 推块依赖、match_run入口/配置、platform_state模块及corner_entry衔接脚本 | 台下原脚本登台后进入推块；包含完整隔离登台源码和参数，已有不同版本保留 |
| `competition` | 比赛主程序及硬件、感知、控制、登台/靠近行为模块；`board/__init__.py`、`motor_control.py`、`uptech.py`；`config/robot.json` | 登台或靠近模拟；真实靠近还需vision目标 |
| `vision` | `fightcar/__init__.py`、`fightcar/models.py`、视觉模块的 `__init__.py`、`apriltag.py`、`postprocess.py`、`pipeline.py`、`stream.py`、`config.py`、`requirements.txt`；`config/vision.json` | 独立测试板端 AprilTag、可选位置滤波和中心融合 |
| `motor`（默认） | `keyboard_car.py`、`motor_check.py`、`motor_server.py`、`motor_control.py`、`uptech.py` | 旧键盘/上位机遥控及电机诊断 |
| `sensor` | `sensor_server.py`、`uptech.py` | 传感器采集实验 |
| `align` | 台下摆正专项入口及共用的轮控模块、`config/align_test.json` | 验证距离和，记录 IO5 原值，使用板上已有的 `uptech.py` |
| `auto_climb` | `align` 清单，加摆正后倒车上台入口和 `config/climb_after_align.json` | 单独部署实车串联测试，保留板上已有专项配置 |
| `corner_entry` | `auto_climb` 清单，加六路测距定位入口与 `config/corner_entry.json` | 从台下直边或角落定位并登台 |
| `edge_stop` / `patrol` | 前后防掉台、巡逻入口、共享轮控和传感器接口，两份配置 | 验证锁存停车，或在触边后短倒车、转向并继续直行 |
| `approach_test` | `edge_stop` 清单，加靠近专项入口和 `config/approach_test.json` | 与 `vision` 的相机预览同时运行，搜索并靠近到 50 cm |
| `push_test` | `approach_test` 运行依赖，加推块入口、轮间循环、光电确认、目标锁定模块和 `config/push_test.json` | 单轮推块或 `--loop` 循环试推；相机预览单独运行 |

所有目标都排除 `src/desktop/`、`tools/`、`tests/`、`reference/`、`measurements/`、照片、报告、`.venv*`、缓存和 `.git`。电脑端连接配置 `config/board.json` 不上传；README也不通过同步工具上传。Windows相机预览、标定界面及标定计算全部留在电脑端，板端视觉只使用生成的相机参数。

`push_test` 会保留板端已有不同的 `config/push_test.json`，更新参数时需手动核对合并。`build_release.py` 同时生成独立的 `fightcar_push_test_ubuntu.zip`，含必需的共享控制及靠近依赖，不含视觉计算、仿真或桌面工具。

同步只更新清单内文件，不清除以前已存在于板端的其他文件。`check`/`pull` 允许读取比赛旧版的根目录 `uptech.py` 和 `board/keyboard_car.py`，用于核对/备份，不授权重新上传这些兼容文件。

同步默认处理 `src/board/` 下五个小车控制文件，包含共用的 `motor_control.py`，不启动电机；板端已有且不同的 `uptech.py` 会保留。更新旧遥控程序时须连同这个共享模块一起部署，原来的启动命令不变。

共享模块在仓库中只有一份源码；为兼容旧脚本平铺布局，`motor` 部署到根目录，`competition` 部署到 `board/`。修改共享模块后，如果板端同时使用两套入口，应分别部署这两个目标以更新各自副本。

传感器采集服务使用独立目标，先在项目根目录预览：

```powershell
py -3 tools/board_dev.py deploy --target sensor --dry-run
```

板端在线且 SSH 认证可用时，可执行 `py -3 tools/board_dev.py deploy --target sensor`。该目标只处理 `sensor_server.py` 和 `uptech.py`；厂商接口保留规则相同，不启动采集服务。`check`、`pull` 也支持 `--target sensor`，省略目标时仍处理原来的小车程序。

比赛程序同步使用：

```powershell
py -3 tools/board_dev.py deploy --target competition --dry-run
py -3 tools/board_dev.py deploy --target competition
```

第一条只做本地预览；第二条需要开发板在线且已配置 SSH 密钥或代理认证。文件放到 `config/board.json` 指定的远端目录，没有 `src/` 层。`competition` 只同步上表所列的比赛依赖，不带独立视觉或键盘入口，原来的平铺遥控脚本保留。`check` 和 `pull` 同样支持此目标，`pull` 保持子目录结构保存快照，不覆盖本地源码。

同步保留已有且不同的 `config/robot.json` 和 `config/vision.json`，避免覆盖实车及相机标定参数；部署输出的 `preserved` 列表会指出保留项。配置结构有更新时应对照本地新配置手动合并板端文件。板端已有的根目录 `uptech.py` 和 `board/uptech.py` 均不会被比赛部署覆盖。实际加载优先使用根目录 `uptech.py`，否则使用 `board/uptech.py`；`check` / `pull` 也包含可选的根目录包装层，结果中的 `vendor_wrapper` 指出当前优先使用的路径。

视觉单独部署；运行 `--task approach` 需要先后部署 competition 和 vision，独立相机测试只需 vision：

```powershell
py -3 tools/board_dev.py deploy --target vision --dry-run
py -3 tools/board_dev.py deploy --target vision
```

原比赛程序不要求安装 OpenCV。独立视觉测试的依赖安装及启动方法见 [视觉模块说明](../src/fightcar/vision/README.md)，同步工具不会自动安装依赖或启动摄像头。默认登台和靠近模拟不加载 OpenCV；真实靠近的启动方法见比赛说明。

其他更新文件先备份到板端 `.codex_backups/时间戳/`；全部输入通过语法、JSON 和路径检查后才开始写入。逐个文件原子替换，整批部署不是事务；更新期间请先退出正在运行的控制程序。不会自动启动或重启比赛程序。板端启动命令：

```bash
cd ~/hsy/ceshi
python3 -m fightcar.app --config config/robot.json --simulate
# 核对实车传感器、舵机和阈值配置后，由操作者运行：
sudo python3 -m fightcar.app --config config/robot.json --hardware
```

打包命令为 `py -3 tools/build_release.py`，按需创建 `dist/`；可用 `--output 路径` 指定输出目录。生成以下四个包：

| 包 | 使用范围 |
|---|---|
| `keyboard_car_ubuntu.zip` | 板端键盘控制与单路电机检查，含共享电机模块 |
| `小车上位机_完整包.zip` | `windows/` 只放电脑，`ubuntu/` 只放开发板；不要把整个包上传到鲁班猫 |
| `fightcar_competition_ubuntu.zip` | 比赛清单及使用说明，不含视觉或桌面工具 |
| `fightcar_vision_ubuntu.zip` | 独立视觉清单及使用说明，不含标定工具或电机程序 |

比赛/视觉包使用与同步相同的运行代码清单，只额外附带使用说明。手动解压覆盖旧目录前请保留板端标定后的 `config/robot.json`、`config/vision.json` 及配套 `uptech.py`。

