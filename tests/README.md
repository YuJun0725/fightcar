# 模拟与离线检查

`src/test_follow_block.py` 检查持续保持/重新起步、前进/后退、距离滞回、原始距离保护、同身份重现、失视/过期、后退时光电抢占相机、灰度锁存、配置兼容与退出清理。`src/test_simulation_follow.py` 验证移动目标不读取行为状态、不穿过小车，四档车速各80秒、目标暂停后停车/恢复跟随，以及实际AprilTag图像80秒闭环。持续任务由测试主动中断（退出码130），不把保持距离当终态。窗口测试实际操作跟随场景和暂停目标按钮，保存至 `measurements/simulation/follow/`。

`src/test_simulation_manual_target.py` 检查人工方向输入、斜向限速、松键停止、鼠标目的地渐进移动、台边与车块碰撞、暂停清除输入、切回自动不跳变、配置兼容，以及原跟随程序在理想位置/实际AprilTag图像下的36秒闭环。还验证多个观察视角的鼠标投影。窗口测试实际发送 WASD／方向键／右键事件，检查速度滑条、自动/手动切换、全局暂停、失焦清理和重置；合成输入时隔离外部窗口抢焦点，失焦事件单独注入验证。截图和结果保存在 `measurements/simulation/follow/manual_*`。

`src/test_climb_alignment.py` 覆盖前后向及正负斜角、侧向出发、四边/偏移起点、50%～300%车速、旧误判复现、停车指令发完才采样、无峰值/电机不动/灰度异常停车、配置边界和实车默认关闭。独立几何指标为准备登台偏角≤8°、四轮在台上、未掉台、终态停车及20ms采样不阻塞。`python -m simulation.climb_sweep --all-sides --speeds 50 100 200 300` 可复测完整矩阵并保存JSON。窗口测试实际操作前后向及角度按钮，截图/记录放入 `measurements/simulation/climb_angles/`。

精调改变完整流程的登台终点，直接斜推有可能触边退回而未推落；组合测试检查推行距离及未确认结果，正对推落继续由独立推行测试验证，不将任务退出码0等同得分。

3D仿真的测试在 `src/test_simulation.py`（几何、原入口闭环、故障保护）、`src/test_simulation_render.py`（实际渲染标签后识别并完成全流程）和 `src/test_simulation_window.py`（实际窗口暂停/重置/切换/关闭）。组合流程另有 `src/test_mission.py`。核心测试只需标准库；渲染测试使用项目 `.venv-sim`，窗口测试需显式设置环境变量 `FIGHTCAR_GUI_TESTS=1`，日常全套检查默认跳过窗口。

`src/test_push_block.py` 覆盖同一目标锁定、失视/偏离/距离异常停车、光电与灰度优先、停车发送完成后退回、成功和提前触边但未掉块的区别，以及方块被挡的超时。还覆盖斜放接触范围、距离滞回、小偏角修正与减速，以及七种角度直接推行。`src/test_simulation_angles.py` 检查有向矩形碰撞、射线和掉落后接触一致性；真实渲染测试包括登台全流程和三种斜角，窗口测试覆盖“斜放方块”按钮及独立掉落记录。

`src/test_simulation_rotation.py` 检查偏心接触的正反转动、面接触停止过冲、局部保险杠接触、居中推行不强制转动、未接触/停车/后退保持姿态、转速行程限幅、阻挡时不提交转角，以及转动开关和参数校验。实际渲染闭环检查标签在转动过程中仍提供同一方块中心，保持原来的停车和防掉台判断。

`src/test_simulation_speed.py` 检查运行中轮速倍率调整、同一时长的运动距离变化、两轮等比例限幅、非法原指令仍停车、停车抢占、记录设置而不修改实车配置，以及高速下采样和边缘保护。窗口测试操作原生滑条，在移动中调速、暂停、切换场景/视觉后保留车速，以200%完成实际AprilTag渲染推行，并检查恢复100%和关闭停车。

`src/test_simulation_layout.py` 检查六种场景各100个编号的初始边界/间距、颜色标签身份保留、同编号复现、配置/全局随机源不变、旧配置固定模式、专项场景、可选朝向、不可容纳时报错、初始记录独立于运动后位置及CLI复现。固定几何/闭环回归显式关闭随机；额外检查随机布局的真实图像识别与被挡时停车。窗口测试覆盖默认随机、完成后新布局、换组、重跑同组、暂停/切换视觉保留布局、固定模式和专项场景禁用随机。

```powershell
$env:PYTHONPATH = "src"
.venv-sim\Scripts\python.exe -m unittest discover -s tests/src -p "test_simulation*.py" -v
```

本目录包含：

- `src/`：自动化测试代码。
- `传感器测试方案.md`：实验方法和待填写记录。
- `log/1026senser_test/`：10 月 26 日的实验原始数据、整理结果与报告。
  其中 `raw_adc_distance/` 保存动态原始曲线，`filtered_adc_distance/` 保存滤波结果，`sensor_records/` 保存静态实验整理表，`report/` 保存 LaTeX 报告及其配图。

测试使用模拟采集、假硬件和临时目录，不连接实车，不加载真实电机库。

在项目根目录执行：

```powershell
py -3 -m unittest discover -s tests/src -v
```

| 文件 | 内容 |
|---|---|
| [test_edge_avoidance.py](src/test_edge_avoidance.py) | 全16种光电组合、八种避边方向、通道/电平配置、灰度优先、抢占旧运动、停车发完后避让、稳定恢复及失败停车。 |
| [test_approach_block.py](src/test_approach_block.py) | 目标名单、稳定锁定、丢失/过期停车、转向符号、减速、距离停车、灰度锁存及运行器退出清理。 |
| [test_approach_camera.py](src/test_approach_camera.py) | 假摄像头阻塞期间仍可读取最新结果；只保留最新帧及异常释放。 |
| [test_vision.py](src/test_vision.py) | 合成 AprilTag 识别、已知投影恢复三维位姿、方块中心偏移、标定配置和独立入口；图像测试需可选视觉依赖。 |
| [test_vision_processing_config.py](src/test_vision_processing_config.py) | 位置滤波、融合配置的默认关闭、旧配置兼容、参数范围及标签映射校验。 |
| [test_vision_postprocess.py](src/test_vision_postprocess.py) | 因果滤波、身份隔离、丢失重置、中心融合、异常观测排除及单标签回退；无需 OpenCV。 |
| [test_vision_pipeline.py](src/test_vision_pipeline.py) | 合成立方体多面标签图像，验证真实解码、位姿估计、中心融合和滤波的完整过程。 |
| [test_vision_pipeline_entries.py](src/test_vision_pipeline_entries.py) | 独立命令行与预览入口接入流水线、原始结果保留及相机资源释放。 |
| [test_vision_preview.py](src/test_vision_preview.py) | 本机实时预览：假摄像头配合 Tk 窗口验证画面刷新、停止/重启、最新帧队列与资源释放，不读取实际摄像头。 |
| [test_calibration.py](src/test_calibration.py) | 合成棋盘检测、已知相机内参/畸变恢复、退化与重复样本拒绝、标定结果保存和配置备份。 |
| [test_camera_calibration_gui.py](src/test_camera_calibration_gui.py) | 相机标定窗口的采集、停止、结果失效及配置写入；只使用临时文件与假摄像头。 |
| [test_bus_scheduler.py](src/test_bus_scheduler.py) | 逐条发送最小间隔、采样不中断、停车抢占、旧目标合并、换向屏障、故障锁定与真实适配层主循环。 |
| [test_distance_filter.py](src/test_distance_filter.py) | 测距滤波尖峰抑制、阶跃响应、空档重置、配置兼容、原始值保留及各模式登台模拟。 |
| [test_motor_control.py](src/test_motor_control.py) | 共享电机方向映射、遥控/键盘换向、松键及断线超时、停车失败与比赛独立导入。 |
| [test_fightcar_behavior.py](src/test_fightcar_behavior.py) | 自主登台感知、前后动作顺序、对齐/搜索超时、灰度确认和抖动、主循环故障与模拟场景。 |
| [test_fightcar_hardware.py](src/test_fightcar_hardware.py) | 假厂商接口验证方向映射、换向停车、支撑爪输出、批量采样和部分初始化失败清理。 |
| [test_board_dev.py](src/test_board_dev.py) | 四个同步目标的明确文件清单、跨目标/桌面代码拒写、配置保护、备份及四个部署包隔离导入。 |
| [test_sensor_server.py](src/test_sensor_server.py) | ADC/IO 采集、连续序号、批量读取复制、队列溢出与清理。 |
| [test_sensor_analysis.py](src/test_sensor_analysis.py) | 统计、滤波、标定验证、位置估计和文件恢复。 |
| [test_sensor_integration.py](src/test_sensor_integration.py) | 经真实 TCP 连接模拟服务，保存数据后重新打开。 |
| [test_sensor_worker.py](src/test_sensor_worker.py) | 注入写盘故障，确认停止后不误报完整，并保留故障原因。 |
| [test_sensor_gui.py](src/test_sensor_gui.py) | 实际 Tk 窗口连接模拟服务，验证点采样、动态标记、标定、灰度模板、绘图、导出和历史恢复。 |

界面测试需要安装桌面绘图依赖，并具有可用的 Tk 显示环境；不满足时跳过对应测试。电脑模拟界面：`py -3 src/desktop/sensor_client.py --simulate`。真实板端的采集吞吐、器件更新周期及轨道同步精度需另外人工验证。
