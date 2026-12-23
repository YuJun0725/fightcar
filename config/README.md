# 项目配置

## 连接配置

集中保存电脑连接开发板时使用的参数。

| 文件或目录 | 功能 |
|---|---|
| [board.json](<board.json>) | `host`：开发板 IP；`user`：SSH 用户名；`port`：SSH 端口；`remote_dir`：板端代码目录。 |

`tools/board_dev.py` 从这里读取配置；修改开发板地址或部署目录时调整此文件。

`sensor_port` 为传感器上位机的默认连接端口，默认 8766。上位机连接隧道本机端口，开发板 IP 和 SSH 参数仍集中放在此配置中。修改端口后，还需相应调整 SSH 隧道命令和板端 `sensor_server.py --port` 参数；板端服务不读取此配置文件。

## 台上比赛配置

| 文件 | 主要用途 |
|---|---|
| [car_block_vision.json](car_block_vision.json) | 相机编号、模型路径、双类识别阈值和服务端口 |
| [vision.json](vision.json) | 标签族、标签及方块尺寸、多面融合。双类模式使用模型预处理文件中的输出相机内参 |
| [block_bridge.json](block_bridge.json) | 目标标签 ID、帧龄、方块短时续跟时限 |
| [car_approach_test.json](car_approach_test.json) | 车框关联、行进纠偏和原地转向。独立程序沿用 8% 到位容差，比赛连续跟车默认覆盖为 12% |
| [approach_test.json](approach_test.json) | 方块靠近、搜索和前进方向 |
| [push_test.json](push_test.json) | 巡逻、推块距离、跟车丢失等待、守边计时和前触边确认 |
| [edge_stop.json](edge_stop.json) | ADC 通道、后光电接线和车轮映射。比赛前光电通道和灰度条件见[触边保护代码](../src/fightcar/edge_detection_and_recovery.py) |

[台上运行说明](../src/fightcar/vision/README.md)列出了调速、旧版对比和日志排查方法。命令行调速只对本次运行生效。
