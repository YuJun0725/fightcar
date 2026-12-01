# 项目配置

本目录是主目录/通用配置。隔离登台的现场配置在 `src/board/corner_entry/config/`，板端主目录参数对照在 `reference/board_baseline/main/config/`；相机旧 .bak 保存在 `measurements/config_backups/`，不参与部署。各版本不自动合并。

## 实车搜索模式

`config/approach_test.json` 的 `search_mode` 统一控制靠近、推块及组合流程的台上搜索：`step` 为分段转停（当前默认），`continuous` 为连续旋转。三个入口均可用 `--search-mode step` 或 `--search-mode continuous` 覆盖本次运行，不写回配置。`search_speed` 为两种模式共用搜索速度；`search_turn_s` / `search_pause_s` 仅对分段模式生效。推行参数继续使用 `push_test.json`，不再维护两份连续版配置。


`simulation.json` 只用于电脑端3D仿真，集中配置场地、四轮车、传感器示例参数、相机、标签和起点；`robot_overrides` 只在内存中覆盖机器人参数。它不上传开发板，也不改写 `robot.json` / `vision.json`。详见[仿真配置说明](../src/simulation/README.md)。

`simulation.json.random_layout` 默认 `enabled=true`、`random_yaw=true`，每组随机位置和朝向。`edge_clearance_m=0.20`、`block_clearance_m=0.20`、`car_clearance_m=0.25` 控制初始留距，`max_attempts=1000` 限制每块的尝试次数；缺这段的旧配置保持固定布局。场景里的 `randomize_blocks=false` 禁用该专项场景的随机摆放。窗口可选随机/固定、换组或重跑同组；命令行 `--seed 编号` 复现布局，`--fixed-blocks` 使用固定示例。

`simulation.json.push_rotation` 控制方块受推后的简化转动：`enabled=true` 开启，`gain=1.0` 为转动增益，`max_turn_deg_per_m=180.0` 为每米实际推进的转角上限。设 `enabled=false` 可对比固定朝向；参数修改后重开窗口。转动依赖接触偏心距，不是预设动画，也不是实物力学标定值；比赛行为只使用识别到的方块中心。

组合任务 `app --task mission` 的清边过渡接受可选 `robot.json.platform_entry`：`speed`（默认120）、`timeout_s`（默认4.0）、`clearance_s`（默认0，仿真0.8秒）。四角清边后继续驶入 `clearance_s` 再停车确认，给原地旋转留出余量；时间从直行目标发完且四角清边后起算，仍逐轮检查灰度与前方光电。留距时长必须小于总超时。实车robot.json尚无此段，可按实测另行添加。

保存开发板连接信息及自主比赛的机器人参数。

## 登台测距精调

根级 `robot.json.climb_alignment` 控制粗对台后的扫描精调；旧配置缺此项时关闭。电脑仿真通过 `simulation.json.robot_overrides` 开启，仍使用同一比赛模块。实车参数待标定，尤其要确认低速可转、外围栏与台边平行、ADC在当前距离区间内单调。

| 参数 | 示例值 | 含义 |
|---|---|---|
| `enabled` | 实车false，仿真true | 开关 |
| `scan_speed / seek_speed` | 70 / 20 | 两侧扫描与慢速寻峰的轮速控制值 |
| `drop_ratio` | 0.04 | 扫描时相对峰值下降多少后换向 |
| `peak_drop_adc` | 1.0 | 慢速寻峰时确认峰后下降的ADC幅度，须按实测噪声调整 |
| `min_span_adc` | 8.0 | 峰值相对两侧的最小显著变化，平坦信号不能通过 |
| `settle_s` | 0.12秒 | 两轮停车指令发完后等待采样稳定的时间 |
| `timeout_s` | 18秒 | 整个精调过程的总时限，含发送与停车等待 |

正向登台使用后测距，后向登台使用前测距；都使用已有 `distance_filter` 的输出。较长滤波窗口需要相应调慢转速/增加采样稳定时间。仿真将 `climb.approach_speed` 调为120、`lift_leading_s` 调为1.4；真实配置仍为250和1.0，需按实车验证。

`robot.json.approach_block` 控制 app 的 `--task approach` 靠近任务；修改后重启程序：

| 参数 | 默认值及含义 |
|---|---|
| `target_ids` | `[]`；填写允许靠近的身份，映射方块如 `block:block_a`，单标签如 `tag:tag36h11:37`；空名单只允许模拟 |
| `stop_distance_m` | `0.35`；相机到方块中心的前方Z距离，非车头间隙 |
| `camera_pitch_deg` | `0`；实际相机安装俯仰角，向下为正；控制时消除俯仰，使用水平前方距离 |
| `lock_frames` / `aligned_frames` | `3` / `3`；独立新图像的连续确认帧数 |
| `align_enter_deg` / `align_exit_deg` | `3` / `6`；对准确认与退出的水平偏角阈值 |
| `search_speed` / `turn_speed` | `100` / `100`；搜索原地转向值及对准最大转向修正值 |
| `forward_speed` / `min_forward_speed` | `180` / `60`；前进基值上限/下限，差速转向后的各轮可高于基值 |
| `forward_gain` / `turn_gain` | `400` / `4`；每米剩余距离、每度偏角对应的控制值增益 |
| `max_frame_age_s` / `lost_timeout_s` | `0.3` / `2`秒；图像过期即停、锁定目标丢失超时退出 |
| `search_timeout_s` | `15`秒；未锁定目标时的最长搜索时间 |

## 持续跟随参数

`robot.json.follow_block` 只用于显式 `--task follow`，不会改变原靠近停车和mission推行。参数修改后重新打开窗口/程序。沿用 `approach_block.target_ids / camera_pitch_deg / lock_frames / aligned_frames / search_speed / search_timeout_s / max_frame_age_s / lost_timeout_s`；跟随运动参数如下：

| 参数 | 示例值 | 含义 |
|---|---|---|
| `distance_m` | 0.50m | 相机到方块中心的水平前方目标距离，非车头间隙 |
| `deadband_m` | 0.04m | 距离进入目标±此范围后停止前后移动，仍可修正朝向 |
| `resume_margin_m` | 0.02m | 停车后额外偏离多少才重新起步，减少抖动 |
| `min_distance_m` | 0.20m | 原始/过滤距离任一个达到此值就锁存停车 |
| `forward_speed / reverse_speed` | 200 / 120 | 前进/后退基值上限，差速后的单轮可能更高 |
| `min_speed` | 40 | 已决定前后移动时的最小基值；按实车死区标定 |
| `distance_gain` | 800 | 每米距离误差对应的速度控制值 |
| `turn_speed / turn_gain` | 100 / 4 | 最大差速修正及每度偏角对应的控制值 |
| `turn_deadband_deg` | 2° | 小偏角不转向 |
| `align_enter_deg / align_exit_deg` | 5° / 20° | 对准确认门槛/恢复原地对准的门槛 |

例如50cm设定：46～54cm停止前后运动，停住后远于56cm前进、近于44cm后退；滤波原始值也限制继续移动。持续跟随直到人工中断或 `runtime.max_run_s` 总时限（仿真90秒）；保持距离不是终态。实车尚未验证这些控制值，运动中的跟随误差会受目标速度、采样、发送和滤波延迟影响。

仿真目标路径单独在 `simulation.json.scenarios.follow.target_motion`：`block_id`指定目标，`waypoints_m`为世界坐标路径点，`speed_m_s`示例0.06m/s，`dwell_s`为每点停留3秒；路径循环，与小车行为无关。专项场景固定布局且只放中立块，不上传这部分配置或代码。

同一配置中 `mode` 可选 `auto`（默认）／`manual`，`manual_speed_m_s` 默认0.08m/s，可设0.01～0.20m/s。手动模式用键盘方向或鼠标目的地控制方块，窗口可实时切模式和调速度；自动路径仍需保留，切回自动时方块按自动速度返回暂停的路径位置后继续。缺少新字段的旧配置仍用自动模式。窗口修改仅在本次运行保留，不回写文件。

## 能量块推行参数

`robot.json.push_block` 控制靠近之后的一次推行与退回。修改后重启：

| 参数 | 默认值 / 含义 |
|---|---|
| `enabled` | `false`；mission是否继续推行。仿真覆盖为true；显式 `--task push` 也会开启 |
| `close_speed` / `push_speed` | `70` / `100`；低速贴近、推行控制值，并非cm/s |
| `turn_speed` / `turn_gain` | `25` / `2`；推行方向修正上限、每度偏差对应控制值 |
| `steer_deadband_deg` | `1°`；小于此中心偏角时不差速转向，填0可关闭；大于此值后连续增加修正，偏差越大前进基值越接近close_speed |
| `contact_distance_m` | `0.135m`；正对方块面时的基准接触距离（相机到中心的水平前方距离），按实际几何标定 |
| `block_size_m` | `0.15m`；正方体边长，用于计算斜放时增加的接触距离，不需要估计方块朝向 |
| `contact_tolerance_m` / `contact_frames` | `0.025m` / `3`；接触距离容差、不同新帧确认次数，原始/平滑距离都检查 |
| `contact_release_margin_m` | `0.015m`；已进入推行后，超过接触上限但仍在此余量内时降速保持；再远则停车结束 |
| `max_lateral_m` / `max_angle_deg` | `0.05m` / `15°`；超出允许横向偏离或偏角即结束 |
| `timeout_s` | `25s`；从靠近交接开始，贴近和推行的总时限 |
| `retreat_speed` / `retreat_s` | `120` / `0.9s`；前触边后直退，动作计时从发送完成开始 |
| `retreat_timeout_s` / `clear_s` | `3s` / `0.2s`；包含停车的退回总时限、停车后四角恢复的确认时长 |

方块水平旋转时，前向半宽最大增加 `block_size_m × (√2−1) / 2`。默认15cm方块增加约3.1cm，因此进入预计接触的范围是 **0.110～0.191m**；进入推行后，超过约 **0.206m** 才按脱离结束，0.110m的过近保护持续有效。该范围假定车头覆盖接触点；侧移/偏角仍单独限制，视觉接近不等于实测接触。方块尺寸变化时一起核对基准距离和边长。

图像过期/失视参数沿用 `approach_block.max_frame_age_s / lost_timeout_s`，失视立即停车；不会因标签消失判定成功。上述脱离上限须小于靠近停车距离。旧配置缺少三个新字段时使用表中默认值。实车推行开关关闭时保留原靠近流程，不能直接照搬仿真机位、阈值和动作时间。

## 边缘保护与其他配置

靠近任务启动须前后原始灰度分别达到 `sensors.gray_on` 并保持 `confirm_s`；运行中任意一路到 `gray_off` 或以下即锁存停车。四角光电避边优先于靠近目标，灰度故障停车优先于避边动作。传感器均需核对实物安装和阈值；行为及实际运行步骤见[靠近任务说明](../src/fightcar/README.md#靠近方块并停车)。

四角光电在 `sensors.edge_photo`，必须与低位的 `photo_channels` 分开配置：

```json
"edge_photo": {
  "channels": [4, 5, 6, 7],
  "active_level": 1
}
```

通道顺序固定为左前、右前、右后、左后；`active_level` 可填0或1，默认按老师参考的高电平触边。旧板端配置缺此段时仍可登台，但靠近任务拒绝启动。

根级 `edge_avoidance` 是避让参数：

| 参数 | 默认值 / 含义 |
|---|---|
| `speed` / `turn_speed` | `150` / `150`；直行退让与原地转向控制值 |
| `retreat_s` / `advance_s` / `turn_s` | `0.4` / `0.4` / `0.3`秒；从对应指令发完开始计时 |
| `clear_s` | `0.2`秒；停车后四角连续恢复正常的确认时间，触发停车不等待此时间 |
| `timeout_s` | `4`秒；单次避边总时限，包含停车发送、动作和恢复等待 |
| `max_attempts` | `3`；单次任务最多避边次数，超过后停车退出 |

| 文件或目录 | 功能 |
|---|---|
| [board.json](<board.json>) | `host`：开发板 IP；`user`：SSH 用户名；`port`：SSH 端口；`remote_dir`：板端代码目录。 |
| [robot.json](robot.json) | 比赛程序的轮电机与支撑爪 ID、姿态值、传感器通道、阈值、速度、动作时长和超时。 |
| [vision.json](vision.json) | 独立视觉的标签尺寸、标定、相机参数，以及可选位置滤波和多标签中心融合；供独立视觉测试及靠近任务使用。 |

`tools/board_dev.py` 读取 `board.json`；修改开发板地址或部署目录时调整此文件。

部署分工：`board.json` 仅留在电脑端；`robot.json` 随 `--target competition` 同步；`vision.json` 只随 `--target vision` 同步。既有且不同的板端运行配置会保留，上传结果的 `preserved` 列表会提示需要手动合并的配置。

视觉配置由独立测试入口及 `--task approach` 真实任务读取。没有标定/实测尺寸时保留 `null`，可先识别 ID 和像素位置；说明、坐标约定及填法见 [视觉模块](../src/fightcar/vision/README.md)。比赛文档写标签12cm、方块15cm，但标签是否含留白、贴附偏移还须核实，未将它们冒充实测标定值。同步会保护已有不同的板端 `vision.json`。

相机内参可通过 [相机标定工具](../src/desktop/README.md#相机标定) 采集棋盘格后计算，点击“写入视觉配置”时会先备份当前文件，只更新相机标定/实际分辨率/相机编号。标签黑框边长与方块中心偏移仍须另填。Windows和鲁班猫的相机编号可能不同；部署仍保留板端已有不同配置，标定后需手动合并对应相机参数。

位置滤波和中心融合分别由 `position_filter.enabled`、`multi_tag_fusion.enabled` 开关，默认均为 `false`，旧配置缺段时同样关闭。相机标定工具写配置时会保留这两段。修改后重启视觉程序或预览窗口，不需要改比赛app。

| 配置项 | 默认值 / 调整方式 |
|---|---|
| `position_filter.method` | `ema`；还可选 `mean`、`median` |
| `position_filter.alpha` | `0.6`；EMA中新值权重，越大响应越快，范围 `(0,1]` |
| `position_filter.window` | `3`；平均/中值窗口1～31，中值须奇数，EMA不使用 |
| `position_filter.reset_after_s` | `0.3`秒；同目标长时间无有效位置后清空历史 |
| `multi_tag_fusion.min_tags` | `2`；至少几张一致的标签才作为融合，范围2～6 |
| `multi_tag_fusion.max_spread_m` | `0.08`米；各标签算出的块中心允许的两两最大差异 |
| `multi_tag_fusion.fallback_to_single` | `true`；数量不足/冲突时使用误差最小的一张，结果会标明单标签回退 |
| `multi_tag_fusion.blocks` | `[]`；先填写每个方块的 `block_id`、标签 `id` 和各自 `center_offset_m` 才能启用 |

上面的数值是起始示例，不是实测最佳值。融合仅处理同一方块中心XYZ，不融合朝向。各标签的偏移在其自身坐标系中表达；ID必须能唯一确定实体，不能把不同方块中重复的ID当成同一目标。填写示例、滤波时序和输出字段见[视觉说明](../src/fightcar/vision/README.md#可选的多标签中心融合)。

`sensor_port` 为传感器上位机的默认连接端口，默认 8766。上位机连接隧道本机端口，开发板 IP 和 SSH 参数仍集中放在此配置中。修改端口后，还需相应调整 SSH 隧道命令和板端 `sensor_server.py --port` 参数；板端服务不读取此配置文件。

`robot.json` 只由新比赛入口读取，旧遥控脚本仍使用各自的命令行参数。JSON 使用标准库解析，支持 Ubuntu Python 3.8；修改未知字段、重复硬件 ID 或越界参数会在启动硬件前报错。具体参数含义与待标定项见[比赛程序说明](../src/fightcar/README.md)。配置中的支撑爪位置值不是角度度数，速度不是 RPM，灰度阈值是示例。

## 常用手动参数

所有字段已经填写，当前是参考值/示例值，**没有完成本车实测标定**。调参直接编辑 `robot.json`，不需要进入行为代码修改数字。

| JSON 字段 | 当前值 | 含义与顺序 |
|---|---|---|
| `sensors.wall_thresholds` | `[150,150,150,150]` | 前、右、后、左的测距 ADC 围栏阈值；达到阈值判近墙 |
| `sensors.distance_filter` | 3点中值 | 比赛测距实时滤波设置，具体见下文 |
| `sensors.gray_on` | `[1700,1700]` | 前、后灰度进入台上判断的阈值；两路分别判断 |
| `sensors.gray_off` | `[1400,1400]` | 前、后灰度退出台上判断的阈值；每路须小于对应 `gray_on` |
| `sensors.confirm_s` | `0.3` | 对齐或双端灰度判断持续确认时间，秒 |
| `sensors.photo_active_level` | `0` | 光电传感器触发电平，按实物改为 0 或 1 |
| `sensors.photo_channels / distance_channels` | `[0,1,2,3]` | 前、右、后、左的 IO / ADC 通道 |
| `sensors.gray_channels` | `[4,5]` | 前、后灰度 ADC 通道 |
| `climb.search_speed / align_speed` | `150 / 180` | 搜索和摆正速度控制值 |
| `climb.approach_speed / climb_speed` | `250 / 350` | 接近和登台速度控制值 |
| `climb.*_s` | 见配置 | 各阶段持续时间与搜索、摆正、确认超时，单位秒 |
| `support.ids / poses / speed` | 见配置 | 支撑爪 ID、位置和动作速度，须核对机械范围 |
| `drive.left_id / right_id / reverse` | `1 / 2 / false` | 左右驱动器地址和整体安装方向反转 |
| `drive.refresh_s` | `0.1` | 当前轮速已发完后，再次排队刷新的间隔，秒；实际发送受总线调度影响 |
| `support.command_gap_s` | `0.05` | 比赛总线调度使用它与0.05秒的较大值作为所有指令的最小间隔，期间继续采样 |

灰度数值位于 `gray_off` 与 `gray_on` 之间时维持之前的判断，避免阈值附近反复跳变。当前逻辑假设台上 ADC 较大，需先用实测记录确认。

配置在程序启动时读取，修改后重启比赛程序生效；没有自动热加载。JSON 文件不支持 `//` 注释，填写时保留字段名称和数组顺序，说明查本页即可。Windows 遥控界面的速度仍由界面实时设置，键盘入口仍使用命令行及原有调速按键。

`deploy --target competition` 会保留板端已有且不同的 `robot.json`，避免重置实车调参；部署输出的 `preserved` 列表会列出保留的文件。

## 比赛测距实时滤波

编辑 `robot.json` 的 `sensors.distance_filter`，当前配置为：

```json
"distance_filter": {
  "method": "median",
  "window": 3,
  "alpha": 0.7,
  "reset_after_s": 0.25
}
```

| `method` | 作用 | 使用参数 |
|---|---|---|
| `none` | 关闭滤波，原始 ADC 直接判断，便于对照 | 无 |
| `median` | 最近若干点取中值，用于抑制孤立尖峰 | `window`，1～31的奇数；当前3 |
| `mean` | 最近若干点取平均，平滑连续波动 | `window`，1～31的整数 |
| `ema` | 指数平滑，每次按比例融合新旧值 | `alpha`，大于0且不超过1，越大越跟随新值 |

`ema` 的计算是 `新输出 = alpha × 当前ADC + (1-alpha) × 上次输出`。它不使用 `window`；中值/平均不使用 `alpha`，切换方式时可以保留这两个字段。`window=1` 或 EMA 的 `alpha=1` 等效于直接输出。

四路测距分别计算，顺序仍是前、右、后、左。滤波只影响测距围栏阈值比较，原始快照、灰度 ADC 和 IO 保持原值。所有算法仅使用当前及过去样本，不添加采样等待；启动时用首帧初始化，窗口未满时用已有点计算，不等待凑满。此时抗尖峰能力尚未达到满窗口状态。

`reset_after_s` 表示超过多长的采样空档就清空历史。默认0.25秒，避免换爪等操作之后沿用过时的测距；恢复后的首帧直接输出。应按实际采样间隔调整，设得小于正常采样间隔会不断重置。运行重启也会清空历史。

3点中值对稳定后的理想阶跃通常延后1个实际采样间隔；平均和EMA也会使阈值响应滞后，具体取决于信号及采样间隔。比赛主循环的发送间隔已改为非阻塞调度，但厂商调用及系统调度仍会耗时，不能把1个采样间隔固定算成20ms。更大的窗口或更小的 `alpha` 会增强平滑并增加响应滞后；滤波不会提升传感器自身刷新速度，也不会消除动态测距延迟。

使用 `--log-file measurements/climb.log` 可保存比较日志。启动时记录实际滤波参数，周期日志同时给出 `distance_raw`（原始四路ADC）和 `distance_used`（实际用于判断的四路ADC），均按前右后左排列；均值和EMA的结果可能有小数。摘要频率由 `runtime.telemetry_s` 控制，默认1秒一次；如需观察瞬态可设小一些，日志不是默认逐帧保存。

配置修改后需重启。板端旧配置若没有 `distance_filter` 字段，会保持关闭滤波，兼容之前的行为；同步默认保留板端已有配置，首次启用时须把这一段手动合并到板端实际使用的文件。

