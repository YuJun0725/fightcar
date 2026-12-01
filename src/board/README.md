# 鲁班猫程序

在鲁班猫 Ubuntu 上运行，提供电机控制与 ADC/IO 传感器采集入口。

| 文件或目录 | 功能 |
|---|---|
| [__init__.py](__init__.py) | Python 包标识，允许比赛程序正常导入共享模块，不加载硬件。 |
| [motor_control.py](motor_control.py) | 比赛、键盘和遥控共用的运动计算、方向映射、总线发送与停车；不依赖任何程序入口。 |
| [keyboard_car.py](<keyboard_car.py>) | SSH 终端按键、参数调整和松键超时，调用共享电机模块执行动作。 |
| [motor_server.py](<motor_server.py>) | 接收 Windows 上位机的 JSON 指令，调用共享电机模块；支持 `--simulate`。 |
| [sensor_server.py](<sensor_server.py>) | 独立传感器采集服务，读取所选 IO/ADC 通道并发送时间戳及实验事件；支持模拟，不访问电机接口。 |
| [motor_check.py](<motor_check.py>) | 分别测试驱动器 ID 1 或 2 的正反转，用于观察各侧电机的实际表现。 |
| [corner_entry/platform_entry.py](corner_entry/platform_entry.py) | 原 corner_simple_copy.py：测距定位、摆正、角落移位和倒车登台。随 match 目标放入板端 corner_entry/，沿用该隔离目录的配置和依赖。 |
| [edge_confirm_first.py](edge_confirm_first.py) | 原 drop.py：前进时确认前光电持续触边，再停车、定时后退；不检查后光电。 |
| [edge_stop_first.py](edge_stop_first.py) | 原 drop_copy.py：首次触边先停车，再复核；确认后短退，后退时检查后光电原始值。 |
| [launch_enter.py](launch_enter.py) / [launch_sensor.py](launch_sensor.py) | 固定出发位冲台的回车/光电启动入口，共用 fightcar/launch_test.py。默认实车，--simulate 模拟。 |
| [test_adc.py](test_adc.py) / [test_io.py](test_io.py) | 基础 ADC/IO 读数检查。test_acd.py 为更早的手写 ADC 版本，继续保留。 |
| [front_distance_calibration.py](front_distance_calibration.py) | 原板端 1.py，采集 ADC1/2/5 前方三路标定数据；原 ADC8 标定脚本 test_adc_calibration.py 也保留。 |
| [drop_com.py](drop_com.py) / [drop_rear.py](drop_rear.py) | 原独立前后光电交互与后光电试验，未授权删除，继续保留。 |
| [corner_entry/](corner_entry/README.md) | 完整隔离登台环境，含 platform_entry、衔接脚本、旧 corner_simple、依赖及原实测配置。 |
| [uptech.py](<uptech.py>) | 通过 ctypes 调用板端 `libuptech.so`，封装驱动器通信接口。 |

两份独立光电试验均保留在本目录，源自已校验的板端快照，动作逻辑未改。它们使用现有 `fightcar` 共用轮控、IO、停车模块以及板端根目录 `config/edge_stop.json`，不是两个文件单独复制即可运行的完整包；已加入 diagnostics 显式部署目标。板端 SSH 尚未连通，因此原文件仍叫 `drop.py` / `drop_copy.py`，下次连通核对版本后再重命名。

在已具备依赖、已完成重命名的鲁班猫根目录分别运行 `sudo python3 edge_confirm_first.py` 或 `sudo python3 edge_stop_first.py`，均需按回车才开始动作。两种策略的区别是“先确认再停车”和“先停车再复核”；后者复核失败会保持停车并结束，不会自动恢复前进。

电脑端可在项目根目录执行 `py -3 src/board/motor_server.py --simulate`。真实电机控制需板端厂商库；键盘、服务端和单路测试程序每次只运行一个。速度参数为控制值，不能当作实测 RPM。

手动复制键盘或遥控服务端时，须同时复制 `motor_control.py` 到同一目录；同步工具与部署包已自动包含。共享停车函数对两路各发送两次，一路失败仍尝试另一侧，随后抛出错误以阻止继续换向或行驶。单驱动器诊断 `motor_check.py` 仍直接测试原始驱动值，不应用整车左右方向映射。

传感器服务在板端部署目录手动启动：`sudo python3 sensor_server.py --port 8766`。默认仅监听回环地址，Windows 经 SSH 隧道连接；采集仅在上位机点击开始后打开 ADC/IO，停止或断线时清理。硬件采集时应独占传感器接口，避免同时运行其他 ADC/IO 示例。电脑调试可执行 `py -3 src/board/sensor_server.py --simulate`。

台下摆正专项用 `py -3 tools/board_dev.py deploy --target align` 同步。板端进入 `~/hsy/ceshi`，结束正在采集的传感器服务和底盘控制程序后运行：

```bash
sudo python3 -m fightcar.align_test --hardware --measure
sudo python3 -m fightcar.align_test --hardware --survey
sudo python3 -m fightcar.align_test --hardware --teach
```

`--measure` 只读 ADC 5/6 与 IO 5，可在未标定时看原始值。填写 `config/align_test.json` 的 `front_calibration` 与 `rear_calibration` 后，用 `--teach` 手动摆正取参考和，再摆成斜对并按回车开始转动。已知范围时可用 `--sum-range 最小值 最大值`（厘米）直接开始。标定支持 `{"a": ..., "b": ..., "adc_range": [下限, 上限]}` 对应 `d=a/ADC+b`，或 `{"points": [[ADC,厘米], ...]}`，只在标定区间内换算。默认原地旋转控制值 360、60 秒超时。距离和连续合格后先停车，等停车指令发完再稳定复核，显示距离和与 IO 5。实车在同一朝向下曾读到两种电平，朝向需现场确认。摆正专项不执行登台。

采集帧包含所选 IO 0～7、ADC 0～8、试次编号、连续序号及读取起止时间。时间为板端单调时钟，不能当作日期，也不代表所有通道同时采样；ADC 保留原始码值，不预设实物位数或参考电压。请求频率默认 50 Hz，可设为 1～1000 Hz，实际读取速度以时间戳统计为准。

`--survey` 用于车尾正对同一条台阶时的多点静止测量。后距量后探头到台阶立面，前距量前探头到前方被测面。输入 `后距 前距`（厘米）或只输入后距，随后开始 3 秒采样。输入 `q` 退出。每组显示前距、后距与逐帧距离和的中位数、范围和有效帧数，并保存尺量值、原始数据和换算值到板端 `measurements/alignment/`。配合 `--survey-log` 可续写原有记录。此模式在每组结束后释放传感器接口。

台下车尾对台的 `--curve` 模式用 `rear_alignment_curve` 配置比较前后估计距离之和。前测距 ADC5 装得比台阶高，车尾朝台时，前探头用来测对侧围栏。用前距查该位置的正对参考和，比较当前和的偏差。首版根据尺量后距 11～31 cm 的五组数据分段插值，前距域约 25.0～66.3 cm，超范围无判定。前后各取 5 帧中值，偏差 ±1.5 cm 内连续 6 帧命中再停稳复核。配置范围、容差和确认帧数可在 `config/align_test.json` 调整。测试时保持在同一段台阶和围栏间，退出只读采样后再启动转动模式。

```bash
sudo python3 -m fightcar.align_test --hardware --curve --measure
sudo python3 -m fightcar.align_test --hardware --curve --speed 360
```

转动模式从静止采样开始，未命中时低速逆时针旋转，到候选区间先停，停稳后仍命中才报告；60 秒超时停车。现场标签用于回放核对。这条曲线只反映采样位置的参考关系，IO5 保留原值，停车仍应现场确认车尾朝向。

## 台下角落与直边定位

核对两个前低探头的换算距离时，可直接运行双前距离对照工具。

```bash
python3 /home/bcsh/hsy/ceshi/corner_entry/fightcar/distance_check.py
```

程序从自身所在目录寻找配置，连续显示 ADC1、ADC2 的即时距离和最近五帧配对中值，以及“右减左”的距离差。两路均在表格范围内时才给出数值差，范围外显示状态。现有左右表在同一标定位置会换算为相同距离，实际摆位的偏差与波动由输出显示。`--window 1` 查看即时值，`--samples 20` 采 20 帧后退出。

电脑同步 `py -3 tools/board_dev.py deploy --target corner_entry`。在鲁班猫的 `~/hsy/ceshi` 运行以下入口。

```bash
sudo python3 -m fightcar.corner_entry --hardware --measure
sudo python3 -m fightcar.corner_entry --hardware --locate-only
sudo python3 -m fightcar.corner_entry --hardware
```

第一条只读六路原始 ADC、换算距离与单帧候选。第二条会转动和沿边行驶，到车尾正对直边即停车。第三条在复核通过后接已有的助跑登台流程，可用 `--climb-speed` 调冲台控制值。

定位起步、扫描、沿边移位和车尾摆正根据六路测距执行。灰度用于完整模式中后续的助跑前检查和登台复核。只测试台下定位时使用 `--locate-only`，成功后停车。

初始粗搜索与移到直边后的搜索采用连续自转，每轮实时采样，命中候选朝向后发完停车指令，再停稳复测。双前复扫后的回正、寻找车尾朝台的朝向也用实时停止条件。局部左右复扫与侧向墙距寻峰使用停稳采样，墙距寻峰采用半个 `turn_pulse_s` 的步长提高定向分辨率。

加 `--speed 180` 可指定本次沿边前进的控制值，范围 1～512。自转控制值在 `corner_entry.json.turn_speed`，冲台控制值用 `--climb-speed` 指定。`--measure` 模式持续显示读数。

沿边前进默认值是 `corner_entry.json.forward_speed`。最后车尾摆正使用 `align_test.json.spin_speed`。修改文件后重启入口，终端会打印本次定位的前进和转向控制值。

定位运行中每 0.5 秒打印左前 ADC1、右前 ADC2 的换算距离、右减左再减偏置的差值、当前容差及阶段（搜索、左右短转复核、角落移位、车尾摆正）。未知和远值分开显示，未知值不沿用上一帧距离。命中停车条件、停稳后失去候选、左右复核失败时立即打印原因。双前齐平但仍判待确认时，附上前高、左右和后距，方便查找其他未满足的条件。日志使用原有采样，不额外启动采集；运动与阈值逻辑保持原样。隔离部署版本需在 `~/hsy/ceshi/corner_entry` 中重启 `sudo python3 -m fightcar.corner_entry --hardware --locate-only` 才能看到新日志。

起步及停车后的五帧汇总会显示其余四路距离；无法得到稳定距离时，分别列出有限、稳定、远值及无效帧数。进入角落沿墙寻向时打印六路判定依据及五帧原始 ADC；该阶段跟踪侧墙距离的下降和回升，不以双前齐平为结束条件。每个短转步骤后打印前高远值、侧墙有效距离、墙距匹配或最低点变化的检查结果，避免将沿墙寻向误认为持续微调车头。

左前低 ADC1、右前低 ADC2、前高 ADC5、左 ADC3、右 ADC4、车尾 ADC6。假设两个前低对称且平行朝前。先在已知直边正对位置量取两前低的距离差，将“右低减左低”填入 `pair_bias_cm`，根据静置波动调 `equal_cm`。四个侧面及前低探头的具体标定可在 `calibration_overrides` 按探头名填写，未填写时引用原摆正专项的厘米换算表（车尾用后测距表，其余用前测距表）。

有效标定范围内 ≥`far_cm` 的距离算远。对每个探头分别采集远处、近处和斜射样本，只有能区分的远处原始 ADC 区间才填写到 `far_adc_bands`，例如键名 `high` 对应前高探头，值为最小和最大原始码的数组。初始为空，超量程回波会显示“未知”。直边候选要通过左右小扫、差值反号与回正复核；阈值和小扫时长是首测初值。

2026-11-24 逐路标定已加入 `calibration_overrides`。ADC3/4 各有 14 个探头到边墙的测量点，有效范围为 7～33 cm。ADC1/2 各有 14 个记录点，ADC5 采用后间隙 11～27 cm 的 9 点单调段；后间隙 1～9 cm 对应的 ADC5 存在重叠，显示为范围外。三只前探头的 `distance_reference` 为 `rear_gap_cm`，记录的是车尾距台阶的间隙。

用户确认车尾距台阶 1 cm 时，前低距外围栏约 40 cm。当前 `distance_offset_cm` 为 41，前方距离按 `41 - 后间隙` 计算。前低有效标定段约 14～40 cm，前高采用的单调段约 14～30 cm。前高统一表示到前低参考面的等效距离，物理窗口前后位置有差异时可重新给定基准。历史摆正参考和继续用原 ADC5/6 换算，避免逐路新标定导致旧参考曲线失配。

用户随后确认左右及前高至少 80 cm 内无遮挡，采集 100 帧后填写 `far_adc_bands`，左 ADC3 为 19～41、右 ADC4 为 223～494、前高 ADC5 为 28～242。左右各覆盖本组 100 帧，前高覆盖 87 帧。前高另有 8 帧与近距标定重叠，5 帧处于区间外，停稳时要求 5 帧中至少 4 帧支持同一远值或稳定距离。超出表格和已确认远值区间的读数显示“标定范围外”。这些区间需在不同摆位继续复核。

斜对尖角或正对角落外围墙时，分段转动，用侧向墙距的局部最低点和车头余量确定沿边方向。侧探头持续看到台阶后，按后距增量确认已向边内行进。车尾进入已确认的远值区时，使用连续短行驶段作近似，随后仍需复扫直边。端部余量和停转角度须实车验证。六路不能支持判断、沿墙方向不明或摆正超时时停车。 [角落定位参数](../../config/corner_entry.json)

## 摆正后自动上台专项

电脑执行 `py -3 tools/board_dev.py deploy --target auto_climb` 部署。实车从原曲线标定的同一条台阶与围栏之间开始，让车尾大致朝向台阶。摆正后沿车头方向驶离台阶，后 ADC6 的距离估计增加 10 cm 后停车复核，再换向让车尾先上台。助跑准备中，前 ADC5 估计距围栏 ≤15 cm、测距超量程或灰度异常时停车结束。两路达到台上阈值时立即请求停车，默认冲台上限 2 秒。

```bash
cd ~/hsy/ceshi
sudo python3 -m fightcar.climb_after_align --hardware --retreat-cm 10 --climb-speed 1023
```

加 `--measure` 只读灰度。`--climb-only` 用于手动摆正后的助跑上台，`--retreat-cm 0` 从当前摆位冲台。实车测试前先退出只读和其他采集。起步时检查车尾朝台阶，曲线吻合可能出现在两种车身朝向。

[登台配置](../../config/climb_after_align.json)中的数组顺序为前 ADC7、后 ADC8。两路台上阈值暂用 1200，台下阈值暂用 1000。停车指令发完后，两路需稳定达到台上阈值 0.30 秒。助跑距离使用已有前后测距标定估算，默认拉开距离的控制值为 180，冲台为 1023。配置里的 `drive_reverse` 用于直线助跑与冲台。部署时板端已有配置会保留，已有旧配置的板子需合入新的助跑参数和轮向。

## 前进与倒车防掉台专项

先在电脑执行 `py -3 tools/board_dev.py deploy --target edge_stop`。板端进入 `~/hsy/ceshi`，退出其他传感器采集或电机程序后运行：

```bash
sudo python3 -m fightcar.edge_stop --hardware --speed 180
```

按回车起步。前后灰度连续达到起步阈值、前光电均未触发后，左右轮给同一控制值。前爪下面的 IO1、IO2 任一路触发，立即取消待发前进指令，优先发送双轮停车。指令发完后等待 `r` 加回车重新检查并起步，也可以用 `q` 或 `Ctrl+C` 退出。

前光电的通道和触发电平在 `front_photo` 中配置，默认台内为 0、触边为 1。前进使用光电时，两路灰度起步阈值默认 600，前 ADC7 ≤400 也会停车。未配置前光电的旧车使用前灰度停车阈值 900 和起步阈值 1000。`--speed` 接受 1～512 的驱动控制值，默认 180。加 `--measure` 可只读灰度与前光电。同步时若保留了板上的旧配置，需要把 `front_photo` 合入板端的 `config/edge_stop.json`。 [专项参数](../../config/edge_stop.json)

前进防掉台入口加 `--recover` 可进入触边后倒车、转向并继续行驶的巡逻流程。

```bash
sudo python3 -m fightcar.edge_stop --hardware --recover --speed 180
```

倒车先静态检查后光电，再退出采集并运行实车测试。

```bash
sudo python3 -m fightcar.edge_stop --hardware --reverse --measure
sudo python3 -m fightcar.edge_stop --hardware --reverse --speed 180
```

左后 IO6、右后 IO4 及触发电平 1 在 `rear_photo` 中设置。两只探头都在台面上时应为 0，单侧刚悬空时对应一路应为 1。倒车前，两路灰度和后光电都须通过起步检查。倒车时任一后光电触发即停车，日志会报告触发侧。手动复位前先移回台面内。首次实车验证先在台中确认车尾先走，再确认两只探头均能在同侧后轮到达台边前触发。

## 台上巡逻专项

在电脑项目根目录同步：

```powershell
py -3 tools/board_dev.py deploy --target patrol
```

在鲁班猫进入 `~/hsy/ceshi`，从台面中部开始测试：

```bash
sudo python3 -m fightcar.patrol --hardware --speed 180 --turn-s 0.8
```

前光电任一路触发时停车，停稳后短倒车。倒车时后灰度或后光电触边就结束。退回后若前光电仍触发，保持停车，前光电恢复且前灰度达标才允许转向。转向和随后的刹停阶段暂停后方触边判断，前光电或前灰度低值触发仍会停车。转向停车指令发完并等待 0.12 秒后恢复后方检测，确认台面后继续直行。Ctrl+C 结束巡逻。不带 `--hardware` 可用模拟输入跑完三轮。

`--backoff-s` 调整倒车时长，默认以控制值 180 倒车 0.3 秒。`--turn-s` 调整转动时长，默认以控制值 360 转动 0.8 秒。时长从两路对应指令发完后计时，实车倒车距离和转角需测量。[巡逻配置](../../config/patrol.json)提供台边阈值、倒车和转向参数，[防掉台配置](../../config/edge_stop.json)提供接线、底盘方向和低读数停车阈值。


上位机的运动标记仅记录实验事件，服务端不控制轨道。发送队列溢出或硬件异常时会报告不完整；厂商调用长期无响应时停止接受后续采集，需人工检查控制器并重启服务。

