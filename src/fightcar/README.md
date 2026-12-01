# 自主比赛程序

## 搜索模式切换

统一使用原 `push_test` 入口，不再保留单独的连续版入口和重复配置。相机预览保持运行，另一个终端选择：

```bash
# 分段搜索：转一下、停稳观察
sudo python3 -m fightcar.push_test --hardware --loop --speed 400 --push-speed 400 --search-mode step
# 连续搜索：无目标时持续旋转
sudo python3 -m fightcar.push_test --hardware --loop --speed 400 --push-speed 400 --search-mode continuous
# 从台下开始的全流程，同一参数只影响台上搜块
sudo python3 -m fightcar.match_run --hardware --speed 400 --push-speed 400 --search-mode continuous
```

`approach_test` 独立入口也支持此参数。省略时读取 `config/approach_test.json.search_mode`，当前默认 `step`；命令行只覆盖本次运行，不写回 JSON。搜索速度统一改该文件的 `search_speed`。连续模式不使用 `search_turn_s/search_pause_s` 的分段停顿，也不暂停转动期间的候选选块，但目标确认、触边、视觉失效等仍可能要求停车。其他靠近与推行参数共用原配置。不加 `--loop` 只试一轮，不带 `--hardware` 仅模拟。清理板端旧连续配置前先对照备份，保留自行调过的参数。

## 独立围栏视觉摆正测试

入口 `python3 -m fightcar.wall_align_test`，只识别黑色围栏上沿的二维图像倾角，不使用其他传感器，也不接入原app/上台/推块流程。需在鲁班猫根目录用 `.venv-vision/bin/python` 运行；程序自己打开摄像头，先退出其他占用摄像头的预览。默认只显示角度和识别画面，不加载电机接口。

```bash
cd ~/hsy/ceshi
.venv-vision/bin/python -m fightcar.wall_align_test --camera 0
# 确认画面选中的是围栏后，Ctrl+C退出观察，再启动视觉控制：
sudo .venv-vision/bin/python -m fightcar.wall_align_test --camera 0 --hardware --speed 350
```

程序仅原地转动，按“停车取新帧→稳定角度复核→短转→再停稳复核”执行。目标0°、容差2°、连续3帧稳定；基础短转0.12秒，接近目标会缩短脉冲，停稳间隔0.3秒。角度属于图像，不是真实车身偏航；正对时参考不为0可用 `--target-angle` 或配置的 `control.target_angle_deg` 补偿。负图像偏角默认使用当前搜块程序的正左/负右转向约定，实车方向反了用 `--flip-turn`，或改 `control.turn_sign`。连续两次转动后同向误差明显增大会停车。丢线/旧帧/相机故障/超时停止，Ctrl+C退出发完停车；无光电防掉台功能。

参数在 `config/wall_align_test.json`：`control.turn_speed`、`turn_s`、`settle_s`、`tolerance_deg`、`target_angle_deg`；识别区域 `detector.roi` 为[x起点,y起点,x终点,y终点]的0～1比例。优先筛选线上方亮、下方黑的长边缘，多条方向冲突则不控制。相机模式从 `config/vision.json.camera` 读取，并按已有内参与畸变矫正；分辨率不一致会报错。

只读网页监听板端127.0.0.1:8082。Windows另开SSH转发 `ssh -b 192.168.3.21 -L 8082:127.0.0.1:8082 bcsh@192.168.3.88`，再访问 http://127.0.0.1:8082 。网页只观察，不能启动电机。图片测试用 `--image 路径 --output 标注图.jpg`，不套用小车内参，且禁止同时加hardware。部署目标 `wall_align` 共14个运行/配置文件，发布包 `fightcar_wall_align_ubuntu.zip`；实际板端本次只新增入口、检测、采集依赖和独立配置，没有覆盖已有相机标定和底盘方向。

## 独立ID0偏边短推试验

本试验不接app、match_run或push_test，默认假设操作者已把车放在台面上，目标0及邻近1/2可见。先停止其他控制小车的程序，保留相机预览。只看方案：`python3 -m fightcar.selective_push_test --observe`；实际分段靠近/偏转/短推一次：`sudo python3 -m fightcar.selective_push_test --hardware`。不带两种开关时只输出示例规划，不打开硬件。

独立配置在config/selective_push_test.json：用户提供车头宽bumper_width_m=0.30、镜头到车头前沿camera_front_m=0.50；相机俯角camera_pitch_deg=0和后沿余量camera_rear_m=0.15仍是示例，需要按实物核对。块边长按现有15cm，保护余量clearance_m=0.05。先靠近到约90cm观察距离，再在正面/左前沿/右前沿中检查候选，不能照搬原主程序20cm切换阈值。test_push_s默认1秒，分成move_step_s=0.1秒的小段，每段停车取得新画面后再检查；这是短行程验证，不是直接推到台下。

只允许全为ID0的方块成为目标。其他可见方块均作为障碍，尤其已见ID1/2丢失、只见标签却无中心、视觉冲突/过期、前后光电非台内，都结束试验。正向平移按车体矩形扫掠区检查，旋转按外接圆，方块按任意平面朝向外接圆；还检查0的预测推行轨迹。选择偏边后固定接触侧，条件变坏不自动换侧。真实紧贴的块可能无保守可行解，会明确拒推，不能宣称“偏个角度一定不会带动1/2”。模型不包含摩擦、接触转动或视野外物体，几何候选可行不等于实车保证安全，需在实验摆位验证。

此入口只复用底层驱动、IO读取和现有forward_sign，不修改其他程序。终端显示0与邻块的中心距离、选定接触侧、方向误差及停止原因；可配合原相机网页观察。部署目标selective_test，独立包fightcar_selective_test_ubuntu.zip；该包仍需要板端已有厂商接口和另外运行的视觉服务。

## 原摆正登台与实车推块的组合入口

后IO6/IO4的台上动作保护和触边退回已增加逐路滤波：push_test.json.rear_confirm_ms默认50毫秒，至少两次有效采样并持续达到门槛才更新状态。短跳变恢复0时清除候选异常；后方初始未知或超过0.25秒缺采样时先停车重新确认，不假定安全。两路计时互不累加，读数无效/读取超时不滤掉。起步及登台完成后的平台分类仍按match_run.json.confirm_s（默认0.25秒）稳定确认。实际反应精度受控制循环采样周期影响。

先在另一终端保持 `.venv-vision/bin/python -m fightcar.vision.web_preview --camera 0` 运行，再在 `~/hsy/ceshi` 执行 `sudo python3 -m fightcar.match_run --hardware --speed 300 --push-speed 300`。默认上台后循环推块；加 `--single-push` 只做一轮。`--hardware --measure`只显示后光电判定，不控制电机；不带hardware时仅演示阶段流转。

组合入口默认明确从台下出发，不再根据起步IO6/IO4的0/0跳过登台。摆正、靠墙和倒车登台期间不读取后光电；原platform_entry动作完成并停车后，才恢复后光电检查，稳定检测到支撑面再进入推块。两路0可能也来自出发区地面，不能单独证明已登台；判断依赖指定起始阶段和完整登台动作。已在台上调试时必须显式加--start-on-platform或直接运行push_test。台上组合模式仍带--platform-guard，后光电持续异常时停止。灰度不参与动作判断；后测距ADC6仍正常用于台下定位，与数字光电IO6是不同通道。

组合参数在config/match_run.json，entry段对应原脚本的距离门槛、转速、靠墙速度、登台速度和时长；角落的3秒倒车、靠墙2秒等动作仍由原脚本逻辑负责。entry_dir默认corner_entry。两阶段用独立子进程顺序执行，各自释放ADC/轮控后才交接，避免两套方向映射混用及同时占总线。Ctrl+C、中断或登台进程超时会停止子进程并补发该阶段的停车指令。

`match`目标/部署包含完整的 `src/board/corner_entry/` 运行清单，其中 platform_entry.py 原名corner_simple_copy.py；保留该目录现场fightcar/board、配置和厂商包装层，仍需板端libuptech.so。已有不同的隔离依赖与标定不会直接覆盖。后探头读到台面只能直接确认车尾附近状态，不能单靠两路0证明前轮也已上台，因此保留完整登台时序，需现场复核整车到位和后光电响应。

本包提供默认 `climb` 登台、`approach` 台上靠近、`follow` 持续跟随、`push` 台上搜块/推行/退回，以及 `mission` 从登台开始的组合任务。入口均为 `app.py`。登台及脚本模拟只需 Python 3.8+ 标准库；真实视觉任务还需 [AprilTag视觉模块](vision/README.md) 的依赖和标定。

## 实车搜块与靠近专项

保持 [相机浏览器预览](vision/README.md#鲁班猫相机的浏览器预览) 在鲁班猫上运行，把小车放在台面上留出原地转动空间。板端执行：

```bash
cd ~/hsy/ceshi
sudo python3 -m fightcar.approach_test --hardware
```

默认搜索 AprilTag ID 0。当前视野没有目标时逆时针原地转动。看到目标后使用停稳的新画面；偏角在 steer_acquire_deg（当前30°）以内即可直接差速前进，靠近阶段边走边修。偏角小于等于2°时两轮同速，行进中超过steer_realign_deg（当前35°）才停车重新对准，回到30°以内再恢复前进。推块切换距离内仍按align_deg完成最终对准与停车复核。相机到方块中心的直线距离首次测得不超过 50 cm 就停车并结束。丢失目标或画面先停车，任一已配置的前后光电触边时结束测试。靠近专项不再读取或判断灰度，起步不要求 ADC7/8 达到 600；光电共用的 ADC/IO 接口仍会打开。Ctrl+C 退出并停车。不带 `--hardware` 时使用模拟输入。

在平地上单测靠近流程时加 `--no-edge`，本次还会关闭光电触边检测。程序按视觉距离、目标状态和时限决定停车。

搜块默认采用分段转动，减轻转动时的画面模糊。`config/approach_test.json` 中 `search_mode: "step"` 表示每次转动 `search_turn_s`（默认0.2秒），停车观察至少 `search_pause_s`（默认0.4秒）。转动和观察都从对应轮控指令发完后计时；没有停稳后采集的新画面时保持停车。发现目标后停车并用新画面对准、靠近。暂停期间仍检查光电、相机状态及超时，不使用长时间阻塞等待。转速仍由 `search_speed` 设置；这是按时间分段，不保证每步固定角度。需要对照时将 `search_mode` 改为 `"continuous"` 恢复连续搜索。此开关只影响未见方块时的搜索，不改变原地对准或持续跟随入口。

从台下开始时，先将车尾对准台阶，加 `--climb-first` 启动定时冲台。默认控制值 1023，持续 3 秒，从两路冲台指令发完后开始计时。到点后停车，按上台处理并等待停稳后的新画面，然后开始搜块和靠近。前后光电触边检测从冲台停车后开始，触边会停车结束。实际登台是否完成要现场观察。

```bash
sudo python3 -m fightcar.approach_test --hardware --climb-first --climb-s 3 --speed 180
```

加 `--speed 220` 可临时把靠近控制值上限设为 220，范围 1～512。进入靠近时的偏角、差速死区、重新对准阈值和差速增益在 [config/approach_test.json](../../config/approach_test.json)。差速修正时，仅调低一侧控制值，最大降低 35%。接线和防掉台阈值沿用 [config/edge_stop.json](../../config/edge_stop.json)。电脑端首次同步使用 `py -3 tools/board_dev.py deploy --target approach_test` 和 `py -3 tools/board_dev.py deploy --target vision`，更新视觉模块后重启预览。

`approach_test.json.forward_sign` 为靠近平移方向，允许 `1` 或 `-1`，不改变搜索及原地对准指令。电脑原底盘映射默认 `1`；当前鲁班猫主目录的共用电机层已有前后方向交换，按用户实测将板端此项设为 `-1`。它不修改共享底盘配置，也不影响板端后续加入的持续跟随入口。方向修改后须重启靠近程序。

## 实车推块至前光电触边

当前push_test采用分段前触边恢复：用户确认后IO6/IO4在台内均为0。前触边后先停并保留edge_pause_s停顿；后方正常才按backoff_speed倒退一整段backoff_s，然后完成停车、等0.12秒再检查前IO2/IO1。前方稳定正常front_clear_s（默认0.1秒）则结束；仍触边就再退一段。运动中不因前光电瞬间恢复而截断这一段，但后方任一路异常立即停止。front_recovery_timeout_s为包含发送/停车/检查的总恢复上限，当前板端3秒；余量不足完整下一段时保持停车。backoff_s重新作为每段后退时长，板端当前1秒，实际距离须实测；没有编码器，不保证固定厘米数。该规则只用于push_test，巡逻及原drop.py（现edge_confirm_first.py）未变。--measure显示前后光电。

没有固定“三块”限制：`cycle_round_limit=0` 表示不限轮数，`target_select_frames=3` 只是锁定确认帧数。当前支持搜索巡逻：累计8秒新鲜画面仍未得到有效目标，就前进0.5秒换位，再重新停稳搜块，直到找到方块。相机缺帧/过期不会累计为“没找到”，也不会触发盲目前进。参数在push_test.json：`patrol_search_s`、`patrol_forward_s`、`patrol_speed`（默认300）、`patrol_backoff_s`（默认0.4秒）、`patrol_turn_s`（默认1秒）。短移按时长估算，不是编码器测距。

巡逻前进和巡逻换方向均持续检查前IO2/IO1；任一路触发先停车，短退后确认前方已回台内才转向。退回后仍触边、巡逻转向再次触边、相机失效或IO异常就停车。后方检测维持此前关闭设置，巡逻短退有时限。巡逻移动与避边不增加推块轮数，仍用现有目标选择和停稳搜索。此规则独立于用户要求忽略光电的“推完后的轮间定时转向”。

当前确认失视后的处理是重新搜索：短暂丢失先停车等待，超过 `approach_test.json.lost_timeout_s` 或推行前中心复核失败后，关闭旧目标读取器、解除锁定，用新画面重新分段搜块。丢失不计作完成一轮，也不把丢失的临时编号加入已处理名单；重新找到同一块或另一块都可以继续。重新搜索时只有标签但没有可用中心也会继续扫描，出现有效中心候选后仍停稳确认再锁定。单轮和 `--loop` 均启用；相机缺帧时不旋转，IO异常、推行超时、持续无有效相机数据或搜索总超时仍结束，不做无条件重启。

`push_test` 在 `search_mode="step"` 时，未锁定目标的搜索转动期间暂停候选确认，并屏蔽控制端缓存的运动帧。停车指令全部发完后再留 `approach_test.SETTLE_S`（当前0.12秒）停稳间隔，只用之后采集的新帧累计选块确认。相机预览仍持续检测和显示，不为每步重新打开相机。锁定后的对准、差速靠近、失视补前进保持实时反馈；`continuous` 模式保留旧的连续选择行为。锁定刚发生但主循环尚未读到时，过时的搜索转动指令会被停车替代；触边后的直线退回不受该搜索门控阻止。

触边停车后默认先等待2秒，再短退和轮间转向。等待时长由 `push_test.json.edge_pause_s` 控制（0～10秒），从停车指令发完后计时；等待期间保持零轮速，不读取触边信号，Ctrl+C仍可结束。

`push_test.json.lost_forward_s` 控制靠近/对准阶段的失视补前进，当前默认0（关闭）；旧补前进逻辑可手动设置为1秒。必须此前已得到锁定目标的有效中心，且当前有更新的、新鲜相机帧但缺少该目标中心，才沿原前进方向补走；相机断流或帧过期仍停车。每次失视只补一次，从两路指令发完开始计时；重新得到有效中心则恢复正常控制。补走后仍无中心就停车等待，原 `approach_test.json.lost_timeout_s` 从最后有效观测计时且包含补走时间，可能提前终止补走。前光电继续优先处理，目标编号不变；此选项仅由推块入口启用，普通靠近和持续跟随默认行为不变。

加 `--loop` 开启多轮试推：任一前光电确认触边后，停车、短退，直接定时转向；这段过程不再读取触边信号，也不等待双前触边或恢复0，下一轮搜块/靠近时恢复前光电检查。默认转向控制值360、持续1秒，不是精确转角。命令示例：`sudo python3 -m fightcar.push_test --hardware --loop --speed 300 --push-speed 300`。`--rounds 2`只运行两轮；不指定时按 `cycle_round_limit`（默认0、不限轮数）运行，Ctrl+C结束。相机保持另一终端运行。不加 `--loop` 保留单轮模式；模拟循环默认两轮，不启动硬件。

轮间参数在 `push_test.json`：`cycle_turn_speed`、`cycle_turn_s`、`cycle_turn_direction`（1或-1）、`cycle_round_limit`。转动从指令发完计时；下一轮起步已有触边、IO异常、失视或超时仍会结束。原来的等待台内参数cycle_clear_s/cycle_clear_timeout_s及单侧触边摆正步骤已经删除。接近途中触边也可完成退回和转向继续下一轮，但日志明确标记“未进入推行”。新一轮拒绝转动前的缓存画面，并忽略本次程序已处理的临时方块编号；编号改变后不能永久识别同一实物。轮数是触边处理次数，不代表确认落台数量。外层循环在 `push_cycles.py`。

多个方块都贴ID0时，先重启相机预览启用同ID实例分组。画面中的B1/B2是临时方块编号，不是AprilTag ID；同一块的多个面仍合并到一个中心。`push_test`默认选择相机距离最近的候选，连续3张不同时间戳的有效画面确认后锁定，终端显示“锁定方块 B…”。锁定后不会因为另一个块更近而换目标；锁定块缺失时不使用其他同ID块的位置，按下述补前进和失视超时规则处理。进入直推后的规则仍沿用既有流程。`push_test.json.target_select_frames`调整初始确认帧数。相同标记的实例关联依赖相邻帧几何位置，不是永久身份识别；紧贴、交叉或大幅跳变可能无法可靠关联，此时应停车复测。

前光电现统一使用 `ADC_IO_GetAllInputLevel` 批读，再提取IO2/IO1。运行中两路分别确认触发，默认需连续有效采样为1且跨度达到20ms；短跳变恢复后清零，不累计两路时间。`push_test.json.front_confirm_ms` 调确认时长；独立脚本 `edge_confirm_first.py.FRONT_CONFIRM_MS` 是独立脚本的同名用途常量。日志显示过滤次数和确认跨度。起步已有触边原值、读取异常仍停车；采样间隔超过100ms且当前触发时保守停车，不把长时间缺采样当稳定证据。采样间隔与确认时长不同：push_test引用 `fightcar/edge_stop.py.PERIOD_S`，建议保持0.02秒；降低采样频率会增加实际确认延迟，不能消除运动引起的干扰。

独立入口 `fightcar.push_test`，参考原板端 drop.py（现 edge_confirm_first.py）：左前IO2、右前IO1，台内0，任一路1即停车；停车后默认以120控制值短退0.4秒。edge_confirm_first.py维持原来的定时退回且不读取后光电；push_test已按上述反馈恢复规则重新接入IO6/IO4。不使用灰度，不改原来的50cm停车入口或比赛app。搜索/靠近复用既有相机预览和分段搜索，保持相机程序在另一终端运行。

```bash
cd ~/hsy/ceshi
sudo python3 -m fightcar.push_test --hardware --speed 300 --push-speed 300
```

默认对准并靠近到相机距方块中心30cm，停车后用两帧不同时间戳的新画面再次确认距离和角度，再持续直推到前光电触边。推行阶段允许Tag离开画面，直推最多5秒，超时或IO异常停车。触边报告“推行结束，方块掉落未确认”，不把触边等同得分。前光电从搜索阶段就检查，起步已触边时不启动，接近途中触边则终止本轮并短退。

`config/push_test.json` 保存 `push_start_distance_m`、`push_speed`、`push_timeout_s`、`backoff_speed`、`backoff_s` 和 `front_photo` 接线/电平。`--push-distance-cm 30` 临时改变推行切换距离，`--speed`只调整靠近速度。30cm是待现场验证的调试初值，不代表已发生接触；若Tag在此之前失读，需要调整相机机位或切换距离。推行与退回沿用 `approach_test.json.forward_sign` 的实车方向修正。每段运动时长从指令发完开始计时，未经编码器测得实际距离。

只查看前后光电、不打开电机或相机连接：`sudo python3 -m fightcar.push_test --hardware --measure`。不带 `--hardware` 时仅运行假输入流程。电脑部署目标为 `push_test`，部署包为 `fightcar_push_test_ubuntu.zip`；当前实车共享模块已有现场改动，本次只定点更新推块依赖，没有覆盖共享底盘或队友持续跟随代码。

## 持续跟随目标

`app --task follow` 独立运行，不改变mission的登台/推块流程。初始化与台上确认→搜索→锁定同一方块→对准→持续在前进（follow）、保持距离（hold）、后退（backoff）之间切换。保持距离不会结束任务；目标再动就继续调整。当前目标仍是带标签的方块中心，不是行人或无标签车辆。

- `behaviors/follow_block.py`：距离与偏角控制，继承靠近行为的搜索、身份锁定、图像检查和避边恢复；仅替换 `_drive_to_target`，不读取仿真轨迹。
- `follow.py`：复用 `approach.py` 的单线程主循环和 `ApproachTask` 保护仲裁，注入跟随行为；后台视觉和电机发送方式不变。
- `robot.json.follow_block`：距离、停止带/重新起步余量、前后速度和转向参数。目标名单、机位俯仰、锁定帧数、搜索/失视时限沿用 `approach_block`，详见[参数表](../../config/README.md#持续跟随参数)。

默认相机到方块中心的**水平前方距离**为0.50m（不是车头到方块表面的间隙）。进入0.46～0.54m停止纵向运动；停住后，超过0.56m才前进，低于0.44m才后退。仍按中心偏角调整朝向，超过20°先原地重新对准。距离或原始距离≤0.20m锁存停车。速度是驱动控制值，运动中存在采样/发送滞后及跟随误差，不能把停止带当作保证的跟随精度。

灰度故障停车→四角光电避边→视觉跟随，后退时同样检查后角。当前图像丢目标/过期立即停车，短时重现重新对准同一身份，丢失超时结束，不自动换目标。持续任务由Ctrl+C/关闭窗口/重置终止，或由 `runtime.max_run_s` 总时限保护停止；仿真默认90秒，超时退出码1、主动中断130，并非到距离后成功结束。

电脑项目根目录：

```powershell
$env:PYTHONPATH = "src"
.venv-sim\Scripts\python.exe -m fightcar.app --sim3d --scenario follow
```

或双击仿真启动脚本后选择“目标跟随”。实车仍需完成相机标定、目标身份/中心映射、机位、边缘接线及阈值配置；部署 `competition` 和 `vision` 后，在板端代码目录人工运行 `sudo python3 -m fightcar.app --hardware --task follow --config config/robot.json`。本次只在电脑验证，不自动部署或运行实车。只需脚本演示时可用 `--task follow --simulate`，它按时间生成示例位置，不代表闭环验证。

## 组合流程与3D仿真

电脑运行 `python -m fightcar.app --sim3d`，或双击 `src/desktop/启动3D仿真.cmd`，详见[仿真说明](../simulation/README.md)。仿真运行原行为与控制代码，通过几何反馈闭环；默认参数在simulation.json，不覆盖真实配置。

`mission.py` 只维护一个主循环，按climb→entry→approach→可选push交接，等待每阶段停车发送完成，不重复打开设备。`--task push` 从approach阶段开始并明确开启推行。靠近决策放在 `approach.ApproachTask`，推行由 `push.PushTask` 调度，均有灰度/光电优先保护。

`behaviors/enter_platform.py` 在登台后收爪，低速沿登台方向清出台边；可选 `platform_entry.clearance_s`（默认0，仿真0.8秒）在四角清边后继续驶入，为后续旋转留出空间，再停车确认。行驶计时与停车确认均等待指令发完；只允许登台后方触边，前方危险、灰度降低或总超时则停车。`speed`默认120、`timeout_s`默认4.0，额外留距包含在总时限内。实车需按轮速、车体和探头位置标定。

旧脚本模拟：`python -m fightcar.app --task mission --simulate`。真实组合流程：`python3 -m fightcar.app --task mission --hardware`，需competition和vision部署、真实相机参数和目标名单；本次未实车运行。`push_block.enabled=false` 时组合流程仍停在靠近终点，开启后增加下述推行流程。

## 能量块最小闭环

```text
发现 → 锁定同一方块 → 对准/靠近并停车
  → 低速接近 → 连续视觉距离确认预计接触 → 推行
  → 前角光电触边 → 停车发送完成 → 低速直退
  → 停车并确认四角恢复 → 本次尝试结束（推落未确认）
```

- `behaviors/push_block.py`：纯状态机，只返回Command。沿用已锁定身份，不换目标；当前帧缺失/过期立即停车，超过失视时限结束。原始位置也参与偏离、过近和接触范围检查。
- `push.py`：每轮先灰度保护，再四角光电，最后才读视觉。推行时前角触边结束本次尝试；停车期间另一前角随后触发仍直退，后角/侧边组合、新危险方向、灰度降低或超时则终止。退回时继续采样，不恢复追逐台外原目标。
- `mission.py`：负责阶段交接和单一发送出口；退回计时从两侧指令发完开始，不添加动作等待。
- `perception/target.py`：消除相机俯仰，把相机坐标换成水平前方距离/偏角。视觉原始输出不变。

参数统一放在 `robot.json.push_block`，含接近/推行/退回速度、接触距离及容差、允许偏离、超时和退回时长，详见[参数表](../../config/README.md#能量块推行参数)。接触来自视觉几何估计，没有触碰开关或力反馈。中心前方距离约等于 `车头离车体中心距离 + 方块在前进方向的半宽 - 相机前移量`；实车须按机位、方块姿态和误差标定。实例0.135m只是仿真正向几何值。

采用**对准中心直接推**：不使用方块面法线规划绕行。`block_size_m` 给出正方体边长，`config.push_contact_bounds()` 据此计算从正面到斜面的接触距离范围；保留过近检查，进入推行后增加 `contact_release_margin_m` 防止距离轻微波动导致退出。三个新帧都进入范围才建立预计接触，仍不能当实测接触。

转向只跟随中心偏角：`steer_deadband_deg` 内两轮同速，超过后逐渐修正；偏差增大时前进基值降低，修正期间两轮都向前。超过 `max_lateral_m / max_angle_deg` 则停车结束本次尝试；这两个限制判断的是中心偏移，不是方块面的倾斜角。仿真“斜放方块”默认把方块转45°，可直接验证这一流程。

`edge_reached_unverified` 表示推行和退回正常结束，退出码0表示流程完成，**不表示实车已确认得分**；异常是 `aborted`、退出码1。仿真独立用 `dropped_blocks` 验证是否掉落，行为层不会读取这一真值。当前只做一次尝试，不选下一块，不做推落后的视觉复核或得分判定。

电脑先双击 `src/desktop/启动3D仿真.cmd`，选择“台上推块”或“完整流程”。亦可做无图像的脚本演示：`PYTHONPATH=src python -m fightcar.app --task push --simulate`。原 `--task approach` 始终只靠近停车，不受推行开关影响。

## 靠近方块并停车

在 Windows 项目根目录先演示：

```powershell
$env:PYTHONPATH = "src"
py -3 -m fightcar.app --task approach --simulate
# 四角光电触边：停车、避让、恢复后重新对准并靠近
py -3 -m fightcar.app --task approach --simulate --approach-scenario photo-edge
# 失败分支：lost 丢目标；edge 灰度风险；no-target 搜索超时
py -3 -m fightcar.app --task approach --simulate --approach-scenario lost
```

默认灰度确认已在台上后收爪，原地左转搜索；连续3个新图像确认同一候选后锁定，连续3帧水平偏角在±3°以内后前进，超过±6°重新原地对准。靠近时减速，摄像头到方块中心的前方距离到0.35m时停车并结束任务。全部为可调示例参数；速度是驱动控制值，不是cm/s。模拟提供脚本观测，不证明真实定位和制动精度。

靠近算法在 `behaviors/approach_block.py`，避边算法在 `behaviors/avoid_edge.py`，都只返回指令；`approach.py` 负责采样、保护仲裁、发送及清理；app只选择任务。`vision/stream.py` 后台读相机并用已有VisionPipeline，始终仅保存最新结果。检测等待不会在主线程执行；线程仍会占用CPU，厂商调用、相机缓冲、系统调度的实际延迟需要板端测量。

真实运行前填写 `robot.json.approach_block.target_ids`，只允许名单内的方块中心：启用映射时如 `["block:block_a"]`；不启用融合时可用 `["tag:tag36h11:37"]`，但须填写全局 `block_center_offset_m`。示例ID须替换成实物ID，名单不代表已实现敌我分类。真实模式的空名单、缺少标定/标签尺寸/中心偏移会在打开电机前报错。

摄像头须朝车头、无横滚、位于行进中心线上；可在 `approach_block.camera_pitch_deg` 填向下为正的安装俯仰角，水平相机保持0。距离是消除俯仰后从相机到方块中心的水平前方距离，**不是车头到方块表面的间隙**。原始位置和平滑位置都转换后参与停车；任意一个到阈值就停。近处偏角过大时停车检查。仿真用35°下俯和顶部标签保证接近阶段可见；实车仍需验证近距离视野和实物标签布局。

锁定后不自动换目标；本帧失去目标即停，超过2秒结束任务，短暂重现需重新确认对准。图像年龄超过0.3秒即停，不重复累计同一帧的确认次数。时间从读帧前计算，包含读取和识别耗时，但无法证明摄像头驱动没有历史缓冲。完成/故障后持续调度停车，直到两侧停车指令发完才退出；这不等于机械瞬时停止。

电脑端分别同步两个目标（可先加 `--dry-run`）：

```powershell
py -3 tools/board_dev.py deploy --target competition
py -3 tools/board_dev.py deploy --target vision
```

同步仍保留板端已有不同的robot.json/vision.json，需人工合并新参数。部署后，板端已安装视觉依赖的环境中运行：

```bash
cd ~/hsy/ceshi
# 先运行模拟；实际配置和安装关系核对后才执行第二条
.venv-vision/bin/python -m fightcar.app --task approach --simulate
sudo .venv-vision/bin/python -m fightcar.app --task approach --hardware --config config/robot.json --vision-config config/vision.json
```

独立approach任务从台上开始，到设定距离就停；串联登台用mission，串联台上推行用push。首次默认参数须低速人工核验。

### 本任务的防掉台边界

`perception/edge.py` 使用当前配置的前后两路原始灰度，每路有独立阈值：两路均达到gray_on并保持confirm_s后才允许任务启动；启动后任意一路降到gray_off或以下，立即请求停车并锁存故障，不自动后退或恢复。灰度不经过测距/位置滤波，风险触发也不等待持续确认。夹在on/off之间保持状态。

灰度只测反射强弱，台面黑色区域、环境光和悬空都可能导致变化，不能把“数值低”直接等同已掉台。要实测台面、边缘、台外的分布并核对传感器在车轮前方的提前量和刹停距离；只有前后两点无法覆盖侧边或斜向全部风险。

低位光电IO0～3用于障碍/台阶触发，测距用于上层近物/围栏判断，两者在登台任务中帮助找台阶与摆正；摄像头负责目标身份和相对位置。

四角边缘光电已按老师轮式参考接入靠近任务：`sensors.edge_photo.channels` 顺序固定为**左前、右前、右后、左后**，默认IO4/5/6/7；`active_level=1` 表示高电平触边。与低位光电是独立的一组，通道不得重复或重叠；厂商初始化将这八个IO设为输入。缺这段配置的旧文件仍能运行登台，靠近任务会在打开设备前拒绝启动，需手动合并参数。

优先级为**输入/灰度故障停车 → 四角光电避边 → 方块搜索、对准与靠近**。光电首次触发就抢占，先请求停车并取消未发出的旧轮速/爪目标；停车发完后才执行避让。仅靠近任务启用避边动作，不把台下登台时的信号当作台上边缘。

| 四角触发位置 | 避让方向（沿用老师示例） |
|---|---|
| 左前 / 右前 | 后退，再右转 / 左转 |
| 右后 / 左后 | 前进，再左转 / 右转 |
| 前面两个 | 后退，再右转 |
| 后面两个 | 前进 |
| 左侧两个 / 右侧两个 | 右转 / 左转，再前进 |

每段动作按配置持续，等待该段指令全部发出才开始计时；每轮继续采样，没有动作sleep。段间停车，四角全部恢复且持续clear_s后才进入下一段。最后稳定恢复后，保留原锁定ID，清除旧轮速和对准计数，只接收避边结束后采集的新图像，再重新确认对准；搜索/丢失计时从恢复时重新开始，任务总超时继续有效。恢复前不读取相机结果或执行靠近决策。

出现对角触发、三角/四角全触发、退让中新触发其他角、第二段再次触边、灰度异常或避让超时，就停止任务；不会照搬参考里的未知组合继续前进，也不自动执行卡台攀爬。起始尚未确认台上就触边也停车。单任务最多3次避边，防止追同一台外目标反复往返。完成停车后不会因光电触发重新开始移动。

速度、退让/转向时长都是待实测的控制参数，不代表实际位移或角度；需核对实物传感器方向、高度、有效电平和刹停提前量。光电采样无滤波等待，真正停车仍受总线最小发送间隔及机械惯性影响；本次仅离线验证，不能保证实车不掉台。

## 结构与开发位置

```text
src/fightcar/
├── app.py                 主循环、日志、信号退出和清理
├── approach.py            靠近任务调度、相机输入与脚本模拟
├── push.py                推行调度，灰度/光电优先于视觉
├── mission.py             单循环串联登台、清边、靠近和可选推行
├── config.py              配置加载与启动前检查
├── models.py              不可变采样、环境判断和动作指令
├── vision/
│   ├── apriltag.py         独立 AprilTag 检测、标签/方块的相机坐标估计
│   ├── config.py           视觉配置加载与标定参数检查
│   ├── postprocess.py      可选多标签中心融合、按目标分别进行位置滤波
│   ├── pipeline.py         原始检测和位置处理的独立组合入口
│   ├── stream.py           后台采集识别，向主循环提供最新位置
│   └── web_preview.py      相机识别服务、浏览器预览与目标接口
├── hardware/
│   ├── uptech_adapter.py  厂商接口适配，批量采集与指令发送
│   └── simulated.py       脚本化流程演示
├── perception/
│   ├── filters.py          四路测距因果滤波：关闭、中值、平均或指数平滑
│   ├── edge.py             四角光电解码与灰度锁存停车保护
│   ├── target.py           消除相机安装俯仰，换算水平目标位置
│   └── platform.py        台阶方向、围栏、前后灰度判断
├── control/
│   ├── bus.py             逐条发送调度，停车优先，间隔内继续主循环
│   ├── drive.py           合并最新轮速、刷新与换向停车，复用共享安装方向映射
│   ├── support.py         合并最新支撑爪目标，取消尚未发送的旧位置
│   └── safety.py          采样有效性和指令范围检查
└── behaviors/
    ├── climb.py           定位、摆正、前后登台状态机
    ├── align_platform.py  可选的围栏测距扫描精调，由登台状态机调用
    ├── enter_platform.py  登台后收爪、清出台边
    ├── approach_block.py  方块确认、身份锁定、对准、靠近和停车状态机
    ├── push_block.py      接近/推行同一方块、前触边停车与退回状态机
    └── avoid_edge.py      高优先级光电避边、停车等待、稳定恢复和超时
```

数据流是 `原始批量采样 → 测距可选滤波 → 环境判断 → behavior → Command → hardware/control`。行为只返回指令，不调用 `uptech.py`。同一主循环拥有轮子和支撑爪的输出权。修改登台步骤改 `behaviors/climb.py`，修改环境判断改 `perception/platform.py`，硬件差异改适配层，调参改根目录 `config/robot.json`。

四路测距分别进行实时滤波，配置在 `sensors.distance_filter`；新配置默认3点中值，可选 `none`、`median`、`mean`、`ema`。滤波不新增等待，仅使用当前和过去数据，原始快照保留；灰度和IO不经过该滤波。窗口、EMA系数、采样空档重置及实测对比方式见[配置说明](../../config/README.md#比赛测距实时滤波)。旧板端配置缺少该字段时保持不滤波，需要手动合并新字段才能启用。

比赛 `control/drive.py`、键盘入口和遥控服务共用独立的 `board/motor_control.py`，安装方向映射只在其中的 `motor_commands()` 定义一次。比赛程序用 `control/bus.py` 调度单条发送；旧键盘和遥控服务继续使用共享模块的同步 `send/stop`。比赛程序与遥控服务均不依赖 `keyboard_car.py`。比赛部署包含 `board/__init__.py`、`motor_control.py` 和 `uptech.py`，无需携带键盘入口。原键盘/上位机启动命令保持不变，手动复制时要带上共享模块。

## 主循环中的非阻塞发送

每轮仍先采样、滤波和判断，再把轮速/爪姿态目标交给调度器。若已到下一条指令的允许发送时刻，就发送一条；否则立即返回，主循环照常运行。轮电机和爪共用一个单线程调度器，发送间隔中没有 `sleep`，也不并行调用厂商接口。

- 正常输出顺序是停车优先，其次爪姿态，再是非零轮速。请求停车会丢弃未发送的旧轮速；故障命令没有爪目标，因此也会取消未发送的爪位置。已发出的爪位置保持，不自动回退。
- 换向依据各侧最后真正发出的速度判断；先对两侧各发送两次0，四条发完后才允许发新爪位置或非零轮速。中途更新运动目标不能取消这组停车指令。
- 同一设备只保留最新待发目标，部分指令已经发出时，剩余旧目标会被替换，队列不会随循环增长。支撑爪只发送位置/速度与缓存不同的设备；轮速按 `drive.refresh_s` 到期重新排队刷新。
- 当前最小发送间隔为 `max(0.05, support.command_gap_s)` 秒，对轮速、爪和停车统一生效；从一次厂商调用返回后开始计算。轮询可能稍晚于该时刻发送，不补发密集指令。
- `hardware.apply(command)` 返回当前轮速与爪目标是否全部发出。`app.py` 只有收到 True 才调用 `mark_applied()`，开始该阶段持续时间计时；完成/失败状态也会继续采样，直到终态停车及所需姿态发送完毕才退出。此处“发出”是软件调用完成，不是机械到位或电机应答。

初始化设模式、异常后的尽力停车及退出关闭仍使用同步清理；它们不属于继续执行任务的正常控制循环。输出异常会锁定后续运动请求，必须关闭并重新初始化。单次厂商采集/发送调用仍可能阻塞，日志写盘和系统调度也会占用时间，所以这项改造不保证硬实时或实车固定50Hz。默认脚本模拟仍立即完成虚拟输出；逐条发送由假厂商接口配合虚拟时钟测试覆盖。

## 运行

Windows 项目根目录，模拟左侧靠台后摆正、登台：

```powershell
$env:PYTHONPATH = "src"
py -3 -m fightcar.app --simulate --scenario left
```

Ubuntu 完整项目根目录：

```bash
PYTHONPATH=src python3 -m fightcar.app --simulate --scenario left
# 核对下文接线和参数后，人工运行真实硬件：
sudo env PYTHONPATH=src python3 -m fightcar.app --hardware --config config/robot.json
```

不加 `--hardware` 默认为模拟；导入或 `--help` 不加载厂商动态库。模拟可选 `front`、`rear`、`left`、`right`、`corner`、`blocked`、`failed-climb`。前五个演示成功分支，后两个预期故障停车并返回退出码 1；成功返回 0，中断返回 130。模拟器按状态提供脚本采样，**不计算真实车辆运动，不能用来证明实车角落定位或登台成功率**。

可加 `--log-file measurements/climb.log` 保存日志，含状态变化原因、原始 ADC/IO、原始测距 `distance_raw`、滤波后实际判断值 `distance_used`、位置判断和请求轮速。`outputs_ready` 表示本轮目标是否已全部发出。启动时记录实际滤波参数；采样摘要频率由 `runtime.telemetry_s` 控制，默认1秒，不是逐帧记录。日志中的指令不表示实测转速或执行成功。

Windows 同步至已有板端目录：

```powershell
py -3 tools/board_dev.py deploy --target competition --dry-run
py -3 tools/board_dev.py deploy --target competition
```

第二条需要板子在线及可用的 SSH 密钥登录，不会启动电机。同步后的布局是 `~/hsy/ceshi/fightcar/`、`board/`、`config/robot.json`，在板端运行：

```bash
cd ~/hsy/ceshi
python3 -m fightcar.app --simulate --scenario rear
sudo python3 -m fightcar.app --hardware --config config/robot.json
```

同步保留已有且内容不同的 `config/robot.json`，避免覆盖板端调参；若要用电脑新参数，需手动合并/替换板端配置。硬件适配器优先使用旧部署目录根部的 `uptech.py`，否则用 `board/uptech.py`；不会覆盖已存在的不同厂商包装层。`libuptech.so` 仍由开发板原环境提供。

当前比赛部署使用显式依赖清单；`competition` 不包含可选的 `vision/` 依赖，真实靠近任务须额外同步 `--target vision`。独立视觉测试只需vision目标。Windows上位机/标定工具、测试及实验资料均不上传；新增运行模块时须更新对应同步清单。

## 定位与登台逻辑

1. 停轮，收爪，等待初始化时间。
2. 将低位光电触发、同方向上层测距未见近围栏的方向视为台阶候选。没有候选时低速旋转搜索，超时停车；左右候选分别向对应方向旋转。
3. 前端或后端存在台阶候选、两侧光电与上层测距清空、相反方向测距看到围栏，并持续稳定 `confirm_s` 后，完成粗对台。开启 `climb_alignment.enabled` 时进入 `fine_align`：停车采样，扫描相反方向围栏测距峰值的两侧，再以较低速度寻峰、停车复核；成功后才准备登台。关闭时保持原流程。相邻两个低位传感器同时触发时继续摆正，不直接冲台。
4. 前向：接近 → 前爪支撑 → 收爪 → 后爪支撑 → 收爪；后向先后爪、再前爪，并反转行驶方向。推进和支撑持续时间可配置。
5. 前后灰度分别采用进入/退出阈值，形成滞回。两路都进入台上区间时立即请求优先停车，持续 `confirm_s` 才完成；停车仍遵守总线发送间隔。短暂误触发只暂停本阶段计时，恢复时不重放整段动作。只有一路满足条件不代表登台完成。
6. 完整动作结束仍没有两端上台反馈则停车报错，不自动重复冲台。初始或摆正阶段出现单端高灰度也停止，要求检查当前姿态。

粗对台沿用老师布局做定性判断；可选精调利用现有测距的变化，不需要编码器，也不读取仿真的角度。前提是外围栏与台边平行、所用测距在 ADC 随距离缩短而增大的工作区间。真实配置默认关闭，仿真默认开启；配置见[精调参数](../../config/README.md#登台测距精调)。没有可靠峰值、输入异常或超时会停车，不把平坦/失效 ADC 当作摆正成功。每次停车采样从指令发完计时，主循环持续采样。

当前仍没有全场坐标、精确姿态角或轮速反馈，不能可靠区分所有台角和障碍布局。搜索只旋转，复杂位置找不到可靠组合会超时退出。抬爪后按配置时间执行并检查灰度；仿真角度验证不代表实车登台能力。

## 首次实车要核对的配置

以下是参考代码与示例配置，尚未在这辆车上标定：

| 配置 | 默认值及含义 |
|---|---|
| `drive` | 左 ID 1、右 ID 2，右侧安装映射取反；速度是控制值，不是 RPM |
| `support.ids` | 前两爪 5/6，后两爪 7/8；须核对实物 ID |
| `support.poses` | 收爪 `[424,600,600,424]`、前撑 `[980,44,600,424]`、后撑 `[424,600,44,980]`；厂商位置值，不是角度度数 |
| `photo_channels` | IO 按前、右、后、左顺序 `[0,1,2,3]`，默认 0 为触发 |
| `distance_channels` | 上层测距 ADC 按前、右、后、左 `[0,1,2,3]`；安装高度需高于 6 cm 台阶，能看到外围栏 |
| `wall_thresholds` | 四方向 ADC 阈值均 150，来源于老师示例，须按安装与场地调整 |
| `gray_channels` | 前后灰度 ADC `[4,5]`，不是传感器实验日志里的 ADC 8 |
| `gray_on / gray_off` | 两路分别进入 1700、退出 1400；只是待标定示例，默认 ADC 越大越接近台上，需核对实际变化方向 |
| `climb` | 搜索 150、摆正 180、接近 250、登台 350；动作时间参考老师例程，需实测调节 |
| `runtime` | 主循环最小间隔 0.02 s、读取过期阈值 0.5 s、整次任务上限 60 s |

实车先核对传感器接线/高低位置、灰度阈值、支撑爪位置限位及左右方向，再低速分步骤测试。运行比赛程序时关闭键盘控制、遥控服务及传感器采集服务，避免争用厂商接口。可按 Ctrl+C 结束；SSH 断开收到 SIGHUP 也尝试停车。

一次读取取全通道快照，每个阶段所需首次指令全部发出后开始计时。正常发送间隔由调度器计时，不阻塞采样；**0.02 s 不是保证 50 Hz**，实际循环仍受厂商调用和系统调度耗时影响。采集异常、过期、阶段/总超时或退出都会请求停车；如果厂商库阻塞、进程被强杀或板子掉电，Python 清理不能保证执行，仍需可用的物理断电手段。

## 离线验证

在项目根目录运行：

```powershell
py -3 -m unittest discover -s tests/src -v
```

比赛测试使用虚拟时间、假厂商接口和脚本传感器，覆盖镜像方向、前后爪顺序、超时、失败反馈、灰度抖动、失效采样、换向与清理；同一命令也运行保留的传感器与部署回归测试。
