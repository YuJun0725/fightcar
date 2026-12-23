独立敌车识别靠近测试
==================

入口 `car_approach_test.py`，纯状态判断 `behaviors/approach_car.py`，全部可调参数集中在项目根 `config/car_approach_test.json`。独立入口只负责靠近后停车。[台上比赛程序](vision/README.md)复用车框跟踪逻辑，并额外处理近距推车、触边和守边。

本程序没有防掉台保护，仅在平地测试，假设只有一辆敌车。模型类别 car 代表检测到的小车，不具备自动敌我身份识别。程序在车框底部达到停车线且横向对准后停车结束。

先启动已有的小车识别服务（它独占相机，控制程序只读取本机HTTP结果）：

```bash
cd ~/hsy/ceshi
.venv-vision/bin/python -m fightcar.vision.car_preview --config config/car_block_vision.json
```

分段搜索转动中发现有效车框会进入 `SEARCH_BRAKE` 停车，等停稳后采到新画面再确认目标。若画面过期，恢复后先停车观察。只有暂停时间已到且新画面没有有效车框时，才继续转动搜索。

在另一个终端运行以下命令可以只观察状态与建议轮速，不打开电机或 IO。

```bash
cd ~/hsy/ceshi
python3 -m fightcar.car_approach_test --observe
```

实车运行命令（需先停止其他运动程序，板端需已有厂商uptech.py/libuptech.so）：

```bash
sudo python3 -m fightcar.car_approach_test --hardware --speed 450 --steer-gain 600
```

行进纠偏增益默认 600。加 `--steer-gain 450` 可减小左右轮速差，设为 900 可对比原来的转弯幅度。该参数仅本次生效，不影响原地对准和搜索。

Windows本地模拟，不连接板子、相机、HTTP或电机：

```powershell
$env:PYTHONPATH='src'
py -3 -m fightcar.car_approach_test
```

锁定后，小偏差边走边修正，大偏差原地对准。车框底部达到停车线时停止前进。横偏超限就进入 `NEAR_ALIGN` 原地纠偏，期间框底暂时退回线内也等对准后才允许继续前进。连续两张新画面同时达到停车线和横偏要求才判定到位。丢失目标立即停车，短时找回失败后重新搜索。过期画面触发停车，重复画面不累计确认次数。

常改参数（比例均针对已经矫正裁切的图像，不是640网络填充图）：

| 配置 | 功能 | 示例值 |
|---|---|---|
| motion.forward_speed / near_speed | 前进基础/近处速度，驱动控制值 | 400 / 350 |
| motion.turn_speed / steer_gain / align_steer_gain | 转向上限/行进纠偏增益/原地对准增益 | 400 / 600 / 900 |
| motion.min_wheel_speed | 实际非零轮速最低值（停车仍为0） | 350 |
| motion.aim_x | 车头前进轴在图像中的横向比例 | 0.5 |
| motion.deadband / turn_only_error | 不微调的死区/只转不前进的偏差线 | 0.04 / 0.25 |
| motion.forward_sign / turn_sign | 前进与纠偏方向。turn_sign 同时作用于原地对准和行进纠偏，搜索方向单独设置。更换轮控库后需复核 | -1 / -1 |
| search.mode / speed / direction | step分段或continuous连续，速度及方向 | step / 350 / -1 |
| search.turn_s / pause_s / settle_s | 分段转动/停车观察/停稳时间 | .2 / .5 / .15秒 |
| arrival.slow_bottom / stop_bottom | 框底开始减速/停车的画高比例 | 0.50 / 0.75 |
| arrival.max_error / confirm_frames | 到位时车框中心距瞄准点的最大横偏（画宽比例）及连续确认帧数 | 0.08 / 2 |
| target.confirm_frames | 连续不同画面命中次数 | 2 |
| target.association_x / association_y | 前后帧框中心最大偏移比例 | .18 / .20 |
| target.lost_timeout_s | 确认丢失后重新搜索的等待 | .5秒 |
| vision.max_age_s | 最老可用视觉帧；不应为追求移动而无限放大 | .5秒 |

停车线0.75是示例：将敌车放在期望停车位置，在--observe中看“框底百分比”，再设置arrival.stop_bottom。这不是厘米测距，也不是小车几何中心距离；相机安装角度改变后需重测。转向与前进方向、电机能转动的最低速度也需要实测。

按用户要求，本独立测试不读取光电、灰度或其他防掉台传感器，只测试视觉搜索/靠近。前进400、近处350、搜索350、原地对准350～400；边走边修正时也保证两侧实际轮速至少350，不能只提高基础速度、让差速后的内侧轮仍低于起转值。停车仍为0。只有新鲜空画面才允许搜索；视觉服务未启动会显示WAIT_VISION直到总超时停车。Ctrl+C退出会完成停车发送。
