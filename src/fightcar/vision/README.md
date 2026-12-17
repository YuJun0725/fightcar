# 小车与能量方块识别

仓库中的 `src/fightcar` 对应板端 `~/hsy/ceshi/fightcar`。将 `config` 中的视觉配置与 `models/car_block_20261217` 放到同一项目根目录下，保持相对路径。模型目录包含 ONNX、裁切参数、矫正映射和 SHA-256 清单。使用 1280×720 MJPG 输入，预处理后为 1166×578。需要 OpenCV、NumPy 和 ONNX Runtime，见 `requirements.txt` 与 `requirements_car.txt`。

## 推块时短时续跟

在鲁班猫项目根目录运行以下命令。已有融合预览时只需启动第二个终端。

```bash
cd ~/hsy/ceshi
.venv-vision/bin/python -m fightcar.vision.car_preview --config config/car_block_vision.json --block-fusion
```

浏览器访问 `http://192.168.3.88:8085`。页面显示当前 Tag ID 和绑定状态，`tag` 表示视觉绑定成功，`yolo_bridge` 表示暂时继承身份。控制程序还会核对已锁定的实例和最后一次真实测距时间。原有 `/api/detections` 的 targets 仍只含小车。新接口 `/api/block-targets` 输出同一帧的 Tag 位置与可选续跟偏角。

在第二个终端运行一轮实车推块。启动后会控制电机。需要循环时加 `--loop`。

```bash
cd ~/hsy/ceshi
sudo python3 -m fightcar.push_test --hardware --yolo-bridge --speed 400 --push-speed 400
```

使用 `config/block_bridge.json`。仅目标 ID 0 与唯一方块框可靠绑定、控制端已锁定该实例且正向它靠近时，才可按框中心偏角继续差速前进。出现多个同 ID 实例时保留原 Tag 选块流程，暂停身份继承。出现其他 ID 冲突、多个候选框、框消失、偏角过大或超时则停车。前光电保护和原来失视重搜逻辑保留。丢码时没有距离值，不能凭框直接转入推行。

当前 `hold_s=0.6` 从最近一次有效 Tag 帧的采集时刻计时，包含处理延迟。`max_frame_age_s=0.45` 限制数据年龄，`max_step_gap_s=0.30` 限制相邻视觉帧间隔。修改配置后重启两个程序。关闭续跟时使用原 AprilTag 预览与默认推块命令。两套视觉服务不可同时占用相机。

## 新双类模型预览（2026-12-17）

板端独立模型位于`models/car_block_20261217/`，配置`config/car_block_vision.json`（置信度0.5、include_blocks=true）。使用下列命令，预览地址为`http://192.168.3.88:8085`：

```bash
cd ~/hsy/ceshi
.venv-vision/bin/python -m fightcar.vision.car_preview --config config/car_block_vision.json
```

先停止占用摄像头/8085的其他视觉进程。当前为CPU ONNX推理，绿框car、橙框block；此入口只预览，不发电机命令。`/api/detections`的`targets`保持仅含car；新增`detections`包含两类，避免原敌车靠近程序把block当作车。旧单类模型和config/car_vision.json保留，默认启动仍读取旧配置。
