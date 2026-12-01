# 独立 AprilTag 视觉模块

识别画面中的 AprilTag；配置好相机标定和标签尺寸后，估计标签中心、方块中心相对于**摄像头**的三维位置。相机预览入口不控制电机；`fightcar.app --task approach` 可选择使用后台视觉流执行靠近任务，默认登台任务仍不加载视觉依赖。

| 文件 | 功能 |
|---|---|
| `apriltag.py` | `AprilTagDetector.detect(frame)` 检测，`estimate_tag_pose` 求位姿，`annotate_frame` 生成标注图 |
| `postprocess.py` | 按标签到方块的映射融合中心位置，再按目标分别进行可选位置滤波 |
| `instances.py` | 同ID标签按中心分组、同块多面融合、跨帧临时方块编号 |
| `capture.py` | 相机预览专用采集线程，独占VideoCapture、只保留最新帧，供识别线程消费 |
| `pipeline.py` | `VisionPipeline.detect(frame, timestamp_s)`，统一返回原始检测、处理后位置和提示 |
| `stream.py` | 靠近任务的后台相机线程，只存最新位置，主循环不等待读帧 |
| `config.py` | 读取、校验独立视觉配置 |
| `web_preview.py` / `web_preview.html` | 鲁班猫采集和识别，Windows 浏览器看实时标注、方块中心距离和运行帧率 |
| `requirements.txt` | 可选 NumPy/OpenCV 依赖，现有登台程序不需要安装 |

当前 `web_preview` 采用采集/识别双线程：`camera-capture` 只负责打开、读取、关闭摄像头；`camera-detect` 执行AprilTag识别、中心计算和预览编码，HTTP服务继续独立响应。中间只有一个最新帧槽位，识别忙时覆盖尚未处理的旧帧，不排队积压；原图下载和标注使用同一张处理帧。时间戳取自开始读取该帧的单调时钟，识别结束不会更新为“新采集时间”，控制端已有的过期判断仍有效。这是软件读取时间，不是相机硬件曝光时间。

预览页增加采集fps、识别fps、识别耗时、结果发布时的数据年龄、当前相机连接会话跳过的旧帧数。跳帧用于控制延迟，不表示丢失已锁定目标；实际帧率改善要在鲁班猫上实测。断流立即使位置接口失效，正在识别的旧帧不得覆盖故障状态；设备恢复后重新打开并清空历史。只有采集线程调用release，调用卡住而未退出时不会再开第二个摄像头实例。启动命令不变。本次只修改目前实车使用的web_preview服务，独立app的stream.py路径未改。

实车配置已启用 `multi_tag_fusion.same_id_instances`：同ID面先按 `same_id_max_spread_m`（当前5cm）分组，再检查同组中心和面法线是否一致。组间中心小于 `instance_separation_m`（默认12cm）时拒绝冲突组；分组后的方块通过受距离约束的一一匹配保留临时编号，匹配距离 `instance_match_m` 默认15cm、最大缺测间隔 `instance_max_gap_s` 默认0.4秒。匹配存在近似等价解时不强行继承旧编号。预览以B1/B2等显示，API返回含会话标识的 `instance:…` ID，重启或失去可靠关联后编号会改变。未标定时仍可显示标签ID，但不会提供可用于推行的方块中心。配置缺该开关时维持旧的单块同ID合并规则。
| `__init__.py` | 包定义，无初始化副作用 |

## Ubuntu 安装与相机预览

在完整项目根目录建立单独环境，避免影响板子原有 OpenCV/厂商环境：

```bash
python3 -m venv .venv-vision
.venv-vision/bin/python -m pip install --only-binary=:all: -r src/fightcar/vision/requirements.txt
PYTHONPATH=src .venv-vision/bin/python -m fightcar.vision.web_preview --camera 0
```

若系统提示缺少 venv，可安装 Ubuntu 的 `python3-venv` 后重试。依赖清单固定 OpenCV 4.10，提供 Linux ARM64 预编译包；不要求 GPU/NPU。不混装多个提供 `cv2` 的 OpenCV 包。若板子为 32 位系统或没有匹配的 wheel，安装会明确报错，需要按板端系统选包，不自动在小板上编译。

`camera.width/height/fps` 设置请求的画面模式，标定参数需要与实际采集模式匹配。实际分辨率、帧率和处理耗时可在预览页查看，相机驱动可能忽略请求值。已删除原独立图片/相机命令入口 `vision/__main__.py`；现在使用浏览器预览检查识别结果，核心检测 API、电脑端预览和标定工具继续保留。

图像识别和位置计算都在鲁班猫执行。相机服务经本机 `127.0.0.1` 的 HTTP 接口把目标位置交给板端控制程序，Windows 只通过 SSH 转发查看预览；不会把图像交给 Windows 识别后再传回。

**Windows 实时画面**：双击项目 `src/desktop/启动摄像头测试.cmd`，在窗口中选择摄像头并点击“开始”。独立的 Tkinter 预览复用本模块及 headless OpenCV，可显示画面、识别框/ID、像素坐标和已标定的XYZ。无需改比赛app或更换OpenCV包，具体操作见[电脑端预览说明](../../desktop/README.md#本机摄像头实时测试)。此入口仅在完整项目中提供，不随competition部署到板端。

**相机标定**：双击项目 `src/desktop/启动相机标定.cmd`。默认9×6内角点，支持导出棋盘格、实时角点预览、采集原图、后台计算及备份写入 `vision.json`。详细步骤见[标定工具说明](../../desktop/README.md#相机标定)。位置滤波和多标签融合在标定后的识别流水线中使用，不改变标定工具的采样或计算。

Windows 单独同步视觉使用 `py -3 tools/board_dev.py deploy --target vision`，可先加 `--dry-run` 查看清单。只上传视觉运行模块、父包定义、依赖清单和 `config/vision.json`；不带相机标定工具、Windows界面、图片或比赛电机代码。当前 `competition` 目标不包含视觉模块，运行 app 的可选 approach 任务时须同时部署 competition 和 vision。**已有不同的板端 vision.json 会保留**，不会自动安装依赖或启动相机。同步后板端目录没有 `src/` 层：

```bash
cd ~/hsy/ceshi
python3 -m venv .venv-vision
.venv-vision/bin/python -m pip install --only-binary=:all: -r fightcar/vision/requirements.txt
.venv-vision/bin/python -m fightcar.vision.web_preview --camera 0
```

按 Ctrl+C 退出并释放相机。一般不需要 sudo；设备访问失败时检查当前用户的摄像头访问权限。识别标签、方块中心及处理提示通过预览和 `/api/targets` 提供，没有有效目标时不沿用旧位置。

## 鲁班猫相机的浏览器预览

在 Windows 项目根目录部署并打开 SSH 隧道，按现场 IP 调整地址：

```powershell
py -3 tools/board_dev.py deploy --target vision
ssh -L 8080:127.0.0.1:8080 bcsh@192.168.3.88
```

登录鲁班猫后，首次安装依赖，再启动预览：

```bash
cd ~/hsy/ceshi
python3 -m venv .venv-vision
.venv-vision/bin/python -m pip install --only-binary=:all: -r fightcar/vision/requirements.txt
.venv-vision/bin/python -m fightcar.vision.web_preview --camera 0
```

保持 SSH 窗口，Windows 浏览器打开 `http://127.0.0.1:8080`。页面显示带框画面、Tag ID、最近方块中心直线距离和各方块的前向深度。方块中心直线距离为 `sqrt(X²+Y²+Z²)`，前向深度为 `Z`。缺内参、标签实际黑框边长或标签到方块中心偏移时，页面提示缺项、保留 ID 和框。`--tag-size-m` 可临时填写实测黑框边长；标签平贴在立方体面中心时，`--block-edge-m` 可由方块实测边长生成中心偏移。两项单位为米，不写回配置，启用的每面标签映射仍优先。

默认请求原画幅 640×480、15 帧/秒，浏览器预览上限 6 帧/秒，图像与距离从同一帧返回。每次只编码最新预览帧，多窗口共用检测结果；相机采用标定时的画幅，预览宽度最多 640 像素。页面显示实际识别/预览帧率与耗时，网络较慢可加 `--preview-fps 4`。服务监听板端回环地址，Ctrl+C 退出。相机序号不对时可尝试 `--camera 1` 或设备路径。

USB 相机读帧中断时，页面清除旧画面和距离，后台每秒尝试重新打开相机。板端可通过 `ls -l /dev/v4l/by-id/` 查找相机路径，再用 `--camera` 指定对应的 `video-index0` 路径，让预览在设备编号变化后也能找到相机。

相机有匹配当前分辨率的标定时，网页显示去畸变画面，并将标签四角和方块中心投影到校正后的像素坐标。画面会裁掉校正后的无效边缘。识别和测距仍根据原始帧和对应标定求解。「下载标定原图」保留未校正像素。

相机留在鲁班猫上也可以标定。保持棋盘格静止时点击 **下载标定原图**，保存同一相机模式下 15～25 张不同位置和倾角的原始 PNG。在 Windows 双击 `启动相机标定.cmd`，填写棋盘格内角点行列和实测方格边长，点 **用原图标定** 选中这些照片。检查结果后点 **写入视觉配置**。把电脑生成的配置同步到板端并重启预览。若板端已有不同的配置，部署会保留它，可以复制为新的文件再指定：

```powershell
scp config/vision.json bcsh@192.168.3.88:hsy/ceshi/config/vision_lab.json
```

板端启动时加 `--config config/vision_lab.json` 使用这份配置。完成标定后用尺量几组已知距离复核。相机、焦距及实际画幅须与采图一致。

## 参数与坐标

参数位于项目根目录 `config/vision.json`，启动时读取，修改后重启独立程序。

- `family` 默认 `tag36h11`，与老师动态示例相同；另支持 `tag16h5/tag25h9/tag36h10`。实际赛场家族、ID含义仍须确认，没有固定敌我ID。
- `tag_size_m` 是**黑色外边框**的一条边长，单位米，不含外侧白色留边。比赛规则写方块 15 cm、各面二维标记 12 cm；没有明确 12 cm 是否包含留白，因此默认 `null`，核实黑框确为 12 cm 后填 `0.12`。
- `camera.calibration` 默认 `null`。没有标定时仍能输出 ID、像素中心和四角，但 `pose=null`、`pose_status=calibration_missing`。已有标定但没有实测尺寸时为 `tag_size_missing`。不能用随意填写的焦距当作真实测距。
- `block_center_offset_m` 默认 `null`，表示尚不知道标签到方块中心的安装关系，届时 `block_position_m=null`。若标签位于边长15cm立方体的面中心且贴平，填 `[0,0,-0.075]`；其他贴法按实际偏移填写。
- `detector.max_reprojection_error_px` 默认 3 像素，超过时保留 ID/角点，但拒绝本帧位姿，`pose_status=pose_rejected`。这是匹配几何的筛选阈值，不是厘米精度保证。

标定完成后，将 `camera.calibration` 替换为以下结构（文字需替换成标定数值，不能直接粘贴为 JSON）：

```text
{
  "image_size": [标定图像宽度, 标定图像高度],
  "camera_matrix": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
  "dist_coeffs": [k1, k2, p1, p2, k3]
}
```

这是 OpenCV 常规针孔相机模型，非 fisheye 模型；支持 4/5/8/12/14 个对应畸变系数。未经标定不要填全零假装已标定。输入须保持标定时的分辨率、镜头焦距/对焦及相机模式；模块拒绝尺寸不符，不擅自缩放内参。裁剪、旋转、镜像、改变相机视场或重复去畸变都会使原标定不再适用。

相机坐标：**X 向画面右、Y 向下、Z 向前，单位米**，不是车体/场地坐标。例如 `(0.10,-0.02,0.60)` 表示在相机右10cm、上2cm、前方60cm。Tag 自身坐标：原点是标签平面中心，X 向标签右、Y 向上、Z 朝印刷面外；轴随标签转动。

位姿结果 `pose`：

| 字段 | 含义 |
|---|---|
| `tag_position_m` | 标签表面中心在相机坐标系的 `[x,y,z]` |
| `block_position_m` | 方块中心在相机坐标系的 `[x,y,z]`，只有填写安装偏移才输出 |
| `rotation_tag_to_camera` | Tag 坐标转换到相机坐标的 3×3 旋转矩阵 |
| `range_m` | 相机原点到标签中心的直线距离，区别于 Z 方向深度 |
| `bearing_deg` | 标签中心水平偏角，右正左负 |
| `reprojection_error_px` | 四角重投影二维距离的均方根，单位像素 |
| `alternative_error_px` | 另一正深度解的误差，无第二解为 null；两者接近时姿态可能有歧义 |

`block_position = rotation_tag_to_camera @ block_center_offset + tag_position`。求解采用 IPPE_SQUARE，增加 ITERATIVE 初值处理正视数值退化，并用 LM 细化。保留检测器解码后的角点顺序，对候选解检查正深度及误差，合并收敛到同一姿态的重复解。单平面尤其正视/远距离时仍可能有姿态歧义、抖动。`AprilTagDetector` 始终返回各标签原始观测；下面的 `VisionPipeline` 另外提供可选中心融合和位置滤波。目前没有敌我分类、运动预测或相机到车体的坐标转换。

## 可选的位置滤波

配置位于 `vision.json` 的 `position_filter`，默认关闭，旧配置没有此段时也关闭。修改后重启独立视觉程序或预览窗口。这里只滤 XYZ，不修改标签角点、原始位姿或旋转矩阵，不影响机器人测距ADC的滤波配置。

```json
"position_filter": {
  "enabled": false,
  "method": "ema",
  "alpha": 0.6,
  "window": 3,
  "reset_after_s": 0.3
}
```

| 字段 | 含义 |
|---|---|
| `enabled` | `true` 开启；`false` 时输出本帧位置，不使用历史平滑 |
| `method` | `ema` 指数平滑、`mean` 滑动平均、`median` 滑动中值，分别对XYZ处理 |
| `alpha` | EMA中新数据权重，范围 `(0,1]`；越大越跟随当前值，其他两种方法不使用它 |
| `window` | 平均/中值最多使用的近期样本数，1～31，中值须为奇数；EMA不使用窗口 |
| `reset_after_s` | 同一目标超过此时间没有有效位置就清历史；默认0.3秒仅为可调整示例 |

首个有效位置直接输出，窗口未满使用已有样本，不等未来帧也不等待凑满窗口。时间不递增时清空历史。目标本帧消失或位姿无效时不输出旧坐标；短暂间断内可保留历史，超过重置时间后首次重新出现直接使用新位置。不同目标独立滤波；预览重新开始或调用 `reset()` 也会清空历史。

平滑会延后对真实移动的响应，摄像头随小车移动时相机坐标也会改变；这不是世界坐标跟踪器。建议先开启EMA、`alpha=0.6`对照原始位置，再按实际抖动和响应调节。

## 可选的多标签中心融合

配置位于 `multi_tag_fusion`，默认关闭且 `blocks=[]`。必须先填写实物的标签归属和安装偏移；直接把空映射的开关改成 `true` 会提示配置错误。下面仅为15cm立方体、标签贴在各面中心的填写示例，ID37/38必须换成实际标签ID，不是预设比赛映射：

```json
"multi_tag_fusion": {
  "enabled": true,
  "min_tags": 2,
  "max_spread_m": 0.08,
  "fallback_to_single": true,
  "blocks": [
    {
      "block_id": "block_a",
      "tags": [
        {"id": 37, "center_offset_m": [0, 0, -0.075]},
        {"id": 38, "center_offset_m": [0, 0, -0.075]}
      ]
    }
  ]
}
```

每个方块配置1～6张标签，所有映射中的 `block_id` 与标签ID均不得重复。同一帧出现重复ID时，已映射的方块跳过位置处理并清除滤波历史。

`center_offset_m` 是**在这张标签自己的坐标系中，从标签中心指向方块中心的向量**，不是相机坐标。程序用每张标签的 `R @ offset + t` 得到对应方块中心，因此不同面的标签可同时使用 `[0,0,-0.075]`，其各自的旋转矩阵会把“向内”转到正确方向。偏心贴附时要填写实际三个分量；不能把任意两张标签表面中心平均后当作方块中心。

| 字段 | 含义 |
|---|---|
| `min_tags` | 至少几张相互一致的标签才能称为融合，2～6，默认2 |
| `max_spread_m` | 参与融合的中心估计两两之间允许的最大距离，默认0.08米；这是筛选阈值，不是精度保证 |
| `fallback_to_single` | 数量不足或观测冲突时，`true` 使用有效标签中重投影误差最小的一张；`false` 本帧不输出该方块位置 |
| `blocks` | 标签归属及各面中心偏移；未列入映射的标签仍单独输出，不跨方块合并 |

处理过程：在同一帧中选择最大的相互一致标签组，并以 `1 / (1 + 重投影误差²)` 为权重平均中心位置。被排除标签记录在结果中；单标签回退会给出提示，并标明来源而不会标成融合。误差权重是启发式，不是统计置信度。

本版只融合**中心XYZ**，不融合方块朝向，也不联合多面角点重新求PnP。仍要求相机标定、全局 `tag_size_m` 正确，所有标签使用该实际尺寸。每张标签的映射偏移用于融合流水线，原始 `detections` 继续遵守全局 `block_center_offset_m`，两者分别保留便于核对。没有标定或标签尺寸时仍只有像素检测，开启融合不能补出米制坐标。

只看到一个面时，可以通过安装偏移输出单标签方块中心。换成同一块的另一个已登记标签时，继续使用该 `block_id` 的位置滤波历史。

实物方块的多个面使用同一个 ID 时，可单独设置 `multi_tag_fusion.same_id_max_spread_m`。该选项仅用于未映射的标签，与 `enabled` 独立。实车配置为 `0.03` 米，填 `null` 可关闭。看到两到三个面时，分别用 `block_center_offset_m` 换算各面对应的方块中心。所有中心两两相距不超过此阈值，且面法线夹角均在 90°±25°内，才加权输出一个中心。观测不一致时本帧跳过该 ID，并清除其滤波历史。单面和多面共用同一个跟踪身份。

## 输出与调用

`positions` 每个条目都只对应本帧的有效观测：

| 字段 | 含义 |
|---|---|
| `target_id` | `block:名称` 或标签身份，用于隔离目标历史，不表示敌我阵营 |
| `kind` | `block` 方块中心或 `tag` 标签中心；没有安装偏移的独立标签只能输出后者 |
| `tag_ids` | 本次位置实际使用的标签ID |
| `raw_position_m` | 本帧位置，融合开启时为融合后的中心，尚未做时序滤波 |
| `position_m` | 最终XYZ；滤波关闭时与本帧原值相同 |
| `filter_method` | 实际方法 `none`、`ema`、`mean` 或 `median` |
| `source` | `tag` 独立标签、`single_tag` 单标签方块中心、`multi_tag_fusion` 不同 ID 融合、`same_id_fusion` 相同 ID 融合 |
| `rejected_tag_ids` | 同组中未用于最终位置的标签；具体原因见 `warnings` |

顺序固定为 `检测/单标签PnP → 同帧中心融合（可选）→ 同目标位置滤波（可选）`。这两个开关相互独立。原始每张标签的位置、朝向、重投影误差仍在 `detections`，可直接与处理后结果比较。

```python
import time
from fightcar.vision.config import load_config
from fightcar.vision.pipeline import VisionPipeline

vision = VisionPipeline(load_config("config/vision.json"))  # 每个相机会话创建一次
frame_received = time.monotonic()  # 在读取画面后取时间
result = vision.detect(frame, timestamp_s=frame_received)
for position in result.positions:
    print(position.target_id, position.raw_position_m, position.position_m)
for warning in result.warnings:
    print(warning)
# 切换相机/重新开始视频时：vision.reset()
```

## 仅使用原始检测

```python
from fightcar.vision.config import load_config
from fightcar.vision.apriltag import AprilTagDetector

detector = AprilTagDetector(load_config("config/vision.json"))  # 创建一次
for detection in detector.detect(frame):  # frame 为原始灰度/BGR uint8 图像
    if detection.pose is not None:
        print(detection.tag_id, detection.pose.tag_position_m,
              detection.pose.block_position_m)
```

原始检测API仍可单独使用，它不包含融合/滤波。API不创建摄像头、不修改输入图像，也不修改OpenCV全局线程设置；预览服务/桌面worker在入口应用线程数。测试依赖安装后运行 `python -m unittest discover -s tests/src -p 'test_vision*.py' -v`，使用合成标签、投影几何和假相机，无实车动作。

依据：[OpenCV 位姿求解](https://docs.opencv.org/4.10.0/d5/d1f/calib3d_solvePnP.html)、[标定方法](https://docs.opencv.org/4.10.0/dc/dbb/tutorial_py_calibration.html)、[依赖包及平台文件](https://pypi.org/project/opencv-contrib-python-headless/4.10.0.84/)。
