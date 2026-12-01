# 本地整理与下次板端同步清单

本轮日期：2026-12-01。项目：`F:\yujun\github_file\project\fightcar`。

这里记录已提交的整理结果。`PROJECT_CONTEXT.md` 是本地会话交接，不进入 Git；完整板端快照仍留在 measurements。**整理版本已推送到 cleanup/20261201 分支，未合并远端 main；本轮没有向鲁班猫部署、删除文件或运行电机。**

## 已在本地实施

| 原名称/功能 | 本地结果 |
|---|---|
| corner_simple_copy.py | 改为 `src/board/corner_entry/platform_entry.py`，动作和参数保留 |
| entry_for_match.py | 放入同一隔离目录，导入 platform_entry；match_run 检查新名称 |
| drop.py | 整理为 `src/board/edge_confirm_first.py`：先确认触边，再停车；不检查后光电 |
| drop_copy.py | 整理为 `src/board/edge_stop_first.py`：先停车再复核，短退检查后光电 |
| 独立连续搜索入口 | 删除 push_continuous.py 和两份重复配置，改用原入口的 --search-mode |
| vision/__main__.py | 删除；保留相机预览、核心识别、Windows预览和标定工具 |
| follow_tag.py、push_test_copy.py、corner_entry/wait.py、corner_simple_copy_atuo.py | 不恢复到工作源码；完整原始快照保留 |
| 板端独有但未授权删除的试验 | 恢复 launch_enter/launch_sensor、launch_test/follow_log、drop_com/drop_rear、test_adc、前方标定采集等 |
| 原独立登台依赖与标定 | 完整恢复到 src/board/corner_entry，保持独立轮向和配置 |
| 板端主目录与本地的其他差异 | 保存于 reference/board_baseline，只读比较，不参与部署 |
| 相机旧配置 .bak | 放入 measurements/config_backups，保留但不上传 Git |

`platform_entry` 与两个改名的光电试验仅增加说明、改名和调整引用，没有重写动作逻辑。原始快照的文件名与内容保持不动。

## 明确保留

- 当前搜块靠近推行、选块锁定、多轮推块、无目标换位、光电确认、前触边恢复、后光电判断和共用停车逻辑。
- 全部电机控制和硬件接口，包括主目录与隔离登台的现场版本；libuptech.so 原件保存于 reference/board_baseline/vendor。
- 最早前后测距摆正、角落测距定位、corner_simple、测距对照、视觉围栏摆正与配置；上述明确删除的 wait/atuo 是例外。
- 相机 HTTP 接口和原 stream 模块；识别在鲁班猫执行，Windows 只看预览。
- Windows 遥控、传感器显示、场景记录、相机识别预览、棋盘格标定与相应启动脚本。
- 3D 仿真、旧 app 框架、自动化测试、原始实验数据、报告、步进电机工具、老师/厂商资料。
- 未授权删除的其他独立试验。不凭 copy/test 文件名删除共用依赖。

## 现在的主线

```text
相机服务：fightcar.vision.web_preview（独立进程）
                ↓ 本机 HTTP /api/targets
match_run → corner_entry/entry_for_match → platform_entry
          → 登台结束后确认后 IO4/IO6 → push_test
```

搜索方式统一为 `--search-mode step` 或 `--search-mode continuous`。省略时读取 config/approach_test.json.search_mode，命令行不写回配置。

## Git 范围

源码、配置、README/本清单、工具、测试、实验报告、已保留的参考资料和小型现场对照进入待提交范围。虚拟环境、Python缓存、原始板端快照、采样日志、相机照片、旧配置备份、代理/会话文件和参考视频按 .gitignore 留在本机。

`reference/board_baseline` 是有意保留的现场版本对照，不是临时文件。`measurements/board_snapshots/20261201_162149` 是完整历史备份；其中保留旧名称和已淘汰入口不代表仍在工作源码使用。

用户随后要求提交、推送并比较队友更新：整理成果已提交为 `80aa6dc`「整理项目结构和实机程序」，推送至 `cleanup/20261201`，保留原报告变更。没有强推或改写远端 main；后续记录版本对比的文档提交同属这个整理分支。

检查时 Git 候选没有混入 measurements、虚拟环境、缓存、日志或 .bak。老师资料中原有的大型人脸模型已被历史 Git 跟踪，本轮保持不动；未新增超过100MiB的文件。

## 本轮验证

- 121项相关测试：120通过，1项因环境条件跳过；包含组合流程、搜索模式、轮控/调度、光电保护、视觉采集、部署和打包。
- 116个源码/工具文件通过Python3.8语法检查，运行配置JSON和文档链接检查通过。
- 三个改名动作脚本与原件的可执行AST一致。恢复的启动/登台入口--help可导入，不打开硬件。
- match / vision / diagnostics 的本地部署预览分别列出42 / 14 / 23文件，不联网。只读现场对照20文件SHA校验通过。
- 以上是电脑验证，不是实车动作或性能验证。

## GitHub 队友更新对比（2026-12-01）

远端 main 最新提交：[5bce8fe](https://github.com/YuJun0725/fightcar/commit/5bce8fe13d03408024cc89b9bcbf3c39f954745f)，作者 Yinghao Chen，2026-12-01 19:36:37（UTC+8），消息「同步实车比赛流程与角落登台代码」。相比此前已知的 b0a7607，这次更新59个文件；本地原基线9d4992d还未合并11月23日的b0a7607。

**最新这59个文件按路径映射、忽略CRLF/LF后，全部与12月1日取回的鲁班猫快照一致。** 没有发现超出该快照的额外修改；主要是把现有实车代码正式同步到仓库，不代表出现了另一套新算法，也不代表本轮本地整理已在main中。

主要内容：

- 组合比赛流程、推块循环、无目标换位、前后光电确认和恢复、目标选择。
- 完整角落摆正登台环境，位于 `src/corner_entry/`，仍用旧名 corner_simple_copy.py，同时包含wait和atuo。
- 独立连续搜索入口和两份配置、旧推块copy、独立视觉__main__等旧入口仍在main；本地已按用户要求删改。
- 固定位置冲台、前后光电试验、ADC采样和三路标定采集等实车工具。
- 相机标定、现场参数、同ID方块分组、相机采集器、视觉围栏摆正。远端web_preview仍对应已备份的旧工作线程实现；本地新预览的采集线程接入未在main中。

关键参数差异（整理版当前通用配置 / 队友main现场配置）：

| 参数 | 整理版 | 队友 main |
|---|---:|---:|
| 搜索控制值 search_speed | 360 | 450 |
| 对准控制值 turn_speed | 300 | 400 |
| 靠近控制值 forward_speed | 180 | 450 |
| 靠近方向 forward_sign | 1 | -1 |
| 对准容差 align_deg | 6° | 13° |
| 切换推行的中心距离 | 30cm | 20cm |
| 后退控制值 / 每段时间 | 120 / 0.4s | 450 / 1.5s |
| 前光电确认时间 | 20ms | 50ms |

这些现场参数已经在 reference/board_baseline/main/config 中保留，不能以通用配置直接覆盖。队友分支中主轮控的额外交换/反向、左右轮独立刷新，也与现场对照一致。后续合并需兼顾这些现场设置与本轮改名、搜索开关、预览线程和测试。

整理分支包含额外保留的电脑标定/预览、3D仿真、旧app框架和自动化测试。这些未出现在远端main，是整理提交尚未合并，**不能解读成队友在这次提交中删除了它们**。

当前选择：独立推送整理分支作比较，不自动合并两种目录布局，不恢复用户已决定删除的入口，不改动板端。分支地址：[cleanup/20261201](https://github.com/YuJun0725/fightcar/tree/cleanup/20261201)。

## 下次连接鲁班猫的顺序

1. 确认同一局域网及 bcsh@192.168.3.88，重新读取板端快照；检查12月1日之后是否有人改过代码。
2. 对照 reference/board_baseline 与新快照，保留主目录现场轮向、左右轮独立刷新、光电参数、相机标定，以及隔离登台配置。通用源码不是板端原件的无条件替代品。
3. 定点合并 search-mode 参数（approach_test/push_test/match_run），将本地采集线程版预览与现场版本比较后再更新，不把目录整理视为性能或实车验证。
4. 一起更新 corner_entry/platform_entry.py、entry_for_match.py 和主 match_run.py；衔接导入与父进程文件检查必须一致。隔离目录完整依赖已在本地，但已有不同现场文件由同步工具保留。
5. 将 drop.py / drop_copy.py 按上述名字重命名，检查其他自写启动脚本是否引用旧名。
6. 新入口可用后，仅删除下面已授权的旧入口/重复配置。保留原始快照；有新改动先另取备份。
7. 先验证导入、--help、只读采集/模拟和配置，再由现场操作者运行实车测试。相机预览与视觉围栏摆正不能同时占同一摄像头。

### 已授权的板端清理

相对于 `~/hsy/ceshi/`：

```text
follow_tag.py
fightcar/push_test_copy.py
fightcar/vision/__main__.py
corner_entry/wait.py
corner_entry/corner_simple_copy_atuo.py
fightcar/push_continuous.py
config/approach_continuous.json
config/push_continuous.json
```

以下是改名后的旧路径，只在新名称和调用更新完后移除：

```text
corner_entry/corner_simple_copy.py → corner_entry/platform_entry.py
drop.py → edge_confirm_first.py
drop_copy.py → edge_stop_first.py
```

其他摆正程序、厂商接口、保护模块不在删除范围。

## 部署预览

```powershell
py -3 tools/board_dev.py deploy --target match --dry-run
py -3 tools/board_dev.py deploy --target vision --dry-run
py -3 tools/board_dev.py deploy --target diagnostics --dry-run
```

match 现在包含隔离登台所需的明确文件列表；diagnostics 是保留的独立诊断/启动试验。不会扫描整个目录上传。preserved 表示保留已有不同版本，不能把“命令执行完”理解为所有代码已更新；需结合输出核对。
