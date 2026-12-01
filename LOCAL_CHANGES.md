# 本地整理与下次板端同步清单

本轮日期：2026-12-01。项目：`F:\yujun\github_file\project\fightcar`。

这里记录可随 Git 上传的整理结果。`PROJECT_CONTEXT.md` 是本地会话交接，不进入 Git；完整板端快照仍留在 measurements。**本轮没有向鲁班猫部署、删除文件或运行电机，也没有提交/推送 Git。**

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

未进行 git add、commit 或 push。提交前用 git diff / git status 检查本地原有改动；这轮没有撤销之前的实验报告变更。

检查时 Git 候选没有混入 measurements、虚拟环境、缓存、日志或 .bak。老师资料中原有的大型人脸模型已被历史 Git 跟踪，本轮保持不动；未新增超过100MiB的文件。

## 本轮验证

- 121项相关测试：120通过，1项因环境条件跳过；包含组合流程、搜索模式、轮控/调度、光电保护、视觉采集、部署和打包。
- 116个源码/工具文件通过Python3.8语法检查，运行配置JSON和文档链接检查通过。
- 三个改名动作脚本与原件的可执行AST一致。恢复的启动/登台入口--help可导入，不打开硬件。
- match / vision / diagnostics 的本地部署预览分别列出42 / 14 / 23文件，不联网。只读现场对照20文件SHA校验通过。
- 以上是电脑验证，不是实车动作或性能验证。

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
