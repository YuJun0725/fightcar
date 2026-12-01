# 实机版本对照（只读参考）

来源：2026-12-01 已逐文件 SHA-256 校验的鲁班猫快照 `measurements/board_snapshots/20261201_162149/`。

这里仅保存当时与本地源码不同的 19 份主目录程序/配置，以及 `vendor/libuptech.so`。它们用于保留现场修改、比较版本；**不是另一套开发目录，不通过部署工具上传，也不要直接用来替换整个 src**。删除名单中的旧推块副本、跟随入口、等待程序和连续版重复配置没有恢复到这里。

重要差异：

- `main/board/motor_control.py`：板端主目录对左右轮目标额外做了交换与反向，隔离登台目录不采用这一版本。
- `main/fightcar/control/drive.py`：现场版左右轮独立刷新。
- `main/fightcar/approach_test.py`：现场持续跟随和部分运动判断与本地不同。
- `main/fightcar/vision/web_preview.py/html`：现场快照仍是采集/识别同一工作线程，本地新版预览已拆分采集线程。
- `main/config/`：现场参数对照，不自动覆盖根目录通用配置，也不代表未来现场数值不会改变。

`manifest.json` 保存原件校验和。完整原始快照、历史备份、采样与依赖清单仍在 measurements，不进入 Git。这个小型对照目录可进入 Git，以免只上传源码后丢失现场独有改动。

已保留的隔离登台环境另在 `src/board/corner_entry/`，按用途开发；其他板端独有的独立试验已整理到 `src/board/` 和 `src/fightcar/`。下次连接时重新取快照，对照后定点合并本轮改动，不盲目覆盖现场版本。
