# 电脑端工具

在电脑上检查、同步和打包项目。

| 文件或目录 | 功能 |
|---|---|
| [board_dev.py](<board_dev.py>) | 通过 SSH 检查板端目录（check）、拉取脚本快照（pull）、备份并部署代码（deploy）或打开终端（shell）；`--dry-run` 仅做离线预览。 |
| [build_release.py](<build_release.py>) | 检查 Python 语法并生成键盘控制和上位机 ZIP 部署包。 |

同步默认处理 `src/board/` 下四个小车控制脚本，不启动电机；板端已有且不同的 `uptech.py` 会保留。`build_release.py` 仍依赖已移除的 `docs/keyboard_control.md` 和 `docs/console.md`，目前需先修复文档输入才能打包。

## 同步台上比赛程序

在 Windows 项目根目录先预览，再按需要执行同步。

```powershell
py -3 tools/board_dev.py deploy --target push_bridge --dry-run
py -3 tools/board_dev.py deploy --target push_bridge
```

`push_bridge` 包括双类视觉、方块融合、连续跟车、推块和触边保护所需的程序与配置。同步文件不会启动相机或电机。模型目录、厂商接口、Python 环境、数据集和视频不随该目标传输。首次部署需要在板端单独准备模型与运行环境，见[台上运行说明](../src/fightcar/vision/README.md)。

板上已有的配置、运动映射、底盘驱动和安全检查文件有差异时会被保留。部署后检查 `preserved` 列表，按[配置索引](../config/README.md)核对实车参数。被替换的文件先备份到板端项目下的 `.codex_backups/`。

## 同步传感器服务

传感器采集服务使用独立目标，先在项目根目录预览：

```powershell
py -3 tools/board_dev.py deploy --target sensor --dry-run
```

板端在线且 SSH 认证可用时，可执行 `py -3 tools/board_dev.py deploy --target sensor`。该目标只处理 `sensor_server.py` 和 `uptech.py`；厂商接口保留规则相同，不启动采集服务。`check`、`pull` 也支持 `--target sensor`，省略目标时仍处理原来的小车程序。
