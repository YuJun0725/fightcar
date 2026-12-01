# 隔离的实机登台环境

这里对应鲁班猫 `~/hsy/ceshi/corner_entry/`，原件来自 2026-12-01 校验快照。它使用独立的 fightcar、board、配置和厂商包装层，保留现场标定与轮向；不要与上一级通用模块直接合并。

| 文件或目录 | 用途 |
|---|---|
| `platform_entry.py` | 当前动作主线，原 corner_simple_copy.py；旋转测距摆正、角落移位、靠墙、倒车登台 |
| `entry_for_match.py` | 被主目录 match_run 调用；动作结束后检查后 IO4/IO6，再交还总流程 |
| `corner_simple.py` | 保留的测距定位、移位试验；不含最后冲台 |
| `fightcar/align_test.py` | 前后测距摆正，以及正式登台所需的基础函数 |
| `fightcar/corner_entry.py` | 逐路标定、六路测距、导航 |
| `fightcar/climb_after_align.py` | 登台辅助及旧专项 |
| `fightcar/distance_check.py` | 双前低位测距对照，只读、不控制车轮 |
| `fightcar/platform_state.py` | 后光电状态确认 |
| `board/`、`fightcar/control/` | 原现场轮控和调度依赖 |
| `config/` | 原现场三份标定/定位/登台配置 |
| `uptech.py` | 原厂商包装层，板端仍需 /lib/libuptech.so |

`wait.py` 和 corner_simple_copy_atuo.py 已按用户决定从本地工作源码排除。原始快照不改动。当前脚本文件名虽已整理，动作、阈值和时序没有重写，不能把本次整理当作重新完成了实车验证。

与组合流程有关的文件已完整纳入 `match` 显式清单（不带README、快照或桌面工具）。已有不同的隔离依赖、厂商接口和配置默认保留，输出 `preserved` 后需人工合并。当前还未向鲁班猫同步改名。

单独调试距离的板端命令：

```bash
cd ~/hsy/ceshi/corner_entry
sudo python3 -m fightcar.distance_check
```

原始前后测距曲线测试仍可从本目录调用 `sudo python3 -m fightcar.align_test --hardware --curve --measure` 查看读数；带运动的运行需明确去掉 --measure 并按现场参数测试。
