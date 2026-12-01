#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""电脑端开发工具：检查SSH、读取板端快照、备份并同步代码；不启动电机。"""

import argparse
import ast
import base64
from datetime import datetime
import json
from pathlib import Path, PurePosixPath
import shlex
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
SOURCE_NAMES = {
    "motor": ("keyboard_car.py", "motor_check.py", "motor_server.py", "motor_control.py", "uptech.py"),
    "sensor": ("sensor_server.py", "uptech.py"),
}
# 明确列出板端运行依赖；新增模块时须在对应目标中登记，绝不扫描整个目录。
DRIVE_FILES = (
    "fightcar/__init__.py", "fightcar/models.py",
    "fightcar/control/__init__.py", "fightcar/control/bus.py",
    "fightcar/control/drive.py", "fightcar/control/safety.py",
    "board/__init__.py", "board/motor_control.py",
)
ALIGN_FILES = DRIVE_FILES + ("fightcar/align_test.py", "config/align_test.json")
EDGE_FILES = DRIVE_FILES + ("fightcar/edge_stop.py", "config/edge_stop.json")
PATROL_FILES = EDGE_FILES + ("fightcar/patrol.py", "config/patrol.json")
CLIMB_FILES = ALIGN_FILES + ("fightcar/climb_after_align.py", "config/climb_after_align.json")
APPROACH_FILES = EDGE_FILES + ("fightcar/approach_test.py", "config/approach_test.json")
# 独立登台环境沿用板端版本；不与主目录轮向、标定合并。
ENTRY_FILES = (
    "corner_entry/platform_entry.py", "corner_entry/entry_for_match.py",
    "corner_entry/corner_simple.py", "corner_entry/uptech.py",
    "corner_entry/board/__init__.py", "corner_entry/board/motor_control.py",
    "corner_entry/fightcar/__init__.py", "corner_entry/fightcar/models.py",
    "corner_entry/fightcar/align_test.py", "corner_entry/fightcar/climb_after_align.py",
    "corner_entry/fightcar/corner_entry.py", "corner_entry/fightcar/distance_check.py",
    "corner_entry/fightcar/platform_state.py", "corner_entry/fightcar/control/__init__.py",
    "corner_entry/fightcar/control/bus.py", "corner_entry/fightcar/control/drive.py",
    "corner_entry/fightcar/control/safety.py", "corner_entry/config/align_test.json",
    "corner_entry/config/climb_after_align.json", "corner_entry/config/corner_entry.json",
)
DIAGNOSTIC_SCRIPTS = (
    "edge_confirm_first.py", "edge_stop_first.py", "drop_com.py", "drop_rear.py",
    "test_adc.py", "test_io.py", "front_distance_calibration.py",
    "launch_enter.py", "launch_sensor.py", "uptech.py",
)
PACKAGE_NAMES = {
    "diagnostics": EDGE_FILES + DIAGNOSTIC_SCRIPTS + (
        "fightcar/photo_confirmation.py", "fightcar/follow_log.py", "fightcar/launch_test.py",
    ),
    "wall_align": DRIVE_FILES + ("fightcar/wall_align_test.py", "fightcar/vision/__init__.py",
                                 "fightcar/vision/wall_line.py", "fightcar/vision/capture.py",
                                 "config/wall_align_test.json", "config/vision.json"),
    "align": ALIGN_FILES,
    "auto_climb": CLIMB_FILES,
    "corner_entry": CLIMB_FILES + ("fightcar/corner_entry.py", "fightcar/distance_check.py",
                                 "config/corner_entry.json"),
    "edge_stop": PATROL_FILES,
    "patrol": PATROL_FILES,
    "approach_test": APPROACH_FILES,
    "selective_test": EDGE_FILES + ("fightcar/photo_confirmation.py", "fightcar/selective_geometry.py",
                                   "fightcar/selective_push_test.py", "config/selective_push_test.json", "config/approach_test.json"),
    "push_test": APPROACH_FILES + ("fightcar/push_test.py", "fightcar/push_cycles.py", "fightcar/patrol_search.py", "fightcar/front_recovery.py", "fightcar/photo_confirmation.py", "fightcar/platform_state.py", "fightcar/target_selection.py", "config/push_test.json"),
    "competition": (
        "fightcar/__init__.py", "fightcar/app.py", "fightcar/config.py", "fightcar/models.py",
        "fightcar/behaviors/__init__.py", "fightcar/behaviors/climb.py",
        "fightcar/behaviors/align_platform.py",
        "fightcar/approach.py", "fightcar/behaviors/approach_block.py", "fightcar/perception/edge.py",
        "fightcar/follow.py", "fightcar/behaviors/follow_block.py",
        "fightcar/behaviors/avoid_edge.py",
        "fightcar/mission.py", "fightcar/behaviors/enter_platform.py",
        "fightcar/push.py", "fightcar/behaviors/push_block.py", "fightcar/perception/target.py",
        "fightcar/control/__init__.py", "fightcar/control/bus.py", "fightcar/control/drive.py",
        "fightcar/control/safety.py", "fightcar/control/support.py",
        "fightcar/hardware/__init__.py", "fightcar/hardware/simulated.py",
        "fightcar/hardware/uptech_adapter.py",
        "fightcar/perception/__init__.py", "fightcar/perception/filters.py",
        "fightcar/perception/platform.py",
        "board/__init__.py", "board/motor_control.py", "board/uptech.py", "config/robot.json",
    ),
    "vision": (
        "fightcar/__init__.py", "fightcar/vision/__init__.py",
        "fightcar/vision/apriltag.py", "fightcar/vision/config.py",
        "fightcar/vision/postprocess.py", "fightcar/vision/pipeline.py",
        "fightcar/vision/instances.py",
        "fightcar/vision/capture.py",
        "fightcar/models.py", "fightcar/vision/stream.py",
        "fightcar/vision/requirements.txt", "fightcar/vision/web_preview.py",
        "fightcar/vision/web_preview.html", "config/vision.json",
    ),
}
PACKAGE_NAMES['match'] = PACKAGE_NAMES['push_test'] + (
    'fightcar/match_run.py','config/match_run.json',
) + ENTRY_FILES
DEPLOY_NAMES = dict(SOURCE_NAMES, **PACKAGE_NAMES)
# 兼容旧比赛安装，只允许读取这些旧文件，不上传或自动删除。
SNAPSHOT_EXTRA = {"competition": ("uptech.py", "board/keyboard_car.py")}


def source_files(group):
    """目标路径均相对于板端目录；旧目标仍使用原来的平铺布局。"""
    if group in SOURCE_NAMES:
        return {name: PROJECT / "src" / "board" / name for name in SOURCE_NAMES[group]}
    if group not in PACKAGE_NAMES:
        raise ValueError("Unsupported target: " + group)
    aliases={name: PROJECT/'src/board'/name for name in ENTRY_FILES + DIAGNOSTIC_SCRIPTS}
    return {name: aliases.get(name, (PROJECT if name.startswith("config/") else PROJECT / "src") / name)
            for name in PACKAGE_NAMES[group]}


def validate_source(name, data):
    text = data.decode("utf-8-sig")
    if name.endswith(".json"):
        json.loads(text)
    elif name.endswith(".py"):
        ast.parse(text, filename=name, feature_version=(3, 8))
    elif not name.endswith((".txt", ".md", ".html")):
        raise ValueError("Unsupported source type: " + name)


def allowed_snapshot_name(group, name):
    """快照只读取当前目标清单和少量已知旧依赖。"""
    if not isinstance(name, str) or "\\" in name or ":" in name:
        return False
    path = PurePosixPath(name)
    if path.is_absolute() or name != path.as_posix() or ".." in path.parts:
        return False
    return name in DEPLOY_NAMES.get(group, ()) + SNAPSHOT_EXTRA.get(group, ())

# 通过SSH发送给板端Python执行，无需在板上安装此工具或Codex。
# 将本地唯一清单嵌入执行脚本；远端不信任请求提供的额外文件名。
REMOTE_SCRIPT = "groups = " + repr(DEPLOY_NAMES) + "\nlegacy = " + repr(SNAPSHOT_EXTRA) + "\n" + r'''
import base64, hashlib, json, os, pathlib, platform, shutil, socket, sys, uuid
from datetime import datetime
request = json.load(sys.stdin)
base = pathlib.Path(request['remote_dir']).expanduser().resolve()
group = request.get('target', 'motor')
if group not in groups:
    raise ValueError('Unsupported target')

def allowed_name(name):
    if not isinstance(name, str) or '\\' in name or ':' in name:
        return False
    path = pathlib.PurePosixPath(name)
    if path.is_absolute() or name != path.as_posix() or '..' in path.parts:
        return False
    extra = legacy.get(group, ()) if request['command'] in ('check', 'pull') else ()
    return name in groups[group] + extra

def safe_path(name):
    # 拒绝目录内的符号链接，防止读写越出指定代码目录。
    target = base / name
    target.resolve().relative_to(base)
    for candidate in (target,) + tuple(target.parents):
        if candidate == base:
            break
        if candidate.is_symlink():
            raise ValueError('Symlink is not a deployment target: ' + name)
    return target

names = groups[group]
if request['command'] in ('check', 'pull'):
    names += legacy.get(group, ())
if group == 'competition':
    safe_path('uptech.py')  # 加载厂商接口时优先使用的旧平铺位置。
for name in names:
    if not allowed_name(name):
        raise ValueError('Unexpected filename: ' + name)
    safe_path(name)
action = request['command']
result = {'remote_dir': str(base), 'target': group, 'hostname': socket.gethostname(),
          'python': platform.python_version(), 'machine': platform.machine()}
if action == 'check':
    result['exists'] = base.is_dir()
    result['files'] = [name for name in names if safe_path(name).is_file()]
elif action == 'pull':
    result['files'] = {name: base64.b64encode(safe_path(name).read_bytes()).decode('ascii')
                       for name in names if safe_path(name).is_file()}
elif action == 'deploy':
    if base == pathlib.Path(base.anchor):
        raise ValueError('Refusing to deploy into a filesystem root')
    incoming = request['files']
    decoded = {}
    for name, content in incoming.items():
        if not allowed_name(name):
            raise ValueError('Unexpected filename: ' + name)
        decoded[name] = base64.b64decode(content, validate=True)
        text = decoded[name].decode('utf-8-sig')
        if name.endswith('.json'):
            json.loads(text)
        elif name.endswith('.py'):
            compile(text, name, 'exec')
        target = safe_path(name)
        if target.exists() and not target.is_file():
            raise ValueError('Target is not a file: ' + str(target))
        for parent in target.parents:
            if parent == base:
                break
            if parent.exists() and not parent.is_dir():
                raise ValueError('Target parent is not a directory: ' + str(parent))
    safe_path('.codex_backups')
    if (base / '.codex_backups').exists() and not (base / '.codex_backups').is_dir():
        raise ValueError('Backup path is not a directory')
    # 全部内容和目标路径先通过检查，再进行任何写入。
    base.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    backup = base / '.codex_backups' / stamp
    result['updated'], result['unchanged'], result['preserved'] = [], [], []
    for name, data in decoded.items():
        target = safe_path(name)
        if target.is_file() and target.read_bytes() == data:
            result['unchanged'].append(name)
            continue
        preserve_entry = name.startswith('corner_entry/') and (
            name.endswith('.json') or name == 'corner_entry/uptech.py'
            or name.startswith(('corner_entry/board/', 'corner_entry/fightcar/')))
        if (preserve_entry or name in ('uptech.py', 'board/uptech.py',
                    'board/motor_control.py', 'fightcar/control/drive.py',
                    'config/robot.json', 'config/vision.json',
                    'config/align_test.json', 'config/climb_after_align.json', 'config/edge_stop.json',
                    'config/approach_test.json', 'config/push_test.json', 'config/wall_align_test.json', 'config/selective_push_test.json', 'config/match_run.json', 'config/patrol.json', 'config/corner_entry.json')) and target.exists():
            # 保留配套厂商接口和已经在板端调整过的机器人/相机参数。
            result['preserved'].append(name)
            continue
        if target.exists():
            (backup / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(str(target), str(backup / name))
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.parent / ('.codex_' + uuid.uuid4().hex + '.tmp')
        try:
            temporary.write_bytes(data)
            os.replace(str(temporary), str(target))
        finally:
            if temporary.exists():
                temporary.unlink()
        if hashlib.sha256(target.read_bytes()).digest() != hashlib.sha256(data).digest():
            raise OSError('File verification failed: ' + name)
        result['updated'].append(name)
    result['backup_dir'] = str(backup) if backup.exists() else None
else:
    raise ValueError('Unsupported command')
if group == 'competition':
    result['vendor_wrapper'] = next((name for name in ('uptech.py', 'board/uptech.py')
                                     if safe_path(name).is_file()), None)
print('__BOARD_DEV_RESULT__' + json.dumps(result, ensure_ascii=True))
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("check", "pull", "deploy", "shell"), nargs="?", default="check")
    parser.add_argument("--dry-run", action="store_true", help="仅检查本地文件并预览，不连接开发板")
    parser.add_argument("--target", choices=tuple(DEPLOY_NAMES), default="motor",
                        help="同步目标：motor遥控（默认），sensor采集，align摆正，auto_climb登台，corner_entry角落上台，edge_stop防掉台，"
                             "patrol台上巡逻，approach_test靠近专项，push_test实车推块，match组合流程，"
                             "diagnostics独立诊断，wall_align视觉摆正，selective_test偏边试推，competition旧框架，vision视觉")
    args = parser.parse_args()
    sources = source_files(args.target)
    config = json.loads((PROJECT / "config" / "board.json").read_text(encoding="utf-8-sig"))
    for key in ("host", "user", "remote_dir"):
        if not isinstance(config.get(key), str) or not config[key].strip():
            parser.error("board.json 缺少有效的 " + key)
    if type(config.get("port")) is not int or not 1 <= config["port"] <= 65535:
        parser.error("board.json 中port应为1~65535的整数")
    target = config["user"] + "@" + config["host"]
    payload = dict(command=args.command, remote_dir=config["remote_dir"], target=args.target)
    if args.command == "deploy" or args.dry_run:
        payload["files"] = {}
        for name, path in sources.items():
            data = path.read_bytes()
            validate_source(name, data)
            payload["files"][name] = base64.b64encode(data).decode("ascii")
    if args.dry_run:
        print(json.dumps(dict(command=args.command, target=target, remote_dir=config["remote_dir"],
                              source_group=args.target, files=list(sources), network_access=False),
                         ensure_ascii=False, indent=2))
        return
    if not shutil.which("ssh"):
        parser.error("未找到ssh命令，请安装Windows OpenSSH客户端")
    ssh = ["ssh", "-p", str(config["port"]), "-o", "ConnectTimeout=5"]
    if args.command == "shell":
        subprocess.run(ssh + [target], check=True)
        return
    # 自动任务不等待密码输入；免密SSH待连板后单独验证/配置。
    remote_command = "python3 -c " + shlex.quote(REMOTE_SCRIPT)
    completed = subprocess.run(ssh + ["-T", "-o", "BatchMode=yes", target, remote_command],
                               input=json.dumps(payload), text=True, encoding="utf-8", capture_output=True)
    if completed.returncode:
        raise SystemExit("SSH/板端操作失败，未启动电机：\n" + completed.stderr.strip())
    marker = "__BOARD_DEV_RESULT__"
    results = [line[len(marker):] for line in completed.stdout.splitlines() if line.startswith(marker)]
    if not results:
        raise SystemExit("板端未返回有效结果：\n" + completed.stdout)
    result = json.loads(results[-1])
    if args.command == "pull":
        snapshot = PROJECT / "archive" / "board_snapshots" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        for name, content in result["files"].items():
            if not allowed_snapshot_name(args.target, name):
                raise ValueError("板端返回了未允许的文件名")
            (snapshot / name).parent.mkdir(parents=True, exist_ok=True)
            (snapshot / name).write_bytes(base64.b64decode(content, validate=True))
        result["local_snapshot"] = str(snapshot) if result["files"] else None
        result["files"] = list(result["files"])
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
