#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从当前源码生成部署包；不连接开发板、不加载电机库。"""

import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from board_dev import source_files, validate_source

PROJECT = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PROJECT / "dist",
                        help="输出目录，默认按需创建项目 dist")
    args = parser.parse_args()
    motor = source_files("motor")
    keyboard = {name: path for name, path in motor.items() if name != "motor_server.py"}
    keyboard["README.md"] = PROJECT / "README.md"
    keyboard["板端程序说明.md"] = PROJECT / "src" / "board" / "README.md"
    console = {
        "windows/windows_client.py": PROJECT / "src" / "desktop" / "windows_client.py",
        "windows/启动上位机.cmd": PROJECT / "src" / "desktop" / "启动上位机.cmd",
        "README.md": PROJECT / "README.md",
        "windows/README.md": PROJECT / "src" / "desktop" / "README.md",
    }
    for name in ("motor_server.py", "keyboard_car.py", "motor_control.py", "uptech.py"):
        console["ubuntu/" + name] = motor[name]
    competition = source_files("competition")
    competition["README.md"] = PROJECT / "src" / "fightcar" / "README.md"
    competition["PROJECT_README.md"] = PROJECT / "README.md"
    vision = source_files("vision")
    vision["README.md"] = PROJECT / "src" / "fightcar" / "vision" / "README.md"
    push_test = source_files("push_test")
    push_test["README.md"] = PROJECT / "src" / "fightcar" / "README.md"
    match=source_files('match')
    match['README.md']=PROJECT/'src/fightcar/README.md'
    selective=source_files('selective_test')
    selective['README.md']=PROJECT/'src/fightcar/README.md'
    wall_align=source_files('wall_align')
    wall_align['README.md']=PROJECT/'src/fightcar/README.md'
    packages = {"keyboard_car_ubuntu.zip": keyboard, "小车上位机_完整包.zip": console,
                "fightcar_competition_ubuntu.zip": competition, "fightcar_vision_ubuntu.zip": vision,
                "fightcar_push_test_ubuntu.zip": push_test, "fightcar_match_ubuntu.zip": match,
                "fightcar_selective_test_ubuntu.zip": selective,
                "fightcar_wall_align_ubuntu.zip": wall_align}

    # 只验证实际入包文件；临时实验脚本不会入包，也不会阻止板端程序打包。
    # 先读取全部输入文件，防止输入缺失时覆盖已有部署包。
    contents = {name: {target: source.read_bytes() for target, source in files.items()}
                for name, files in packages.items()}
    for files in contents.values():
        for name, data in files.items():
            if name.endswith((".py", ".json", ".txt", ".md")):
                validate_source(name, data)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    for name, files in contents.items():
        target = output / name
        temporary = target.with_suffix(".zip.tmp")
        try:
            with ZipFile(temporary, "w", ZIP_DEFLATED) as package:
                for filename, data in files.items():
                    package.writestr(filename, data)
            with ZipFile(temporary) as package:
                if package.testzip() is not None:
                    raise OSError("压缩包校验失败：" + name)
            temporary.replace(target)
        finally:
            if temporary.exists():
                temporary.unlink()
        print("Built: " + str(target))


if __name__ == "__main__":
    main()
