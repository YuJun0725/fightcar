"""用临时目录执行远端脚本，检查同步边界；不连接板端。"""
import base64
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("board_dev", ROOT / "tools" / "board_dev.py")
board_dev = importlib.util.module_from_spec(spec)
spec.loader.exec_module(board_dev)


class DeploymentTests(unittest.TestCase):
    def remote(self, directory, command, files=None, target="sensor"):
        request = dict(remote_dir=str(directory), command=command, target=target)
        if files is not None:
            request["files"] = {name: base64.b64encode(value).decode("ascii")
                                for name, value in files.items()}
        result = subprocess.run([sys.executable, "-c", board_dev.REMOTE_SCRIPT],
                                input=json.dumps(request), text=True, encoding="utf-8",
                                capture_output=True, timeout=10)
        return result

    def result(self, process):
        self.assertEqual(process.returncode, 0, process.stderr)
        return json.loads(process.stdout.split("__BOARD_DEV_RESULT__", 1)[1])

    def test_sensor_preserves_vendor_and_backs_up_server(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            vendor = b"# board-specific vendor\n"
            previous = b"# old collector\n"
            (directory / "uptech.py").write_bytes(vendor)
            (directory / "sensor_server.py").write_bytes(previous)
            payload = {"sensor_server.py": b"# new collector\n", "uptech.py": b"# local vendor\n"}
            result = self.result(self.remote(directory, "deploy", payload))
            self.assertEqual((directory / "uptech.py").read_bytes(), vendor)
            self.assertEqual(result["preserved"], ["uptech.py"])
            self.assertEqual((Path(result["backup_dir"]) / "sensor_server.py").read_bytes(), previous)
            again = self.result(self.remote(directory, "deploy", payload))
            self.assertEqual(again["unchanged"], ["sensor_server.py"])

    def test_sensor_check_and_pull_exclude_motor_files(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            (directory / "sensor_server.py").write_text("# collector\n", encoding="utf-8")
            (directory / "motor_server.py").write_text("# motor\n", encoding="utf-8")
            result = self.result(self.remote(directory, "check"))
            self.assertEqual(result["files"], ["sensor_server.py"])
            pulled = self.result(self.remote(directory, "pull"))
            self.assertEqual(list(pulled["files"]), ["sensor_server.py"])

    def test_rejects_wrong_group_and_invalid_python_before_writes(self):
        for payload in ({"motor_server.py": b"pass\n"},
                        {"sensor_server.py": b"if broken syntax\n"}):
            with tempfile.TemporaryDirectory() as temp:
                result = self.remote(Path(temp) / "new", "deploy", payload)
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse((Path(temp) / "new").exists())

    def test_default_target_still_motor(self):
        process = subprocess.run([sys.executable, str(ROOT / "tools/board_dev.py"),
                                  "deploy", "--dry-run"], text=True, encoding="utf-8",
                                 capture_output=True, timeout=10)
        self.assertEqual(process.returncode, 0, process.stderr)
        result = json.loads(process.stdout)
        self.assertEqual(result["source_group"], "motor")
        self.assertEqual(result["files"], list(board_dev.SOURCE_NAMES["motor"]))
        self.assertFalse(result["network_access"])

    def test_competition_nested_backup_config_and_vendor_preserved(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            (directory / "fightcar").mkdir()
            (directory / "board").mkdir()
            (directory / "config").mkdir()
            (directory / "fightcar/app.py").write_bytes(b"# previous app\n")
            (directory / "board/uptech.py").write_bytes(b"# calibrated vendor\n")
            (directory / "uptech.py").write_bytes(b"# original flat vendor\n")
            (directory / "config/robot.json").write_bytes(b'{"speed": 123}')
            payload = {"fightcar/app.py": b"# new app\n",
                       "fightcar/behaviors/climb.py": b"# nested behavior\n",
                       "board/motor_control.py": b"# shared controls\n",
                       "board/uptech.py": b"# local vendor\n",
                       "config/robot.json": b'{"speed": 456}'}
            result = self.result(self.remote(directory, "deploy", payload, "competition"))
            backup = Path(result["backup_dir"])
            self.assertEqual((backup / "fightcar/app.py").read_bytes(), b"# previous app\n")
            self.assertEqual((directory / "fightcar/behaviors/climb.py").read_bytes(),
                             payload["fightcar/behaviors/climb.py"])
            self.assertEqual((directory / "config/robot.json").read_bytes(), b'{"speed": 123}')
            self.assertEqual((directory / "board/uptech.py").read_bytes(), b"# calibrated vendor\n")
            self.assertEqual((directory / "uptech.py").read_bytes(), b"# original flat vendor\n")
            self.assertEqual(set(result["preserved"]), {"board/uptech.py", "config/robot.json"})
            self.assertEqual(result["vendor_wrapper"], "uptech.py")
            check = self.result(self.remote(directory, "check", target="competition"))
            self.assertEqual(set(check["files"]), set(payload) | {"uptech.py"})
            pull = self.result(self.remote(directory, "pull", target="competition"))
            self.assertEqual(set(pull["files"]), set(payload) | {"uptech.py"})
            self.assertEqual(base64.b64decode(pull["files"]["config/robot.json"]), b'{"speed": 123}')
            self.assertEqual(base64.b64decode(pull["files"]["uptech.py"]), b"# original flat vendor\n")

    def test_competition_checks_all_inputs_before_any_write(self):
        invalid = ({"config/robot.json": b"not json"},
                   {"config/vision.json": b"not json"},
                   {"fightcar/vision/requirements.txt": b"\xff"},
                   {"fightcar/vision/README.md": b"\xff"},
                   {"fightcar/vision/extra.txt": b"unexpected"},
                   {"fightcar/../escape.py": b"pass"},
                   {"fightcar\\escape.py": b"pass"},
                   {"other/app.py": b"pass"},
                   {"uptech.py": b"pass"},
                   {"board/keyboard_car.py": b"pass"},
                   {"/fightcar/app.py": b"pass"},
                   {"fightcar/config.txt": b"pass"})
        for bad in invalid:
            with self.subTest(bad=list(bad)), tempfile.TemporaryDirectory() as temp:
                directory = Path(temp) / "new"
                payload = {"fightcar/app.py": b"# valid app\n"}
                payload.update(bad)
                result = self.remote(directory, "deploy", payload, "competition")
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse(directory.exists())

    def test_vision_config_preserved_and_text_files_deployed_and_pulled(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            (directory / "config").mkdir()
            calibrated = b'{"tag_size_m": 0.119}'
            (directory / "config/vision.json").write_bytes(calibrated)
            payload = {
                "config/vision.json": b'{"tag_size_m": null}',
                "fightcar/vision/requirements.txt": b"opencv-contrib-python-headless==4.10.0.84\n",
                "fightcar/vision/__init__.py": "# 独立视觉模块\n".encode("utf-8"),
            }
            for name, content in payload.items():
                board_dev.validate_source(name, content)
            deployed = self.result(self.remote(directory, "deploy", payload, "vision"))
            self.assertEqual(deployed["preserved"], ["config/vision.json"])
            self.assertEqual((directory / "config/vision.json").read_bytes(), calibrated)
            for name in ("fightcar/vision/requirements.txt", "fightcar/vision/__init__.py"):
                self.assertEqual((directory / name).read_bytes(), payload[name])
            checked = self.result(self.remote(directory, "check", target="vision"))
            self.assertEqual(set(checked["files"]), set(payload))
            pulled = self.result(self.remote(directory, "pull", target="vision"))
            self.assertEqual(set(pulled["files"]), set(payload))
            self.assertEqual(base64.b64decode(pulled["files"]["config/vision.json"]), calibrated)
            for name in ("fightcar/vision/requirements.txt", "fightcar/vision/__init__.py"):
                self.assertEqual(base64.b64decode(pulled["files"][name]), payload[name])

    def test_vision_text_validation_rejects_invalid_encoding(self):
        for name in ("fightcar/vision/requirements.txt", "fightcar/vision/README.md"):
            with self.subTest(name=name), self.assertRaises(UnicodeDecodeError):
                board_dev.validate_source(name, b"\xff")

    def test_competition_rejects_file_as_directory_before_writes(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            (directory / "config").write_bytes(b"existing file")
            payload = {"fightcar/app.py": b"pass\n", "config/robot.json": b"{}"}
            result = self.remote(directory, "deploy", payload, "competition")
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse((directory / "fightcar").exists())

    def test_snapshot_accepts_only_known_legacy_files_and_target_manifest(self):
        self.assertFalse(board_dev.allowed_snapshot_name("competition", "fightcar/old_module.py"))
        self.assertTrue(board_dev.allowed_snapshot_name("competition", "uptech.py"))
        self.assertTrue(board_dev.allowed_snapshot_name("competition", "board/keyboard_car.py"))
        self.assertTrue(board_dev.allowed_snapshot_name("competition", "board/__init__.py"))
        self.assertTrue(board_dev.allowed_snapshot_name("competition", "board/motor_control.py"))
        for name in ("config/vision.json", "fightcar/vision/requirements.txt",
                     "fightcar/vision/README.md"):
            self.assertFalse(board_dev.allowed_snapshot_name("competition", name))
        self.assertTrue(board_dev.allowed_snapshot_name("vision", "config/vision.json"))
        self.assertTrue(board_dev.allowed_snapshot_name("vision", "fightcar/vision/requirements.txt"))
        for name in ("../escape.py", "fightcar/../../escape.py", "fightcar\\escape.py",
                     "fightcar/sub/../../../escape.py", "fightcar//app.py", "fightcar/./app.py",
                     "C:/escape.py", "/fightcar/app.py", "config/board.json",
                     "fightcar/vision/other.txt", "fightcar/README.md"):
            self.assertFalse(board_dev.allowed_snapshot_name("competition", name), name)

    def test_symlink_escape_rejected_for_deploy_check_and_pull(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp) / "base"
            outside = Path(temp) / "outside"
            base.mkdir()
            outside.mkdir()
            (outside / "app.py").write_bytes(b"# outside\n")
            try:
                os.symlink(str(outside), str(base / "fightcar"), target_is_directory=True)
            except OSError as error:
                self.skipTest("当前系统不允许创建符号链接：" + str(error))
            for command in ("deploy", "check", "pull"):
                result = self.remote(base, command, {"fightcar/app.py": b"# changed\n"}, "competition")
                self.assertNotEqual(result.returncode, 0, command)
            self.assertEqual((outside / "app.py").read_bytes(), b"# outside\n")

    def assert_competition_imports_without_keyboard_or_vendor(self, directory):
        self.assertFalse((directory / "board/keyboard_car.py").exists())
        self.assertFalse((directory / "fightcar/vision").exists())
        # 如果适配层在 import 时意外加载厂商库，本进程会明确报错。
        (directory / "uptech.py").write_text("raise RuntimeError('vendor loaded')\n", encoding="utf-8")
        (directory / "cv2.py").write_text("raise RuntimeError('vision loaded')\n", encoding="utf-8")
        environment = dict(os.environ, PYTHONPATH="")
        environment.pop("PYTHONSAFEPATH", None)
        script = (
            "from pathlib import Path; import sys; "
            "from fightcar.control.drive import DriveController; "
            "from fightcar.hardware.uptech_adapter import UpTechHardware; "
            "from fightcar.config import load_config; "
            "from fightcar.hardware.simulated import SimulatedHardware; "
            "import fightcar.app; "
            "import fightcar.mission; from fightcar.push import PushTask; "
            "import fightcar.follow; from fightcar.behaviors.follow_block import FollowBlockBehavior; "
            "from fightcar.perception.target import level_position; "
            "import board; from board import motor_control; "
            "assert Path(board.__file__).resolve() == Path('board/__init__.py').resolve(); "
            "assert Path(motor_control.__file__).resolve() == Path('board/motor_control.py').resolve(); "
            "assert 'keyboard_car' not in sys.modules and '_fightcar_keyboard' not in sys.modules; "
            "assert 'uptech' not in sys.modules and '_fightcar_uptech' not in sys.modules; "
            "assert 'cv2' not in sys.modules; "
            "UpTechHardware(load_config())"
        )
        process = subprocess.run([sys.executable, "-X", "utf8", "-c", script], cwd=directory, env=environment,
                                 capture_output=True, text=True, encoding="utf-8", timeout=10)
        self.assertEqual(process.returncode, 0, process.stderr)
        help_process = subprocess.run([sys.executable, "-X", "utf8", "-m", "fightcar.app", "--help"],
                                      cwd=directory, env=environment, capture_output=True,
                                      text=True, encoding="utf-8", timeout=10)
        self.assertEqual(help_process.returncode, 0, help_process.stderr)

    def assert_vision_imports_without_motor_or_camera(self, directory):
        environment = dict(os.environ, PYTHONPATH="")
        environment.pop("PYTHONSAFEPATH", None)
        self.assertFalse((directory / "board").exists())
        self.assertFalse((directory / "fightcar/app.py").exists())
        self.assertFalse((directory / "fightcar/vision/calibration.py").exists())
        self.assertTrue((directory / "fightcar/vision/postprocess.py").is_file())
        self.assertTrue((directory / "fightcar/vision/pipeline.py").is_file())
        script = (
            "from pathlib import Path; import sys; "
            "from fightcar.vision.config import load_config, default_path, position_filter_config, multi_tag_fusion_config; "
            "assert default_path().resolve() == Path('config/vision.json').resolve(); "
            "assert load_config()['schema_version'] == 1; "
            "assert not position_filter_config(load_config())['enabled']; "
            "assert not multi_tag_fusion_config(load_config())['enabled']; "
            "import fightcar.vision.web_preview; "
            "assert 'cv2' not in sys.modules and 'uptech' not in sys.modules"
        )
        process = subprocess.run([sys.executable, "-X", "utf8", "-c", script], cwd=directory, env=environment,
                                 capture_output=True, text=True, encoding="utf-8", timeout=10)
        self.assertEqual(process.returncode, 0, process.stderr)
        process = subprocess.run([sys.executable, "-S", "-X", "utf8", "-m", "fightcar.vision.web_preview", "--help"],
                                 cwd=directory, env=environment, capture_output=True,
                                 text=True, encoding="utf-8", timeout=10)
        self.assertEqual(process.returncode, 0, process.stderr)

    def test_competition_deployment_is_independent_of_keyboard_entry(self):
        sources = board_dev.source_files("competition")
        self.assertIn("board/__init__.py", sources)
        self.assertIn("board/motor_control.py", sources)
        self.assertNotIn("board/keyboard_car.py", sources)
        for name in ("config/vision.json", "fightcar/vision/requirements.txt",
                     "fightcar/vision/README.md", "fightcar/vision/postprocess.py",
                     "fightcar/vision/pipeline.py"):
            self.assertNotIn(name, sources)
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            payload = {name: path.read_bytes() for name, path in sources.items()}
            self.result(self.remote(directory, "deploy", payload, "competition"))
            self.assert_competition_imports_without_keyboard_or_vendor(directory)

    def test_edge_stop_and_patrol_entries_run_with_existing_config(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            sources = board_dev.source_files("edge_stop")
            self.assertEqual(sources, board_dev.source_files("patrol"))
            files = {name: path.read_bytes() for name, path in sources.items()}
            edge = json.loads(files["config/edge_stop.json"])
            edge.pop("front_edge_threshold", None)
            edge.pop("front_arm_threshold", None)
            edge.pop("front_photo", None)
            (directory / "config").mkdir()
            (directory / "config/edge_stop.json").write_text(json.dumps(edge), encoding="utf-8")
            patrol = json.loads(files["config/patrol.json"])
            patrol.pop("backoff_s")
            patrol.pop("backoff_speed")
            (directory / "config/patrol.json").write_text(json.dumps(patrol), encoding="utf-8")
            result = self.result(self.remote(directory, "deploy", files, "edge_stop"))
            self.assertIn("config/edge_stop.json", result["preserved"])
            self.assertIn("config/patrol.json", result["preserved"])
            self.assertFalse((directory / "fightcar/vision").exists())
            env = dict(os.environ, PYTHONPATH="", PYTHONUTF8="1")
            for args in (("fightcar.patrol", "--backoff-s", "0.4"),
                         ("fightcar.edge_stop", "--recover", "--speed", "170")):
                process = subprocess.run([sys.executable, "-S", "-m", *args],
                                         cwd=directory, env=env, capture_output=True, text=True,
                                         encoding="utf-8", timeout=10)
                self.assertEqual(process.returncode, 0, process.stderr + process.stdout)
                self.assertEqual(process.stdout.count("短距离倒车"), 3)
                self.assertIn("模拟完成三轮", process.stdout)

    def test_corner_entry_can_import_in_isolated_board_layout(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            files = {name: path.read_bytes() for name, path in board_dev.source_files("corner_entry").items()}
            self.result(self.remote(directory, "deploy", files, "corner_entry"))
            self.assertNotIn("fightcar/app.py", files)
            self.assertIn("config/corner_entry.json", files)
            env = dict(os.environ, PYTHONPATH="", PYTHONUTF8="1")
            p = subprocess.run([sys.executable, "-B", "-S", "-m", "fightcar.corner_entry", "--help"],
                               cwd=directory, env=env, capture_output=True, timeout=10)
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertIn(b"--locate-only", p.stdout)

    def test_vision_deployment_is_independent_of_competition_and_desktop(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            sources = board_dev.source_files("vision")
            payload = {name: path.read_bytes() for name, path in sources.items()}
            self.result(self.remote(directory, "deploy", payload, "vision"))
            self.assert_vision_imports_without_motor_or_camera(directory)

    def test_position_processing_modules_belong_only_to_vision_target(self):
        names = ("fightcar/vision/postprocess.py", "fightcar/vision/pipeline.py",
                 "fightcar/vision/web_preview.py", "fightcar/vision/web_preview.html")
        for group in board_dev.DEPLOY_NAMES:
            sources = board_dev.source_files(group)
            for name in names:
                self.assertEqual(name in sources, group == "vision", (group, name))
                self.assertEqual(board_dev.allowed_snapshot_name(group, name), group == "vision")
        self.assertEqual(len(board_dev.source_files("competition")), 33)
        self.assertIn('fightcar/follow.py', board_dev.source_files('competition'))
        self.assertIn('fightcar/behaviors/follow_block.py', board_dev.source_files('competition'))
        self.assertIn('fightcar/behaviors/align_platform.py', board_dev.source_files('competition'))
        self.assertEqual(len(board_dev.source_files("vision")), 14)

    def test_push_test_deploys_alone_and_preserves_field_config(self):
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)
            (directory/'config').mkdir()
            config=json.loads((ROOT/'config/push_test.json').read_text(encoding='utf-8'))
            config['push_speed']=240
            (directory/'config/push_test.json').write_text(json.dumps(config),encoding='utf-8')
            files={name:path.read_bytes() for name,path in board_dev.source_files('push_test').items()}
            result=self.result(self.remote(directory,'deploy',files,'push_test'))
            self.assertIn('config/push_test.json',result['preserved'])
            process=subprocess.run([sys.executable,'-S','-m','fightcar.push_test'],cwd=directory,
                                   env=dict(os.environ,PYTHONPATH=str(directory),PYTHONUTF8='1'),
                                   capture_output=True,text=True,encoding='utf-8',timeout=10)
            self.assertEqual(process.returncode,0,process.stdout+process.stderr)
            self.assertIn('方块掉落未确认',process.stdout)

    def test_approach_runs_from_combined_flat_deployment_without_optional_deps(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            for group in ("competition", "vision"):
                payload = {name: path.read_bytes() for name, path in board_dev.source_files(group).items()}
                self.result(self.remote(directory, "deploy", payload, group))
            env = dict(os.environ, PYTHONPATH=str(directory), PYTHONUTF8="1")
            for task in ('approach', 'push'):
                process = subprocess.run([sys.executable, "-S", "-m", "fightcar.app", "--task", task,
                                          "--simulate"], cwd=directory, env=env, capture_output=True,
                                         text=True, encoding="utf-8", timeout=20)
                self.assertEqual(process.returncode, 0, process.stderr)
                self.assertIn("state=complete", process.stderr)
                if task == 'push': self.assertIn('push_result=edge_reached_unverified', process.stderr)

    def test_target_manifests_ignore_unrelated_local_files_and_cache(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            contaminants = (
                "src/fightcar/experiment.py", "src/fightcar/vision/calibration.py",
                "src/fightcar/vision/scratch.py", "src/fightcar/__pycache__/app.py",
                "src/desktop/camera_calibration.py", "tests/src/test_vision.py",
                "measurements/photo.png", "reference/example.py", "config/board.json",
                "config/simulation.json", "src/simulation/world.py", "src/simulation/scene.py",
                "src/simulation/requirements.txt", ".venv-sim/Lib/site-packages/panda3d/core.pyd",
            )
            for name in contaminants:
                path = directory / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b"not valid python or data")
            with patch.object(board_dev, "PROJECT", directory):
                for group in board_dev.DEPLOY_NAMES:
                    actual = {path.relative_to(directory).as_posix()
                              for path in board_dev.source_files(group).values()}
                    self.assertFalse(set(contaminants) & actual, group)
                    self.assertEqual(len(actual), len(board_dev.DEPLOY_NAMES[group]))

    def test_match_preserves_existing_isolated_calibration_and_drive_versions(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            existing = {
                'corner_entry/config/corner_entry.json': b'{"field_calibration": true}',
                'corner_entry/board/motor_control.py': b'# calibrated isolated wheel mapping\n',
                'corner_entry/fightcar/align_test.py': b'# field alignment helper\n',
                'board/motor_control.py': b'# calibrated main wheel mapping\n',
                'fightcar/control/drive.py': b'# field wheel refresh scheduling\n',
            }
            for name, data in existing.items():
                path = directory / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
            payload = {name: path.read_bytes() for name, path in board_dev.source_files('match').items()}
            result = self.result(self.remote(directory, 'deploy', payload, 'match'))
            self.assertTrue(set(existing) <= set(result['preserved']))
            for name, data in existing.items():
                self.assertEqual((directory / name).read_bytes(), data)
            self.assertTrue((directory / 'corner_entry/platform_entry.py').is_file())

    def test_each_target_rejects_unlisted_and_cross_target_files_before_writes(self):
        examples = {"motor": "keyboard_car.py", "sensor": "sensor_server.py",
                    "competition": "fightcar/app.py", "vision": "fightcar/vision/apriltag.py"}
        unwanted = ("desktop/camera_calibration.py", "fightcar/vision/calibration.py",
                    "fightcar/experiment.py", "fightcar/__pycache__/app.py", "tests/test_vision.py",
                    "measurements/sample.png", "reference/example.py", "config/board.json")
        for group, valid in examples.items():
            invalid_names = unwanted + tuple(name for target, name in examples.items() if target != group)
            for name in invalid_names:
                with self.subTest(group=group, name=name), tempfile.TemporaryDirectory() as temp:
                    directory = Path(temp) / "new"
                    result = self.remote(directory, "deploy", {valid: b"pass\n", name: b"pass\n"}, group)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertFalse(directory.exists())

    def test_check_pull_ignore_other_targets_and_deploy_retains_old_extra_files(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            extra_names = ("fightcar/experiment.py", "fightcar/vision/calibration.py", "desktop/client.py")
            for name in extra_names:
                path = directory / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b"# preserved old file\n")
            for group in ("competition", "vision"):
                payload = {name: path.read_bytes() for name, path in board_dev.source_files(group).items()}
                self.result(self.remote(directory, "deploy", payload, group))
                for action in ("check", "pull"):
                    result = self.result(self.remote(directory, action, target=group))
                    self.assertEqual(set(result["files"]), set(payload))
            for name in extra_names:
                self.assertEqual((directory / name).read_bytes(), b"# preserved old file\n")

    def test_vision_remote_validation_checks_text_and_json_before_writes(self):
        for bad in ({"config/vision.json": b"not json"},
                    {"fightcar/vision/requirements.txt": b"\xff"},
                    {"fightcar/vision/apriltag.py": b"if invalid syntax"}):
            with self.subTest(bad=list(bad)), tempfile.TemporaryDirectory() as temp:
                directory = Path(temp) / "new"
                payload = {"fightcar/vision/__init__.py": b"pass\n", **bad}
                process = self.remote(directory, "deploy", payload, "vision")
                self.assertNotEqual(process.returncode, 0)
                self.assertFalse(directory.exists())

    def test_release_packages_include_shared_motor_module(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            process = subprocess.run([sys.executable, "-X", "utf8", str(ROOT / "tools/build_release.py"),
                                      "--output", str(directory / "packages")], capture_output=True,
                                     text=True, encoding="utf-8", timeout=20)
            self.assertEqual(process.returncode, 0, process.stderr)
            packages = list((directory / "packages").glob("*.zip"))
            self.assertEqual(len(packages), 8)
            for index, path in enumerate(packages):
                with ZipFile(path) as package:
                    self.assertIsNone(package.testzip())
                    names = set(package.namelist())
                    extracted = directory / str(index)
                    package.extractall(extracted)
                if "fightcar/app.py" in names:
                    self.assertIn("board/__init__.py", names)
                    self.assertIn("board/motor_control.py", names)
                    self.assertEqual(names, set(board_dev.source_files("competition"))
                                     | {"README.md", "PROJECT_README.md"})
                    self.assert_competition_imports_without_keyboard_or_vendor(extracted)
                elif "fightcar/vision/apriltag.py" in names:
                    self.assertEqual(names, set(board_dev.source_files("vision")) | {"README.md"})
                    self.assert_vision_imports_without_motor_or_camera(extracted)
                elif "fightcar/match_run.py" in names:
                    self.assertEqual(names,set(board_dev.source_files('match'))|{'README.md'})
                    process=subprocess.run([sys.executable,'-S','-m','fightcar.match_run'],cwd=extracted,
                                           env=dict(os.environ,PYTHONPATH=str(extracted),PYTHONUTF8='1'),
                                           capture_output=True,text=True,encoding='utf-8',timeout=10)
                    self.assertEqual(process.returncode,0,process.stdout+process.stderr)
                    for entry in ('platform_entry.py', 'entry_for_match.py'):
                        process = subprocess.run([sys.executable, '-S', 'corner_entry/' + entry, '--help'],
                                                 cwd=extracted, env=dict(os.environ, PYTHONPATH='', PYTHONUTF8='1'),
                                                 capture_output=True, text=True, encoding='utf-8', timeout=10)
                        self.assertEqual(process.returncode, 0, process.stdout + process.stderr)
                elif "fightcar/wall_align_test.py" in names:
                    self.assertEqual(names,set(board_dev.source_files('wall_align'))|{'README.md'})
                    process=subprocess.run([sys.executable,'-S','-m','fightcar.wall_align_test','--help'],cwd=extracted,
                                           env=dict(os.environ,PYTHONPATH=str(extracted),PYTHONUTF8='1'),
                                           capture_output=True,text=True,encoding='utf-8',timeout=10)
                    self.assertEqual(process.returncode,0,process.stdout+process.stderr)
                elif "fightcar/selective_push_test.py" in names:
                    self.assertEqual(names,set(board_dev.source_files('selective_test'))|{'README.md'})
                    process=subprocess.run([sys.executable,'-S','-m','fightcar.selective_push_test'],cwd=extracted,
                                           env=dict(os.environ,PYTHONPATH=str(extracted),PYTHONUTF8='1'),
                                           capture_output=True,text=True,encoding='utf-8',timeout=10)
                    self.assertEqual(process.returncode,0,process.stdout+process.stderr)
                    self.assertEqual(json.loads(process.stdout)['status'],'plan')
                elif "fightcar/push_test.py" in names:
                    self.assertEqual(names,set(board_dev.source_files('push_test'))|{'README.md'})
                    process=subprocess.run([sys.executable,'-S','-m','fightcar.push_test'],cwd=extracted,
                                           env=dict(os.environ,PYTHONPATH=str(extracted),PYTHONUTF8='1'),
                                           capture_output=True,text=True,encoding='utf-8',timeout=10)
                    self.assertEqual(process.returncode,0,process.stdout+process.stderr)
                else:
                    prefix = "ubuntu/" if "ubuntu/motor_server.py" in names else ""
                    self.assertIn(prefix + "motor_control.py", names)
                    module = "motor_server" if prefix else "keyboard_car"
                    environment = dict(os.environ, PYTHONPATH="")
                    environment.pop("PYTHONSAFEPATH", None)
                    check = subprocess.run([sys.executable, "-X", "utf8", "-c",
                                            "import " + module + "; import sys; "
                                            "assert 'uptech' not in sys.modules"],
                                           cwd=extracted / prefix, env=environment,
                                           capture_output=True, text=True, encoding="utf-8", timeout=10)
                    self.assertEqual(check.returncode, 0, check.stderr)


if __name__ == "__main__":
    unittest.main()
