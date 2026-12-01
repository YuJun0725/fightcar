"""标定窗口使用真实 Tk、合成棋盘与假摄像头；所有文件只写临时目录。"""

from copy import deepcopy
import json
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

try:
    import tkinter as tk
    from desktop import camera_calibration as gui
except ImportError:
    tk = gui = None

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

HAS_VISION = (gui is not None and cv2 is not None and hasattr(cv2, "aruco")
              and hasattr(cv2.aruco, "ArucoDetector"))
if HAS_VISION:
    from desktop.calibration import BoardSpec, find_corners


class Capture:
    def __init__(self):
        self.reads = queue.Queue()
        self.entered = threading.Event()
        self.released = threading.Event()

    def isOpened(self):
        return True

    def set(self, key, value):
        return True

    def read(self):
        self.entered.set()
        return self.reads.get(timeout=4)

    def release(self):
        self.released.set()


class CalibrationEntryTests(unittest.TestCase):
    def test_help_without_optional_dependencies_from_another_directory(self):
        result = subprocess.run(
            [sys.executable, "-S", str(ROOT / "src/desktop/camera_calibration.py"), "--help"],
            cwd=ROOT.parent, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(b"--config", result.stdout)
        self.assertIn(b"--output", result.stdout)


@unittest.skipUnless(HAS_VISION, "未安装可选 OpenCV/NumPy/Tkinter")
class CalibrationWindowTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            self.skipTest("Tk 显示环境不可用：" + str(error))
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)
        self.config_path = self.directory / "视觉配置.json"
        self.config = gui.load_config(ROOT / "config/vision.json")
        self.config["tag_size_m"] = 0.12
        self.config["block_center_offset_m"] = [0, 0, -0.075]
        self.config["camera"]["fps"] = 17
        self.config_path.write_text(json.dumps(self.config), encoding="utf-8")
        self.original_config = self.config_path.read_bytes()
        self.cameras = []
        self.factory_patch = patch.object(cv2, "VideoCapture", side_effect=self.open_camera)
        self.factory = self.factory_patch.start()
        self.app = gui.CalibrationApp(self.root, self.config_path, self.directory / "采集")
        self.root.update()

    def tearDown(self):
        worker = self.app.worker
        if worker is not None:
            worker.stop_event.set()
        for camera in self.cameras:
            camera.reads.put((False, None))
        if worker is not None:
            worker.join(3)
        if self.app.job is not None:
            self.app.job.join(3)
        self.factory_patch.stop()
        try:
            for callback in self.root.tk.call("after", "info"):
                self.root.after_cancel(callback)
            self.root.destroy()
        except tk.TclError:
            pass
        self.temp.cleanup()

    def open_camera(self, source):
        camera = Capture()
        self.cameras.append(camera)
        return camera

    def wait_for(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.root.update()
            if predicate():
                return
            time.sleep(0.005)
        self.fail("等待标定窗口超时：" + self.app.status.get())

    def start_camera(self):
        self.app.start()
        self.wait_for(lambda: bool(self.cameras) and self.cameras[-1].entered.is_set())
        return self.cameras[-1]

    def stop_camera(self, camera):
        self.app.stop()
        camera.reads.put((False, None))
        self.wait_for(lambda: self.app.worker is None)
        self.assertTrue(camera.released.is_set())

    def board_frame(self, shift=0):
        image = np.full((480, 640, 3), 255, np.uint8)
        side, x, y = 30, 120 + shift, 130
        for row in range(7):
            for col in range(10):
                if (row + col) % 2 == 0:
                    image[y + row * side:y + (row + 1) * side,
                          x + col * side:x + (col + 1) * side] = 0
        return image

    def deliver(self, camera, frame):
        previous = self.app.latest
        camera.reads.put((True, frame))
        self.wait_for(lambda: self.app.latest is not None and self.app.latest is not previous)

    def seed_samples(self):
        # GUI 控制流程测试独立于核心求解精度；后者由 test_calibration.py 检查。
        self.app.board = BoardSpec()
        self.app.camera_source = 2
        self.app.session_dir = self.directory / "采集/离线测试"
        self.app.session_dir.mkdir(parents=True)
        points = find_corners(self.board_frame(), self.app.board)
        self.app.samples = [
            {"corners": points + float(index * 6), "size": (640, 480),
             "file": "sample_{:04d}.png".format(index + 1)}
            for index in range(10)
        ]
        self.app._update_controls()

    def valid_result(self):
        return {
            "calibration": {"image_size": [640, 480],
                            "camera_matrix": [[620.0, 0, 320.0], [0, 625.0, 240.0], [0, 0, 1]],
                            "dist_coeffs": [-0.1, 0.01, 0, 0, 0]},
            "rms_px": 0.25, "per_view_errors_px": [0.25] * 10,
            "sample_count": 10, "board": {"cols": 9, "rows": 6, "square_size_mm": 20.0},
            "warnings": ["Synthetic test result"],
        }

    def test_window_does_not_open_camera_or_modify_configuration(self):
        self.factory.assert_not_called()
        self.assertIsNone(self.app.worker)
        self.assertIsNone(self.app.latest)
        self.assertEqual(self.config_path.read_bytes(), self.original_config)
        self.assertFalse((self.directory / "采集").exists())
        self.assertTrue(self.app.buttons["calculate"].instate(["disabled"]))
        self.assertTrue(self.app.buttons["apply"].instate(["disabled"]))

    def test_live_checkerboard_capture_saves_raw_image_and_locks_fields(self):
        camera = self.start_camera()
        raw = self.board_frame()
        self.deliver(camera, raw)
        self.assertIsNotNone(self.app.photo)
        self.assertEqual(self.app.latest.data[1].shape, (54, 1, 2))
        self.assertGreater(self.app.photo.width(), 100)
        self.app.capture()
        self.assertEqual(len(self.app.samples), 1)
        sample = self.app.samples[0]
        self.assertEqual(sample["size"], (640, 480))
        path = self.app.session_dir / sample["file"]
        saved = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
        np.testing.assert_array_equal(saved, raw)
        self.stop_camera(camera)
        self.assertTrue(all(entry.instate(["disabled"]) for entry in self.app.entries))
        self.assertEqual(self.config_path.read_bytes(), self.original_config)

    def test_missing_corners_stale_and_duplicate_frames_cannot_be_collected(self):
        camera = self.start_camera()
        self.deliver(camera, np.full((480, 640, 3), 255, np.uint8))
        self.app.capture()
        self.assertEqual(self.app.samples, [])
        self.assertIn("棋盘格", self.app.status.get())
        self.deliver(camera, self.board_frame())
        self.app.latest.received_at -= 2.0
        self.app.capture()
        self.assertEqual(self.app.samples, [])
        self.assertIn("新鲜", self.app.status.get())
        self.deliver(camera, self.board_frame())
        self.app.capture()
        self.assertEqual(len(self.app.samples), 1)
        self.app.capture()
        self.assertEqual(len(self.app.samples), 1)
        self.assertIn("相似", self.app.status.get())
        self.app.latest.data = (self.app.latest.data[0], self.app.latest.data[1][::-1].copy())
        self.app.capture()
        self.assertEqual(len(self.app.samples), 1, "反向排序的同一棋盘不能被重复采集")

    def test_stopping_blocks_capture_and_reopen_until_worker_releases(self):
        camera = self.start_camera()
        self.deliver(camera, self.board_frame())
        self.app.stop()
        self.assertIsNone(self.app.latest)
        self.app.capture()
        self.app.start()
        self.assertEqual(self.app.samples, [])
        self.factory.assert_called_once_with(0)
        self.assertTrue(self.app.buttons["start"].instate(["disabled"]))
        camera.reads.put((False, None))
        self.wait_for(lambda: self.app.worker is None)
        self.assertTrue(camera.released.is_set())
        self.assertTrue(self.app.buttons["start"].instate(["!disabled"]))
        self.assertIsNone(self.app.photo)

    def test_undo_and_clear_keep_images_but_invalidate_previous_result(self):
        camera = self.start_camera()
        self.deliver(camera, self.board_frame())
        self.app.capture()
        first = self.app.session_dir / self.app.samples[0]["file"]
        self.app.result = self.valid_result()
        self.app.undo()
        self.assertEqual(self.app.samples, [])
        self.assertIsNone(self.app.result)
        self.assertTrue(first.is_file())
        self.deliver(camera, self.board_frame(30))
        self.app.capture()
        second = self.app.session_dir / self.app.samples[0]["file"]
        self.assertNotEqual(first, second)
        self.stop_camera(camera)
        self.app.result = self.valid_result()
        self.app.clear()
        self.assertEqual(self.app.samples, [])
        self.assertIsNone(self.app.result)
        self.assertIsNone(self.app.session_dir)
        self.assertTrue(first.is_file() and second.is_file())
        self.assertTrue(all(entry.instate(["!disabled"]) for entry in self.app.entries))
        self.assertTrue(self.app.buttons["apply"].instate(["disabled"]))

    def test_calculation_saves_result_then_explicit_apply_preserves_other_settings(self):
        self.seed_samples()
        with patch("desktop.calibration.calibrate_samples", return_value=deepcopy(self.valid_result())):
            self.app.calculate()
            self.wait_for(lambda: self.app.job is None)
        self.assertIsNotNone(self.app.result)
        self.assertTrue(self.app.result_path.is_file())
        stored = json.loads(self.app.result_path.read_text(encoding="utf-8"))
        self.assertEqual(stored["camera_source"], 2)
        self.assertEqual(stored["sample_files"], [sample["file"] for sample in self.app.samples])
        self.assertEqual(self.config_path.read_bytes(), self.original_config)
        self.assertEqual(list(self.directory.glob("*.bak")), [])
        self.assertTrue(self.app.buttons["apply"].instate(["!disabled"]))
        self.app.apply()
        updated = gui.load_config(self.config_path)
        expected = deepcopy(self.config)
        expected["camera"].update(calibration=self.valid_result()["calibration"], source=2)
        self.assertEqual(updated, expected)
        backups = list(self.directory.glob("*.bak"))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), self.original_config)

    def test_failed_calculation_does_not_enable_apply_or_change_config(self):
        self.seed_samples()
        self.app.result = self.valid_result()
        with patch("desktop.calibration.calibrate_samples", side_effect=ValueError("pose diversity insufficient")):
            self.app.calculate()
            self.wait_for(lambda: self.app.job is None)
        self.assertIsNone(self.app.result)
        self.assertIn("pose diversity insufficient", self.app.status.get())
        self.assertTrue(self.app.buttons["apply"].instate(["disabled"]))
        self.assertEqual(self.config_path.read_bytes(), self.original_config)
        self.assertEqual(list(self.directory.glob("*.bak")), [])

    def test_invalid_board_settings_do_not_open_camera(self):
        self.app.values["cols"].set("2")
        self.app.start()
        self.factory.assert_not_called()
        self.assertIsNone(self.app.worker)
        self.assertIn("无法开始", self.app.status.get())


if __name__ == "__main__":
    unittest.main()
