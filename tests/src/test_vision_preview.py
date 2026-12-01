"""Windows 预览：真实 Tk 与合成图像、假相机，不访问物理摄像头。"""

from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

try:
    import tkinter as tk
    from desktop import vision_preview as preview
except ImportError:
    tk = preview = None

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

HAS_VISION = (preview is not None and cv2 is not None and hasattr(cv2, "aruco")
              and hasattr(cv2.aruco, "ArucoDetector"))


class ControlledCapture:
    """每次 read 等测试显式送入一帧，用于稳定复现停止时尚在读帧。"""

    def __init__(self, opened=True):
        self.opened = opened
        self.reads = queue.Queue()
        self.entered = threading.Event()
        self.released = threading.Event()
        self.settings = []

    def isOpened(self):
        return self.opened

    def set(self, key, value):
        self.settings.append((key, value))
        return True

    def read(self):
        self.entered.set()
        try:
            result = self.reads.get(timeout=3)
        except queue.Empty:
            return False, None
        if isinstance(result, Exception):
            raise result
        return result

    def release(self):
        self.released.set()


@unittest.skipIf(preview is None, "没有 Tkinter")
class PreviewEntryTests(unittest.TestCase):
    def test_help_works_without_optional_dependencies_or_project_workdir(self):
        result = subprocess.run(
            [sys.executable, "-S", str(ROOT / "src/desktop/vision_preview.py"), "--help"],
            cwd=ROOT.parent, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(b"--camera", result.stdout)
        self.assertIn(b"--config", result.stdout)

    def test_result_text_distinguishes_pixels_tag_and_block_position(self):
        detection = SimpleNamespace(tag_id=37, center_px=(320.0, 240.0), pose=None,
                                    pose_status="calibration_missing")
        text = preview.describe_detections([detection])
        self.assertIn("ID 37", text)
        self.assertIn("未标定，仅像素位置", text)
        self.assertNotIn("XYZ", text)
        detection.pose = SimpleNamespace(tag_position_m=(0.1, -0.02, 0.6), block_position_m=None)
        text = preview.describe_detections([detection])
        self.assertIn("标签 XYZ=(0.100, -0.020, 0.600) m", text)
        self.assertIn("方块中心偏移未配置", text)
        detection.pose.block_position_m = (0.1, -0.02, 0.675)
        self.assertIn("方块中心 XYZ=(0.100, -0.020, 0.675) m", preview.describe_detections([detection]))
        self.assertEqual(preview.describe_detections([]), "本帧未检测到 AprilTag")


@unittest.skipUnless(HAS_VISION, "没有可选 OpenCV AprilTag/NumPy/Tkinter")
class PreviewWorkerTests(unittest.TestCase):
    def config(self):
        return preview.load_config(ROOT / "config/vision.json")

    def test_queue_keeps_latest_frame_and_read_failure_releases_camera(self):
        camera = ControlledCapture()
        for value in (10, 20, 30):
            camera.reads.put((True, np.full((48, 64, 3), value, dtype=np.uint8)))
        camera.reads.put((False, None))
        worker = preview.CameraWorker(self.config(), 7, detect_tags=False)
        with patch.object(cv2, "VideoCapture", return_value=camera) as factory:
            worker.start()
            worker.join(3)
        self.assertFalse(worker.is_alive())
        factory.assert_called_once_with(7)
        self.assertTrue(camera.released.is_set())
        self.assertIn("读取失败", worker.error)
        self.assertEqual(worker.frames.qsize(), 1)
        packet = worker.frames.get_nowait()
        np.testing.assert_array_equal(packet.image, np.full((48, 64, 3), 30, dtype=np.uint8))
        self.assertEqual(packet.detections, [])

    def test_open_failure_releases_camera_and_reports_error(self):
        camera = ControlledCapture(opened=False)
        worker = preview.CameraWorker(self.config(), 0)
        with patch.object(cv2, "VideoCapture", return_value=camera):
            worker.start()
            worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertTrue(camera.released.is_set())
        self.assertIn("无法打开", worker.error)
        self.assertTrue(worker.frames.empty())

    def test_stop_while_reading_drops_returned_frame_and_releases_camera(self):
        camera = ControlledCapture()
        worker = preview.CameraWorker(self.config(), 0)
        with patch.object(cv2, "VideoCapture", return_value=camera):
            worker.start()
            self.assertTrue(camera.entered.wait(3))
            worker.stop_event.set()
            camera.reads.put((True, np.zeros((480, 640, 3), dtype=np.uint8)))
            worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertTrue(camera.released.is_set())
        self.assertIsNone(worker.error)
        self.assertTrue(worker.frames.empty())


@unittest.skipUnless(HAS_VISION, "没有可选 OpenCV AprilTag/NumPy/Tkinter")
class PreviewTkTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            self.skipTest("Tk 显示环境不可用：" + str(error))
        self.root.geometry("760x640")
        self.cameras = []
        self.factory = patch.object(cv2, "VideoCapture", side_effect=self.open_camera).start()
        self.addCleanup(patch.stopall)
        config = preview.load_config(ROOT / "config/vision.json")
        config["camera"]["calibration"] = None
        self.app = preview.PreviewApp(self.root, config)
        self.root.update()

    def open_camera(self, source):
        camera = ControlledCapture()
        self.cameras.append(camera)
        return camera

    def tearDown(self):
        worker = self.app.worker
        if worker is not None:
            worker.stop_event.set()
        for camera in self.cameras:
            camera.reads.put((False, None))
        if worker is not None:
            worker.join(3)
        try:
            # 测试自行销毁窗口时也取消已登记的回调，避免污染下一用例。
            for callback in self.root.tk.call("after", "info"):
                self.root.after_cancel(callback)
            self.root.destroy()
        except tk.TclError:
            pass

    def wait_for(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.root.update()
            if predicate():
                return
            time.sleep(0.005)
        self.fail("等待预览状态超时：" + self.app.status.get())

    def start_camera(self):
        self.app.start()
        self.wait_for(lambda: bool(self.cameras) and self.cameras[-1].entered.is_set())
        return self.cameras[-1]

    def results(self):
        return self.app.results.get("1.0", "end").strip()

    def marker_frame(self):
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        marker = cv2.aruco.generateImageMarker(dictionary, 37, 160)
        frame[160:320, 240:400] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        return frame

    def test_window_starts_without_opening_camera(self):
        self.factory.assert_not_called()
        self.assertIsNone(self.app.worker)
        self.assertIsNone(self.app.photo)
        self.assertIn("点击", self.app.status.get())

    def test_live_image_id_and_missing_calibration_then_blank_clears_result(self):
        camera = self.start_camera()
        camera.reads.put((True, self.marker_frame()))
        self.wait_for(lambda: "ID 37" in self.results())
        self.assertIn("未标定，仅像素位置", self.results())
        self.assertNotIn("XYZ", self.results())
        self.assertIsNotNone(self.app.photo)
        first_photo = str(self.app.photo)
        self.assertGreater(self.app.photo.width(), 100)
        self.assertIn("640×480", self.app.metrics.get())
        camera.reads.put((True, np.full((480, 640, 3), 255, dtype=np.uint8)))
        self.wait_for(lambda: self.results() == "本帧未检测到 AprilTag")
        self.assertNotEqual(str(self.app.photo), first_photo)
        self.assertNotIn("ID 37", self.results())

    def test_stop_waits_for_old_worker_before_restarting(self):
        camera = self.start_camera()
        worker = self.app.worker
        self.app.stop()
        self.root.update()
        self.assertIs(self.app.worker, worker)
        self.assertTrue(worker.is_alive())
        self.assertTrue(self.app.start_button.instate(["disabled"]))
        self.app.start()
        self.factory.assert_called_once_with(0)
        camera.reads.put((False, None))
        self.wait_for(lambda: self.app.worker is None)
        self.assertTrue(camera.released.is_set())
        self.assertTrue(self.app.start_button.instate(["!disabled"]))
        self.assertEqual(self.results(), "")
        self.assertIsNone(self.app.photo)
        self.app.source.set("1")
        self.start_camera()
        self.assertEqual(self.factory.call_count, 2)
        self.assertEqual(self.factory.call_args.args, (1,))

    def test_detector_failure_releases_camera_and_shows_error_without_stale_results(self):
        camera = self.start_camera()
        camera.reads.put((True, self.marker_frame()))
        self.wait_for(lambda: "ID 37" in self.results())
        from fightcar.vision.apriltag import AprilTagDetector
        with patch.object(AprilTagDetector, "detect", side_effect=RuntimeError("injected detector failure")):
            camera.reads.put((True, self.marker_frame()))
            self.wait_for(lambda: self.app.worker is None)
        self.assertTrue(camera.released.is_set())
        self.assertIn("injected detector failure", self.app.status.get())
        self.assertEqual(self.results(), "")
        self.assertIsNone(self.app.photo)
        self.assertTrue(self.app.start_button.instate(["!disabled"]))

    def test_raw_preview_disables_tag_detection_and_preserves_bgr_colors(self):
        self.app.detect_tags.set(False)
        camera = self.start_camera()
        blue = np.zeros((480, 640, 3), dtype=np.uint8)
        blue[:, :, 0] = 255
        camera.reads.put((True, blue))
        self.wait_for(lambda: self.results() == "仅预览，未启用识别")
        self.assertEqual(self.app.photo.get(0, 0), (0, 0, 255))

    def test_position_results_keep_raw_and_filtered_values_and_clear_after_loss(self):
        position = SimpleNamespace(
            target_id="block:cube", kind="block", tag_ids=(1, 2),
            raw_position_m=(0.11, 0.0, 0.8), position_m=(0.06, 0.0, 0.8),
            filter_method="ema", source="multi_tag_fusion", rejected_tag_ids=(3,))
        detection = SimpleNamespace(tag_id=1, center_px=(320, 240), pose_status="ok",
                                    pose=SimpleNamespace(tag_position_m=(0.1, 0.0, 0.725), block_position_m=None))
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        self.app._show_frame(preview.PreviewFrame(
            frame, [detection], 15, 4, positions=[position], warnings=("synthetic conflict",)))
        text = self.results()
        self.assertIn("标签 XYZ=(0.100, 0.000, 0.725)", text)
        self.assertIn("block:cube 方块中心", text)
        self.assertIn("多标签融合 | 2个标签 1,2", text)
        self.assertIn("滤波前 XYZ=(0.110, 0.000, 0.800)", text)
        self.assertIn("输出 XYZ=(0.060, 0.000, 0.800)", text)
        self.assertIn("未参与融合的标签：3", text)
        self.assertIn("synthetic conflict", text)
        self.app._show_frame(preview.PreviewFrame(frame, [], 15, 4))
        self.assertEqual(self.results(), "本帧未检测到 AprilTag")


if __name__ == "__main__":
    unittest.main()
