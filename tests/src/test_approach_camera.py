"""用假采集器验证相机线程与主循环分离，不访问设备。"""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from fightcar.vision.config import load_config
from fightcar.vision.stream import CameraPositions


class CameraWorkerTests(unittest.TestCase):
    def test_blocking_capture_does_not_block_latest_and_releases_on_error(self):
        entered, unblock, released = threading.Event(), threading.Event(), threading.Event()
        class Capture:
            def isOpened(self):
                return True
            def set(self, *args):
                pass
            def read(self):
                entered.set()
                unblock.wait(timeout=3)
                return False, None
            def release(self):
                released.set()
        cv = SimpleNamespace(VideoCapture=lambda source: Capture(), setNumThreads=lambda n: None,
                             CAP_PROP_FRAME_WIDTH=1, CAP_PROP_FRAME_HEIGHT=2,
                             CAP_PROP_FPS=3, CAP_PROP_BUFFERSIZE=4)
        pipeline = SimpleNamespace(AprilTagDetector=None, VisionPipeline=lambda cfg: object())
        with patch.dict(sys.modules, {"fightcar.vision.pipeline": pipeline,
                                      "fightcar.vision.apriltag": SimpleNamespace(cv2=cv)}):
            source = CameraPositions(load_config())
            try:
                source.start()
                self.assertTrue(entered.wait(timeout=2))
                self.assertIsNone(source.latest())
                unblock.set()
                self.assertTrue(released.wait(timeout=2))
                with self.assertRaises(RuntimeError):
                    source.latest()
            finally:
                unblock.set()
                source.close()
            self.assertFalse(source.thread.is_alive())

    def test_only_latest_frame_kept_and_timestamp_precedes_detection(self):
        processed, unblock = threading.Event(), threading.Event()
        class Capture:
            count = 0
            def isOpened(self):
                return True
            def set(self, *args):
                pass
            def read(self):
                self.count += 1
                if self.count > 3:
                    processed.set()
                    unblock.wait(timeout=3)
                    return False, None
                return True, self.count
            def release(self):
                pass
        class Pipeline:
            def __init__(self, cfg):
                pass
            def detect(self, image, timestamp_s):
                return SimpleNamespace(positions=(image, timestamp_s))
        cv = SimpleNamespace(VideoCapture=lambda source: Capture(), setNumThreads=lambda n: None,
                             CAP_PROP_FRAME_WIDTH=1, CAP_PROP_FRAME_HEIGHT=2,
                             CAP_PROP_FPS=3, CAP_PROP_BUFFERSIZE=4)
        with patch.dict(sys.modules, {"fightcar.vision.pipeline": SimpleNamespace(VisionPipeline=Pipeline),
                                      "fightcar.vision.apriltag": SimpleNamespace(cv2=cv)}):
            source = CameraPositions(load_config())
            try:
                source.start()
                self.assertTrue(processed.wait(timeout=2))
                frame = source.latest()
                self.assertEqual(frame.positions[0], 3)
                self.assertEqual(frame.positions[1], frame.timestamp)
            finally:
                unblock.set()
                source.close()


if __name__ == "__main__":
    unittest.main()
