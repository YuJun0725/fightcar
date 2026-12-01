"""电脑端预览的融合/滤波集成；仅使用合成观测和假摄像头。"""

import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.vision.config import load_config

try:
    from desktop.vision_preview import CameraWorker
except ImportError:
    CameraWorker = None

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

HAS_VISION = cv2 is not None and hasattr(cv2, "aruco") and hasattr(cv2.aruco, "ArucoDetector")
if HAS_VISION:
    from fightcar.vision.apriltag import AprilTagDetector, TagDetection, TagPose


def processing_config():
    config = load_config(ROOT / "config/vision.json")
    config["tag_size_m"] = 0.12
    config["camera"]["calibration"] = {
        "image_size": [640, 480],
        "camera_matrix": [[700.0, 0, 320.0], [0, 700.0, 240.0], [0, 0, 1]],
        "dist_coeffs": [0.0] * 5,
    }
    config["position_filter"] = {
        "enabled": True, "method": "ema", "alpha": 0.5, "window": 3, "reset_after_s": 10.0,
    }
    config["multi_tag_fusion"] = {
        "enabled": True, "min_tags": 2, "max_spread_m": 0.08, "fallback_to_single": True,
        "blocks": [{"block_id": "cube", "tags": [
            {"id": 1, "center_offset_m": [0, 0, -0.075]},
            {"id": 2, "center_offset_m": [0, 0, -0.075]},
        ]}],
    }
    return config


def observations(frame):
    """帧编号编码在像素中，两张标签具有不同中心但属于同一方块。"""
    value = int(frame[0, 0, 0])
    if value == 255:
        return []
    base = value / 10.0
    result = []
    for tag_id, x in ((1, base), (2, base + 0.02)):
        translation = (x, 0.0, 0.725)
        pose = TagPose(
            translation, None, ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)),
            math.sqrt(x * x + 0.725 ** 2), math.degrees(math.atan2(x, 0.725)), 1.0, None)
        result.append(TagDetection(
            tag_id, "tag36h11", (200.0 + tag_id * 40, 200.0),
            ((180.0, 180.0), (220.0, 180.0), (220.0, 220.0), (180.0, 220.0)), pose, "ok"))
    return result


@unittest.skipUnless(HAS_VISION, "未安装可选OpenCV/NumPy")
class ProcessingEntryTests(unittest.TestCase):
    def setUp(self):
        self.frames = [np.full((480, 640, 3), value, dtype=np.uint8) for value in (0, 1, 255)]
        self.detector_patch = patch.object(AprilTagDetector, "detect", side_effect=observations)
        self.detector_patch.start()
        self.addCleanup(self.detector_patch.stop)



    @unittest.skipIf(CameraWorker is None, "没有 Tkinter")
    def test_preview_worker_processes_each_frame_and_restart_has_no_old_filter_state(self):
        from test_vision_preview import ControlledCapture

        def collect(frames):
            camera = ControlledCapture()
            worker = CameraWorker(processing_config(), 0)
            packets = []
            with patch.object(cv2, "VideoCapture", return_value=camera):
                worker.start()
                try:
                    self.assertTrue(camera.entered.wait(3))
                    for frame in frames:
                        camera.reads.put((True, frame))
                        packets.append(worker.frames.get(timeout=3))
                finally:
                    worker.stop_event.set()
                    camera.reads.put((False, None))
                    worker.join(3)
            self.assertFalse(worker.is_alive())
            self.assertIsNone(worker.error)
            self.assertTrue(camera.released.is_set())
            return packets

        packets = collect(self.frames)
        self.assertAlmostEqual(packets[1].positions[0].raw_position_m[0], 0.11)
        self.assertAlmostEqual(packets[1].positions[0].position_m[0], 0.06)
        self.assertAlmostEqual(packets[1].detections[0].pose.tag_position_m[0], 0.1)
        self.assertEqual(packets[2].positions, [])
        self.assertEqual(packets[2].detections, [])
        restarted = collect([self.frames[1]])[0]
        self.assertAlmostEqual(restarted.positions[0].position_m[0], 0.11)

    @unittest.skipIf(CameraWorker is None, "没有 Tkinter")
    def test_calibration_processor_does_not_construct_detection_pipeline(self):
        from test_vision_preview import ControlledCapture
        camera = ControlledCapture()
        frame = self.frames[0]
        calls = []

        def process(image):
            calls.append(image)
            return image.copy(), "calibration-only"

        worker = CameraWorker(processing_config(), 0, detect_tags=True, processor=process)
        with patch.object(cv2, "VideoCapture", return_value=camera):
            with patch("fightcar.vision.pipeline.VisionPipeline", side_effect=AssertionError("unexpected detector")):
                worker.start()
                try:
                    camera.reads.put((True, frame))
                    packet = worker.frames.get(timeout=3)
                finally:
                    worker.stop_event.set()
                    camera.reads.put((False, None))
                    worker.join(3)
        self.assertIsNone(worker.error)
        self.assertEqual(len(calls), 1)
        self.assertEqual(packet.data, "calibration-only")
        self.assertEqual(packet.positions, [])
        self.assertEqual(packet.warnings, ())
        self.assertEqual(packet.detections, [])


if __name__ == "__main__":
    unittest.main()
