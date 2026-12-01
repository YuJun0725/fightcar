"""用已知相机投影、合成棋盘和临时文件验证标定，不打开任何摄像头。"""

from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

if cv2 is not None:
    from desktop.calibration import (
        BoardSpec, apply_calibration, calibrate_samples, find_corners, make_board_svg, save_result,
    )
    from fightcar.vision.config import load_config


@unittest.skipUnless(cv2 is not None, "未安装可选 OpenCV/NumPy")
class CalibrationGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = BoardSpec()
        cls.matrix = np.array([[650.0, 0, 320.0], [0, 630.0, 240.0], [0, 0, 1]])
        cls.distortion = np.array([-0.12, 0.04, 0.001, -0.002, 0.005])
        cls.samples = []
        for index in range(18):
            rotation = np.array([(index % 3 - 1) * 0.4,
                                 (index % 6 // 3 * 2 - 1) * 0.35,
                                 (index % 4 - 1.5) * 0.08])
            translation = np.array([-0.14 + (index % 3) * 0.075,
                                    -0.08 + (index // 6) * 0.03,
                                    0.45 + (index % 5) * 0.05])
            pixels = cv2.projectPoints(cls.board.object_points(), rotation, translation,
                                       cls.matrix, cls.distortion)[0]
            cls.samples.append(pixels)
        cls.result = calibrate_samples(cls.samples, (640, 480), cls.board)

    def test_known_camera_and_distortion_are_recovered(self):
        result = self.result
        calibration = result["calibration"]
        np.testing.assert_allclose(calibration["camera_matrix"], self.matrix, atol=0.02)
        np.testing.assert_allclose(calibration["dist_coeffs"], self.distortion, atol=0.002)
        self.assertEqual(calibration["image_size"], [640, 480])
        self.assertEqual(len(calibration["dist_coeffs"]), 5)
        self.assertEqual(result["sample_count"], 18)
        self.assertEqual(len(result["per_view_errors_px"]), 18)
        self.assertLess(result["rms_px"], 1e-3)
        self.assertLess(max(result["per_view_errors_px"]), 1e-3)
        self.assertTrue(result["warnings"])

    def test_inputs_remain_unchanged(self):
        originals = [item.copy() for item in self.samples]
        calibrate_samples(self.samples, [640, 480], self.board)
        for before, after in zip(originals, self.samples):
            np.testing.assert_array_equal(before, after)

    def test_bad_samples_and_duplicate_views_are_rejected(self):
        cases = [self.samples[:9], [self.samples[0]] * 10,
                 [self.samples[0], self.samples[0][::-1]] + self.samples[2:12]]
        bad_shape = [item.copy() for item in self.samples]
        bad_shape[2] = np.zeros((4, 2), dtype=np.float32)
        cases.append(bad_shape)
        for value in (float("nan"), -1.0, 650.0):
            samples = [item.copy() for item in self.samples]
            samples[0][0, 0, 0] = value
            cases.append(samples)
        flat = [item.copy() for item in self.samples]
        flat[0][:] = [320, 240]
        cases.append(flat)
        for samples in cases:
            with self.subTest(first_shape=samples[0].shape), self.assertRaises(ValueError):
                calibrate_samples(samples, (640, 480), self.board)
        with self.assertRaises(ValueError):
            calibrate_samples(self.samples, (640.0, 480), self.board)

    def test_only_front_facing_views_are_not_accepted_as_calibration(self):
        samples = []
        for index in range(12):
            pixels = cv2.projectPoints(self.board.object_points(), np.zeros(3),
                                       np.array([-0.1 + index * 0.005, -0.05, 0.45 + index * 0.02]),
                                       self.matrix, np.zeros(5))[0]
            samples.append(pixels)
        with self.assertRaises(ValueError):
            calibrate_samples(samples, [640, 480], self.board)

    def test_invalid_board_values_and_metric_object_points(self):
        for board in (BoardSpec(cols=2), BoardSpec(rows=True), BoardSpec(cols=9.5),
                      BoardSpec(square_size_mm=0), BoardSpec(square_size_mm=float("nan")),
                      BoardSpec(square_size_mm=True)):
            with self.subTest(board=board), self.assertRaises(ValueError):
                board.validate()
        points = self.board.object_points()
        self.assertEqual(points.shape, (54, 3))
        self.assertEqual(points.dtype, np.float32)
        np.testing.assert_allclose(points[1], [0.02, 0, 0])
        np.testing.assert_allclose(points[-1], [0.16, 0.10, 0])

    def test_real_checkerboard_corner_detection_and_blank_frame(self):
        size = 40
        margin = 30
        image = np.full(((self.board.rows + 1) * size + 2 * margin,
                         (self.board.cols + 1) * size + 2 * margin), 255, dtype=np.uint8)
        for row in range(self.board.rows + 1):
            for col in range(self.board.cols + 1):
                if (row + col) % 2 == 0:
                    image[margin + row * size:margin + (row + 1) * size,
                          margin + col * size:margin + (col + 1) * size] = 0
        before = image.copy()
        corners = find_corners(image, self.board)
        self.assertEqual(corners.shape, (54, 1, 2))
        expected = np.mgrid[1:10, 1:7].T.reshape(-1, 2) * size + margin - 0.5
        error = min(np.max(np.abs(corners[:, 0] - expected)),
                    np.max(np.abs(corners[::-1, 0] - expected)))
        self.assertLess(error, 0.2)
        color = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        np.testing.assert_allclose(find_corners(color, self.board), corners)
        np.testing.assert_array_equal(image, before)
        self.assertIsNone(find_corners(np.full_like(image, 255), self.board))
        with self.assertRaises(ValueError):
            find_corners(image.astype(np.float32), self.board)

    def test_svg_uses_physical_units_and_inner_corner_counts(self):
        text = make_board_svg(self.board)
        root = ET.fromstring(text)
        self.assertEqual(root.attrib["width"], "230.0mm")
        self.assertEqual(root.attrib["height"], "185.0mm")
        cells = root.findall("{http://www.w3.org/2000/svg}rect")[1:]
        self.assertEqual(len(cells), 35)
        self.assertTrue(all(cell.attrib["width"] == "20.0" for cell in cells))
        self.assertIn("9 x 6 inner corners", text)
        self.assertIn("100%", text)


@unittest.skipUnless(cv2 is not None, "未安装可选 OpenCV/NumPy")
class CalibrationPersistenceTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.path = self.directory / "视觉配置.json"
        self.config = load_config(ROOT / "config/vision.json")
        self.config["tag_size_m"] = 0.12
        self.config["block_center_offset_m"] = [0, 0, -0.075]
        self.config["camera"]["fps"] = 20
        self.path.write_text(json.dumps(self.config, indent=2), encoding="utf-8")
        self.result = {
            "calibration": {"image_size": [1280, 720],
                            "camera_matrix": [[900.0, 0, 640.0], [0, 910.0, 360.0], [0, 0, 1]],
                            "dist_coeffs": [-0.1, 0.01, 0, 0, 0]},
            "rms_px": 0.3, "sample_count": 15,
        }

    def test_apply_updates_camera_and_preserves_other_parameters_and_original_bytes(self):
        original = self.path.read_bytes()
        backup = apply_calibration(self.path, self.result, camera_source=1)
        self.assertEqual(backup.read_bytes(), original)
        result = load_config(self.path)
        expected = deepcopy(self.config)
        expected["camera"].update(calibration=self.result["calibration"], width=1280, height=720, source=1)
        self.assertEqual(result, expected)
        second_backup = apply_calibration(self.path, self.result)
        self.assertNotEqual(backup, second_backup)
        self.assertEqual(backup.read_bytes(), original)

    def test_invalid_calibration_does_not_touch_config_or_create_backup(self):
        original = self.path.read_bytes()
        self.result["calibration"]["camera_matrix"][0][0] = float("nan")
        with self.assertRaises(ValueError):
            apply_calibration(self.path, self.result)
        self.assertEqual(self.path.read_bytes(), original)
        self.assertEqual(list(self.directory.glob("*.bak")), [])

    def test_replace_failure_preserves_config_and_saved_backup(self):
        original = self.path.read_bytes()
        with patch("desktop.calibration.os.replace", side_effect=OSError("blocked")):
            with self.assertRaises(OSError):
                apply_calibration(self.path, self.result)
        self.assertEqual(self.path.read_bytes(), original)
        backups = list(self.directory.glob("*.bak"))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), original)
        self.assertEqual(list(self.directory.glob("*.tmp")), [])

    def test_save_json_roundtrip_and_reject_nonfinite_without_overwrite(self):
        output = self.directory / "标定结果/calibration.json"
        save_result(self.result, output)
        self.assertEqual(json.loads(output.read_text(encoding="utf-8")), self.result)
        original = output.read_bytes()
        self.result["rms_px"] = float("nan")
        with self.assertRaises(ValueError):
            save_result(self.result, output)
        self.assertEqual(output.read_bytes(), original)


if __name__ == "__main__":
    unittest.main()
