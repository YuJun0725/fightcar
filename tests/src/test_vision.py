"""独立视觉：真实 OpenCV 解码与投影几何；不连接摄像头或电机。"""

from copy import deepcopy
import math
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.vision.config import FAMILIES, default_path, load_config, validate_config

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

HAS_VISION = cv2 is not None and hasattr(cv2, "aruco") and hasattr(cv2.aruco, "ArucoDetector")
if HAS_VISION:
    from fightcar.vision.apriltag import AprilTagDetector, annotate_frame, estimate_tag_pose


def calibrated_config():
    config = load_config(ROOT / "config/vision.json")
    config["tag_size_m"] = 0.12
    config["block_center_offset_m"] = [0.0, 0.0, -0.075]
    config["camera"]["calibration"] = {
        "image_size": [640, 480],
        "camera_matrix": [[700.0, 0, 320.0], [0, 710.0, 240.0], [0, 0, 1]],
        "dist_coeffs": [0.0] * 5,
    }
    return config


def uncalibrated_config():
    config = load_config()
    config.update(tag_size_m=None, block_center_offset_m=None)
    config["camera"]["calibration"] = None
    return config


class VisionConfigurationTests(unittest.TestCase):
    def test_uncalibrated_config_preserves_missing_measurements(self):
        self.assertEqual(default_path(), ROOT / "config/vision.json")
        config = uncalibrated_config()
        validate_config(config)
        self.assertIsNone(config["tag_size_m"])
        self.assertIsNone(config["camera"]["calibration"])
        self.assertIsNone(config["block_center_offset_m"])

    def test_supported_families_and_calibrations(self):
        config = calibrated_config()
        for family in FAMILIES:
            for coefficient_count in (4, 5, 8, 12, 14):
                with self.subTest(family=family, coefficients=coefficient_count):
                    config["family"] = family
                    config["camera"]["calibration"]["dist_coeffs"] = [0.0] * coefficient_count
                    before = deepcopy(config)
                    validate_config(config)
                    self.assertEqual(config, before)

    def test_invalid_configuration_is_rejected(self):
        cases = [
            (("family",), "tag_bad"), (("schema_version",), True),
            (("tag_size_m",), 0), (("tag_size_m",), -0.12),
            (("tag_size_m",), float("nan")), (("tag_size_m",), True),
            (("block_center_offset_m",), [0, 0]),
            (("block_center_offset_m",), [0, float("inf"), 0]),
            (("camera", "source"), True), (("camera", "source"), -1),
            (("camera", "source"), " "), (("camera", "width"), 0),
            (("camera", "height"), 480.5), (("camera", "fps"), 0),
            (("camera", "calibration", "image_size"), [640, 0]),
            (("camera", "calibration", "dist_coeffs"), [0, 0, 0]),
            (("camera", "calibration", "camera_matrix"), [[0, 0, 320], [0, 710, 240], [0, 0, 1]]),
            (("camera", "calibration", "camera_matrix"), [[700, 3, 320], [0, 710, 240], [0, 0, 1]]),
            (("camera", "calibration", "camera_matrix"), [[700, 0, 320], [0, 710, 240], [0, 1, 1]]),
            (("detector", "opencv_threads"), 0),
            (("detector", "max_reprojection_error_px"), float("inf")),
        ]
        for keys, value in cases:
            config = calibrated_config()
            section = config
            for key in keys[:-1]:
                section = section[key]
            section[keys[-1]] = value
            with self.subTest(keys=keys, value=value), self.assertRaises(ValueError):
                validate_config(config)
        config = calibrated_config()
        config["guess_intrinsics"] = True
        with self.assertRaises(ValueError):
            validate_config(config)

    def test_competition_and_configuration_import_without_vision_dependencies(self):
        # -S 禁用所有 site-packages，即使运行该测试的环境装了 OpenCV 也能验证隔离。
        code = (
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "import fightcar.app, fightcar.vision, fightcar.vision.config; "
            "assert 'cv2' not in sys.modules and 'numpy' not in sys.modules; "
            "assert 'board.uptech' not in sys.modules and 'uptech' not in sys.modules"
        )
        result = subprocess.run([sys.executable, "-S", "-c", code, str(ROOT / "src")],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)



@unittest.skipUnless(HAS_VISION, "未安装可选 OpenCV AprilTag/NumPy 依赖")
class VisionGeometryTests(unittest.TestCase):
    def setUp(self):
        config = calibrated_config()
        self.matrix = np.array(config["camera"]["calibration"]["camera_matrix"], dtype=np.float64)
        self.distortion = np.array([-0.18, 0.035, 0.001, -0.002, 0.0])
        # 显式构造物体几何，避免测试复用被测函数生成错误的角点。
        self.points = np.array([[-0.06, 0.06, 0], [0.06, 0.06, 0],
                                [0.06, -0.06, 0], [-0.06, -0.06, 0]])
        self.front_rotation = np.diag([1.0, -1.0, -1.0])

    def project(self, rotation, translation, distortion=None):
        distortion = self.distortion if distortion is None else distortion
        return cv2.projectPoints(self.points, cv2.Rodrigues(rotation)[0],
                                 np.asarray(translation, dtype=np.float64),
                                 self.matrix, distortion)[0].reshape(4, 2)

    def test_frontal_and_oblique_distorted_views_recover_pose_and_block_center(self):
        offset = np.array([0.012, -0.009, -0.075])
        cases = [
            (self.front_rotation, [0.0, 0.0, 0.7]),
            (self.front_rotation, [0.05, -0.035, 0.9]),
            (cv2.Rodrigues(np.array([0.23, -0.34, 0.12]))[0] @ self.front_rotation,
             [-0.07, 0.04, 0.75]),
        ]
        for rotation, translation in cases:
            with self.subTest(translation=translation):
                corners = self.project(rotation, translation)
                pose = estimate_tag_pose(corners, 0.12, self.matrix, self.distortion, offset)
                self.assertIsNotNone(pose)
                np.testing.assert_allclose(pose.tag_position_m, translation, atol=1e-5)
                np.testing.assert_allclose(pose.rotation_tag_to_camera, rotation, atol=2e-4)
                np.testing.assert_allclose(pose.block_position_m, rotation @ offset + translation,
                                           atol=2e-5)
                self.assertAlmostEqual(pose.range_m, np.linalg.norm(translation), places=5)
                self.assertAlmostEqual(pose.bearing_deg,
                                       math.degrees(math.atan2(translation[0], translation[2])), places=4)
                self.assertLess(pose.reprojection_error_px, 1e-3)

    def test_without_block_geometry_only_tag_center_is_returned(self):
        rotation = cv2.Rodrigues(np.array([0.1, 0.2, 0.0]))[0] @ self.front_rotation
        pose = estimate_tag_pose(self.project(rotation, [0, 0, 0.8]), 0.12,
                                 self.matrix, self.distortion)
        self.assertIsNotNone(pose)
        self.assertIsNone(pose.block_position_m)

    def test_exact_centered_frontal_zero_distortion_keeps_printed_face_orientation(self):
        # IPPE 在严格正视对称情形曾返回 identity；仅 LM 无法离开该退化初值。
        translation = np.array([0.0, 0.0, 0.8])
        distortion = np.zeros(5)
        corners = self.project(self.front_rotation, translation, distortion)
        pose = estimate_tag_pose(corners, 0.12, self.matrix, distortion, [0, 0, -0.075])
        self.assertIsNotNone(pose)
        np.testing.assert_allclose(pose.tag_position_m, translation, atol=1e-7)
        np.testing.assert_allclose(pose.rotation_tag_to_camera, self.front_rotation, atol=1e-7)
        # 标签后面的块中心应离相机更远，而非错误地朝相机偏移。
        np.testing.assert_allclose(pose.block_position_m, [0, 0, 0.875], atol=1e-7)
        self.assertLess(pose.reprojection_error_px, 1e-5)

    def test_degenerate_nonfinite_and_bad_fit_are_rejected(self):
        for corners in (np.zeros((4, 2)), np.full((4, 2), np.nan),
                        np.array([[0, 0], [10, 0], [20, 0], [30, 0]])):
            self.assertIsNone(estimate_tag_pose(corners, 0.12, self.matrix, self.distortion))
        rotation = cv2.Rodrigues(np.array([0.15, 0.25, 0.08]))[0] @ self.front_rotation
        corners = self.project(rotation, [0.03, 0.02, 0.65])
        corners[0] += [13, -11]
        self.assertIsNone(estimate_tag_pose(corners, 0.12, self.matrix, self.distortion,
                                           max_reprojection_error_px=0.1))

    def test_invalid_tag_size_is_rejected(self):
        corners = self.project(self.front_rotation, [0, 0, 0.8])
        for size in (0, -0.12, float("nan"), float("inf")):
            with self.subTest(size=size), self.assertRaises(ValueError):
                estimate_tag_pose(corners, size, self.matrix, self.distortion)


@unittest.skipUnless(HAS_VISION, "未安装可选 OpenCV AprilTag/NumPy 依赖")
class VisionDetectionTests(unittest.TestCase):
    def setUp(self):
        self.config = calibrated_config()
        self.matrix = np.array(self.config["camera"]["calibration"]["camera_matrix"])
        self.points = np.array([[-0.06, 0.06, 0], [0.06, 0.06, 0],
                                [0.06, -0.06, 0], [-0.06, -0.06, 0]], dtype=np.float64)

    def marker_frame(self, degrees=0):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        marker = cv2.aruco.generateImageMarker(dictionary, 37, 240)
        rz = cv2.Rodrigues(np.array([0.0, 0.0, math.radians(degrees)]))[0]
        tilt = cv2.Rodrigues(np.array([0.2, -0.28, 0.0]))[0]
        rotation = tilt @ rz @ np.diag([1.0, -1.0, -1.0])
        translation = np.array([0.03, -0.02, 0.65])
        corners = cv2.projectPoints(self.points, cv2.Rodrigues(rotation)[0], translation,
                                   self.matrix, np.zeros(5))[0].reshape(4, 2)
        source = np.array([[0, 0], [239, 0], [239, 239], [0, 239]], dtype=np.float32)
        transform = cv2.getPerspectiveTransform(source, corners.astype(np.float32))
        frame = cv2.warpPerspective(marker, transform, (640, 480),
                                    flags=cv2.INTER_NEAREST, borderValue=255)
        return frame, corners, rotation, translation

    def test_real_decoder_preserves_id_and_corner_order_after_rotations(self):
        detector = AprilTagDetector(self.config)
        for degrees in (0, 90, 180, 270):
            with self.subTest(degrees=degrees):
                frame, corners, rotation, translation = self.marker_frame(degrees)
                detections = detector.detect(frame)
                self.assertEqual(len(detections), 1)
                result = detections[0]
                self.assertEqual(result.tag_id, 37)
                self.assertEqual(result.family, "tag36h11")
                self.assertEqual(result.pose_status, "ok")
                np.testing.assert_allclose(result.corners_px, corners, atol=1.0)
                np.testing.assert_allclose(result.pose.tag_position_m, translation, atol=0.005)
                np.testing.assert_allclose(result.pose.rotation_tag_to_camera, rotation, atol=0.04)
                expected_block = rotation @ np.array([0, 0, -0.075]) + translation
                np.testing.assert_allclose(result.pose.block_position_m, expected_block, atol=0.006)

    def test_center_is_projected_plane_origin_and_not_corner_average(self):
        frame, corners, rotation, translation = self.marker_frame()
        result = AprilTagDetector(self.config).detect(frame)[0]
        center = cv2.projectPoints(np.zeros((1, 3)), cv2.Rodrigues(rotation)[0], translation,
                                   self.matrix, np.zeros(5))[0].reshape(2)
        np.testing.assert_allclose(result.center_px, center, atol=0.6)
        self.assertGreater(np.linalg.norm(center - corners.mean(axis=0)), 1.0)

    def test_blank_frame_clears_previous_target(self):
        detector = AprilTagDetector(self.config)
        frame = self.marker_frame()[0]
        self.assertTrue(detector.detect(frame))
        self.assertEqual(detector.detect(np.full_like(frame, 255)), [])

    def test_missing_calibration_or_tag_size_produces_pixels_only(self):
        frame = self.marker_frame()[0]
        for field, status in (("calibration", "calibration_missing"),
                              ("tag_size_m", "tag_size_missing")):
            config = deepcopy(self.config)
            if field == "calibration":
                config["camera"][field] = None
            else:
                config[field] = None
            result = AprilTagDetector(config).detect(frame)[0]
            self.assertEqual(result.tag_id, 37)
            self.assertIsNone(result.pose)
            self.assertEqual(result.pose_status, status)

    def test_rejects_mismatched_resolution_and_invalid_frame_formats(self):
        detector = AprilTagDetector(self.config)
        frames = [np.zeros((240, 320), dtype=np.uint8),
                  np.zeros((480, 640), dtype=np.float32),
                  np.zeros((480, 640, 4), dtype=np.uint8),
                  np.zeros((0, 0), dtype=np.uint8), None]
        for frame in frames:
            with self.subTest(shape=getattr(frame, "shape", None)), self.assertRaises(ValueError):
                detector.detect(frame)

    def test_bgr_input_and_annotation_leave_original_unchanged(self):
        frame = cv2.cvtColor(self.marker_frame()[0], cv2.COLOR_GRAY2BGR)
        before = frame.copy()
        detections = AprilTagDetector(self.config).detect(frame)
        annotated = annotate_frame(frame, detections)
        np.testing.assert_array_equal(frame, before)
        self.assertEqual(annotated.shape, frame.shape)
        self.assertFalse(np.array_equal(annotated, frame))
        self.assertEqual(detections[0].tag_id, 37)

    def test_rejected_pose_keeps_decoded_id_and_pixel_corners(self):
        self.config["detector"]["max_reprojection_error_px"] = 1e-7
        result = AprilTagDetector(self.config).detect(self.marker_frame()[0])[0]
        self.assertEqual(result.tag_id, 37)
        self.assertEqual(result.pose_status, "pose_rejected")
        self.assertEqual(len(result.corners_px), 4)
        self.assertIsNone(result.pose)




if __name__ == "__main__":
    unittest.main()
