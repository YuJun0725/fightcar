"""渲染同一立方体两面标签，验证解码→几何→融合→滤波的完整链路。"""

from copy import deepcopy
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from fightcar.vision.config import load_config

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

HAS_VISION = cv2 is not None and hasattr(cv2, "aruco") and hasattr(cv2.aruco, "ArucoDetector")


@unittest.skipUnless(HAS_VISION, "未安装可选 OpenCV/NumPy")
class VisionPipelineTests(unittest.TestCase):
    def setUp(self):
        from fightcar.vision.pipeline import VisionPipeline

        self.pipeline_class = VisionPipeline
        self.config = load_config(ROOT / "config/vision.json")
        self.config["tag_size_m"] = 0.12
        self.config["block_center_offset_m"] = None  # 只使用各面映射，不能偷用全局偏移。
        self.matrix = np.array([[700.0, 0, 320.0], [0, 700.0, 240.0], [0, 0, 1]])
        self.config["camera"]["calibration"] = {
            "image_size": [640, 480], "camera_matrix": self.matrix.tolist(), "dist_coeffs": [0.0] * 5,
        }
        self.config["position_filter"] = {
            "enabled": True, "method": "ema", "alpha": 0.5, "window": 3, "reset_after_s": 0.3,
        }
        self.config["multi_tag_fusion"] = {
            "enabled": True, "min_tags": 2, "max_spread_m": 0.04, "fallback_to_single": True,
            "blocks": [{"block_id": "cube_a", "tags": [
                {"id": 37, "center_offset_m": [0, 0, -0.075]},
                {"id": 38, "center_offset_m": [0, 0, -0.075]},
            ]}],
        }

    def cube_frame(self, center, duplicate_id=False):
        # 明确构造两面几何；不调用被测代码的物体点或中心变换。
        points = np.array([[-0.06, 0.06, 0], [0.06, 0.06, 0],
                           [0.06, -0.06, 0], [-0.06, -0.06, 0]])
        cube_rotation = cv2.Rodrigues(np.array([0.0, 0.62, 0.0]))[0]
        faces = [
            (37, np.diag([1.0, -1.0, -1.0]), [0, 0, -0.075]),
            (37 if duplicate_id else 38, np.array([[0., 0, 1], [0, -1., 0], [1., 0, 0]]),
             [0.075, 0, 0]),
        ]
        image = np.full((480, 640), 255, dtype=np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        for tag_id, face_rotation, face_position in faces:
            rotation = cube_rotation @ face_rotation
            translation = np.asarray(center) + cube_rotation @ np.asarray(face_position)
            corners = cv2.projectPoints(points, cv2.Rodrigues(rotation)[0], translation,
                                       self.matrix, np.zeros(5))[0].reshape(4, 2)
            marker = cv2.aruco.generateImageMarker(dictionary, tag_id, 240)
            source = np.array([[0, 0], [239, 0], [239, 239], [0, 239]], dtype=np.float32)
            homography = cv2.getPerspectiveTransform(source, corners.astype(np.float32))
            warped = cv2.warpPerspective(marker, homography, (640, 480),
                                         flags=cv2.INTER_NEAREST, borderValue=255)
            image = np.minimum(image, warped)
        return image

    def test_two_faces_decode_to_one_center_then_filter_across_frames(self):
        pipeline = self.pipeline_class(self.config)
        self.assertEqual(pipeline.pose_status, "ready")
        first_center, second_center = [-0.03, 0.01, 0.8], [0.03, 0.01, 0.8]
        image = self.cube_frame(first_center)
        untouched = image.copy()
        first = pipeline.detect(image, timestamp_s=1.0)
        np.testing.assert_array_equal(image, untouched)
        self.assertEqual({d.tag_id for d in first.detections}, {37, 38})
        self.assertEqual(len(first.positions), 1)
        result = first.positions[0]
        self.assertEqual(result.target_id, "block:cube_a")
        self.assertEqual(result.kind, "block")
        self.assertEqual(result.source, "multi_tag_fusion")
        self.assertEqual(set(result.tag_ids), {37, 38})
        np.testing.assert_allclose(result.raw_position_m, first_center, atol=0.01)
        np.testing.assert_allclose(result.position_m, result.raw_position_m, atol=1e-12)
        # 原始标签依然是两个不同的表面中心，且全局偏移缺失保持None。
        self.assertTrue(all(d.pose.block_position_m is None for d in first.detections))
        self.assertGreater(np.linalg.norm(np.array(first.detections[0].pose.tag_position_m)
                                          - first.detections[1].pose.tag_position_m), 0.08)
        second = pipeline.detect(self.cube_frame(second_center), timestamp_s=1.05).positions[0]
        np.testing.assert_allclose(second.raw_position_m, second_center, atol=0.01)
        expected = (np.array(result.raw_position_m) + second.raw_position_m) / 2
        np.testing.assert_allclose(second.position_m, expected, atol=1e-12)
        self.assertEqual(second.filter_method, "ema")

    def test_disabling_fusion_keeps_each_tag_and_disabling_filter_keeps_current_position(self):
        self.config["multi_tag_fusion"]["enabled"] = False
        self.config["position_filter"]["enabled"] = False
        pipeline = self.pipeline_class(self.config)
        result = pipeline.detect(self.cube_frame([0.0, 0.0, 0.8]), timestamp_s=1.0)
        self.assertEqual(len(result.positions), 2)
        raw = {d.tag_id: d.pose.tag_position_m for d in result.detections}
        for position in result.positions:
            self.assertEqual(position.kind, "tag")
            self.assertEqual(position.filter_method, "none")
            self.assertEqual(position.position_m, raw[position.tag_ids[0]])
            self.assertEqual(position.raw_position_m, position.position_m)

    def test_empty_frame_has_no_stale_position_and_reset_discards_history(self):
        pipeline = self.pipeline_class(self.config)
        pipeline.detect(self.cube_frame([-0.03, 0.0, 0.8]), timestamp_s=1.0)
        blank = pipeline.detect(np.full((480, 640), 255, dtype=np.uint8), timestamp_s=1.05)
        self.assertEqual(blank.detections, [])
        self.assertEqual(blank.positions, [])
        pipeline.reset()
        result = pipeline.detect(self.cube_frame([0.03, 0.0, 0.8]), timestamp_s=1.1).positions[0]
        self.assertEqual(result.position_m, result.raw_position_m)

    def test_duplicate_ids_keep_raw_detections_but_never_produce_a_fused_identity(self):
        pipeline = self.pipeline_class(self.config)
        result = pipeline.detect(self.cube_frame([0.0, 0.0, 0.8], duplicate_id=True), timestamp_s=1.0)
        self.assertEqual([d.tag_id for d in result.detections], [37, 37])
        self.assertEqual(result.positions, [])
        self.assertTrue(result.warnings)

    def test_unmeasured_camera_still_only_reports_pixels_with_processing_enabled(self):
        image = self.cube_frame([0.0, 0.0, 0.8])
        for missing in ("calibration", "tag_size_m"):
            config = deepcopy(self.config)
            if missing == "calibration":
                config["camera"][missing] = None
            else:
                config[missing] = None
            with self.subTest(missing=missing):
                result = self.pipeline_class(config).detect(image, timestamp_s=1.0)
                self.assertEqual(len(result.detections), 2)
                self.assertTrue(all(d.pose is None for d in result.detections))
                self.assertEqual(result.positions, [])


if __name__ == "__main__":
    unittest.main()
