"""视觉位置滤波/融合参数与旧配置兼容；无相机或电机操作。"""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.vision.config import (
    load_config, multi_tag_fusion_config, position_filter_config, validate_config,
)


def old_config():
    config = json.loads((ROOT / "config/vision.json").read_text(encoding="utf-8-sig"))
    config.pop("position_filter", None)
    config.pop("multi_tag_fusion", None)
    return config


def block(block_id="cube", ids=(1, 2)):
    return {"block_id": block_id,
            "tags": [{"id": tag_id, "center_offset_m": [0.0, 0.0, -0.075]} for tag_id in ids]}


class ProcessingConfigurationTests(unittest.TestCase):
    def test_old_config_stays_unchanged_and_defaults_are_disabled(self):
        config = old_config()
        before = deepcopy(config)
        validate_config(config)
        self.assertFalse(position_filter_config(config)["enabled"])
        self.assertEqual(position_filter_config(config)["method"], "ema")
        self.assertFalse(multi_tag_fusion_config(config)["enabled"])
        self.assertEqual(multi_tag_fusion_config(config)["blocks"], [])
        self.assertEqual(config, before)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "old.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            self.assertEqual(load_config(path), before)

    def test_project_config_leaves_optional_processing_disabled(self):
        config = load_config(ROOT / "config/vision.json")
        self.assertFalse(position_filter_config(config)["enabled"])
        self.assertFalse(multi_tag_fusion_config(config)["enabled"])
        self.assertEqual(multi_tag_fusion_config(config)["blocks"], [])

    def test_partial_sections_merge_without_aliasing_input_or_defaults(self):
        config = old_config()
        config["position_filter"] = {"enabled": True, "method": "mean"}
        config["multi_tag_fusion"] = {"blocks": [block()]}
        before = deepcopy(config)
        filtered = position_filter_config(config)
        fused = multi_tag_fusion_config(config)
        self.assertEqual(filtered["window"], 3)
        self.assertEqual(fused["min_tags"], 2)
        filtered["alpha"] = 1.0
        fused["blocks"][0]["tags"][0]["center_offset_m"][2] = -1.0
        self.assertEqual(config, before)
        self.assertEqual(multi_tag_fusion_config(config)["blocks"][0]["tags"][0]["center_offset_m"][2], -0.075)
        empty = multi_tag_fusion_config(old_config())
        empty["blocks"].append(block())
        self.assertEqual(multi_tag_fusion_config(old_config())["blocks"], [])

    def test_filter_modes_and_parameter_boundaries(self):
        config = old_config()
        for method, window in (("ema", 1), ("mean", 2), ("median", 1), ("median", 31)):
            config["position_filter"] = {"enabled": True, "method": method, "window": window, "alpha": 1.0}
            validate_config(config)
            self.assertEqual(position_filter_config(config)["window"], window)

    def test_invalid_filter_fields_are_rejected_even_when_disabled(self):
        cases = [
            ("enabled", 1), ("enabled", "false"), ("enabled", None),
            ("method", "none"), ("method", []),
            ("window", True), ("window", 0), ("window", 32), ("window", 3.0),
            ("alpha", True), ("alpha", 0), ("alpha", 1.1), ("alpha", float("nan")),
            ("reset_after_s", 0), ("reset_after_s", -1),
            ("reset_after_s", float("inf")), ("reset_after_s", True),
            ("typo", 3),
        ]
        for name, value in cases:
            config = old_config()
            config["position_filter"] = {name: value}
            with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                validate_config(config)
        config["position_filter"] = {"method": "median", "window": 2}
        with self.assertRaises(ValueError):
            position_filter_config(config)

    def test_fusion_requires_mapping_but_not_ready_camera_calibration(self):
        config = old_config()
        config.update(tag_size_m=None, block_center_offset_m=None)
        config["camera"]["calibration"] = None
        config["multi_tag_fusion"] = {"enabled": True}
        with self.assertRaisesRegex(ValueError, "blocks"):
            validate_config(config)
        config["multi_tag_fusion"]["blocks"] = [block(ids=(1,))]
        validate_config(config)
        self.assertTrue(multi_tag_fusion_config(config)["fallback_to_single"])
        self.assertIsNone(config["camera"]["calibration"])
        self.assertIsNone(config["tag_size_m"])

    def test_tag_ids_follow_dictionary_ranges(self):
        config = old_config()
        for family, count in (("tag16h5", 30), ("tag25h9", 35), ("tag36h10", 2320), ("tag36h11", 587)):
            config["family"] = family
            config["multi_tag_fusion"] = {"enabled": True, "blocks": [block(ids=(0, count - 1))]}
            validate_config(config)
            config["multi_tag_fusion"]["blocks"][0]["tags"][1]["id"] = count
            with self.subTest(family=family), self.assertRaises(ValueError):
                validate_config(config)

    def test_fusion_scalar_and_container_parameters_are_checked(self):
        for name, value in (
            ("enabled", 1), ("fallback_to_single", "true"), ("fallback_to_single", 0),
            ("min_tags", 1), ("min_tags", 7), ("min_tags", True), ("min_tags", 2.0),
            ("max_spread_m", 0), ("max_spread_m", -0.1), ("max_spread_m", True),
            ("same_id_max_spread_m", 0), ("same_id_max_spread_m", True),
            ("same_id_max_spread_m", float("inf")),
            ("max_spread_m", float("nan")), ("max_spread_m", float("inf")),
            ("blocks", {}), ("blocks", None), ("blocks", ()), ("unknown", 1),
        ):
            config = old_config()
            config["multi_tag_fusion"] = {name: value}
            with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                validate_config(config)
        for section in ("position_filter", "multi_tag_fusion"):
            for value in (None, [], True, "disabled"):
                config = old_config()
                config[section] = value
                with self.subTest(section=section, value=value), self.assertRaises(ValueError):
                    validate_config(config)

    def test_duplicate_ids_and_invalid_geometry_are_rejected(self):
        cases = [
            [block("cube"), block("cube", (3,))],
            [block("a"), block("b", (2,))],
            [block(ids=(1, 1))],
            [block(block_id=" ")], [block(block_id=1)], [block(ids=())],
            [block(ids=tuple(range(7)))],
            [{"block_id": "cube", "tags": "1,2"}],
            [{"block_id": "cube", "tags": [{}]}],
            [{"block_id": "cube", "tags": [dict(id=1, center_offset_m=[0, 0])]}],
            [{"block_id": "cube", "tags": [dict(id=1, center_offset_m=[0, float("nan"), 0])]}],
            [{"block_id": "cube", "tags": [dict(id=1, center_offset_m=[0, True, 0])]}],
            [{"block_id": "cube", "tags": [dict(id=-1, center_offset_m=[0, 0, 0])]}],
            [{"block_id": "cube", "tags": [dict(id=True, center_offset_m=[0, 0, 0])]}],
            [{"block_id": "cube", "tags": [dict(id=1.0, center_offset_m=[0, 0, 0])]}],
            [{"block_id": "cube", "tags": [dict(id=1, center_offset_m=None)]}],
            [dict(block(), unused="bad")],
            [{"block_id": "cube", "tags": [dict(id=1, center_offset_m=[0, 0, 0], extra=0)]}],
        ]
        for blocks in cases:
            config = old_config()
            config["multi_tag_fusion"] = {"blocks": blocks}
            with self.subTest(blocks=blocks), self.assertRaises(ValueError):
                validate_config(config)

    def test_configuration_import_needs_no_vision_packages(self):
        script = (
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "from fightcar.vision.config import load_config, position_filter_config, multi_tag_fusion_config; "
            "config = load_config(sys.argv[2]); "
            "assert not position_filter_config(config)['enabled']; "
            "assert not multi_tag_fusion_config(config)['enabled']; "
            "assert 'cv2' not in sys.modules and 'numpy' not in sys.modules"
        )
        result = subprocess.run([sys.executable, "-S", "-c", script,
                                 str(ROOT / "src"), str(ROOT / "config/vision.json")],
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)

    @unittest.skipUnless(importlib.util.find_spec("cv2") and importlib.util.find_spec("numpy"),
                         "未安装可选 OpenCV/NumPy")
    def test_camera_calibration_preserves_optional_processing_configuration(self):
        from desktop.calibration import apply_calibration
        config = old_config()
        config["position_filter"] = {"enabled": True, "method": "median", "window": 5}
        config["multi_tag_fusion"] = {"enabled": True, "blocks": [block()]}
        result = {"calibration": {
            "image_size": [640, 480],
            "camera_matrix": [[700, 0, 320], [0, 710, 240], [0, 0, 1]],
            "dist_coeffs": [0.0] * 5,
        }}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "vision.json"
            original = json.dumps(config).encode("utf-8")
            path.write_bytes(original)
            backup = apply_calibration(path, result, camera_source=2)
            updated = load_config(path)
            self.assertEqual(backup.read_bytes(), original)
            self.assertEqual(updated["position_filter"], config["position_filter"])
            self.assertEqual(updated["multi_tag_fusion"], config["multi_tag_fusion"])
            self.assertEqual(updated["camera"]["calibration"], result["calibration"])


if __name__ == "__main__":
    unittest.main()
