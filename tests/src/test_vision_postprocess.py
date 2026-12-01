"""位置历史和融合异常路径；纯Python合成观测，不打开相机。"""
from copy import deepcopy
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from fightcar.vision.config import load_config
from fightcar.vision.postprocess import PositionProcessor


def detection(tag_id, x, error=0.0, block=None, rotation=None):
    return NS(tag_id=tag_id, family="tag36h11", pose=NS(
        tag_position_m=(x, 0., 1.), block_position_m=block,
        rotation_tag_to_camera=rotation or ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
        reprojection_error_px=error))


class PositionProcessingTests(unittest.TestCase):
    def config(self, method="ema", fusion=False):
        config = load_config(ROOT / "config/vision.json")
        config["position_filter"] = dict(enabled=True, method=method, alpha=0.5,
                                          window=3, reset_after_s=0.3)
        config["multi_tag_fusion"] = dict(enabled=fusion, min_tags=2, max_spread_m=0.08,
            fallback_to_single=True, blocks=[dict(block_id="a", tags=[
                dict(id=i, center_offset_m=[0, 0, -0.075]) for i in (1, 2, 3)])])
        return config

    def test_causal_filters_warm_up_and_impulse(self):
        for method, expected in (("ema", [0, 1.5, .75]), ("mean", [0, 1.5, 1]),
                                 ("median", [0, 1.5, 0])):
            processor = PositionProcessor(self.config(method))
            actual = [processor.process([detection(1, value)], i * .05).positions[0].position_m[0]
                      for i, value in enumerate((0, 3, 0))]
            self.assertEqual(actual, expected)

    def test_identity_isolation_and_kind_change(self):
        processor = PositionProcessor(self.config())
        processor.process([detection(1, 0), detection(2, 10)], 1.)
        result = processor.process([detection(2, 12), detection(1, 2)], 1.1)
        self.assertEqual([p.position_m[0] for p in result.positions], [11, 1])
        changed = processor.process([detection(1, 2, block=(8, 0, 1))], 1.2).positions[0]
        self.assertEqual(changed.position_m, (8, 0, 1))

    def test_long_gap_clock_rewind_and_reset_discard_history(self):
        for stamp in (1.4, 1., .5):
            processor = PositionProcessor(self.config())
            processor.process([detection(1, 0)], 1.)
            self.assertEqual(processor.process([detection(1, 4)], stamp).positions[0].position_m[0], 4)
        processor.reset()
        self.assertFalse(processor.history)

    def test_missing_pose_and_empty_frame_do_not_repeat_output_and_expire(self):
        processor = PositionProcessor(self.config())
        processor.process([detection(1, 0)], 1.)
        invalid = detection(1, 1)
        invalid.pose = None
        self.assertEqual(processor.process([invalid], 1.1).positions, [])
        self.assertEqual(processor.process([], 1.5).positions, [])
        self.assertFalse(processor.history)

    def test_fusion_consensus_rejects_outlier_and_keeps_input(self):
        config = self.config(fusion=True)
        observations = [detection(1, 0, error=0), detection(2, .04, error=1), detection(3, 1)]
        untouched = deepcopy(observations)
        result = PositionProcessor(config).process(observations, 1.)
        point = result.positions[0]
        self.assertEqual(point.tag_ids, (1, 2))
        self.assertEqual(point.rejected_tag_ids, (3,))
        self.assertAlmostEqual(point.raw_position_m[0], .04 / 3)
        self.assertAlmostEqual(point.raw_position_m[2], .925)
        self.assertEqual(point.source, "multi_tag_fusion")
        self.assertEqual(observations, untouched)

    def test_single_face_and_conflicts_obey_fallback(self):
        for observations in ([detection(1, 0)], [detection(1, 0, 1), detection(2, 1, 0)]):
            for fallback in (True, False):
                config = self.config(fusion=True)
                config["multi_tag_fusion"]["fallback_to_single"] = fallback
                result = PositionProcessor(config).process(observations, 1.)
                self.assertEqual(len(result.positions), int(fallback))
                self.assertTrue(result.warnings)
                if fallback:
                    self.assertEqual(result.positions[0].source, "single_tag")
                    self.assertEqual(result.positions[0].tag_ids, (observations[-1].tag_id,))

    def test_same_block_changed_face_keeps_history_but_other_blocks_are_independent(self):
        config = self.config(fusion=True)
        config["multi_tag_fusion"]["blocks"].append(dict(block_id="b", tags=[
            dict(id=4, center_offset_m=[0, 0, -.075])]))
        processor = PositionProcessor(config)
        processor.process([detection(1, 0)], 1.)
        result = processor.process([detection(2, 2), detection(4, 10)], 1.1)
        by_id = {p.target_id: p.position_m[0] for p in result.positions}
        self.assertEqual(by_id, {"block:a": 1, "block:b": 10})

    def test_duplicate_id_invalidates_whole_affected_block_and_history(self):
        processor = PositionProcessor(self.config(fusion=True))
        processor.process([detection(1, 0)], 1.)
        result = processor.process([detection(1, 0), detection(1, 2), detection(2, 1)], 1.1)
        self.assertEqual(result.positions, [])
        self.assertTrue(result.warnings)
        self.assertEqual(processor.process([detection(2, 4)], 1.2).positions[0].position_m[0], 4)

    def test_adjacent_faces_with_same_id_report_one_center_and_keep_history(self):
        config = self.config()
        config["multi_tag_fusion"]["same_id_max_spread_m"] = .03
        processor = PositionProcessor(config)
        front = detection(0, 0, error=1, block=(0, 0, 1))
        side = detection(0, .015, block=(.015, 0, 1),
                         rotation=((0, 0, 1), (0, 1, 0), (-1, 0, 0)))
        single, = processor.process([front], 1.).positions
        result = processor.process([side, front], 1.1)
        fused, = result.positions
        self.assertEqual(result.warnings, ())
        self.assertEqual(fused.target_id, single.target_id)
        self.assertEqual((fused.kind, fused.source, fused.tag_ids), ("block", "same_id_fusion", (0, 0)))
        self.assertAlmostEqual(fused.raw_position_m[0], .01)
        self.assertAlmostEqual(fused.position_m[0], .005)
        single, = processor.process([front], 1.2).positions
        self.assertAlmostEqual(single.position_m[0], .0025)

    def test_duplicate_id_requires_close_centers_and_perpendicular_valid_faces(self):
        config = self.config()
        config["multi_tag_fusion"]["same_id_max_spread_m"] = .03
        front = detection(0, 0, block=(0, 0, 1))
        side = ((0, 0, 1), (0, 1, 0), (-1, 0, 0))
        cases = (
            detection(0, .12, block=(.12, 0, 1), rotation=side),
            detection(0, .015, block=(.015, 0, 1)),
            NS(tag_id=0, family="tag36h11", pose=None),
        )
        for other in cases:
            with self.subTest(other=other):
                result = PositionProcessor(config).process([front, other], 1.)
                self.assertEqual(result.positions, [])
                self.assertTrue(result.warnings)

        compatible = detection(0, .015, block=(.015, 0, 1), rotation=side)
        config["multi_tag_fusion"]["same_id_max_spread_m"] = None
        self.assertEqual(PositionProcessor(config).process([front, compatible], 1.).positions, [])

    def test_disabled_features_preserve_current_values_and_unmapped_is_separate(self):
        config = self.config(fusion=True)
        config["position_filter"]["enabled"] = False
        processor = PositionProcessor(config)
        result = processor.process([detection(1, 0), detection(2, .01), detection(40, 10)], 1.)
        self.assertEqual(len(result.positions), 2)
        for item in result.positions:
            self.assertEqual(item.position_m, item.raw_position_m)
            self.assertEqual(item.filter_method, "none")
        config["multi_tag_fusion"]["enabled"] = False
        result = PositionProcessor(config).process([detection(1, 0), detection(2, .01)], 1.)
        self.assertEqual(len(result.positions), 2)
        self.assertTrue(all(p.kind == "tag" for p in result.positions))

    def test_invalid_positions_times_and_history_window(self):
        processor = PositionProcessor(self.config("mean"))
        for timestamp in (float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                processor.process([], timestamp)
        self.assertEqual(processor.process([detection(1, float("nan"))], 1.).positions, [])
        for i in range(100):
            processor.process([detection(1, i)], 2 + i * .01)
        self.assertEqual(len(next(iter(processor.history.values()))[2]), 3)


if __name__ == "__main__":
    unittest.main()
