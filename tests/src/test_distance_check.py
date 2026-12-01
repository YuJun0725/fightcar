"""双前距离显示使用独立标定，超量程时清除旧配对窗口。"""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from fightcar import corner_entry as c
from fightcar.distance_check import FrontDistances


class DistanceCheckTests(unittest.TestCase):
    def setUp(self):
        self.alignment = c.align.load(ROOT / "config/align_test.json")
        self.ascent = c.climb.load(ROOT / "config/climb_after_align.json")
        self.cfg = c.load(ROOT / "config/corner_entry.json", self.alignment, self.ascent)

    def test_every_paired_calibration_position_returns_equal_distances(self):
        class Board:
            adc = [0]*10
            def ADC_Get_All_Channel(self):
                return self.adc
        up = Board()
        read = c.range_reader(up, self.cfg, self.alignment, self.ascent)
        left = self.cfg["calibration_overrides"]["low_left"]
        right = self.cfg["calibration_overrides"]["low_right"]
        right_points = {position: adc for adc, position in right["points"]}
        for adc, position in left["points"]:
            up.adc[1], up.adc[2] = int(adc), int(right_points[position])
            frame = read()
            self.assertAlmostEqual(frame.cm["low_left"], 41 - position)
            self.assertAlmostEqual(frame.cm["low_left"], frame.cm["low_right"])

    def test_invalid_current_frame_clears_history_and_does_not_report_old_difference(self):
        display = FrontDistances(self.cfg, 5)
        good = c.Frame(dict(low_left=20., low_right=24.), (600,600),
                       (1000,500,0,0,0,0), range_status=dict(low_left="已标定",low_right="已标定"))
        line = display.update(good)
        self.assertIn("右减左=+4.00cm", line)
        self.assertIn("差值超出容差", line)
        bad = c.Frame(dict(low_left=None,low_right=24.), (600,600),
                      (10,500,0,0,0,0), range_status=dict(low_left="标定范围外",low_right="已标定"))
        self.assertIn("距离差待有效双路读数", display.update(bad))
        self.assertEqual(len(display.samples), 0)
        good.cm.update(low_left=25.,low_right=25.)
        self.assertIn("中值 左=25.00cm 右=25.00cm", display.update(good))


if __name__ == "__main__":
    unittest.main()
