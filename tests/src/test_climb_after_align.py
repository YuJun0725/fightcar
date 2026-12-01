import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "src"))

from fightcar.climb_after_align import (
    TURNAROUND_SETTLE_S, RearAlignmentCurve, climb_backwards, load, load_alignment, run,
)
from fightcar.models import WheelCommand


class ClimbAfterAlignTests(unittest.TestCase):
    def setUp(self):
        self.config = load(PROJECT / "config" / "climb_after_align.json")
        self.now = 0.0
        self.outputs = []

    def advance(self, duration):
        self.now += duration

    def apply(self, wheels):
        self.outputs.append(wheels)
        return True

    def climb(self, read_gray, apply=None):
        return climb_backwards(
            read_gray, apply or self.apply, self.config,
            clock=lambda: self.now, sleep=self.advance, log=lambda _: None,
        )

    def test_moves_backwards_until_two_sensors_see_platform(self):
        def read():
            if self.now < 0.15:
                return 514, 260
            if self.now < 0.3:
                return 510, 1500
            return 1976, 1645

        self.assertEqual(self.climb(read), (1976, 1645))
        first_stop = self.outputs.index(WheelCommand())
        speed = self.config["climb_speed"]
        self.assertEqual(set(self.outputs[:first_stop]), {WheelCommand(-speed, -speed)})
        self.assertEqual(set(self.outputs[first_stop:]), {WheelCommand()})
        self.assertGreaterEqual(self.now, 0.6)

    def test_initial_gray_suggesting_platform_refuses_motion(self):
        for gray in ((1976, 1645), (514, 1500), (1100, 400)):
            with self.subTest(gray=gray), self.assertRaises(ValueError):
                self.climb(lambda: gray)
        self.assertEqual(self.outputs, [])

    def test_only_one_sensor_high_reaches_reverse_timeout(self):
        with self.assertRaisesRegex(TimeoutError, "倒车超时"):
            self.climb(lambda: (514, 260) if self.now < 0.15 else (1400, 260))
        self.assertEqual(self.outputs[-1], WheelCommand())

    def test_brief_dual_rise_stops_without_resuming(self):
        def read():
            return (2000, 1600) if 0.2 <= self.now < 0.24 else (514, 260)

        with self.assertRaisesRegex(TimeoutError, "未能稳定确认"):
            self.climb(read)
        first_stop = self.outputs.index(WheelCommand())
        self.assertGreater(first_stop, 0)
        self.assertEqual(set(self.outputs[first_stop:]), {WheelCommand()})

    def test_confirmation_waits_until_both_stop_commands_are_sent(self):
        first_stop_at = None

        def apply(wheels):
            nonlocal first_stop_at
            self.apply(wheels)
            if wheels != WheelCommand():
                return True
            if first_stop_at is None:
                first_stop_at = self.now
            return self.now >= first_stop_at + 0.2

        self.climb(lambda: (514, 260) if self.now < 0.2 else (1976, 1645), apply)
        self.assertIsNotNone(first_stop_at)
        self.assertGreaterEqual(self.now, first_stop_at + 0.2 + self.config["confirm_s"])

    def test_alignment_timeout_never_hands_control_to_reverse(self):
        alignment = load_alignment(PROJECT / "config/align_test.json")
        curve = RearAlignmentCurve(alignment["rear_alignment_curve"])
        with patch("fightcar.climb_after_align.spin_until_aligned", side_effect=TimeoutError("摆正超时")):
            with self.assertRaisesRegex(TimeoutError, "摆正超时"):
                run(lambda: (514, 260), lambda: None, self.apply, alignment, self.config, curve,
                    read_retreat=lambda: (50, 20, (514, 260)), clock=lambda: self.now, sleep=self.advance)
        self.assertEqual(self.outputs, [])

    def test_runup_reverses_only_after_stop_has_drained_and_settled(self):
        alignment = load_alignment(PROJECT / "config/align_test.json")
        curve = RearAlignmentCurve(alignment["rear_alignment_curve"])
        move_away, charge = WheelCommand(-180, -180), WheelCommand(1023, 1023)
        move_at = stop_at = charge_at = None
        stopped_distance = None

        def apply(wheels):
            nonlocal move_at, stop_at, charge_at, stopped_distance
            self.apply(wheels)
            if wheels == move_away and move_at is None:
                move_at = self.now
            if wheels == WheelCommand() and move_at is not None:
                if stop_at is None:
                    stop_at = self.now
                    stopped_distance = (stop_at - move_at) * 32
                return self.now - stop_at >= .12
            if wheels == charge and charge_at is None:
                charge_at = self.now
            return True

        def read_retreat():
            distance = (stopped_distance if stopped_distance is not None else
                        0 if move_at is None else (self.now - move_at) * 32)
            return 55 - distance, 20 + distance, (514, 260)

        def read_gray():
            return (1976, 1645) if charge_at is not None and self.now - charge_at > .15 else (514, 260)

        with patch("fightcar.climb_after_align.spin_until_aligned", return_value=SimpleNamespace(difference=0)):
            gray = run(read_gray, lambda: None, apply, alignment, self.config, curve,
                       read_retreat=read_retreat, clock=lambda: self.now, sleep=self.advance, log=lambda _: None)
        self.assertEqual(gray, (1976, 1645))
        self.assertEqual(self.outputs[0], move_away)
        self.assertGreaterEqual(stopped_distance, self.config["retreat_cm"])
        self.assertGreaterEqual(charge_at - stop_at, .12 + TURNAROUND_SETTLE_S)
        self.assertEqual(self.outputs[-1], WheelCommand())

    def test_front_clearance_failure_prevents_charging(self):
        alignment = load_alignment(PROJECT / "config/align_test.json")

        def read_retreat():
            front = 40 if self.now < .21 else self.config["retreat_front_min_cm"]
            return front, 20, (514, 260)

        with self.assertRaisesRegex(ValueError, "前方余量不足"):
            run(lambda: (514, 260), None, self.apply, alignment, self.config, None,
                read_retreat=read_retreat, clock=lambda: self.now, sleep=self.advance, log=lambda _: None)
        self.assertIn(WheelCommand(-180, -180), self.outputs)
        self.assertEqual(self.outputs[-1], WheelCommand())
        self.assertNotIn(WheelCommand(1023, 1023), self.outputs)

    def test_legacy_config_needs_confirmed_drive_mapping_for_new_runup(self):
        old = dict(self.config, climb_speed=350)
        old.pop("drive_reverse")
        old.pop("retreat_cm")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "climb.json"
            path.write_text(json.dumps(old), encoding="utf-8")
            self.assertEqual(load(path)["retreat_cm"], 0)
            with self.assertRaisesRegex(ValueError, "drive_reverse"):
                load(path, retreat_override=10)


if __name__ == "__main__":
    unittest.main()
