"""Exercise command ownership and re-entry without opening real hardware."""

from pathlib import Path
import sys
from threading import get_ident
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from fightcar.edge_stop import STOP
from fightcar.match_platform import PLATFORM_DROPPED, run_platform
from fightcar.match_run import run_flow
from fightcar.models import WheelCommand


FORWARD = WheelCommand(300, 300)
REVERSE = WheelCommand(-450, -450)


class FakePlatform:
    def __init__(self, *, falls=False):
        self.tick = 0
        self.hit_at = None
        self.falls = falls
        self.commands = []
        self.control_thread = get_ident()
        self.rounds = 0

    def clock(self):
        return self.tick / 1000

    def sleep(self, seconds):
        self.tick += max(1, round(seconds * 1000))
        # Yield to the task thread while the sensor and action clocks stay deterministic.
        time.sleep(0.001)
        if self.tick > 4000:
            raise AssertionError("platform run did not finish")

    def ADC_Get_All_Channel(self):
        assert get_ident() == self.control_thread
        value = 700
        if self.falls and self.hit_at is not None and 40 <= self.tick - self.hit_at < 140:
            value = 200
        return (0,) * 7 + (value, value, 0)

    def ADC_IO_GetAllInputLevel(self):
        assert get_ident() == self.control_thread
        pins = [0] * 8
        if self.hit_at is not None and 0 <= self.tick - self.hit_at <= 400:
            pins[1] = pins[2] = 1
        return pins

    def apply(self, wheels, *, stop_before_reverse=True):
        assert get_ident() == self.control_thread
        self.commands.append((self.tick, wheels, stop_before_reverse))
        if wheels == FORWARD and self.hit_at is None:
            self.hit_at = self.tick + 550
        return True

    def play(self, apply, sleep, *, excluded, on_push, on_target):
        assert get_ident() != self.control_thread
        self.rounds += 1
        if self.rounds > 1:
            apply(FORWARD)
            return True, "task resumed", None
        try:
            apply(FORWARD)
            if self.falls:
                # The sensors must continue running while the task is asleep.
                sleep(2)
            while True:
                apply(FORWARD)
                sleep(0.001)
        finally:
            apply(STOP)

    def run(self):
        cfg = {"front_adc": 7, "rear_adc": 8, "speed": 450,
               "rear_photo": {"left_io": 6, "right_io": 4}, "drive": {"reverse": False}}
        return run_platform(self, cfg, self.apply, self.play, clock=self.clock,
                            sleep=self.sleep, log=lambda _: None)


class MatchPlatformTests(unittest.TestCase):
    def test_edge_takes_over_then_starts_a_new_task(self):
        platform = FakePlatform()
        self.assertEqual(platform.run(), (True, "task resumed"))
        self.assertEqual(platform.rounds, 2)
        after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
        self.assertEqual(after_hit[0][1:], (REVERSE, False))
        self.assertIn((REVERSE, True), [entry[1:] for entry in after_hit])
        resumed_at = next(i for i, (_, wheels, _) in enumerate(after_hit) if wheels == FORWARD)
        self.assertEqual(after_hit[resumed_at - 1][1], STOP)
        self.assertEqual(after_hit[-1][1], STOP)

    def test_drop_cancels_edge_recovery_while_task_is_asleep(self):
        platform = FakePlatform(falls=True)
        completed, reason = platform.run()
        self.assertIsNone(completed)
        self.assertIn("确认掉台", reason)
        self.assertEqual(platform.rounds, 1)
        after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
        self.assertEqual(after_hit[0][1:], (REVERSE, False))
        self.assertNotIn((REVERSE, True), [entry[1:] for entry in after_hit])
        self.assertEqual(after_hit[-1][1], STOP)

    def test_reentry_requires_platform_confirmation_before_play_restarts(self):
        for final_state, expected in (("on", ["check", "push", "enter", "check", "push"]),
                                      ("below", ["check", "push", "enter", "check"])):
            with self.subTest(final_state=final_state):
                calls = []
                states = iter(["on", final_state])
                results = iter([PLATFORM_DROPPED, 0])

                def record(action, values):
                    calls.append(action)
                    return next(values)

                success, _ = run_flow(lambda: record("check", states),
                                      lambda: record("enter", iter([0])),
                                      lambda: record("push", results), lambda _: None,
                                      start_on_platform=True)
                self.assertEqual(success, final_state == "on")
                self.assertEqual(calls, expected)
