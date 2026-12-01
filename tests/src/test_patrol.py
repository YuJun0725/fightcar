"""用虚拟时钟验证巡逻的轮控时序和退出条件。"""

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.edge_stop import STOP, load as load_edge_config
from fightcar.models import WheelCommand
from fightcar.patrol import STOP_SETTLE_S, load_config, run_patrol


class PatrolTests(unittest.TestCase):
    def setUp(self):
        self.edge = load_edge_config(ROOT / "config/edge_stop.json", backward=True)
        self.cfg = load_config(ROOT / "config/patrol.json", self.edge, turn_override=.5)
        self.now = 0.
        self.ready_delay = .10
        self.commands = []
        self.dark = False
        self.still_dark = False
        self.backoff_clears = True
        self.straight = WheelCommand(self.edge["speed"], self.edge["speed"])
        backoff = self.cfg["backoff_speed"]
        self.backoff = WheelCommand(-backoff, -backoff)
        turn = self.cfg["turn_speed"]
        self.turn = WheelCommand(turn, -turn)
        self.loop = [STOP, self.straight, STOP, self.backoff, STOP, self.turn, STOP]

    def sleep(self, duration):
        self.now += duration
        if self.now > 8:
            self.fail("巡逻未按虚拟场景结束")

    def apply(self, wheels):
        if not self.commands or wheels != self.commands[-1][1]:
            self.commands.append((self.now, wheels))
        return self.now - self.commands[-1][0] >= self.ready_delay

    def read_gray(self):
        if self.commands:
            since, wheels = self.commands[-1]
            elapsed = self.now - since
            if wheels == self.straight and elapsed >= .25:
                self.dark = True
            if wheels == self.backoff and elapsed >= .2 and self.backoff_clears:
                self.dark = False
            if wheels == self.turn and self.still_dark:
                self.dark = True
        return (self.cfg["front_edge_threshold"] if self.dark else 1300), 800

    def run_trial(self, *, read_gray=None, read_photo=None, read_front_photo=None, turn_limit=None):
        safe = 1 - self.edge["rear_photo"]["active_level"]
        return run_patrol(self.cfg, self.edge, read_gray or self.read_gray,
                          read_photo or (lambda: (safe, safe)), self.apply,
                          read_front_photo=read_front_photo,
                          clock=lambda: self.now, sleep=self.sleep, log=lambda _: None,
                          turn_limit=turn_limit)

    def test_repeats_only_after_stop_confirmation_and_full_turn(self):
        self.assertIsNone(self.run_trial(turn_limit=2))
        commands = [wheels for _, wheels in self.commands]
        self.assertEqual(commands, self.loop + self.loop[1:])
        for index in (2, 8):
            brake_at, backoff_at, backoff_stop_at, turn_at, turn_stop_at = [
                stamp for stamp, _ in self.commands[index:index + 5]
            ]
            self.assertGreaterEqual(backoff_at - brake_at, self.ready_delay + STOP_SETTLE_S)
            self.assertGreaterEqual(backoff_stop_at - backoff_at, self.ready_delay + self.cfg["backoff_s"])
            self.assertGreaterEqual(turn_at - backoff_stop_at, self.ready_delay + STOP_SETTLE_S)
            self.assertGreaterEqual(turn_stop_at - turn_at, self.ready_delay + self.cfg["turn_s"])
            self.assertLess(turn_stop_at - turn_at, self.ready_delay + self.cfg["turn_s"] + .05)
        self.assertGreaterEqual(self.commands[7][0] - self.commands[6][0],
                                self.ready_delay + STOP_SETTLE_S + self.edge["arm_confirm_s"])

    def test_does_not_restart_when_front_probe_remains_in_dark_zone(self):
        self.still_dark = True
        self.assertIn("台面灰度未稳定达标", self.run_trial())
        self.assertEqual([wheels for _, wheels in self.commands], self.loop)

    def test_rear_photo_interrupts_backoff_before_turn(self):
        active = self.edge["rear_photo"]["active_level"]
        safe = 1 - active

        def read_photo():
            backing = self.commands and self.commands[-1][1] == self.backoff
            return (safe, active) if backing else (safe, safe)

        self.assertIn("后光电触边", self.run_trial(read_photo=read_photo))
        self.assertEqual([wheels for _, wheels in self.commands], self.loop[:5])
        self.assertLess(self.commands[-1][0] - self.commands[-2][0], self.cfg["backoff_s"])

    def test_does_not_turn_when_backoff_leaves_front_in_dark_zone(self):
        self.backoff_clears = False
        self.assertIn("倒车后仍靠近台边", self.run_trial())
        self.assertEqual([wheels for _, wheels in self.commands], self.loop[:5])

    def test_front_photo_drives_recovery_and_requires_clearance_before_turn(self):
        for clears in (True, False):
            with self.subTest(clears=clears):
                self.now = 0.0
                self.commands.clear()
                self.dark = False
                self.backoff_clears = clears

                def read_gray():
                    self.read_gray()
                    return 750, 800

                result = self.run_trial(read_gray=read_gray, read_front_photo=lambda: (0, int(self.dark)),
                                        turn_limit=1)
                if clears:
                    self.assertIsNone(result)
                    self.assertEqual([wheels for _, wheels in self.commands], self.loop)
                else:
                    self.assertIn("倒车后仍靠近台边 · 前光电触边", result)
                    self.assertEqual([wheels for _, wheels in self.commands], self.loop[:5])

    def test_rear_checks_pause_during_turn_and_until_stop_settles(self):
        active = self.edge["rear_photo"]["active_level"]
        safe = 1 - active

        def turning():
            if not self.commands:
                return False
            since, wheels = self.commands[-1]
            stopping_after_turn = (wheels == STOP and len(self.commands) >= 2
                                   and self.commands[-2][1] == self.turn
                                   and self.now - since < self.ready_delay + STOP_SETTLE_S)
            return wheels == self.turn or stopping_after_turn

        def read_gray():
            front, rear = self.read_gray()
            return front, 0 if turning() else rear

        def read_photo():
            return (safe, active) if turning() else (safe, safe)

        self.assertIsNone(self.run_trial(read_gray=read_gray, read_photo=read_photo, turn_limit=2))
        self.assertEqual([wheels for _, wheels in self.commands].count(self.turn), 2)

    def test_rear_photo_is_checked_again_before_resuming_straight(self):
        def read_photo():
            active = self.edge["rear_photo"]["active_level"]
            safe = 1 - active
            has_turned = any(wheels == self.turn for _, wheels in self.commands)
            return (safe, active) if has_turned else (safe, safe)

        self.assertIn("后光电触边", self.run_trial(read_photo=read_photo))
        self.assertEqual([wheels for _, wheels in self.commands], self.loop)
        self.assertGreaterEqual(self.now - self.commands[-1][0], self.ready_delay + STOP_SETTLE_S)

    def test_front_hard_edge_still_interrupts_turn(self):
        def read_gray():
            front, rear = self.read_gray()
            if self.commands and self.commands[-1][1] == self.turn:
                front = self.edge["edge_threshold"]
            return front, rear

        self.assertIn("灰度低于安全范围", self.run_trial(read_gray=read_gray))
        self.assertEqual(self.commands[-1][1], STOP)
        self.assertLess(self.commands[-1][0] - self.commands[-2][0], self.cfg["turn_s"])

    def test_front_hard_edge_stops_before_turn(self):
        def read_gray():
            front, rear = self.read_gray()
            return (self.edge["edge_threshold"], rear) if self.dark else (front, rear)

        self.assertIn("灰度低于安全范围", self.run_trial(read_gray=read_gray))
        self.assertEqual([wheels for _, wheels in self.commands], [STOP, self.straight, STOP])


if __name__ == "__main__":
    unittest.main()
