from contextlib import nullcontext
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "src"))

from fightcar import edge_stop
from fightcar.control.bus import BusScheduler
from fightcar.control.drive import DriveController


class EdgeStopTests(unittest.TestCase):
    def setUp(self):
        self.cfg = edge_stop.load(PROJECT / "config" / "edge_stop.json")
        self.front_photo = self.cfg.pop("front_photo")
        self.cfg.pop("front_edge_threshold", None)
        self.cfg.pop("front_arm_threshold", None)
        self.cfg.update(speed=180, edge_threshold=1000, arm_threshold=1200, arm_confirm_s=.05)
        self.cfg["drive"]["reverse"] = False
        self.now = 0.0

    def advance(self, duration):
        self.now += duration

    def run_once(self, read, apply, *, read_photo=None, read_front_photo=None):
        return edge_stop.drive_until_stop(
            read, apply, self.cfg, read_photo=read_photo, read_front_photo=read_front_photo,
            clock=lambda: self.now, sleep=self.advance, log=lambda _: None,
        )

    def test_front_trigger_cancels_pending_other_wheel_and_drains_zero_commands(self):
        events = []

        class Motor:
            def CDS_SetSpeed(self, motor_id, speed):
                events.append((motor_id, speed))

        up = Motor()
        bus = BusScheduler(up, clock=lambda: self.now)
        drive = DriveController(up, self.cfg["drive"], bus)
        bus.sent.update({("CDS_SetSpeed", 1): (1, 0), ("CDS_SetSpeed", 2): (2, 0)})

        def apply(wheels):
            drive.request(wheels)
            bus.pump()
            return drive.ready

        def read():
            return (1600 if self.now < .09 else 1000, 1600)

        self.assertIn("1000 触边", self.run_once(read, apply))
        self.assertEqual(events, [(1, 180), (1, 0), (2, 0), (1, 0), (2, 0)])
        self.assertTrue(drive.ready)

    def test_rear_only_low_while_driving_keeps_moving_until_front_trigger(self):
        commands = []

        def read():
            if self.now < .09:
                return 1500, 1500
            return (1500, 900) if self.now < .15 else (900, 1500)

        self.assertIn("900 触边", self.run_once(read, lambda cmd: commands.append(cmd) or True))
        self.assertGreater(self.now, .15)
        self.assertEqual(set(commands[:-1]), {edge_stop.WheelCommand(180, 180)})
        self.assertEqual(commands[-1], edge_stop.STOP)

    def test_ground_precheck_refuses_forward(self):
        commands = []
        reason = self.run_once(lambda: (1900, 700), lambda cmd: commands.append(cmd) or True)
        self.assertIn("起步需两路灰度", reason)
        self.assertEqual(commands, [edge_stop.STOP])

    def test_forward_stops_at_dark_surface_threshold(self):
        self.cfg.update(front_edge_threshold=900, front_arm_threshold=1000,
                        edge_threshold=400, arm_threshold=600)
        commands = []

        def read():
            if self.now < .09:
                return 1000, 620
            return (901, 722) if self.now < .15 else (900, 722)

        reason = self.run_once(read, lambda cmd: commands.append(cmd) or True)
        self.assertIn("900 触边", reason)
        self.assertGreaterEqual(self.now, .15)
        self.assertEqual(set(commands[:-1]), {edge_stop.WheelCommand(180, 180)})
        self.assertEqual(commands[-1], edge_stop.STOP)

    def test_forward_refuses_start_between_stop_and_arm_thresholds(self):
        self.cfg.update(front_edge_threshold=900, front_arm_threshold=1000,
                        edge_threshold=400, arm_threshold=600)
        commands = []
        reason = self.run_once(lambda: (950, 720), lambda cmd: commands.append(cmd) or True)
        self.assertIn("前 ≥1000", reason)
        self.assertEqual(commands, [edge_stop.STOP])

    def test_forward_stops_on_either_front_photo_after_crossing_old_dark_threshold(self):
        self.cfg.update(front_photo=self.front_photo, front_edge_threshold=900,
                        front_arm_threshold=1000, edge_threshold=400, arm_threshold=600)
        for levels, io in (((1, 0), "IO1=1"), ((0, 1), "IO2=1")):
            with self.subTest(levels=levels):
                self.now = 0.0
                commands = []

                def photos():
                    return levels if self.now >= .12 else (0, 0)

                reason = self.run_once(lambda: (700, 750), lambda cmd: commands.append(cmd) or True,
                                       read_front_photo=photos)
                self.assertIn("前光电触边", reason)
                self.assertIn(io, reason)
                self.assertEqual(set(commands[:-1]), {edge_stop.WheelCommand(180, 180)})
                self.assertEqual(commands[-1], edge_stop.STOP)

    def test_forward_refuses_start_when_one_front_photo_is_triggered(self):
        self.cfg["front_photo"] = self.front_photo
        commands = []
        reason = self.run_once(lambda: (1600, 1600), lambda cmd: commands.append(cmd) or True,
                               read_front_photo=lambda: (1, 0))
        self.assertIn("无法前进起步", reason)
        self.assertEqual(commands, [edge_stop.STOP])

    def test_slow_sample_stops_moving_vehicle(self):
        commands = []

        def read():
            if self.now >= .1:
                self.advance(.21)
            return 1700, 1800

        reason = self.run_once(read, lambda cmd: commands.append(cmd) or True)
        self.assertIn("采样耗时", reason)
        self.assertTrue(any(cmd != edge_stop.STOP for cmd in commands))
        self.assertEqual(commands[-1], edge_stop.STOP)

    def test_reverse_stops_and_reports_either_rear_corner(self):
        for levels, expected in (((1, 0), "左后 IO6=1"), ((0, 1), "右后 IO4=1")):
            with self.subTest(levels=levels):
                self.now = 0.0
                commands = []

                def photos():
                    return levels if self.now >= .10 else (0, 0)

                reason = self.run_once(lambda: (1500, 1500), lambda cmd: commands.append(cmd) or True,
                                       read_photo=photos)
                self.assertIn(expected, reason)
                self.assertEqual(set(commands[:-1]), {edge_stop.WheelCommand(-180, -180)})
                self.assertEqual(commands[-1], edge_stop.STOP)

    def test_reverse_refuses_to_start_when_rear_photo_detects_edge(self):
        commands = []
        reason = self.run_once(lambda: (1500, 1500), lambda cmd: commands.append(cmd) or True,
                               read_photo=lambda: (0, 1))
        self.assertIn("无法倒车起步", reason)
        self.assertIn("右后 IO4=1", reason)
        self.assertEqual(commands, [edge_stop.STOP])

    def test_invalid_rear_input_stops_reverse(self):
        commands = []

        def photos():
            return (-1, 0) if self.now >= .10 else (0, 0)

        reason = self.run_once(lambda: (1500, 1500), lambda cmd: commands.append(cmd) or True,
                               read_photo=photos)
        self.assertIn("后光电 IO数据无效", reason)
        self.assertIn(edge_stop.WheelCommand(-180, -180), commands)
        self.assertEqual(commands[-1], edge_stop.STOP)

    def test_blank_enter_cannot_reset_a_latched_stop(self):
        with patch.object(edge_stop, "gray_inputs", return_value=nullcontext(object())), \
             patch.object(edge_stop, "drive_output", return_value=nullcontext(object())), \
             patch.object(edge_stop, "drive_until_stop", return_value="前灰度触边") as forward, \
             patch.object(edge_stop, "clear_pending_keys") as discard, \
             patch("builtins.input", side_effect=("", "", "r", "q")), patch("builtins.print"):
            edge_stop.run_hardware(object(), self.cfg)
        self.assertEqual(forward.call_count, 2)
        self.assertEqual(discard.call_count, 2)


if __name__ == "__main__":
    unittest.main()
