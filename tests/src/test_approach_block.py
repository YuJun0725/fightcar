"""靠近任务离线验收：无真实相机、厂商库或运动。"""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from fightcar.config import load_config, validate_config
from fightcar.models import Command, PositionFrame, SensorSnapshot
from fightcar.behaviors.approach_block import ApproachBlockBehavior
from fightcar.perception.edge import EdgeGuard
from fightcar.approach import SimulatedPositions, camera_source, run
from fightcar.hardware.simulated import SimulatedHardware


def point(identity="block:a", x=0.0, z=1.0, raw_z=None, kind="block"):
    return SimpleNamespace(target_id=identity, kind=kind, position_m=(x, 0.0, z),
                           raw_position_m=(x, 0.0, z if raw_z is None else raw_z))


class Clock:
    def __init__(self):
        self.now = 0.0
    def __call__(self):
        return self.now
    def sleep(self, delay):
        self.now += max(delay, 0.001)


class ApproachTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.cfg["approach_block"].update(target_ids=["block:a", "block:b"])
        self.b = ApproachBlockBehavior(self.cfg)
        self.b.mark_applied(0.0)
        self.now = 0.5

    def tick(self, *positions, step=0.1):
        self.now += step
        return self.b.tick(PositionFrame(self.now, positions), self.now)

    def locked(self):
        for _ in range(3):
            self.tick(point())
        self.assertEqual(self.b.target_id, "block:a")

    def approaching(self):
        self.locked()
        for _ in range(3):
            self.tick(point())
        self.assertEqual(self.b.state, "approach")

    def test_confirmation_uses_unique_frames_and_whitelist(self):
        self.tick(point("unknown"), point(kind="tag"))
        self.assertEqual(self.b.state, "search")
        frame = PositionFrame(self.now + 0.1, (point(),))
        for _ in range(10):
            self.b.tick(frame, frame.timestamp)
        self.assertEqual(self.b.lock_count, 1)
        self.assertIsNone(self.b.target_id)

    def test_candidate_and_lock_do_not_switch_to_nearer_block(self):
        self.tick(point(), point("block:b", z=2))
        self.tick(point(), point("block:b", z=0.8))
        self.tick(point(), point("block:b", z=0.5))
        self.assertEqual(self.b.target_id, "block:a")
        self.assertEqual(self.tick(point("block:b")), Command())
        self.assertEqual(self.b.state, "lost")
        self.assertEqual(self.b.target_id, "block:a")

    def test_right_and_left_turn_then_forward_and_hysteresis(self):
        self.locked()
        right = self.tick(point(x=0.3)).wheels
        self.assertGreater(right.left, 0)
        self.assertLess(right.right, 0)
        left = self.tick(point(x=-0.3)).wheels
        self.assertLess(left.left, 0)
        self.assertGreater(left.right, 0)
        for _ in range(3):
            cmd = self.tick(point())
        self.assertGreater(cmd.wheels.left, 0)
        self.assertEqual(cmd.wheels.left, cmd.wheels.right)
        self.tick(point(x=math.tan(math.radians(4))))
        self.assertEqual(self.b.state, "approach")
        self.tick(point(x=math.tan(math.radians(7))))
        self.assertEqual(self.b.state, "align")

    def test_slow_down_and_stop_on_raw_near_point_and_latch(self):
        self.approaching()
        fast = self.tick(point(z=1.2)).wheels.left
        slow = self.tick(point(z=0.4)).wheels.left
        self.assertLess(slow, fast)
        self.assertEqual(self.tick(point(z=0.5, raw_z=0.34)), Command())
        self.assertEqual(self.b.state, "complete")
        self.assertEqual(self.tick(point(z=1.5)), Command())

    def test_close_but_misaligned_stops_as_fault(self):
        self.locked()
        self.assertEqual(self.tick(point(x=0.3, z=0.3)), Command())
        self.assertEqual(self.b.state, "fault")

    def test_empty_stale_future_invalid_and_reacquire(self):
        self.approaching()
        self.assertEqual(self.tick(), Command())
        self.assertEqual(self.b.state, "lost")
        self.tick(point())
        self.assertEqual(self.b.state, "align")
        self.assertEqual(self.b.tick(PositionFrame(self.now - 1, (point(),)), self.now), Command())
        self.assertEqual(self.b.tick(PositionFrame(self.now + 1, (point(),)), self.now), Command())
        self.assertEqual(self.tick(point(z=float("nan"))), Command())
        self.assertNotEqual(self.b.state, "complete")

    def test_loss_timeout_and_search_timeout(self):
        self.approaching()
        self.tick(step=2.1)
        self.assertEqual(self.b.state, "fault")
        b = ApproachBlockBehavior(self.cfg)
        b.mark_applied(0)
        b.tick(PositionFrame(0.5, ()), 0.5)
        self.assertEqual(b.tick(PositionFrame(20, ()), 20), Command())
        self.assertEqual(b.state, "fault")

    def test_duplicate_and_clock_rewind_stop(self):
        self.locked()
        self.assertEqual(self.tick(point(), point()), Command())
        self.assertEqual(self.b.state, "fault")
        b = ApproachBlockBehavior(self.cfg)
        b.mark_applied(0)
        b.tick(PositionFrame(1, (point(),)), 1)
        self.assertEqual(b.tick(PositionFrame(0.99, (point(),)), 1.01), Command())
        self.assertEqual(b.state, "fault")

    def test_config_validation_and_old_config(self):
        old = copy.deepcopy(self.cfg)
        del old["approach_block"]
        validate_config(old)
        for key, value in (("stop_distance_m", 0), ("lock_frames", True),
                           ("align_exit_deg", 1), ("target_ids", ["a", "a"]),
                           ("forward_gain", float("nan")), ("lost_timeout_s", 0.01)):
            bad = copy.deepcopy(self.cfg)
            bad["approach_block"][key] = value
            with self.assertRaises(ValueError):
                validate_config(bad)

    def test_real_preflight_rejects_empty_targets_or_missing_calibration(self):
        with self.assertRaises(ValueError):
            camera_source(self.cfg)
        self.cfg["approach_block"]["target_ids"] = []
        with self.assertRaises(ValueError):
            camera_source(self.cfg)

    def test_edge_independent_channels_latches_without_filter_delay(self):
        guard = EdgeGuard(self.cfg)
        def sample(front, rear):
            adc = [0] * 10
            for ch, v in zip(self.cfg["sensors"]["gray_channels"], (front, rear)):
                adc[ch] = v
            return SensorSnapshot(0, tuple(adc), (0,) * 8)
        self.assertFalse(guard.update(sample(2000, 1000), 0))
        self.assertFalse(guard.update(sample(2000, 2000), 0.1))
        self.assertTrue(guard.update(sample(2000, 2000), 0.5))
        self.assertTrue(guard.update(sample(1500, 1500), 0.6))
        self.assertFalse(guard.update(sample(1399, 2000), 0.7))
        self.assertFalse(guard.update(sample(2000, 2000), 1.0))
        self.assertIsNotNone(guard.reason)

    def test_complete_and_failure_scenarios_cleanup(self):
        for scenario, expected in (("found", 0), ("lost", 1), ("edge", 1), ("no-target", 1)):
            clock = Clock()
            hw = SimulatedHardware(self.cfg, clock=clock)
            hw.on_platform = True
            source = SimulatedPositions(self.cfg, hw, scenario, clock)
            with self.subTest(scenario=scenario):
                self.assertEqual(run(self.cfg, hw, source, clock, clock.sleep), expected)
                self.assertFalse(hw.opened)
                self.assertEqual(hw.last_command.wheels, Command().wheels)
                self.assertLess(clock.now, 30)

    def test_waits_for_stop_delivery_before_close(self):
        clock = Clock()
        class DelayedStop(SimulatedHardware):
            waiting = 0
            def apply(self, cmd):
                super().apply(cmd)
                if self.state == "complete":
                    self.waiting += 1
                    return self.waiting >= 5
                return self.state != "approach"  # movement readiness need not block sensor reads
        hw = DelayedStop(self.cfg, clock=clock)
        hw.on_platform = True
        source = SimulatedPositions(self.cfg, hw, clock=clock)
        self.assertEqual(run(self.cfg, hw, source, clock, clock.sleep), 0)
        self.assertGreaterEqual(hw.waiting, 5)

    def test_frame_arriving_during_latest_is_not_mistaken_for_future(self):
        clock = Clock()
        hw = SimulatedHardware(self.cfg, clock=clock)
        hw.on_platform = True
        class ArrivingSource(SimulatedPositions):
            def latest(self):
                clock.sleep(0.002)
                return super().latest()
        source = ArrivingSource(self.cfg, hw, clock=clock)
        self.assertEqual(run(self.cfg, hw, source, clock, clock.sleep), 0)

    def test_camera_error_stops_hardware_before_closing_camera(self):
        clock = Clock()
        hw = SimulatedHardware(self.cfg, clock=clock)
        hw.on_platform = True
        class FailedSource:
            def start(self):
                pass
            def latest(self):
                raise RuntimeError("fake camera failure")
            def close(self):
                self.hardware_closed = not hw.opened
        source = FailedSource()
        self.assertEqual(run(self.cfg, hw, source, clock, clock.sleep), 1)
        self.assertTrue(source.hardware_closed)


if __name__ == "__main__":
    unittest.main()
