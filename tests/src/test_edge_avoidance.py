"""四角光电避边、抢占、非阻塞发送及恢复追踪；全部离线。"""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from fightcar.config import load_config, validate_config
from fightcar.models import Command, WheelCommand, PositionFrame, SensorSnapshot
from fightcar.perception.edge import photo_edges
from fightcar.behaviors.avoid_edge import EdgeAvoidance, PLANS
from fightcar.behaviors.approach_block import ApproachBlockBehavior
from fightcar.approach import run, SimulatedPositions
from fightcar.hardware.simulated import SimulatedHardware
from fightcar.hardware.uptech_adapter import UpTechHardware
from test_bus_scheduler import Clock, RecordingUpTech


def hits(mask):
    return tuple(bool(mask & (1 << i)) for i in range(4))


class EdgeTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.cfg["approach_block"]["target_ids"] = ["block:a"]

    def test_channels_and_active_level_are_configurable(self):
        cfg = self.cfg["sensors"]
        cfg["edge_photo"] = dict(channels=[7, 5, 4, 6], active_level=0)
        snap = SensorSnapshot(0, (0,) * 10, (1, 1, 1, 1, 1, 0, 1, 0))
        self.assertEqual(photo_edges(snap, cfg), (True, True, False, False))
        cfg["edge_photo"]["active_level"] = 1
        self.assertEqual(photo_edges(snap, cfg), (False, False, True, True))

    def test_invalid_mapping_and_timing_rejected(self):
        for update in (dict(channels=[4, 4, 6, 7]), dict(channels=[0, 5, 6, 7]),
                       dict(channels=[4, 5, 6, 8]), dict(active_level=True), dict(active_level=2)):
            cfg = copy.deepcopy(self.cfg)
            cfg["sensors"]["edge_photo"].update(update)
            with self.assertRaises(ValueError):
                validate_config(cfg)
        for key, value in (("timeout_s", 0.1), ("speed", 1024), ("clear_s", 0), ("max_attempts", True)):
            cfg = copy.deepcopy(self.cfg)
            cfg["edge_avoidance"][key] = value
            with self.assertRaises(ValueError):
                validate_config(cfg)

    def test_old_climb_configuration_loads_but_approach_refuses_to_open(self):
        del self.cfg["sensors"]["edge_photo"]
        del self.cfg["edge_avoidance"]
        validate_config(self.cfg)
        hw = SimulatedHardware(self.cfg)
        source = SimulatedPositions(self.cfg, hw)
        with patch.object(hw, "open") as opened, patch.object(source, "start") as started:
            self.assertEqual(run(self.cfg, hw, source), 1)
            opened.assert_not_called()
            started.assert_not_called()

    def test_all_sixteen_patterns(self):
        for mask in range(16):
            with self.subTest(mask=mask):
                avoid = EdgeAvoidance(self.cfg)
                cmd = avoid.tick(hits(mask), 0)
                if mask == 0:
                    self.assertIsNone(cmd)
                elif mask in PLANS:
                    self.assertEqual(cmd, Command())
                    self.assertEqual(avoid.state, "stop")
                else:
                    self.assertEqual(cmd, Command())
                    self.assertEqual(avoid.state, "fault")

    def test_eight_plans_follow_reference_directions_and_finish_stopped(self):
        expected = {1: [(-1, -1), (1, -1)], 2: [(-1, -1), (-1, 1)],
                    4: [(1, 1), (-1, 1)], 8: [(1, 1), (1, -1)],
                    3: [(-1, -1), (1, -1)], 12: [(1, 1)],
                    9: [(1, -1), (1, 1)], 6: [(-1, 1), (1, 1)]}
        for mask, signs in expected.items():
            avoid, motions = EdgeAvoidance(self.cfg), []
            for i in range(200):
                now = i * 0.02
                cmd = avoid.tick(hits(mask if now < 0.6 else 0), now)
                if cmd is not None:
                    w = cmd.wheels
                    if w.left or w.right:
                        pair = (1 if w.left > 0 else -1, 1 if w.right > 0 else -1)
                        if not motions or motions[-1] != pair:
                            motions.append(pair)
                    avoid.mark_applied(now)
                if avoid.finished:
                    self.assertEqual(cmd, Command())
                    break
            with self.subTest(mask=mask):
                self.assertTrue(avoid.finished)
                self.assertEqual(motions, signs)

    def test_stop_and_motion_timers_wait_for_actual_delivery(self):
        a = EdgeAvoidance(self.cfg)
        self.assertEqual(a.tick(hits(1), 0), Command())
        self.assertEqual(a.tick(hits(1), 0.2), Command())
        a.mark_applied(0.3)
        self.assertLess(a.tick(hits(1), 0.32).wheels.left, 0)
        self.assertLess(a.tick(hits(1), 0.8).wheels.left, 0)  # 尚未发完，不能计时结束
        a.mark_applied(0.8)
        self.assertLess(a.tick(hits(0), 1.0).wheels.left, 0)
        self.assertEqual(a.tick(hits(0), 1.21), Command())
        self.assertEqual(a.state, "settle")

    def test_persistent_edge_timeout_and_new_corner_stop(self):
        a = EdgeAvoidance(self.cfg)
        a.tick(hits(1), 0)
        a.mark_applied(0)
        self.assertEqual(a.tick(hits(1), 4), Command())
        self.assertEqual(a.state, "fault")
        b = EdgeAvoidance(self.cfg)
        b.tick(hits(1), 0)
        b.mark_applied(0)
        b.tick(hits(1), 0.1)
        self.assertEqual(b.tick(hits(4), 0.12), Command())
        self.assertEqual(b.state, "fault")

    def test_second_action_retrigger_stops_even_original_corner(self):
        a = EdgeAvoidance(self.cfg)
        for i in range(150):
            now = i * 0.02
            a.tick(hits(1 if now < 0.2 else 0), now)
            a.mark_applied(now)
            if a.index == 1 and a.state == "move":
                self.assertEqual(a.tick(hits(1), now + 0.02), Command())
                self.assertEqual(a.state, "fault")
                return
        self.fail("未进入第二避边动作")

    def test_clear_confirmation_restarts_on_bounce_and_attempts_bounded(self):
        a = EdgeAvoidance(self.cfg)
        a.tick(hits(12), 0)
        a.mark_applied(0)
        a.tick(hits(12), 0.02)
        a.mark_applied(0.02)
        a.tick(hits(0), 0.5)
        a.mark_applied(0.5)
        a.tick(hits(0), 0.52)
        a.tick(hits(12), 0.65)
        a.tick(hits(0), 0.7)
        self.assertFalse(a.finished)
        a.tick(hits(0), 0.91)
        self.assertTrue(a.finished)
        a.attempts = a.cfg["max_attempts"]
        self.assertEqual(a.tick(hits(1), 1), Command())
        self.assertEqual(a.state, "fault")

    def test_resume_keeps_identity_discards_old_frame_and_old_command(self):
        b = ApproachBlockBehavior(self.cfg)
        b.target_id, b.state = "block:a", "approach"
        b.command = Command(WheelCommand(200, 200))
        b.resume_after_edge(5)
        p = SimpleNamespace(target_id="block:a", kind="block", position_m=(0, 0, 1), raw_position_m=(0, 0, 1))
        self.assertEqual(b.tick(PositionFrame(4.99, (p,)), 5.01), Command())
        self.assertEqual(b.target_id, "block:a")
        self.assertEqual(b.tick(PositionFrame(5.02, (p,)), 5.02), Command())
        self.assertEqual(b.align_count, 1)

    def test_simulated_photo_edge_recovers_and_completes(self):
        clock = Clock()
        hw = SimulatedHardware(self.cfg, clock=clock)
        hw.on_platform = True
        source = SimulatedPositions(self.cfg, hw, "photo-edge", clock)
        self.assertEqual(run(self.cfg, hw, source, clock, clock.sleep), 0)
        self.assertTrue(any(cmd.wheels.left < 0 and cmd.wheels.right < 0 for _, cmd in hw.history))
        self.assertEqual(hw.last_command, Command())

    def test_hardware_configures_all_eight_io_as_inputs(self):
        clock = Clock()
        up = RecordingUpTech(clock)
        hw = UpTechHardware(self.cfg, lambda: up, clock)
        with patch("time.sleep", side_effect=clock.sleep):
            hw.open()
            self.assertEqual([c[1:] for c in up.calls if c[0] == "io_mode"], [(i, 0) for i in range(8)])
            hw.close()

    def test_edge_wins_over_close_target_and_gray_wins_over_avoidance(self):
        for gray_fault in (False, True):
            with self.subTest(gray_fault=gray_fault):
                clock = Clock()
                class HazardHardware(SimulatedHardware):
                    triggered = False
                    def read(self):
                        if self.state == "approach":
                            self.triggered = True
                        if self.triggered:
                            self.edge_hits = (True, True, True, True)
                            if gray_fault:
                                self.on_platform = False
                        return super().read()
                hw = HazardHardware(self.cfg, clock=clock)
                hw.on_platform = True
                class NearSource(SimulatedPositions):
                    def latest(self):
                        if hw.triggered:
                            raise AssertionError("边缘风险时不应读取即将到达的目标")
                        return super().latest()
                source = NearSource(self.cfg, hw, clock=clock)
                with self.assertLogs("fightcar", level="INFO") as log:
                    self.assertEqual(run(self.cfg, hw, source, clock, clock.sleep), 1)
                self.assertTrue(any(("灰度触发" if gray_fault else "对角/多角") in s for s in log.output))
                self.assertEqual(hw.last_command, Command())

    def test_real_bus_preempts_pending_approach_keeps_sampling_and_skips_camera(self):
        clock = Clock()
        up = RecordingUpTech(clock)
        hw = UpTechHardware(self.cfg, lambda: up, clock)
        events, avoidances = {}, []
        class TrackedAvoidance(EdgeAvoidance):
            def __init__(self, cfg):
                super().__init__(cfg)
                avoidances.append(self)
        def read_hook():
            up.adc[:] = [0, 0, 0, 0, 2200, 2200, 0, 0, 0, 0]
            up.io[:] = [1, 1, 1, 1, 0, 0, 0, 0]
            if "triggered" not in events and hw.drive.target.left > 0 and hw.drive.target.right > 0:
                events["triggered"] = clock()
                events["write_index"] = len(up.writes)
            if "triggered" in events and clock() - events["triggered"] < 0.7:
                up.io[4] = 1
        up.read_hook = read_hook
        class Source:
            def start(self): pass
            def close(self): pass
            def latest(self):
                if avoidances[0].active:
                    raise AssertionError("避边期间不应调用视觉/靠近逻辑")
                z = 0.34 if "triggered" in events and clock() - events["triggered"] > 2.5 else 1.0
                p = SimpleNamespace(target_id="block:a", kind="block", position_m=(0, 0, z), raw_position_m=(0, 0, z))
                return PositionFrame(clock(), (p,))
        with patch("time.sleep", side_effect=clock.sleep), patch("fightcar.approach.EdgeAvoidance", TrackedAvoidance):
            self.assertEqual(run(self.cfg, hw, Source(), clock, clock.sleep), 0)
        writes = [w[1:] for w in up.writes[events["write_index"]:] if w[1] == "speed"]
        self.assertEqual(writes[:4], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertEqual(writes[4:6], [("speed", 1, -150), ("speed", 2, 150)])
        self.assertTrue(all(b-a <= 0.020001 for a, b in zip(up.reads, up.reads[1:])))
        self.assertEqual(avoidances[0].attempts, 1)


if __name__ == "__main__":
    unittest.main()
