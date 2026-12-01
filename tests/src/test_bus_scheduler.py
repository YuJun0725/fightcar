"""虚拟时钟验证非阻塞发送、过时目标替换和真正主循环中的采样连续性。"""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.app import run
from fightcar.behaviors.climb import ClimbBehavior
from fightcar.config import load_config
from fightcar.hardware.uptech_adapter import UpTechHardware
from fightcar.models import Command, WheelCommand
from fightcar.perception.platform import PlatformPerception
from test_fightcar_hardware import FakeUpTech


class Clock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(0.0, seconds)


class RecordingUpTech(FakeUpTech):
    def __init__(self, clock):
        super().__init__()
        self.clock = clock
        self.writes = []
        self.reads = []

    def record(self, name, *args):
        super().record(name, *args)
        if name in ("speed", "angle"):
            self.writes.append((self.clock(), name, *args))
        if name == "read_adc":
            self.reads.append(self.clock())


class SchedulerTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.clock = Clock()
        self.up = RecordingUpTech(self.clock)
        self.hardware = UpTechHardware(self.config, lambda: self.up, self.clock)
        self.sleep = patch("time.sleep", side_effect=self.clock.sleep)
        self.sleep.start()
        self.addCleanup(self.sleep.stop)
        self.hardware.open()
        self.up.calls.clear()
        self.up.writes.clear()
        self.addCleanup(self.hardware.close)

    def step(self, command, delta=0.02):
        ready = self.hardware.apply(command)
        self.clock.now += delta
        return ready

    def drain(self, command):
        for _ in range(200):
            if self.step(command):
                return
        self.fail("发送没有完成")

    def test_waiting_cycles_keep_sampling_and_deciding_without_sleep(self):
        perception = PlatformPerception(self.config)
        command = Command(WheelCommand(200, 200), "front")
        decisions, ready = [], []
        with patch("time.sleep", side_effect=AssertionError("主循环发送不得sleep")):
            for _ in range(25):
                decisions.append(perception.observe(self.hardware.read()))
                ready.append(self.step(command))
        self.assertEqual(len(decisions), 25)
        self.assertFalse(ready[0])
        self.assertIn(True, ready)
        self.assertTrue(all(b - a < 0.021 for a, b in zip(self.up.reads, self.up.reads[1:])))
        self.assertTrue(all(b[0] - a[0] >= 0.05 - 1e-8
                            for a, b in zip(self.up.writes, self.up.writes[1:])))

    def test_stop_cancels_unsent_right_wheel(self):
        self.step(Command(WheelCommand(200, 200)))  # 只有左轮已发送
        self.drain(Command())
        calls = [call for call in self.up.calls if call[0] == "speed"]
        self.assertEqual(calls, [("speed", 1, 200)] + [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertFalse(self.hardware.bus.pending["drive"])

    def test_stop_cancels_remaining_servo_positions_and_movement(self):
        self.step(Command(WheelCommand(200, 200), "front"))
        self.drain(Command())
        for _ in range(10):
            self.step(Command())
        self.assertEqual([call[0] for call in self.up.calls], ["angle"])
        self.assertEqual(self.up.calls[0][1], 5)

    def test_new_speed_replaces_old_target_without_starving_right_wheel(self):
        self.step(Command(WheelCommand(100, 100)))
        self.drain(Command(WheelCommand(200, 300)))
        self.assertEqual(self.up.calls, [("speed", 1, 100), ("speed", 2, -300), ("speed", 1, 200)])

    def test_reversal_finishes_stop_barrier_before_any_reverse(self):
        self.hardware.drive.refresh_s = 3  # 新动作不能误等到刷新期限
        self.drain(Command(WheelCommand(200, 200)))
        self.up.calls.clear()
        self.drain(Command(WheelCommand(-200, -200), "rear"))
        calls = self.up.calls
        self.assertEqual(calls[:4], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertEqual(calls[4][0], "angle")
        self.assertEqual(calls[-2:], [("speed", 1, -200), ("speed", 2, 200)])

    def test_stop_barrier_survives_target_changes(self):
        self.drain(Command(WheelCommand(200, 200)))
        self.up.calls.clear()
        self.clock.now += 0.06
        self.step(Command(WheelCommand(-200, -200)))
        self.drain(Command(WheelCommand(300, 300)))
        self.assertEqual(self.up.calls[:4], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertEqual(self.up.calls[4:], [("speed", 1, 300), ("speed", 2, -300)])

    def test_new_pose_cancels_unissued_old_positions(self):
        self.step(Command(support="front"))
        self.drain(Command(support="rear"))
        self.assertNotIn(("angle", 6, 44, 600), self.up.calls)
        sent = {call[1]: call[2] for call in self.up.calls if call[0] == "angle"}
        self.assertEqual([sent[i] for i in (5, 6, 7, 8)], [424, 600, 44, 980])

    def test_close_drops_all_unissued_movement(self):
        self.step(Command(WheelCommand(200, 200)))
        self.hardware.close()
        self.assertEqual(self.up.calls[0], ("speed", 1, 200))
        self.assertNotIn(("speed", 2, -200), self.up.calls)
        self.assertEqual([c for c in self.up.calls[1:] if c[0] == "speed"],
                         [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertFalse(self.hardware.opened)

    def test_gap_is_measured_after_native_call_returns(self):
        original = self.up.CDS_SetSpeed

        def slow_send(*args):
            original(*args)
            self.clock.now += 0.03

        self.up.CDS_SetSpeed = slow_send
        command = Command(WheelCommand(200, 200))
        self.hardware.apply(command)
        self.clock.now += 0.03  # 调用结束后仅过30ms，不能发下一条
        self.hardware.apply(command)
        self.assertEqual(len(self.up.writes), 1)
        self.clock.now += 0.021
        self.hardware.apply(command)
        self.assertEqual(len(self.up.writes), 2)
        self.up.CDS_SetSpeed = original

    def test_output_failure_latches_until_reinitialized(self):
        self.up.move_failure_id = 1
        with self.assertRaises(OSError):
            self.hardware.apply(Command(WheelCommand(200, 200)))
        self.up.move_failure_id = None
        before = list(self.up.calls)
        with self.assertRaisesRegex(RuntimeError, "此前输出失败"):
            self.hardware.apply(Command(WheelCommand(200, 200)))
        self.assertEqual(self.up.calls, before)

    def test_bus_uses_larger_configured_gap_for_all_devices(self):
        self.hardware.bus.gap_s = 0.1
        self.drain(Command(WheelCommand(200, 200), "front"))
        self.assertTrue(all(b[0] - a[0] >= 0.1 - 1e-8
                            for a, b in zip(self.up.writes, self.up.writes[1:])))


class MainLoopTests(unittest.TestCase):
    def test_real_adapter_keeps_twenty_ms_sampling_during_full_climb(self):
        config = load_config()
        clock = Clock()
        up = RecordingUpTech(clock)
        hardware = UpTechHardware(config, lambda: up, clock)
        behaviors, applied = [], []

        class TrackingBehavior(ClimbBehavior):
            def __init__(self, *args):
                super().__init__(*args)
                behaviors.append(self)

            def mark_applied(self, now):
                if self.applied_at is None:
                    applied.append((self.state, now, hardware.drive.ready, hardware.support.ready))
                super().mark_applied(now)

        def read_hook():
            up.adc[:] = [50, 50, 500, 50, 1000, 1000, 0, 0, 0, 0]
            up.io[:] = [0, 1, 1, 1, 1, 1, 1, 1]
            behavior = behaviors[0]
            if behavior.state in ("lift_trailing", "complete") or behavior.on_since is not None:
                up.adc[4:6] = [2200, 2200]

        up.read_hook = read_hook
        with patch("time.sleep", side_effect=clock.sleep), \
                patch("fightcar.app.ClimbBehavior", TrackingBehavior), \
                self.assertLogs("fightcar", level="INFO") as logs:
            result = run(config, hardware, clock, clock.sleep)
        self.assertEqual(result, 0)
        self.assertGreater(len(up.reads), 100)
        intervals = [b - a for a, b in zip(up.reads, up.reads[1:])]
        self.assertTrue(all(0.019 < interval < 0.021 for interval in intervals))
        self.assertTrue(all(drive_ready and support_ready for _, _, drive_ready, support_ready in applied))
        initialize_applied = next(t for state, t, _, _ in applied if state == "initialize")
        self.assertGreaterEqual(initialize_applied - up.reads[0], 0.15)
        self.assertEqual(behaviors[0].state, "complete")
        self.assertFalse(hardware.opened)
        self.assertTrue(any("outputs_ready=False" in line for line in logs.output))
        # 完成确认之后仍采样，直到收爪/停车发完才关闭。
        self.assertEqual([c for c in up.calls if c[0] == "speed"][-4:],
                         [("speed", 1, 0), ("speed", 2, 0)] * 2)

    def test_fault_keeps_sampling_until_stop_commands_finish(self):
        config = load_config()
        clock = Clock()
        up = RecordingUpTech(clock)
        hardware = UpTechHardware(config, lambda: up, clock)
        fault_ticks = []

        class TrackingBehavior(ClimbBehavior):
            def tick(self, observation, now):
                command = super().tick(observation, now)
                if self.state == "fault":
                    fault_ticks.append(now)
                return command

        def read_hook():
            moving = any(call[0] == "speed" and call[2] for call in up.calls)
            up.adc[:] = [50, 50, 500, 50, 1000, 1000, 0, 0, 0, 0]
            up.io[:] = [1 if moving else 0, 1, 1, 1, 1, 1, 1, 1]

        up.read_hook = read_hook
        with patch("time.sleep", side_effect=clock.sleep), \
                patch("fightcar.app.ClimbBehavior", TrackingBehavior), \
                self.assertLogs("fightcar", level="INFO"):
            result = run(config, hardware, clock, clock.sleep)
        self.assertEqual(result, 1)
        self.assertGreaterEqual(len(fault_ticks), 8)
        self.assertTrue(all(b - a < 0.021 for a, b in zip(fault_ticks, fault_ticks[1:])))
        self.assertEqual([call for call in up.calls if call[0] == "speed" and call[2]],
                         [("speed", 1, config["climb"]["approach_speed"])])
        self.assertFalse(hardware.opened)


if __name__ == "__main__":
    unittest.main()
