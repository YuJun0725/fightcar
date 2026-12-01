"""自主登台的可重复离线验证；无实物、网络或真实时间等待。"""

from copy import deepcopy
from dataclasses import replace
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.app import run
from fightcar.behaviors.climb import ClimbBehavior
from fightcar.config import load_config, validate_config
from fightcar.hardware.simulated import SimulatedHardware
from fightcar.models import Command, Observation, SensorSnapshot, WheelCommand
from fightcar.perception.platform import PlatformPerception


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(seconds, 0.001)


def frame(photo=(0,), walls=(2,), gray=(1000, 1000)):
    adc, io = [50] * 10, [1] * 8
    for channel in photo:
        io[channel] = 0
    for channel in walls:
        adc[channel] = 500
    adc[4:6] = gray
    return SensorSnapshot(0.0, tuple(adc), tuple(io))


class PerceptionTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.perception = PlatformPerception(self.config)

    def test_front_and_rear_are_symmetric(self):
        front = self.perception.observe(frame())
        rear = self.perception.observe(frame((2,), (0,)))
        self.assertEqual(front.aligned, "front")
        self.assertEqual(rear.aligned, "rear")

    def test_side_corner_or_fence_cannot_start_climb(self):
        for photo, walls in (((3,), (1,)), ((1,), (3,)), ((0, 3), (2,)),
                             ((0, 1), (2,)), ((0,), (0, 2)), ((0,), (1, 2)), ((0,), ())):
            with self.subTest(photo=photo, walls=walls):
                self.assertIsNone(self.perception.observe(frame(photo, walls)).aligned)

    def test_independent_gray_thresholds_and_hysteresis(self):
        self.assertEqual(self.perception.observe(frame(gray=(3000, 900))).platform, "partial")
        self.assertEqual(self.perception.observe(frame(gray=(1500, 900))).platform, "partial")
        self.assertEqual(self.perception.observe(frame(gray=(1300, 900))).platform, "below")
        self.assertEqual(self.perception.observe(frame(gray=(2200, 2200))).platform, "on")
        self.assertEqual(self.perception.observe(frame(gray=(1500, 1500))).platform, "on")


class BehaviorTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.behavior = ClimbBehavior(self.config)
        self.front = Observation("below", ("front",), ("rear",), "front")

    def tick(self, now, observation=None):
        command = self.behavior.tick(observation or self.front, now)
        self.behavior.mark_applied(now)
        return command

    def reach_approach(self):
        self.assertEqual(self.tick(0).wheels, WheelCommand())
        self.tick(0.41)  # initialize -> locate
        self.tick(0.42)  # locate -> align
        self.tick(0.43)  # 首个稳定对准采样
        self.tick(0.75)  # align -> prepare
        self.tick(1.16)  # prepare -> approach
        self.assertEqual(self.behavior.state, "approach")

    def test_initialize_finishes_after_actuation_not_before(self):
        self.behavior.tick(self.front, 0)
        self.behavior.tick(self.front, 5)
        self.assertEqual(self.behavior.state, "initialize")
        self.behavior.mark_applied(5)
        self.behavior.tick(self.front, 5.2)
        self.assertEqual(self.behavior.state, "initialize")
        self.behavior.tick(self.front, 5.41)
        self.assertEqual(self.behavior.state, "locate")

    def test_corner_turn_direction_and_timeout(self):
        self.tick(0)
        self.tick(0.41)
        for directions, sign in ((("front", "left"), -1), (("front", "right"), 1)):
            with self.subTest(directions=directions):
                self.behavior = ClimbBehavior(self.config)
                self.tick(0)
                self.tick(0.41)
                corner = Observation("below", directions, (), None)
                command = self.tick(0.42, corner)
                self.assertEqual(command.wheels.left, sign * self.config["climb"]["align_speed"])
                self.assertEqual(command.support, None)
                command = self.tick(9, corner)
                self.assertEqual(command.wheels, WheelCommand())
                self.assertEqual(self.behavior.state, "fault")

    def test_lost_alignment_before_contact_stops(self):
        self.reach_approach()
        lost = Observation("below", (), ("front", "rear"), None)
        command = self.tick(1.2, lost)
        self.assertEqual(command, Command())
        self.assertEqual(self.behavior.state, "fault")

    def test_one_gray_high_at_start_does_not_drive(self):
        command = self.tick(0, replace(self.front, platform="partial"))
        self.assertEqual(command, Command())
        self.assertEqual(self.behavior.state, "fault")

    def test_both_high_stop_immediately_but_need_confirmation(self):
        self.reach_approach()
        high = replace(self.front, platform="on")
        self.assertEqual(self.tick(1.3, high).wheels, WheelCommand())
        self.assertFalse(self.behavior.done)
        self.tick(1.5, high)
        self.assertFalse(self.behavior.done)
        self.assertEqual(self.tick(1.61, high).wheels, WheelCommand())
        self.assertEqual(self.behavior.state, "complete")

    def test_gray_spike_pauses_without_replaying_full_motion(self):
        self.reach_approach()
        high = replace(self.front, platform="on")
        self.tick(1.76, high)  # approach 已执行0.60秒
        self.tick(1.80, high)
        self.tick(1.90)  # 恢复，只剩0.10秒
        self.assertEqual(self.behavior.state, "approach")
        self.tick(2.02)
        self.assertEqual(self.behavior.state, "lift_leading")

    def test_preparation_signal_loss_returns_to_locate_without_advancing(self):
        self.tick(0)
        self.tick(0.41)
        self.tick(0.42)
        self.tick(0.43)
        self.tick(0.75)
        self.assertEqual(self.behavior.state, "prepare")
        self.tick(0.8, Observation("below", ("left",), ("right",), None))
        self.assertEqual(self.behavior.state, "locate")
        self.assertFalse(self.behavior.done)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.clock = Clock()

    def execute(self, hardware):
        with self.assertLogs("fightcar", level="INFO") as output:
            result = run(self.config, hardware, self.clock, self.clock.sleep)
        self.assertFalse(hardware.opened)
        self.assertEqual(hardware.last_command.wheels, WheelCommand())
        return result, output.output

    def test_scripted_front_rear_left_right_corner_success(self):
        for scenario in ("front", "rear", "left", "right", "corner"):
            with self.subTest(scenario=scenario):
                hardware = SimulatedHardware(self.config, scenario, self.clock)
                result, logs = self.execute(hardware)
                self.assertEqual(result, 0)
                self.assertTrue(any("state=complete" in line for line in logs))
                poses = [command.support for _, command in hardware.history if command.support]
                first, second = ("rear", "front") if scenario == "rear" else ("front", "rear")
                self.assertLess(poses.index(first), poses.index(second))
                straight = [command.wheels.left for _, command in hardware.history
                            if command.wheels.left == command.wheels.right and command.wheels.left]
                self.assertTrue(straight)
                self.assertTrue(all(value < 0 if scenario == "rear" else value > 0 for value in straight))

    def test_unknown_position_and_failed_climb_stop_without_success(self):
        for scenario in ("blocked", "failed-climb"):
            hardware = SimulatedHardware(self.config, scenario, self.clock)
            result, logs = self.execute(hardware)
            self.assertEqual(result, 1)
            self.assertTrue(any("state=fault" in line for line in logs))
            self.assertFalse(any("state=complete" in line for line in logs))

    def test_total_timeout_stops(self):
        self.config["runtime"]["max_run_s"] = 0.2
        hardware = SimulatedHardware(self.config, "left", self.clock)
        result, logs = self.execute(hardware)
        self.assertEqual(result, 1)
        self.assertTrue(any("任务总时长超限" in line for line in logs))

    def test_stale_or_raising_read_and_interrupt_close_hardware(self):
        for failure in ("stale", "exception", "interrupt"):
            hardware = SimulatedHardware(self.config, "left", self.clock)
            original_read = hardware.read

            def read():
                if failure == "exception":
                    raise OSError("read failed")
                if failure == "interrupt":
                    raise KeyboardInterrupt
                return replace(original_read(), timestamp=self.clock() - 2)

            hardware.read = read
            result, _ = self.execute(hardware)
            self.assertEqual(result, 130 if failure == "interrupt" else 1)

    def test_help_and_module_import_do_not_load_vendor(self):
        env = dict(os.environ, PYTHONPATH=str(ROOT / "src"))
        check = subprocess.run([sys.executable, "-c", "import fightcar.app; "
                                "import sys; assert '_fightcar_uptech' not in sys.modules"],
                               env=env, capture_output=True, text=True, timeout=10)
        self.assertEqual(check.returncode, 0, check.stderr)
        help_result = subprocess.run([sys.executable, "-m", "fightcar.app", "--help"],
                                     env=env, capture_output=True, timeout=10)
        self.assertEqual(help_result.returncode, 0, help_result.stderr)


class ConfigurationTests(unittest.TestCase):
    def test_rejects_bad_motion_configuration_before_open(self):
        source = load_config()
        changes = [("drive", "right_id", 1), ("support", "ids", [1, 6, 7, 8]),
                   ("climb", "climb_speed", 2000), ("runtime", "period_s", float("nan")),
                   ("sensors", "gray_channels", [0, 5]), ("sensors", "gray_off", [1800, 1400])]
        for section, key, value in changes:
            config = deepcopy(source)
            config[section][key] = value
            with self.subTest(section=section, key=key), self.assertRaises(ValueError):
                validate_config(config)


if __name__ == "__main__":
    unittest.main()
