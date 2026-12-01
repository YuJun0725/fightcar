"""比赛测距滤波：尖峰、阶跃、采样空档及原始值保留；不连接硬件。"""

from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.app import run
from fightcar.config import distance_filter_config, load_config, validate_config
from fightcar.hardware.simulated import SimulatedHardware
from fightcar.models import SensorSnapshot, WheelCommand
from fightcar.perception.filters import DistanceFilter
from fightcar.perception.platform import PlatformPerception


def options(method, **extra):
    return {"distance_filter": dict(method=method, **extra)}


class FilterTests(unittest.TestCase):
    def test_none_returns_raw_values(self):
        filter_ = DistanceFilter(options("none"))
        for index, values in enumerate(((100, 200, 300, 400), (900, 0, 65535, 150))):
            self.assertEqual(filter_.update(values, index * 0.04), values)

    def test_median_rejects_one_spike_on_each_channel_independently(self):
        filter_ = DistanceFilter(options("median", window=3))
        baseline = (100, 200, 300, 400)
        filter_.update(baseline, 0)
        filter_.update(baseline, 0.04)
        self.assertEqual(filter_.update((900, 10, 800, 50), 0.08), baseline)
        self.assertEqual(filter_.update(baseline, 0.12), baseline)

    def test_three_point_median_step_needs_only_one_more_sample(self):
        filter_ = DistanceFilter(options("median", window=3))
        output = [filter_.update((value,) * 4, index * 0.04)[0]
                  for index, value in enumerate((0, 0, 0, 1000, 1000))]
        self.assertEqual(output, [0, 0, 0, 0, 1000])

    def test_mean_warmup_outputs_immediately_and_uses_last_three_samples(self):
        filter_ = DistanceFilter(options("mean", window=3))
        output = [filter_.update((value,) * 4, index * 0.04)[0]
                  for index, value in enumerate((100, 200, 300, 700))]
        self.assertEqual(output, [100, 150, 200, 400])

    def test_ema_alpha_controls_response_and_first_sample_seeds_it(self):
        filter_ = DistanceFilter(options("ema", alpha=0.7))
        self.assertEqual(filter_.update((100,) * 4, 0), (100,) * 4)
        self.assertEqual(filter_.update((500,) * 4, 0.04), (380,) * 4)
        self.assertEqual(filter_.update((500,) * 4, 0.08), (464,) * 4)

    def test_window_one_or_alpha_one_are_identity(self):
        for method in ("median", "mean", "ema"):
            filter_ = DistanceFilter(options(method, window=1, alpha=1))
            for i, value in enumerate((150, 0, 65535)):
                self.assertEqual(filter_.update((value,) * 4, i * 0.04), (value,) * 4)

    def test_gap_or_nonincreasing_time_resets_without_old_value_tail(self):
        for method in ("median", "mean", "ema"):
            for timestamp in (0.5, 0.04, 0):
                with self.subTest(method=method, timestamp=timestamp):
                    filter_ = DistanceFilter(options(method, window=3, reset_after_s=0.25))
                    filter_.update((100,) * 4, 0)
                    filter_.update((100,) * 4, 0.04)
                    self.assertEqual(filter_.update((900,) * 4, timestamp), (900,) * 4)

    def test_clear_history_between_runs(self):
        filter_ = DistanceFilter(options("median"))
        filter_.update((100,) * 4, 0)
        filter_.update((100,) * 4, 0.04)
        filter_.reset()
        self.assertEqual(filter_.update((900,) * 4, 0.08), (900,) * 4)


class ConfigurationTests(unittest.TestCase):
    def test_legacy_config_remains_unfiltered_and_is_not_modified(self):
        config = load_config()
        del config["sensors"]["distance_filter"]
        before = deepcopy(config)
        validate_config(config)
        self.assertEqual(distance_filter_config(config["sensors"])["method"], "none")
        self.assertEqual(config, before)

    def test_all_modes_accept_new_config(self):
        config = load_config()
        for method in ("none", "median", "mean", "ema"):
            config["sensors"]["distance_filter"] = {"method": method}
            validate_config(config)

    def test_invalid_filter_parameters_fail_before_hardware_open(self):
        source = load_config()
        invalid = [None, [], {"method": "typo"}, {"enabled": True},
                   {"window": 0}, {"window": True}, {"window": 3.5}, {"window": 33},
                   {"method": "median", "window": 2}, {"alpha": 0}, {"alpha": 1.1},
                   {"alpha": float("nan")}, {"alpha": True}, {"reset_after_s": 0}]
        for value in invalid:
            config = deepcopy(source)
            config["sensors"]["distance_filter"] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate_config(config)


class IntegrationTests(unittest.TestCase):
    def frame(self, stamp, front=50, gray=1000):
        adc = [50, 50, 500, 50, gray, gray, 0, 0, 0, 0]
        adc[0] = front
        return SensorSnapshot(stamp, tuple(adc), (0, 1, 1, 1, 1, 1, 1, 1))

    def test_only_distance_channels_are_filtered_and_raw_frame_survives(self):
        config = load_config()
        filtered = PlatformPerception(config)
        raw_config = deepcopy(config)
        raw_config["sensors"]["distance_filter"]["method"] = "none"
        raw = PlatformPerception(raw_config)
        filtered.observe(self.frame(0))
        filtered.observe(self.frame(0.04))
        sample = self.frame(0.08, front=900, gray=2200)
        observation = filtered.observe(sample)
        self.assertEqual(observation.aligned, "front")
        self.assertEqual(observation.distance_adc, (50, 50, 500, 50))
        self.assertEqual(observation.platform, "on")  # 灰度立即变化，没有被测距滤波拖延
        self.assertIsNone(raw.observe(sample).aligned)
        self.assertEqual(sample.adc[0], 900)
        self.assertEqual(sample.io[0], 0)

    def test_nondefault_channel_mapping_uses_config_order(self):
        config = load_config()
        config["sensors"]["distance_channels"] = [8, 3, 7, 0]
        perception = PlatformPerception(config)
        frame = self.frame(0)
        adc = list(frame.adc)
        adc[8], adc[3], adc[7], adc[0] = 11, 22, 333, 44
        self.assertEqual(perception.observe(replace(frame, adc=tuple(adc))).distance_adc,
                         (11, 22, 333, 44))

    def test_all_filter_modes_complete_success_and_stop_on_failure(self):
        class Clock:
            now = 100.0

            def __call__(self):
                return self.now

            def sleep(self, seconds):
                self.now += max(seconds, 0.001)

        for method in ("none", "median", "mean", "ema"):
            for scenario in ("left", "rear", "failed-climb", "blocked"):
                with self.subTest(method=method, scenario=scenario):
                    config = load_config()
                    config["sensors"]["distance_filter"]["method"] = method
                    clock = Clock()
                    hardware = SimulatedHardware(config, scenario, clock)
                    with self.assertLogs("fightcar", level="INFO") as output:
                        result = run(config, hardware, clock, clock.sleep)
                    self.assertEqual(result, 1 if scenario in ("failed-climb", "blocked") else 0)
                    self.assertFalse(hardware.opened)
                    self.assertEqual(hardware.last_command.wheels, WheelCommand())
                    self.assertTrue(any("distance_raw=" in line and "distance_used=" in line
                                        for line in output.output))
                    self.assertTrue(any("distance_filter=" in line for line in output.output))


if __name__ == "__main__":
    unittest.main()
