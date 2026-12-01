"""比赛硬件出口的故障测试。全程使用假接口，不加载 libuptech.so。"""

from copy import deepcopy
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.models import Command, SensorSnapshot, WheelCommand
from fightcar.control.safety import validate_command, validate_snapshot
from fightcar.hardware.simulated import SimulatedHardware
from fightcar.hardware.uptech_adapter import UpTechHardware


class Clock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now


class FakeUpTech:
    def __init__(self):
        self.calls = []
        self.adc = [100] * 10
        self.io = [1] * 8
        self.failure = None
        self.stop_failure_id = None
        self.move_failure_id = None
        self.read_hook = lambda: None

    def record(self, name, *args):
        self.calls.append((name,) + args)
        if self.failure == name:
            raise OSError("injected " + name)

    def CDS_Open(self):
        self.record("cds_open")

    def CDS_Close(self):
        self.record("cds_close")

    def CDS_SetMode(self, motor_id, mode):
        self.record("mode", motor_id, mode)

    def CDS_SetSpeed(self, motor_id, speed):
        self.record("speed", motor_id, speed)
        if speed == 0 and motor_id == self.stop_failure_id:
            raise OSError("injected stop")
        if speed != 0 and motor_id == self.move_failure_id:
            raise OSError("injected motion send")

    def CDS_SetAngle(self, servo_id, position, speed):
        self.record("angle", servo_id, position, speed)

    def ADC_IO_Open(self):
        self.record("adc_open")

    def ADC_IO_Close(self):
        self.record("adc_close")

    def ADC_IO_SetIOMode(self, channel, mode):
        self.record("io_mode", channel, mode)

    def ADC_Get_All_Channel(self):
        self.record("read_adc")
        self.read_hook()
        return self.adc

    def ADC_IO_GetAllInputLevel(self):
        self.record("read_io")
        return self.io


class HardwareTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / "config" / "robot.json").read_text(encoding="utf-8"))
        self.clock = Clock()
        self.up = FakeUpTech()
        self.sleep = patch("time.sleep")
        self.sleep.start()
        self.addCleanup(self.sleep.stop)

    def hardware(self):
        return UpTechHardware(self.config, factory=lambda: self.up, clock=self.clock)

    def drain(self, hardware, command):
        for _ in range(100):
            if hardware.apply(command):
                return
            self.clock.now += 0.06
        self.fail("调度未完成")

    def test_direction_mapping_and_refresh(self):
        hardware = self.hardware()
        hardware.open()
        self.up.calls.clear()
        command = Command(WheelCommand(200, 150))
        self.drain(hardware, command)
        self.assertEqual(self.up.calls, [("speed", 1, 200), ("speed", 2, -150)])
        hardware.apply(command)
        self.assertEqual(len(self.up.calls), 2)
        self.clock.now += self.config["drive"]["refresh_s"] + 0.01
        self.drain(hardware, command)
        self.assertEqual(len(self.up.calls), 4)
        hardware.close()
        self.config["drive"]["reverse"] = True
        hardware = self.hardware()
        hardware.open()
        self.drain(hardware, command)
        self.assertEqual(self.up.calls[-2:], [("speed", 1, -200), ("speed", 2, 150)])
        hardware.close()

    def test_reversal_stops_both_before_changing_claws(self):
        hardware = self.hardware()
        hardware.open()
        self.drain(hardware, Command(WheelCommand(200, 200), "stowed"))
        self.up.calls.clear()
        self.drain(hardware, Command(WheelCommand(-200, -200), "rear"))
        self.assertEqual(self.up.calls[:4], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertEqual(self.up.calls[4][0], "angle")
        self.assertEqual(self.up.calls[-2:], [("speed", 1, -200), ("speed", 2, 200)])
        hardware.close()

    def test_stop_failure_still_attempts_other_side_and_blocks_reverse(self):
        hardware = self.hardware()
        hardware.open()
        self.drain(hardware, Command(WheelCommand(200, 200)))
        self.up.calls.clear()
        self.up.stop_failure_id = 1
        with self.assertLogs("fightcar.hardware.uptech_adapter", level="ERROR"), self.assertRaises(OSError):
            self.drain(hardware, Command(WheelCommand(-200, -200)))
        # 首次调度停车失败后，退出路径仍逐路重试；不发送反转。
        self.assertEqual(self.up.calls[-4:], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertFalse(any(call[0] == "speed" and call[2] != 0 for call in self.up.calls))
        self.up.stop_failure_id = None
        hardware.close()

    def test_support_pose_sent_only_when_changed(self):
        hardware = self.hardware()
        hardware.open()
        self.up.calls.clear()
        self.drain(hardware, Command(support="front"))
        expected = [("angle", motor_id, position, self.config["support"]["speed"])
                    for motor_id, position in zip(self.config["support"]["ids"],
                                                  self.config["support"]["poses"]["front"])]
        self.assertEqual(self.up.calls, expected)
        hardware.apply(Command(support="front"))
        hardware.apply(Command())
        self.assertEqual(self.up.calls, expected)
        hardware.close()

    def test_open_only_configured_devices_and_does_not_move_claws(self):
        hardware = self.hardware()
        hardware.open()
        modes = [call for call in self.up.calls if call[0] == "mode"]
        self.assertEqual(modes, [("mode", 1, 1), ("mode", 2, 1)] +
                         [("mode", servo_id, 0) for servo_id in self.config["support"]["ids"]])
        self.assertEqual(self.up.calls[1:5], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        self.assertFalse(any(call[0] == "angle" for call in self.up.calls))
        hardware.close()
        self.assertFalse(any(call[0] == "angle" for call in self.up.calls))

    def test_read_copies_both_batches_and_timestamps_start(self):
        hardware = self.hardware()
        hardware.open()
        start = self.clock.now
        self.up.read_hook = lambda: setattr(self.clock, "now", self.clock.now + 0.1)
        self.up.calls.clear()
        snapshot = hardware.read()
        self.up.adc[0], self.up.io[0] = 999, 0
        self.assertEqual(snapshot.adc[0], 100)
        self.assertEqual(snapshot.io[0], 1)
        self.assertEqual(snapshot.timestamp, start)
        self.assertEqual(self.up.calls, [("read_adc",), ("read_io",)])
        hardware.close()

    def test_partial_open_failure_cleans_every_attempted_module(self):
        for failure in ("cds_open", "mode", "adc_open", "io_mode"):
            with self.subTest(failure=failure):
                self.up = FakeUpTech()
                self.up.failure = failure
                hardware = self.hardware()
                with self.assertRaises(OSError):
                    hardware.open()
                self.assertIn(("cds_close",), self.up.calls)
                if failure in ("adc_open", "io_mode"):
                    self.assertIn(("adc_close",), self.up.calls)
                self.assertFalse(hardware.opened)

    def test_servo_failure_while_driving_requests_both_wheels_stop(self):
        hardware = self.hardware()
        hardware.open()
        self.drain(hardware, Command(WheelCommand(200, 200), "stowed"))
        self.up.calls.clear()
        self.up.failure = "angle"
        with self.assertRaises(OSError):
            self.drain(hardware, Command(WheelCommand(200, 200), "front"))
        self.assertEqual(self.up.calls[-4:], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        hardware.close()

    def test_second_wheel_send_failure_stops_already_started_first_wheel(self):
        hardware = self.hardware()
        hardware.open()
        self.up.move_failure_id = 2
        self.up.calls.clear()
        with self.assertRaises(OSError):
            self.drain(hardware, Command(WheelCommand(200, 200)))
        self.assertEqual(self.up.calls[:2], [("speed", 1, 200), ("speed", 2, -200)])
        self.assertEqual(self.up.calls[-4:], [("speed", 1, 0), ("speed", 2, 0)] * 2)
        hardware.close()

    def test_vendor_factory_is_not_called_by_construction(self):
        calls = []

        def factory():
            calls.append("load")
            return self.up

        hardware = UpTechHardware(self.config, factory=factory, clock=self.clock)
        self.assertEqual(calls, [])
        hardware.open()
        self.assertEqual(calls, ["load"])
        hardware.close()

    def test_close_failure_does_not_skip_cds_close_and_is_idempotent(self):
        hardware = self.hardware()
        hardware.open()
        self.up.failure = "adc_close"
        with self.assertRaises(RuntimeError):
            hardware.close()
        self.assertEqual(self.up.calls[-1], ("cds_close",))
        previous = list(self.up.calls)
        hardware.close()
        self.assertEqual(previous, self.up.calls)

    def test_invalid_output_is_stopped_before_any_motion(self):
        hardware = self.hardware()
        hardware.open()
        self.up.calls.clear()
        with self.assertRaises(ValueError):
            hardware.apply(Command(WheelCommand(2000, 2000), "front"))
        self.assertEqual(self.up.calls, [("speed", 1, 0), ("speed", 2, 0)] * 2)
        hardware.close()

    def test_snapshot_rejects_stale_future_invalid_lengths_and_values(self):
        valid = SensorSnapshot(self.clock.now, (65535,) * 10, (1,) * 8)
        validate_snapshot(valid, self.clock.now, self.config)
        invalid = [
            SensorSnapshot(self.clock.now - self.config["runtime"]["max_sensor_age_s"] - 0.01,
                           valid.adc, valid.io),
            SensorSnapshot(self.clock.now + 0.01, valid.adc, valid.io),
            SensorSnapshot(float("nan"), valid.adc, valid.io),
            SensorSnapshot(self.clock.now, (1,) * 9, valid.io),
            SensorSnapshot(self.clock.now, (-1,) * 10, valid.io),
            SensorSnapshot(self.clock.now, (65536,) * 10, valid.io),
            SensorSnapshot(self.clock.now, valid.adc, (2,) * 8),
        ]
        for snapshot in invalid:
            with self.subTest(snapshot=snapshot), self.assertRaises(ValueError):
                validate_snapshot(snapshot, self.clock.now, self.config)
        for command in (Command(WheelCommand(True, 0)), Command(support="unknown")):
            with self.assertRaises(ValueError):
                validate_command(command)

    def test_simulator_alignment_and_success_are_explicit_scripted_events(self):
        hardware = SimulatedHardware(self.config, "left", self.clock)
        hardware.open()
        photo = self.config["sensors"]["photo_channels"]
        active = self.config["sensors"]["photo_active_level"]
        self.assertEqual(hardware.read().io[photo[3]], active)
        hardware.set_state("align", self.clock.now)
        self.clock.now += 0.61
        frame = hardware.read()
        self.assertEqual(frame.io[photo[0]], active)
        self.assertNotEqual(frame.io[photo[3]], active)
        hardware.set_state("lift_trailing", self.clock.now)
        self.clock.now += 0.51
        frame = hardware.read()
        self.assertTrue(all(frame.adc[channel] >= threshold for channel, threshold in zip(
            self.config["sensors"]["gray_channels"], self.config["sensors"]["gray_on"])))
        hardware.apply(Command(WheelCommand(200, 200), "front"))
        hardware.close()
        self.assertEqual(hardware.last_command.wheels, WheelCommand())
        self.assertEqual(hardware.pose, "front")

    def test_failed_climb_never_produces_success_feedback(self):
        hardware = SimulatedHardware(deepcopy(self.config), "failed-climb", self.clock)
        hardware.open()
        hardware.set_state("lift_trailing", self.clock.now)
        self.clock.now += 10
        frame = hardware.read()
        self.assertTrue(all(frame.adc[channel] < threshold for channel, threshold in zip(
            self.config["sensors"]["gray_channels"], self.config["sensors"]["gray_off"])))
        hardware.close()


if __name__ == "__main__":
    unittest.main()
