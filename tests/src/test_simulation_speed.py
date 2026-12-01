"""实时轮速倍率：保留同一时钟、发送间隔、输入检查和停车保护。"""

import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.models import Command, WheelCommand
from simulation.config import load
from simulation.session import Session


class SimulationSpeedTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()
        self.cfg['random_layout']['enabled'] = False
        self.s = Session(self.cfg, self.robot, 'push')
        self.s.world.blocks = []
        self.s.world.x = self.s.world.y = self.s.world.yaw = 0.
        self.s.hardware.open()
        self.addCleanup(self.s.hardware.close)

    def pump(self, command):
        for _ in range(60):
            if self.s.hardware.apply(command):
                return
            self.s.world.advance(.02)
        self.fail('目标指令未在发送间隔后完成')

    def test_live_change_updates_same_command_and_motion_without_speeding_clock(self):
        command = Command(WheelCommand(100, 100))
        self.pump(command)
        w, hw = self.s.world, self.s.hardware
        w.x = w.y = w.yaw = 0.
        w.advance(.5)
        normal_distance = w.x
        before_time, before_writes = w.now, len(hw.up.writes)
        self.s.set_drive_speed(200)
        self.assertEqual(w.now, before_time)
        self.assertEqual(len(hw.up.writes), before_writes)  # 界面线程不发送总线指令。
        self.assertEqual(self.s.speed, 1)
        self.pump(command)
        self.assertEqual(w.wheel_speeds(), (200, 200))
        w.x = w.y = w.yaw = 0.
        w.advance(.5)
        self.assertAlmostEqual(w.x, 2*normal_distance)
        self.assertEqual(hw.history[-1][1], Command(WheelCommand(200, 200)))
        stamps = [t for t, *_ in hw.up.writes]
        self.assertTrue(all(b-a >= .05-1e-8 for a,b in zip(stamps, stamps[1:])))

    def test_pair_limits_preserve_direction_ratio_and_support_pose(self):
        self.s.set_drive_speed(300)
        for left, right in ((900, 450), (0, -600), (-1023, 1023)):
            with self.subTest(wheels=(left, right)):
                self.pump(Command(WheelCommand(left, right), 'front'))
                actual = self.s.world.wheel_speeds()
                self.assertLessEqual(max(abs(v) for v in actual), 1023)
                self.assertEqual(actual[0] == 0, left == 0)
                self.assertEqual(actual[1] == 0, right == 0)
                self.assertTrue(all(v*original >= 0 for v,original in zip(actual,(left,right))))
                if left and right:
                    self.assertLess(abs(actual[0]/actual[1]-left/right), .003)
                self.assertEqual(self.s.hardware.history[-1][1].support, 'front')
                self.assertEqual(tuple(self.s.world.servos[i] for i in self.robot['support']['ids']),
                                 tuple(self.robot['support']['poses']['front']))

    def test_stop_cancels_pending_scaled_targets_and_stays_zero_after_adjustment(self):
        command = Command(WheelCommand(100, 100))
        self.s.set_drive_speed(200)
        self.pump(command)
        self.s.set_drive_speed(300)
        self.s.hardware.apply(command)
        before = len(self.s.hardware.up.writes)
        self.pump(Command())
        self.s.set_drive_speed(150)
        self.pump(Command())
        self.assertEqual(self.s.world.wheel_speeds(), (0, 0))
        self.assertTrue(all(v == 0 for _,kind,_,v in self.s.hardware.up.writes[before:] if kind == 'speed'))

    def test_invalid_original_command_is_not_hidden_by_scaling(self):
        self.pump(Command(WheelCommand(100, 100)))
        self.s.set_drive_speed(50)
        with self.assertRaises(ValueError):
            self.s.hardware.apply(Command(WheelCommand(2046, 2046)))
        self.assertTrue(self.s.hardware.output_failed)
        self.assertEqual(self.s.world.wheel_speeds(), (0, 0))

    def test_settings_validate_record_changes_and_leave_config_unchanged(self):
        original_robot, original_sim = copy.deepcopy(self.robot), copy.deepcopy(self.cfg)
        for invalid in (True, 0, 49, 301, '200', float('nan'), float('inf')):
            with self.subTest(value=invalid), self.assertRaises(ValueError):
                self.s.set_drive_speed(invalid)
        self.assertEqual(self.s.hardware.drive_speed_percent, 100)
        self.s.set_drive_speed(50)
        self.pump(Command(WheelCommand(100, 100)))
        self.assertEqual(self.s.world.wheel_speeds(), (50, 50))
        self.s.set_drive_speed(200)
        self.s.set_drive_speed(200)
        summary = self.s.summary()
        self.assertEqual(summary['drive_speed_percent'], 200)
        self.assertEqual(summary['playback_speed'], 1)
        self.assertEqual([item['percent'] for item in summary['drive_speed_changes']], [100, 50, 200])
        self.assertEqual(self.robot, original_robot)
        self.assertEqual(self.cfg, original_sim)

    def test_live_full_mission_and_fast_push_keep_sampling_and_edge_protection(self):
        normal = Session(self.cfg, self.robot, 'mission')
        self.assertEqual(normal.run(), 0)
        live = Session(self.cfg, self.robot, 'mission')
        sleep = live.sleep
        def adjusted_sleep(delay):
            if live.world.now >= 4:
                live.set_drive_speed(200)
            sleep(delay)
        live.sleep = adjusted_sleep
        self.assertEqual(live.run(), 0)
        self.assertLess(live.world.now, normal.world.now*.85)
        self.assertGreater(live.world.blocks[0]['pushed_distance_m'], .1)
        self.assertEqual(live.push_report['outcome'], 'edge_reached_unverified')
        self.assertFalse(live.world.fell)
        self.assertEqual(live.world.wheel_speeds(), (0, 0))
        self.assertGreater(live.drive_speed_changes[-1]['time_s'], 0)
        stamps = live.hardware.sample_times
        self.assertTrue(all(abs(b-a-.02) < 1e-8 for a,b in zip(stamps,stamps[1:])))
        for name, expected in (('push-angled', 0), ('edge', 1)):
            s = Session(self.cfg, self.robot, name)
            s.set_drive_speed(300)
            self.assertEqual(s.run(), expected)
            self.assertFalse(s.world.fell)
            self.assertEqual(s.world.wheel_speeds(), (0, 0))
            if name == 'push-angled':
                self.assertTrue(s.world.blocks[0]['dropped'])


if __name__ == '__main__':
    unittest.main()
