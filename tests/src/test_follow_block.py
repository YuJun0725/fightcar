"""持续跟随的距离闭环、锁定、保护优先级及资源清理；全部离线。"""

import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from fightcar.approach import ApproachTask, SimulatedPositions
from fightcar.behaviors.follow_block import FollowBlockBehavior
from fightcar.config import load_config, follow_config, approach_config, validate_config
from fightcar.follow import run
from fightcar.hardware.simulated import SimulatedHardware
from fightcar.models import Command, PositionFrame, SensorSnapshot
from test_approach_block import Clock, point


class FollowTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.cfg['approach_block']['target_ids'] = ['block:a', 'block:b']
        self.b = FollowBlockBehavior(self.cfg)
        self.b.mark_applied(0)
        self.now = .5

    def tick(self, z=.5, x=0, **kwargs):
        self.now += .1
        return self.b.tick(PositionFrame(self.now, (point(x=x, z=z, **kwargs),)), self.now)

    def locked(self, z=.5):
        for _ in range(6):
            self.tick(z)
        self.assertEqual(self.b.target_id, 'block:a')

    def test_hold_is_not_terminal_and_restarts_in_both_directions(self):
        self.locked()
        self.assertEqual(self.b.state, 'hold')
        self.assertFalse(self.b.done)
        forward = self.tick(.8).wheels
        self.assertGreater(forward.left, 0)
        self.assertEqual(forward.left, forward.right)
        self.assertEqual(self.tick(.5), Command())
        backward = self.tick(.35).wheels
        self.assertLess(backward.left, 0)
        self.assertEqual(backward.left, backward.right)
        self.assertEqual(self.b.state, 'backoff')
        self.assertEqual(self.tick(.5), Command())
        self.assertGreater(self.tick(.7).wheels.left, 0)
        self.assertFalse(self.b.done)

    def test_distance_hysteresis_and_raw_measurement_prevent_chatter(self):
        self.locked()
        for z in (.53, .55, .45, .47):
            self.assertEqual(self.tick(z), Command())
        self.assertGreater(self.tick(.57).wheels.left, 0)
        self.assertGreater(self.tick(.55).wheels.left, 0)
        self.assertEqual(self.tick(.53), Command())
        self.assertEqual(self.tick(.8, raw_z=.52), Command())
        self.assertEqual(self.tick(.3, raw_z=.48), Command())

    def test_speed_limit_steering_and_large_angle_realign(self):
        self.locked()
        right = self.tick(.8, x=.08).wheels
        self.assertGreater(right.left, right.right)
        reverse = self.tick(.3, x=.03).wheels
        self.assertLessEqual(reverse.left, 0)
        self.assertLess(reverse.right, reverse.left)
        self.assertLessEqual(abs((reverse.left+reverse.right)/2), 120)
        self.assertLessEqual(abs((self.tick(4).wheels.left)), 200)
        turn = self.tick(.7, x=.7).wheels
        self.assertEqual(self.b.state, 'align')
        self.assertGreater(turn.left, 0)
        self.assertEqual(turn.left, -turn.right)

    def test_loss_staleness_same_target_reacquisition_and_timeout(self):
        self.locked(.8)
        self.assertEqual(self.tick(.3, identity='block:b'), Command())
        self.assertEqual(self.b.state, 'lost')
        self.assertEqual(self.b.target_id, 'block:a')
        for _ in range(3):
            self.tick(.8)
        self.assertEqual(self.b.state, 'follow')
        self.assertEqual(self.b.tick(PositionFrame(self.now-1, (point(),)), self.now), Command())
        self.now += 2.1
        self.assertEqual(self.b.tick(PositionFrame(self.now, ()), self.now), Command())
        self.assertEqual(self.b.state, 'fault')

    def test_too_close_invalid_data_and_post_edge_freshness(self):
        self.locked()
        self.b.resume_after_edge(self.now+.05)
        self.assertEqual(self.b.tick(PositionFrame(self.now, (point(),)), self.now+.05), Command())
        self.assertEqual(self.b.target_id, 'block:a')
        self.assertEqual(self.tick(float('nan')), Command())
        self.assertNotEqual(self.b.state, 'complete')
        self.assertEqual(self.tick(.7, raw_z=.19), Command())
        self.assertEqual(self.b.state, 'fault')
        self.assertEqual(self.tick(.8), Command())

    def test_edge_preempts_camera_even_when_backing_up(self):
        clock = Clock()
        source = Mock()
        source.latest.side_effect = lambda: PositionFrame(clock.now, (point(z=.3),))
        task = ApproachTask(self.cfg, source, 0, clock, behavior_factory=FollowBlockBehavior)
        def snapshot(now, edge=False, gray=False):
            adc = [2000]*10
            if gray:
                adc[self.cfg['sensors']['gray_channels'][1]] = 0
            io = [0]*8
            if edge:
                io[self.cfg['sensors']['edge_photo']['channels'][2]] = 1
            return SensorSnapshot(now, tuple(adc), tuple(io))
        task.guard.update(snapshot(0), 0)
        for i in range(1, 30):
            clock.now = i*.1
            command = task.tick(snapshot(clock.now), clock.now)
            task.mark_applied(clock.now)
            if task.behavior.state == 'backoff':
                break
        self.assertEqual(task.behavior.state, 'backoff')
        self.assertLess(command.wheels.left, 0)
        self.assertTrue(source.latest.called)
        source.latest.reset_mock()
        clock.now += .1
        self.assertEqual(task.tick(snapshot(clock.now, edge=True), clock.now), Command())
        source.latest.assert_not_called()
        self.assertEqual(task.avoidance.state, 'stop')
        clock.now += .1
        self.assertEqual(task.tick(snapshot(clock.now, edge=True, gray=True), clock.now), Command())
        self.assertEqual(task.behavior.state, 'fault')
        source.latest.assert_not_called()

    def test_old_configuration_and_independent_settings(self):
        original = approach_config(self.cfg)
        old = copy.deepcopy(self.cfg)
        del old['follow_block']
        validate_config(old)
        self.assertEqual(follow_config(old)['distance_m'], .5)
        self.cfg['follow_block']['distance_m'] = .7
        self.assertEqual(approach_config(self.cfg), original)
        for key, value in (('distance_m', .1), ('resume_margin_m', .5), ('deadband_m', float('nan')),
                           ('forward_speed', True), ('reverse_speed', 20), ('align_enter_deg', 25),
                           ('turn_deadband_deg', 5), ('min_distance_m', .6)):
            cfg = copy.deepcopy(old)
            cfg['follow_block'] = {key: value}
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_config(cfg)

    def test_runtime_stop_and_camera_failure_close_hardware(self):
        clock = Clock()
        self.cfg['runtime']['max_run_s'] = 5
        hardware = SimulatedHardware(self.cfg, clock=clock)
        hardware.on_platform = True
        source = SimulatedPositions(self.cfg, hardware, clock=clock, follow=True)
        self.assertEqual(run(self.cfg, hardware, source, clock, clock.sleep), 1)
        self.assertFalse(hardware.opened)
        self.assertEqual(hardware.last_command.wheels, Command().wheels)
        clock.now = 0
        failed = Mock()
        failed.latest.side_effect = RuntimeError('camera failure')
        failed.close.side_effect = lambda: self.assertFalse(hardware.opened)
        self.assertEqual(run(self.cfg, hardware, failed, clock, clock.sleep), 1)
        failed.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
