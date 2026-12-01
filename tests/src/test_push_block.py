"""最小推行闭环：身份、失视停车、保护优先级、发送完成与结果语义。"""

import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from fightcar.behaviors.push_block import PushBlockBehavior
from fightcar.config import load_config, validate_config, push_config, push_contact_bounds
from fightcar.models import Command, PositionFrame, SensorSnapshot
from fightcar.perception.target import level_position
from fightcar.push import PushTask
from simulation.config import load
from simulation.session import Session
from test_bus_scheduler import Clock


def frame(now, z=.14, x=0, identity='block:a', raw=None):
    p = SimpleNamespace(target_id=identity, kind='block', position_m=(x, 0., z),
                        raw_position_m=raw or (x, 0., z))
    return PositionFrame(now, (p,))


def hits(mask=0):
    return tuple(bool(mask & (1 << i)) for i in range(4))


class PushTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.cfg['approach_block']['target_ids'] = ['block:a']
        self.b = PushBlockBehavior(self.cfg, 'block:a', 0.)
        self.b.mark_applied(0)
        self.now = 0.

    def tick(self, z=.14, mask=0, dt=.1):
        self.now += dt
        cmd = self.b.tick(frame(self.now, z), hits(mask), self.now)
        self.b.mark_applied(self.now)
        return cmd

    def pushing(self):
        for _ in range(3):
            self.tick()
        self.assertEqual(self.b.state, 'pushing')

    def test_contact_confirmation_needs_distinct_frames(self):
        self.tick()
        for _ in range(10):
            self.b.tick(frame(self.now), hits(), self.now)
        self.assertEqual(self.b.contact_count, 1)
        self.assertEqual(self.b.state, 'close_in')
        self.tick(); self.tick()
        self.assertEqual(self.b.state, 'pushing')

    def test_wrong_identity_never_becomes_new_target(self):
        self.pushing()
        self.assertEqual(self.b.tick(frame(.4, identity='block:b'), hits(), .4), Command())
        self.assertEqual(self.b.target_id, 'block:a')
        self.b.tick(frame(3, identity='block:b'), hits(), 3)
        self.assertEqual(self.b.outcome, 'aborted')

    def test_missing_stale_future_invalid_frame_stops_immediately(self):
        for value in (None, PositionFrame(.5, ()), frame(-1), frame(3), frame(.5, z=float('nan'))):
            b = PushBlockBehavior(self.cfg, 'block:a', 0)
            b.mark_applied(0); b.tick(frame(.1), hits(), .1)
            self.assertEqual(b.tick(value, hits(), .5), Command())
            self.assertNotEqual(b.state, 'complete')
            self.assertEqual(b.tick(None, hits(), 3), Command())
            self.assertEqual(b.state, 'fault')

    def test_duplicate_and_clock_rewind_fail(self):
        for problem in ('duplicate', 'rewind'):
            self.setUp(); self.pushing()
            f = frame(.4)
            f = PositionFrame(.4, f.positions * 2) if problem == 'duplicate' else frame(.29)
            self.assertEqual(self.b.tick(f, hits(), .4), Command())
            self.assertEqual(self.b.state, 'fault')

    def test_raw_side_slip_distance_anomaly_and_detachment_stop(self):
        for raw in ((.10, 0, .14), (0, 0, .04), (0, 0, .30)):
            self.setUp(); self.pushing()
            self.assertEqual(self.b.tick(frame(.4, raw=raw), hits(), .4), Command())
            self.assertEqual(self.b.state, 'fault')

    def test_rotated_block_contact_distance_and_changes_during_push(self):
        # 15cm 方块从正面到对角方向，几何接触中心距离增加约3.1cm。
        for _ in range(3): self.tick(z=.167)
        self.assertEqual(self.b.state, 'pushing')
        for distance in (.166, .15, .135, .155, .167):
            self.assertGreater(self.tick(z=distance).wheels.left, 0)
            self.assertEqual(self.b.state, 'pushing')

    def test_contact_hysteresis_slows_near_release_and_preserves_hard_stop(self):
        self.pushing()
        _, enter, release = push_contact_bounds(self.b.cfg)
        cmd = self.tick(z=(enter+release)/2)
        self.assertEqual(self.b.state, 'pushing')
        self.assertEqual(cmd.wheels.left, self.b.cfg['close_speed'])
        self.assertEqual(self.tick(z=release+.001), Command())
        self.assertEqual(self.b.state, 'fault')

    def test_small_center_error_steers_and_slows_without_reverse(self):
        self.pushing()
        straight = self.b.tick(frame(.4, x=0), hits(), .4).wheels
        tiny = self.b.tick(frame(.5, x=.001), hits(), .5).wheels
        self.assertEqual(tiny.left, tiny.right)  # 小角度不来回修正
        for now, x in ((.6, .025), (.7, -.025)):
            wheels = self.b.tick(frame(now, x=x), hits(), now).wheels
            self.assertGreater(min(wheels.left, wheels.right), 0)
            self.assertLess(wheels.left+wheels.right, straight.left+straight.right)
            self.assertEqual(wheels.left > wheels.right, x > 0)
            self.assertEqual(self.b.state, 'pushing')

    def test_new_parameters_validate_and_old_push_options_remain_usable(self):
        for key, value in (('block_size_m', 0), ('block_size_m', True),
                           ('contact_release_margin_m', float('nan')),
                           ('steer_deadband_deg', -1), ('steer_deadband_deg', 15)):
            cfg = copy.deepcopy(self.cfg); cfg['push_block'][key] = value
            with self.assertRaises(ValueError): validate_config(cfg)
        for key in ('block_size_m', 'contact_release_margin_m', 'steer_deadband_deg'):
            del self.cfg['push_block'][key]
        validate_config(self.cfg)
        self.assertAlmostEqual(push_config(self.cfg)['block_size_m'], .15)
        self.cfg['push_block'].update(enabled=True, contact_release_margin_m=.2)
        with self.assertRaises(ValueError): validate_config(self.cfg)

    def test_front_edge_preempts_vision_and_ends_unverified_after_retreat(self):
        self.pushing()
        self.assertEqual(self.tick(mask=1), Command())
        self.assertEqual(self.b.state, 'edge_stop')
        self.assertEqual(self.b.outcome, 'edge_reached_unverified')
        # 两前角在停车过程中先后触发仍沿同一方向退回。
        self.assertLess(self.tick(mask=3).wheels.left, 0)
        for _ in range(25):
            self.tick(mask=0)
            if self.b.done:
                break
        self.assertEqual(self.b.state, 'complete')
        self.assertEqual(self.b.outcome, 'edge_reached_unverified')
        self.assertEqual(self.tick(z=1), Command())  # 终态不重新追块

    def test_stop_and_retreat_timing_wait_for_delivery(self):
        self.pushing()
        self.b.tick(None, hits(3), .4)
        self.assertEqual(self.b.tick(None, hits(3), .6), Command())
        self.b.mark_applied(.7)
        self.assertLess(self.b.tick(None, hits(3), .8).wheels.left, 0)
        self.assertLess(self.b.tick(None, hits(), 1.8).wheels.left, 0)  # 退回尚未发完
        self.b.mark_applied(1.8)
        self.assertLess(self.b.tick(None, hits(), 2.0).wheels.left, 0)
        self.assertEqual(self.b.tick(None, hits(), 2.71), Command())
        self.assertEqual(self.b.state, 'clear')

    def test_edge_before_contact_never_counts_as_completed_attempt(self):
        self.tick(z=.3)
        self.tick(mask=3)
        for _ in range(30):
            self.tick()
            if self.b.done:
                break
        self.assertEqual(self.b.state, 'fault')
        self.assertEqual(self.b.outcome, 'aborted')

    def test_rear_side_unknown_masks_abort_and_do_not_retreat(self):
        for mask in range(4, 16):
            self.setUp(); self.pushing()
            self.assertEqual(self.tick(mask=mask), Command())
            self.assertEqual(self.b.state, 'fault')

    def test_retreat_checks_rear_and_has_finite_deadline(self):
        for mask, now in ((4, .6), (0, 5)):
            self.setUp(); self.pushing()
            self.tick(mask=3)
            self.assertEqual(self.b.tick(None, hits(mask), now), Command())
            self.assertEqual(self.b.state, 'fault')

    def test_guard_and_edge_skip_camera_reads(self):
        clock = Clock()
        source = SimpleNamespace(latest=lambda: frame(clock()))
        task = PushTask(self.cfg, source, 'block:a', 0, clock)
        task.guard.ready = True
        for mask, gray in ((3, 2300), (0, 600)):
            clock.now += .1
            adc = [0]*10
            for ch in self.cfg['sensors']['gray_channels']: adc[ch] = gray
            io = [0]*8
            for ch, value in zip(self.cfg['sensors']['edge_photo']['channels'], hits(mask)):
                io[ch] = int(value)
            snap = SensorSnapshot(clock(), tuple(adc), tuple(io))
            with patch.object(source, 'latest', side_effect=AssertionError('保护不能等待相机')):
                self.assertEqual(task.tick(snap, clock()), Command())
        self.assertEqual(task.behavior.outcome, 'aborted')

    def test_camera_pitch_conversion_and_parameter_validation(self):
        angle = math.radians(35)
        camera = (.02, .225*math.cos(angle)-.14*math.sin(angle), .14*math.cos(angle)+.225*math.sin(angle))
        x, y, z = level_position(camera, 35)
        self.assertAlmostEqual(z, .14); self.assertAlmostEqual(y, .225); self.assertEqual(x, .02)
        for key, value in (('enabled', 1), ('contact_frames', True), ('push_speed', 0),
                           ('contact_tolerance_m', .3), ('retreat_timeout_s', .2),
                           ('max_lateral_m', float('nan')), ('max_angle_deg', 80)):
            cfg = copy.deepcopy(self.cfg); cfg['push_block'][key] = value
            with self.assertRaises(ValueError): validate_config(cfg)
        cfg = copy.deepcopy(self.cfg); del cfg['push_block']
        validate_config(cfg)  # 旧板端配置不自动开启推行

    def test_approach_stop_uses_horizontal_distance_with_pitched_camera(self):
        from fightcar.behaviors.approach_block import ApproachBlockBehavior
        self.cfg['approach_block'].update(camera_pitch_deg=35, lock_frames=1)
        b = ApproachBlockBehavior(self.cfg); b.mark_applied(0)
        camera = level_position((0., .225, .34), -35)
        self.assertGreater(camera[2], .35)
        p = SimpleNamespace(target_id='block:a', kind='block', position_m=camera, raw_position_m=camera)
        self.assertEqual(b.tick(PositionFrame(.5, (p,)), .5), Command())
        self.assertEqual(b.state, 'complete')


class PushSimulationTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()
        self.cfg['random_layout']['enabled'] = False

    def test_push_drops_target_and_mission_finishes_a_protected_attempt(self):
        for name in ('push', 'mission'):
            s = Session(self.cfg, self.robot, name)
            self.assertEqual(s.run(), 0)
            if name == 'push':
                self.assertTrue(s.world.blocks[0]['dropped'])
                self.assertGreater(s.world.blocks[0]['pushed_distance_m'], .8)
            else:
                self.assertGreater(s.world.blocks[0]['pushed_distance_m'], .1)
            self.assertFalse(any(b['dropped'] for b in s.world.blocks[1:]))
            self.assertFalse(s.world.fell)
            self.assertEqual(s.world.wheel_speeds(), (0, 0))
            self.assertFalse(any(s.snapshot.io[ch] for ch in self.robot['sensors']['edge_photo']['channels']))
            self.assertEqual(s.push_report['outcome'], 'edge_reached_unverified')
            for a, b in zip(s.hardware.sample_times, s.hardware.sample_times[1:]):
                self.assertAlmostEqual(b-a, .02)
            phases = [p for _, p, _ in s.states]
            self.assertLess(phases.index('approach'), phases.index('push'))

    def test_legacy_mission_trajectory_still_drops_the_target(self):
        self.robot['climb_alignment']['enabled']=False
        self.robot['climb'].update(approach_speed=250,lift_leading_s=1.0)
        self.robot['platform_entry']['clearance_s']=0.0
        s=Session(self.cfg,self.robot,'mission')
        self.assertEqual(s.run(),0)
        self.assertTrue(s.world.blocks[0]['dropped'])
        self.assertFalse(s.world.fell)
        self.assertEqual(s.world.wheel_speeds(),(0,0))

    def test_front_edge_does_not_prove_block_dropped(self):
        self.cfg['sensors']['edge_forward_m'] = .30
        s = Session(self.cfg, self.robot, 'push')
        self.assertEqual(s.run(), 0)
        self.assertEqual(s.push_report['outcome'], 'edge_reached_unverified')
        self.assertFalse(s.world.blocks[0]['dropped'])
        self.assertFalse(s.world.fell)

    def test_oblique_angles_push_directly_without_face_alignment(self):
        for angle in (0, 15, 30, 45, 60, 90, -30):
            with self.subTest(angle=angle):
                self.cfg['scenarios']['push-angled']['target_yaw_deg'] = angle
                s = Session(self.cfg, self.robot, 'push-angled')
                self.assertEqual(s.run(), 0)
                b = s.world.blocks[0]
                self.assertTrue(b['dropped'])
                self.assertEqual(b['initial_yaw_deg'], angle)
                if angle in (15, 30, 45, 60, -30):
                    self.assertGreater(b['rotation_travel_deg'], 10)
                pushing_at = next(t for t,p,state in s.states if p == 'push' and state == 'pushing')
                self.assertLess(pushing_at, b['dropped_at'] - 2)  # 不能直到掉落后才误认进入接触范围
                self.assertFalse(s.world.fell)
                self.assertEqual(s.world.wheel_speeds(), (0, 0))
                # 初始已指向中心；面对斜面仍直接前进，过程中不倒车绕行。
                retreat_at = next(t for t,p,state in s.states if p == 'push' and state == 'retreat')
                before_retreat = [c.wheels for t,c in s.hardware.history if t < retreat_at-.02]
                self.assertTrue(all(w.left >= 0 and w.right >= 0 for w in before_retreat))
                self.assertLess(max(abs(y-.25) for x,y,z in s.world.path), .03)

    def test_tag_loss_and_lateral_escape_do_not_become_success(self):
        for failure in ('lost', 'sideways'):
            s = Session(self.cfg, self.robot, 'push')
            latest = s.source.latest
            failure_at = []
            def injected():
                if s.world.blocks[0]['pushed_distance_m'] > .1:
                    if not failure_at:
                        failure_at.append(len(s.hardware.history))
                        if failure == 'sideways': s.world.blocks[0]['xy_m'][1] += .20
                    if failure == 'lost': return PositionFrame(s.world.now, ())
                return latest()
            s.source.latest = injected
            self.assertEqual(s.run(), 1)
            self.assertEqual(s.push_report['outcome'], 'aborted')
            self.assertFalse(s.world.fell)
            self.assertFalse(s.world.blocks[0]['dropped'])
            self.assertTrue(failure_at)
            self.assertTrue(all(c.wheels == Command().wheels for _, c in s.hardware.history[failure_at[0]:]))
            self.assertEqual(s.world.wheel_speeds(), (0, 0))

    def test_block_obstructed_by_another_block_times_out(self):
        self.cfg['blocks'][1]['xy_m'] = [.70, .25]
        s = Session(self.cfg, self.robot, 'push')
        self.assertEqual(s.run(), 1)
        self.assertEqual(s.push_report['outcome'], 'aborted')
        self.assertFalse(s.world.blocks[0]['dropped'])
        self.assertEqual(s.world.wheel_speeds(), (0, 0))


if __name__ == '__main__':
    unittest.main()
