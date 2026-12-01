"""移动标签方块的运动学闭环；轨迹真值仅用于检查，不能输入跟随控制器。"""

import copy
import importlib.util
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from fightcar.perception.target import level_position
from simulation.config import load, ROOT
from simulation.session import Session
from simulation.target_motion import motion_config
from simulation.vision import VirtualPositions
from simulation.world import World


def run_for(session, duration, observe=None):
    """测试端主动结束持续任务，130 表示正常人工中断，不是目标跟随完成。"""
    original = session.sleep
    rows = []
    def step(dt):
        original(dt)
        w = session.world
        p = level_position(w.camera_position(w.blocks[0]), w.cfg['camera']['pitch_deg'])
        rows.append((w.now, p[2], math.degrees(math.atan2(p[0], p[2])), session.hardware.state))
        if observe:
            observe(session)
        if w.now >= duration:
            raise KeyboardInterrupt
    session.sleep = step
    session.run()
    return rows


class FollowSimulationTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()

    def test_full_route_turn_reverse_stop_and_all_speed_settings(self):
        for speed in (50, 100, 200, 300):
            with self.subTest(speed=speed), patch('fightcar.hardware.uptech_adapter._real_factory',
                                                 side_effect=AssertionError('不能打开实车')):
                s = Session(self.cfg, self.robot, 'follow')
                s.set_drive_speed(speed)
                rows = run_for(s, 80)
                self.assertEqual(s.result, 130, list(s.messages))
                self.assertFalse(s.world.fell)
                self.assertEqual(s.world.wheel_speeds(), (0, 0))
                self.assertFalse(s.world.target_motion.blocked)
                self.assertGreater(s.world.target_motion.travel_m, 3)
                self.assertEqual(s.world.blocks[0]['pushed_distance_m'], 0)
                self.assertTrue({'hold', 'follow', 'backoff'} <= {r[3] for r in rows})
                distances = [r[1] for r in rows if r[0] > 5 and abs(r[2]) < 20]
                self.assertLess(max(abs(d-.5) for d in distances), .17 if speed == 50 else .09)
                stamps = s.hardware.sample_times
                self.assertTrue(all(abs(b-a-.02) < 1e-7 for a,b in zip(stamps, stamps[1:])))
                writes = s.hardware.up.writes
                self.assertTrue(all(b[0]-a[0] >= .05-1e-7 for a,b in zip(writes,writes[1:])))

    def test_pause_target_stops_car_and_resume_restarts_following(self):
        s = Session(self.cfg, self.robot, 'follow')
        observations = {}
        def watch(s):
            t = s.world.now
            if t >= 10 and 'pause' not in observations:
                s.toggle_target_motion()
                observations['pause'] = list(s.world.blocks[0]['xy_m'])
            if 17 <= t < 19:
                self.assertEqual(s.world.blocks[0]['xy_m'], observations['pause'])
                self.assertEqual(s.world.wheel_speeds(), (0, 0))
                self.assertFalse(s.finished.is_set())
                observations['held'] = True
            if t >= 19 and 'resume' not in observations:
                s.toggle_target_motion()
                observations['resume'] = True
        run_for(s, 27, watch)
        self.assertEqual(s.result, 130, list(s.messages))
        self.assertTrue(observations['held'])
        self.assertNotEqual(s.world.blocks[0]['xy_m'], observations['pause'])
        self.assertTrue(any(t > 19 and state == 'follow' for t,_,state in s.states))

    def test_target_motion_does_not_depend_on_behavior_or_wheels(self):
        s = Session(self.cfg, self.robot, 'follow')
        before = list(s.world.blocks[0]['xy_m'])
        pose = (s.world.x, s.world.y, s.world.yaw)
        s.hardware.set_state('fault', 0)
        s.world.advance(5)
        self.assertNotEqual(s.world.blocks[0]['xy_m'], before)
        self.assertEqual((s.world.x, s.world.y, s.world.yaw), pose)
        s.toggle_target_motion()
        before = list(s.world.blocks[0]['xy_m'])
        s.world.advance(5)
        self.assertEqual(s.world.blocks[0]['xy_m'], before)
        self.assertFalse(s.world.randomized)
        self.assertEqual(len(s.world.blocks), 1)

    def test_moving_target_cannot_pass_through_stationary_car(self):
        w = World(self.cfg, self.robot, 'follow')
        w.x, w.y, w.yaw = .3, -.2, 0
        w.advance(20)
        b = w.blocks[0]
        self.assertTrue(w.target_motion.blocked)
        self.assertFalse(w._overlaps_car(b, w.x, w.y, w.yaw))
        self.assertLess(b['xy_m'][0], w.x)
        before = list(b['xy_m'])
        w.x = -.9
        w.advance(1)
        self.assertFalse(w.target_motion.blocked)
        self.assertNotEqual(b['xy_m'], before)

    def test_invalid_path_and_legacy_configuration(self):
        scenario = self.cfg['scenarios']['follow']
        for key, value in (('speed_m_s', 0), ('dwell_s', float('nan')), ('block_id', 'missing'),
                           ('waypoints_m', [[0,0],[2,0]]), ('waypoints_m', [[0,0],[0,0]])):
            bad = copy.deepcopy(scenario)
            bad['target_motion'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                motion_config(self.cfg, bad)
        self.assertIsNone(motion_config(self.cfg, self.cfg['scenarios']['mission']))
        original = copy.deepcopy(self.cfg)
        Session(self.cfg, self.robot, 'follow')
        self.assertEqual(self.cfg, original)

    @unittest.skipUnless(all(importlib.util.find_spec(n) for n in ('panda3d','cv2','numpy')), '需要可选3D依赖')
    def test_rendered_apriltags_follow_full_route(self):
        from simulation.scene import Scene
        s = Session(self.cfg, self.robot, 'follow')
        scene = Scene(s.world)
        try:
            s.source = VirtualPositions(s.world, scene.camera_image)
            rows = run_for(s, 80)
            self.assertEqual(s.result, 130, list(s.messages))
            self.assertGreater(s.source.detected_frames, 800)
            self.assertFalse(s.world.fell)
            self.assertEqual(s.world.wheel_speeds(), (0, 0))
            self.assertEqual(s.world.blocks[0]['pushed_distance_m'], 0)
            distances = [r[1] for r in rows if r[0] > 5 and abs(r[2]) < 20]
            self.assertLess(max(abs(d-.5) for d in distances), .11)
            folder = ROOT/'measurements'/'simulation'/'follow'
            folder.mkdir(parents=True, exist_ok=True)
            s.save(folder/'rendered.json')
            scene.save(folder/'rendered.png')
        finally:
            scene.close()


if __name__ == '__main__':
    unittest.main()
