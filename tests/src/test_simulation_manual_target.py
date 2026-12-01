"""人工移动目标：速度限制、松键、鼠标目标点、碰撞/边界及跟随闭环。"""

import copy
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src'))
from simulation.config import load, ROOT
from simulation.session import Session
from simulation.target_motion import motion_config
from simulation.vision import VirtualPositions
from test_simulation_follow import run_for


class ManualTargetTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()
        self.s = Session(self.cfg, self.robot, 'follow')
        self.s.set_target_mode('manual')

    def test_held_direction_released_and_diagonal_speed_limit(self):
        s = self.s
        start = list(s.world.blocks[0]['xy_m'])
        s.set_target_speed(.08)
        s.set_target_input(direction=(1, 1))
        self.assertEqual(s.world.blocks[0]['xy_m'], start)  # 输入不能直接传送方块。
        s.world.advance(2)
        moved = s.world.blocks[0]['xy_m']
        self.assertAlmostEqual(math.hypot(moved[0]-start[0], moved[1]-start[1]), .16, places=7)
        s.clear_target_input()
        s.world.advance(3)
        self.assertEqual(s.world.blocks[0]['xy_m'], moved)
        self.assertEqual(s.world.target_motion.elapsed, 0)

    def test_mouse_goal_moves_gradually_and_stops_exactly(self):
        s = self.s
        start = list(s.world.blocks[0]['xy_m'])
        goal = (.25, .15)
        s.set_target_input(goal=goal)
        self.assertEqual(s.world.blocks[0]['xy_m'], start)
        s.world.advance(.1)
        point = s.world.blocks[0]['xy_m']
        self.assertLessEqual(math.hypot(point[0]-start[0], point[1]-start[1]), .008+1e-8)
        s.world.advance(10)
        self.assertEqual(s.world.blocks[0]['xy_m'], list(goal))
        self.assertIsNone(s.world.target_motion.goal)
        s.world.advance(2)
        self.assertEqual(s.world.blocks[0]['xy_m'], list(goal))

    def test_key_overrides_mouse_and_pausing_clears_old_input(self):
        s = self.s
        s.set_target_input(goal=(.5, .3))
        s.set_target_input(direction=(1, 0))
        self.assertIsNone(s.world.target_motion.goal)
        s.toggle_target_motion()
        start = list(s.world.blocks[0]['xy_m'])
        s.world.advance(3)
        self.assertEqual(s.world.blocks[0]['xy_m'], start)
        s.set_target_input(direction=(0, 1))
        s.toggle_target_motion()
        s.world.advance(1)
        self.assertEqual(s.world.blocks[0]['xy_m'], start)
        s.paused = True
        s.set_target_input(goal=(.8, .8))
        self.assertIsNone(s.world.target_motion.goal)

    def test_manual_boundary_car_and_other_block_collisions(self):
        s = self.s
        s.set_target_speed(.20)
        s.set_target_input(direction=(1, 0))
        s.world.advance(15)
        limit = s.world.target_limit()
        self.assertAlmostEqual(s.world.blocks[0]['xy_m'][0], limit)
        self.assertEqual(s.world.target_motion.block_reason, '台面边界')
        s.set_target_input(goal=(100, -100))
        self.assertEqual(s.world.target_motion.goal, (limit, -limit))
        for obstacle in ('car', 'block'):
            case = Session(self.cfg, self.robot, 'follow')
            case.set_target_mode('manual')
            if obstacle == 'car':
                case.world.x = .3
            else:
                other = copy.deepcopy(case.world.blocks[0])
                other.update(id='other', xy_m=[.3, -.2])
                case.world.blocks.append(other)
            case.set_target_input(direction=(1, 0))
            case.world.advance(20)
            self.assertTrue(case.world.target_motion.blocked)
            self.assertLess(case.world.blocks[0]['xy_m'][0], .3)
            self.assertEqual(case.world.blocks[0]['pushed_distance_m'], 0)

    def test_return_to_auto_is_continuous_and_reset_clears_intent(self):
        s = self.s
        s.set_target_input(direction=(1, 0))
        s.world.advance(2)
        position = list(s.world.blocks[0]['xy_m'])
        s.set_target_mode('auto')
        self.assertEqual(s.world.blocks[0]['xy_m'], position)
        self.assertTrue(s.world.target_motion.rejoining)
        s.world.advance(.1)
        self.assertAlmostEqual(position[0]-s.world.blocks[0]['xy_m'][0], .006)
        s.world.advance(3)
        self.assertFalse(s.world.target_motion.rejoining)
        self.assertLess(s.world.target_motion.elapsed, 1)
        self.assertEqual(s.world.blocks[0]['xy_m'], [-.2, -.2])
        fresh = Session(self.cfg, self.robot, 'follow')
        self.assertEqual(fresh.world.target_motion.mode, 'auto')
        self.assertEqual(fresh.world.target_motion.direction, (0,0))
        self.assertIsNone(fresh.world.target_motion.goal)

    def test_invalid_controls_and_config(self):
        for speed in (0, -.1, .21, True, float('nan')):
            with self.assertRaises(ValueError):
                self.s.set_target_speed(speed)
        for kwargs in ({}, {'direction': [True,0]}, {'goal': [float('inf'),0]},
                       {'direction': [1,0], 'goal': [0,0]}, {'goal': 1}):
            with self.assertRaises(ValueError):
                self.s.set_target_input(**kwargs)
        for key, value in (('mode','wrong'), ('manual_speed_m_s',0), ('manual_speed_m_s',float('nan'))):
            scenario = copy.deepcopy(self.cfg['scenarios']['follow'])
            scenario['target_motion'][key] = value
            with self.assertRaises(ValueError):
                motion_config(self.cfg, scenario)
        old = copy.deepcopy(self.cfg['scenarios']['follow'])
        del old['target_motion']['mode']; del old['target_motion']['manual_speed_m_s']
        self.assertIsNotNone(motion_config(self.cfg, old))

    def follow_sequence(self, rendered=False):
        s = self.s
        completed = set()
        def operator(s):
            # 只按测试时间发人工指令，不读取控制器状态来配合成功。
            t = s.world.now
            for at, action in ((3, lambda:s.set_target_input(direction=(1,0))),
                               (9, s.clear_target_input),
                               (15, lambda:s.set_target_input(goal=(.45,.05))),
                               (25, lambda:s.set_target_input(direction=(-1,0))),
                               (28, s.clear_target_input)):
                if t >= at and at not in completed:
                    action(); completed.add(at)
        rows = run_for(s, 36, operator)
        self.assertEqual(s.result, 130, list(s.messages))
        self.assertTrue({'follow','hold','backoff'} <= {r[3] for r in rows})
        self.assertGreater(s.world.x, -.65)
        self.assertFalse(s.world.fell)
        self.assertFalse(s.world.target_motion.blocked)
        self.assertEqual(s.world.blocks[0]['pushed_distance_m'], 0)
        self.assertEqual(s.world.wheel_speeds(), (0,0))
        self.assertLess(abs(rows[-1][1]-.5), .07)
        if rendered:
            s.save(ROOT/'measurements'/'simulation'/'follow'/'manual_rendered.json')

    def test_manual_direction_mouse_goal_and_reverse_with_original_follow(self):
        self.follow_sequence()

    @unittest.skipUnless(all(importlib.util.find_spec(n) for n in ('panda3d','cv2','numpy')), '需要可选3D依赖')
    def test_manual_follow_with_rendered_apriltags_and_mouse_projection(self):
        from panda3d.core import Point2, Point3
        from simulation.scene import Scene
        scene = Scene(self.s.world)
        try:
            for yaw in (-125, -180, 45):
                scene.orbit_yaw = yaw
                scene.update()
                for x,y in ((.25,.15), (-.7,-.2), (0,0)):
                    local = scene.base.cam.getRelativePoint(scene.base.render,
                        Point3(x,y,self.cfg['arena']['platform_height_m']))
                    projected = Point2()
                    self.assertTrue(scene.base.camLens.project(local,projected))
                    picked = scene.ground_point(projected.x, projected.y)
                    self.assertIsNotNone(picked)
                    self.assertLess(math.hypot(picked[0]-x,picked[1]-y), 1e-4)
            scene.orbit_yaw = -125
            self.s.source = VirtualPositions(self.s.world, scene.camera_image)
            self.follow_sequence(rendered=True)
            self.assertGreater(self.s.source.detected_frames, 400)
            scene.save(ROOT/'measurements'/'simulation'/'follow'/'manual_rendered.png')
        finally:
            scene.close()


if __name__ == '__main__':
    unittest.main()
