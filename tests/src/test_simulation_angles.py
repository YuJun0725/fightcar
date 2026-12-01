"""斜方块的碰撞/射线一致性；控制器不得依靠方块朝向真值。"""

import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src'))
from simulation.config import load
from simulation.world import World, rectangle_overlap


class AngleGeometryTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()
        self.cfg['random_layout']['enabled'] = False
        self.cfg['scenarios']['push-angled']['target_yaw_deg'] = 45
        self.cfg['push_rotation']['enabled'] = False  # 本组单独检查固定朝向的几何。
        self.world = World(self.cfg, self.robot, 'push-angled')
        self.world.x, self.world.y, self.world.yaw = 0., .25, 0.
        self.world.blocks = self.world.blocks[:1]
        self.block = self.world.blocks[0]

    def test_rotated_collision_is_not_the_old_axis_aligned_cube(self):
        b, w = self.block, self.world
        b['xy_m'] = [.25, .25]
        b['yaw_deg'] = 0
        self.assertFalse(w._overlaps_car(b, 0, .25, 0))
        b['yaw_deg'] = 45
        self.assertTrue(w._overlaps_car(b, 0, .25, 0))
        self.assertFalse(w._overlaps_car(b, -.02, .25, 0))

    def test_angled_block_does_not_move_until_bumper_contact(self):
        b, w = self.block, self.world
        before = list(b['xy_m'])
        w.advance(.5)
        self.assertEqual(b['xy_m'], before)
        w.raw_speeds.update({1: 100, 2: -100})
        w.advance(.7)
        self.assertEqual(b['xy_m'], before)
        w.advance(.4)
        self.assertGreater(b['xy_m'][0], before[0])
        self.assertAlmostEqual(b['xy_m'][0]-w.x, .16+.075*math.sqrt(2), places=5)
        self.assertEqual(b['yaw_deg'], 45)

    def test_fallen_block_keeps_contact_instead_of_overlapping_car(self):
        b, w = self.block, self.world
        w.x = .95; b.update(xy_m=[1.20, .25], dropped=True, dropped_at=0., base_m=0.)
        w.raw_speeds.update({1: 100, 2: -100})
        w.advance(.1)
        self.assertGreater(b['xy_m'][0], 1.20)
        self.assertFalse(w._overlaps_car(b, w.x, w.y, w.yaw))
        self.assertEqual(b['dropped_at'], 0.)  # 继续推行不重写第一次掉落记录

    def test_vertical_separation_does_not_create_invisible_contact(self):
        b, w = self.block, self.world
        b.update(xy_m=[.24, .25], base_m=.5)
        w.raw_speeds.update({1: 100, 2: -100})
        w.advance(1)
        self.assertEqual(b['xy_m'], [.24, .25])
        self.assertAlmostEqual(w.x, .1)

    def test_ray_cast_uses_the_rotated_surface(self):
        w, b = self.world, self.block
        b['xy_m'] = [0., 0.]
        hit = w.cast((-.5, 0, .16), (1, 0, 0), .9)
        self.assertEqual(hit[2], b['id'])
        self.assertAlmostEqual(hit[0], .5-.075*math.sqrt(2))
        self.assertAlmostEqual(hit[1], math.sqrt(.5))
        self.assertIsNotNone(w.cast((-.5, .09, .16), (1, 0, 0), .9))
        self.assertIsNone(w.cast((-.5, .12, .16), (1, 0, 0), .9))
        self.assertIsNone(w.cast((-.5, 0, .16), (1, 0, 0), .9, ignore=b['id']))
        self.assertAlmostEqual(w.cast((0, 0, .5), (0, 0, -1), 1)[0], .29)

    def test_two_rotated_boxes_do_not_collide_only_because_bounds_overlap(self):
        half = (.075,)*2
        self.assertFalse(rectangle_overlap((0,0),half,math.pi/4,(.17,.17),half,0))
        self.assertTrue(rectangle_overlap((0,0),half,math.pi/4,(.17,0),half,0))

    def test_block_and_scenario_angles_are_validated_and_legacy_defaults_zero(self):
        self.assertEqual(World(self.cfg,self.robot,'push').blocks[0]['yaw_deg'], 0)
        for target in ('block', 'scenario'):
            for value in (True, float('nan'), float('inf'), '45'):
                bad = copy.deepcopy(self.cfg)
                if target == 'block': bad['blocks'][0]['yaw_deg'] = value
                else: bad['scenarios']['push-angled']['target_yaw_deg'] = value
                with tempfile.TemporaryDirectory() as temp:
                    p = Path(temp)/'simulation.json'
                    p.write_text(json.dumps(bad), encoding='utf-8')
                    with self.assertRaises(ValueError): load(p)


if __name__ == '__main__':
    unittest.main()
