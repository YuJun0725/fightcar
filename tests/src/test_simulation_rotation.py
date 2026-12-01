"""接触转动的运动学约束；不把示例旋转增益当作实物力学参数。"""

import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src'))
from simulation.config import load
from simulation.world import World


class PushRotationTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()
        self.cfg['random_layout']['enabled'] = False

    def contact_world(self, angle=30, lateral=0):
        cfg = copy.deepcopy(self.cfg)
        cfg['scenarios']['push-angled']['target_yaw_deg'] = angle
        w = World(cfg, self.robot, 'push-angled')
        w.blocks = w.blocks[:1]
        b = w.blocks[0]
        extent = .075*(abs(math.cos(math.radians(angle)))+abs(math.sin(math.radians(angle))))
        w.x, w.y, w.yaw = b['xy_m'][0]-.16-extent-1e-6, b['xy_m'][1]-lateral, 0.
        w.raw_speeds.update({1: 100, 2: -100})
        return w, b

    def test_angled_contact_turns_in_opposite_directions_and_settles_flat(self):
        for angle in (30, -30, 60):
            with self.subTest(angle=angle):
                w, b = self.contact_world(angle)
                w.advance(.3)
                if angle == 30:
                    self.assertLess(b['yaw_deg'], angle-1)
                else:
                    self.assertGreater(b['yaw_deg'], angle+1)
                w.advance(3)
                self.assertAlmostEqual(b['yaw_deg'], 90 if angle == 60 else 0, places=6)
                self.assertFalse(w._overlaps_car(b, w.x, w.y, w.yaw))
                angle_after = b['yaw_deg']
                w.advance(.2)
                self.assertAlmostEqual(b['yaw_deg'], angle_after, places=6)

    def test_centered_face_and_exact_diagonal_corner_have_no_eccentric_turn(self):
        for angle in (0, 45, 90):
            w, b = self.contact_world(angle)
            before = list(b['xy_m'])
            w.advance(1)
            self.assertGreater(b['xy_m'][0], before[0])
            self.assertAlmostEqual(b['yaw_deg'], angle)
            self.assertAlmostEqual(b['rotation_travel_deg'], 0)

    def test_partial_bumper_contact_can_turn_an_initially_parallel_face(self):
        for offset in (-.14, .14):
            w, b = self.contact_world(0, offset)
            w.advance(.2)
            self.assertGreater(abs(b['yaw_deg']), 1)
            self.assertGreater(b['yaw_deg']*offset, 0)
            self.assertFalse(w._overlaps_car(b, w.x, w.y, w.yaw))

    def test_no_contact_stop_and_reverse_do_not_animate_the_block(self):
        w, b = self.contact_world()
        w.x -= .2
        before = copy.deepcopy(b)
        w.advance(.5)
        self.assertEqual(b, before)
        w.x += .15
        w.advance(.2)
        self.assertNotEqual(b['yaw_deg'], before['yaw_deg'])
        w.raw_speeds.update({1: 0, 2: 0})
        before = copy.deepcopy(b)
        w.advance(.5)
        self.assertEqual(b, before)
        w.raw_speeds.update({1: -100, 2: 100})
        w.advance(.2)
        self.assertEqual(b, before)

    def test_each_turn_is_limited_by_actual_bumper_travel(self):
        w, b = self.contact_world()
        for _ in range(40):
            old_x, old_yaw = w.x, b['yaw_deg']
            w.advance(.01)
            self.assertLessEqual(abs(b['yaw_deg']-old_yaw), 180*(w.x-old_x)+1e-10)
        self.assertGreater(b['rotation_travel_deg'], 1)

    def test_blocked_movement_does_not_commit_candidate_rotation(self):
        w, b = self.contact_world()
        other = dict(copy.deepcopy(b), id='obstacle', xy_m=[.55, .25], yaw_deg=0)
        w.blocks.append(other)
        for _ in range(300):
            w.advance(.01)
            if w.blocked:
                break
        self.assertIn('其他方块', w.blocked)
        before, car = copy.deepcopy(b), (w.x, w.y, w.yaw)
        w.advance(.2)
        self.assertEqual(b, before)
        self.assertEqual((w.x, w.y, w.yaw), car)
        self.assertFalse(w._blocks_overlap(b, *b['xy_m'], other))

    def test_current_rotated_surface_is_used_by_rays_and_world_view(self):
        w, b = self.contact_world()
        w.advance(.3)
        hit = w.cast((b['xy_m'][0]-.5, b['xy_m'][1], .16), (1,0,0), .9)
        self.assertEqual(hit[2], b['id'])
        self.assertAlmostEqual(hit[0], .5-.075/math.cos(math.radians(b['yaw_deg'])))
        view = w.view()['blocks'][0]
        self.assertEqual(view['yaw_deg'], b['yaw_deg'])
        self.assertEqual(view['initial_yaw_deg'], 30)
        self.assertGreater(view['rotation_travel_deg'], 1)

    def test_rotation_can_be_disabled_while_translation_still_works(self):
        self.cfg['push_rotation']['enabled'] = False
        w, b = self.contact_world()
        before = list(b['xy_m'])
        w.advance(1)
        self.assertGreater(b['xy_m'][0], before[0])
        self.assertEqual(b['yaw_deg'], 30)
        self.assertEqual(b['rotation_travel_deg'], 0)

    def test_rotation_configuration_rejects_invalid_values_and_has_defaults(self):
        cases = [('enabled', 1), ('enabled', 'true')]
        cases += [(key, value) for key in ('gain', 'max_turn_deg_per_m')
                  for value in (True, 0, -1, float('nan'), float('inf'), '1')]
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/'simulation.json'
            for key, value in cases:
                cfg = copy.deepcopy(self.cfg)
                cfg['push_rotation'][key] = value
                path.write_text(json.dumps(cfg), encoding='utf-8')
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    load(path)
            cfg = copy.deepcopy(self.cfg)
            del cfg['push_rotation']
            path.write_text(json.dumps(cfg), encoding='utf-8')
            loaded, robot = load(path)
            self.assertTrue(World(loaded, robot).push_rotation['enabled'])


if __name__ == '__main__':
    unittest.main()
