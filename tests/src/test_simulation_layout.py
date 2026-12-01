"""随机布局的空间约束、可复现性、原始记录与真实主循环反馈。"""

import copy
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src'))
from simulation.config import load
from simulation.session import Session
from simulation.world import World, rectangle_overlap

ROOT = Path(__file__).resolve().parents[2]


class RandomLayoutTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()

    def test_many_layouts_keep_corners_on_stage_and_clear_each_other_and_car(self):
        options = self.cfg['random_layout']
        vehicle = self.cfg['vehicle']
        car_radius = math.hypot(vehicle['length_m']/2+vehicle['claw_reach_m'], vehicle['width_m']/2)
        limit = self.cfg['arena']['platform_size_m']/2-options['edge_clearance_m']
        layouts = set()
        for scenario in ('mission', 'front', 'rear', 'approach', 'push', 'push-angled'):
            for seed in range(100):
                w = World(self.cfg, self.robot, scenario, seed=seed)
                layouts.add(tuple(tuple(b['xy_m']) for b in w.blocks))
                self.assertTrue(w.randomized)
                self.assertEqual(len(w.blocks), 3)
                for i, b in enumerate(w.blocks):
                    c, s = math.cos(math.radians(b['yaw_deg'])), math.sin(math.radians(b['yaw_deg']))
                    half = b['size_m']/2
                    x, y = b['xy_m']
                    for f in (-half, half):
                        for side in (-half, half):
                            self.assertLessEqual(abs(x+f*c-side*s), limit+1e-9)
                            self.assertLessEqual(abs(y+f*s+side*c), limit+1e-9)
                    self.assertGreaterEqual(math.hypot(x-w.x,y-w.y),
                                            car_radius+half*math.sqrt(2)+options['car_clearance_m'])
                    self.assertFalse(w._overlaps_car(b, w.x, w.y, w.yaw))
                    for other in w.blocks[:i]:
                        self.assertFalse(rectangle_overlap((x,y),(half,)*2,math.radians(b['yaw_deg']),
                            other['xy_m'],(other['size_m']/2,)*2,math.radians(other['yaw_deg'])))
                        self.assertGreaterEqual(math.dist(b['xy_m'],other['xy_m']),
                            (b['size_m']+other['size_m'])/math.sqrt(2)+options['block_clearance_m'])
                    for key in ('id', 'tag_ids', 'color', 'size_m'):
                        self.assertEqual(b[key], self.cfg['blocks'][i][key])
        self.assertGreaterEqual(len(layouts), 100)

    def test_seed_repeats_layout_without_mutating_config_or_global_random_state(self):
        before = copy.deepcopy(self.cfg)
        rng_state = random.getstate()
        a = World(self.cfg,self.robot,'push',seed=42)
        b = World(self.cfg,self.robot,'push',seed=42)
        c = World(self.cfg,self.robot,'push',seed=43)
        self.assertEqual(a.initial_block_poses,b.initial_block_poses)
        self.assertNotEqual(a.initial_block_poses,c.initial_block_poses)
        self.assertEqual(self.cfg,before)
        self.assertEqual(random.getstate(),rng_state)
        with patch('simulation.layout.random.SystemRandom') as source:
            source.return_value.getrandbits.side_effect = [101,102]
            d,e = World(self.cfg,self.robot),World(self.cfg,self.robot)
        self.assertEqual((d.layout_seed,e.layout_seed),(101,102))
        self.assertNotEqual(d.initial_block_poses,e.initial_block_poses)

    def test_fixed_and_legacy_layouts_keep_original_positions_and_angled_scenario(self):
        w = World(self.cfg,self.robot,'push-angled',randomize=False)
        self.assertFalse(w.randomized)
        self.assertIsNone(w.layout_seed)
        self.assertEqual([b['xy_m'] for b in w.blocks],[b['xy_m'] for b in self.cfg['blocks']])
        self.assertEqual(w.blocks[0]['yaw_deg'],30)
        old = copy.deepcopy(self.cfg)
        del old['random_layout']
        self.assertFalse(World(old,self.robot).randomized)
        self.assertTrue(World(old,self.robot,seed=1).randomized)

    def test_special_scenarios_are_not_randomized_and_angle_randomization_is_optional(self):
        for name in ('edge','no-target'):
            w = World(self.cfg,self.robot,name,randomize=True,seed=42)
            self.assertFalse(w.randomized)
            self.assertIsNone(w.layout_seed)
            if name == 'edge':
                self.assertEqual(w.blocks[0]['xy_m'],[1.65,0.])
            else:
                self.assertEqual(w.blocks,[])
        self.cfg['random_layout']['random_yaw'] = False
        w = World(self.cfg,self.robot,'push-angled',seed=1)
        self.assertEqual([b['yaw_deg'] for b in w.blocks],[30,0,0])
        self.assertNotEqual(w.blocks[0]['xy_m'],self.cfg['blocks'][0]['xy_m'])

    def test_impossible_layout_fails_instead_of_overlapping_or_falling_back(self):
        for key in ('edge_clearance_m','car_clearance_m','block_clearance_m'):
            cfg = copy.deepcopy(self.cfg)
            cfg['random_layout'].update({key:10,'max_attempts':10})
            before = copy.deepcopy(cfg)
            with self.subTest(key=key),self.assertRaisesRegex(ValueError,'无法随机摆放'):
                World(cfg,self.robot,seed=42)
            self.assertEqual(cfg,before)

    def test_invalid_options_and_seed_are_rejected(self):
        for seed in (-1,2**32,True,'1',1.,float('nan')):
            with self.subTest(seed=seed),self.assertRaises(ValueError):
                World(self.cfg,self.robot,seed=seed)
        with self.assertRaises(ValueError):
            World(self.cfg,self.robot,randomize=False,seed=1)
        with self.assertRaises(ValueError):
            World(self.cfg,self.robot,randomize=1)
        cases = [('enabled',1),('random_yaw','true'),('max_attempts',0),('max_attempts',10001),
                 ('max_attempts',True),('max_attempts',1.5)]
        cases += [(key,value) for key in ('edge_clearance_m','car_clearance_m','block_clearance_m')
                  for value in (-1,True,float('nan'),float('inf'),'1')]
        with tempfile.TemporaryDirectory() as temp:
            p = Path(temp)/'simulation.json'
            for key,value in cases:
                cfg = copy.deepcopy(self.cfg)
                cfg['random_layout'][key] = value
                p.write_text(json.dumps(cfg),encoding='utf-8')
                with self.subTest(key=key,value=value),self.assertRaises(ValueError):
                    load(p)
            cfg = copy.deepcopy(self.cfg)
            cfg['scenarios']['edge']['randomize_blocks'] = 0
            p.write_text(json.dumps(cfg),encoding='utf-8')
            with self.assertRaises(ValueError): load(p)

    def test_initial_layout_is_saved_separately_from_moving_blocks(self):
        s = Session(self.cfg,self.robot,'push',seed=1)
        initial = copy.deepcopy(s.world.initial_block_poses)
        self.assertEqual(s.run(),0)
        report = s.summary()
        self.assertEqual(report['layout'],dict(mode='random',seed=1,initial_blocks=initial))
        self.assertNotEqual(report['blocks'][0]['xy_m'],initial[0]['xy_m'])
        report['layout']['initial_blocks'][0]['xy_m'][0] = 123
        self.assertEqual(s.world.initial_block_poses,initial)
        self.assertFalse(s.world.fell)
        self.assertEqual(s.world.wheel_speeds(),(0,0))

    def test_difficult_layout_is_kept_and_controller_stops_on_obstruction(self):
        s = Session(self.cfg,self.robot,'push',seed=0)
        initial = copy.deepcopy(s.world.initial_block_poses)
        self.assertEqual(s.run(),1)
        self.assertEqual(s.world.layout_seed,0)
        self.assertEqual(s.world.initial_block_poses,initial)
        self.assertEqual(s.push_report['outcome'],'aborted')
        self.assertFalse(s.world.fell)
        self.assertEqual(s.world.wheel_speeds(),(0,0))

    def test_cli_can_reproduce_a_layout_or_choose_fixed_mode(self):
        env = dict(os.environ,PYTHONPATH=str(ROOT/'src'),PYTHONIOENCODING='utf-8')
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/'result.json'
            for options,mode,seed in ((['--seed','1'],'random',1),(['--fixed-blocks'],'fixed',None)):
                completed = subprocess.run([sys.executable,'-m','simulation','--headless','--scenario','push',
                    '--quiet','--summary',str(output)]+options,cwd=ROOT,env=env,capture_output=True,encoding='utf-8',timeout=30)
                self.assertEqual(completed.returncode,0,completed.stderr)
                result = json.loads(output.read_text(encoding='utf-8'))
                self.assertEqual(result['layout']['mode'],mode)
                self.assertEqual(result['layout']['seed'],seed)
                expected = World(self.cfg,self.robot,'push',randomize=mode=='random',seed=seed)
                self.assertEqual(result['layout']['initial_blocks'],expected.initial_block_poses)
            invalid = subprocess.run([sys.executable,'-m','simulation','--headless','--fixed-blocks',
                '--seed','1'],cwd=ROOT,env=env,capture_output=True,encoding='utf-8',timeout=30)
            self.assertEqual(invalid.returncode,2)
            self.assertIn('固定布局',invalid.stderr)
            self.assertNotIn('3D依赖安装',invalid.stderr)


if __name__ == '__main__':
    unittest.main()
