"""斜角登台的几何回归及精调故障保护，不调用真实硬件。"""

from copy import deepcopy
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.behaviors.align_platform import PlatformAligner
from fightcar.behaviors.climb import ClimbBehavior
from fightcar.config import load_config, validate_config
from fightcar.models import Observation, WheelCommand
from simulation.climb_sweep import run_case
from simulation.config import load, angled_config
from simulation.session import Session


class ClimbAlignmentTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.robot = load()

    def assert_climbed(self, row):
        self.assertEqual(row['result'],0,row['messages'])
        self.assertTrue(row['all_wheels_on'])
        self.assertFalse(row['fell'])
        self.assertEqual(row['final_wheels'],(0,0))
        self.assertIsNotNone(row['alignment_error_deg'])
        self.assertLessEqual(row['alignment_error_deg'],8)
        self.assertAlmostEqual(row['max_sample_gap_s'],.02,places=8)
        states = [p['state'] for p in row['state_poses']]
        self.assertLess(states.index('fine_align'), states.index('prepare'))

    def test_front_rear_both_slants_and_sideways_at_four_speeds(self):
        with patch('fightcar.hardware.uptech_adapter._real_factory',side_effect=AssertionError('实物接口')):
            for speed in (50,100,200,300):
                for rear in (False,True):
                    for angle in (-60,-30,0,30,60,90):
                        with self.subTest(speed=speed,rear=rear,angle=angle):
                            self.assert_climbed(run_case(self.cfg,self.robot,angle,rear=rear,speed=speed))

    def test_other_platform_sides_and_off_center_starts(self):
        for side in (90,180,270):
            for offset in (-.6,.6):
                for angle in (-45,45):
                    with self.subTest(side=side,offset=offset,angle=angle):
                        self.assert_climbed(run_case(self.cfg,self.robot,angle,side=side,offset=offset))

    def test_reproduces_old_false_alignment_and_fixes_it(self):
        old=deepcopy(self.robot)
        old['climb_alignment']['enabled']=False
        old['climb']['approach_speed']=250
        old['climb']['lift_leading_s']=1.0
        before=run_case(self.cfg,old,30)
        self.assertGreater(before['alignment_error_deg'],20)
        self.assertEqual(before['result'],1)
        self.assert_climbed(run_case(self.cfg,self.robot,30))

    def test_settle_waits_for_actual_sends_then_invalid_distance_stops(self):
        b=PlatformAligner(self.robot,'front',1,0)
        observation=Observation('below',('front',),('rear',),'front',(0,0,380,0))
        self.assertEqual(b.tick(observation,5).wheels,WheelCommand())
        self.assertEqual(b.state,'settle')
        b.mark_applied(5)
        self.assertEqual(b.tick(observation,5.1).wheels,WheelCommand())
        self.assertNotEqual(b.tick(observation,5.2).wheels,WheelCommand())
        for bad in ((), (0,0,float('nan'),0), (0,0,-1,0)):
            other=PlatformAligner(self.robot,'front',1,0)
            self.assertEqual(other.tick(replace(observation,distance_adc=bad),0).wheels,WheelCommand())
            self.assertEqual(other.state,'fault')

    def test_constant_distance_cannot_claim_aligned_and_times_out_stopped(self):
        b=PlatformAligner(self.robot,'front',1,0)
        observation=Observation('below',('front',),('rear',),'front',(0,0,380,0))
        for i in range(1001):
            command=b.tick(observation,i*.02)
            b.mark_applied(i*.02)
            self.assertNotEqual(b.state,'complete')
        self.assertEqual(b.state,'fault')
        self.assertEqual(command.wheels,WheelCommand())

    def test_single_gray_during_fine_alignment_stops_without_climbing(self):
        b=ClimbBehavior(self.robot)
        b.state='fine_align'
        b.aligner=PlatformAligner(self.robot,'front',1,0)
        command=b.tick(Observation('partial',('front',),('rear',),'front',(0,0,380,0)),.5)
        self.assertEqual(b.state,'fault')
        self.assertEqual(command.wheels,WheelCommand())

    def test_motors_not_moving_cannot_complete_fine_alignment(self):
        cfg=deepcopy(self.cfg)
        cfg['vehicle']['speed_scale_m_s']=0
        s=Session(cfg,self.robot,'climb-angled',climb_angle=0)
        self.assertEqual(s.run(),1)
        self.assertFalse(s.world.all_wheels_on())
        self.assertEqual(s.world.wheel_speeds(),(0,0))
        self.assertNotIn('prepare',[state for _,_,state in s.states])

    def test_angle_selection_and_real_config_are_independent(self):
        original=deepcopy(self.cfg)
        for name,heading in (('climb-angled',-45),('climb-rear-angled',135)):
            s=Session(self.cfg,self.robot,name,climb_angle=-45)
            self.assertAlmostEqual(math.degrees(s.world.yaw),heading)
            self.assertFalse(s.world.randomized)
            self.assertFalse(s.world.blocks)
        self.assertEqual(self.cfg,original)
        self.assertFalse(load_config()['climb_alignment']['enabled'])
        for angle in (True,91,-91,float('nan'),'30'):
            with self.assertRaises(ValueError): angled_config(self.cfg,'climb-angled',angle)
        with self.assertRaises(ValueError): angled_config(self.cfg,'push',30)

    def test_configuration_rejects_unsafe_ranges(self):
        for key,value in (('enabled',1),('scan_speed',0),('seek_speed',200),('drop_ratio',.5),
                          ('peak_drop_adc',0),('min_span_adc',.5),('settle_s',float('nan')),('timeout_s',.1)):
            bad=deepcopy(self.robot)
            bad['climb_alignment'][key]=value
            with self.subTest(key=key), self.assertRaises(ValueError): validate_config(bad)
        legacy=load_config();del legacy['climb_alignment']
        validate_config(legacy)
        self.assertFalse(ClimbBehavior(legacy).fine_enabled)


if __name__ == '__main__':
    unittest.main()
