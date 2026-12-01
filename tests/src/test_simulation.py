"""几何反馈/原主循环端到端测试，不打开实物电机或相机。"""

import copy
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from simulation.config import load
from simulation.hardware import SimulationHardware
from simulation.session import Session
from simulation.vision import VirtualPositions
from simulation.world import World
from fightcar.models import Command, WheelCommand
from fightcar.behaviors.enter_platform import EnterPlatformBehavior
from fightcar.perception.edge import photo_edges
from fightcar.perception.target import level_position


class SimulationTests(unittest.TestCase):
    def setUp(self):
        self.cfg,self.robot = load()
        self.cfg['random_layout']['enabled'] = False  # 固定场景回归；随机布局单独覆盖。

    def test_original_entries_and_full_mission_complete_from_geometry(self):
        for name in ('mission','front','rear','approach'):
            with self.subTest(name=name), patch('fightcar.hardware.uptech_adapter._real_factory',
                    side_effect=AssertionError('禁止实物接口')):
                s = Session(self.cfg,self.robot,name)
                self.assertEqual(s.run(),0)
                self.assertTrue(s.world.all_wheels_on())
                self.assertFalse(s.world.fell)
                self.assertEqual(s.world.wheel_speeds(),(0,0))
                if name == 'approach':
                    p = level_position(s.world.camera_position(s.world.blocks[0]), self.cfg['camera']['pitch_deg'])
                    self.assertLessEqual(p[2],self.robot['approach_block']['stop_distance_m'])
                    self.assertGreater(p[2],.30)
                if name == 'mission':
                    # 精调改变登台后的位置，直接斜推可能先触边；推落必须独立核验。
                    # 固定正对推落及“触边但未推落”分别由 test_push_block 覆盖。
                    self.assertGreater(s.world.blocks[0]['pushed_distance_m'], .1)
                    self.assertEqual(s.push_report['outcome'], 'edge_reached_unverified')
                    self.assertIn('fine_align', [state for _,_,state in s.states])
                    phases = [phase for _,phase,_ in s.states]
                    self.assertLess(phases.index('entry'),phases.index('approach'))
                    stamps = s.hardware.sample_times
                    self.assertTrue(all(abs(b-a-.02)<1e-8 for a,b in zip(stamps,stamps[1:])))

    def test_motor_not_moving_cannot_pass_by_time_or_behavior_state(self):
        cfg = copy.deepcopy(self.cfg)
        cfg['vehicle']['speed_scale_m_s'] = 0.0
        s = Session(cfg,self.robot,'front')
        self.assertEqual(s.run(),1)
        self.assertFalse(s.world.ever_on)
        self.assertAlmostEqual(s.world.x,-1.58)

    def test_sensors_do_not_depend_on_state_names(self):
        w = World(self.cfg,self.robot)
        hw = SimulationHardware(self.robot,w)
        before = w.snapshot()
        for state in ('complete','lift_trailing','approach','verify'):
            hw.set_state(state,w.now)
            self.assertEqual(w.snapshot(),before)

    def test_drive_mapping_send_gap_and_stop_preemption(self):
        w = World(self.cfg,self.robot,'approach');w.yaw=0
        hw = SimulationHardware(self.robot,w);hw.open()
        try:
            hw.apply(Command(WheelCommand(200,200)))
            self.assertEqual(w.wheel_speeds(),(0,0))  # 初始化停车后仍需保持发送间隔。
            w.advance(.05)
            hw.apply(Command(WheelCommand(200,200)))
            self.assertEqual(w.wheel_speeds(),(200,0))
            w.advance(.02)
            hw.apply(Command(WheelCommand(300,300)))
            self.assertEqual(w.wheel_speeds(),(200,0))
            hw.apply(Command())
            for _ in range(20):
                w.advance(.02);hw.apply(Command())
            self.assertEqual(w.wheel_speeds(),(0,0))
            speeds = [(i,v) for _,kind,i,v in hw.up.writes if kind == 'speed']
            self.assertNotIn((self.robot['drive']['right_id'],-300),speeds)
            times = [t for t,*_ in hw.up.writes]
            self.assertTrue(all(b-a >= .05-1e-8 for a,b in zip(times,times[1:])))
        finally:
            hw.close()

    def test_differential_motion_straight_and_in_place(self):
        w = World(self.cfg,self.robot,'approach');w.x=w.y=w.yaw=0;w.blocks=[]
        w.raw_speeds.update({1:100,2:-100});w.advance(1)
        self.assertAlmostEqual(w.x,.1);self.assertAlmostEqual(w.y,0)
        w.raw_speeds.update({1:-100,2:-100});w.advance(.5)
        self.assertAlmostEqual(w.x,.1);self.assertAlmostEqual(w.y,0)
        self.assertAlmostEqual(w.yaw,.1/self.cfg['vehicle']['track_m'])

    def test_stage_needs_claws_and_gray_changes_by_position(self):
        w = World(self.cfg,self.robot,'front');w.blocks=[]
        w.raw_speeds.update({1:200,2:-200});w.advance(3)
        self.assertFalse(w.all_wheels_on())
        self.assertIn('支撑爪',w.blocked)
        for name in ('front','rear'):
            pose = self.robot['support']['poses'][name]
            indices = (0,1) if name == 'front' else (2,3)
            for i in indices: w.servos[self.robot['support']['ids'][i]]=pose[i]
            w.advance(2)
        self.assertTrue(w.all_wheels_on())
        self.assertTrue(all(w.snapshot().adc[ch] == 2300 for ch in self.robot['sensors']['gray_channels']))

    def test_edge_scenario_stops_without_falling(self):
        s = Session(self.cfg,self.robot,'edge');self.assertEqual(s.run(),1)
        moves = [cmd.wheels for _,cmd in s.hardware.history]
        self.assertTrue(any(w.left > 0 and w.right > 0 for w in moves))
        self.assertEqual(s.hardware.state, 'fault')  # 新危险角可锁存停车；退让方向另有逐组合测试。
        self.assertFalse(s.world.fell)
        self.assertEqual(s.world.wheel_speeds(),(0,0))

    def test_no_target_times_out_and_does_not_invent_target(self):
        s=Session(self.cfg,self.robot,'no-target');self.assertEqual(s.run(),1)
        self.assertEqual(s.source.detected_frames,0)
        self.assertFalse(s.world.fell)
        self.assertEqual(s.world.wheel_speeds(),(0,0))

    def test_virtual_camera_field_of_view_occlusion_and_frame_rate(self):
        w = World(self.cfg,self.robot,'approach');w.yaw=0
        source=VirtualPositions(w)
        frame=source.latest()
        self.assertIn('block:neutral',[p.target_id for p in frame.positions])
        w.advance(.01);self.assertIs(source.latest(),frame)
        w.yaw=math.pi;w.advance(.1)
        self.assertFalse(source.latest().positions)
        w.yaw=0
        b=copy.deepcopy(w.blocks[0]);b['id']='occluder';b['xy_m']=[-.10,0.04];b['size_m']=.40
        w.blocks.append(b);w.advance(.1)
        self.assertNotIn('block:neutral',[p.target_id for p in source.latest().positions])

    def test_entry_rejects_front_risk_gray_loss_and_timeout(self):
        for condition in ('front','gray','timeout'):
            w=World(self.cfg,self.robot,'approach');w.blocks=[];w.x=.99;w.y=0;w.yaw=0
            b=EnterPlatformBehavior(self.robot,'front',0)
            if condition == 'gray':w.x=1.1
            if condition == 'timeout':w.x=0
            result=b.tick(w.snapshot(),5 if condition == 'timeout' else 0)
            self.assertEqual(result,Command());self.assertEqual(b.state,'fault')

    def test_four_corner_channels_are_geometric_and_configurable(self):
        w=World(self.cfg,self.robot,'approach');w.x=1.0;w.y=0;w.yaw=0
        self.assertEqual(photo_edges(w.snapshot(),self.robot['sensors']),(True,True,False,False))
        w.yaw=math.pi
        self.assertEqual(photo_edges(w.snapshot(),self.robot['sensors']),(False,False,True,True))

    def test_sim_config_does_not_modify_real_config(self):
        from fightcar.config import load_config
        original=load_config()
        self.assertFalse(original['approach_block']['target_ids'])
        self.assertEqual(self.robot['approach_block']['target_ids'],['block:neutral'])
        self.assertNotIn('platform_entry',original)


if __name__ == '__main__':
    unittest.main()
