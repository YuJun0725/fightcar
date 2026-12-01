import copy
from pathlib import Path
import sys
import unittest
import math
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.selective_push_test import Trial,load_config,demo_record
from fightcar.selective_geometry import scene,make_plan
from fightcar.models import WheelCommand

ROOT=Path(__file__).resolve().parents[2]
class SelectiveTests(unittest.TestCase):
    def setUp(self):
        self.cfg=load_config(ROOT/'config/selective_push_test.json')
    def record(self,x=.28,z=.9):
        r=demo_record();r['blocks'][1]['xyz_m']=[x,0,z];return r
    def test_only_zero_is_target(self):
        r=self.record();r['blocks'][0]['tag_ids']=[2];r['tags']=[{'id':2},{'id':1}]
        self.assertEqual(make_plan(scene(r,self.cfg),self.cfg)['status'],'blocked')
    def test_near_protected_block_uses_far_side_of_bumper(self):
        p=make_plan(scene(self.record(),self.cfg),self.cfg)
        self.assertEqual(p['status'],'plan')
        self.assertGreater(p['desired_x_m'],0)
        self.assertFalse(p['options'][0]['feasible'])
        p=make_plan(scene(self.record(-.28),self.cfg),self.cfg)
        self.assertLess(p['desired_x_m'],0)
    def test_touching_blocks_rejected_instead_of_promising_safe_push(self):
        p=make_plan(scene(self.record(.15),self.cfg),self.cfg)
        self.assertEqual(p['status'],'blocked')
        self.assertIn('贴靠',p['reason'])
    def test_missing_protected_position_blocks_motion(self):
        r=self.record();r['blocks'].pop()
        with self.assertRaises(ValueError):scene(r,self.cfg)
    def test_mixed_zero_protected_labels_not_target(self):
        r=self.record();r['blocks'][0]['tag_ids']=[0,2];r['tags'].append({'id':2})
        self.assertEqual(make_plan(scene(r,self.cfg),self.cfg)['status'],'blocked')
    def test_trial_refuses_photo_edge_and_missing_scene(self):
        now=[0.];sent=[]
        def sleep(dt):now[0]+=dt
        trial=Trial(self.cfg,lambda:None,lambda:((1,0),(0,0)),lambda w:sent.append(w) or True,
                    clock=lambda:now[0],sleep=sleep,log=lambda s:None)
        ok,reason=trial.run()
        self.assertFalse(ok)
        self.assertTrue(all(w==WheelCommand() for w in sent))
    def test_protected_object_cannot_disappear_after_being_seen(self):
        now=[0.];record=self.record();record['timestamp_s']=0.
        trial=Trial(self.cfg,lambda:record,lambda:((0,0),(0,0)),lambda w:True,
                    clock=lambda:now[0],sleep=lambda dt:None,log=lambda s:None)
        trial.deadline=10
        trial.observation()
        record['blocks'].pop();record['tags'].pop()
        with self.assertRaisesRegex(RuntimeError,'保护方块丢失'):trial.observation()

    def test_rotation_envelope_is_checked_separately(self):
        r=self.record(.4,.4);r['blocks'][0]['xyz_m']=[0,0,1.2];r['timestamp_s']=0.
        sent=[]
        trial=Trial(self.cfg,lambda:r,lambda:((0,0),(0,0)),lambda w:sent.append(w) or True,
                    clock=lambda:0.,sleep=lambda dt:None,log=lambda s:None)
        trial.deadline=10
        with self.assertRaisesRegex(RuntimeError,'旋转扫掠'):
            trial.pulse(WheelCommand(300,-300),.1)
        self.assertTrue(all(w==WheelCommand() for w in sent))

    def test_offset_trial_runs_with_visual_feedback_and_stops(self):
        now=[0.];car=[0.,0.,0.];target=[0.,.9];neighbor=[.28,.9]
        command=[WheelCommand()];sent=[];logs=[]
        def point(p):
            dx,dz=p[0]-car[0],p[1]-car[1];a=car[2]
            return [math.cos(a)*dx-math.sin(a)*dz,0.,math.sin(a)*dx+math.cos(a)*dz]
        def latest():
            return dict(state='live',pose_status='ready',center_geometry=True,timestamp_s=now[0],warnings=[],
                        tags=[{'id':0},{'id':1}],blocks=[dict(id='zero',tag_ids=[0],xyz_m=point(target)),
                        dict(id='one',tag_ids=[1],xyz_m=point(neighbor))])
        def apply(w):command[0]=w;sent.append(w);return True
        def sleep(dt):
            w=command[0];car[2]+=(w.right-w.left)/600*math.radians(24)*dt
            speed=(w.left+w.right)/600*.1
            car[0]+=math.sin(car[2])*speed*dt;car[1]+=math.cos(car[2])*speed*dt
            z=point(target)[2]
            if z<.575:
                target[0]+=math.sin(car[2])*(.575-z);target[1]+=math.cos(car[2])*(.575-z)
            now[0]+=dt
        trial=Trial(self.cfg,latest,lambda:((0,0),(0,0)),apply,clock=lambda:now[0],sleep=sleep,log=logs.append)
        ok,reason=trial.run()
        self.assertTrue(ok,reason)
        self.assertGreater(trial.chosen,0)
        self.assertTrue(any(w.left*w.right<0 for w in sent))
        self.assertEqual(sent[-1],WheelCommand())
        self.assertEqual(neighbor,[.28,.9])
