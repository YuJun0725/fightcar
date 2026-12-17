from pathlib import Path
from contextlib import contextmanager
from types import SimpleNamespace
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar import push_test as p
from fightcar.patrol_search import patrol_step
from fightcar.push_cycles import run_with_research

ROOT=Path(__file__).resolve().parents[2]
class PatrolSearchTests(unittest.TestCase):
    def setUp(self):
        self.cfg=p.load_config(ROOT/'config/push_test.json')
        self.motion=p.approach.load_config(ROOT/'config/approach_test.json')
        self.motion['forward_sign']=-1
        self.now=0.;self.sent=[];self.last=p.STOP;self.back=False
    def sleep(self,dt):self.now+=dt
    def apply(self,w):
        self.sent.append((self.now,w));self.last=w
        if w.left>0 and w.right>0:self.back=True
        return True
    def view(self):return p.approach.View(self.now,False)
    def run_step(self,front,latest=None):
        result=patrol_step(self.cfg,self.motion,front,latest or self.view,self.apply,
                           clock=lambda:self.now,sleep=self.sleep,log=lambda line:None)
        self.assertEqual(self.sent[-1][1],p.STOP)
        return result
    def test_patrol_without_photo_inputs(self):
        ok, reason = self.run_step(None)
        self.assertTrue(ok, reason)
        self.assertTrue(any(w.left < 0 and w.right < 0 for _,w in self.sent))
        self.assertFalse(self.back)

    def test_short_forward_then_stop(self):
        ok,reason=self.run_step(lambda:(0,0))
        self.assertTrue(ok,reason)
        drive=[t for t,w in self.sent if w.left<0 and w.right<0]
        self.assertTrue(drive)
        self.assertGreaterEqual(self.now-drive[0],self.cfg['patrol_forward_s'])

    def test_fusion_allows_350ms_but_regular_mode_stops(self):
        def delayed():return p.approach.View(self.now-.35,False)
        self.motion['bridge_frame_age_s']=.45
        self.assertTrue(self.run_step(lambda:(0,0),delayed)[0])
        self.assertTrue(any(w.left<0 for _,w in self.sent))
        self.setUp()
        self.assertFalse(self.run_step(lambda:(0,0),delayed)[0])
        self.assertTrue(all(w==p.STOP for _,w in self.sent))

    def test_pause_requires_new_frame_and_only_finishes_remaining_time(self):
        def intermittent():
            if .26<=self.now<.38:return None
            if .38<=self.now<.50:return p.approach.View(.24,False)
            return self.view()
        ok,reason=self.run_step(lambda:(0,0),intermittent)
        self.assertTrue(ok,reason)
        self.assertTrue(all(w==p.STOP for t,w in self.sent if .26<=t<.50))
        moving=[t for t,w in self.sent if w.left<0]
        self.assertLess(min(moving),.26)
        self.assertGreaterEqual(max(moving),.50)
        self.assertAlmostEqual(len(moving)*p.PERIOD_S,self.cfg['patrol_forward_s'],delta=.025)

    def test_frozen_frame_times_out_while_stopped(self):
        self.cfg['patrol_frame_wait_s']=.5
        frozen=p.approach.View(.12,False)
        ok,reason=self.run_step(lambda:(0,0),lambda:frozen)
        self.assertFalse(ok)
        self.assertIn('等待新画面',reason)
        self.assertTrue(all(w==p.STOP for t,w in self.sent if t>.42))
        self.assertLess(self.now,1.1)

    def test_target_on_recovery_prevents_restart(self):
        def recovered():
            return None if self.now<.35 else p.approach.View(self.now,True,.6)
        ok,reason=self.run_step(lambda:(0,0),recovered)
        self.assertTrue(ok,reason)
        self.assertIn('发现目标',reason)
        self.assertTrue(all(w==p.STOP for _,w in self.sent))

    def test_front_edge_during_wait_prevents_forward_restart(self):
        def front():return (int(.31<=self.now<.38),0)
        ok,reason=self.run_step(front,lambda:None if self.now<.45 else self.view())
        self.assertTrue(ok,reason)
        self.assertTrue(self.back)
        self.assertFalse(any(w.left<0 and w.right<0 for _,w in self.sent))
    def test_edge_stops_then_backoff_then_guarded_turn(self):
        def front():return (int(self.now>.2 and not self.back),0)
        ok,reason=self.run_step(front)
        self.assertTrue(ok,reason)
        self.assertTrue(self.back)
        self.assertTrue(any(w.left*w.right<0 for _,w in self.sent))
    def test_edge_during_patrol_turn_stops(self):
        def front():return (int((self.now>.2 and not self.back) or self.last.left*self.last.right<0),0)
        ok,reason=self.run_step(front)
        self.assertFalse(ok)
        self.assertIn('转向再次触边',reason)
    def test_uncleared_front_and_camera_loss_do_not_continue(self):
        ok,reason=self.run_step(lambda:(1,0))
        self.assertFalse(ok)
        self.assertIn('仍触边',reason)
        self.assertFalse(any(w.left*w.right<0 for _,w in self.sent))
        self.setUp()
        ok,reason=self.run_step(lambda:(0,0),lambda:None)
        self.assertFalse(ok)
        self.assertTrue(all(w==p.STOP for _,w in self.sent))
    def test_search_timeout_relocates_then_researches(self):
        count=[0]
        @contextmanager
        def factory(after,excluded):
            count[0]+=1
            class Reader:
                selector=SimpleNamespace(locked_id=None)
                @property
                def view(inner):return self.view()
            yield Reader()
        def run_round(*a,**k):return (False,'搜索未发现方块') if count[0]==1 else (True,'找到后完成')
        done,reason,_=run_with_research(self.cfg,self.motion,{},lambda:(0,0),self.apply,factory,run_round,
                                       clock=lambda:self.now,sleep=self.sleep,log=lambda line:None)
        self.assertTrue(done,reason)
        self.assertEqual(count[0],2)
        self.assertTrue(any(w.left<0 and w.right<0 for _,w in self.sent))
    def test_only_valid_no_target_frames_can_request_patrol(self):
        cfg=dict(self.motion,patrol_search_s=.5,timeout_s=1.)
        ok,reason=p.approach.run_trial(cfg,{},self.view,None,None,self.apply,
                                      clock=lambda:self.now,sleep=self.sleep,log=lambda line:None)
        self.assertEqual(reason,'搜索未发现方块')
        self.setUp()
        ok,reason=p.approach.run_trial(cfg,{},lambda:p.approach.View(self.now,True),None,None,self.apply,
                                      clock=lambda:self.now,sleep=self.sleep,log=lambda line:None)
        self.assertEqual(reason,'搜索未发现方块')
        self.setUp()
        ok,reason=p.approach.run_trial(cfg,{},lambda:None,None,None,self.apply,
                                      clock=lambda:self.now,sleep=self.sleep,log=lambda line:None)
        self.assertNotEqual(reason,'搜索未发现方块')
        self.assertTrue(all(w==p.STOP for _,w in self.sent))
