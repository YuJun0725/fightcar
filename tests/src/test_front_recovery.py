from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.front_recovery import configure_recovery,recover_front_edge
from fightcar.models import WheelCommand

class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.cfg=dict(front_photo=dict(left_io=2,right_io=1,active_level=1),backoff_speed=300)
        configure_recovery(self.cfg)
        self.now=0.;self.sent=[]
    def sleep(self,dt):self.now+=dt
    def apply(self,w):self.sent.append((self.now,w));return True
    def run_case(self,front,rear):
        result=recover_front_edge(self.cfg,-1,front,rear,self.apply,clock=lambda:self.now,sleep=self.sleep,log=lambda msg:None)
        self.assertEqual(self.sent[-1][1],WheelCommand())
        return result
    def test_rear_safe_reverses_until_both_fronts_clear(self):
        ok,reason=self.run_case(lambda:(int(self.now<.3),0),lambda:(0,0))
        self.assertTrue(ok,reason)
        self.assertTrue(any(w==WheelCommand(300,300) for _,w in self.sent))
        started=next(t for t,w in self.sent if w!=WheelCommand())
        self.assertTrue(all(w==WheelCommand() for t,w in self.sent if t>=started+self.cfg['backoff_s']+.01))
        self.assertGreaterEqual(self.now,.4+.12+self.cfg['front_clear_s'])

    def test_front_is_read_only_after_complete_segment_and_stop(self):
        def front():
            self.assertEqual(self.sent[-1][1],WheelCommand())
            self.assertGreaterEqual(self.now,self.cfg['backoff_s'])
            return 0,0
        ok,reason=self.run_case(front,lambda:(0,0))
        self.assertTrue(ok,reason)
        started=next(t for t,w in self.sent if w!=WheelCommand())
        stop_at=next(t for t,w in self.sent if t>started and w==WheelCommand())
        self.assertGreaterEqual(stop_at-started,self.cfg['backoff_s'])

    def test_front_still_triggered_repeats_full_segment(self):
        ok,reason=self.run_case(lambda:(int(self.now<.9),0),lambda:(0,0))
        self.assertTrue(ok,reason)
        self.assertIn('2段后退',reason)
        segments=[];start=None
        for t,w in self.sent:
            if w!=WheelCommand() and start is None:start=t
            if w==WheelCommand() and start is not None:
                segments.append(t-start);start=None
        self.assertEqual(len(segments),2)
        self.assertTrue(all(t>=self.cfg['backoff_s']-1e-8 for t in segments))
    def test_either_rear_unsafe_prevents_motion(self):
        for pair in ((1,0),(0,1),(1,1)):
            self.setUp()
            ok,reason=self.run_case(lambda:(1,0),lambda:pair)
            self.assertFalse(ok)
            self.assertTrue(all(w==WheelCommand() for _,w in self.sent))
    def test_rear_changes_during_reverse_stops(self):
        ok,reason=self.run_case(lambda:(1,0),lambda:(int(self.now>=.2),0))
        self.assertFalse(ok)
        self.assertLess(self.now,.31)

    def test_short_rear_spike_does_not_abort_retreat(self):
        ok,reason=self.run_case(lambda:(0,0),lambda:(int(.199<=self.now<.219),0))
        self.assertTrue(ok,reason)
    def test_persistent_front_times_out(self):
        self.cfg['front_recovery_timeout_s']=.4
        ok,reason=self.run_case(lambda:(1,0),lambda:(0,0))
        self.assertFalse(ok)
        self.assertIn('超时',reason)
        self.assertLess(self.now,.45)
    def test_missing_rear_is_not_assumed_safe(self):
        ok,reason=self.run_case(lambda:(1,0),None)
        self.assertFalse(ok)
        self.assertTrue(all(w==WheelCommand() for _,w in self.sent))
