from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar import approach_test as approach
from fightcar.target_selection import LockedTargetSelector,StationaryReader
from fightcar.models import WheelCommand


class StationarySearchTests(unittest.TestCase):
    def setUp(self):
        self.now=0.;self.sent=[]
        self.selector=LockedTargetSelector(2,clock=lambda:self.now,log=lambda msg:None)
        self.transport=SimpleNamespace(selector=self.selector,view=None)
        self.reader=StationaryReader(self.transport,clock=lambda:self.now)
        self.command=self.reader.wrap_apply(lambda w:self.sent.append(w) or True)
        self.spin=WheelCommand(360,-360)

    def frame(self,stamp):
        return dict(state='live',pose_status='ready',center_geometry=True,timestamp_s=stamp,tags=[{'id':0}],
                    blocks=[dict(id='instance:test:1',tag_ids=[0],xyz_m=[0,0,.8],raw_distance_m=.8)])

    def publish(self,stamp):
        record=self.selector.select(self.frame(stamp),0)
        self.transport.view=approach.parse_view(record,0)

    def test_turn_frames_do_not_lock_then_only_stopped_new_frames_confirm(self):
        self.command(self.spin)
        for stamp in (.05,.10,.15):
            self.now=stamp;self.publish(stamp)
            self.assertFalse(self.reader.view.seen)
        self.assertIsNone(self.selector.locked_id)
        self.now=.2;self.command(approach.STOP)  # 可采纳时间为.32。
        self.now=.25;self.command(approach.STOP);self.publish(.25)
        self.assertFalse(self.reader.view.seen)
        self.now=.33;self.publish(.33)
        self.assertIsNone(self.selector.locked_id)
        self.now=.36;self.command(approach.STOP);self.publish(.36)
        self.assertEqual(self.selector.locked_id,'instance:test:1')
        self.assertEqual(self.reader.view.distance_m,.8)
        self.command(WheelCommand(-300,300))  # 锁定后的原地对准不受搜索门控限制。
        self.assertEqual(self.sent[-1],WheelCommand(-300,300))

    def test_pending_stop_does_not_open_selection(self):
        def apply(w):return w!=approach.STOP or self.now>=.4
        command=self.reader.wrap_apply(apply)
        command(self.spin)
        self.now=.2;command(approach.STOP);self.publish(.2)
        self.assertFalse(self.reader.view.seen)
        self.now=.4;command(approach.STOP)
        self.now=.5;self.publish(.5)
        self.assertFalse(self.reader.view.seen)
        self.now=.53;self.publish(.53)
        self.now=.56;self.publish(.56)
        self.assertIsNotNone(self.selector.locked_id)

    def test_cached_candidate_is_hidden_during_turn(self):
        self.publish(0.)
        self.assertTrue(self.reader.view.seen)
        self.command(self.spin)
        self.assertFalse(self.reader.view.seen)

    def test_racing_lock_stops_search_but_does_not_block_retreat(self):
        self.publish(0.);self.now=.05;self.publish(.05)
        self.command(self.spin)  # 控制循环尚未读取带中心的View。
        self.assertEqual(self.sent[-1],approach.STOP)
        retreat=WheelCommand(300,300)
        self.command(retreat)
        self.assertEqual(self.sent[-1],retreat)

    def test_continuous_mode_preserves_old_selection(self):
        reader=StationaryReader(self.transport,enabled=False)
        command=reader.wrap_apply(lambda w:self.sent.append(w) or True)
        command(self.spin);self.publish(0.);self.now=.1;self.publish(.1)
        self.assertIsNotNone(self.selector.locked_id)

    def test_real_search_step_finishes_turn_even_if_tag_appears_mid_turn(self):
        cfg=approach.load_config(Path(__file__).resolve().parents[2]/'config/approach_test.json')
        cfg['timeout_s']=1.5
        def latest():
            if self.now<.05:
                self.transport.view=approach.View(self.now,False)
            else:
                self.publish(self.now)
            return self.reader.view
        def sleep(dt):self.now+=dt
        times=[]
        def motor(w):times.append((self.now,w));return True
        approach.run_trial(cfg,{},latest,None,None,self.reader.wrap_apply(motor),
                           clock=lambda:self.now,sleep=sleep,log=lambda msg:None)
        first_stop=next(t for t,w in times if w==approach.STOP)
        self.assertGreaterEqual(first_stop,cfg['search_turn_s'])
        self.assertIsNotNone(self.selector.locked_id)
