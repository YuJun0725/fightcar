from contextlib import contextmanager
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar import push_test as push
from fightcar.push_cycles import run_cycles

ROOT=Path(__file__).resolve().parents[2]

class PushCycleTests(unittest.TestCase):
    def setUp(self):
        self.cfg=push.load_config(ROOT/'config/push_test.json')
        self.cfg['cycle_round_limit']=2
        self.now=0.;self.commands=[];self.readers=[];self.reader_active=False
        self.turn_requested=self.turn_ready=None

    def sleep(self,dt):self.now+=dt

    def apply(self,w):
        self.commands.append((self.now,w))
        if w.left*w.right<0:
            self.assertFalse(self.reader_active)
            if self.turn_requested is None:self.turn_requested=self.now
            if self.now-self.turn_requested<.12:return False
            if self.turn_ready is None:self.turn_ready=self.now
        return True

    @contextmanager
    def factory(self,after,excluded):
        self.readers.append((self.now,after,set(excluded)))
        self.reader_active=True
        try:
            yield SimpleNamespace(selector=SimpleNamespace(locked_id='instance:test:'+str(len(self.readers))),view=None)
        finally:self.reader_active=False

    def round(self,*args,**kwargs):return True,'完成一次试推'

    def run_case(self,front=lambda:(0,0),round_fn=None,apply=None):
        return run_cycles(self.cfg,{}, {},front,apply or self.apply,self.factory,round_fn or self.round,
                          clock=lambda:self.now,sleep=self.sleep,log=lambda msg:None)

    def test_two_rounds_recreate_reader_exclude_previous_and_time_from_sent(self):
        done,reason=self.run_case()
        self.assertTrue(done,reason)
        self.assertEqual(len(self.readers),2)
        self.assertEqual(self.readers[1][2],{'instance:test:1'})
        turn_stop=next(t for t,w in self.commands if t>self.turn_ready and w==push.STOP)
        self.assertGreaterEqual(turn_stop-self.turn_ready,self.cfg['cycle_turn_s'])
        self.assertGreaterEqual(self.readers[1][1]-turn_stop,push.approach.SETTLE_S)
        self.assertEqual(self.commands[-1][1],push.STOP)

    def test_post_round_turn_does_not_wait_for_front_clear(self):
        done,reason=self.run_case(front=lambda:(1,0))
        self.assertTrue(done,reason)
        self.assertEqual(len(self.readers),2)
        self.assertIsNotNone(self.turn_ready)

    def test_next_round_still_checks_front_after_turn(self):
        def round_fn(*args,**kwargs):
            if len(self.readers)==1:return True,'前一轮已退回'
            return push.run(*args,**kwargs)
        done,reason=self.run_case(front=lambda:(1,0),round_fn=round_fn)
        self.assertFalse(done)
        self.assertIn('未接入后光电',reason)
        self.assertEqual(len(self.readers),2)
        self.assertEqual(self.commands[-1][1],push.STOP)

    def test_front_is_not_read_during_turn_and_is_read_after_stopping(self):
        turning=[False];reads_after=[0]
        def apply(w):
            turning[0]=w.left*w.right<0
            return self.apply(w)
        def front():
            self.assertFalse(turning[0], '定时转向期间不应读取光电')
            if self.turn_requested is not None:reads_after[0]+=1
            return 0,0
        def round_fn(*args,**kwargs):
            args[4]()
            return True,'完成'
        done,reason=self.run_case(front=front,apply=apply,round_fn=round_fn)
        self.assertTrue(done,reason)
        self.assertGreater(reads_after[0],0)
        self.assertEqual(len(self.readers),2)

    def test_failed_round_and_keyboard_interrupt_do_not_repeat(self):
        done,reason=self.run_case(round_fn=lambda *a,**k:(False,'目标丢失'))
        self.assertFalse(done)
        self.assertEqual(len(self.readers),1)
        self.assertTrue(all(w==push.STOP for _,w in self.commands))
        def interrupted(*a,**k):raise KeyboardInterrupt()
        with self.assertRaises(KeyboardInterrupt):self.run_case(round_fn=interrupted)
        self.assertEqual(self.commands[-1][1],push.STOP)

    def test_turn_send_failure_finishes_stopped(self):
        def apply(w):self.commands.append((self.now,w));return w==push.STOP
        with self.assertRaises(TimeoutError):self.run_case(apply=apply)
        self.assertEqual(self.commands[-1][1],push.STOP)

    def test_zero_round_limit_does_not_stop_after_three(self):
        self.cfg['cycle_round_limit']=0
        def round_fn(*a,**k):return (True,'完成') if len(self.readers)<=4 else (False,'IO故障')
        done,reason=self.run_case(round_fn=round_fn)
        self.assertFalse(done)
        self.assertEqual(len(self.readers),5)
        self.assertIn('第5轮',reason)

    def test_confirmed_loss_reopens_reader_without_counting_round_or_excluding_target(self):
        self.cfg['cycle_round_limit']=1
        def round_fn(*args,**kwargs):
            if len(self.readers)==1:return False,'目标丢失超时'
            return True,'第二次搜索完成推行'
        done,reason=self.run_case(round_fn=round_fn)
        self.assertTrue(done,reason)
        self.assertEqual(len(self.readers),2)
        self.assertEqual(self.readers[1][2],set())
        self.assertGreaterEqual(self.readers[1][1]-self.readers[0][1],push.approach.SETTLE_S)
        self.assertIn('已完成1轮',reason)
        self.assertTrue(all(w==push.STOP for _,w in self.commands))

    def test_handoff_loss_researches_but_io_error_does_not(self):
        self.cfg['cycle_round_limit']=1
        def round_fn(*args,**kwargs):
            if len(self.readers)==1:return False,'停稳后未重新确认近距且已对准的方块，未开始推行'
            return False,'前光电数据无效'
        done,reason=self.run_case(round_fn=round_fn)
        self.assertFalse(done)
        self.assertEqual(len(self.readers),2)
        self.assertIn('数据无效',reason)
