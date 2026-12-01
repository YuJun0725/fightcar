"""实车推块专项的假输入检查，不导入或打开厂商硬件。"""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
from fightcar import push_test as push


class PushTests(unittest.TestCase):
    def setUp(self):
        self.cfg = push.load_config(ROOT / 'config/push_test.json')
        self.motion = push.approach.load_config(ROOT / 'config/approach_test.json')
        self.edge = push.load_edge_config(ROOT / 'config/edge_stop.json', backward=True)
        self.now = 0.
        self.commands = []
        self.logs = []
        self.push_at = self.reverse_at = None

    def sleep(self, dt):
        self.now += dt

    def apply(self, wheels):
        self.commands.append((self.now, wheels))
        sign = self.motion['forward_sign']
        if wheels == push.WheelCommand(sign*self.cfg['push_speed'], sign*self.cfg['push_speed']) and self.push_at is None:
            self.push_at = self.now
        if wheels == push.WheelCommand(-sign*self.cfg['backoff_speed'], -sign*self.cfg['backoff_speed']) and self.reverse_at is None:
            self.reverse_at = self.now
        return True

    def latest(self):
        # 确认进入推行后立即失去 Tag，直推仍由前光电结束。
        return push.approach.View(self.now, True, .25) if self.push_at is None else None

    def front(self):
        hit = self.push_at is not None and self.now-self.push_at >= .5
        if self.reverse_at is not None and self.now-self.reverse_at>=.2:hit=False
        return int(hit), 0

    def run_case(self, latest=None, front=None, apply=None, rear=lambda:(0,0)):
        result = push.run(self.cfg, self.motion, self.edge, latest or self.latest,
                          front or self.front, apply or self.apply,
                          read_rear=rear,clock=lambda:self.now, sleep=self.sleep, log=self.logs.append)
        self.assertEqual(self.commands[-1][1], push.STOP)
        return result

    def test_push_keeps_going_after_tag_loss_then_either_front_triggers_backoff(self):
        for side in (0,1):
            with self.subTest(side=side):
                self.setUp()
                def front():
                    values=[0,0]
                    values[side]=self.front()[0]
                    return tuple(values)
                completed,reason=self.run_case(front=front)
                self.assertTrue(completed,reason)
                self.assertIn('方块掉落未确认',reason)
                self.assertGreaterEqual(self.push_at,push.approach.SETTLE_S)
                self.assertIsNotNone(self.reverse_at)
                first_reverse=next(i for i,(_,w) in enumerate(self.commands) if w.left<0)
                self.assertEqual(self.commands[first_reverse-1][1],push.STOP)
                self.assertGreaterEqual(self.now-self.reverse_at,.2)

    def test_start_edge_never_moves(self):
        completed,reason=self.run_case(front=lambda:(1,0),rear=lambda:(1,0))
        self.assertFalse(completed)
        self.assertIn('后方不能确认台内',reason)
        self.assertTrue(all(w==push.STOP for _,w in self.commands))

    def test_two_second_pause_starts_after_stop_commands_complete(self):
        stop_requested=[None];stop_ready=[None]
        def apply(w):
            self.apply(w)
            if w==push.STOP and self.push_at is not None and self.reverse_at is None:
                if stop_requested[0] is None:stop_requested[0]=self.now
                if self.now-stop_requested[0]<.15:return False
                if stop_ready[0] is None:stop_ready[0]=self.now
            return True
        completed,reason=self.run_case(apply=apply)
        self.assertTrue(completed,reason)
        self.assertGreaterEqual(self.reverse_at-stop_ready[0],2.)
        self.assertLess(self.reverse_at-stop_ready[0],2.+self.cfg['rear_confirm_ms']/1000+.05)
        self.assertTrue(all(w==push.STOP for t,w in self.commands if stop_ready[0]<=t<self.reverse_at))

    def test_near_but_off_center_rotates_before_push(self):
        def latest():
            return push.approach.View(self.now,True,.25,20 if self.now<.4 else 0)
        completed,reason=self.run_case(latest=latest)
        self.assertTrue(completed,reason)
        self.assertTrue(any(w.left*w.right<0 for _,w in self.commands))
        self.assertGreaterEqual(self.push_at,.4+push.approach.SETTLE_S)

    def test_near_approach_does_not_drive_past_handoff_distance_while_misaligned(self):
        cfg=dict(self.motion,require_align_at_stop=True,stop_distance_m=.3)
        phase,wheels=push.approach.movement(push.approach.View(0,True,.25,10),None,cfg,approaching=True)
        self.assertLess(wheels.left*wheels.right,0)

    def test_stale_or_missing_handoff_image_never_starts_push(self):
        completed,reason=self.run_case(latest=lambda:push.approach.View(0.,True,.25))
        self.assertFalse(completed)
        self.assertIn('未重新确认',reason)
        self.assertIsNone(self.push_at)
        self.assertTrue(all(w==push.STOP for _,w in self.commands))

    def test_one_repeated_frame_does_not_count_as_two_confirmations(self):
        def latest():
            return push.approach.View(0. if self.now<.14 else .14,True,.25)
        completed,reason=self.run_case(latest=latest)
        self.assertFalse(completed)
        self.assertIsNone(self.push_at)

    def test_front_edge_during_search_pause_stops_and_retreats_without_push(self):
        completed,reason=self.run_case(latest=lambda:push.approach.View(self.now,False),
                                       front=lambda:(int(self.now>=.3 and (self.reverse_at is None or self.now-self.reverse_at<.2)),0))
        self.assertTrue(completed)
        self.assertIn('未进入推行',reason)
        self.assertIn('分段搜索·停车观察',self.logs)
        self.assertIsNone(self.push_at)
        self.assertIsNotNone(self.reverse_at)

    def test_recovery_uses_separate_rear_platform_config(self):
        self.edge.pop('rear_photo')
        self.cfg['backoff_s']=.4
        def latest():
            return push.approach.View(self.now,False) if self.now<.4 else push.approach.View(self.now,True,.25)
        completed,reason=self.run_case(latest=latest)
        self.assertTrue(completed,reason)
        self.assertIn('段后退',reason)
        self.assertIsNotNone(self.reverse_at)
        self.assertGreaterEqual(self.now-self.reverse_at,.2)

    def test_invalid_front_input_stops_without_retreat(self):
        completed,reason=self.run_case(front=lambda:(2,0) if self.push_at is not None else (0,0))
        self.assertFalse(completed)
        self.assertIn('数据无效',reason)
        self.assertIsNone(self.reverse_at)

    def test_push_timeout_counts_from_outputs_ready(self):
        self.cfg['push_timeout_s']=.4
        ready_at=[None]
        def apply(w):
            self.apply(w)
            if w==push.WheelCommand(300,300):
                if self.now-self.push_at<.12:return False
                if ready_at[0] is None:ready_at[0]=self.now
            return True
        completed,reason=self.run_case(front=lambda:(0,0),apply=apply)
        self.assertFalse(completed)
        self.assertIn('推行超时',reason)
        self.assertGreaterEqual(self.now-ready_at[0],.4)
        self.assertIsNone(self.reverse_at)

    def test_board_forward_sign_is_used_for_push_and_opposite_backoff(self):
        self.motion['forward_sign']=-1
        completed,reason=self.run_case()
        self.assertTrue(completed,reason)
        push_command=next(w for _,w in self.commands if abs(w.left)==self.cfg['push_speed'])
        self.assertEqual(push_command,push.WheelCommand(-300,-300))
        self.assertTrue(any(w==push.WheelCommand(120,120) for _,w in self.commands))


if __name__=='__main__':
    unittest.main()
