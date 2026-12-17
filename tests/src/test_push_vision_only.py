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

    def vision_push(self, result_after_contact):
        def forbidden():
            self.fail("纯视觉流程不应读取光电")
        def latest():
            if self.push_at is None:
                return push.approach.View(self.now, True, self.cfg["push_start_distance_m"])
            return result_after_contact()
        result = push.run(self.cfg, self.motion, self.edge, latest, forbidden, self.apply,
                          read_rear=forbidden, vision_push_s=.5, clock=lambda:self.now,
                          sleep=self.sleep, log=self.logs.append)
        self.assertIsNotNone(self.push_at)
        self.assertIsNone(self.reverse_at)
        self.assertEqual(self.commands[-1][1], push.STOP)
        return result

    def test_vision_only_fresh_frames_without_tag_finish_by_time(self):
        ok, reason = self.vision_push(lambda: push.approach.View(self.now, False))
        self.assertTrue(ok, reason)
        end = next(t for t, w in self.commands if t > self.push_at and w == push.STOP)
        self.assertAlmostEqual(end - self.push_at, .5, delta=push.PERIOD_S + 1e-6)

    def test_vision_only_stops_on_camera_failure(self):
        ok, reason = self.vision_push(lambda: None)
        self.assertFalse(ok)
        self.assertIn("画面失效", reason)
        self.assertLess(self.now - self.push_at, .5)

    def test_vision_only_stops_on_frozen_frame(self):
        ok, reason = self.vision_push(lambda: push.approach.View(self.push_at, False))
        self.assertFalse(ok)
        self.assertIn("画面失效", reason)
        self.assertLess(self.now - self.push_at, .5)
