from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.platform_state import RearPlatformFilter,guard_on_platform
from fightcar.models import WheelCommand

class RearFilterTests(unittest.TestCase):
    def test_single_spike_ignored_but_sustained_single_side_rejected(self):
        f=RearPlatformFilter()
        self.assertIsNone(f.update((0,0),0))
        self.assertTrue(f.update((0,0),.06))
        self.assertTrue(f.update((1,0),.08))
        self.assertTrue(f.update((0,0),.10))
        self.assertTrue(f.update((0,1),.12))
        self.assertFalse(f.update((0,1),.18))
    def test_alternating_sides_cannot_accumulate(self):
        f=RearPlatformFilter();f.update((0,0),0);f.update((0,0),.06)
        self.assertTrue(f.update((1,0),.08))
        self.assertTrue(f.update((0,1),.10))
        self.assertTrue(f.update((0,0),.12))
    def test_gap_returns_unknown_instead_of_assuming_safe(self):
        f=RearPlatformFilter();f.update((0,0),0);f.update((0,0),.06)
        self.assertIsNone(f.update((1,0),1.))
        self.assertFalse(f.update((1,0),1.06))
    def test_unknown_guard_sends_stop_but_does_not_claim_motion_ready(self):
        now=[0.];sent=[]
        guard=guard_on_platform(lambda w:sent.append(w) or True,lambda:(0,0),clock=lambda:now[0])
        self.assertFalse(guard(WheelCommand(300,300)))
        self.assertEqual(sent[-1],WheelCommand())
        now[0]=.06
        self.assertTrue(guard(WheelCommand(300,300)))
