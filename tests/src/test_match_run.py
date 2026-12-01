from pathlib import Path
import sys
import unittest
from unittest.mock import patch,Mock
import subprocess
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.match_run import run_flow,run_process
from fightcar.platform_state import classify,wait_state,guard_on_platform
from fightcar.models import WheelCommand

class MatchTests(unittest.TestCase):
    def test_platform_levels(self):
        self.assertEqual(classify((0,0)),'on')
        self.assertEqual(classify((1,1)),'below')
        self.assertEqual(classify((0,1)),'mixed')
    def test_below_entry_confirm_then_push(self):
        events=[]
        def read():
            self.assertEqual(events,['entry'])
            return 'on'
        ok,reason=run_flow(read,lambda:events.append('entry') or 0,
                           lambda:events.append('push') or 0,log=lambda s:None)
        self.assertTrue(ok,reason);self.assertEqual(events,['entry','push'])
    def test_already_on_skips_entry_and_mixed_stops(self):
        events=[]
        ok,_=run_flow(lambda:'on',lambda:events.append('entry') or 0,lambda:events.append('push') or 0,log=lambda s:None,start_on_platform=True)
        self.assertTrue(ok);self.assertEqual(events,['push'])
        events.clear()
        ok,_=run_flow(lambda:'mixed',lambda:events.append('entry') or 0,lambda:events.append('push') or 0,log=lambda s:None,start_on_platform=True)
        self.assertFalse(ok);self.assertEqual(events,[])
    def test_failed_climb_never_pushes(self):
        for exit_code,after in ((1,'on'),(0,'below'),(0,'mixed')):
            events=[]
            ok,_=run_flow(lambda:after,lambda:exit_code,lambda:events.append('push') or 0,log=lambda s:None)
            self.assertFalse(ok);self.assertEqual(events,[])
    def test_state_requires_stable_samples(self):
        now=[0.]
        def read():return (1,1) if now[0]<.1 else (0,0)
        def sleep(dt):now[0]+=dt
        state=wait_state(read,clock=lambda:now[0],sleep=sleep)
        self.assertEqual(state,'on');self.assertGreaterEqual(now[0],.35)
    def test_platform_guard_rejects_motion_but_never_blocks_stop(self):
        sent=[]
        now=[0.]
        apply=guard_on_platform(lambda w:sent.append(w) or True,lambda:(1,0),clock=lambda:now[0])
        self.assertFalse(apply(WheelCommand(300,300)))
        now[0]=.06
        with self.assertRaises(RuntimeError):apply(WheelCommand(300,300))
        apply(WheelCommand())
        self.assertTrue(all(w==WheelCommand() for w in sent))
    def test_child_timeout_requests_shutdown_and_motor_stop(self):
        process=Mock()
        process.poll.return_value=None
        process.wait.side_effect=[subprocess.TimeoutExpired('entry',1),0]
        stop=Mock()
        with patch('fightcar.match_run.subprocess.Popen',return_value=process):
            with self.assertRaises(subprocess.TimeoutExpired):run_process(['entry'],Path('.'),1,stop)
        process.send_signal.assert_called_once()
        stop.assert_called_once()
