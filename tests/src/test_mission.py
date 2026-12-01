"""组合流程的交接、故障隔离与板端无3D依赖运行。"""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.config import load_config,validate_config
from fightcar.hardware.simulated import SimulatedHardware
from fightcar.approach import SimulatedPositions
from fightcar.mission import run
from fightcar.models import Command,SensorSnapshot
from fightcar.behaviors.enter_platform import EnterPlatformBehavior
from test_bus_scheduler import Clock


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.cfg=load_config();self.cfg['approach_block']['target_ids']=['block:demo']

    def test_front_rear_and_side_sequences_use_one_hardware_session(self):
        for scenario in ('front','rear','left'):
            clock=Clock();hw=SimulatedHardware(self.cfg,scenario,clock)
            source=SimulatedPositions(self.cfg,hw,clock=clock)
            with patch.object(hw,'open',wraps=hw.open) as opened:
                self.assertEqual(run(self.cfg,hw,source,clock,clock.sleep),0)
                self.assertEqual(opened.call_count,1)
            self.assertEqual(hw.last_command,Command())

    def test_climb_failure_never_reads_vision_or_runs_approach(self):
        clock=Clock();hw=SimulatedHardware(self.cfg,'failed-climb',clock)
        source=SimulatedPositions(self.cfg,hw,clock=clock)
        with patch.object(source,'latest',side_effect=AssertionError('登台失败后不能靠近')) as latest:
            self.assertEqual(run(self.cfg,hw,source,clock,clock.sleep),1)
            latest.assert_not_called()
        self.assertFalse(hw.opened)
        self.assertEqual(hw.last_command,Command())

    def test_handoff_waits_for_terminal_stop_delivery(self):
        clock=Clock()
        class Hardware(SimulatedHardware):
            release_at=None
            waited_in_complete=False
            def apply(self,command):
                ready=super().apply(command)
                if self.on_platform and command.wheels == Command().wheels and self.release_at is None:
                    self.release_at=clock()+1.0
                if self.release_at is not None and clock()<self.release_at:
                    self.waited_in_complete |= self.state == 'complete'
                    return False
                if self.state == 'stow':
                    assert self.waited_in_complete and clock()>=self.release_at
                return ready
        hw=Hardware(self.cfg,clock=clock)
        source=SimulatedPositions(self.cfg,hw,clock=clock)
        self.assertEqual(run(self.cfg,hw,source,clock,clock.sleep),0)

    def test_rear_entry_moves_back_and_waits_for_stable_all_clear(self):
        b=EnterPlatformBehavior(self.cfg,'rear',0)
        adc=(0,0,0,0,2300,2300,0,0,0,0)
        risk=SensorSnapshot(0,adc,(1,1,1,1,1,1,0,0))
        self.assertEqual(b.tick(risk,0),Command(support='stowed'))
        b.mark_applied(0)
        self.assertLess(b.tick(risk,.5).wheels.left,0)
        clear=SensorSnapshot(.6,adc,(1,1,1,1,0,0,0,0))
        self.assertEqual(b.tick(clear,.6),Command())
        b.mark_applied(.6)
        self.assertFalse(b.done)
        b.tick(clear,1.0);self.assertEqual(b.state,'complete')

    def test_entry_parameter_validation(self):
        for value in ({'speed':0},{'speed':1024},{'timeout_s':float('nan')},{'foo':1},
                      {'clearance_s':-1},{'clearance_s':True},{'clearance_s':4.0}):
            self.cfg['platform_entry']=value
            with self.assertRaises(ValueError):validate_config(self.cfg)

    def test_entry_clearance_waits_for_movement_and_stopping_and_checks_risk(self):
        self.cfg['platform_entry']=dict(clearance_s=.5,timeout_s=4)
        clear=SensorSnapshot(0,(0,0,0,0,2300,2300,0,0,0,0),(1,1,1,1,0,0,0,0))
        b=EnterPlatformBehavior(self.cfg,'front',0)
        b.tick(clear,0);b.mark_applied(0)
        self.assertGreater(b.tick(clear,.5).wheels.left,0)
        self.assertGreater(b.tick(clear,1.0).wheels.left,0)  # 未发完移动目标，不能耗掉留距时间。
        b.mark_applied(1.0)
        self.assertGreater(b.tick(clear,1.02).wheels.left,0)
        self.assertEqual(b.tick(clear,1.55),Command())
        b.tick(clear,2.0);self.assertFalse(b.done)  # 停车尚未发完。
        b.mark_applied(2.0)
        b.tick(clear,2.31);self.assertTrue(b.done)
        for reverse in (False,True):
            b=EnterPlatformBehavior(self.cfg,'rear' if reverse else 'front',0)
            b.tick(clear,0);b.mark_applied(0);b.tick(clear,.5);b.mark_applied(.5)
            danger=list(clear.io);danger[6 if reverse else 4]=1
            self.assertEqual(b.tick(SensorSnapshot(.6,clear.adc,tuple(danger)),.6),Command())
            self.assertEqual(b.state,'fault')


if __name__ == '__main__':
    unittest.main()
