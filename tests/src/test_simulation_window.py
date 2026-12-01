"""可选实际窗口检查：设 FIGHTCAR_GUI_TESTS=1 后在 .venv-sim 中运行。"""

import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))


@unittest.skipUnless(os.environ.get('FIGHTCAR_GUI_TESTS') == '1','手动启用3D窗口测试')
class WindowTests(unittest.TestCase):
    def test_manual_target_keyboard_mouse_focus_and_mode_switch(self):
        from panda3d.core import Point2, Point3
        from unittest.mock import MagicMock
        from simulation.config import load, ROOT
        from simulation.window import Window
        cfg,robot=load()
        args=SimpleNamespace(scenario='follow',vision='rendered',task=None,auto_start=False,
                             auto_close=False,summary=None,screenshot=None,randomize=None,seed=None)
        window=Window(cfg,robot,args)
        folder=ROOT/'measurements'/'simulation'/'follow';folder.mkdir(parents=True,exist_ok=True)
        # 合成按键期间隔离其他桌面窗口抢焦点；下方显式注入失焦事件验证清理。
        window.base.ignore('window-event')
        def until(predicate):
            deadline=time.monotonic()+35
            while not predicate():
                self.assertLess(time.monotonic(),deadline,'手动目标窗口运行超时')
                self.assertFalse(window.session.finished.is_set(),list(window.session.messages))
                window.base.taskMgr.step();time.sleep(.002)
        try:
            window.base.taskMgr.step()
            window.target_mode_buttons['manual']['command']()
            self.assertEqual(window.session.world.target_motion.mode,'manual')
            self.assertTrue(window.layout_label.isHidden())
            self.assertFalse(window.target_slider.isHidden())
            window.target_slider['value']=8;window.target_slider.commandFunc()
            self.assertEqual(window.session.world.target_motion.manual_speed,.08)
            window.scene.orbit_yaw=-180
            window.set_speed(4)
            window.start_button['command']()
            until(lambda:window.session.world.now>=3)
            start=list(window.session.world.blocks[0]['xy_m'])
            window.base.messenger.send('w')
            until(lambda:window.session.world.now>=9)
            window.base.messenger.send('w-up')
            self.assertFalse(window.target_keys)
            moved=list(window.session.world.blocks[0]['xy_m'])
            self.assertGreater(moved[0]-start[0],.4)
            self.assertAlmostEqual(moved[1],start[1],places=5)
            until(lambda:window.session.world.now>=15)
            self.assertEqual(window.session.world.blocks[0]['xy_m'],moved)
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
            # 实际观察相机投影→窗口坐标→右键事件→台面求交，检查71%视口换算。
            destination=(.45,.05)
            local=window.base.cam.getRelativePoint(window.base.render,
                Point3(*destination,cfg['arena']['platform_height_m']))
            screen=Point2();self.assertTrue(window.base.camLens.project(local,screen))
            pointer=Point2((screen.x+1)*.71-1,screen.y)
            with patch.object(window,'scene_pointer',return_value=pointer):
                window.base.messenger.send('mouse3')
                window.base.messenger.send('mouse3-up')
            self.assertEqual(window.session.world.blocks[0]['xy_m'],moved)
            self.assertIsNotNone(window.session.world.target_motion.goal)
            window.scene.save(folder/'manual_mouse.png')
            until(lambda:window.session.world.now>=24)
            actual=window.session.world.blocks[0]['xy_m']
            self.assertLess(abs(actual[0]-destination[0])+abs(actual[1]-destination[1]),1e-4)
            window.base.messenger.send('arrow_down')
            until(lambda:window.session.world.now>=27)
            window.base.messenger.send('arrow_down-up')
            self.assertLess(window.session.world.blocks[0]['xy_m'][0],actual[0]-.15)
            until(lambda:window.session.world.now>=34)
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
            self.assertFalse(window.session.world.fell)
            self.assertTrue({'hold','follow','backoff'} <= {state for _,_,state in window.session.states})
            window.scene.orbit_yaw=-125
            window.base.taskMgr.step()
            window.scene.save(folder/'manual_window.png')
            position=list(window.session.world.blocks[0]['xy_m'])
            window.target_mode_buttons['auto']['command']()
            self.assertEqual(window.session.world.blocks[0]['xy_m'],position)
            self.assertTrue(window.session.world.target_motion.rejoining)
            window.target_mode_buttons['manual']['command']()
            window.base.messenger.send('d')
            self.assertTrue(window.target_keys)
            window.toggle()  # 全局暂停清除按键，继续后不沿用旧输入。
            self.assertFalse(window.target_keys)
            self.assertEqual(window.session.world.target_motion.direction,(0,0))
            window.toggle()
            window.base.messenger.send('w')
            fake=MagicMock()
            fake.__eq__.return_value=True
            fake.getProperties.return_value.getOpen.return_value=True
            fake.getProperties.return_value.getForeground.return_value=False
            window.window_event(fake)
            self.assertFalse(window.target_keys)
            self.assertEqual(window.session.world.target_motion.direction,(0,0))
            self.assertIsNone(window.session.world.target_motion.goal)
            window.base.messenger.send('d')
            self.assertFalse(window.target_keys)
            old=window.session
            window.reset()
            self.assertEqual(old.world.wheel_speeds(),(0,0))
            self.assertFalse(old.thread.is_alive())
            old.save(folder/'manual_window.json')
            self.assertEqual(window.session.world.target_motion.mode,'manual')
            self.assertIsNone(window.session.world.target_motion.goal)
        finally:
            window.close();window.scene.close()

    def test_follow_controls_rendered_pause_resume_and_close(self):
        from direct.gui import DirectGuiGlobals as DGG
        from simulation.config import load, ROOT
        from simulation.window import Window
        cfg,robot=load()
        args=SimpleNamespace(scenario='follow',vision='rendered',task=None,auto_start=False,
                             auto_close=False,summary=None,screenshot=None,randomize=None,seed=None)
        window=Window(cfg,robot,args)
        def until(predicate):
            deadline=time.monotonic()+35
            while not predicate():
                self.assertLess(time.monotonic(),deadline,'跟随窗口运行超时')
                self.assertFalse(window.session.finished.is_set(),list(window.session.messages))
                window.base.taskMgr.step();time.sleep(.002)
        try:
            self.assertFalse(window.session.world.randomized)
            self.assertEqual(window.target_button['state'],DGG.NORMAL)
            window.set_speed(4)
            window.start_button['command']()
            until(lambda:window.session.world.now>=10)
            window.target_button['command']()
            paused_at=window.session.world.now
            position=list(window.session.world.blocks[0]['xy_m'])
            self.assertEqual(window.target_button['text'],'继续目标')
            until(lambda:window.session.world.now>=paused_at+7)
            self.assertEqual(window.session.world.blocks[0]['xy_m'],position)
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
            self.assertEqual(window.session.hardware.state,'hold')
            folder=ROOT/'measurements'/'simulation'/'follow';folder.mkdir(parents=True,exist_ok=True)
            window.scene.save(folder/'window_hold.png')
            window.target_button['command']()
            self.assertEqual(window.target_button['text'],'暂停目标')
            until(lambda:window.session.world.now>=40)
            self.assertNotEqual(window.session.world.blocks[0]['xy_m'],position)
            self.assertTrue({'follow','hold','backoff'} <= {state for _,_,state in window.session.states})
            self.assertGreater(window.session.source.detected_frames,200)
            self.assertFalse(window.session.world.fell)
            window.base.taskMgr.step()
            self.assertIn('设定 0.50 m',window.telemetry['text'])
            window.scene.save(folder/'window_follow.png')
            old=window.session
            window.scenario_buttons['approach']['command']()
            self.assertFalse(old.thread.is_alive())
            self.assertEqual(old.result,130)
            self.assertEqual(old.world.wheel_speeds(),(0,0))
            old.save(folder/'window_follow.json')
            self.assertEqual(window.target_button['state'],DGG.DISABLED)
            window.scenario_buttons['follow']['command']()
            self.assertEqual(window.session.world.target_motion.elapsed,0)
            self.assertFalse(window.session.world.target_motion.paused)
        finally:
            window.close();window.scene.close()

    def test_angled_climb_controls_and_real_window(self):
        import logging
        from simulation.config import load, ROOT
        from simulation.window import Window
        logger=logging.getLogger('fightcar');level=logger.level;logger.setLevel(logging.INFO)
        cfg,robot=load()
        args=SimpleNamespace(scenario='climb-angled',vision='ideal',task=None,auto_start=False,
            auto_close=False,summary=None,screenshot=None,randomize=None,seed=None,climb_angle=45)
        window=Window(cfg,robot,args)
        def finish():
            deadline=time.monotonic()+30
            while not window.session.finished.is_set():
                self.assertLess(time.monotonic(),deadline,'斜角窗口运行超时')
                window.base.taskMgr.step();time.sleep(.002)
            window.base.taskMgr.step()
            self.assertEqual(window.session.result,0,list(window.session.messages))
            self.assertTrue(window.session.world.all_wheels_on())
            self.assertFalse(window.session.world.fell)
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
        try:
            window.set_speed(4)
            folder=ROOT/'measurements'/'simulation'/'climb_angles';folder.mkdir(parents=True,exist_ok=True)
            window.base.taskMgr.step()
            window.scene.save(folder/'window_start.png')
            window.start_button['command']();finish()
            self.assertIn('fine_align',[state for _,_,state in window.session.states])
            window.scene.save(folder/'window_complete.png')
            window.session.save(folder/'window_complete.json')
            old=window.session
            window.scenario_buttons['climb-rear-angled']['command']()
            self.assertFalse(old.thread.is_alive())
            window.angle_buttons[-30]['command']()
            self.assertEqual(window.session.cfg['scenarios']['climb-rear-angled']['start'][2],150)
            self.assertFalse(window.session.world.randomized)
            window.drive_slider['value']=200;window.drive_slider.commandFunc()
            window.start_button['command']();finish()
            window.session.save(folder/'window_rear.json')
        finally:
            window.close();window.scene.close();logger.setLevel(level)

    def test_pause_reset_switch_rendered_complete_and_close(self):
        from simulation.config import load, ROOT
        from simulation.window import Window
        cfg,robot=load()
        args=SimpleNamespace(scenario='mission',vision='ideal',task=None,auto_start=False,
                             auto_close=False,summary=None,screenshot=None,randomize=False,seed=None)
        window=Window(cfg,robot,args)
        def drive_until(predicate,timeout=30):
            deadline=time.monotonic()+timeout
            while not predicate():
                self.assertLess(time.monotonic(),deadline,'窗口运行超时')
                window.base.taskMgr.step()
                time.sleep(.002)
        try:
            window.drive_slider['value'] = 150
            window.drive_slider.commandFunc()
            self.assertEqual(window.session.hardware.drive_speed_percent,150)
            self.assertEqual(window.session.speed,1)
            window.start_button['command']()
            drive_until(lambda:max(abs(v) for v in window.session.world.wheel_speeds())>0)
            adjusted_at=window.session.world.now
            window.drive_slider['value'] = 200
            window.drive_slider.commandFunc()
            self.assertEqual(window.session.hardware.drive_speed_percent,200)
            self.assertEqual(window.drive_speed_label['text'],'小车速度 200%')
            drive_until(lambda:window.session.world.now>adjusted_at+.25)
            window.toggle()
            drive_until(lambda:window.session.paused)
            time.sleep(.08)
            before=window.session.world.now
            for _ in range(10):
                window.base.taskMgr.step();time.sleep(.01)
            self.assertEqual(window.session.world.now,before)
            previous=window.session
            window.scenario_buttons['push-angled']['command']()
            self.assertFalse(previous.thread.is_alive())
            self.assertEqual(window.session.world.now,0)
            self.assertEqual(window.session.world.blocks[0]['yaw_deg'],30)
            self.assertEqual(window.session.hardware.drive_speed_percent,200)
            window.vision_buttons['rendered']['command']()
            self.assertEqual(window.session.hardware.drive_speed_percent,200)
            window.set_speed(4)
            window.toggle()
            drive_until(lambda:window.session.finished.is_set())
            self.assertEqual(window.session.result,0)
            self.assertGreater(window.session.source.detected_frames,20)
            self.assertTrue(window.session.world.blocks[0]['dropped'])
            self.assertGreater(window.session.world.blocks[0]['rotation_travel_deg'],20)
            self.assertFalse(window.session.world.fell)
            window.base.taskMgr.step()
            folder=ROOT/'measurements'/'simulation';folder.mkdir(parents=True,exist_ok=True)
            window.scene.save(folder/'speed_window_verified.png')
            self.assertTrue((folder/'speed_window_verified.png').is_file())
            window.session.save(folder/'speed_window_verified.json')
            window.drive_reset_button['command']()
            self.assertEqual(window.session.hardware.drive_speed_percent,100)
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
            window.reset();window.toggle()
            drive_until(lambda:window.session.world.now>.5)
            window.close()
            self.assertFalse(window.session.thread.is_alive())
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
        finally:
            window.close();window.scene.close()

    def test_random_layout_controls_replay_and_rendered_run(self):
        from direct.gui import DirectGuiGlobals as DGG
        from simulation.config import load, ROOT
        from simulation.window import Window
        cfg,robot=load()
        args=SimpleNamespace(scenario='push',vision='rendered',task=None,auto_start=False,
                             auto_close=False,summary=None,screenshot=None,randomize=None,seed=1)
        window=Window(cfg,robot,args)
        def drive_until(predicate,timeout=30):
            deadline=time.monotonic()+timeout
            while not predicate():
                self.assertLess(time.monotonic(),deadline,'随机布局窗口运行超时')
                window.base.taskMgr.step()
                time.sleep(.002)
        try:
            self.assertTrue(window.random_layout)
            self.assertTrue(window.session.world.randomized)
            initial=window.session.world.initial_block_poses
            window.vision_buttons['ideal']['command']()
            self.assertEqual(window.session.world.initial_block_poses,initial)
            window.vision_buttons['rendered']['command']()
            self.assertEqual(window.session.world.initial_block_poses,initial)
            self.assertEqual(window.session.world.layout_seed,1)
            window.set_drive_speed(200);window.set_speed(4)
            window.toggle()
            drive_until(lambda:window.session.finished.is_set())
            self.assertEqual(window.session.result,0)
            self.assertGreater(window.session.source.detected_frames,20)
            self.assertFalse(window.session.world.fell)
            self.assertEqual(window.session.world.wheel_speeds(),(0,0))
            folder=ROOT/'measurements'/'simulation';folder.mkdir(parents=True,exist_ok=True)
            window.base.taskMgr.step()
            window.scene.save(folder/'random_window_verified.png')
            window.session.save(folder/'random_window_verified.json')
            with patch('simulation.layout.random.SystemRandom') as entropy:
                entropy.return_value.getrandbits.side_effect=range(100,120)
                finished=window.session
                window.toggle()  # 完成后再开始，自动生成新布局。
                self.assertFalse(finished.thread.is_alive())
                self.assertEqual(window.session.world.layout_seed,100)
                self.assertNotEqual(window.session.world.initial_block_poses,initial)
                same=window.session.world.initial_block_poses
                previous=window.session
                window.replay_button['command']()
                self.assertFalse(previous.thread.is_alive())
                self.assertEqual(window.session.world.layout_seed,100)
                self.assertEqual(window.session.world.initial_block_poses,same)
                drive_until(lambda:window.session.world.now>.4)
                window.toggle()
                self.assertTrue(window.session.paused)
                window.toggle()  # 继续不会重新摆放。
                self.assertEqual(window.session.world.initial_block_poses,same)
                previous=window.session
                window.new_layout_button['command']()
                self.assertFalse(previous.thread.is_alive())
                self.assertEqual(window.session.world.layout_seed,101)
                self.assertEqual(window.session.world.now,0)
                self.assertNotEqual(window.session.world.initial_block_poses,same)
                window.reset()
                self.assertEqual(window.session.world.layout_seed,102)
                window.layout_buttons[False]['command']()
                self.assertFalse(window.session.world.randomized)
                self.assertEqual([b['xy_m'] for b in window.session.world.blocks],
                                 [b['xy_m'] for b in cfg['blocks']])
                self.assertEqual(window.new_layout_button['state'],DGG.DISABLED)
                window.layout_buttons[True]['command']()
                self.assertTrue(window.session.world.randomized)
                window.scenario_buttons['edge']['command']()
                self.assertFalse(window.session.world.randomized)
                self.assertEqual(window.session.world.blocks[0]['xy_m'],[1.65,0.])
                self.assertEqual(window.layout_buttons[True]['state'],DGG.DISABLED)
                window.scenario_buttons['push']['command']()
                self.assertTrue(window.session.world.randomized)
                self.assertEqual(window.session.hardware.drive_speed_percent,200)
                self.assertIn(str(window.session.world.layout_seed),window.layout_label['text'])
                window.base.taskMgr.step()
                self.assertEqual(window.note['text'],'点击开始运行当前布局')
                window.scene.save(folder/'random_layout_preview.png')
                window.session.save(folder/'random_layout_preview.json')
        finally:
            window.close();window.scene.close()


if __name__ == '__main__':
    unittest.main()
