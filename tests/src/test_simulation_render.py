"""可选 GPU 离屏测试：真实渲染图像→原AprilTag检测→闭环停车。"""

import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
AVAILABLE = all(importlib.util.find_spec(name) is not None for name in ('panda3d','cv2','numpy'))


@unittest.skipUnless(AVAILABLE,'需要 .venv-sim 的可选3D依赖')
class RenderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from simulation.config import load
        from simulation.scene import Scene
        from simulation.session import Session
        cls.cfg,cls.robot=load()
        cls.cfg['random_layout']['enabled'] = False
        cls.session=Session(cls.cfg,cls.robot)
        cls.scene=Scene(cls.session.world)

    @classmethod
    def tearDownClass(cls):
        cls.scene.close()

    def test_rendered_apriltag_pipeline_completes_full_mission(self):
        from simulation.vision import VirtualPositions
        s=self.session
        self.scene.replace_world(s.world)
        s.source=VirtualPositions(s.world,self.scene.camera_image)
        self.assertEqual(s.run(),0)
        self.assertGreater(s.source.detected_frames,30)
        self.assertFalse(s.world.fell)
        positions={p.target_id:p for p in s.source.latest().positions}
        neutral=positions['block:neutral']
        truth=s.world.camera_position(s.world.blocks[0])
        self.assertLess(math.sqrt(sum((a-b)**2 for a,b in zip(neutral.position_m,truth))),.02)
        self.assertEqual(s.push_report['outcome'], 'edge_reached_unverified')
        # 精调改变出发姿态；完整流程验证阶段交接，掉落由独立推行用例验证。
        self.assertGreater(s.world.blocks[0]['pushed_distance_m'], .1)
        self.assertIn('fine_align', [state for _,phase,state in s.states if phase == 'climb'])
        self.assertIn('retreat', [state for _,phase,state in s.states if phase == 'push'])
        self.assertEqual(s.world.wheel_speeds(),(0,0))

    def test_rendered_oblique_tags_keep_the_same_center_during_direct_push(self):
        from simulation.session import Session
        from simulation.vision import VirtualPositions
        for angle in (30, 45, -30):
            with self.subTest(angle=angle):
                self.cfg['scenarios']['push-angled']['target_yaw_deg'] = angle
                s=Session(self.cfg,self.robot,'push-angled')
                self.scene.replace_world(s.world)
                s.source=VirtualPositions(s.world,self.scene.camera_image)
                original = s.source.latest
                errors, angles, stamps = [], [], set()
                def observed():
                    f=original()
                    if f.timestamp == s.world.now and f.timestamp not in stamps:
                        stamps.add(f.timestamp)
                        for p in f.positions:
                            if p.target_id == 'block:neutral':
                                truth=s.world.camera_position(s.world.blocks[0])
                                errors.append(math.sqrt(sum((a-b)**2 for a,b in zip(p.position_m,truth))))
                                angles.append(s.world.blocks[0]['yaw_deg'])
                    return f
                s.source.latest=observed
                self.assertEqual(s.run(),0)
                self.assertGreater(len(errors),100)
                self.assertLess(max(errors),.025)
                self.assertGreater(max(angles)-min(angles),20)  # 真实标签随推行持续转动。
                self.assertTrue(s.world.blocks[0]['dropped'])
                self.assertFalse(s.world.fell)
                self.assertEqual(s.world.wheel_speeds(),(0,0))
                self.assertEqual(s.push_report['target_id'],'block:neutral')
                self.assertEqual(s.push_report['outcome'],'edge_reached_unverified')

    def test_rendered_random_layout_feeds_same_pipeline_and_controller(self):
        from simulation.session import Session
        from simulation.vision import VirtualPositions
        s=Session(self.cfg,self.robot,'push',randomize=True,seed=1)
        self.scene.replace_world(s.world)
        s.source=VirtualPositions(s.world,self.scene.camera_image)
        self.assertEqual(s.run(),0)
        self.assertGreater(s.source.detected_frames,30)
        self.assertFalse(s.world.fell)
        self.assertEqual(s.world.wheel_speeds(),(0,0))
        self.assertEqual(s.push_report['target_id'],'block:neutral')
        self.assertEqual(s.summary()['layout']['seed'],1)


if __name__ == '__main__':
    unittest.main()
