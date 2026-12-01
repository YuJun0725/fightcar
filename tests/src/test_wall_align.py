from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.wall_align_test import Observation, run_alignment, load_config, STOP
from fightcar.vision.wall_line import WallLine, detect_wall

ROOT=Path(__file__).resolve().parents[2]

class WallControlTests(unittest.TestCase):
    def setUp(self):
        self.cfg=load_config(ROOT/'config/wall_align_test.json')
        self.now=0.;self.angle=-10.;self.wheels=STOP;self.commands=[];self.frame=None
    def apply(self,w):
        self.commands.append((self.now,w));self.wheels=w;return True
    def sleep(self,dt):
        self.angle+=(self.wheels.left-self.wheels.right)*.03*dt
        self.now+=dt
    def read(self):
        sequence=int(self.now/.05)
        if self.frame is None or self.frame.sequence!=sequence:
            self.frame=Observation(sequence,sequence*.05,WallLine(self.angle,.9,(0,100,600,100),'ok'))
        return self.frame
    def run_case(self,read=None):
        result=run_alignment(self.cfg,read or self.read,self.apply,clock=lambda:self.now,sleep=self.sleep,log=lambda line:None)
        self.assertEqual(self.commands[-1][1],STOP)
        self.assertTrue(all(w.left+w.right==0 for _,w in self.commands))
        return result
    def test_both_angle_signs_converge_with_only_spin_and_stop(self):
        for angle in (-10.,10.):
            self.setUp();self.angle=angle
            ok,reason=self.run_case()
            self.assertTrue(ok,reason)
            self.assertLessEqual(abs(self.angle),self.cfg['control']['tolerance_deg'])
            first_turn=next(t for t,w in self.commands if w!=STOP)
            self.assertGreaterEqual(first_turn,self.cfg['control']['settle_s']+.10)
    def test_missing_line_never_spins(self):
        ok,reason=self.run_case(lambda:Observation(int(self.now*20),self.now,WallLine()))
        self.assertFalse(ok)
        self.assertTrue(all(w==STOP for _,w in self.commands))
    def test_wrong_turn_sign_is_detected_and_stops(self):
        self.cfg['control']['turn_sign']=1
        ok,reason=self.run_case()
        self.assertFalse(ok)
        self.assertIn('偏差增大',reason)
    def test_camera_error_during_motion_stops(self):
        def read():
            if self.now>.55:raise RuntimeError('camera disconnected')
            return self.read()
        with self.assertRaises(RuntimeError):self.run_case(read)
        self.assertEqual(self.commands[-1][1],STOP)
    def test_stale_frames_do_not_confirm_alignment(self):
        stale=Observation(1,0.,WallLine(0.,.9,(0,100,600,100),'ok'))
        ok,reason=self.run_case(lambda:stale)
        self.assertFalse(ok)
        self.assertTrue(all(w==STOP for _,w in self.commands))
    def test_measured_reference_angle(self):
        self.angle=4.;self.cfg['control']['target_angle_deg']=4.
        ok,reason=self.run_case()
        self.assertTrue(ok,reason)
        self.assertTrue(all(w==STOP for _,w in self.commands))

try:
    import cv2
    import numpy as np
except ImportError:cv2=None

@unittest.skipIf(cv2 is None,'optional OpenCV unavailable')
class WallDetectorTests(unittest.TestCase):
    def setUp(self):self.cfg=load_config(ROOT/'config/wall_align_test.json')['detector']
    def test_black_wall_top_with_slopes_and_distractors(self):
        import math
        for angle in (-12,0,12):
            image=np.full((480,640,3),210,np.uint8)
            cv2.line(image,(10,90),(620,140),(0,0,0),12)
            slope=math.tan(math.radians(angle))
            pts=np.array([[0,int(260-320*slope)],[639,int(260+319*slope)],[639,479],[0,479]])
            cv2.fillPoly(image,[pts],(30,30,30))
            result,_=detect_wall(image,self.cfg)
            self.assertIsNotNone(result.angle_deg)
            self.assertAlmostEqual(result.angle_deg,angle,delta=1)
    def test_uniform_and_vertical_objects_are_rejected(self):
        image=np.full((480,640,3),180,np.uint8)
        self.assertIsNone(detect_wall(image,self.cfg)[0].angle_deg)
        cv2.rectangle(image,(300,30),(330,450),(20,20,20),-1)
        self.assertIsNone(detect_wall(image,self.cfg)[0].angle_deg)

if __name__=='__main__':unittest.main()
