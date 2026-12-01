"""线程同步使用事件控制，不接摄像头。"""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.vision.capture import LatestFrameCapture,CameraUnavailable


class Frame:
    def __init__(self,value):self.value=value
    def copy(self):return Frame(self.value)


class CaptureTests(unittest.TestCase):
    def camera(self,device,stop,clock=None,failed=None):
        cv=NS(VideoCapture=lambda source:device,CAP_PROP_FRAME_WIDTH=1,CAP_PROP_FRAME_HEIGHT=2,
              CAP_PROP_FPS=3,CAP_PROP_BUFFERSIZE=4)
        cfg=dict(source=0,width=640,height=480,fps=15,calibration=None)
        options={} if clock is None else dict(clock=clock)
        return LatestFrameCapture(cv,cfg,stop,on_failure=failed,**options)

    def test_latest_slot_discards_old_frames_and_owns_image_copy(self):
        blocked=threading.Event();release=threading.Event();stop=threading.Event();threads=[]
        buffer=Frame(0)
        class Device:
            n=0
            def isOpened(self):threads.append(threading.get_ident());return True
            def set(self,*a):threads.append(threading.get_ident())
            def read(self):
                threads.append(threading.get_ident());self.n+=1
                if self.n==4:
                    blocked.set();release.wait(2)
                    return False,None
                buffer.value=self.n
                return True,buffer
            def release(self):threads.append(threading.get_ident())
        reader=self.camera(Device(),stop).start()
        try:
            self.assertTrue(blocked.wait(1))
            packet=reader.wait_latest(0)
            self.assertEqual(packet.sequence,3)
            self.assertEqual(packet.image.value,3)
            buffer.value=99
            self.assertEqual(packet.image.value,3)
            self.assertIsNone(reader.wait_latest(3,timeout=.01))
        finally:
            stop.set();release.set();reader.close()
        self.assertEqual(len(set(threads)),1)
        self.assertNotEqual(threads[0],threading.get_ident())

    def test_timestamp_precedes_read_wait(self):
        now=[10.];release=threading.Event();stop=threading.Event()
        class Device:
            n=0
            def isOpened(self):return True
            def set(self,*a):pass
            def read(self):
                self.n+=1
                if self.n>1:release.wait(2);return False,None
                now[0]=10.08;return True,Frame(1)
            def release(self):pass
        reader=self.camera(Device(),stop,clock=lambda:now[0]).start()
        try:self.assertEqual(reader.wait_latest(0,1).timestamp_s,10.)
        finally:stop.set();release.set();reader.close()

    def test_failure_clears_slot_and_prevents_late_publication(self):
        allow_failure=threading.Event();failed=threading.Event();stop=threading.Event()
        class Device:
            n=0
            def isOpened(self):return True
            def set(self,*a):pass
            def read(self):
                self.n+=1
                if self.n==1:return True,Frame(1)
                allow_failure.wait(2);return False,None
            def release(self):pass
        reader=self.camera(Device(),stop,failed=lambda error:failed.set()).start()
        try:
            reader.wait_latest(0,1)
            allow_failure.set();self.assertTrue(failed.wait(1))
            sent=[]
            with self.assertRaises(CameraUnavailable):reader.commit(lambda:sent.append('stale'))
            with self.assertRaises(CameraUnavailable):reader.wait_latest(0)
            self.assertEqual(sent,[]);self.assertIsNone(reader.latest)
        finally:stop.set();allow_failure.set();reader.close()

    def test_blocked_read_is_not_released_by_other_thread(self):
        entered=threading.Event();release=threading.Event();stop=threading.Event();released=[]
        class Device:
            def isOpened(self):return True
            def set(self,*a):pass
            def read(self):entered.set();release.wait(2);return False,None
            def release(self):released.append(threading.get_ident())
        reader=self.camera(Device(),stop).start()
        try:
            self.assertTrue(entered.wait(1))
            with self.assertRaises(RuntimeError):reader.close(timeout=.01)
            self.assertEqual(released,[])
        finally:release.set();reader.close()
        self.assertEqual(len(released),1)
        self.assertNotEqual(released[0],threading.get_ident())
