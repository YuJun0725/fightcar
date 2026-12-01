"""后台相机采集/识别，仅保留最新位置；线程不访问电机。"""

import threading
import time
from fightcar.models import PositionFrame


class CameraPositions:
    def __init__(self, config):
        from .pipeline import VisionPipeline
        self.pipeline = VisionPipeline(config)
        self.config = config
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.frame = None
        self.error = None
        self.thread = None

    def start(self):
        self.thread = threading.Thread(target=self._work, daemon=True, name="camera-positions")
        self.thread.start()

    def latest(self):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            return self.frame

    def _work(self):
        from .apriltag import cv2
        capture = None
        try:
            cv2.setNumThreads(self.config["detector"]["opencv_threads"])
            cfg = self.config["camera"]
            capture = cv2.VideoCapture(cfg["source"])
            if not capture.isOpened():
                raise RuntimeError("无法打开摄像头")
            for prop, value in ((cv2.CAP_PROP_FRAME_WIDTH, cfg["width"]),
                                (cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"]),
                                (cv2.CAP_PROP_FPS, cfg["fps"]), (cv2.CAP_PROP_BUFFERSIZE, 1)):
                capture.set(prop, value)
            while not self.stopping.is_set():
                # 从read前计时，把读帧等待和识别耗时都计入数据年龄。
                timestamp = time.monotonic()
                ok, image = capture.read()
                if not ok or image is None:
                    raise RuntimeError("摄像头读取失败")
                result = self.pipeline.detect(image, timestamp_s=timestamp)
                with self.lock:
                    self.frame = PositionFrame(timestamp, tuple(result.positions))
        except Exception as error:
            with self.lock:
                self.error = str(error)
        finally:
            if capture is not None:
                capture.release()

    def close(self):
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                raise RuntimeError("摄像头调用未退出；电机已清理，请结束进程后再开相机")
