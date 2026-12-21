"""摄像头由单独线程独占；识别端仅取最新一帧，不排队积压。"""
from collections import deque
from dataclasses import dataclass
from pathlib import Path
import threading
import time


class CameraUnavailable(RuntimeError):
    pass


@dataclass(frozen=True)
class CapturedFrame:
    sequence: int
    timestamp_s: float
    image: object
    capture_fps: object


class LatestFrameCapture:
    def __init__(self, cv2, camera, stopping, *, on_failure=None, clock=time.monotonic):
        self.cv2, self.camera, self.stopping = cv2, camera, stopping
        self.on_failure, self.clock = on_failure, clock
        self.condition = threading.Condition()
        self.closing = threading.Event()
        self.latest = None
        self.error = None
        self.thread = threading.Thread(target=self._capture, daemon=True, name='camera-capture')

    def start(self):
        self.thread.start()
        return self

    def _fail(self, error):
        with self.condition:
            self.error, self.latest = error, None
            self.condition.notify_all()
        if self.on_failure is not None:
            self.on_failure(error)

    def _capture(self):
        capture = None
        cv2, camera = self.cv2, self.camera
        source = camera['source']
        live = isinstance(source, int) or (isinstance(source, str) and source.startswith('/dev/'))
        try:
            if isinstance(source, str) and source.startswith('/dev/') and not Path(source).exists():
                raise CameraUnavailable(f'相机设备未连接：{source}')
            capture = cv2.VideoCapture(source)
            if not capture.isOpened():
                raise CameraUnavailable(f'无法打开相机 {source}')
            width, height = (camera['calibration']['image_size'] if camera['calibration'] else
                             (camera['width'], camera['height']))
            for prop, value in ((cv2.CAP_PROP_FRAME_WIDTH, width), (cv2.CAP_PROP_FRAME_HEIGHT, height),
                                (cv2.CAP_PROP_FPS, camera['fps']), (cv2.CAP_PROP_BUFFERSIZE, 1)):
                capture.set(prop, value)
            times = deque(maxlen=24)
            sequence = 0
            while not self.stopping.is_set() and not self.closing.is_set():
                stamp = self.clock()  # 包含取帧等待；不能在识别结束时重新生成时间戳。
                ok, frame = capture.read()
                if self.stopping.is_set() or self.closing.is_set():
                    break
                if not ok or frame is None:
                    raise CameraUnavailable('相机读帧失败')
                frame = frame.copy()  # 切断驱动可能复用的缓冲区，之后不再修改此图像。
                sequence += 1
                times.append(stamp)
                fps = (len(times)-1)/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else None
                with self.condition:
                    self.latest = CapturedFrame(sequence, stamp, frame, fps)
                    self.condition.notify_all()
                if not live:
                    self.closing.wait(1/camera['fps'])
        except Exception as error:
            self._fail(error if isinstance(error, CameraUnavailable) else CameraUnavailable(str(error)))
        finally:
            if capture is not None:
                try:
                    capture.release()
                except Exception as error:
                    self._fail(RuntimeError(f'相机释放失败，停止重连：{error}'))

    def wait_latest(self, after, timeout=.1):
        with self.condition:
            self.condition.wait_for(
                lambda: self.error is not None or self.stopping.is_set() or self.closing.is_set()
                or (self.latest is not None and self.latest.sequence > after), timeout)
            if self.error is not None:
                raise self.error
            if self.stopping.is_set() or self.closing.is_set():
                return None
            return self.latest if self.latest is not None and self.latest.sequence > after else None

    def commit(self, publish):
        # 失败与发布互斥：断流后不能让仍在计算的旧帧覆盖故障状态。
        with self.condition:
            if self.error is not None:
                raise self.error
            if self.stopping.is_set() or self.closing.is_set():
                return False
            publish()
            return True

    def close(self, timeout=2.):
        self.closing.set()
        with self.condition:
            self.condition.notify_all()
        self.thread.join(timeout)
        if self.thread.is_alive():
            raise RuntimeError('相机采集调用未退出；停止重连，请结束进程后再打开相机')
        if self.error is not None and not isinstance(self.error, CameraUnavailable):
            raise self.error
