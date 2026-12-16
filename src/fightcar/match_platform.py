"""台上任务与传感器保护并行，控制循环独占底盘。"""

from concurrent.futures import Future
from threading import Event, Lock, Thread
import time

from board.drop_detection_and_recovery import PlatformState, SAMPLE_INTERVAL_S
from fightcar.edge_detection_and_recovery import (
    EDGE_POLL_S, FRONT_CHANNELS, ON_PLATFORM, EdgeRecoveryController, EdgeSample,
)
from fightcar.edge_stop import MAX_SAMPLE_S, STOP, SensorReadError, sample_pair, stop_and_drain
from fightcar.models import WheelCommand
from fightcar.photo_confirmation import read_batch


PLATFORM_DROPPED = 75


class _RoundCancelled(Exception):
    pass


class _PlatformTask:
    """任务线程提交轮速并等控制循环返回，不持有任何硬件接口。"""

    def __init__(self, play, excluded):
        self._lock = Lock()
        self._cancelled = Event()
        self._pending = None
        self.result = Future()
        self.pushed = False
        self.target = None
        self.thread = Thread(target=self._run, args=(play, frozenset(excluded)), daemon=True)
        self.thread.start()

    def _run(self, play, excluded):
        try:
            self.result.set_result(play(self.apply, self.sleep, excluded=excluded,
                                        on_push=self._mark_push, on_target=self._set_target))
        except _RoundCancelled:
            self.result.set_result(None)
        except BaseException as error:
            self.result.set_exception(error)

    def _mark_push(self):
        self.pushed = True

    def _set_target(self, selector):
        self.target = selector

    def apply(self, wheels):
        with self._lock:
            if self._cancelled.is_set():
                if wheels == STOP:
                    # 控制循环负责实际停车，任务的清理不能覆盖保护指令。
                    return True
                raise _RoundCancelled
            result = Future()
            self._pending = wheels, result
        return result.result()

    def sleep(self, seconds):
        if self._cancelled.wait(seconds):
            raise _RoundCancelled

    @property
    def cancelled(self):
        return self._cancelled.is_set()

    def dispatch(self, apply):
        with self._lock:
            pending, self._pending = self._pending, None
        if pending is not None:
            wheels, result = pending
            try:
                result.set_result(apply(wheels))
            except BaseException as error:
                result.set_exception(error)
                raise

    def cancel(self):
        with self._lock:
            self._cancelled.set()
            if self._pending is not None:
                wheels, result = self._pending
                self._pending = None
                if wheels == STOP:
                    result.set_result(True)
                else:
                    result.set_exception(_RoundCancelled())


def run_platform(up, config, apply, play_round, *, limit=0, clock=time.monotonic,
                 sleep=time.sleep, log=print):
    """持续采样；返回 None 表示已经掉台，交给赛程入口重新登台。"""
    rear = config["rear_photo"]
    channels = FRONT_CHANNELS + (rear["left_io"], rear["right_io"])
    front_adc, rear_adc = config["front_adc"], config["rear_adc"]

    def read_gray():
        values = up.ADC_Get_All_Channel()
        return values[front_adc], values[rear_adc]

    def apply_protection(wheels, **options):
        # 触边动作沿用独立测试的车身方向，比赛任务保留自己的底盘映射。
        if config["drive"]["reverse"]:
            wheels = WheelCommand(-wheels.left, -wheels.right)
        return apply(wheels, **options)

    drop = PlatformState()
    edge = EdgeRecoveryController(config, apply_protection, clock=clock, log=log)
    next_drop_sample = clock()
    task = None
    interrupted_side = None
    finished, excluded = 0, set()
    logged_stop = False
    try:
        while True:
            cycle = clock()
            gray = sample_pair(read_gray, clock, "灰度 ADC", 65535)
            photos = read_batch(up, channels)
            sampled_at = clock()
            if sampled_at - cycle > MAX_SAMPLE_S:
                raise SensorReadError("赛场传感器采样超时，停车")
            sample = EdgeSample(cycle, gray, photos[:2], photos[2:])

            # 掉台窗口保持原来的约 100 ms 采样节奏，触边则每轮检查。
            if sampled_at >= next_drop_sample:
                if drop.update(sampled_at, *gray, sample.rear, sample.front):
                    edge.stop()
                    return None, f"确认掉台 · {drop.drop_reason}"
                next_drop_sample = sampled_at + SAMPLE_INTERVAL_S

            status = edge.update(sample)
            if status.owns_drive:
                if task is not None and not task.cancelled:
                    interrupted_side = status.side
                    task.cancel()
                    log(f"触边保护接管 · {status.reason}")
                if status.phase == "stopped":
                    if not logged_stop:
                        log(f"触边保护停车 · {status.reason}")
                        logged_stop = True
                    if sample.front == sample.rear == ON_PLATFORM and (task is None or task.result.done()):
                        if task is not None:
                            task.result.result()
                            if interrupted_side == "front" and task.pushed:
                                finished += 1
                                target = task.target.locked_id if task.target is not None else None
                                if target:
                                    excluded.add(target)
                                log(f"完成第{finished}轮触边处理（方块掉落未确认）")
                                if limit and finished >= limit:
                                    return True, f"已完成{finished}轮触边处理"
                            task = None
                        interrupted_side, logged_stop = None, False
                        edge.reset()
            elif task is None:
                log(f"开始第{finished + 1}轮：重新选择并锁定方块")
                task = _PlatformTask(play_round, excluded)
            elif task.result.done():
                completed, reason, _ = task.result.result()
                return completed, reason
            else:
                task.dispatch(apply)
            sleep(max(0.0, EDGE_POLL_S - (clock() - cycle)))
    finally:
        if task is not None:
            task.cancel()
        try:
            stop_and_drain(apply, clock, sleep)
        finally:
            if task is not None:
                task.thread.join(0.5)
