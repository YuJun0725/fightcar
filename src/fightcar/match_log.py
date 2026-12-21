"""比赛主进程与其子进程共用的 JSON Lines 日志。"""

from contextlib import contextmanager
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import time


def latest_match_log():
    source_root = Path(__file__).resolve().parents[1]
    root = source_root if (source_root / "config").is_dir() else source_root.parent
    return root / "measurements/match/latest.log"


class MatchLog:
    def __init__(self, fd, stage):
        self.fd, self.stage = fd, stage
        self.failed = False

    def event(self, event, **fields):
        if self.failed:
            return
        record = dict(time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                      monotonic_s=time.monotonic(), stage=self.stage, pid=os.getpid(), event=event,
                      **fields)
        line = json.dumps(record, ensure_ascii=False, separators=(",", ":"), default=repr) + "\n"
        try:
            # 父子进程共用 O_APPEND 文件描述符，每条记录通过一次 write 追加。
            os.write(self.fd, line.encode("utf-8"))
        except OSError as error:
            self.failed = True
            print(f"比赛日志写入失败 · {error}", file=sys.stderr, flush=True)

    @classmethod
    @contextmanager
    def open(cls, path, *, stage="match"):
        path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
        try:
            if os.name == "posix":
                import fcntl
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise RuntimeError("已有比赛程序正在写入此日志") from error
            os.ftruncate(fd, 0)
            yield cls(fd, stage)
        finally:
            os.close(fd)

    @classmethod
    def inherited(cls):
        fd = os.environ.get("FIGHTCAR_MATCH_LOG_FD")
        if fd is None:
            return None
        return cls(int(fd), os.environ["FIGHTCAR_MATCH_LOG_STAGE"])


class TracedUpTech:
    """记录原有硬件调用及返回值，避免为日志增加传感器读取。"""

    def __init__(self, up, trace):
        self.up, self.trace = up, trace

    def __getattr__(self, name):
        call = getattr(self.up, name)
        if not name.startswith(("ADC_", "CDS_")):
            return call

        def traced(*args):
            started = time.monotonic()
            try:
                result = call(*args)
            except Exception as error:
                self.trace.event("sdk_error", method=name, args=args, started_at=started,
                                 error=repr(error))
                raise
            self.trace.event("sdk", method=name, args=args, started_at=started,
                             duration_ms=(time.monotonic() - started) * 1000, result=result)
            return result

        return traced


def trace_wheels(apply, trace):
    """保留原底盘回调的换向参数与返回值。"""
    def request(wheels, **options):
        ready = apply(wheels, **options)
        trace.event("wheel_request", left=wheels.left, right=wheels.right,
                    ready=ready, stop_before_reverse=options.get("stop_before_reverse", True))
        return ready

    return request
