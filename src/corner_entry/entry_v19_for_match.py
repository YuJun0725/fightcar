"""比赛登台入口，运行 v19 并在停车后复核后光电。"""
import argparse
from dataclasses import asdict
from functools import partial
from http.client import HTTPException
import json
import math
from pathlib import Path
import signal
import sys
import time
from urllib.error import HTTPError
from urllib.request import urlopen


class MatchCameraCapture:
    """从本机比赛预览取原始画面，复用其采集时间戳。"""

    def __init__(self, _cv2, camera, stopping, *, on_failure, port):
        width, height = (camera["calibration"]["image_size"] if camera.get("calibration")
                         else (camera["width"], camera["height"]))
        self.shape = height, width, 3
        self.stopping = stopping
        self.on_failure = on_failure
        self.url = f"http://127.0.0.1:{port}/api/camera-frame"
        self.sequence = 0
        self.source_sequence = 0

    def start(self):
        return self

    def wait_latest(self, _after, timeout=.10):
        import numpy as np
        from fightcar.vision.capture import CameraUnavailable, CapturedFrame

        deadline = time.monotonic() + timeout
        while not self.stopping.is_set():
            try:
                with urlopen(f"{self.url}?after={self.source_sequence}", timeout=timeout) as response:
                    if response.status == 200:
                        size = (int(response.headers["X-Frame-Height"]),
                                int(response.headers["X-Frame-Width"]), 3)
                        if size != self.shape:
                            raise ValueError(f"比赛相机画面尺寸 {size[1]}×{size[0]} 与 v19 标定不符")
                        sequence = int(response.headers["X-Frame-Sequence"])
                        stamp = float(response.headers["X-Frame-Timestamp"])
                        if sequence <= 0 or not math.isfinite(stamp) or stamp > time.monotonic():
                            raise ValueError("帧号或采集时间无效")
                        frame_size = size[0] * size[1] * size[2]
                        image = np.frombuffer(response.read(frame_size), dtype=np.uint8).reshape(size)
                        self.source_sequence = sequence
                        self.sequence += 1
                        return CapturedFrame(self.sequence, stamp, image, None)
            except (OSError, HTTPException, ValueError, TypeError, KeyError) as error:
                if isinstance(error, HTTPError) and error.code == 404:
                    failure = RuntimeError("比赛视觉服务缺少 /api/camera-frame，请更新并重启 web_preview")
                elif isinstance(error, (ValueError, TypeError, KeyError)):
                    failure = RuntimeError(f"比赛相机帧无效：{error}")
                else:
                    failure = CameraUnavailable(f"比赛相机取帧失败：{error}")
                self.on_failure(failure)
                raise failure from error
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            self.stopping.wait(min(.02, remaining))
        return None

    def commit(self, publish):
        if self.stopping.is_set():
            return False
        publish()
        return True

    def close(self):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--push-config", type=Path, required=True)
    parser.add_argument("--v19-dir", type=Path, required=True)
    parser.add_argument("--vision-port", type=int, required=True)
    parser.add_argument("--full-route", action="store_true", help="视觉找正后靠墙并倒车上台")
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding="utf-8-sig"))
    rear = json.loads(args.push_config.read_text(encoding="utf-8-sig"))["rear_platform"]

    scripts = Path(__file__).resolve().parent
    source_root = scripts.parent
    v19 = args.v19_dir.resolve()
    if not (v19 / "corner_simple_adc3.py").is_file():
        raise RuntimeError(f"缺少 v19 登台包：{v19}")
    sys.path.insert(0, str(v19))
    import corner_simple_adc3 as entry

    # 上台包提供登台算法，后光电检查沿用比赛工程。
    entry.fightcar.__path__.append(str(source_root / "fightcar"))
    from fightcar.platform_state import wait_state
    from fightcar.match_log import MatchLog, TracedUpTech, trace_wheels
    from uptech import UpTech

    climb_seconds = config.get("entry", {}).get("climb_seconds")
    entry_args = [] if climb_seconds is None else ["--climb-seconds", str(climb_seconds)]
    options = entry.parse_args(entry_args)
    cfg, alignment, ascent = entry.load_entry_config()
    capture_factory = partial(MatchCameraCapture, port=args.vision_port)

    for signum in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, entry.align.interrupt)
    up = UpTech()
    trace = MatchLog.inherited()
    if trace is not None:
        trace.event("entry_config", options=vars(options), route=cfg, alignment=alignment, ascent=ascent,
                    wall_climb_only=not args.full_route)
        up = TracedUpTech(up, trace)
    with entry.align.sensor_inputs(up, alignment):
        with entry.camera_panel(v19.parent, None, options.camera, options.target_angle_deg,
                                capture_factory=capture_factory) as (panel, visual, control):
            if args.full_route:
                panel.log("掉台重登 · v19 视觉找正、抵墙、倒车上台")
            else:
                panel.log("首次登台 · v19 抵墙后倒车上台")
            read = entry.corner.range_reader(up, cfg, alignment, ascent)
            with entry.align.drive_output(up, alignment) as apply:
                if trace is not None:
                    apply = trace_wheels(apply, trace)
                    camera_view = visual

                    def visual(after=0.):
                        sight = camera_view(after)
                        trace.event("entry_view", **asdict(sight))
                        return sight

                entry.run(options, cfg, alignment, ascent, read, apply, panel, visual, control,
                          wall_climb_only=not args.full_route)

        left, right = rear["left_io"], rear["right_io"]
        for channel in (left, right):
            status = up.ADC_IO_SetIOMode(channel, 0)
            if isinstance(status, int) and status < 0:
                raise OSError(f"设置后光电 IO{channel} 输入失败")

        def read_rear():
            values = up.ADC_IO_GetAllInputLevel()
            return values[left], values[right]

        after = wait_state(read_rear, on_level=rear["on_level"], confirm_s=config["confirm_s"],
                           timeout_s=config["state_timeout_s"])
        if trace is not None:
            trace.event("support_decision", state=after)
        print(f"定时登台并停车后，后光电状态：{after}", flush=True)
        if after != "on":
            raise RuntimeError("登台后未稳定检测到后方支撑面，不进入推块")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError, KeyError, ImportError) as error:
        print(f"组合登台停止：{error}", flush=True)
        raise SystemExit(1)
