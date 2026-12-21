"""监测台面状态，确认掉台后调用角位上台程序。"""

import argparse
from collections import deque
from contextlib import contextmanager
import json
from pathlib import Path
import signal
import subprocess
import sys
import time


HISTORY_S = 5.0
AVERAGE_S = 0.5
SAMPLE_INTERVAL_S = 0.1
# LOW_AVERAGE = 630  # 已停用的掉台均值阈值。
BURST_FRAMES = 5
REQUIRED_JUMPS = 2
MAX_CENTER_GAP_FRAMES = 15
EDGE_LOOKBACK_S = 0.75
REAR_PHOTO_CHANNELS = (4, 6)
SHOVEL_PHOTO_CHANNELS = (1, 2)


class PlatformState:
    def __init__(self, *, trace=None):
        self.trace = trace
        self.on_platform = True
        self.clear_history()

    def clear_history(self):
        self.samples = deque()
        self.recent_jumps = deque(maxlen=BURST_FRAMES)
        self.frame_number = 0
        self.burst7 = None
        self.burst8 = None
        # self.started_at = None  # 用于等待首个半秒均值窗口。
        self.previous_rear_photo = None
        self.previous_shovel_photo = None
        self.rear_changed_at = None
        self.shovel_changed_at = None
        self.gray_window_active = False
        self.drop_candidate_active = False
        self.drop_reason = None
        self.means = None

    def update(self, now, adc7, adc8, rear_photo=None, shovel_photo=None, *, last_edge_at=None):
        """记录一帧，只有从台上切到台下时返回 True。"""
        self.frame_number += 1
        # if self.started_at is None:
        #     self.started_at = now
        cutoff = now - HISTORY_S
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()
        gray_window = self.record_jump(now, adc7, adc8, cutoff)
        first_gray_window = gray_window and not self.gray_window_active
        self.gray_window_active = gray_window
        self.samples.append((now, adc7, adc8))

        recent = [(front, rear) for stamp, front, rear in self.samples if stamp >= now - AVERAGE_S]
        self.means = tuple(sum(channel) / len(recent) for channel in zip(*recent))
        reason = None
        if self.on_platform and gray_window:
            if first_gray_window and self.rear_changed_at is not None and self.rear_changed_at >= cutoff:
                reason = "灰度达标前，后光电发生跳变"
            elif first_gray_window and self.shovel_changed_at is not None and self.shovel_changed_at >= cutoff:
                reason = "灰度达标前，铲部光电发生跳变"
            elif self.gray_pair_matches(cutoff, MAX_CENTER_GAP_FRAMES):
                reason = "双路灰度达标窗口的中心相差不超过 15 帧"

        # 在原判据首次成立时检查先前触边。判据持续成立时，后到的触边不能补判。
        first_candidate = reason is not None and not self.drop_candidate_active
        self.drop_candidate_active = reason is not None
        edge_age = None if last_edge_at is None else now - last_edge_at
        recent_edge = edge_age is not None and 0 < edge_age <= EDGE_LOOKBACK_S
        detected = first_candidate and recent_edge
        if self.trace is not None:
            self.trace.event("drop_decision", sample_at_s=now, frame=self.frame_number,
                             gray_window=gray_window, first_gray_window=first_gray_window,
                             gray_jumps=tuple(self.recent_jumps), burst_adc7=self.burst7,
                             burst_adc8=self.burst8, gray_means=self.means,
                             rear_changed_at_s=self.rear_changed_at,
                             front_changed_at_s=self.shovel_changed_at, candidate_reason=reason,
                             first_candidate=first_candidate, last_edge_at_s=last_edge_at,
                             edge_age_ms=None if edge_age is None else edge_age * 1000,
                             recent_edge=recent_edge, detected=detected)
        if detected:
            self.drop_reason = f"{reason} · 此前 {EDGE_LOOKBACK_S * 1000:g} ms 内触边"
            self.on_platform = False
            return True

        # 光电变化只用于以后首次达标的灰度窗口，同一帧的变化不算先发生。
        if rear_photo is not None and self.previous_rear_photo not in (None, rear_photo):
            self.rear_changed_at = now
        if shovel_photo is not None and self.previous_shovel_photo not in (None, shovel_photo):
            self.shovel_changed_at = now
        self.previous_rear_photo = rear_photo
        self.previous_shovel_photo = shovel_photo
        return False

    def record_jump(self, now, adc7, adc8, cutoff):
        if not self.samples:
            self.recent_jumps.clear()
            return False

        _, previous7, previous8 = self.samples[-1]
        # 当前读数低于上一帧的一半才记为向下跳变。
        jump7 = adc7 * 2 < previous7
        jump8 = adc8 * 2 < previous8
        self.recent_jumps.append((now, jump7, jump8))
        start = self.recent_jumps[0][0]
        if len(self.recent_jumps) < BURST_FRAMES or start < cutoff:
            return False

        center = self.frame_number - BURST_FRAMES // 2
        qualified7 = sum(jump for _, jump, _ in self.recent_jumps) >= REQUIRED_JUMPS
        qualified8 = sum(jump for _, _, jump in self.recent_jumps) >= REQUIRED_JUMPS
        if qualified7:
            self.burst7 = (center, start)
        if qualified8:
            self.burst8 = (center, start)
        return qualified7 or qualified8

    def gray_pair_matches(self, cutoff, max_gap):
        if self.burst7 is None or self.burst8 is None:
            return False
        center7, start7 = self.burst7
        center8, start8 = self.burst8
        return min(start7, start8) >= cutoff and abs(center7 - center8) <= max_gap

    def finish_recovery(self, succeeded):
        if succeeded:
            self.on_platform = True
        self.clear_history()


@contextmanager
def sensor_input(up):
    status = up.ADC_IO_Open()
    if isinstance(status, int) and status < 0:
        raise OSError(f"打开 ADC/IO 失败 · 返回值 {status}")
    try:
        for channel in REAR_PHOTO_CHANNELS + SHOVEL_PHOTO_CHANNELS:
            status = up.ADC_IO_SetIOMode(channel, 0)
            if isinstance(status, int) and status < 0:
                raise OSError(f"设置 IO{channel} 输入失败 · 返回值 {status}")

        def read():
            adc = up.ADC_Get_All_Channel()
            adc7, adc8 = adc[7], adc[8]
            io = up.ADC_IO_GetAllInputLevel()
            rear_photo = tuple(io[channel] for channel in REAR_PHOTO_CHANNELS)
            shovel_photo = tuple(io[channel] for channel in SHOVEL_PHOTO_CHANNELS)
            if any(level not in (0, 1) for level in rear_photo + shovel_photo):
                raise ValueError(f"光电读数无效 · 后 IO4/6={rear_photo} 铲部 IO1/2={shovel_photo}")
            return adc7, adc8, rear_photo, shovel_photo

        yield read
    finally:
        up.ADC_IO_Close()


def monitor(up, recover):
    from fightcar.edge_detection_and_recovery import EdgeSample, edge_side

    machine = PlatformState()
    print("开始监测 · 初始台上 · 确认掉台后将自动调用角位上台 · Ctrl+C 退出", flush=True)
    while True:
        last_edge_at = None
        touching_edge = False
        with sensor_input(up) as read:
            while True:
                adc7, adc8, rear_photo, shovel_photo = read()
                now = time.monotonic()
                dropped = machine.update(now, adc7, adc8, rear_photo, shovel_photo,
                                         last_edge_at=last_edge_at)
                # 光电元组原顺序为右、左。独立监测只记录触边起点。
                edge_detected = edge_side(EdgeSample(now, (adc7, adc8), shovel_photo[::-1],
                                                    rear_photo[::-1])) is not None
                if edge_detected and not touching_edge:
                    last_edge_at = now
                touching_edge = edge_detected
                front_mean, rear_mean = machine.means
                state = "台上" if machine.on_platform else "台下"
                print(f"{time.strftime('%H:%M:%S')}  ADC7={adc7} ADC8={adc8}"
                      f"  IO4={rear_photo[0]} IO6={rear_photo[1]}  IO1={shovel_photo[0]} IO2={shovel_photo[1]}"
                      f"  近0.5秒均值={front_mean:.1f}/{rear_mean:.1f}  {state}", flush=True)
                if dropped:
                    break
                time.sleep(SAMPLE_INTERVAL_S)
        print(f"确认掉台 · 至少一路灰度 5 帧中有至少 2 帧跳变超过 50%"
              f" · {machine.drop_reason} · 开始角位上台",
              flush=True)
        try:
            result = recover()
        except subprocess.TimeoutExpired:
            machine.finish_recovery(False)
            print("角位上台超时 · 保持台下并继续监测", flush=True)
            continue
        machine.finish_recovery(result == 0)
        if machine.on_platform:
            print("角位上台完成且后光电检查通过 · 恢复台上", flush=True)
        else:
            print(f"角位上台未成功（退出码 {result}） · 保持台下并继续监测", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-dir", type=Path, default=Path("/home/bcsh/hsy/ceshi"),
                        help="包含 fightcar、config 和角位上台程序的小车部署目录")
    root = parser.parse_args().project_dir.resolve()
    try:
        sys.path.insert(0, str(root))
        from board.motor_control import stop
        from fightcar.edge_stop import interrupt
        from fightcar.match_run import load_config, run_process
        from uptech import UpTech

        match_config = root / "config/match_run.json"
        push_config = root / "config/push_test.json"
        config = load_config(match_config)
        entry_dir = (root / config["entry_dir"]).resolve()
        entry = entry_dir / "entry_for_match.py"
        for path in (entry, entry_dir / "corner_simple_copy.py", push_config):
            if not path.is_file():
                raise OSError(f"缺少角位上台所需文件 {path}")
        drive = json.loads((entry_dir / "config/align_test.json").read_text(encoding="utf-8-sig"))["drive"]
        ids = (drive["left_id"], drive["right_id"])
        up = UpTech()

        def stop_motors():
            up.CDS_Open()
            try:
                stop(up, ids)
            finally:
                up.CDS_Close()

        def recover():
            command = [sys.executable, "-u", str(entry), "--config", str(match_config),
                       "--push-config", str(push_config)]
            return run_process(command, entry_dir, config["entry_timeout_s"], stop_motors)

        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupt)
        monitor(up, recover)
    except KeyboardInterrupt:
        print("\n已停止监测", flush=True)
        return 130
    except (OSError, RuntimeError, ValueError, KeyError, ImportError) as error:
        print(f"台面监测结束 · {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
