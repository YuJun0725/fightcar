"""用光电和灰度检测触边，急停后按触边侧的光电状态执行恢复。"""

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import signal
import time
from typing import Optional, Tuple

from fightcar.control.drive import drive_output
from fightcar.edge_stop import (
    MAX_SAMPLE_S, PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, clear_pending_keys,
    gray_inputs, interrupt, load, sample_pair, stop_and_drain,
)
from fightcar.models import WheelCommand
from fightcar.photo_confirmation import read_batch


FRONT_CHANNELS = (2, 1)  # 左前、右前，与后光电的左右顺序一致。
ON_PLATFORM = (0, 0)
EDGE_LEVEL = 1
FORWARD_GRAY_LIMITS = (817, 1553)  # ADC7、ADC8
BACKWARD_GRAY_LIMITS = (888, 986)
EDGE_POLL_S = 0.01
EMERGENCY_BRAKE_S = 0.15
DOUBLE_EDGE_RECOVERY_S = 0.30
SINGLE_EDGE_RECOVERY_S = 0.35
RECOVERY_TURN_S = 0.35
SEARCH_RECOVERY_TURN_S = 0.75
SEARCH_RECOVERY_TURN_SPEED = 450
MIN_SPEED = 450
DEFAULT_CONFIG = Path("config/edge_stop.json")


@dataclass(frozen=True)
class EdgeSample:
    """一帧原始读数。timestamp 用采集开始时的单调时钟，光电均按左、右排列。"""

    timestamp: float
    gray: Tuple[int, int]   # ADC7、ADC8，或配置指定的前后灰度通道
    front: Tuple[int, int]  # 默认 IO2、IO1
    rear: Tuple[int, int]   # 默认 IO6、IO4


def edge_side(sample):
    """按前后光电与灰度判据，返回触边的一端或两端。"""
    front_gray, rear_gray = sample.gray
    front_hit = (EDGE_LEVEL in sample.front and front_gray <= FORWARD_GRAY_LIMITS[0]
                 and rear_gray <= FORWARD_GRAY_LIMITS[1])
    rear_hit = (EDGE_LEVEL in sample.rear and front_gray <= BACKWARD_GRAY_LIMITS[0]
                and rear_gray <= BACKWARD_GRAY_LIMITS[1])
    if front_hit and rear_hit:
        return "both"
    if front_hit:
        return "front"
    if rear_hit:
        return "rear"
    return None


@dataclass(frozen=True)
class EdgeRecoveryStatus:
    phase: str
    side: Optional[str]
    reason: str

    @property
    def owns_drive(self):
        return self.phase != "monitoring"


@dataclass
class _TimedMotion:
    wheels: WheelCommand
    seconds: float
    action: str
    requested_at: float
    until: Optional[float] = None


class EdgeRecoveryController:
    """由同一主循环调用。先 update，再仅在 owns_drive 为假时发送普通轮速。

    apply 与 drive_output 的回调一致，返回两轮目标指令是否已发完。
    每轮传入新采样，采样失败时传 None。无传感器输入时也要继续调用以推进零速队列。
    stop 和 reset 可以在任意阶段调用，后续 update 会推进停车。
    每轮恢复结束后等待零速和新采样，再决定继续退让或保持停车，直到上层复位。
    """

    def __init__(self, cfg, apply, *, clock=time.monotonic, log=print, confirm_front=False):
        self._apply, self._clock, self._log = apply, clock, log
        self._speed = cfg["speed"]
        self._guard_backoff_s = cfg.get("guard_backoff_s", .20)
        self._guard_front = False
        self._confirm_front = confirm_front
        self._front_confirm_s = cfg.get("guard_front_confirm_ms", 30) / 1000.0
        self._adc_channels = cfg["front_adc"], cfg["rear_adc"]
        rear = cfg["rear_photo"]
        self._labels = (
            f"前光电 IO{FRONT_CHANNELS[0]}/IO{FRONT_CHANNELS[1]}",
            f"后光电 IO{rear['left_io']}/IO{rear['right_io']}",
        )
        self._phase = "monitoring"
        self._side = None
        self.last_edge_at: Optional[float] = None
        self._reason = ""
        self._last_sample = float("-inf")
        self._next_sample_after = float("-inf")
        self._motion = None
        self._hit_reason = ""
        self._brake_result = ""
        self._stopped_levels = ON_PLATFORM
        self._search_turn_pending = False

    @property
    def status(self):
        return EdgeRecoveryStatus(self._phase, self._side, self._reason)

    def stop(self):
        """取消动作并在本次调用提交零速，停车后保持锁存。"""
        self._search_turn_pending = False
        if self._phase == "stopping":
            self._after_stop = "stopped"
            self._reason = "已请求停止"
            self._advance_stop()
        elif self._phase != "stopped":
            self._begin_stop("stopped", "已请求停止")
        return self.status

    def reset(self):
        """取消动作，等零速发完和复位后的新帧，然后重新监测。"""
        self._search_turn_pending = False
        if self._phase == "stopping":
            self._after_stop = "waiting_for_sample"
            self._reason = ""
            self._advance_stop()
        elif self._phase in ("stopped", "waiting_for_sample"):
            self._wait_for_sample()
        else:
            self._begin_stop("waiting_for_sample", "")
        return self.status

    def update(self, sample, *, searching=False, guard_front=False):
        """每次输入最多推进一条底盘指令，命中触边时当轮即接管。"""
        self._guard_front = guard_front
        if self._phase == "stopping":
            self._advance_stop()
        elif self._phase != "stopped":
            try:
                self._update_sample(sample, searching=searching)
            except SensorReadError as error:
                self._begin_stop("stopped", str(error))
            except Exception:
                # 发送运动指令异常时尝试撤销目标，继续由上层处理异常。
                if self._phase != "stopping":
                    self._begin_stop("stopped", "触边保护执行失败")
                raise
        return self.status

    def _update_sample(self, sample, *, searching):
        now = self._clock()
        if sample is None:
            if self._phase == "waiting_for_sample":
                return
            raise SensorReadError("传感器数据不可用，停车")
        stamp = sample.timestamp
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            raise SensorReadError("传感器帧过期或时间戳无效，停车")
        if self._phase == "waiting_for_sample" and stamp <= self._next_sample_after:
            return
        if not 0 <= now - stamp <= MAX_SAMPLE_S:
            raise SensorReadError("传感器帧过期或时间戳无效，停车")
        if stamp <= self._next_sample_after:
            return
        if stamp <= self._last_sample:
            raise SensorReadError("传感器帧未更新，停车")
        for values, maximum in ((sample.gray, 65535), (sample.front, 1), (sample.rear, 1)):
            if len(values) != 2 or any(type(value) is not int or not 0 <= value <= maximum
                                       for value in values):
                raise SensorReadError("传感器数据无效，停车")
        self._last_sample = stamp

        if self._phase == "waiting_for_sample":
            self._phase = "monitoring"
        # 比赛任务及恢复转向共用前触边复核，守边短退仍只用于跟车和守边。
        # 后退制动期间继续立即检查后光电，不能被原有的前触边反复打断。
        if self._phase == "confirming_front" or (
                (self._confirm_front or self._guard_front)
                and self._phase in ("monitoring", "rechecking", "search_turning", "turn_pending", "turning")
                and edge_side(sample) == "front"):
            if not self._confirm_front_edge(sample):
                return
            if edge_side(sample) is not None:
                self._check_edge(sample, searching=searching, recovering=self._phase == "rechecking")
                return
        if self._phase == "monitoring":
            self._check_edge(sample, searching=searching)
        elif self._phase == "rechecking":
            self._check_edge(sample, searching=searching, recovering=True)
        elif self._phase == "checking":
            self._choose_recovery(sample)
        elif self._phase == "turn_pending":
            self._start_turn(sample)
        elif self._phase == "search_turning":
            self._check_edge(sample, searching=searching)
            if self._phase == "search_turning":
                self._advance_motion(sample)
        else:
            self._advance_motion(sample)

    def _confirm_front_edge(self, sample):
        """首帧只停车。零速发完后用新采样确认，短跳变不触发任务切换。"""
        stamp = sample.timestamp
        if self._phase != "confirming_front":
            self._before_confirm = self._phase
            self._phase = "confirming_front"
            self._reason = f"前光电{sample.front}停车复核，要求连续{self._front_confirm_s*1000:g} ms"
            self._confirm_since = [None, None]
            self._confirm_last = stamp
            self._zero_sent_at = None
            self._stop_deadline = self._clock() + STOP_TIMEOUT_S
            self._log(self._reason)

        # 左右独立；灰度条件中断、换侧、采样断档均不可累计。
        side = edge_side(sample)
        if stamp - self._confirm_last > 2.5 * EDGE_POLL_S:
            self._confirm_since = [None, None]
        self._confirm_last = stamp
        for i, level in enumerate(sample.front):
            if side != "front" or level != EDGE_LEVEL:
                self._confirm_since[i] = None
            elif self._confirm_since[i] is None:
                self._confirm_since[i] = stamp

        if self._zero_sent_at is None:
            if self._apply(STOP):
                self._zero_sent_at = self._clock()
            elif self._clock() >= self._stop_deadline:
                raise TimeoutError("前触边复核时停车指令超时")
            return False
        if stamp <= self._zero_sent_at:
            return False

        if side == "front":
            if sample.rear != ON_PLATFORM:
                return False
            channel = next((i for i, since in enumerate(self._confirm_since)
                            if since is not None and stamp - since + 1e-9 >= self._front_confirm_s), None)
            if channel is None:
                return False
            elapsed = stamp - self._confirm_since[channel]
            self._log(f"前触边确认 · IO{FRONT_CHANNELS[channel]}持续{elapsed*1000:.0f} ms")
        elif side is None:
            if sample.front != ON_PLATFORM or sample.rear != ON_PLATFORM:
                return False
            self._log("前触边未确认 · 光电已恢复，不后退，继续原任务")
            # 已经开始的旋转沿用原截止时间；尚未发完的旋转重新计算发送超时。
            if self._motion is not None and self._motion.until is None:
                self._motion.requested_at = self._clock()
        # 后端或两端触边交还原保护逻辑。只有确认后才更新触边历史。
        self._phase = self._before_confirm
        self._reason = ""
        return True

    def _check_edge(self, sample, *, searching, recovering=False):
        side = edge_side(sample)
        if recovering:
            if sample.front == sample.rear == ON_PLATFORM:
                if self._search_turn_pending:
                    speed = SEARCH_RECOVERY_TURN_SPEED
                    self._start_motion("search_turning", WheelCommand(-speed, speed),
                                       SEARCH_RECOVERY_TURN_S, "搜块触边恢复后逆时针旋转", sample)
                else:
                    self._phase = "stopped"
                return
            # 两端都亮时先保持零速，等到有方向可以安全退让。
            if sample.front != ON_PLATFORM and sample.rear != ON_PLATFORM:
                return
        if side is None:
            return

        self._search_turn_pending = self._search_turn_pending or searching
        self.last_edge_at = sample.timestamp
        self._side = side
        front_gray, rear_gray = sample.gray
        front_adc, rear_adc = self._adc_channels
        gray = f"ADC{front_adc}={front_gray} ADC{rear_adc}={rear_gray}"
        if side == "both":
            self._begin_stop("rechecking", f"前后光电同时触边 · {gray} · 停车")
            return

        front_hit = side == "front"
        levels = sample.front if front_hit else sample.rear
        self._hit_reason = f"{self._labels[0 if front_hit else 1]}={levels} 触边 · {gray}"
        if recovering:
            self._log(f"继续退让 · {self._hit_reason}")
        # 急停含离开触边端的 150 ms 制动和零速指令。零速发完后用下一帧选择恢复。
        self._start_motion("braking", self._retreat_wheels(), EMERGENCY_BRAKE_S,
                           f"急停{self._retreat_action()}", sample)

    def _retreat_wheels(self):
        speed = -self._speed if self._side == "front" else self._speed
        return WheelCommand(speed, speed)

    def _retreat_action(self):
        return "短退" if self._side == "front" else "短进"

    def _choose_recovery(self, sample):
        front_edge = self._side == "front"
        self._stopped_levels = sample.front if front_edge else sample.rear
        label = self._labels[0 if front_edge else 1]
        self._log(f"{self._hit_reason} · {self._brake_result} · 停车后{label}={self._stopped_levels}")
        if self._guard_front and front_edge:
            # 反向制动后再留出少量距离；后方光电异常由 _advance_motion 立即拦停。
            self._start_motion("guard_retreat", self._retreat_wheels(), self._guard_backoff_s,
                               "守边短退", sample)
            return
        if self._stopped_levels == ON_PLATFORM:
            self._phase = "rechecking"
            self._reason = f"{self._hit_reason} · 停车后触边解除"
            return

        both_edges = self._stopped_levels == (EDGE_LEVEL, EDGE_LEVEL)
        seconds = DOUBLE_EDGE_RECOVERY_S if both_edges else SINGLE_EDGE_RECOVERY_S
        self._start_motion("retreating", self._retreat_wheels(), seconds,
                           f"恢复{self._retreat_action()}", sample)

    def _start_turn(self, sample):
        left_edge = self._stopped_levels[0] == EDGE_LEVEL
        clockwise = left_edge if self._side == "rear" else not left_edge
        action = "顺时针旋转" if clockwise else "逆时针旋转"
        # 默认映射下逻辑左正、右负时顺时针旋转。
        speed = self._speed if clockwise else -self._speed
        self._start_motion("turning", WheelCommand(speed, -speed), RECOVERY_TURN_S, action, sample)

    def _start_motion(self, phase, wheels, seconds, action, sample):
        self._phase = phase
        self._reason = self._hit_reason
        self._motion = _TimedMotion(wheels, seconds, action, self._clock())
        self._advance_motion(sample)

    def _advance_motion(self, sample):
        motion = self._motion
        if motion.until is not None and self._clock() >= motion.until:
            self._finish_motion()
            return

        front_edge = self._side == "front"
        clear_levels = sample.rear if front_edge else sample.front
        if self._phase != "search_turning" and clear_levels != ON_PLATFORM:
            label = self._labels[1 if front_edge else 0]
            blocked = f"{motion.action}中止：{label}={clear_levels}"
            if self._phase == "braking":
                self._brake_result = blocked
                self._begin_stop("checking", self._hit_reason)
            else:
                self._begin_stop("rechecking", f"{self._hit_reason} · {blocked}")
            return

        ready = self._apply(motion.wheels, stop_before_reverse=self._phase != "braking")
        if motion.until is None:
            now = self._clock()
            if ready:
                motion.until = now + motion.seconds
                self._log(f"{motion.action} · 两轮指令已发完，持续 {motion.seconds * 1000:g} ms")
            elif now - motion.requested_at >= STOP_TIMEOUT_S:
                raise TimeoutError(f"{motion.action}指令未能在时限内发完")

    def _finish_motion(self):
        if self._phase == "braking":
            self._brake_result = "急停止车指令已发完"
            self._begin_stop("checking", self._hit_reason)
        elif self._phase == "guard_retreat":
            self._begin_stop("rechecking", "守边短退结束，不转向，复核前后光电")
        elif self._phase == "turning":
            reason = f"{self._hit_reason} · 恢复{self._retreat_action()}和{self._motion.action}完成"
            self._begin_stop("rechecking", reason)
        elif self._phase == "search_turning":
            self._search_turn_pending = False
            self._begin_stop("rechecking", "搜块触边恢复后旋转完成")
        elif self._stopped_levels == (EDGE_LEVEL, EDGE_LEVEL):
            reason = f"{self._hit_reason} · 双侧触边，恢复{self._retreat_action()}完成"
            self._begin_stop("rechecking", reason)
        else:
            self._begin_stop("turn_pending", self._hit_reason)

    def _begin_stop(self, next_phase, reason):
        self._phase = "stopping"
        self._reason = reason
        self._motion = None
        self._after_stop = next_phase
        self._stop_deadline = self._clock() + STOP_TIMEOUT_S
        self._advance_stop()

    def _advance_stop(self):
        if self._apply(STOP):
            # 停车后的判断和转向使用零速指令发完之后采集的新帧。
            self._next_sample_after = self._clock()
            if self._after_stop == "waiting_for_sample":
                self._wait_for_sample()
            else:
                self._phase = self._after_stop
        elif self._clock() >= self._stop_deadline:
            raise TimeoutError("停车指令未能在时限内发完")

    def _wait_for_sample(self):
        self._phase = "waiting_for_sample"
        self._side, self._reason = None, ""
        self._next_sample_after = self._clock()

    def _poll_delay(self, cycle):
        now = self._clock()
        interval = PERIOD_S if self._phase == "stopping" else EDGE_POLL_S
        deadline = cycle + interval
        if self._motion is not None and self._motion.until is not None:
            deadline = min(deadline, self._motion.until)
        return max(0.0, deadline - now)


def drive_until_stop(read_photos, apply, cfg, *, read_gray, backward=False,
                     clock=time.monotonic, sleep=time.sleep, log=print):
    speed = -cfg["speed"] if backward else cfg["speed"]
    wheels = WheelCommand(speed, speed)
    rear_config = cfg["rear_photo"]
    try:
        started = clock()
        threshold = cfg["arm_threshold"]
        while True:
            cycle = clock()
            front_gray, rear_gray = sample_pair(read_gray, clock, "灰度 ADC", 65535)
            if min(front_gray, rear_gray) < threshold:
                return f"无法起步 · 两路灰度均须达到 {threshold}，当前前 {front_gray}、后 {rear_gray}"
            if backward:
                rear_levels = read_photos()[1]
                if EDGE_LEVEL in rear_levels:
                    label = f"后光电 IO{rear_config['left_io']}/IO{rear_config['right_io']}"
                    return f"无法倒车起步 · {label}={rear_levels} 触边"
            if clock() - started >= cfg["arm_confirm_s"]:
                break
            sleep(max(0, EDGE_POLL_S - (clock() - cycle)))

        controller = EdgeRecoveryController(cfg, apply, clock=clock, log=log)
        log(f"开始{'倒车' if backward else '前进'} · 控制值 {abs(speed)}")
        while True:
            cycle = clock()
            front, rear = read_photos()
            gray = sample_pair(read_gray, clock, "灰度 ADC", 65535)
            status = controller.update(EdgeSample(cycle, gray, front, rear), searching=True)
            if status.phase == "stopped":
                return status.reason
            if not status.owns_drive:
                apply(wheels)
            sleep(controller._poll_delay(cycle))
    except SensorReadError as error:
        return str(error)
    finally:
        stop_and_drain(apply, clock, sleep)


def run_hardware(up, cfg, *, measure=False, backward=False):
    rear = cfg["rear_photo"]
    rear_channels = rear["left_io"], rear["right_io"]
    with gray_inputs(up, cfg) as read_gray:
        channels = FRONT_CHANNELS + rear_channels
        for channel in channels:
            status = up.ADC_IO_SetIOMode(channel, 0)
            if isinstance(status, int) and status < 0:
                raise OSError(f"设置 IO{channel} 输入失败")

        def read_photos():
            levels = read_batch(up, channels)
            return levels[:2], levels[2:]

        if measure:
            while True:
                front_gray, rear_gray = sample_pair(read_gray, time.monotonic, "灰度 ADC", 65535)
                front, back = read_photos()
                print(f"ADC{cfg['front_adc']}={front_gray} ADC{cfg['rear_adc']}={rear_gray}"
                      f" · IO{FRONT_CHANNELS[0]}/IO{FRONT_CHANNELS[1]}={front}"
                      f" · IO{rear_channels[0]}/IO{rear_channels[1]}={back}", flush=True)
                time.sleep(0.25)

        with drive_output(up, cfg) as apply:
            reset = ""
            while True:
                prompt = ("将车放在台面安全位置，停稳后按回车起步；输入 q 退出 > " if not reset else
                          "放回台面安全位置，输入 r 回车手动复位；输入 q 退出 > ")
                answer = input(prompt).strip().lower()
                if answer == "q":
                    return
                if answer != reset:
                    continue
                reason = drive_until_stop(read_photos, apply, cfg,
                                          read_gray=read_gray, backward=backward,
                                          log=lambda line: print(line, flush=True))
                clear_pending_keys()
                print(f"停车指令已发完 · {reason} · 已锁存", flush=True)
                reset = "r"


def simulate(cfg, *, backward=False):
    edge_at = time.monotonic() + cfg["arm_confirm_s"] + 0.4
    clear_at = edge_at + EMERGENCY_BRAKE_S + 0.10
    threshold = cfg["arm_threshold"]
    gray_limits = BACKWARD_GRAY_LIMITS if backward else FORWARD_GRAY_LIMITS

    def read_photos():
        if not edge_at <= time.monotonic() < clear_at:
            return ON_PLATFORM, ON_PLATFORM
        return (ON_PLATFORM, (1, 0)) if backward else ((1, 0), ON_PLATFORM)

    def read_gray():
        if time.monotonic() < edge_at:
            return threshold, threshold
        return gray_limits

    print("模拟输入")
    reason = drive_until_stop(read_photos, lambda *_args, **_kwargs: True, cfg,
                              read_gray=read_gray, backward=backward)
    print(f"停车指令已发完 · {reason} · 已锁存，等待人工复位")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help=f"默认 {DEFAULT_CONFIG}")
    parser.add_argument("--hardware", action="store_true", help="使用实车传感器和底盘")
    parser.add_argument("--speed", type=int, help=f"轮速控制值（{MIN_SPEED}～512），默认 {MIN_SPEED}")
    parser.add_argument("--reverse", action="store_true", help="倒车检测后方触边，急停后向前恢复")
    parser.add_argument("--measure", action="store_true", help="只读两路灰度和前后四路光电")
    args = parser.parse_args()
    if args.measure and not args.hardware:
        parser.error("--measure 需要 --hardware")
    if args.speed is not None and not MIN_SPEED <= args.speed <= 512:
        parser.error(f"--speed 须为 {MIN_SPEED}～512 的整数")
    try:
        speed_override = args.speed
        if args.config is None and speed_override is None:
            speed_override = MIN_SPEED
        cfg = load(args.config or DEFAULT_CONFIG, speed_override=speed_override, backward=True)
        if not args.measure and cfg["speed"] < MIN_SPEED:
            raise ValueError(f"运行控制值须为 {MIN_SPEED}～512 的整数")
        if args.config is None:
            # 和现有前后光电测试采用相同的方向映射。
            cfg["drive"]["reverse"] = False
        if args.hardware:
            from uptech import UpTech
            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            run_hardware(UpTech(), cfg, measure=args.measure, backward=args.reverse)
        else:
            simulate(cfg, backward=args.reverse)
        return 0
    except (KeyboardInterrupt, EOFError):
        print("已退出")
        return 130
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError) as error:
        print(f"触边检测与恢复结束 · {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
