"""实时运行比赛的位置状态机。保护和任务轮流获得底盘控制权。"""

from enum import Enum
import time

from board.drop_detection_and_recovery import EDGE_LOOKBACK_S, PlatformState, SAMPLE_INTERVAL_S
from fightcar.edge_detection_and_recovery import (
    BACKWARD_GRAY_LIMITS, EDGE_POLL_S, FORWARD_GRAY_LIMITS, FRONT_CHANNELS, ON_PLATFORM,
    EdgeRecoveryController, EdgeSample, edge_side,
)
from fightcar.edge_stop import MAX_SAMPLE_S, SensorReadError, sample_pair, stop_and_drain
from fightcar.match_push import PushPhase
from fightcar.models import WheelCommand
from fightcar.photo_confirmation import read_batch


PLATFORM_DROPPED = 75
POST_PUSH_CLOCKWISE = WheelCommand(500, -500)


class Position(Enum):
    ON_PLATFORM = "台上"
    EDGE = "触边"
    BELOW = "台下"


class PlatformPosition:
    def __init__(self, recovery, now, *, trace=None):
        self.state = Position.ON_PLATFORM
        self.recovery = recovery
        self.drop = PlatformState(trace=trace)
        self.next_drop_sample = now

    def update(self, sample, now, *, searching=False, guard_front=False):
        # 掉台检测独立计时，触边恢复期间也继续采样，并可打断恢复。
        if now >= self.next_drop_sample:
            self.next_drop_sample = now + SAMPLE_INTERVAL_S
            if self.drop.update(now, *sample.gray, sample.rear, sample.front,
                                last_edge_at=self.recovery.last_edge_at):
                self.state = Position.BELOW
                self.recovery.stop()
                return self.recovery.status

        status = self.recovery.update(sample, searching=searching, guard_front=guard_front)
        if status.owns_drive and status.phase != "confirming_front":
            self.state = Position.EDGE
            if status.phase == "stopped" and sample.front == sample.rear == ON_PLATFORM:
                self.recovery.reset()
                self.state = Position.ON_PLATFORM
        return status


def run_platform(up, config, apply, task, *, limit=0, clock=time.monotonic,
                 sleep=time.sleep, log=print, trace=None):
    """持续采样。返回 None 表示已掉台，交给赛程入口执行上台任务。"""
    rear = config["rear_photo"]
    channels = FRONT_CHANNELS + (rear["left_io"], rear["right_io"])
    front_adc, rear_adc = config["front_adc"], config["rear_adc"]
    if trace is not None:
        trace.event("protection_config", adc_channels=(front_adc, rear_adc), io_channels=channels,
                    front_gray_limits=FORWARD_GRAY_LIMITS, rear_gray_limits=BACKWARD_GRAY_LIMITS,
                    edge_poll_ms=EDGE_POLL_S * 1000, drop_poll_ms=SAMPLE_INTERVAL_S * 1000,
                    edge_lookback_ms=EDGE_LOOKBACK_S * 1000)

    def read_gray():
        values = up.ADC_Get_All_Channel()
        return values[front_adc], values[rear_adc]

    def protection_wheels(wheels):
        # 推块后转向也沿用触边恢复的顺逆时针映射。
        if config["drive"]["reverse"]:
            return WheelCommand(-wheels.left, -wheels.right)
        return wheels

    def apply_protection(wheels, **options):
        return apply(protection_wheels(wheels), **options)

    recovery = EdgeRecoveryController(config, apply_protection, clock=clock, log=log, confirm_front=True)
    position = PlatformPosition(recovery, clock(), trace=trace)
    interrupted_side = None
    finished, excluded = 0, set()
    try:
        while True:
            cycle = clock()
            gray = sample_pair(read_gray, clock, "灰度 ADC", 65535)
            photos = read_batch(up, channels)
            sampled_at = clock()
            if sampled_at - cycle > MAX_SAMPLE_S:
                raise SensorReadError("赛场传感器采样超时，停车")
            sample = EdgeSample(cycle, gray, photos[:2], photos[2:])

            previous = position.state
            drop_checked = sampled_at >= position.next_drop_sample
            guarding = task.phase in (PushPhase.TRACK_CAR, PushPhase.GUARD_EDGE)
            status = position.update(sample, sampled_at, searching=task.phase is PushPhase.SEARCH,
                                     guard_front=guarding)
            if trace is not None:
                trace.event("platform_sample", sample_started_at_s=cycle, sample_at_s=sampled_at,
                            adc=dict(zip((front_adc, rear_adc), gray)), io=dict(zip(channels, photos)),
                            position_before=previous.value, position=position.state.value,
                            phase=task.phase.value, target_id=task.target_id,
                            edge_match=edge_side(sample), edge_phase=status.phase,
                            edge_side=status.side, edge_reason=status.reason,
                            last_edge_at_s=position.recovery.last_edge_at,
                            drop_checked=drop_checked, drop_reason=position.drop.drop_reason)
            if position.state is Position.BELOW:
                log(f"位置 · {position.state.value} · {position.drop.drop_reason}")
                return None, f"确认掉台 · {position.drop.drop_reason}"

            if status.phase == "confirming_front":
                # 复核独占底盘，短跳变不切换任务、不计推块完成。
                pass
            elif position.state is Position.EDGE:
                if previous is Position.ON_PLATFORM:
                    interrupted_side = status.side
                    task.suspend(sampled_at)
                    log(f"位置 · 触边 · 暂停推块步骤「{task.phase.value}」 · {status.reason}")
                    if interrupted_side == "front" and task.phase is PushPhase.PUSH:
                        finished += 1
                        target_id = task.target_id
                        if target_id:
                            excluded.add(target_id)
                        target = f" · 排除方块 {target_id}" if target_id else ""
                        log(f"确认第{finished}轮推块完成 · 直推前沿触边{target}")
            elif previous is Position.EDGE:
                log("位置 · 台上 · 恢复结束")
                if guarding and interrupted_side == status.side == "front":
                    task.guard_edge(excluded, clock())
                elif guarding:
                    task.restart(excluded, "跟车或守边时后方或两端触边，恢复后重新搜块")
                elif interrupted_side == "front" and task.phase is PushPhase.PUSH:
                    task.start_post_push_turn(excluded, sampled_at, protection_wheels(POST_PUSH_CLOCKWISE))
                elif task.phase is PushPhase.POST_PUSH_TURN:
                    task.restart(excluded, "推块后转向触边，恢复后重新搜块")
                else:
                    task.resume(sampled_at)
            else:
                result = task.tick(excluded)
                if result is not None:
                    return result
            if limit and finished >= limit and task.phase is PushPhase.SEARCH:
                return True, f"已完成{finished}轮推块"
            sleep(max(0.0, EDGE_POLL_S - (clock() - cycle)))
    finally:
        stop_and_drain(apply, clock, sleep)
