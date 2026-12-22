"""比赛推块任务。每次 tick 推进一步，触边恢复期间由位置状态机独占底盘。"""

from enum import Enum
from dataclasses import asdict

from fightcar import approach_test as approach
from fightcar.edge_stop import STOP, STOP_TIMEOUT_S
from fightcar.models import WheelCommand


CENTERED_ANGLE_DEG = 5.0
CAR_SPEED_SCALE = 1.5
CAR_STEER_STEP = round(approach.STEER_STEP * CAR_SPEED_SCALE)


class PushPhase(Enum):
    SEARCH = "搜块"
    CONFIRM = "确认锁定"
    PATROL = "巡逻换位"
    APPROACH = "对准并靠近"
    PUSH = "直推"
    TRACK_CAR = "跟踪敌方小车"


class PushTask:
    def __init__(self, config, motion, reader, apply, clock, *, log=print, trace=None):
        self.config = config
        # 比赛停用 20 cm 内的 11° 近距对准，全程用普通靠近的角度判据。
        self.motion = dict(motion, require_align_at_stop=False, steer_in_steps=True)
        self.car_motion = dict(self.motion, forward_speed=round(motion["forward_speed"] * CAR_SPEED_SCALE),
                               yolo_bridge=False)
        self.reader = reader
        self.apply = reader.wrap_apply(apply, clock=clock)
        self.clock = clock
        self.log = log
        self.trace = trace
        self.max_age = motion.get("bridge_frame_age_s", approach.MAX_FRAME_AGE_S)
        self.step_search = approach.StepSearch(self.motion) if motion["search_mode"] == "step" else None
        self.reader.selector.enable_research()
        self.phase = None
        self.suspended_at = None
        self.restart((), "开始选块")

    @property
    def target_id(self):
        return self.reader.selector.locked_id

    def _set_phase(self, phase, now, reason):
        self.phase = phase
        self.entered_at = now
        self.log(f"推块步骤 · {phase.value} · {reason}")

    def _enter(self, phase, now, reason):
        self.move_requested_at = self.move_started_at = None
        self.stop_requested_at = self.stopped_at = None
        self.motion_phase = None
        self.settling = False
        self._set_phase(phase, now, reason)

    def restart(self, excluded, reason):
        self.reader.selector.restart(float("inf"), excluded)
        if self.step_search is not None:
            self.step_search.reset()
        self.suspended_at = None
        self.fresh_after = float("inf")
        self.last_seen = self.loss_deadline = self.vision_wait_started = None
        self.lost_move_requested_at = self.lost_move_started_at = None
        self.has_pushed = False
        self.search_elapsed = 0.0
        self.trial_started_at = self.search_at = self.clock()
        self.reader.target_observed = False
        self._enter(PushPhase.SEARCH, self.search_at, reason)

    def suspend(self, now):
        self.suspended_at = now
        self.reader.selector.require_fresh_frame(float("inf"))
        if self.phase is PushPhase.PATROL and self.move_started_at is not None:
            self.motion_remaining = max(0.0, self.motion_remaining - (now - self.move_started_at))

    def resume(self, now):
        paused_for = now - self.suspended_at
        self.entered_at += paused_for
        self.trial_started_at += paused_for
        self.suspended_at = None
        self.search_at = now
        self.fresh_after = now + approach.SETTLE_S
        self.vision_wait_started = now
        self.reader.selector.require_fresh_frame(self.fresh_after)
        self.move_requested_at = self.move_started_at = None
        self.stop_requested_at = self.stopped_at = None
        if self.lost_move_requested_at is not None:
            self.lost_move_requested_at += paused_for
        if self.lost_move_started_at is not None:
            self.lost_move_started_at += paused_for
        self.motion_phase = None
        self.settling = False
        if self.loss_deadline is not None:
            self.loss_deadline = now + self.motion["lost_timeout_s"]
        if self.step_search is not None:
            self.step_search.reset()
        self.log(f"推块步骤 · {self.phase.value} · 触边恢复完成，等待新画面")

    def tick(self, excluded):
        """返回 None 表示继续执行，返回 (False, 原因) 表示本次任务失败。"""
        now = self.clock()
        view = self.reader.view
        if self.trace is not None:
            age = None if view is None else now - view.timestamp
            self.trace.event("task_view", phase=self.phase.value, target_id=self.target_id,
                             view=None if view is None else asdict(view),
                             frame_age_ms=None if age is None else age * 1000,
                             fresh=age is not None and 0 <= age <= self.max_age,
                             waiting_after_stop=self.fresh_after is not None)
        if view is not None and not 0 <= now - view.timestamp <= self.max_age:
            view = None
        if self.fresh_after is not None:
            if not self._stop(now):
                return None
            if self.fresh_after == float("inf"):
                self.fresh_after = self.stopped_at + approach.SETTLE_S
                self.reader.selector.require_fresh_frame(self.fresh_after)
            if view is None or view.timestamp < self.fresh_after:
                if (self.vision_wait_started is not None
                        and now - self.vision_wait_started >= self.config["patrol_frame_wait_s"]):
                    return False, "触边恢复后等待新画面超时"
                if now - self.entered_at >= self.motion["timeout_s"]:
                    return False, "没有收到可测距的视觉帧，请检查相机预览"
                return None
            self.fresh_after = None
            self.vision_wait_started = None
            # 本轮已发停车。下一轮按新画面计算动作。
            return None

        if self.phase in (PushPhase.APPROACH, PushPhase.PUSH):
            return self._approach(view, now, excluded)
        if self.phase is not PushPhase.TRACK_CAR and view is not None and view.car_only_angle_deg is not None:
            self._enter(PushPhase.TRACK_CAR, now, f"画面中仅有车框 · 偏角 {view.car_only_angle_deg:+.1f}°"
                        f" · 前进基准 {self.car_motion['forward_speed']}")
            self.reader.target_observed = True
            self.settling = True
        if self.phase is PushPhase.TRACK_CAR:
            return self._track_car(view, now, excluded)
        if self.phase == PushPhase.PATROL:
            return self._patrol(view, now, excluded)
        return self._search(view, now)

    def _search(self, view, now):
        if view is not None and view.distance_m is not None:
            self._enter(PushPhase.APPROACH, now, f"锁定 {self.target_id}")
            # 连续转动搜索需要在首个靠近指令之前等停稳后的画面。
            self.settling = self.step_search is None
            self.last_seen = view.timestamp
            self.loss_deadline = view.timestamp + self.motion["lost_timeout_s"]
            return None
        elapsed = min(0.2, max(0.0, now - self.search_at))
        self.search_at = now
        if view is not None:
            self.search_elapsed += elapsed
            if self.search_elapsed >= self.config["patrol_search_s"]:
                self._enter(PushPhase.PATROL, now, "搜索未发现可锁定方块")
                self.motion_remaining = self.config["patrol_forward_s"]
                self.apply(STOP)
                return None
            phase = PushPhase.CONFIRM if view.seen else PushPhase.SEARCH
            if phase != self.phase:
                self._enter(phase, now, "等待方块实例确认" if view.seen else "候选消失")

        if now - self.trial_started_at >= self.motion["timeout_s"]:
            return False, "搜索超时，停车"
        action, wheels = approach.movement(view, None, self.motion)
        if self.step_search is not None:
            if action == "逆时针搜索":
                self.step_search.tick(wheels, view, self.apply, self.clock)
                return None
            self.step_search.reset()
        self.apply(wheels)
        return None

    def _patrol(self, view, now, excluded):
        if view is None:
            if self.vision_wait_started is None:
                self.vision_wait_started = now
                if self.move_started_at is not None:
                    self.motion_remaining = max(0.0, self.motion_remaining - (now - self.move_started_at))
                self.move_requested_at = self.move_started_at = None
                self.stop_requested_at = self.stopped_at = None
                self.log("巡逻暂停 · 等待新画面")
            if now - self.vision_wait_started >= self.config["patrol_frame_wait_s"]:
                return False, "巡逻等待新画面超时，保持停车"
            self._stop(now)
            return None
        if self.move_requested_at is None:
            if not self._stop(now):
                return None
            if view.timestamp < self.stopped_at + approach.SETTLE_S:
                if (self.vision_wait_started is not None
                        and now - self.vision_wait_started >= self.config["patrol_frame_wait_s"]):
                    return False, "巡逻等待停稳后新画面超时，保持停车"
                return None
        self.vision_wait_started = None
        if view.distance_m is not None or self._timed_motion(self.config["patrol_speed"], now):
            self.apply(STOP)
            self.restart(excluded, "巡逻发现目标或换位完成")
        return None

    def _track_car(self, view, now, excluded):
        if view is None or view.car_only_angle_deg is None:
            self.apply(STOP)
            reason = "画面失效" if view is None else "车框消失或画面出现其他目标"
            self.restart(excluded, f"{reason}，结束跟踪并重新搜块")
            return None

        action, wheels = approach.steer_toward(view.car_only_angle_deg, self.car_motion,
                                              approaching=self.motion_phase == approach.APPROACH_PHASE,
                                              steer_step=CAR_STEER_STEP)
        self._apply_motion(view, now, action, wheels)
        return None

    def _approach(self, view, now, excluded):
        if view is not None and view.distance_m is not None:
            if self.last_seen != view.timestamp:
                self.last_seen = view.timestamp
                self.loss_deadline = view.timestamp + self.motion["lost_timeout_s"]
                self.lost_move_requested_at = self.lost_move_started_at = None
            if self.phase is PushPhase.APPROACH:
                centered = abs(view.angle_deg) <= CENTERED_ANGLE_DEG
                limit_key = "match_push_centered_distance_m" if centered else "match_push_distance_m"
                distance_limit = self.config[limit_key]
                if view.distance_m <= distance_limit:
                    # 直推沿用靠近的动作与视觉锁定，只更新阶段供触边处理使用。
                    self._set_phase(PushPhase.PUSH, now, f"中心距离 {view.distance_m * 100:.2f} cm"
                                    f" · 偏角 {view.angle_deg:+.2f}° · 门槛 {distance_limit * 100:g} cm")
        elif now >= self.loss_deadline:
            self.apply(STOP)
            self.restart(excluded, "目标丢失超时")
            return None

        if now - self.trial_started_at >= self.motion["timeout_s"]:
            return False, "靠近超时，停车"
        approaching = self.motion_phase == approach.APPROACH_PHASE
        action, wheels = approach.movement(view, self.last_seen, self.motion,
                                           approaching=approaching, stop_at_distance=False)
        if (self.motion.get("yolo_bridge") and approaching and view is not None
                and view.distance_m is None and view.bridge_until is not None
                and view.bridge_tag_at == self.last_seen
                and now < min(view.bridge_until, self.last_seen + self.motion["bridge_hold_s"])
                and abs(view.angle_deg) <= self.motion["steer_realign_deg"]):
            action, wheels = approach.steer_forward(view.angle_deg, self.motion)
        elif (not self.motion.get("yolo_bridge") and self.config["lost_forward_s"] > 0
              and view is not None and view.distance_m is None and view.timestamp > self.last_seen
              and (self.lost_move_started_at is None
                   or now - self.lost_move_started_at < self.config["lost_forward_s"])):
            speed = self.motion["forward_speed"] * self.motion["forward_sign"]
            action, wheels = approach.LOST_ADVANCE_PHASE, WheelCommand(speed, speed)

        ready = self._apply_motion(view, now, action, wheels)
        if ready is None:
            return None
        if self.phase is PushPhase.PUSH and action == approach.APPROACH_PHASE and ready:
            self.has_pushed = True
        if action == approach.LOST_ADVANCE_PHASE:
            if self.lost_move_requested_at is None:
                self.lost_move_requested_at = now
            if self.lost_move_started_at is None and ready:
                self.lost_move_started_at = self.clock()
            elif self.lost_move_started_at is None and now - self.lost_move_requested_at >= STOP_TIMEOUT_S:
                raise TimeoutError("失视补前进指令未能发完")
        return None

    def _apply_motion(self, view, now, action, wheels):
        if self.motion_phase is not None and action != self.motion_phase:
            self.motion_phase = None
            self.stop_requested_at = self.stopped_at = None
            self.settling = True
        if self.settling:
            if self._stop(now) and view is not None and view.timestamp >= self.stopped_at + approach.SETTLE_S:
                self.settling = False
            return None
        if action != self.motion_phase and wheels != STOP:
            if self.phase is PushPhase.TRACK_CAR:
                self.log(f"跟车动作 · {'差速前进' if action == approach.APPROACH_PHASE else action}")
            else:
                self.log(f"靠近动作 · {action}")
        self.motion_phase = action if wheels != STOP else None
        return self.apply(wheels)

    def _stop(self, now):
        if self.stop_requested_at is None:
            self.stop_requested_at = now
        if self.apply(STOP):
            if self.stopped_at is None:
                self.stopped_at = self.clock()
            return True
        if self.clock() - self.stop_requested_at >= STOP_TIMEOUT_S:
            raise TimeoutError("停车指令未能在时限内发完")
        return False

    def _timed_motion(self, speed, now):
        if self.motion_remaining <= 0 or (self.move_started_at is not None
                                        and now - self.move_started_at >= self.motion_remaining):
            return True
        if self.move_requested_at is None:
            self.move_requested_at = now
        speed *= self.motion["forward_sign"]
        ready = self.apply(WheelCommand(speed, speed))
        if ready and self.move_started_at is None:
            self.move_started_at = self.clock()
        if self.move_started_at is None and self.clock() - self.move_requested_at >= STOP_TIMEOUT_S:
            raise TimeoutError(f"{self.phase.value}指令未能在时限内发完")
        return False
