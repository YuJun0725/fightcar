"""比赛推块任务。每次 tick 推进一步，触边恢复期间由位置状态机独占底盘。"""

from collections import deque
from enum import Enum
from dataclasses import asdict

from fightcar import approach_test as approach
from fightcar.edge_stop import STOP, STOP_TIMEOUT_S
from fightcar.models import WheelCommand


CENTERED_ANGLE_DEG = 5.0
POST_PUSH_TURN_S = 0.75
# 仅 TRACK_CAR 使用。方块仍使用 self.motion 中的原始参数。
CAR_SPEED_SCALE = 1.2
CAR_STEER_STEP = 6
CAR_ACQUIRE_DEG = 10.0
CAR_REALIGN_DEG = 18.0
CAR_SETTLE_S = 0.06
CAR_SLOW_PER_DEG = 8
GUARD_ACQUIRE_DEG = 8.0
GUARD_REALIGN_DEG = 15.0
CAR_TURN_SPEED = 350
CAR_TURN_PULSE_S = 0.10
PIVOT_STOP_LEAD_S = 0.08  # 两侧轮速先后置零，补偿一小段发送延迟
PIVOT_MAX_LEAD_S = 0.35
PIVOT_MAX_GAP_S = 0.30
PIVOT_MIN_RATE_DEG_S = 10.0


class PushPhase(Enum):
    SEARCH = "搜块"
    CONFIRM = "确认锁定"
    PATROL = "巡逻换位"
    APPROACH = "对准并靠近"
    PUSH = "直推"
    POST_PUSH_TURN = "推块后转向"
    TRACK_CAR = "跟踪敌方小车"
    GUARD_EDGE = "守边观察"


class PushTask:
    def __init__(self, config, motion, reader, apply, clock, *, log=print, trace=None, car_config=None):
        self.car_config = car_config
        self.config = config
        # 比赛停用 20 cm 内的 11° 近距对准，全程用普通靠近的角度判据。
        self.motion = dict(motion, require_align_at_stop=False, steer_in_steps=True)
        self.car_motion = dict(self.motion, forward_speed=round(motion["forward_speed"] * CAR_SPEED_SCALE),
                               turn_speed=CAR_TURN_SPEED, steer_acquire_deg=CAR_ACQUIRE_DEG,
                               steer_realign_deg=CAR_REALIGN_DEG, yolo_bridge=False)
        # 从守边恢复的整段跟车沿用原参数，避免临边扩大前进角度。
        self.guard_car_motion = dict(self.car_motion, steer_acquire_deg=GUARD_ACQUIRE_DEG,
                                     steer_realign_deg=GUARD_REALIGN_DEG)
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
        self.from_guard = self.phase is PushPhase.GUARD_EDGE and phase is PushPhase.TRACK_CAR
        self.move_requested_at = self.move_started_at = None
        self.stop_requested_at = self.stopped_at = None
        self.motion_phase = None
        self.settling = False
        self.forward_paused_for_vision = False
        if phase is PushPhase.TRACK_CAR and self.car_config:
            from fightcar.behaviors.approach_car import CarApproach
            self.tracker = CarApproach(self.car_config, push_through=True)
            self.car_wait_started = self.last_car_stamp = None
            self.car_phase = None
            self.pivot_history = deque(maxlen=3)
        self._set_phase(phase, now, reason)

    def restart(self, excluded, reason):
        self.reader.selector.restart(float("inf"), excluded)
        if self.step_search is not None:
            self.step_search.reset()
        self.suspended_at = None
        self.fresh_after = float("inf")
        self.last_seen = self.loss_deadline = self.vision_wait_started = None
        self.lost_move_requested_at = self.lost_move_started_at = None
        self.car_wait_started = self.last_car_stamp = None
        self.search_elapsed = 0.0
        self.trial_started_at = self.search_at = self.clock()
        self.reader.target_observed = False
        self._enter(PushPhase.SEARCH, self.search_at, reason)

    def start_post_push_turn(self, excluded, now, wheels):
        self.suspended_at = None
        self.reader.selector.restart(float("inf"), excluded)
        self.turn_wheels = wheels
        self.motion_remaining = POST_PUSH_TURN_S
        self._enter(PushPhase.POST_PUSH_TURN, now,
                    f"顺时针旋转 {POST_PUSH_TURN_S * 1000:g} ms · 控制值 {abs(wheels.left)}")

    def guard_edge(self, excluded, now):
        # 保护层已完成短退、停车和光电复核。丢弃触边前的缓存与计时。
        self.suspended_at = self.fresh_after = None
        self.car_wait_started = self.last_car_stamp = None
        self.reader.selector.restart(now, excluded)
        self.reader.target_observed = True
        self.guard_last_stamp = now
        self.guard_hits = 0
        self._enter(PushPhase.GUARD_EDGE, now,
                    f"动态守边 · 保持朝向停车 {self.config['guard_min_wait_s']:g}～"
                    f"{self.config['guard_wait_s']:g} 秒，等待连续 {self.config['guard_confirm_frames']} 帧单车")

    def _guard_edge(self, view, now, excluded):
        if not self._stop(now):
            return
        elapsed = now - self.entered_at
        # 控制循环比相机快。只统计守边后采集的新画面，失效、乱序和非单车打断确认。
        if view is None or view.timestamp < self.guard_last_stamp:
            self.guard_hits = 0
        elif view.timestamp > self.guard_last_stamp:
            if view.timestamp - self.guard_last_stamp > self.max_age:
                self.guard_hits = 0
            self.guard_last_stamp = view.timestamp
            self.guard_hits = self.guard_hits + 1 if view.car_only_angle_deg is not None else 0

        if (elapsed >= self.config["guard_min_wait_s"]
                and self.guard_hits >= self.config["guard_confirm_frames"]
                and view is not None and view.car_only_angle_deg is not None):
            self._enter(PushPhase.TRACK_CAR, now,
                        f"守边 {elapsed:.2f} 秒，连续 {self.guard_hits} 帧单车，恢复跟车 · 偏角 {view.car_only_angle_deg:+.1f}°")
            self.last_car_stamp = view.timestamp
        elif elapsed >= self.config["guard_wait_s"]:
            self.restart(excluded, f"守边 {elapsed:.2f} 秒，未确认单车，恢复搜索")
        # 本轮始终停车。下一轮跟车沿用原来的对准门槛与新鲜度检查。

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
        self.forward_paused_for_vision = False
        if self.loss_deadline is not None:
            self.loss_deadline = now + self.motion["lost_timeout_s"]
        if self.step_search is not None:
            self.step_search.reset()
        self.log(f"推块步骤 · {self.phase.value} · 触边恢复完成，等待新画面")

    def tick(self, excluded):
        """返回 None 表示继续执行，返回 (False, 原因) 表示本次任务失败。"""
        now = self.clock()
        if self.phase is PushPhase.POST_PUSH_TURN:
            if self._timed_motion(self.turn_wheels, now) and self._stop(now):
                self.restart(excluded, "推块后转向结束，重新搜块")
            return None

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

        if self.phase is PushPhase.GUARD_EDGE:
            return self._guard_edge(view, now, excluded)
        if self.phase in (PushPhase.APPROACH, PushPhase.PUSH):
            return self._approach(view, now, excluded)
        if self.phase is not PushPhase.TRACK_CAR and view is not None and view.car_only_angle_deg is not None:
            car = self.car_config["motion"] if self.car_config else self.car_motion
            self._enter(PushPhase.TRACK_CAR, now, f"画面中仅有车框 · 偏角 {view.car_only_angle_deg:+.1f}°"
                        f" · 前进基准 {car['forward_speed']}")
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
        speed = self.config["patrol_speed"] * self.motion["forward_sign"]
        if view.distance_m is not None or self._timed_motion(WheelCommand(speed, speed), now):
            self.apply(STOP)
            self.restart(excluded, "巡逻发现目标或换位完成")
        return None

    def _end_car_turn(self):
        # 复用停车与新帧门槛，转动时采集的图像不能触发下一次动作。
        self.move_requested_at = self.move_started_at = None
        self.stop_requested_at = self.stopped_at = None
        self.motion_phase = None
        self.settling = True

    def _track_car(self, view, now, excluded):
        # 只给明确的空检帧短暂容错。多目标冲突或旧版接口未标明原因时仍立即退出。
        empty = (view is not None and view.car_status == "empty" and not view.seen
                 and view.distance_m is None and view.car_only_angle_deg is None)
        if view is not None and view.car_only_angle_deg is None and not empty:
            self.apply(STOP)
            reason = {"multiple": "检测到多个车框", "block_or_tag": "出现方块或标签"}.get(
                view.car_status, "无有效单车偏角")
            self.restart(excluded, f"{reason}，结束跟踪并重新搜块")
            return None

        if self.car_config:
            return self._smooth_car(view, now, excluded)

        if empty:
            self.last_car_stamp = max(self.last_car_stamp or view.timestamp, view.timestamp)
        if empty or view is None or self.car_wait_started is not None:
            wait_s = self.config["car_frame_wait_s"]
            if self.car_wait_started is None:
                self.car_wait_started = now
                if self.move_requested_at is not None:
                    self._end_car_turn()
                if not self.settling:
                    self.stop_requested_at = self.stopped_at = None
                reason = "暂未检测到车" if empty else "画面失效"
                self.log(f"跟车暂停 · {reason}，停车等待新帧，最长{wait_s:g}秒")
            stopped = self._stop(now)
            if now - self.car_wait_started >= wait_s:
                self.restart(excluded, "跟车等待单车恢复超时，重新搜块")
                return None
            if not stopped or view is None or empty or view.timestamp <= self.last_car_stamp:
                return None
            self.car_wait_started = None
            self.last_car_stamp = view.timestamp
            self.log("跟车恢复 · 收到新的单车画面")
            # 本轮只发停车，下轮用当前偏角重算轮速，转向切换仍需停稳。
            return None

        self.last_car_stamp = view.timestamp

        motion = self.guard_car_motion if self.from_guard else self.car_motion
        angle = view.car_only_angle_deg
        action, wheels = approach.steer_toward(angle, motion,
                                              approaching=self.motion_phase == approach.APPROACH_PHASE,
                                              steer_step=CAR_STEER_STEP)
        if not self.from_guard and action == approach.APPROACH_PHASE and abs(angle) > CAR_ACQUIRE_DEG:
            # 中等偏差保留左右轮速差，降低前进分量，避免大弧线绕过目标。
            slow = round((abs(angle) - CAR_ACQUIRE_DEG) * CAR_SLOW_PER_DEG)
            margin = max(0, min(abs(wheels.left), abs(wheels.right)) - 350)
            reduction = min(slow, margin) * motion["forward_sign"]
            wheels = WheelCommand(wheels.left - reduction, wheels.right - reduction)
        if self.move_requested_at is not None:
            expired = self.move_started_at is not None and now - self.move_started_at >= CAR_TURN_PULSE_S
            if expired or action != self.motion_phase:
                self._end_car_turn()
                self._stop(now)
                self.log("跟车短转结束 · 停稳后用新画面复核")
                return None

        ready = self._apply_motion(view, now, action, wheels)
        if ready is not None and action != approach.APPROACH_PHASE:
            if self.move_requested_at is None:
                self.move_requested_at = now
            if self.move_started_at is None:
                if ready:
                    self.move_started_at = self.clock()
                elif now - self.move_requested_at >= STOP_TIMEOUT_S:
                    raise TimeoutError("跟车短转指令未能发完")
        return None

    def _predict_pivot_stop(self, view, now):
        """只用已关联的不同采集帧预测横偏。预测只允许停车，不能授权前进。"""
        stamp = view.timestamp
        history = self.pivot_history
        if history and stamp <= history[-1][0]:
            return False
        box = view.car_frame.boxes[0]
        error = (box[0] + box[2]) / 2 - self.car_config["motion"]["aim_x"]
        angle = view.car_only_angle_deg
        if history:
            last, prev_error, prev_angle = history[-1]
            if (stamp - last > PIVOT_MAX_GAP_S or error * prev_error <= 0
                    or abs(error) >= abs(prev_error) or abs(angle) >= abs(prev_angle)):
                history.clear()
        history.append((stamp, error, angle))
        if len(history) < 3:
            return False
        first, first_error, first_angle = history[0]
        interval = stamp - first
        rate = (abs(first_angle) - abs(angle)) / interval
        if rate < PIVOT_MIN_RATE_DEG_S:
            return False
        lead = min(PIVOT_MAX_LEAD_S, now - stamp + PIVOT_STOP_LEAD_S)
        remaining = abs(error) - (abs(first_error) - abs(error)) * lead / interval
        if remaining > self.car_config["arrival"]["max_error"]:
            return False

        history.clear()
        self.car_wait_started = None
        self.car_phase = "PIVOT_BRAKE"
        self.stop_requested_at = self.stopped_at = None
        self.settling = True
        self._stop(now)
        self.log(f"连续跟车 · PIVOT_BRAKE · 提前停转，等待停稳后新画面 · 横偏 {error:+.1%}"
                 f" · 偏角收敛 {rate:.1f}°/s · 预计提前 {lead*1000:.0f}ms")
        return True

    def _smooth_car(self, view, now, excluded):
        """只接管跟车。选块、搜索、触边和守边仍由比赛状态机调度。"""
        if self.car_wait_started is not None and now - self.car_wait_started >= self.config["car_frame_wait_s"]:
            self.apply(STOP)
            self.restart(excluded, "连续跟车等待超时，重新搜索")
            return
        frame = view.car_frame if view is not None else None
        valid = (frame is not None and frame.timestamp == view.timestamp
                 and view.car_status == "single" and view.car_only_angle_deg is not None
                 and len(frame.boxes) == 1
                 and (self.last_car_stamp is None or frame.timestamp > self.last_car_stamp
                      or (frame.timestamp == self.last_car_stamp and self.car_wait_started is None)))
        if valid:
            if self.settling:
                if not self._stop(now) or view.timestamp < self.stopped_at + CAR_SETTLE_S:
                    # 刹停中只更新跟踪，不下发运动。避免跳过中间帧造成目标关联中断。
                    if self.car_phase == "PIVOT_BRAKE" and frame.timestamp > self.last_car_stamp:
                        self.last_car_stamp = frame.timestamp
                        self.tracker.tick(frame, now, force_pivot=True)
                    return
                self.settling = False
            self.last_car_stamp = frame.timestamp
            # 守边重启仍须满足 8° 起步 / 15° 重新对准。
            limit = GUARD_REALIGN_DEG if self.car_phase in ("APPROACH", "PUSH_CAR") else GUARD_ACQUIRE_DEG
            pivot = self.from_guard and abs(view.car_only_angle_deg) > limit
            wheels = self.tracker.tick(frame, now, force_pivot=pivot)
            phase = self.tracker.phase
        else:
            if view is not None:
                self.last_car_stamp = max(self.last_car_stamp or view.timestamp, view.timestamp)
            if view is None:
                phase = "WAIT_VISION（画面过期或失效）"
            elif view.car_status == "empty":
                phase = "WAIT_CAR（本帧无车）"
            else:
                phase = "WAIT_CAR（等待有效新车框）"
            wheels = STOP

        if phase in ("ALIGN", "NEAR_ALIGN") and self.car_config["motion"].get("predictive_align"):
            if self._predict_pivot_stop(view, now):
                return
        else:
            self.pivot_history.clear()

        # 只有比赛状态机可以启动搜索。丢失或关联失败时立即停车。
        if phase not in ("APPROACH", "PUSH_CAR", "ALIGN", "NEAR_ALIGN", "CONFIRM"):
            if self.car_wait_started is None:
                self.car_wait_started = now
            wheels = STOP
        else:
            self.car_wait_started = None
        if phase != self.car_phase:
            self.log(f"连续跟车 · {phase} · 左右轮 ({wheels.left}, {wheels.right})")
            self.car_phase = phase
        self.apply(wheels)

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
            self.forward_paused_for_vision = (
                self.phase in (PushPhase.APPROACH, PushPhase.PUSH)
                and self.motion_phase == approach.APPROACH_PHASE and wheels == STOP
            )
            if self.forward_paused_for_vision:
                self.log(f"靠近暂停 · {action}")
            self.motion_phase = None
            self.stop_requested_at = self.stopped_at = None
            self.settling = True
        if self.settling:
            if not self._stop(now) or view is None:
                return None
            if self.forward_paused_for_vision and view.distance_m is None:
                return None
            resume_forward = self.forward_paused_for_vision and action == approach.APPROACH_PHASE
            # 同一锁定方块恢复测距后，同向前进只需零速发完后的新帧。
            settle_s = approach.SETTLE_S
            if resume_forward:
                settle_s = 0.0
            elif self.phase is PushPhase.TRACK_CAR and not self.from_guard:
                settle_s = CAR_SETTLE_S
            if view.timestamp <= self.stopped_at or view.timestamp < self.stopped_at + settle_s:
                return None
            if resume_forward:
                self.log(f"靠近恢复 · 锁定方块重新测距 · 等待 {(now - self.stop_requested_at)*1000:.0f} ms")
            self.settling = self.forward_paused_for_vision = False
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

    def _timed_motion(self, wheels, now):
        if self.motion_remaining <= 0 or (self.move_started_at is not None
                                        and now - self.move_started_at >= self.motion_remaining):
            return True
        if self.move_requested_at is None:
            self.move_requested_at = now
        ready = self.apply(wheels)
        if ready and self.move_started_at is None:
            self.move_started_at = self.clock()
        if self.move_started_at is None and self.clock() - self.move_requested_at >= STOP_TIMEOUT_S:
            raise TimeoutError(f"{self.phase.value}指令未能在时限内发完")
        return False
