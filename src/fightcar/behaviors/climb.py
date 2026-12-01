"""台下定位、传感器组合摆正、前/后登台。tick 中不 sleep。"""

from fightcar.models import Command, WheelCommand
from fightcar.config import climb_alignment_config
from fightcar.behaviors.align_platform import PlatformAligner


class ClimbBehavior:
    TERMINAL = {"complete", "fault"}
    MOTION_PHASES = ("approach", "lift_leading", "retract", "lift_trailing", "settle")
    NEXT_PHASE = dict(zip(MOTION_PHASES, MOTION_PHASES[1:] + ("verify",)))

    def __init__(self, config, now=0.0):
        self.config = config["climb"]
        self.full_config = config
        self.fine_enabled = climb_alignment_config(config)['enabled']
        self.aligner = None
        self.confirm_s = config["sensors"]["confirm_s"]
        self.state = "initialize"
        self.reason = "停车并收起支撑爪"
        self.entered_at = now
        self.applied_at = None
        self.active_elapsed = 0.0
        self.direction = "front"
        self.turn = 1  # 正为左转
        self.aligned_since = None
        self.aligned_direction = None
        self.on_since = None
        self.confirming_on = False

    @property
    def done(self):
        return self.state in self.TERMINAL

    def _enter(self, state, now, reason):
        self.state, self.reason, self.entered_at = state, reason, now
        self.applied_at = None
        self.active_elapsed = 0.0
        self.aligned_since = None
        self.aligned_direction = None

    def fail(self, reason, now):
        self._enter("fault", now, reason)
        return Command()  # 故障只停轮，保留支撑爪当前位置

    def mark_applied(self, now):
        """软件发完本阶段首次命令后计时；不是驱动器执行确认。"""
        if self.state == 'fine_align':
            self.aligner.mark_applied(now)
        if self.applied_at is None and not self.confirming_on:
            self.applied_at = now

    def _elapsed(self, now):
        return self.active_elapsed + (0.0 if self.applied_at is None else now - self.applied_at)

    def _choose_turn(self, observation):
        if "left" in observation.candidates:
            self.turn = 1
        elif "right" in observation.candidates:
            self.turn = -1

    def tick(self, observation, now):
        if self.done:
            return self._command(observation)
        self.confirming_on = observation.platform == "on"
        if observation.platform == "on":
            if self.on_since is None:
                self.on_since = now
                # 确认期间暂停动作计时；误触发消失后只补余下时间，不重放整段。
                self.active_elapsed = self._elapsed(now)
                self.applied_at = None
            elif now - self.on_since >= self.confirm_s:
                self._enter("complete", now, "前后灰度均持续满足上台阈值")
                return self._command(observation)
            # 首次出现双端高灰度就停轮观察，防止确认期间继续前冲。
            return Command()
        self.on_since = None

        if self.state in ("initialize", "locate", "align", "fine_align", "prepare") and observation.platform == "partial":
            return self.fail("起始/摆正阶段只有一端灰度满足上台条件，停止检查位置", now)

        if self.state == "initialize":
            if self._elapsed(now) >= self.config["prepare_s"]:
                self._enter("locate", now, "支撑爪初始化完成，判断台下位置")
        elif self.state == "locate":
            if observation.candidates:
                self._choose_turn(observation)
                self._enter("align", now, "检测到台阶候选方向：" + ",".join(observation.candidates))
            elif now - self.entered_at >= self.config["locate_timeout_s"]:
                return self.fail("台下搜索超时，未找到可靠台阶候选", now)
        elif self.state == "align":
            if now - self.entered_at >= self.config["align_timeout_s"]:
                return self.fail("摆正超时，未获得稳定的前/后对台组合", now)
            if observation.aligned is not None:
                if self.aligned_direction != observation.aligned:
                    self.aligned_since = now
                    self.aligned_direction = observation.aligned
                elif now - self.aligned_since >= self.confirm_s:
                    self.direction = observation.aligned
                    if self.fine_enabled:
                        self.aligner = PlatformAligner(self.full_config, self.direction, self.turn, now)
                        self._enter('fine_align', now, '粗对台完成，开始围栏测距精调')
                    else:
                        self._enter("prepare", now, self.direction + " 方向对准，准备登台")
            else:
                self.aligned_since = None
                self.aligned_direction = None
                self._choose_turn(observation)
        elif self.state == 'fine_align':
            command = self.aligner.tick(observation, now)
            self.reason = self.aligner.reason
            if self.aligner.state == 'fault':
                return self.fail(self.aligner.reason, now)
            if self.aligner.state == 'complete':
                self._enter('prepare', now, '精调完成，准备登台')
            return command
        elif self.state == "prepare":
            if observation.aligned != self.direction:
                self._enter("locate", now, "登台前对齐信号丢失，重新定位")
            elif self._elapsed(now) >= self.config["prepare_s"]:
                self._enter("approach", now, "低速接近台阶")
        elif self.state in self.MOTION_PHASES:
            if self.state == "approach" and observation.platform == "below":
                if observation.aligned != self.direction:
                    return self.fail("接近台阶时对齐信号丢失或出现围栏", now)
            if self._elapsed(now) >= self.config[self.state + "_s"]:
                following = self.NEXT_PHASE[self.state]
                self._enter(following, now, "登台动作阶段：" + following)
        elif self.state == "verify":
            if self._elapsed(now) >= self.config["verify_timeout_s"]:
                return self.fail("动作结束但未确认两端上台，停止；不自动重复冲台", now)
        return self._command(observation)

    def _command(self, observation):
        state, cfg = self.state, self.config
        if state in ("fault", "verify"):
            return Command()
        if state in ("complete", "initialize", "prepare"):
            return Command(support="stowed")
        if state == 'fine_align':
            return self.aligner.command
        if state in ("locate", "align"):
            if observation.aligned:
                return Command()
            speed = cfg["search_speed" if state == "locate" else "align_speed"]
            return Command(WheelCommand(-self.turn * speed, self.turn * speed))
        leading = "front" if self.direction == "front" else "rear"
        trailing = "rear" if leading == "front" else "front"
        pose = {"approach": "stowed", "lift_leading": leading, "retract": "stowed",
                "lift_trailing": trailing, "settle": "stowed"}[state]
        speed = cfg["approach_speed" if state == "approach" else "climb_speed"]
        if self.direction == "rear":
            speed = -speed
        return Command(WheelCommand(speed, speed), pose)
