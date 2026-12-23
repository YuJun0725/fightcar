"""实车专项：搜索、对准能量块，靠近至相机测得的中心距离后停车。"""

import argparse
from contextlib import nullcontext
from dataclasses import dataclass, replace
import http.client
import json
import math
from pathlib import Path
import signal
import threading
import time
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from fightcar.behaviors.approach_car import CarFrame

from fightcar.control.drive import drive_output
from fightcar.control.safety import MAX_WHEEL_SPEED
from fightcar.edge_stop import (
    PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, arm_on_platform, gray_inputs, interrupt,
    load as load_edge_config, rear_photo_input, sample_pair, stop_and_drain,
)
from fightcar.follow_log import MotionLog, MotorTrace
from fightcar.models import WheelCommand


MAX_FRAME_AGE_S = 0.30
SETTLE_S = 0.12
FOLLOW_MIN_WHEEL_SPEED = 450  # 本车实测的最低起转控制值。
FOLLOW_FULL_STEERING_DEG = 45.0
MAX_APPROACH_SPEED = 512


def configure_search(cfg):
    cfg.setdefault("search_mode", "step")
    if cfg["search_mode"] not in ("step", "continuous"):
        raise ValueError("search_mode 须为 step 或 continuous")
    for key, default, low, high in (("search_turn_s", .2, .05, 1.0),
                                    ("search_pause_s", .4, .15, 3.0)):
        value = cfg.setdefault(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} 须在 {low}～{high} 秒之间")


class StepSearch:
    """分段搜块；动作从发完计时，停车观察期间仍持续执行主循环。"""

    def __init__(self, cfg):
        self.max_age_s = cfg.get("bridge_frame_age_s", MAX_FRAME_AGE_S)
        self.turn_s = cfg.get("search_turn_s", .2)
        self.pause_s = cfg.get("search_pause_s", .4)
        self.reset()

    def reset(self):
        self.state = "turn"
        self.requested_at = self.ready_at = None

    def tick(self, wheels, view, apply, clock):
        now = clock()
        if self.state == "turn" and self.ready_at is not None and now - self.ready_at >= self.turn_s:
            self.state = "pause"
            self.requested_at, self.ready_at = now, None
        if self.requested_at is None:
            self.requested_at = now
        ready = apply(wheels if self.state == "turn" else STOP)
        if ready and self.ready_at is None:
            self.ready_at = clock()
        if self.ready_at is None and clock() - self.requested_at >= STOP_TIMEOUT_S:
            raise TimeoutError("分段搜索指令未在时限内发完")
        if self.state == "turn":
            return "分段搜索·转动"
        # 只有停车且经过稳定时间之后采集的新画面，才允许继续下一段。
        if (self.ready_at is not None and clock() - self.ready_at >= self.pause_s
                and view is not None and not view.seen and view.distance_m is None
                and self.ready_at + SETTLE_S <= view.timestamp <= clock()
                and clock() - view.timestamp <= self.max_age_s):
            self.reset()
        return "分段搜索·停车观察"


@dataclass(frozen=True)
class View:
    timestamp: float
    seen: bool
    distance_m: Optional[float] = None
    angle_deg: float = 0.0
    ambiguous: bool = False
    bridge_tag_at: Optional[float] = None
    bridge_until: Optional[float] = None
    car_only_angle_deg: Optional[float] = None
    car_status: Optional[str] = None
    car_frame: Optional["CarFrame"] = None


def load_config(path, *, speed_override=None, target_tag_id=None, follow=False,
                max_forward_speed=MAX_APPROACH_SPEED):
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    cfg.setdefault("steer_acquire_deg", cfg["align_deg"])
    cfg.setdefault("steer_deadband_deg", 2.0)
    cfg.setdefault("steer_realign_deg", 20.0)
    cfg.setdefault("steer_gain", 8.0)
    for key, low, high in (("steer_deadband_deg", 0., 10.), ("steer_realign_deg", 1., 45.), ("steer_gain", .1, 50.)):
        value = cfg[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(key + " is outside its allowed range")
    if cfg["steer_realign_deg"] < max(cfg["align_deg"], cfg["steer_deadband_deg"]):
        raise ValueError("steer_realign_deg must be >= align_deg and steer_deadband_deg")
    configure_search(cfg)
    cfg.setdefault("forward_sign", 1)
    if type(cfg["forward_sign"]) is not int or cfg["forward_sign"] not in (-1, 1):
        raise ValueError("forward_sign must be 1 or -1")
    if follow:
        cfg["forward_speed"] = cfg.get("follow_forward_speed", cfg["forward_speed"])
        cfg["turn_speed"] = cfg.get("follow_turn_speed", cfg["turn_speed"])
        cfg["stop_distance_m"] = cfg.get("follow_stop_distance_m", cfg["stop_distance_m"])
    if speed_override is not None:
        cfg["forward_speed"] = speed_override
    if target_tag_id is not None:
        cfg["target_tag_id"] = target_tag_id
    limit = MAX_WHEEL_SPEED if follow else MAX_APPROACH_SPEED
    for key, low, high in (("target_tag_id", 0, 586), ("search_speed", 1, MAX_APPROACH_SPEED),
                           ("turn_speed", 1, limit), ("forward_speed", 1, limit if follow else max_forward_speed)):
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError(f"{key} 须为 {low}～{high} 的整数")
    for key, low, high in (
        ("stop_distance_m", 0.10 if follow else 0.20, 3.0), ("align_deg", 1.0, 20.0),
        ("timeout_s", 1.0, 60.0), ("lost_timeout_s", MAX_FRAME_AGE_S, 10.0),
    ):
        value = cfg[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} 须在 {low}～{high} 之间")
    value = cfg["steer_acquire_deg"]
    if type(value) not in (int,float) or not math.isfinite(value) or not 1 <= value <= 45:
        raise ValueError("steer_acquire_deg must be between 1 and 45")
    if not cfg["align_deg"] <= value <= cfg["steer_realign_deg"]:
        raise ValueError("Require align_deg <= steer_acquire_deg <= steer_realign_deg")
    return cfg


def parse_view(record, tag_id, *, neutral_tag_id=None):
    if (record["state"] != "live" or record["pose_status"] != "ready"
            or not record["center_geometry"]):
        return None
    stamp = record["timestamp_s"]
    if type(stamp) not in (int, float) or not math.isfinite(stamp):
        return None
    allowed_tags = {tag_id} if neutral_tag_id is None else {tag_id, neutral_tag_id}
    matches = [p for p in record["blocks"] if len(allowed_tags.intersection(p["tag_ids"])) == 1]
    if len(matches) != 1:
        tags = [tag for tag in record["tags"] if tag["id"] in allowed_tags]
        car_angle = record.get("car_only_angle_deg")
        if type(car_angle) not in (int, float) or not -90 < car_angle < 90:
            car_angle = None
        return View(stamp, bool(matches or tags), ambiguous=len(matches) > 1 or len(tags) > 1,
                    car_only_angle_deg=car_angle, car_status=record.get("car_status"))
    target = matches[0]
    x, y, z = target["xyz_m"]
    raw_distance = target["raw_distance_m"]
    if (not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, z, raw_distance))
            or z <= 0 or raw_distance <= 0):
        return View(stamp, True)
    return View(stamp, True, min(math.hypot(x, y, z), raw_distance), math.degrees(math.atan2(x, z)),
                car_status=record.get("car_status"))


def bridge_view(view, record, locked_id, tag_id):
    """Use only a uniquely associated box for the locked instance. Never synthesize range."""
    hint = record.get("bridge")
    if (not hint or not locked_id or view is None or view.distance_m is not None
            or record.get("binding") != "yolo_bridge" or not isinstance(hint, dict)
            or hint.get("instance") != locked_id or hint.get("tag_id") != tag_id
            or any(t["id"] == tag_id for t in record["tags"])):
        return view
    angle, stamp, until = hint["angle_deg"], hint["tag_at"], hint["until"]
    if (not all(type(x) in (int, float) and math.isfinite(x) for x in (angle, stamp, until))
            or not stamp < view.timestamp < until <= stamp + 1. or abs(angle) >= 90):
        return view
    return View(view.timestamp, True, angle_deg=angle, bridge_tag_at=stamp, bridge_until=until)


def fused_car_frame(packet, config):
    """同一次本机 HTTP 响应提供车框和融合结果，二者必须来自同一采集时刻。"""
    from fightcar.car_approach_test import parse_frame
    if not isinstance(packet, dict) or not isinstance(packet.get("block_frame"), dict):
        raise ValueError("缺少融合帧，请以 --block-fusion 启动相机")
    record = packet["block_frame"]
    stamp = record["timestamp_s"]
    if (type(stamp) not in (int, float) or stamp != packet.get("timestamp_s")
            or packet.get("ok") is not True or not isinstance(packet.get("targets"), list)):
        raise ValueError("车框与融合帧不同步或相机不可用")
    # 板端同一个单调时钟。保留采集时间，不能用 HTTP 接收时间刷新旧帧。
    frame = parse_frame(packet, config, time.monotonic())
    return record, replace(frame, timestamp=stamp)


class TargetReader:
    """后台读取板端回环接口，控制循环只读取最近一次观测。"""

    def __init__(self, port, tag_id, *, neutral_tag_id=None, selector=None, yolo_bridge=False, trace=None, car_config=None):
        self.car_config = car_config
        self.yolo_bridge = yolo_bridge
        self.port, self.tag_id = port, tag_id
        self.neutral_tag_id = neutral_tag_id
        self.selector = selector
        self.trace = trace
        self.view = None
        self.stopping = threading.Event()
        self.worker = threading.Thread(target=self.poll, daemon=True)

    def poll(self):
        while not self.stopping.is_set():
            poll_s = 0.05
            client = http.client.HTTPConnection("127.0.0.1", self.port, timeout=0.20)
            try:
                path = "/api/block-targets" if self.yolo_bridge else "/api/targets"
                client.request("GET", "/api/detections" if self.car_config else path)
                response = client.getresponse()
                if response.status == 200:
                    record = json.loads(response.read(65536))
                    car_frame = None
                    if self.car_config:
                        record, car_frame = fused_car_frame(record, self.car_config)
                        # 临近帧龄上限时更快取下一帧，不延长旧帧有效期。
                        age = time.monotonic() - car_frame.timestamp
                        remaining = self.car_config["vision"]["max_age_s"] - age
                        poll_s = min(poll_s, max(.015, remaining / 3))
                    if self.trace is not None:
                        self.trace.event("vision_frame", expected_tag_id=self.tag_id,
                                         neutral_tag_id=self.neutral_tag_id, frame=record)
                    selected = record
                    if self.selector is not None:
                        selected = self.selector.select(record, self.tag_id, neutral_tag_id=self.neutral_tag_id)
                    view = parse_view(selected, self.tag_id, neutral_tag_id=self.neutral_tag_id)
                    bridge_tag_id = record.get("bridge_id", self.tag_id)
                    if (self.yolo_bridge and self.selector is not None
                            and type(bridge_tag_id) is int and bridge_tag_id in (self.tag_id, self.neutral_tag_id)):
                        view = bridge_view(view, record, self.selector.locked_id, bridge_tag_id)
                    if car_frame is not None and view is not None:
                        view = replace(view, car_frame=car_frame)
                    self.view = view
                else:
                    self.view = None
                    if self.trace is not None:
                        self.trace.event("vision_error", http_status=response.status)
            except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError) as error:
                self.view = None
                if self.trace is not None:
                    self.trace.event("vision_error", error=repr(error))
            finally:
                client.close()
            self.stopping.wait(poll_s)

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *exc):
        self.stopping.set()
        self.worker.join(0.3)


MAX_STEER_FRACTION = 0.35
STEER_STEP = 8
APPROACH_PHASE = "靠近方块"
LOST_ADVANCE_PHASE = "目标中心暂失·补前进"

def movement(view, last_seen, cfg, *, approaching=False, stop_at_distance=True):
    if view is None:
        return "等待新鲜视觉帧", STOP
    if view.distance_m is None:
        if view.seen or last_seen is not None:
            return "暂未得到目标中心，停车", STOP
        speed = cfg["search_speed"]
        # 实车上原先的负左、正右指令使车顺时针转。
        return "逆时针搜索", WheelCommand(speed, -speed)
    angle = view.angle_deg
    require_alignment = False
    if view.distance_m <= cfg["stop_distance_m"]:
        require_alignment = cfg.get("require_align_at_stop", False)
        if stop_at_distance and (not require_alignment or abs(angle) <= cfg["align_deg"]):
            return "达到目标距离", STOP
    return steer_toward(angle, cfg, approaching=approaching, align_at_stop=require_alignment)


def steer_toward(angle, cfg, *, approaching=False, align_at_stop=False, steer_step=STEER_STEP):
    if align_at_stop:
        alignment_limit = cfg["align_deg"]
    elif approaching:
        alignment_limit = cfg["steer_realign_deg"]
    else:
        alignment_limit = cfg.get("steer_acquire_deg", cfg["align_deg"])
    if abs(angle) > alignment_limit:
        turn = cfg["turn_speed"] if angle > 0 else -cfg["turn_speed"]
        # 按实车反馈修正相机偏角到两侧轮速的符号。
        phase = "右转对准" if turn > 0 else "左转对准"
        return phase, WheelCommand(-turn, turn)
    return steer_forward(angle, cfg, steer_step=steer_step)


def steer_forward(angle, cfg, *, steer_step=STEER_STEP):
    speed = cfg["forward_speed"]
    stepped = cfg.get("steer_in_steps", False)
    magnitude = abs(angle)
    if stepped:
        steps = max(0, int(magnitude) - 2)
        trim = min(steer_step * steps, int(speed * MAX_STEER_FRACTION), MAX_WHEEL_SPEED - speed)
    else:
        error = max(0.0, magnitude - cfg["steer_deadband_deg"])
        trim = round(min(speed * MAX_STEER_FRACTION, cfg["steer_gain"] * error))
    if cfg.get("yolo_bridge"):
        # 续跟时限制内侧轮减速，保持实测起步控制值。
        trim = min(trim, max(0, speed - 350))
    # 差速沿用原地对准的方向映射，靠近时两轮都保持前进。
    inner = max(1, speed - trim)
    outer = speed + trim if stepped else speed
    wheels = WheelCommand(inner, outer) if angle > 0 else WheelCommand(outer, inner)
    if cfg.get("forward_sign", 1) == -1:
        # 只翻转平移分量，保留左右转向分量；不改搜索、原地对准或共享底盘。
        wheels = WheelCommand(-wheels.right, -wheels.left)
    return APPROACH_PHASE, wheels



def follow_movement(view, cfg):
    if view is None:
        return "等待新鲜视觉帧", STOP
    if view.distance_m is None:
        if view.ambiguous:
            return "同 ID 有多个候选，等待确定目标", STOP
        if view.seen:
            return "已识别指定目标，等待测距", STOP
        return "等待指定目标", STOP
    if view.distance_m <= cfg["stop_distance_m"]:
        return "达到目标距离", STOP

    base = cfg["forward_speed"]
    minimum = min(base, FOLLOW_MIN_WHEEL_SPEED)
    deadband = cfg["align_deg"]
    error = max(0.0, abs(view.angle_deg) - deadband)
    fraction = min(1.0, error / (FOLLOW_FULL_STEERING_DEG - deadband))
    difference = min(round(cfg["turn_speed"] * fraction), MAX_WHEEL_SPEED - minimum)
    # 保持两轮同向，优先保留差速，再将内轮和外轮限制在可用范围内。
    inner = min(max(minimum, base - difference // 2), MAX_WHEEL_SPEED - difference)
    outer = inner + difference
    wheels = WheelCommand(outer, inner) if view.angle_deg > 0 else WheelCommand(inner, outer)
    return "合成速度跟随", wheels


def platform_photo_input(up):
    for channel in (1, 2):
        status = up.ADC_IO_SetIOMode(channel, 0)
        if isinstance(status, int) and status < 0:
            raise OSError(f"设置 IO{channel} 输入失败")

    def read():
        levels = up.ADC_IO_GetAllInputLevel()
        return levels[1], levels[2]

    return read


def run_trial(cfg, edge, latest, read_gray, read_photo, apply, *,
              follow=False, read_platform_photo=None, clock=time.monotonic, sleep=time.sleep, log=print):
    # Approach ignores gray readings; continuous follow retains its existing checks.
    check_gray = follow and read_gray is not None

    def rear_edge():
        if read_photo is None:
            return None
        levels = sample_pair(read_photo, clock, "后光电 IO", 1)
        photo = edge["rear_photo"]
        if photo["active_level"] in levels:
            return (f"后光电触边（左后 IO{photo['left_io']}={levels[0]}，"
                    f"右后 IO{photo['right_io']}={levels[1]}）")
        return None

    active_phase = None
    settling, accept_after = False, None
    last_seen, last_log = None, None
    max_age_s = cfg.get("bridge_frame_age_s", MAX_FRAME_AGE_S)
    got_vision = False
    lost_forward_s = cfg.get("lost_forward_s", 0.0) if not follow else 0.0
    if cfg.get("yolo_bridge"):
        lost_forward_s = 0.0
    lost_forward_at = lost_forward_requested = None
    step_search = StepSearch(cfg) if not follow and cfg.get("search_mode", "step") == "step" else None
    last_follow_view = None
    try:
        if check_gray:
            arm_on_platform(read_gray, edge, clock, sleep, rear_edge)
        started = clock()
        search_elapsed, search_clock = 0., started
        while follow or clock() - started < cfg["timeout_s"]:
            cycle = clock()
            if read_platform_photo is not None:
                levels = sample_pair(read_platform_photo, clock, "出台光电 IO1/IO2", 1)
                if levels == (1, 1):
                    return False, "出台 · IO1=1 且 IO2=1"
            if check_gray:
                front, rear = sample_pair(read_gray, clock, "灰度 ADC", 65535)
                if min(front, rear) <= edge["edge_threshold"]:
                    return False, f"灰度触边（前 {front}，后 {rear}）"
            reason = rear_edge()
            if reason:
                return False, reason

            view = latest()
            now = clock()
            if view is not None and not 0 <= now - view.timestamp <= max_age_s:
                view = None
            if follow:
                # 同一目标短时漏检或缺测距时沿用最后位置，时间戳保持为原始测量时间。
                if (active_phase is not None and view is not None
                        and view.distance_m is None and not view.ambiguous
                        and last_follow_view is not None
                        and 0 <= now - last_follow_view.timestamp <= MAX_FRAME_AGE_S):
                    view = last_follow_view
                last_follow_view = view if view is not None and view.distance_m is not None else None
                phase, wheels = follow_movement(view, cfg)
            else:
                got_vision |= view is not None
                phase, wheels = movement(view, last_seen, cfg, approaching=active_phase == APPROACH_PHASE)
                # Continue only an active approach, never search, arrival or a fresh lock.
                if (cfg.get("yolo_bridge") and active_phase == APPROACH_PHASE and view is not None
                        and view.distance_m is None and view.bridge_until is not None
                        and last_seen is not None and view.bridge_tag_at == last_seen
                        and now < min(view.bridge_until, last_seen + cfg.get("bridge_hold_s", 1.))
                        and abs(view.angle_deg) <= cfg["steer_realign_deg"]):
                    phase, wheels = steer_forward(view.angle_deg, cfg)
                if last_seen is None and view is not None and view.distance_m is None:
                    search_elapsed += min(.2, max(0., now-search_clock))
                search_clock = now
                if (cfg.get("patrol_search_s",0)>0 and last_seen is None and view is not None
                        and view.distance_m is None and search_elapsed >= cfg["patrol_search_s"]):
                    return False,"搜索未发现方块"
                if view is not None and view.distance_m is not None:
                    if last_seen is None or view.timestamp > last_seen:
                        lost_forward_at = lost_forward_requested = None
                    last_seen = view.timestamp
                    if (view.distance_m <= cfg["stop_distance_m"]
                            and (not cfg.get("require_align_at_stop", False) or abs(view.angle_deg) <= cfg["align_deg"])):
                        return True, f"到达设定距离（测得 {view.distance_m * 100:.1f} cm）"
                elif view is not None and last_seen is not None and view.timestamp > last_seen and lost_forward_s > 0:
                    if lost_forward_at is None or now - lost_forward_at < lost_forward_s:
                        speed = cfg["forward_speed"] * cfg.get("forward_sign", 1)
                        phase, wheels = LOST_ADVANCE_PHASE, WheelCommand(speed, speed)
                    else:
                        phase, wheels = "补前进结束·停车等待目标", STOP
                if last_seen is not None and now - last_seen >= cfg["lost_timeout_s"]:
                    return False, "目标丢失超时"

            if not follow and active_phase is not None and phase != active_phase:
                # 停稳后使用新的相机帧，再决定下一段动作。
                settling, accept_after, active_phase = True, None, None
            if settling:
                if step_search is not None:
                    step_search.reset()
                phase = "停车确认"
                if apply(STOP):
                    if accept_after is None:
                        accept_after = clock() + SETTLE_S
                    if view is not None and view.timestamp >= accept_after:
                        settling = False
            else:
                active_phase = phase if wheels != STOP else None
                if step_search is not None and phase == "逆时针搜索":
                    phase = step_search.tick(wheels, view, apply, clock)
                else:
                    if step_search is not None:
                        step_search.reset()
                    if phase == LOST_ADVANCE_PHASE and lost_forward_requested is None:
                        lost_forward_requested = clock()
                    ready = apply(wheels)
                    if phase == LOST_ADVANCE_PHASE:
                        if ready and lost_forward_at is None:
                            lost_forward_at = clock()
                        if lost_forward_at is None and clock() - lost_forward_requested >= STOP_TIMEOUT_S:
                            raise TimeoutError("失视补前进指令未能发完")
            # Preserve the movement phase across Tag/YOLO changes to avoid a stop on handoff.
            if phase == APPROACH_PHASE and view is not None and view.bridge_until is not None:
                phase = "YOLO短时续跟"
            if phase != last_log:
                detail = (f" · 距离 {view.distance_m * 100:.1f} cm · 偏角 {view.angle_deg:+.1f}°"
                          if view is not None and view.distance_m is not None else "")
                if phase == "YOLO短时续跟":
                    detail = f" · 框中心偏角 {view.angle_deg:+.1f}° · 剩余 {view.bridge_until-now:.2f}s"
                log(phase + detail)
                last_log = phase
            sleep(max(0, PERIOD_S - (clock() - cycle)))
        return False, "测试超时" if got_vision else "没有收到可测距的视觉帧，请检查相机预览"
    except SensorReadError as error:
        return False, str(error)
    finally:
        stop_and_drain(apply, clock, sleep)


def simulate(cfg, edge, *, no_edge=False):
    started = time.monotonic() + (0 if no_edge else edge["arm_confirm_s"])

    def latest():
        now = time.monotonic()
        elapsed = now - started
        if elapsed < 0.45:
            return View(now, False)
        angle = cfg["align_deg"] + 6 if elapsed < 1.2 else 0
        return View(now, True, cfg["stop_distance_m"] + max(0, 1.8 - elapsed) * 0.2, angle)

    if no_edge:
        return run_trial(cfg, edge, latest, None, None, lambda _: True)
    safe_photo = 1 - edge["rear_photo"]["active_level"]
    return run_trial(cfg, edge, latest, lambda: (65535, 65535),
                     lambda: (safe_photo, safe_photo), lambda _: True)


def main(*, follow=False):
    description = "持续跟随指定 AprilTag ID 的能量块。" if follow else __doc__
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--config", type=Path, default=Path("config/approach_test.json"))
    parser.add_argument("--edge-config", type=Path, help="默认 config/edge_stop.json")
    limit = MAX_WHEEL_SPEED if follow else MAX_APPROACH_SPEED
    parser.add_argument("--speed", type=int, help=f"本次直行的控制值（1～{limit}）")
    parser.add_argument("--no-edge", action="store_true", help="平地专项：跳过灰度、光电和台面起步检查")
    parser.add_argument("--vision-port", type=int, default=8080, help="板端相机预览的回环端口")
    if follow:
        parser.add_argument("tag_id", type=int, help="跟随目标的 AprilTag ID")
    else:
        parser.add_argument("--hardware", action="store_true", help="控制实车；默认模拟")
    args = parser.parse_args()
    if not 1 <= args.vision_port <= 65535:
        parser.error("视觉端口须在 1～65535 之间")
    trace = MotionLog("follow", "跟随") if follow else None

    def log(line):
        if trace is None:
            print(line, flush=True)
        else:
            trace.logger.info(line)

    try:
        cfg = load_config(args.config, speed_override=args.speed,
                          target_tag_id=args.tag_id if follow else None, follow=follow)
        edge = load_edge_config(args.edge_config or Path("config/edge_stop.json"), backward=not args.no_edge)
        if follow and args.edge_config is None:
            edge["drive"]["reverse"] = False  # 与实车核对过的起跑方向一致。
        mode = " · 平地测试，触边检测关闭" if args.no_edge else (
            "" if follow else " · 灰度检查关闭，保留光电触边检测")
        if follow:
            stop_distance = cfg["stop_distance_m"]
            platform_stop = "" if args.no_edge else " · IO1 和 IO2 同为 1 时停车退出"
            log(f"持续跟随 AprilTag ID {cfg['target_tag_id']} · 基础轮速 {cfg['forward_speed']}"
                f" · 差速设定上限 {cfg['turn_speed']} · {stop_distance * 100:g} cm 停车"
                f"{platform_stop}{mode}")
        else:
            log(f"直行靠近控制值 {cfg['forward_speed']}{mode}")
            if cfg["search_mode"] == "step":
                log(f"分段搜索：转动 {cfg['search_turn_s']:g} 秒，停车观察至少 {cfg['search_pause_s']:g} 秒")
        if follow or args.hardware:
            from uptech import UpTech
            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            up = UpTech()
            motor = MotorTrace(up, edge["drive"], trace.logger) if trace is not None else up
            sensors = nullcontext() if args.no_edge else gray_inputs(up, edge)
            with TargetReader(args.vision_port, cfg["target_tag_id"]) as reader, sensors as read_gray:
                read_photo = None if args.no_edge else rear_photo_input(up, edge["rear_photo"])
                read_platform_photo = platform_photo_input(up) if follow and not args.no_edge else None
                with drive_output(motor, edge) as apply:
                    if trace is not None:
                        apply = motor.wrap_apply(apply)
                    reached, reason = run_trial(cfg, edge, lambda: reader.view, read_gray if follow else None, read_photo,
                                                apply, follow=follow, read_platform_photo=read_platform_photo, log=log)
        else:
            reached, reason = simulate(cfg, edge, no_edge=args.no_edge)
        log(f"停车指令已发完 · {reason}")
        return 0 if reached else 1
    except KeyboardInterrupt:
        log("已退出")
        return 130
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError) as error:
        mode = "跟随" if follow else "靠近"
        log(f"{mode}测试结束 · {error}")
        return 1
    finally:
        if trace is not None:
            trace.close()


if __name__ == "__main__":
    raise SystemExit(main())
