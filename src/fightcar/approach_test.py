"""实车专项：可先定时冲台，再搜索、对准能量块并靠近至设定距离。"""

import argparse
from contextlib import nullcontext
from dataclasses import dataclass
import http.client
import json
import math
from pathlib import Path
import signal
import threading
import time
from typing import Optional

from fightcar.control.drive import drive_output
from fightcar.edge_stop import (
    PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, gray_inputs, interrupt,
    load as load_edge_config, photo_edge, photo_input, stop_and_drain,
)
from fightcar.models import WheelCommand


MAX_FRAME_AGE_S = 0.30
SETTLE_S = 0.12
MAX_STEER_FRACTION = 0.35
APPROACH_PHASE = "靠近方块"
LOST_ADVANCE_PHASE = "目标中心暂失·补前进"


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
                and clock() - view.timestamp <= MAX_FRAME_AGE_S):
            self.reset()
        return "分段搜索·停车观察"


@dataclass(frozen=True)
class View:
    timestamp: float
    seen: bool
    distance_m: Optional[float] = None
    angle_deg: float = 0.0


def load_config(path, *, speed_override=None, climb_time_override=None, search_mode=None):
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    if search_mode is not None:
        cfg["search_mode"] = search_mode
    configure_search(cfg)
    cfg.setdefault("forward_sign", 1)
    if type(cfg["forward_sign"]) is not int or cfg["forward_sign"] not in (-1, 1):
        raise ValueError("forward_sign 须为 1 或 -1，只调整靠近的前后方向")
    cfg.setdefault("climb_speed", 1023)
    cfg.setdefault("climb_s", 3.0)
    cfg.setdefault("steer_deadband_deg", 2.0)
    cfg.setdefault("steer_realign_deg", 20.0)
    cfg.setdefault("steer_gain", 8.0)
    cfg.setdefault("steer_acquire_deg", cfg["align_deg"])
    if speed_override is not None:
        cfg["forward_speed"] = speed_override
    if climb_time_override is not None:
        cfg["climb_s"] = climb_time_override
    for key, low, high in (
        ("target_tag_id", 0, 586), ("search_speed", 1, 512), ("turn_speed", 1, 512),
        ("forward_speed", 1, 512), ("climb_speed", 1, 1023),
    ):
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError(f"{key} 须为 {low}～{high} 的整数")
    for key, low, high in (
        ("stop_distance_m", 0.20, 3.0), ("align_deg", 1.0, 20.0),
        ("timeout_s", 1.0, 60.0), ("lost_timeout_s", MAX_FRAME_AGE_S, 10.0),
        ("climb_s", 0.1, 4.0),
        ("steer_deadband_deg", 0.0, 10.0), ("steer_realign_deg", 1.0, 45.0),
        ("steer_gain", 0.1, 50.0),
        ("steer_acquire_deg", 1.0, 45.0),
    ):
        value = cfg[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} 须在 {low}～{high} 之间")
    if cfg["steer_realign_deg"] < max(cfg["align_deg"], cfg["steer_deadband_deg"]):
        raise ValueError("steer_realign_deg 须不小于 align_deg 和 steer_deadband_deg")
    if not cfg["align_deg"] <= cfg["steer_acquire_deg"] <= cfg["steer_realign_deg"]:
        raise ValueError("需满足 align_deg ≤ steer_acquire_deg ≤ steer_realign_deg")
    return cfg


def parse_view(record, tag_id):
    if (record["state"] != "live" or record["pose_status"] != "ready"
            or not record["center_geometry"]):
        return None
    stamp = record["timestamp_s"]
    if type(stamp) not in (int, float) or not math.isfinite(stamp):
        return None
    matches = [p for p in record["blocks"] if tag_id in p["tag_ids"]]
    if len(matches) != 1:
        return View(stamp, bool(matches) or any(tag["id"] == tag_id for tag in record["tags"]))
    target = matches[0]
    x, y, z = target["xyz_m"]
    raw_distance = target["raw_distance_m"]
    if (not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, z, raw_distance))
            or z <= 0 or raw_distance <= 0):
        return View(stamp, True)
    return View(stamp, True, min(math.hypot(x, y, z), raw_distance), math.degrees(math.atan2(x, z)))


class TargetReader:
    """后台读取板端回环接口，控制循环只读取最近一次观测。"""

    def __init__(self, port, tag_id, *, selector=None):
        self.port, self.tag_id = port, tag_id
        self.selector = selector
        self.view = None
        self.stopping = threading.Event()
        self.worker = threading.Thread(target=self.poll, daemon=True)

    def poll(self):
        while not self.stopping.is_set():
            client = http.client.HTTPConnection("127.0.0.1", self.port, timeout=0.20)
            try:
                client.request("GET", "/api/targets")
                response = client.getresponse()
                if response.status == 200:
                    record = json.loads(response.read(65536))
                    if self.selector is not None:
                        record = self.selector.select(record, self.tag_id)
                    self.view = parse_view(record, self.tag_id)
                else:
                    self.view = None
            except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError):
                self.view = None
            finally:
                client.close()
            self.stopping.wait(0.05)

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *exc):
        self.stopping.set()
        self.worker.join(0.3)


def movement(view, last_seen, cfg, *, approaching=False):
    if view is None:
        return "等待新鲜视觉帧", STOP
    if view.distance_m is None:
        if view.seen or last_seen is not None:
            return "暂未得到目标中心，停车", STOP
        speed = cfg["search_speed"]
        # 实车上原先的负左、正右指令使车顺时针转。
        return "逆时针搜索", WheelCommand(speed, -speed)
    if (view.distance_m <= cfg["stop_distance_m"]
            and (not cfg.get("require_align_at_stop", False) or abs(view.angle_deg) <= cfg["align_deg"])):
        return "达到目标距离", STOP
    angle = view.angle_deg
    alignment_limit = cfg["steer_realign_deg"] if approaching else cfg.get("steer_acquire_deg", cfg["align_deg"])
    if cfg.get("require_align_at_stop", False) and view.distance_m <= cfg["stop_distance_m"]:
        alignment_limit = cfg["align_deg"]
    if abs(angle) > alignment_limit:
        turn = cfg["turn_speed"] if angle > 0 else -cfg["turn_speed"]
        # 按实车反馈修正相机偏角到两侧轮速的符号。
        phase = "右转对准" if turn > 0 else "左转对准"
        return phase, WheelCommand(-turn, turn)
    speed = cfg["forward_speed"]
    error = max(0.0, abs(angle) - cfg["steer_deadband_deg"])
    trim = round(min(speed * MAX_STEER_FRACTION, cfg["steer_gain"] * error))
    # 差速沿用原地对准的方向映射，靠近时两轮都保持前进。
    wheels = WheelCommand(speed - trim, speed) if angle > 0 else WheelCommand(speed, speed - trim)
    if cfg.get("forward_sign", 1) == -1:
        # 只翻转平移分量，保留左右转向分量；不改搜索、原地对准或共享底盘。
        wheels = WheelCommand(-wheels.right, -wheels.left)
    return APPROACH_PHASE, wheels


def timed_climb(cfg, apply, clock, sleep, log):
    """车尾先行，两轮冲台指令发完后开始计时。"""
    speed = cfg["climb_speed"]
    wheels = WheelCommand(-speed, -speed)
    log(f"车尾先冲台 · 控制值 {speed} · {cfg['climb_s']:g} 秒")
    deadline = clock() + STOP_TIMEOUT_S
    finish = None
    while True:
        cycle = clock()
        if finish is not None and cycle >= finish:
            break
        if finish is None and cycle >= deadline:
            raise TimeoutError("两路冲台指令未在时限内发完")
        if apply(wheels) and finish is None:
            finish = clock() + cfg["climb_s"]
        sleep(max(0, PERIOD_S - (clock() - cycle)))
    stop_and_drain(apply, clock, sleep)
    ready_after = clock() + SETTLE_S
    log("冲台计时结束，停车后进入搜块")
    return ready_after


def run_trial(cfg, edge, latest, read_gray, read_photo, apply, *,
              read_front_photo=None, climb_first=False, clock=time.monotonic, sleep=time.sleep, log=print):
    # read_gray 参数保留兼容旧调用；靠近专项不再采集或判断灰度。

    def rear_edge():
        if read_photo is not None:
            return photo_edge(read_photo, edge["rear_photo"], clock, "后")

    def front_edge():
        if read_front_photo is not None:
            return photo_edge(read_front_photo, edge["front_photo"], clock, "前")

    active_phase = None
    settling, accept_after = False, None
    last_seen, last_log = None, None
    got_vision = False
    lost_forward_s = cfg.get("lost_forward_s", 0.0)
    lost_forward_at = lost_forward_requested = None
    step_search = StepSearch(cfg) if cfg.get("search_mode", "step") == "step" else None
    try:
        frames_after = float("-inf")
        if climb_first:
            frames_after = timed_climb(cfg, apply, clock, sleep, log)
        started = clock()
        search_elapsed, search_clock = 0., started
        while clock() - started < cfg["timeout_s"]:
            cycle = clock()
            reason = front_edge() or rear_edge()
            if reason:
                return False, reason

            view = latest()
            now = clock()
            if view is not None and (view.timestamp < frames_after
                                     or not 0 <= now - view.timestamp <= MAX_FRAME_AGE_S):
                view = None
            got_vision |= view is not None
            phase, wheels = movement(view, last_seen, cfg, approaching=active_phase == APPROACH_PHASE)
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

            if active_phase is not None and phase != active_phase:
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
            if phase != last_log:
                detail = (f" · 距离 {view.distance_m * 100:.1f} cm · 偏角 {view.angle_deg:+.1f}°"
                          if view is not None and view.distance_m is not None else "")
                log(phase + detail)
                last_log = phase
            sleep(max(0, PERIOD_S - (clock() - cycle)))
        return False, "测试超时" if got_vision else "没有收到可测距的视觉帧，请检查相机预览"
    except SensorReadError as error:
        return False, str(error)
    finally:
        stop_and_drain(apply, clock, sleep)


def simulate(cfg, edge, *, no_edge=False, climb_first=False):
    preparation = cfg["climb_s"] + SETTLE_S if climb_first else 0
    started = time.monotonic() + preparation

    def latest():
        now = time.monotonic()
        elapsed = now - started
        if elapsed < 0.45:
            return View(now, False)
        angle = cfg["align_deg"] + 6 if elapsed < 1.2 else 0
        return View(now, True, cfg["stop_distance_m"] + max(0, 1.8 - elapsed) * 0.2, angle)

    if no_edge:
        return run_trial(cfg, edge, latest, None, None, lambda _: True, climb_first=climb_first)
    safe_photo = 1 - edge["rear_photo"]["active_level"]
    front_photo = edge.get("front_photo")
    front_safe = 1 - front_photo["active_level"] if front_photo else None
    return run_trial(cfg, edge, latest, None,
                     lambda: (safe_photo, safe_photo), lambda _: True,
                     read_front_photo=(lambda: (front_safe, front_safe)) if front_photo else None,
                     climb_first=climb_first)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/approach_test.json"))
    parser.add_argument("--edge-config", type=Path, default=Path("config/edge_stop.json"))
    parser.add_argument("--speed", type=int, help="本次靠近控制值上限（1～512）")
    parser.add_argument("--search-mode", choices=("step", "continuous"),
                        help="搜索方式：step分段转停，continuous连续旋转；默认读取配置")
    parser.add_argument("--climb-first", action="store_true", help="从台下车尾朝台阶的位置先定时冲台")
    parser.add_argument("--climb-s", type=float, help="覆盖本次冲台时长，默认 3 秒")
    parser.add_argument("--no-edge", action="store_true", help="平地专项：关闭光电触边检测；灰度默认不参与")
    parser.add_argument("--vision-port", type=int, default=8080, help="板端相机预览的回环端口")
    parser.add_argument("--hardware", action="store_true", help="控制实车；默认模拟")
    args = parser.parse_args()
    if not 1 <= args.vision_port <= 65535:
        parser.error("视觉端口须在 1～65535 之间")
    if args.climb_s is not None and not args.climb_first:
        parser.error("--climb-s 需要与 --climb-first 同用")
    try:
        cfg = load_config(args.config, speed_override=args.speed, climb_time_override=args.climb_s,
                          search_mode=args.search_mode)
        edge = load_edge_config(args.edge_config, backward=not args.no_edge)
        mode = " · 平地测试，触边检测关闭" if args.no_edge else " · 灰度检查关闭，保留光电触边检测"
        print(f"靠近控制值上限 {cfg['forward_speed']}{mode}", flush=True)
        if cfg["search_mode"] == "step":
            print(f"分段搜索：转动 {cfg['search_turn_s']:g} 秒，停车观察至少 {cfg['search_pause_s']:g} 秒", flush=True)
        else:
            print("连续旋转搜索", flush=True)
        if args.hardware:
            from uptech import UpTech
            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            up = UpTech()
            # 光电与 ADC 共用接口，只打开接口，不调用返回的灰度读取函数。
            sensors = nullcontext() if args.no_edge else gray_inputs(up, edge)
            with TargetReader(args.vision_port, cfg["target_tag_id"]) as reader, sensors:
                read_photo = None if args.no_edge else photo_input(up, edge["rear_photo"])
                front_photo = None if args.no_edge else edge.get("front_photo")
                read_front_photo = photo_input(up, front_photo) if front_photo else None
                with drive_output(up, edge) as apply:
                    reached, reason = run_trial(cfg, edge, lambda: reader.view, None, read_photo,
                                                apply, read_front_photo=read_front_photo,
                                                climb_first=args.climb_first,
                                                log=lambda line: print(line, flush=True))
        else:
            reached, reason = simulate(cfg, edge, no_edge=args.no_edge, climb_first=args.climb_first)
        print(f"停车指令已发完 · {reason}")
        return 0 if reached else 1
    except KeyboardInterrupt:
        print("已退出")
        return 130
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError) as error:
        print(f"靠近测试结束 · {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
