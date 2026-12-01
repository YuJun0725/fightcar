"""单轮推块的外层循环：确认退回、定时转向、用新相机流重新选块。"""
import math
import time
from types import SimpleNamespace

from fightcar.approach_test import View, SETTLE_S
from fightcar.edge_stop import PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, stop_and_drain
from fightcar.models import WheelCommand
from fightcar.patrol_search import patrol_step


def configure_cycles(cfg):
    defaults = dict(cycle_turn_speed=360, cycle_turn_s=1.0, cycle_turn_direction=1, cycle_round_limit=0)
    for key, value in defaults.items():
        cfg.setdefault(key, value)
    for key, low, high in (("cycle_turn_speed", 1, 512), ("cycle_round_limit", 0, 1000)):
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError(f"{key} 须为{low}～{high}的整数")
    if type(cfg["cycle_turn_direction"]) is not int or cfg["cycle_turn_direction"] not in (-1, 1):
        raise ValueError("cycle_turn_direction 须为1或-1")
    for key, low, high in (("cycle_turn_s", .1, 5.),):
        v = cfg[key]
        if type(v) not in (int, float) or not math.isfinite(v) or not low <= v <= high:
            raise ValueError(f"{key} 须在{low}～{high}秒之间")


def turn_for_next(cfg, read_front, apply, clock, sleep, log):
    stop_and_drain(apply, clock, sleep)
    speed = cfg["cycle_turn_speed"] * cfg["cycle_turn_direction"]
    wheels = WheelCommand(speed, -speed)
    requested, ready = clock(), None
    log(f"换方向：转向控制值{speed}，持续{cfg['cycle_turn_s']:g}秒；期间暂停触边检查")
    while ready is None or clock() - ready < cfg["cycle_turn_s"]:
        if apply(wheels) and ready is None:
            ready = clock()
        if ready is None and clock() - requested >= STOP_TIMEOUT_S:
            raise TimeoutError("轮间转向指令未能发完")
        sleep(PERIOD_S)
    stop_and_drain(apply, clock, sleep)
    sleep(SETTLE_S)
    log("定时转向结束，下一轮搜块时恢复前光电检查")


def run_with_research(cfg, motion, edge, read_front, apply, reader_factory, run_round, *,
                      not_before=None, excluded=(), clock=time.monotonic, sleep=time.sleep, log=print):
    """确认失视后关闭旧读取器、清锁并重新搜索；其它异常仍返回上层。"""
    after = clock() if not_before is None else not_before
    retry = 0
    recoverable = {"目标丢失超时", "停稳后未重新确认近距且已对准的方块，未开始推行"}
    while True:
        try:
            with reader_factory(after, excluded) as reader:
                if (retry or cfg.get("patrol_search_s", 0)>0) and hasattr(reader.selector, "enable_research"):
                    reader.selector.enable_research()
                round_apply = reader.wrap_apply(apply, clock=clock) if hasattr(reader, "wrap_apply") else apply
                completed, reason = run_round(cfg, motion, edge, lambda: reader.view, read_front, round_apply,
                                              clock=clock, sleep=sleep, log=log)
                target_id = reader.selector.locked_id
                relocated = False
                if not completed and (reason == "搜索未发现方块" or reason.startswith("起步前前光电触边")):
                    recover_only = reason.startswith("起步前前光电触边")
                    relocated, reason = patrol_step(cfg, motion, read_front, lambda: reader.view, round_apply,
                                                    recover_only=recover_only, clock=clock,sleep=sleep,log=log)
        finally:
            stop_and_drain(apply, clock, sleep)
        if completed or (not relocated and reason not in recoverable):
            return completed, reason, target_id
        retry += 1
        search = "分段搜索" if motion.get("search_mode", "step") == "step" else "连续旋转搜索"
        log((reason if relocated else "确认目标中心丢失，解除锁定") + f"，重新{search}（本轮第{retry}次）")
        sleep(SETTLE_S)
        after = clock()


def run_cycles(cfg, motion, edge, read_front, apply, reader_factory, run_round, *,
               clock=time.monotonic, sleep=time.sleep, log=print):
    """每轮新建目标读取器，避免跨线程重置选择器或复用上一轮图像。"""
    finished, excluded = 0, set()
    not_before = clock()
    try:
        while True:
            log(f"开始第{finished + 1}轮：重新选择并锁定方块")
            completed, reason, target_id = run_with_research(
                cfg, motion, edge, read_front, apply, reader_factory, run_round,
                not_before=not_before, excluded=excluded, clock=clock, sleep=sleep, log=log)
            if not completed:
                return False, f"第{finished + 1}轮中止：{reason}"
            finished += 1
            if target_id:
                excluded.add(target_id)
            log(f"完成第{finished}轮触边处理（落台未确认） · {reason}")
            if cfg["cycle_round_limit"] and finished >= cfg["cycle_round_limit"]:
                return True, f"已完成{finished}轮触边处理"
            turn_for_next(cfg, read_front, apply, clock, sleep, log)
            # 下一轮不接受转动期间或上一轮缓存的画面。
            not_before = clock()
    except SensorReadError as error:
        return False, f"完成{finished}轮后停止：{error}"
    finally:
        stop_and_drain(apply, clock, sleep)


def simulate_cycles(cfg, motion, edge, run_round):
    now, start = [0.], [0.]
    number = [0]
    class Reader:
        def __init__(self):
            self.selector = SimpleNamespace(locked_id=f"instance:simulate:{number[0]}")
        def __enter__(self): return self
        def __exit__(self, *exc): pass
        @property
        def view(self):
            t = now[0] - start[0]
            return View(now[0], False) if t < .3 else View(now[0], True, max(cfg["push_start_distance_m"], .8 - .5 * t))
    def factory(not_before, excluded):
        start[0] = now[0]
        number[0] += 1
        return Reader()
    def read_front():
        active = cfg["front_photo"]["active_level"]
        level = active if 2.5 <= now[0] - start[0] < 2.9 else 1 - active
        return level, level
    def sleep(dt): now[0] += dt
    demo = dict(cfg, cycle_round_limit=cfg["cycle_round_limit"] or 2)
    return run_cycles(demo, motion, edge, read_front, lambda wheels: True, factory, run_round,
                      clock=lambda: now[0], sleep=sleep)
