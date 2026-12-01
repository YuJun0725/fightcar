"""实车专项：搜块、对准靠近、直推，向触边一侧转动，双前光电确认后短退。"""

import argparse
import json
import math
from pathlib import Path
import signal
import time

from fightcar import approach_test as approach
from fightcar.control.drive import drive_output
from fightcar.edge_stop import (
    PERIOD_S, STOP, STOP_TIMEOUT_S, SensorReadError, gray_inputs, interrupt,
    load as load_edge_config, rear_photo_input, sample_pair, stop_and_drain,
)
from fightcar.models import WheelCommand
from fightcar.photo_confirmation import EdgeConfirmation, read_batch


EDGE_TURN_SPEED = 500
EDGE_TURN_TIMEOUT_S = 2.0


def load_config(path, *, speed=None, distance_cm=None):
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    cfg.setdefault("front_confirm_ms", 50)
    EdgeConfirmation((2, 1), confirm_ms=cfg["front_confirm_ms"], log=lambda message: None)
    if speed is not None:
        cfg["push_speed"] = speed
    if distance_cm is not None:
        cfg["push_start_distance_m"] = distance_cm / 100
    for key, low, high in (("push_speed", 1, 512), ("backoff_speed", 1, 512),
                            ("push_confirm_frames", 1, 10)):
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError(f"{key} 须为 {low}～{high} 的整数")
    for key, low, high in (("push_start_distance_m", .10, 1.), ("push_timeout_s", .1, 60.),
                            ("handoff_timeout_s", .3, 5.), ("backoff_s", 0., 2.)):
        value = cfg[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} 须在 {low}～{high} 之间")
    photo = cfg["front_photo"]
    for key in ("left_io", "right_io"):
        if type(photo[key]) is not int or not 0 <= photo[key] <= 7:
            raise ValueError(f"front_photo.{key} 须为 IO0～7")
    if photo["left_io"] == photo["right_io"] or type(photo["active_level"]) is not int or photo["active_level"] not in (0, 1):
        raise ValueError("两个前光电须用不同通道，触发电平须为0或1")
    return cfg


def edge_reason(read, photo, clock, label, confirmation=None):
    levels = sample_pair(read, clock, label + "光电", 1)
    active = photo["active_level"]
    if confirmation is None:
        hit = active in levels
    else:
        hit = confirmation.update(levels, clock()) or levels == (active, active)
    if hit:
        return (f"{label}光电触边：左 IO{photo['left_io']}={levels[0]}，"
                f"右 IO{photo['right_io']}={levels[1]}")
    return None


def backoff(cfg, direction, apply, *, clock, sleep, log):
    """从两路命令发完计时短退，不读取后方光电。"""
    if cfg["backoff_s"] == 0:
        return "已关闭触边后短退"
    speed = -direction * cfg["backoff_speed"]
    wheels = WheelCommand(speed, speed)
    requested, ready = clock(), None
    while ready is None or clock() - ready < cfg["backoff_s"]:
        if apply(wheels) and ready is None:
            ready = clock()
            log(f"短退：控制值{cfg['backoff_speed']}，持续{cfg['backoff_s']:g}秒")
        if ready is None and clock() - requested >= STOP_TIMEOUT_S:
            raise TimeoutError("后退指令未能发完")
        sleep(PERIOD_S)
    stop_and_drain(apply, clock, sleep)
    return "短退完成"


def align_at_edge(cfg, read_front, apply, *, clock, sleep, log):
    active = cfg["front_photo"]["active_level"]
    confirm_s = cfg["front_confirm_ms"] / 1000
    deadline = clock() + EDGE_TURN_TIMEOUT_S
    both_since = None
    last_side = None
    while clock() < deadline:
        left, right = sample_pair(read_front, clock, "前光电", 1)
        if left == right:
            if left != active:
                return False, "两路前光电均已回到台内，停车结束"
            if both_since is None:
                stop_and_drain(apply, clock, sleep)
                both_since = clock()
                last_side = None
            elif clock() - both_since >= confirm_s:
                return True, "两路前光电均已确认触边"
        else:
            both_since = None
            side = "左" if left == active else "右"
            if side != last_side:
                log(f"{side}前光电触边，向{side}转")
                last_side = side
            # 沿用 approach_test 的逆时针轮速约定：左正、右负。
            speed = EDGE_TURN_SPEED if left == active else -EDGE_TURN_SPEED
            apply(WheelCommand(speed, -speed))
        sleep(PERIOD_S)
    return False, "触边转向超时，停车结束"


def run(cfg, approach_cfg, edge, latest, read_front, apply, *,
        clock=time.monotonic, sleep=time.sleep, log=print):
    """一次试推；返回流程结果，不将触边声明为已确认得分。"""
    front_hit = None
    direction = approach_cfg.get("forward_sign", 1)
    photo = cfg["front_photo"]
    confirmation = EdgeConfirmation((photo["left_io"], photo["right_io"]), photo["active_level"],
                                    cfg.get("front_confirm_ms", 20), log)

    def front_edge():
        return edge_reason(read_front, cfg["front_photo"], clock, "前", confirmation)

    def protected_latest():
        nonlocal front_hit
        front_hit = front_edge()
        if front_hit:
            raise SensorReadError(front_hit)
        return latest()

    def finish_at_edge(reason, pushed):
        stop_and_drain(apply, clock, sleep)
        log(reason + "，停车指令已发完")
        aligned, message = align_at_edge(cfg, read_front, apply,
                                         clock=clock, sleep=sleep, log=log)
        if not aligned:
            return False, message
        log(message)
        result = backoff(cfg, direction, apply, clock=clock, sleep=sleep, log=log)
        description = "推行结束，方块掉落未确认" if pushed else "接近途中触边，未进入推行"
        return pushed, description + "；" + result

    try:
        reason = edge_reason(read_front, cfg["front_photo"], clock, "前")
        if reason:
            return False, "起步前" + reason + "；两路前光电均在台内才起步"
        motion_cfg = dict(approach_cfg, stop_distance_m=cfg["push_start_distance_m"], require_align_at_stop=True)
        photo = cfg["front_photo"]
        log(f"搜块并对准靠近至中心距离{cfg['push_start_distance_m'] * 100:g}cm；"
            f"前IO{photo['left_io']}/IO{photo['right_io']}单侧触边转向，双侧触边停车短退")
        reached, reason = approach.run_trial(
            motion_cfg, edge, protected_latest, None, None, apply,
            clock=clock, sleep=sleep, log=log)
        if not reached:
            return finish_at_edge(front_hit, False) if front_hit else (False, reason)

        # 只在停稳后重新确认目标，随后允许 Tag 在贴近推行时离开画面。
        stop_and_drain(apply, clock, sleep)
        after = clock() + approach.SETTLE_S
        deadline = clock() + cfg["handoff_timeout_s"]
        count, last_stamp = 0, None
        log("推行前停车复核：等待停稳后的近距、已对准目标")
        while clock() < deadline:
            reason = front_edge()
            if reason:
                return finish_at_edge(reason, False)
            view = latest()
            now = clock()
            valid = (view is not None and after <= view.timestamp <= now
                     and now - view.timestamp <= approach.MAX_FRAME_AGE_S
                     and view.distance_m is not None
                     and view.distance_m <= cfg["push_start_distance_m"] + .02
                     and abs(view.angle_deg) <= motion_cfg["align_deg"])
            if valid:
                if view.timestamp != last_stamp:
                    count += 1
                    last_stamp = view.timestamp
            else:
                count = 0
                last_stamp = None
            if count >= cfg["push_confirm_frames"]:
                break
            apply(STOP)
            sleep(PERIOD_S)
        else:
            return False, "停稳后未重新确认近距且已对准的方块，未开始推行"

        speed = direction * cfg["push_speed"]
        wheels = WheelCommand(speed, speed)
        requested, ready = clock(), None
        log(f"开始直推：控制值{cfg['push_speed']}，上限{cfg['push_timeout_s']:g}秒；前光电触边停车")
        while ready is None or clock() - ready < cfg["push_timeout_s"]:
            reason = front_edge()
            if reason:
                return finish_at_edge(reason, ready is not None)
            if apply(wheels) and ready is None:
                ready = clock()
            if ready is None and clock() - requested >= STOP_TIMEOUT_S:
                raise TimeoutError("推行指令未能发完")
            sleep(PERIOD_S)
        return False, "推行超时，未检测到前光电触边，已停止"
    except SensorReadError as error:
        return False, str(error)
    finally:
        stop_and_drain(apply, clock, sleep)


def simulate(cfg, approach_cfg, edge):
    now = [0.]
    def sleep(dt):
        now[0] += dt
    def latest():
        stamp = now[0]
        return approach.View(stamp, False) if stamp < .3 else approach.View(stamp, True, max(cfg["push_start_distance_m"], .8 - .5 * stamp))
    active = cfg["front_photo"]["active_level"]
    return run(cfg, approach_cfg, edge, latest,
               lambda: (active if now[0] >= 2.5 else 1 - active,
                        active if now[0] >= 2.9 else 1 - active),
               lambda wheels: True,
               clock=lambda: now[0], sleep=sleep)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/push_test.json"))
    parser.add_argument("--approach-config", type=Path, default=Path("config/approach_test.json"))
    parser.add_argument("--edge-config", type=Path, default=Path("config/edge_stop.json"))
    parser.add_argument("--speed", type=int, help="靠近速度")
    parser.add_argument("--push-speed", type=int, help="直推速度，1～512")
    parser.add_argument("--push-distance-cm", type=float, help="切换推行的相机到方块中心距离，厘米")
    parser.add_argument("--vision-port", type=int, default=8080)
    parser.add_argument("--hardware", action="store_true", help="控制实车，默认仅用模拟输入")
    parser.add_argument("--measure", action="store_true", help="只读前方光电，不启动电机")
    args = parser.parse_args()
    if args.measure and not args.hardware:
        parser.error("--measure 需要 --hardware")
    if not 1 <= args.vision_port <= 65535:
        parser.error("视觉端口须在1～65535")
    try:
        cfg = load_config(args.config, speed=args.push_speed, distance_cm=args.push_distance_cm)
        motion = approach.load_config(args.approach_config, speed_override=args.speed)
        edge = load_edge_config(args.edge_config)
        front = cfg["front_photo"]
        print("后方触边检查已关闭；短退按配置时长结束")
        if not args.hardware:
            print("模拟输入，不连接硬件")
            completed, reason = simulate(cfg, motion, edge)
        else:
            from uptech import UpTech
            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            up = UpTech()
            # 仅打开共用 ADC/IO 接口，始终不调用灰度读取函数。
            with gray_inputs(up, edge):
                rear_photo_input(up, front)  # 只初始化两路输入，读数统一走批量接口。
                read_front = lambda: read_batch(up, (front["left_io"], front["right_io"]))
                if args.measure:
                    while True:
                        f = sample_pair(read_front, time.monotonic, "前光电", 1)
                        print(f"前 IO{front['left_io']}/{front['right_io']}={f}", flush=True)
                        time.sleep(.2)
                with approach.TargetReader(args.vision_port, motion["target_tag_id"]) as reader:
                    with drive_output(up, edge) as apply:
                        completed, reason = run(cfg, motion, edge, lambda: reader.view, read_front, apply,
                                                log=lambda message: print(message, flush=True))
        print("停车结束 · " + reason)
        return 0 if completed else 1
    except KeyboardInterrupt:
        print("已退出")
        return 130
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, ImportError) as error:
        print("推块测试结束 · " + str(error))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
