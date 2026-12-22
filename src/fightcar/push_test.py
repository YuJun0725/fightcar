"""实车专项：搜块、对准靠近、直推，前光电确认触边后直接短退。"""

import argparse
from contextlib import contextmanager, nullcontext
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
from fightcar.match_log import MatchLog, TracedUpTech, latest_match_log, trace_wheels
from fightcar.platform_state import wait_state, guard_on_platform
from fightcar.front_recovery import configure_recovery, recover_front_edge
from fightcar.patrol_search import configure_patrol
from fightcar.photo_confirmation import EdgeConfirmation, read_batch
from fightcar.target_selection import LockedTargetSelector, StationaryReader
from fightcar.push_cycles import configure_cycles, run_cycles, simulate_cycles, run_with_research


def add_block_id_args(parser):
    parser.add_argument("--enemy-tag-id", type=int, help="敌方能量块 AprilTag ID，0～586，默认使用靠近配置")
    parser.add_argument("--neutral-tag-id", type=int, help="中立能量块 AprilTag ID，0～586")


def load_motion_config(path, *, speed=None, enemy_tag_id=None, neutral_tag_id=None):
    motion = approach.load_config(path, speed_override=speed, target_tag_id=enemy_tag_id)
    if neutral_tag_id is not None and (type(neutral_tag_id) is not int or not 0 <= neutral_tag_id <= 586):
        raise ValueError("中立能量块 AprilTag ID 须为 0～586 的整数")
    if neutral_tag_id == motion["target_tag_id"]:
        raise ValueError("敌方和中立能量块须使用不同的 AprilTag ID")
    motion["neutral_tag_id"] = neutral_tag_id
    return motion


def load_config(path, *, speed=None, distance_cm=None, match_protection=False):
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    configure_recovery(cfg)
    configure_cycles(cfg)
    configure_patrol(cfg)
    cfg.setdefault("target_select_frames", 3)
    cfg.setdefault("lost_forward_s", 0.0)
    cfg.setdefault("edge_pause_s", 2.0)
    cfg.setdefault("match_push_distance_m", .4)
    cfg.setdefault("match_push_centered_distance_m", .385)
    LockedTargetSelector(cfg["target_select_frames"])
    cfg.setdefault("front_confirm_ms", 50)
    EdgeConfirmation((2, 1), confirm_ms=cfg["front_confirm_ms"], log=lambda message: None)
    if speed is not None:
        cfg["push_speed"] = speed
    if distance_cm is not None:
        if match_protection:
            cfg["match_push_distance_m"] = distance_cm / 100
            cfg["match_push_centered_distance_m"] = distance_cm / 100
        else:
            cfg["push_start_distance_m"] = distance_cm / 100
    for key, low, high in (("push_speed", 1, 512), ("backoff_speed", 1, 512),
                            ("push_confirm_frames", 1, 10)):
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError(f"{key} 须为 {low}～{high} 的整数")
    for key, low, high in (("push_start_distance_m", .10, 1.), ("match_push_distance_m", .10, 1.),
                            ("match_push_centered_distance_m", .10, 1.), ("push_timeout_s", .1, 60.),
                            ("handoff_timeout_s", .3, 5.), ("backoff_s", 0., 2.), ("lost_forward_s", 0., 2.), ("edge_pause_s", 0., 10.)):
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




def run(cfg, approach_cfg, edge, latest, read_front, apply, *,
        vision_push_s=None, read_rear=None, on_push=None, clock=time.monotonic, sleep=time.sleep, log=print):
    """一次试推。比赛模式由外层保护接管触边，read_front 可为 None。"""
    vision_only = vision_push_s is not None
    if vision_only:
        if not .05 <= vision_push_s <= cfg["push_timeout_s"]:
            raise ValueError("纯视觉直推时间超出范围")
        read_front = read_rear = None
    front_hit = None
    direction = approach_cfg.get("forward_sign", 1)
    photo = cfg["front_photo"]
    confirmation = None if vision_only else EdgeConfirmation((photo["left_io"], photo["right_io"]), photo["active_level"],
                                    cfg.get("front_confirm_ms", 20), log)

    def front_edge():
        if read_front is None:
            return None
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
        log(f"触边后保持停车 {cfg['edge_pause_s']:g} 秒")
        pause_until = clock() + cfg["edge_pause_s"]
        while clock() < pause_until:
            apply(STOP)
            sleep(min(PERIOD_S, max(0, pause_until - clock())))
        recovered, result = recover_front_edge(cfg, direction, read_front, read_rear, apply,
                                               clock=clock,sleep=sleep,log=log)
        if not recovered:
            return False, result
        description = "推行结束，方块掉落未确认" if pushed else "接近途中触边，未进入推行"
        return True, description + "；" + result

    try:
        if read_front is not None:
            reason = edge_reason(read_front, photo, clock, "前")
            if reason:
                return finish_at_edge("起步前" + reason, False)
        motion_cfg = dict(approach_cfg, stop_distance_m=cfg["push_start_distance_m"], require_align_at_stop=True,
                          lost_forward_s=0. if vision_only else cfg["lost_forward_s"], patrol_search_s=cfg["patrol_search_s"])
        motion_cfg["timeout_s"] = max(motion_cfg["timeout_s"], cfg["patrol_search_s"] + 1.)
        edge_info = (f"；前IO{photo['left_io']}/IO{photo['right_io']}任一路确认触边停车短退"
                     if read_front is not None else "")
        log(f"搜块并对准靠近至中心距离{cfg['push_start_distance_m'] * 100:g}cm{edge_info}")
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
                     and now - view.timestamp <= motion_cfg.get("bridge_frame_age_s", approach.MAX_FRAME_AGE_S)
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
        duration = vision_push_s if vision_only else cfg["push_timeout_s"]
        edge_info = "，到时停车" if vision_only else ("，前光电触边停车" if read_front is not None else "")
        log(f"开始直推，控制值{cfg['push_speed']}，上限{duration:g}秒{edge_info}")
        while ready is None or clock() - ready < duration:
            if vision_only:
                view = latest()
                if view is None or not 0 <= clock()-view.timestamp <= motion_cfg.get("bridge_frame_age_s", approach.MAX_FRAME_AGE_S):
                    return False, "直推期间画面失效，停车"
            reason = front_edge()
            if reason:
                return finish_at_edge(reason, ready is not None)
            if apply(wheels) and ready is None:
                ready = clock()
                if on_push is not None:
                    on_push()
            if ready is None and clock() - requested >= STOP_TIMEOUT_S:
                raise TimeoutError("推行指令未能发完")
            sleep(PERIOD_S)
        if vision_only:
            return True, f"纯视觉定时直推 {duration:g} 秒完成，未确认方块落台"
        return False, "推行超时，未检测到前光电触边，已停止"
    except SensorReadError as error:
        return False, str(error)
    finally:
        stop_and_drain(apply, clock, sleep)


def simulate(cfg, approach_cfg, edge):
    now = [0.]
    reversing = [None]
    def sleep(dt):
        now[0] += dt
    def latest():
        stamp = now[0]
        return approach.View(stamp, False) if stamp < .3 else approach.View(stamp, True, max(.25, .8 - .5 * stamp))
    active = cfg["front_photo"]["active_level"]
    def apply(wheels):
        if wheels.left == wheels.right == -approach_cfg.get('forward_sign',1)*cfg['backoff_speed'] and reversing[0] is None:
            reversing[0] = now[0]
        return True
    return run(cfg, approach_cfg, edge, latest,
               lambda: (active if now[0] >= 2.5 and (reversing[0] is None or now[0]-reversing[0]<.2) else 1 - active, 1 - active),
               apply,
               read_rear=lambda:(cfg['rear_platform']['on_level'],)*2, clock=lambda: now[0], sleep=sleep)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/push_test.json"))
    parser.add_argument("--approach-config", type=Path, default=Path("config/approach_test.json"))
    parser.add_argument("--edge-config", type=Path, default=Path("config/edge_stop.json"))
    parser.add_argument("--speed", type=int, help="靠近速度，比赛模式也用于直推")
    parser.add_argument("--push-speed", type=int, help="独立试推使用的直推速度，1～512")
    parser.add_argument("--push-distance-cm", type=float, help="覆盖直推距离，比赛模式两档都使用该值（厘米）")
    parser.add_argument("--vision-port", type=int)
    parser.add_argument("--vision-only", action="store_true", help="平地纯视觉试推，不打开ADC或IO，无触边保护")
    parser.add_argument("--push-s", type=float, help="纯视觉直推秒数，默认0.5，不能超过push_timeout_s")
    parser.add_argument("--yolo-bridge", action="store_true",
                        help="使用融合预览续跟方块。比赛模式可在画面无块时跟车")
    parser.add_argument("--hardware", action="store_true", help="控制实车，默认仅用模拟输入")
    parser.add_argument("--platform-guard", action="store_true", help="组合入口：台上动作要求后IO4/6均在台内")
    parser.add_argument("--match-protection", action="store_true", help="比赛模式：并行监测触边和掉台")
    parser.add_argument("--loop", action="store_true", help="每轮完成后转向，再选择下一块")
    parser.add_argument("--rounds", type=int, help="循环轮数，0表示直到人工中断")
    parser.add_argument("--measure", action="store_true", help="只读前方光电，不启动电机")
    add_block_id_args(parser)
    args = parser.parse_args()
    if args.vision_only and (args.platform_guard or args.measure or args.match_protection):
        parser.error("--vision-only 与传感器测量、台面保护和比赛保护互斥")
    if args.push_s is not None and not args.vision_only:
        parser.error("--push-s 仅用于 --vision-only")
    if args.rounds is not None and not args.loop:
        parser.error("--rounds 需要 --loop")
    if args.measure and not args.hardware:
        parser.error("--measure 需要 --hardware")
    if args.match_protection and (not args.hardware or args.platform_guard or args.measure):
        parser.error("--match-protection 需要 --hardware，且须单独于 --platform-guard、--measure 使用")
    if args.vision_port is None:
        args.vision_port = 8085 if args.yolo_bridge else 8080
    if not 1 <= args.vision_port <= 65535:
        parser.error("视觉端口须在1～65535")

    trace = MatchLog.inherited()
    if trace is not None or not args.match_protection:
        return run_push(args, trace)
    path = latest_match_log()
    try:
        with MatchLog.open(path, stage="platform") as trace:
            print(f"比赛日志 · {path}", flush=True)
            trace.event("run_start", options=vars(args))
            result = None
            try:
                result = run_push(args, trace, log_output=True)
                return result
            finally:
                trace.event("run_end", exit_code=result)
    except (OSError, RuntimeError) as error:
        print(f"比赛日志或台上任务启动失败 · {error}", flush=True)
        return 1


def run_push(args, trace, *, log_output=False):
    def log(message):
        if log_output:
            trace.event("output", message=message)
        print(message, flush=True)

    try:
        cfg = load_config(args.config, speed=args.push_speed, distance_cm=args.push_distance_cm,
                          match_protection=args.match_protection)
        duration = None
        if args.vision_only:
            duration = .5 if args.push_s is None else args.push_s
            if not .05 <= duration <= cfg["push_timeout_s"]:
                parser.error("--push-s 须至少0.05秒且不超过配置的 push_timeout_s")
            print(f"纯视觉平地测试，无触边保护，定时直推 {duration:g} 秒后停车", flush=True)
        if args.rounds is not None:
            cfg["cycle_round_limit"] = args.rounds
            configure_cycles(cfg)
        motion = load_motion_config(args.approach_config, speed=args.speed,
                                    enemy_tag_id=args.enemy_tag_id, neutral_tag_id=args.neutral_tag_id)
        if args.yolo_bridge:
            options = json.loads(Path("config/block_bridge.json").read_text(encoding="utf-8-sig"))
            bridge_tag_id = options["target_tag_id"]
            if (not .05 <= options["max_frame_age_s"] <= .5 or not .01 <= options["hold_s"] <= 1.
                    or type(bridge_tag_id) is not int
                    or bridge_tag_id not in (motion["target_tag_id"], motion["neutral_tag_id"])):
                raise ValueError("请核对融合配置的目标ID、帧龄和续跟时限，目标ID须是可选块之一")
            motion.update(yolo_bridge=True, bridge_frame_age_s=options["max_frame_age_s"],
                          bridge_hold_s=options["hold_s"])
            if args.hardware and not args.measure:
                from urllib.request import urlopen
                with urlopen(f"http://127.0.0.1:{args.vision_port}/api/block-targets", timeout=2) as response:
                    initial = json.load(response)
                if (initial.get("state") != "live" or initial.get("bridge_id") != bridge_tag_id
                        or not 0 <= time.monotonic()-initial["timestamp_s"] <= .5):
                    raise RuntimeError("请检查融合预览的目标ID和新鲜画面")
                if args.match_protection:
                    print("YOLO短时续跟已启用，切换直推状态需要有效Tag测距", flush=True)
                else:
                    print("YOLO短时续跟已启用，推行前仍需真实Tag复核", flush=True)
        edge = load_edge_config(args.edge_config, backward=args.match_protection)
        front = cfg["front_photo"]
        if not args.vision_only and not args.match_protection:
            print("前触边恢复：后方两路确认台内才分段后退，停车后检查前方")
        if not args.hardware:
            print("模拟输入，不连接硬件")
            def demo_run(*a, **kw):
                if args.vision_only:
                    return run(*a, vision_push_s=duration, **kw)
                return run(*a, read_rear=lambda: (cfg["rear_platform"]["on_level"],)*2, **kw)
            if args.vision_only or args.loop:
                demo = cfg if args.loop else dict(cfg, cycle_round_limit=1)
                completed, reason = simulate_cycles(demo, motion, edge, demo_run, vision_only=args.vision_only)
            else:
                completed, reason = simulate(cfg, motion, edge)
        else:
            from uptech import UpTech
            for sig in (signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, interrupt)
            up = UpTech()
            if trace is not None:
                up = TracedUpTech(up, trace)
            with (nullcontext() if args.vision_only else gray_inputs(up, edge)):
                read_front = read_rear = None
                if not args.vision_only:
                    read_front = lambda: read_batch(up, (front["left_io"], front["right_io"]))
                    rear = cfg["rear_platform"]
                    read_rear = lambda: read_batch(up, (rear["left_io"], rear["right_io"]))
                    if not args.match_protection:
                        rear_photo_input(up, front)
                        rear_photo_input(up, rear)
                def round_run(*a, **kw):
                    return run(*a, vision_push_s=duration, read_rear=read_rear, **kw)
                if args.measure:
                    while True:
                        f = sample_pair(read_front, time.monotonic, "前光电", 1)
                        b = sample_pair(read_rear,time.monotonic,"后方台内光电",1)
                        print(f"前 IO{front['left_io']}/{front['right_io']}={f}；后 IO{rear['left_io']}/{rear['right_io']}={b}（均{rear['on_level']}为台内）", flush=True)
                        time.sleep(.2)
                if args.platform_guard and wait_state(read_rear,on_level=rear['on_level'])!='on':
                    raise RuntimeError('后光电未确认台上，未启动推块')
                @contextmanager
                def output():
                    with drive_output(up,edge) as raw_apply:
                        yield guard_on_platform(raw_apply,read_rear,rear['on_level'],confirm_ms=cfg['rear_confirm_ms']) if args.platform_guard else raw_apply
                def reader_factory(after, excluded):
                    age = motion.get("bridge_frame_age_s", approach.MAX_FRAME_AGE_S)
                    selector = LockedTargetSelector(cfg["target_select_frames"], exclude_ids=excluded, max_age_s=age,
                                                    not_before=after, log=log)
                    return StationaryReader(approach.TargetReader(args.vision_port, motion["target_tag_id"],
                                                                   neutral_tag_id=motion["neutral_tag_id"],
                                                                   selector=selector, yolo_bridge=args.yolo_bridge, trace=trace),
                                            settle_s=approach.SETTLE_S, max_age_s=age,
                                            enabled=motion.get("search_mode", "step") == "step")
                if args.match_protection:
                    from fightcar.edge_detection_and_recovery import FRONT_CHANNELS
                    from fightcar.match_platform import run_platform, PLATFORM_DROPPED
                    from fightcar.match_push import PushTask

                    rear_photo_input(up, dict(zip(("left_io", "right_io"), FRONT_CHANNELS)))
                    rear_photo_input(up, edge["rear_photo"])

                    limit = cfg['cycle_round_limit'] if args.loop else 1
                    clock = time.monotonic
                    if trace is not None:
                        trace.event("platform_config", push=cfg, motion=motion, edge=edge)
                    with drive_output(up, edge) as apply, reader_factory(clock(), ()) as reader:
                        if trace is not None:
                            apply = trace_wheels(apply, trace)
                        task = PushTask(cfg, motion, reader, apply, clock, log=log, trace=trace)
                        protection = dict(edge, speed=cfg["backoff_speed"])
                        completed, reason = run_platform(up, protection, apply, task, limit=limit,
                                                         clock=clock, log=log, trace=trace)
                    if completed is None:
                        log("停车结束 · " + reason)
                        return PLATFORM_DROPPED
                elif args.loop:
                    with output() as apply:
                        completed, reason = run_cycles(cfg, motion, edge, read_front, apply, reader_factory, round_run,
                                                       log=lambda message: print(message, flush=True))
                else:
                    with output() as apply:
                        completed, reason, _ = run_with_research(
                            cfg, motion, edge, read_front, apply, reader_factory, round_run,
                            log=lambda message: print(message, flush=True))
        log("停车结束 · " + reason)
        return 0 if completed else 1
    except KeyboardInterrupt:
        log("已退出")
        return 130
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, ImportError) as error:
        log("推块测试结束 · " + str(error))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
