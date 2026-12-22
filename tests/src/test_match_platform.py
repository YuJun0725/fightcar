"""Exercise command ownership and re-entry without opening real hardware."""

from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from fightcar.edge_stop import STOP
from board.drop_detection_and_recovery import PlatformState
from fightcar.approach_test import load_config as load_approach_config, parse_view
from fightcar.edge_detection_and_recovery import EdgeRecoveryController, EdgeSample
from fightcar.match_platform import PLATFORM_DROPPED, run_platform
from fightcar.match_push import PushPhase, PushTask
from fightcar.match_run import run_flow
from fightcar.models import WheelCommand
from fightcar.push_test import load_config as load_push_config
from fightcar.target_selection import LockedTargetSelector, StationaryReader


FORWARD = WheelCommand(300, 300)
REVERSE = WheelCommand(-450, -450)
APPROACH_FORWARD = WheelCommand(450, 450)


class FakePlatform:
    def __init__(self, *, falls=False, side="front"):
        self.ms = 0
        self.hit_at = None
        self.falls = falls
        self.side = side
        self.commands = []

    def clock(self):
        return self.ms / 1000

    def sleep(self, seconds):
        self.ms += max(1, round(seconds * 1000))
        if self.ms > 4000:
            raise AssertionError("platform run did not finish")

    def ADC_Get_All_Channel(self):
        value = 700
        if self.falls and self.hit_at is not None:
            age = self.ms - self.hit_at
            if 40 <= age < 140 or 220 <= age < 320:
                value = 200
        return (0,) * 7 + (value, value, 0)

    def ADC_IO_GetAllInputLevel(self):
        pins = [0] * 8
        if self.hit_at is not None and 0 <= self.ms - self.hit_at <= 400:
            first, second = (1, 2) if self.side == "front" else (4, 6)
            pins[first] = pins[second] = 1
        return pins

    def apply(self, wheels, *, stop_before_reverse=True):
        self.commands.append((self.ms, wheels, stop_before_reverse))
        if wheels == FORWARD and self.hit_at is None:
            self.hit_at = self.ms + 550
        return True

    def run(self, task, *, limit=0):
        cfg = {"front_adc": 7, "rear_adc": 8, "speed": 450,
               "rear_photo": {"left_io": 6, "right_io": 4}, "drive": {"reverse": False}}
        return run_platform(self, cfg, self.apply, task, limit=limit, clock=self.clock,
                            sleep=self.sleep, log=lambda _: None)


class TrackingTask:
    def __init__(self, platform, phase, *, has_pushed=True):
        self.platform, self.phase = platform, phase
        self.target_id = "instance:1"
        self.has_pushed = has_pushed
        self.events = []
        self.paused = False

    def tick(self, excluded):
        assert not self.paused
        self.platform.apply(FORWARD)
        if self.events:
            return True, "task resumed"
        return None

    def suspend(self, now):
        self.paused = True
        self.events.append(("suspend", self.phase))

    def resume(self, now):
        self.paused = False
        self.events.append(("resume", self.phase))

    def restart(self, excluded, reason):
        self.paused = False
        self.phase = PushPhase.SEARCH
        self.events.append(("restart", set(excluded)))


class VisionFeed:
    def __init__(self, clock):
        self.selector = LockedTargetSelector(3, clock=clock, log=lambda _: None)
        self.view = None

    def publish(self, stamp, distance=None, *, x=0.0, car_only_angle_deg=None):
        blocks, tags = [], []
        if distance is not None:
            blocks = [{"id": "instance:1", "tag_ids": [0], "xyz_m": (x, 0.0, distance),
                       "raw_distance_m": distance}]
            tags = [{"id": 0}]
        record = {"timestamp_s": stamp, "state": "live", "pose_status": "ready",
                  "center_geometry": True, "blocks": blocks, "tags": tags,
                  "car_only_angle_deg": car_only_angle_deg}
        self.view = parse_view(self.selector.select(record, 0), 0)


def make_push_task(platform, log=lambda _: None):
    config = Path(__file__).resolve().parents[2] / "config"
    motion = load_approach_config(config / "approach_test.json")
    motion["forward_sign"] = 1
    feed = VisionFeed(platform.clock)
    reader = StationaryReader(feed, clock=platform.clock)
    task = PushTask(load_push_config(config / "push_test.json"), motion, reader,
                    platform.apply, platform.clock, log=log)
    return task, feed


class PushTaskTests(unittest.TestCase):
    def test_car_tracking_scales_wheels_and_stops_when_only_car_condition_ends(self):
        for loss in ("missing_car", "block_visible", "stale_frame"):
            with self.subTest(loss=loss):
                platform = FakePlatform()
                task, feed = make_push_task(platform)
                for _ in range(30):
                    feed.publish(platform.clock(), car_only_angle_deg=3.0)
                    task.tick(set())
                    platform.sleep(.01)
                self.assertEqual(task.phase, PushPhase.TRACK_CAR)
                self.assertEqual(platform.commands[-1][1], WheelCommand(663, 687))

                for angle, wheels in ((0.0, WheelCommand(675, 675)),
                                      (-10.0, WheelCommand(771, 579)),
                                      (30.0, WheelCommand(439, 911))):
                    feed.publish(platform.clock(), car_only_angle_deg=angle)
                    task.tick(set())
                    self.assertEqual(platform.commands[-1][1], wheels)
                    platform.sleep(.01)

                if loss == "stale_frame":
                    platform.sleep(task.max_age + .01)
                else:
                    feed.publish(platform.clock(), distance=.55 if loss == "block_visible" else None)
                task.tick(set())
                self.assertEqual(task.phase, PushPhase.SEARCH)
                self.assertEqual(platform.commands[-1][1], STOP)
                self.assertFalse(task.has_pushed)

    def test_prefers_enemy_and_falls_back_to_neutral_without_switching_a_lock(self):
        platform = FakePlatform()
        selector = LockedTargetSelector(3, clock=platform.clock, log=lambda _: None)
        enemy = dict(id="instance:1", tag_ids=[3, 3], xyz_m=(0.0, 0.0, 1.2), raw_distance_m=1.2)
        neutral = dict(id="instance:2", tag_ids=[7], xyz_m=(0.0, 0.0, 0.6), raw_distance_m=0.6)
        own = dict(id="instance:3", tag_ids=[5], xyz_m=(0.0, 0.0, 0.3), raw_distance_m=0.3)
        mixed = dict(own, id="instance:4", tag_ids=[3, 7])

        def observe(*blocks, advance=True):
            if advance:
                platform.sleep(0.1)
            record = dict(timestamp_s=platform.clock(), state="live", pose_status="ready",
                          center_geometry=True, blocks=list(blocks),
                          tags=[{"id": tag} for block in blocks for tag in block["tag_ids"]])
            selected = selector.select(record, 3, neutral_tag_id=7)
            return parse_view(selected, 3, neutral_tag_id=7)

        for _ in range(2):
            self.assertIsNone(observe(own, neutral, enemy, mixed).distance_m)
        self.assertIsNone(observe(own, neutral, enemy, mixed, advance=False).distance_m)
        self.assertEqual(observe(own, neutral, enemy, mixed).distance_m, 1.2)
        self.assertIsNone(observe(neutral).distance_m)
        self.assertEqual(selector.locked_id, enemy["id"])

        selector.restart(platform.clock(), {enemy["id"]})
        for _ in range(2):
            self.assertIsNone(observe(own, neutral, enemy, mixed).distance_m)
        self.assertEqual(observe(own, neutral, enemy, mixed).distance_m, 0.6)
        self.assertEqual(selector.locked_id, neutral["id"])

    def test_real_task_runs_from_search_to_front_edge(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        phases = []
        sample_io = platform.ADC_IO_GetAllInputLevel

        def sample_and_publish():
            phases.append(task.phase)
            if platform.ms < 800:
                feed.publish(platform.clock())
            elif platform.ms < 1200:
                feed.publish(platform.clock(), 0.6, x=0.4)
            elif platform.ms < 1500:
                feed.publish(platform.clock(), 0.5)
            else:
                feed.publish(platform.clock(), 0.19)
                if task.has_pushed and platform.hit_at is None:
                    platform.hit_at = platform.ms + 100
            return sample_io()

        platform.ADC_IO_GetAllInputLevel = sample_and_publish
        self.assertEqual(platform.run(task, limit=1), (True, "已完成1轮触边处理"))
        expected = [PushPhase.SEARCH, PushPhase.CONFIRM, PushPhase.APPROACH, PushPhase.PUSH]
        self.assertEqual(list(dict.fromkeys(phases)), expected)
        self.assertTrue(task.has_pushed)
        self.assertEqual(platform.commands[-1][1], STOP)

    def test_resume_push_keeps_lock_and_requires_fresh_vision(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        excluded = set()
        for _ in range(35):
            feed.publish(platform.clock(), 0.19)
            task.tick(excluded)
            platform.sleep(0.01)
        self.assertEqual(task.phase, PushPhase.PUSH)
        self.assertTrue(task.has_pushed)

        task.suspend(platform.clock())
        platform.sleep(2)
        task.resume(platform.clock())
        task.tick(excluded)
        self.assertEqual((task.phase, task.target_id), (PushPhase.PUSH, "instance:1"))
        self.assertEqual(platform.commands[-1][1], STOP)

        for _ in range(20):
            platform.sleep(0.01)
            feed.publish(platform.clock(), 0.19)
            task.tick(excluded)
            if platform.commands[-1][1] != STOP:
                break
        self.assertEqual(platform.commands[-1][1], APPROACH_FORWARD)
        self.assertEqual(task.target_id, "instance:1")

    def test_push_boundary_preserves_movement_and_handles_angle_and_lost_target(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        excluded = set()

        def tick(distance, angle=0):
            feed.publish(platform.clock(), distance)
            if feed.view is not None and feed.view.distance_m is not None:
                feed.view = replace(feed.view, angle_deg=angle)
            task.tick(excluded)
            platform.sleep(0.01)

        for _ in range(30):
            tick(0.401, 25.0)
        self.assertEqual(task.phase, PushPhase.APPROACH)
        self.assertEqual(platform.commands[-1][1], WheelCommand(293, 607))

        for angle, wheels in ((2.9, APPROACH_FORWARD), (3.0, WheelCommand(442, 458)),
                              (4.0, WheelCommand(434, 466)), (5.0, WheelCommand(426, 474)),
                              (6.0, WheelCommand(418, 482)), (5.0, WheelCommand(426, 474)),
                              (4.0, WheelCommand(434, 466)), (3.0, WheelCommand(442, 458)),
                              (2.0, APPROACH_FORWARD), (-5.0, WheelCommand(474, 426)),
                              (-21.0, WheelCommand(602, 298)), (-22.0, WheelCommand(607, 293))):
            with self.subTest(angle=angle):
                tick(0.401, angle)
                self.assertEqual(platform.commands[-1][1], wheels)

        commands_before = len(platform.commands)
        tick(0.4, 30.0)
        self.assertEqual(task.phase, PushPhase.PUSH)
        self.assertTrue(task.has_pushed)
        self.assertEqual([wheels for _, wheels, _ in platform.commands[commands_before:]],
                         [WheelCommand(293, 607)])

        for _ in range(20):
            tick(0.39, 30.1)
        self.assertEqual(task.phase, PushPhase.PUSH)
        self.assertEqual(platform.commands[-1][1], WheelCommand(-400, 400))
        tick(0.39, 25.1)
        self.assertEqual(platform.commands[-1][1], WheelCommand(-400, 400))
        for _ in range(20):
            tick(0.39, 25.0)
        self.assertEqual(platform.commands[-1][1], WheelCommand(293, 607))

        tick(0.201, 11.1)
        self.assertEqual(platform.commands[-1][1], WheelCommand(378, 522))
        for distance in (0.20, 0.19):
            tick(distance, 11.1)
            self.assertEqual(platform.commands[-1][1], WheelCommand(378, 522))

        tick(None)
        self.assertEqual(platform.commands[-1][1], STOP)
        platform.sleep(1)
        tick(None)
        self.assertEqual(task.phase, PushPhase.SEARCH)

    def test_push_uses_two_distance_limits_at_five_degrees(self):
        for angle, limit in ((-5.01, 0.4), (-5.0, 0.385), (5.0, 0.385), (5.01, 0.4)):
            with self.subTest(angle=angle):
                platform = FakePlatform()
                task, feed = make_push_task(platform)

                def tick(distance):
                    feed.publish(platform.clock(), distance)
                    if feed.view is not None and feed.view.distance_m is not None:
                        feed.view = replace(feed.view, angle_deg=angle)
                    task.tick(set())
                    platform.sleep(0.01)

                for _ in range(30):
                    tick(limit + 0.0001)
                self.assertEqual(task.phase, PushPhase.APPROACH)
                tick(limit)
                self.assertEqual(task.phase, PushPhase.PUSH)


class MatchPlatformTests(unittest.TestCase):
    def test_recovery_repeats_using_the_edge_seen_after_turning(self):
        platform = FakePlatform()
        cfg = {"speed": 450, "front_adc": 7, "rear_adc": 8,
               "rear_photo": {"left_io": 6, "right_io": 4}}
        controller = EdgeRecoveryController(cfg, platform.apply, clock=platform.clock, log=lambda _: None)

        def update(ms, front, rear=(0, 0), gray=(700, 700)):
            platform.ms = ms
            return controller.update(EdgeSample(platform.clock(), gray, front, rear))

        self.assertEqual(update(0, (1, 0)).phase, "braking")
        self.assertEqual(update(151, (1, 0)).phase, "checking")
        self.assertEqual(update(161, (1, 0)).phase, "retreating")
        self.assertEqual(update(510, (1, 0)).phase, "retreating")
        self.assertEqual(update(512, (1, 0)).phase, "turn_pending")
        self.assertEqual(update(522, (0, 0)).phase, "turning")
        self.assertEqual(platform.commands[-1][1], WheelCommand(-450, 450))
        self.assertEqual(update(873, (0, 1)).phase, "rechecking")
        self.assertEqual(platform.commands[-1][1], STOP)

        self.assertEqual(update(883, (0, 1), (1, 0)).phase, "rechecking")
        self.assertEqual(update(893, (0, 1), gray=(900, 1600)).phase, "rechecking")
        self.assertEqual(platform.commands[-1][1], STOP)
        self.assertEqual(update(903, (0, 1)).phase, "braking")
        self.assertEqual(update(1054, (0, 1)).phase, "checking")
        self.assertEqual(update(1064, (0, 1)).phase, "retreating")
        self.assertEqual(update(1415, (0, 1)).phase, "turn_pending")
        self.assertEqual(update(1425, (0, 0)).phase, "turning")
        self.assertEqual(platform.commands[-1][1], WheelCommand(450, -450))
        self.assertEqual(update(1776, (0, 0)).phase, "rechecking")
        self.assertEqual(update(1786, (0, 0)).phase, "stopped")

    def test_task_remains_suspended_across_recovery_retries(self):
        platform = FakePlatform()
        task = TrackingTask(platform, PushPhase.PUSH)

        def samples():
            age = platform.ms - platform.hit_at if platform.hit_at is not None else -1
            if 0 <= age < 550:
                return (0, 0, 1, 0, 0, 0, 0, 0)
            if 550 <= age < 1100:
                return (0, 1, 0, 0, 0, 0, 0, 0)
            return (0,) * 8

        platform.ADC_IO_GetAllInputLevel = samples
        self.assertEqual(platform.run(task), (True, "task resumed"))
        self.assertEqual(task.events, [("suspend", PushPhase.PUSH), ("restart", {"instance:1"})])
        after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
        brakes = [entry for entry in after_hit if entry[1:] == (REVERSE, False)]
        self.assertTrue(any(ms - platform.hit_at > 550 for ms, _, _ in brakes))
        self.assertGreaterEqual(next(ms for ms, wheels, _ in after_hit if wheels == FORWARD)
                                - platform.hit_at, 1100)

    def test_search_recovery_turn_can_be_interrupted_by_another_edge(self):
        platform = FakePlatform()
        cfg = {"speed": 450, "front_adc": 7, "rear_adc": 8,
               "rear_photo": {"left_io": 6, "right_io": 4}}
        controller = EdgeRecoveryController(cfg, platform.apply, clock=platform.clock, log=lambda _: None)

        def update(ms, front=(0, 0), rear=(0, 0)):
            platform.ms = ms
            sample = EdgeSample(platform.clock(), (700, 700), front, rear)
            return controller.update(sample, searching=True)

        self.assertEqual(update(0, front=(1, 0)).phase, "braking")
        self.assertEqual(update(151).phase, "checking")
        self.assertEqual(update(161).phase, "rechecking")
        self.assertEqual(update(171).phase, "search_turning")
        self.assertEqual(platform.commands[-1][1], WheelCommand(-450, 450))

        status = update(500, rear=(0, 1))
        self.assertEqual((status.phase, status.side), ("braking", "rear"))
        self.assertEqual(platform.commands[-1][1:], (WheelCommand(450, 450), False))
        self.assertEqual(update(651).phase, "checking")
        self.assertEqual(update(661).phase, "rechecking")
        self.assertEqual(update(671).phase, "search_turning")
        self.assertEqual(update(1420).phase, "search_turning")
        self.assertEqual(update(1422).phase, "rechecking")
        self.assertEqual(platform.commands[-1][1], STOP)
        self.assertEqual(update(1432).phase, "stopped")

    def test_drop_requires_edge_before_original_criteria_first_pass(self):
        for rear_change in (False, True):
            for last_edge_at, expected in ((None, False), (1.249, False), (1.25, True),
                                           (1.5, True), (2.0, False), (2.001, False)):
                with self.subTest(rear_change=rear_change, last_edge_at=last_edge_at):
                    state = PlatformState()
                    for now in (1.5, 1.6, 1.7, 1.8, 1.9):
                        rear = (1, 0) if rear_change and now == 1.8 else (0, 0)
                        adc7 = 200 if now == 1.6 else 800
                        adc8 = 200 if now == 1.6 and not rear_change else 900
                        self.assertFalse(state.update(now, adc7, adc8, rear,
                                                      last_edge_at=last_edge_at))
                    self.assertEqual(state.update(2.0, 200, 900 if rear_change else 200,
                                                  last_edge_at=last_edge_at),
                                     expected)
                    if not expected:
                        self.assertFalse(state.update(2.1, 800, 900, last_edge_at=2.0))

    def test_gray_jump_counts_only_drops_strictly_over_half(self):
        state = PlatformState()
        state.update(0.0, 400, 0)
        state.update(0.1, 800, 800)
        self.assertEqual(state.recent_jumps[-1][1:], (False, False))
        state.update(0.2, 400, 399)
        self.assertEqual(state.recent_jumps[-1][1:], (False, True))
        state.update(0.3, 199, 0)
        self.assertEqual(state.recent_jumps[-1][1:], (True, True))

    def test_edge_restarts_search_after_car_tracking_or_front_edge_during_push(self):
        for phase in PushPhase:
            for side in ("front", "rear"):
                with self.subTest(phase=phase, side=side):
                    platform = FakePlatform(side=side)
                    task = TrackingTask(platform, phase)
                    self.assertEqual(platform.run(task), (True, "task resumed"))
                    if phase is PushPhase.TRACK_CAR:
                        expected = ("restart", set())
                    elif phase is PushPhase.PUSH and side == "front":
                        expected = ("restart", {"instance:1"})
                    else:
                        expected = ("resume", phase)
                    self.assertEqual(task.events, [("suspend", phase), expected])
                    after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
                    braking = REVERSE if side == "front" else WheelCommand(450, 450)
                    self.assertEqual(after_hit[0][1:], (braking, False))
                    self.assertIn((braking, True), [entry[1:] for entry in after_hit])
                    if phase is PushPhase.SEARCH:
                        spin = WheelCommand(-450, 450)
                        began = next(ms for ms, wheels, _ in after_hit if wheels == spin)
                        stopped = next(ms for ms, wheels, _ in after_hit if ms > began and wheels == STOP)
                        self.assertGreaterEqual(stopped - began, 750)
                        self.assertLessEqual(stopped - began, 760)
                    resumed_at = next(i for i, (_, wheels, _) in enumerate(after_hit) if wheels == FORWARD)
                    self.assertEqual(after_hit[resumed_at - 1][1], STOP)
                    self.assertEqual(after_hit[-1][1], STOP)

    def test_front_edge_during_push_before_commands_are_sent_restarts_without_counting(self):
        platform = FakePlatform()
        task = TrackingTask(platform, PushPhase.PUSH, has_pushed=False)
        self.assertEqual(platform.run(task, limit=1), (True, "task resumed"))
        self.assertEqual(task.events[-1], ("restart", set()))

    def test_single_push_ends_after_front_edge_recovery(self):
        platform = FakePlatform()
        task = TrackingTask(platform, PushPhase.PUSH)
        self.assertEqual(platform.run(task, limit=1), (True, "已完成1轮触边处理"))
        self.assertEqual(task.events, [("suspend", PushPhase.PUSH)])
        self.assertEqual(platform.commands[-1][1], STOP)

    def test_drop_cancels_edge_recovery_while_task_is_suspended(self):
        platform = FakePlatform(falls=True)
        task = TrackingTask(platform, PushPhase.APPROACH)
        completed, reason = platform.run(task)
        self.assertIsNone(completed)
        self.assertIn("确认掉台", reason)
        self.assertEqual(task.events, [("suspend", PushPhase.APPROACH)])
        after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
        self.assertEqual(after_hit[0][1:], (REVERSE, False))
        self.assertIn((REVERSE, True), [entry[1:] for entry in after_hit])
        last_motion_at = max(ms for ms, wheels, _ in after_hit if wheels != STOP)
        self.assertLess(last_motion_at - platform.hit_at, 320)
        self.assertEqual(after_hit[-1][1], STOP)

    def test_reentry_requires_platform_confirmation_before_play_restarts(self):
        for final_state, expected in (("on", ["check", "push", "enter", "check", "push"]),
                                      ("below", ["check", "push", "enter", "check"])):
            with self.subTest(final_state=final_state):
                calls = []
                states = iter(["on", final_state])
                results = iter([PLATFORM_DROPPED, 0])

                def record(action, values):
                    calls.append(action)
                    return next(values)

                success, _ = run_flow(lambda: record("check", states),
                                      lambda: record("enter", iter([0])),
                                      lambda: record("push", results), lambda _: None,
                                      start_on_platform=True)
                self.assertEqual(success, final_state == "on")
                self.assertEqual(calls, expected)

    def test_initial_climb_is_distinct_from_drop_recovery(self):
        for start_on_platform, expected in (
            (False, ["v19", "push", "recover", "push"]),
            (True, ["push", "recover", "push"]),
        ):
            with self.subTest(start_on_platform=start_on_platform):
                calls = []
                results = iter((PLATFORM_DROPPED, 0))

                def push():
                    calls.append("push")
                    return next(results)

                success, _ = run_flow(lambda: "on", lambda: calls.append("recover") or 0,
                                      push, lambda _: None, start_on_platform=start_on_platform,
                                      initial_enter=lambda: calls.append("v19") or 0)
                self.assertTrue(success)
                self.assertEqual(calls, expected)
