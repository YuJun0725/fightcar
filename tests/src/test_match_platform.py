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

    def run(self, task, *, limit=0, reverse=False, log=lambda _: None):
        cfg = {"front_adc": 7, "rear_adc": 8, "speed": 450,
               "rear_photo": {"left_io": 6, "right_io": 4}, "drive": {"reverse": reverse}}
        return run_platform(self, cfg, self.apply, task, limit=limit, clock=self.clock,
                            sleep=self.sleep, log=log)


class TrackingTask:
    def __init__(self, platform, phase):
        self.platform, self.phase = platform, phase
        self.target_id = "instance:1"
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

    def guard_edge(self, excluded, now):
        self.paused = False
        self.events.append(("guard", set(excluded)))

    def resume(self, now):
        self.paused = False
        self.events.append(("resume", self.phase))

    def restart(self, excluded, reason):
        self.paused = False
        self.phase = PushPhase.SEARCH
        self.events.append(("restart", set(excluded)))

    def start_post_push_turn(self, excluded, now, wheels):
        self.restart(excluded, "模拟转向结束")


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
        for loss in ("missing_car", "block_visible"):
            with self.subTest(loss=loss):
                platform = FakePlatform()
                task, feed = make_push_task(platform)
                for _ in range(30):
                    feed.publish(platform.clock(), car_only_angle_deg=3.0)
                    task.tick(set())
                    platform.sleep(.01)
                self.assertEqual(task.phase, PushPhase.TRACK_CAR)
                self.assertEqual(platform.commands[-1][1], WheelCommand(534, 546))

                for angle, wheels in ((0.0, WheelCommand(540, 540)),
                                      (-10.0, WheelCommand(588, 492)),
                                      (15.0, WheelCommand(422, 578)),
                                      (18.0, WheelCommand(380, 572)),
                                      (18.01, STOP)):
                    feed.publish(platform.clock(), car_only_angle_deg=angle)
                    task.tick(set())
                    self.assertEqual(platform.commands[-1][1], wheels)
                    platform.sleep(.01)

                feed.publish(platform.clock(), distance=.55 if loss == "block_visible" else None)
                task.tick(set())
                self.assertEqual(task.phase, PushPhase.SEARCH)
                self.assertEqual(platform.commands[-1][1], STOP)

    def tracking(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        for _ in range(30):
            feed.publish(platform.clock(), car_only_angle_deg=3.0)
            task.tick(set())
            platform.sleep(.01)
        self.assertEqual(task.phase, PushPhase.TRACK_CAR)
        self.assertNotEqual(platform.commands[-1][1], STOP)
        return platform, task, feed

    def test_car_pulse_waits_for_both_wheels_and_new_stationary_frame(self):
        platform, task, feed = self.tracking()
        def update(ms, angle):
            platform.ms = ms
            if angle is not None:
                feed.publish(platform.clock(), car_only_angle_deg=angle)
            task.tick(set())
            return platform.commands[-1][1]

        self.assertEqual(update(300, 19.4), STOP)
        self.assertEqual(update(430, 16.2), STOP)
        def delayed(w):
            platform.apply(w)
            return platform.ms >= (700 if w == STOP else 510)
        task.apply = delayed
        turn = WheelCommand(-350, 350)
        for ms in (440, 490, 510, 605):
            self.assertEqual(update(ms, 16.2), turn)
        self.assertEqual(update(611, 16.2), STOP)
        self.assertEqual(update(700, 4.), STOP)
        self.assertEqual(update(750, 4.), STOP)
        self.assertEqual(update(900, None), STOP)  # 仍为停稳前采集的 750 ms 画面
        self.assertEqual(update(910, 8.), STOP)
        self.assertEqual(update(920, 8.), WheelCommand(504, 576))

    def test_car_pulse_stops_on_lost_frame_or_reversed_bearing(self):
        for invalid in (True, False):
            platform, task, feed = self.tracking()
            for ms in (300, 440, 450):
                platform.ms = ms
                feed.publish(platform.clock(), car_only_angle_deg=-28.6)
                task.tick(set())
            self.assertEqual(platform.commands[-1][1], WheelCommand(350, -350))
            platform.ms = 460
            if invalid:
                feed.view = None
            else:
                feed.publish(platform.clock(), car_only_angle_deg=16.2)
            task.tick(set())
            self.assertEqual(platform.commands[-1][1], STOP)
            self.assertIsNone(task.move_started_at)
            self.assertTrue(task.settling)

    def test_car_gate_is_separate_from_block_steering(self):
        platform, task, feed = self.tracking()
        self.assertEqual(task.motion["forward_speed"], 450)
        self.assertEqual(task.motion["turn_speed"], 400)
        self.assertEqual(task.motion["steer_acquire_deg"], 25)
        self.assertEqual(task.motion["steer_realign_deg"], 30)
        self.assertEqual(task.car_motion["forward_speed"], 540)
        for a in (10.01, 16.2, -16.2):
            from fightcar.approach_test import steer_toward, APPROACH_PHASE
            self.assertEqual(steer_toward(a, task.motion)[0], APPROACH_PHASE)
            self.assertNotEqual(steer_toward(a, task.car_motion)[0], APPROACH_PHASE)

    def test_ordinary_approach_slow_curve_in_both_directions(self):
        for sign in (-1, 1):
            platform, task, feed = self.tracking()
            task.car_motion.update(forward_sign=sign, forward_speed=516)
            for angle in (10., 12., 16.6, 18., -17., -12., 4.):
                platform.sleep(.01)
                feed.publish(platform.clock(), car_only_angle_deg=angle)
                task.tick(set())
                w = platform.commands[-1][1]
                self.assertGreaterEqual(min(w.left * sign, w.right * sign), 350)
                self.assertEqual(w.right - w.left, (1 if angle > 0 else -1) * 12 * (int(abs(angle))-2))
                mean = (w.left + w.right) * sign / 2
                self.assertEqual(mean, 516 - max(0, round((abs(angle)-10)*8)))
            platform.sleep(.01)
            feed.publish(platform.clock(), car_only_angle_deg=-18.1)
            task.tick(set())
            self.assertEqual(platform.commands[-1][1], STOP)

    def test_guard_origin_keeps_original_alignment_and_turn_wait(self):
        platform, task, feed = self.tracking()
        task.guard_edge(set(), platform.clock())
        def sample(ms, angle):
            platform.ms = ms
            feed.publish(platform.clock(), car_only_angle_deg=angle)
            task.tick(set())
            return platform.commands[-1][1]
        sample(590, 7.)
        self.assertEqual(sample(810, 7.), STOP)
        self.assertEqual(sample(820, 7.), WheelCommand(510, 570))
        self.assertEqual(sample(830, 15.), WheelCommand(462, 618))
        self.assertEqual(sample(840, 15.1), STOP)
        self.assertEqual(sample(920, 9.), STOP)
        self.assertEqual(sample(930, 9.), STOP)
        self.assertEqual(sample(980, 9.), STOP)
        self.assertEqual(sample(990, 9.), WheelCommand(-350,350))
        task.restart(set(), "test")
        self.assertFalse(task.from_guard)

    def test_ordinary_tracking_uses_10_deg_after_60ms_but_no_old_frames(self):
        platform, task, feed = self.tracking()
        def sample(ms, stamp):
            platform.ms = ms
            feed.publish(stamp, car_only_angle_deg=19. if ms == 300 else 10.)
            task.tick(set())
            return platform.commands[-1][1]
        self.assertEqual(sample(300,.30), STOP)
        self.assertEqual(sample(380,.35), STOP)
        self.assertEqual(sample(390,.35), STOP)
        self.assertEqual(sample(400,.37), STOP)
        self.assertEqual(sample(410,.37), WheelCommand(492,588))

    def test_car_pause_requires_new_frame_and_uses_new_angle(self):
        platform, task, feed = self.tracking()
        old = feed.view
        feed.view = None
        task.tick(set())
        self.assertEqual(platform.commands[-1][1], STOP)
        self.assertEqual(task.phase, PushPhase.TRACK_CAR)
        feed.view = old
        platform.sleep(.05)
        task.tick(set())
        task.tick(set())
        self.assertEqual(platform.commands[-1][1], STOP)
        feed.publish(platform.clock(), car_only_angle_deg=-10.)
        task.tick(set())
        self.assertEqual(platform.commands[-1][1], STOP)
        platform.sleep(.01)
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.TRACK_CAR)
        self.assertEqual(platform.commands[-1][1], WheelCommand(588, 492))

    def test_empty_frame_stops_and_recovers_without_search(self):
        platform, task, feed = self.tracking()
        old = feed.view
        platform.ms = 310
        feed.publish(.31)
        feed.view = replace(feed.view, car_status="empty")
        task.tick(set())
        self.assertEqual(platform.commands[-1][1], STOP)
        self.assertEqual(task.phase, PushPhase.TRACK_CAR)
        platform.ms = 330
        feed.view = old
        task.tick(set())
        self.assertIsNotNone(task.car_wait_started)
        self.assertEqual(platform.commands[-1][1], STOP)
        platform.ms = 500
        feed.publish(.50, car_only_angle_deg=-4.)
        task.tick(set())
        self.assertEqual(platform.commands[-1][1], STOP)
        platform.ms = 510
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.TRACK_CAR)
        self.assertEqual(platform.commands[-1][1], WheelCommand(552,528))

    def test_empty_and_missing_frames_share_one_deadline(self):
        platform, task, feed = self.tracking()
        for ms in (300,450,600,799,801):
            platform.ms = ms
            feed.publish(platform.clock())
            feed.view = None if ms == 450 else replace(feed.view, car_status="empty")
            task.tick(set())
            self.assertEqual(platform.commands[-1][1], STOP)
            self.assertEqual(task.phase, PushPhase.SEARCH if ms >= 800 else PushPhase.TRACK_CAR)

    def test_conflicts_abort_even_during_empty_frame_wait(self):
        for conflict in ("multiple", "block_or_tag"):
            platform, task, feed = self.tracking()
            for status in ("empty", conflict):
                platform.sleep(.02)
                feed.publish(platform.clock())
                feed.view = replace(feed.view, car_status=status)
                task.tick(set())
                self.assertEqual(platform.commands[-1][1], STOP)
            self.assertEqual(task.phase, PushPhase.SEARCH)

    def test_car_stale_wait_expires_without_blind_motion(self):
        platform, task, feed = self.tracking()
        platform.sleep(task.max_age + .01)
        for _ in range(50):
            task.tick(set())
            self.assertEqual(task.phase, PushPhase.TRACK_CAR)
            self.assertEqual(platform.commands[-1][1], STOP)
            platform.sleep(.01)
        platform.sleep(.001)
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.SEARCH)
        self.assertEqual(platform.commands[-1][1], STOP)

    def test_car_pause_ends_immediately_on_other_target(self):
        platform, task, feed = self.tracking()
        feed.view = None
        task.tick(set())
        platform.sleep(.05)
        feed.publish(platform.clock(), distance=.55)
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.SEARCH)
        self.assertEqual(platform.commands[-1][1], STOP)
        self.assertIsNone(task.car_wait_started)

    def test_car_pause_waits_for_stop_acknowledgement(self):
        platform, task, feed = self.tracking()
        feed.view = None
        pending = True
        task.apply = lambda wheels: platform.apply(wheels) and not pending
        task.tick(set())
        platform.sleep(.05)
        feed.publish(platform.clock(), car_only_angle_deg=5.)
        task.tick(set())
        self.assertIsNotNone(task.car_wait_started)
        self.assertEqual(platform.commands[-1][1], STOP)
        pending = False
        task.tick(set())
        self.assertIsNone(task.car_wait_started)
        self.assertEqual(platform.commands[-1][1], STOP)
        task.tick(set())
        self.assertNotEqual(platform.commands[-1][1], STOP)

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
                if task.phase is PushPhase.PUSH and platform.hit_at is None:
                    platform.hit_at = platform.ms + 100
            return sample_io()

        platform.ADC_IO_GetAllInputLevel = sample_and_publish
        self.assertEqual(platform.run(task, limit=1), (True, "已完成1轮推块"))
        expected = [PushPhase.SEARCH, PushPhase.CONFIRM, PushPhase.APPROACH, PushPhase.PUSH,
                    PushPhase.POST_PUSH_TURN]
        self.assertEqual(list(dict.fromkeys(phases)), expected)
        self.assertEqual(task.phase, PushPhase.SEARCH)
        self.assertEqual(feed.selector.exclude_ids, {"instance:1"})
        self.assertIn(APPROACH_FORWARD, [wheels for _, wheels, _ in platform.commands])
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
        self.assertEqual(platform.commands[-1][1], APPROACH_FORWARD)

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

    def test_block_visual_pause_requires_new_range_after_zero(self):
        for angle, recovered in ((0., APPROACH_FORWARD), (35., WheelCommand(-400, 400))):
            with self.subTest(angle=angle):
                platform = FakePlatform()
                task, feed = make_push_task(platform)
                for _ in range(30):
                    feed.publish(platform.clock(), .37)
                    task.tick(set())
                    platform.sleep(.01)
                self.assertEqual(task.phase, PushPhase.PUSH)

                def delayed_stop(wheels):
                    platform.apply(wheels)
                    return wheels != STOP or platform.ms >= 500

                task.apply = delayed_stop

                def sample(ms, stamp, distance=.37):
                    platform.ms = ms
                    feed.publish(stamp, distance)
                    if distance is not None:
                        feed.view = replace(feed.view, angle_deg=angle)
                    task.tick(set())
                    return platform.commands[-1][1]

                self.assertEqual(sample(320, .32, None), STOP)
                self.assertEqual(sample(450, .45), STOP)
                self.assertEqual(sample(500, .49), STOP)
                self.assertEqual(sample(510, .50), STOP)
                self.assertEqual(sample(520, .52, None), STOP)
                self.assertEqual(sample(530, .53), STOP)
                if angle:
                    self.assertEqual(sample(540, .53), STOP)
                    self.assertEqual(sample(610, .61), STOP)
                    self.assertEqual(sample(630, .63), STOP)
                    self.assertEqual(sample(640, .63), recovered)
                else:
                    self.assertEqual(sample(540, .53), recovered)
                self.assertEqual((task.phase, task.target_id), (PushPhase.PUSH, "instance:1"))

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


class SmoothCarTests(unittest.TestCase):
    def setUp(self):
        from fightcar.car_approach_test import load_config
        from fightcar.approach_test import fused_car_frame
        self.parse = fused_car_frame
        self.p = FakePlatform()
        self.task, self.feed = make_push_task(self.p)
        self.cfg = load_config(Path(__file__).resolve().parents[2]/"config/car_approach_test.json", speed=450)
        self.cfg["search"]["mode"] = "continuous"
        self.task.car_config = self.cfg
        self.task.fresh_after = None
        self.feed.selector.restart(0, ())

    def packet(self, ms, x=.5, bottom=.45, width=.12):
        stamp = ms/1000
        return dict(ok=True, age_s=.1, timestamp_s=stamp, sequence=ms, image_size=[1000, 500],
                    targets=[dict(class_id=0, confidence=.9,
                                  bbox_xyxy=[(x-width/2)*1000, bottom*500-115, (x+width/2)*1000, bottom*500])],
                    block_frame=dict(timestamp_s=stamp, state="live", pose_status="ready",
                                     center_geometry=True, blocks=[], tags=[], car_status="single",
                                     car_only_angle_deg=(x-.5)*80))

    def tick(self, ms, x=.5, bottom=.45, *, status="single", stamp=None, width=.12):
        self.p.ms = ms
        packet = self.packet(ms if stamp is None else stamp, x, bottom, width)
        if status != "single":
            packet["targets"] = []
            packet["block_frame"].update(car_only_angle_deg=None, car_status=status)
        record, frame = self.parse(packet, self.cfg)
        self.feed.view = replace(parse_view(record, 0), car_frame=frame)
        self.task.tick(set())
        return self.p.commands[-1][1]

    def test_smooth_speed_limits_and_near_push(self):
        from fightcar.car_approach_test import load_config
        from fightcar.push_test import load_motion_config, MAX_SMOOTH_SPEED
        cfg = Path(__file__).resolve().parents[2]/"config"
        path = cfg/"approach_test.json"
        for speed in (550, 800):
            motion = load_motion_config(path, speed=speed, smooth_car=True)
            car = load_config(cfg/"car_approach_test.json", motion["forward_speed"], 450,
                              max_forward_speed=MAX_SMOOTH_SPEED)
            self.assertEqual(car["motion"]["forward_speed"], speed)
            self.assertEqual(car["motion"]["near_speed"], 350)
            self.assertEqual(car["search"]["speed"], 350)
        with self.assertRaises(ValueError):
            load_motion_config(path, speed=801, smooth_car=True)
        with self.assertRaises(ValueError):
            load_motion_config(path, speed=550)
        with self.assertRaises(ValueError):
            load_config(cfg/"car_approach_test.json", 801, max_forward_speed=MAX_SMOOTH_SPEED)
        self.cfg["motion"].update(car["motion"])
        for ms in (10, 100, 200):
            w = self.tick(ms)
        self.assertEqual(w, WheelCommand(-800, -800))
        self.tick(300, bottom=.62)
        self.assertEqual(self.tick(400, bottom=.8), WheelCommand(-350, -350))

    def test_curve_uses_requested_base_and_clips_each_wheel(self):
        from fightcar.push_test import load_smooth_car_config
        from fightcar.behaviors.approach_car import CarApproach
        path = Path(__file__).resolve().parents[2]/"config/car_approach_test.json"
        for speed, expected in [(350, (413,350)), (450, (513,387)), (500, (563,437)),
                                (550, (613,487)), (800, (863,737))]:
            cfg = load_smooth_car_config(path, speed, 450, 400)
            for x, pair in [(.68, expected), (.32, expected[::-1])]:
                ctrl = CarApproach(cfg, push_through=True)
                for ms in (100, 200):
                    _, f = self.parse(self.packet(ms, x, .64), cfg)
                    w = ctrl.tick(f, ms/1000)
                self.assertEqual(w, WheelCommand(-pair[0], -pair[1]))
        cfg = load_smooth_car_config(path, 800, 4000)
        ctrl = CarApproach(cfg, push_through=True)
        for ms in (100, 200):
            _, f = self.parse(self.packet(ms, .68), cfg)
            w = ctrl.tick(f, ms/1000)
        self.assertEqual(w, WheelCommand(-1023, -400))

    def test_push_speed_independent_and_validated(self):
        from fightcar.push_test import load_smooth_car_config
        path = Path(__file__).resolve().parents[2]/"config/car_approach_test.json"
        for invalid in (349, 801, 400.5):
            with self.assertRaisesRegex(ValueError, "--car-push-speed"):
                load_smooth_car_config(path, 500, 450, invalid)
        self.cfg = load_smooth_car_config(path, 500, 450, 425)
        self.task.car_config = self.cfg
        for ms in (10,100,200):
            w = self.tick(ms, .5, .6)
        self.assertEqual(w, WheelCommand(-500,-500))
        self.assertEqual(self.tick(300, .5, .76), WheelCommand(-425,-425))
        self.assertEqual(self.tick(400, .5, .61), WheelCommand(-500,-500))
        self.assertEqual(self.tick(500, status="empty"), STOP)
        self.assertEqual(load_smooth_car_config(path, 500)["motion"]["car_push_speed"], 350)

    def test_previous_smooth_speed_can_be_selected(self):
        from fightcar.push_test import load_smooth_car_config
        path = Path(__file__).resolve().parents[2]/"config/car_approach_test.json"
        self.cfg = load_smooth_car_config(path, 500, 450, legacy=True)
        self.task.car_config = self.cfg
        for ms in (10,100,200):
            w = self.tick(ms, .68)
        self.assertEqual(w, WheelCommand(-476,-350))

    def configure_pivot(self, legacy=False):
        from fightcar.push_test import load_smooth_car_config
        path = Path(__file__).resolve().parents[2]/"config/car_approach_test.json"
        self.cfg = load_smooth_car_config(path, 450, 400, 450, legacy_align=legacy)
        self.task.car_config = self.cfg

    def test_near_alignment_tolerance_and_legacy(self):
        for legacy, expected in ((False, "APPROACH"), (True, "NEAR_ALIGN")):
            self.setUp()
            self.configure_pivot(legacy)
            for ms in (10,100,200):
                self.tick(ms, .64, .85)
            self.assertEqual(self.task.car_phase, "NEAR_ALIGN")
            self.tick(350, .62, .69)
            self.assertEqual(self.task.car_phase, expected)
            self.tick(500, .57, .69)
            self.assertEqual(self.task.car_phase, "APPROACH")

    def start_pivot(self, sign=1):
        for ms in (10,100,200):
            self.tick(ms, .5+sign*.33, .84)
        w = self.tick(350, .5+sign*.27, .84)
        self.assertLess(w.left*w.right, 0)

    def test_pivot_prediction_both_directions_and_post_stop_frame(self):
        for sign in (-1,1):
            self.setUp()
            self.configure_pivot()
            self.start_pivot(sign)
            self.assertEqual(self.tick(650, .5+sign*.18, .84, stamp=500), STOP)
            self.assertEqual(self.task.car_phase, "PIVOT_BRAKE")
            # 重复帧和刹停期间的在途帧不能使车前进。
            self.assertEqual(self.tick(660, .5+sign*.18, .84, stamp=500), STOP)
            self.assertEqual(self.tick(790, .5+sign*.05, .84, stamp=640), STOP)
            self.assertEqual(self.tick(850, .5, .84, stamp=700), STOP)
            self.assertEqual(self.tick(980, .5, .84, stamp=850), WheelCommand(-450,-450))
            self.assertEqual(self.task.car_phase, "PUSH_CAR")

    def test_pending_zero_must_complete_before_resuming(self):
        self.configure_pivot()
        self.start_pivot()
        def delayed(wheels):
            self.p.apply(wheels)
            return self.p.ms >= 820
        self.task.apply = delayed
        self.assertEqual(self.tick(650, .68, .84, stamp=500), STOP)
        self.assertEqual(self.tick(750, .56, .84, stamp=700), STOP)
        self.assertEqual(self.tick(820, .52, .84, stamp=800), STOP)
        self.assertEqual(self.tick(920, .5, .84, stamp=860), STOP)
        self.assertEqual(self.tick(1050, .50, .84, stamp=980), WheelCommand(-450,-450))

    def test_no_prediction_for_duplicate_or_fresh_frames_or_legacy(self):
        self.configure_pivot()
        self.start_pivot()
        for ms in (390,450,520):
            w = self.tick(ms, .77, .84, stamp=350)
            self.assertLess(w.left*w.right, 0)
        self.assertEqual(len(self.task.pivot_history), 2)
        w = self.tick(535, .68, .84, stamp=530)
        self.assertLess(w.left*w.right, 0)
        self.setUp()
        self.configure_pivot(True)
        self.start_pivot()
        w = self.tick(650, .68, .84, stamp=500)
        self.assertLess(w.left*w.right, 0)

    def test_pivot_gap_reversal_and_loss_break_prediction(self):
        for event in ("gap", "away", "missing"):
            self.setUp()
            self.configure_pivot()
            self.start_pivot()
            if event == "away":
                self.tick(460, .8, .84, stamp=440)
            if event == "missing":
                self.assertEqual(self.tick(460, status="empty"), STOP)
            stamp = 680 if event == "gap" else 550
            w = self.tick(stamp+150, .68, .84, stamp=stamp)
            self.assertLess(w.left*w.right, 0)
            self.assertNotEqual(self.task.car_phase, "PIVOT_BRAKE")

    def test_same_frame_required(self):
        packet = self.packet(100)
        packet["block_frame"]["timestamp_s"] = .09
        with self.assertRaises(ValueError):
            self.parse(packet, self.cfg)

    def test_continuous_turn_and_curve_no_timed_stop(self):
        for ms in (10, 100):
            self.assertEqual(self.tick(ms, .8), STOP)
        turn = self.tick(200, .8)
        self.assertLess(turn.left * turn.right, 0)
        self.assertEqual(self.tick(350, .8), turn)
        curve = self.tick(450, .65)
        self.assertEqual(curve, WheelCommand(-516, -384))
        self.assertEqual(self.tick(550), WheelCommand(-450, -450))

    def test_continues_pushing_at_arrival_and_stops_on_loss(self):
        for ms in (10, 100, 200, 300, 400):
            wheels = self.tick(ms, bottom=.80)
        self.assertEqual(wheels, WheelCommand(-350, -350))
        self.assertEqual(self.tick(500, status="empty"), STOP)
        self.assertEqual(self.tick(510, bottom=.80, stamp=400), STOP)
        self.assertEqual(self.tick(600, bottom=.80), wheels)
        self.assertEqual(self.tick(700, status="block_or_tag"), STOP)
        self.assertEqual(self.task.phase, PushPhase.SEARCH)

    def test_push_holds_straight_across_center_and_bottom_jitter(self):
        self.tick(10, .68, .91, width=.48)
        self.tick(100, .68, .91, width=.48)
        for ms, x, y in [(200,.68,.91),(300,.69,.98),(400,.55,.99),(500,.41,.84),
                         (600,.39,.72),(700,.53,.85),(800,.68,.99)]:
            self.assertEqual(self.tick(ms, x, y, width=.48), WheelCommand(-350, -350))
            self.assertEqual(self.task.car_phase, "PUSH_CAR")
        self.assertEqual(self.tick(900, status="empty"), STOP)

    def test_push_exits_when_opponent_leaves_front(self):
        for ms in (10,100,200):
            self.tick(ms, .5, .85, width=.3)
        self.assertEqual(self.task.car_phase, "PUSH_CAR")
        w = self.tick(300, .67, .85, width=.3)
        self.assertLess(w.left*w.right, 0)
        self.assertEqual(self.task.car_phase, "NEAR_ALIGN")
        self.tick(400, .52, .85, width=.3)
        self.assertEqual(self.task.car_phase, "PUSH_CAR")
        self.tick(500, .52, .67, width=.3)
        self.assertEqual(self.task.car_phase, "APPROACH")

    def test_close_box_cannot_bypass_guard_angle(self):
        self.task.guard_edge(set(), 0.)
        for ms in (100,250,400,550,650,750):
            w = self.tick(ms, .65, .9, width=.5)
        self.assertEqual(self.task.car_phase, "NEAR_ALIGN")
        self.assertLess(w.left*w.right, 0)

    def test_box_jump_and_expired_frame_stop_then_research(self):
        for ms in (10, 100, 200):
            self.tick(ms, .45)
        self.assertEqual(self.tick(300, .8), STOP)
        self.assertEqual(self.tick(810, stamp=200), STOP)
        self.assertEqual(self.task.phase, PushPhase.SEARCH)

    def test_multiple_does_not_switch_cars(self):
        for ms in (10, 100, 200):
            self.tick(ms)
        self.assertEqual(self.tick(300, status="multiple"), STOP)
        self.assertEqual(self.task.phase, PushPhase.SEARCH)

    def test_guard_wait_and_acquire_angle_preserved(self):
        self.task.guard_edge(set(), 0.)
        for ms in (100, 250, 400):
            self.assertEqual(self.tick(ms, .65), STOP)
            self.assertEqual(self.task.phase, PushPhase.GUARD_EDGE)
        self.tick(550, .65)
        self.assertTrue(self.task.from_guard)
        self.tick(650, .65)
        wheels = self.tick(750, .65)
        self.assertLess(wheels.left * wheels.right, 0)
        self.assertEqual(self.tick(850), WheelCommand(-450, -450))


class MatchPlatformTests(unittest.TestCase):
    def test_front_spikes_stop_without_switching_or_restarting_any_task(self):
        for phase in PushPhase:
            platform = FakePlatform()
            task = TrackingTask(platform, phase)
            def inputs():
                pins = [0] * 8
                if platform.ms in (10, 20, 30, 40, 50):
                    pins[2 if platform.ms in (10, 20, 30) else 1] = 1
                return pins
            platform.ADC_IO_GetAllInputLevel = inputs
            def tick(excluded):
                self.assertFalse(task.paused)
                if phase == PushPhase.TRACK_CAR:
                    platform.apply(FORWARD)
                else:
                    platform.apply(STOP)
                if platform.ms >= 60:
                    return True, "clear"
            task.tick = tick
            self.assertEqual(platform.run(task), (True, "clear"))
            self.assertEqual(task.events, [])
            self.assertIn((10, STOP, True), platform.commands)
            self.assertTrue(all(w == STOP for t,w,_ in platform.commands if 10 <= t < 60))
            self.assertEqual(platform.commands[-2][1], FORWARD if phase == PushPhase.TRACK_CAR else STOP)

    def test_match_rotation_stops_on_spike_and_keeps_original_deadline(self):
        for search in (False, True):
            with self.subTest(search=search):
                platform = FakePlatform()
                cfg = {"speed": 450, "front_adc": 7, "rear_adc": 8,
                       "rear_photo": {"left_io": 6, "right_io": 4}}
                controller = EdgeRecoveryController(cfg, platform.apply, clock=platform.clock,
                                                    log=lambda _: None, confirm_front=True)

                def update(ms, front=(0, 0)):
                    platform.ms = ms
                    sample = EdgeSample(platform.clock(), (700, 1300), front, (0, 0))
                    return controller.update(sample, searching=search).phase

                for ms in (0, 10, 20):
                    self.assertEqual(update(ms, (1, 0)), "confirming_front")
                self.assertEqual(update(30, (1, 0)), "braking")
                self.assertEqual(update(181), "checking")
                if search:
                    self.assertEqual(update(191), "rechecking")
                    begin, duration, phase = 201, 750, "search_turning"
                else:
                    self.assertEqual(update(191, (1, 0)), "retreating")
                    self.assertEqual(update(542), "turn_pending")
                    begin, duration, phase = 552, 350, "turning"
                self.assertEqual(update(begin), phase)
                original = platform.commands[-1][1]
                self.assertEqual(update(begin+60, (0, 1)), "confirming_front")
                self.assertEqual(platform.commands[-1][1], STOP)
                self.assertEqual(update(begin+70), phase)
                self.assertEqual(platform.commands[-1][1], original)
                self.assertEqual(controller.last_edge_at, .03)
                self.assertEqual(update(begin+duration+1), "rechecking")
                self.assertEqual(platform.commands[-1][1], STOP)

    def test_search_turn_real_front_edge_rechecks_before_braking(self):
        platform = FakePlatform()
        cfg = {"speed": 450, "front_adc": 7, "rear_adc": 8,
               "rear_photo": {"left_io": 6, "right_io": 4}}
        controller = EdgeRecoveryController(cfg, platform.apply, clock=platform.clock,
                                            log=lambda _: None, confirm_front=True)

        def update(ms, front=(0, 0), rear=(0, 0)):
            platform.ms = ms
            return controller.update(EdgeSample(platform.clock(), (700, 700), front, rear),
                                     searching=True).phase

        self.assertEqual(update(0, rear=(0, 1)), "braking")
        self.assertEqual(update(151), "checking")
        self.assertEqual(update(161), "rechecking")
        self.assertEqual(update(171), "search_turning")
        for ms in (200, 210, 220):
            self.assertEqual(update(ms, (0, 1)), "confirming_front")
            self.assertEqual(platform.commands[-1][1], STOP)
        self.assertEqual(update(230, (0, 1)), "braking")
        self.assertEqual(platform.commands[-1][1], REVERSE)

    def test_guard_confirmation_waits_for_zero_and_post_stop_sample(self):
        for cleared in (True, False):
            platform = FakePlatform()
            cfg = {"speed": 450, "front_adc": 7, "rear_adc": 8, "guard_front_confirm_ms": 30,
                   "rear_photo": {"left_io": 6, "right_io": 4}}
            def delayed(wheels, **options):
                platform.apply(wheels, **options)
                return platform.ms >= 90
            controller = EdgeRecoveryController(cfg, delayed, clock=platform.clock, log=lambda _: None)
            for platform.ms in range(0, 101, 10):
                levels = (0,0) if cleared and platform.ms >= 50 else (0,1)
                controller.update(EdgeSample(platform.clock(), (710,1410), levels, (0,0)), guard_front=True)
                if platform.ms <= 90:
                    self.assertEqual(platform.commands[-1][1], STOP)
                    self.assertIsNone(controller.last_edge_at)
            if cleared:
                self.assertEqual(controller.status.phase, "monitoring")
                self.assertIsNone(controller.last_edge_at)
                self.assertTrue(all(w == STOP for _,w,_ in platform.commands))
            else:
                self.assertEqual(platform.commands[-1][1], REVERSE)
                self.assertEqual(controller.last_edge_at, .10)

    def test_guard_gap_gray_and_rear_do_not_trigger_reverse(self):
        platform = FakePlatform()
        cfg = {"speed": 450, "front_adc": 7, "rear_adc": 8, "guard_front_confirm_ms": 30,
               "rear_photo": {"left_io": 6, "right_io": 4}}
        controller = EdgeRecoveryController(cfg, platform.apply, clock=platform.clock, log=lambda _: None)
        for platform.ms in (0, 10, 45, 55, 65, 75, 85, 95, 105, 115):
            gray = (900, 1700) if platform.ms == 65 else (700, 700)
            rear = (1,0) if platform.ms >= 105 else (0,0)
            controller.update(EdgeSample(platform.clock(), gray, (1,0), rear), guard_front=True)
        self.assertTrue(all(w == STOP for _,w,_ in platform.commands))
        self.assertEqual(controller.status.side, "both")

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

    def test_front_edge_during_tracking_reverses_then_waits_and_checks_latest_frame(self):
        for pins, seen in (((1,), True), ((2,), False), ((1, 2), True)):
            with self.subTest(pins=pins, seen=seen):
                platform = FakePlatform()
                task, feed = make_push_task(platform)
                task.phase = PushPhase.TRACK_CAR
                task.reader.target_observed = True
                platform.hit_at = 0
                def inputs():
                    values = [0] * 8
                    if platform.ms < 270:
                        for pin in pins:
                            values[pin] = 1
                    return values
                platform.ADC_IO_GetAllInputLevel = inputs
                original = task.tick
                def tick(excluded):
                    self.assertEqual(task.phase, PushPhase.GUARD_EDGE)
                    elapsed = platform.clock() - task.entered_at
                    feed.publish(platform.clock(), car_only_angle_deg=0. if seen else None)
                    original(excluded)
                    expected_wait = .5 if seen else 3.0
                    if elapsed < expected_wait:
                        self.assertEqual(task.phase, PushPhase.GUARD_EDGE)
                        return
                    self.assertLess(elapsed, expected_wait + .02)
                    self.assertEqual(task.phase, PushPhase.TRACK_CAR if seen else PushPhase.SEARCH)
                    self.assertTrue(all(w == STOP for ms,w,_ in platform.commands
                                        if ms >= task.entered_at * 1000))
                    if seen:
                        platform.sleep(.01)
                        feed.publish(platform.clock(), car_only_angle_deg=0.)
                        original(excluded)
                        self.assertEqual(platform.commands[-1][1], WheelCommand(540,540))
                    return True, "guarded"
                task.tick = tick
                self.assertEqual(platform.run(task), (True,"guarded"))
                self.assertTrue(all(w.left == w.right for _,w,_ in platform.commands))
                retreat = [ms for ms,w,regular in platform.commands if regular and w == REVERSE]
                self.assertTrue(retreat)
                self.assertAlmostEqual(len(retreat)*.01, .20, delta=.011)

    def test_guard_counts_distinct_post_retreat_frames_and_keeps_eight_degree_gate(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        feed.publish(platform.clock(), car_only_angle_deg=0.)
        task.guard_edge(set(), platform.clock())
        task.tick(set())
        self.assertEqual(task.guard_hits, 0)
        platform.ms = 280
        feed.publish(.25, car_only_angle_deg=9.3)
        for platform.ms in (280, 350, 500, 510):
            task.tick(set())
            self.assertEqual(task.phase, PushPhase.GUARD_EDGE)
            self.assertEqual(task.guard_hits, 1)
        feed.publish(.40, car_only_angle_deg=9.3)
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.TRACK_CAR)
        self.assertTrue(all(w == STOP for _,w,_ in platform.commands))
        task.tick(set())
        self.assertEqual(platform.commands[-1][1], WheelCommand(-350,350))

    def test_guard_drops_partial_confirmation_on_invalid_or_non_car(self):
        for gap in ("no_car", "invalid", "out_of_order", "block"):
            platform = FakePlatform()
            task, feed = make_push_task(platform)
            task.guard_edge(set(), platform.clock())
            platform.ms = 300
            feed.publish(.25, car_only_angle_deg=4.)
            task.tick(set())
            platform.ms = 400
            if gap == "invalid":
                feed.view = None
            elif gap == "out_of_order":
                feed.publish(.15, car_only_angle_deg=4.)
            else:
                feed.publish(.36, distance=.45 if gap == "block" else None)
            task.tick(set())
            self.assertEqual(task.guard_hits, 0)
            platform.ms = 530
            feed.publish(.45, car_only_angle_deg=3.)
            task.tick(set())
            self.assertEqual(task.phase, PushPhase.GUARD_EDGE)
            platform.ms = 710
            feed.publish(.60, car_only_angle_deg=3.)
            task.tick(set())
            self.assertEqual(task.phase, PushPhase.TRACK_CAR)
            self.assertTrue(all(w == STOP for _,w,_ in platform.commands))

    def test_guard_late_single_frame_does_not_override_timeout(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        task.guard_edge(set(), platform.clock())
        platform.ms = 3000
        feed.publish(2.80, car_only_angle_deg=1.)
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.SEARCH)
        self.assertEqual(platform.commands[-1][1], STOP)

    def test_guard_early_car_that_disappears_before_minimum_does_not_resume(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        task.guard_edge(set(), platform.clock())
        for platform.ms, angle in ((100,2.),(250,2.),(430,None),(550,None)):
            feed.publish(platform.clock(), car_only_angle_deg=angle)
            task.tick(set())
            self.assertEqual(task.phase, PushPhase.GUARD_EDGE)
            self.assertEqual(platform.commands[-1][1], STOP)

    def test_guard_rejects_a_frozen_previously_visible_car(self):
        platform = FakePlatform()
        task, feed = make_push_task(platform)
        task.guard_edge(set(), platform.clock())
        platform.sleep(.05)
        feed.publish(platform.clock(), car_only_angle_deg=2.)
        task.tick(set())
        platform.sleep(3.)
        task.tick(set())
        self.assertEqual(task.phase, PushPhase.SEARCH)
        self.assertTrue(all(w == STOP for _,w,_ in platform.commands))

    def test_guard_retreat_cuts_off_when_rear_photo_unsafe(self):
        platform = FakePlatform()
        task = TrackingTask(platform, PushPhase.TRACK_CAR)
        platform.hit_at = 0
        def inputs():
            values = [0] * 8
            values[2] = int(platform.ms < 200)
            values[4] = int(220 <= platform.ms < 300)
            return values
        platform.ADC_IO_GetAllInputLevel = inputs
        platform.run(task)
        self.assertTrue(any(w == REVERSE for _,w,_ in platform.commands))
        self.assertFalse(any(w == REVERSE for ms,w,_ in platform.commands if ms >= 220))

    def test_recovery_routes_by_task_and_side(self):
        for phase in PushPhase:
            for side in ("front", "rear"):
                with self.subTest(phase=phase, side=side):
                    platform = FakePlatform(side=side)
                    task = TrackingTask(platform, phase)
                    self.assertEqual(platform.run(task), (True, "task resumed"))
                    if phase in (PushPhase.TRACK_CAR, PushPhase.GUARD_EDGE):
                        expected = ("guard" if side == "front" else "restart", set())
                    elif phase is PushPhase.PUSH and side == "front":
                        expected = ("restart", {"instance:1"})
                    elif phase is PushPhase.POST_PUSH_TURN:
                        expected = ("restart", set())
                    else:
                        expected = ("resume", phase)
                    self.assertEqual(task.events, [("suspend", phase), expected])
                    after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
                    braking = REVERSE if side == "front" else WheelCommand(450, 450)
                    if side == "front":
                        self.assertEqual(after_hit[0][1], STOP)
                        first_move = next(entry for entry in after_hit if entry[1] != STOP)
                        self.assertEqual(first_move[0] - platform.hit_at, 30)
                        self.assertEqual(first_move[1:], (braking, False))
                    else:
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

    def test_confirmed_push_edge_completes_round_and_turn_waits_for_both_wheels(self):
        platform = FakePlatform()
        platform.hit_at = 0
        requested, logs = [], []
        apply = platform.apply
        clockwise = WheelCommand(-500, 500)  # 板端配置 drive.reverse=true。

        def delayed_turn(wheels, **kwargs):
            apply(wheels, **kwargs)
            if wheels == clockwise:
                requested.append(platform.ms)
                return platform.ms - requested[0] >= 50
            return True

        platform.apply = delayed_turn
        task, feed = make_push_task(platform)
        task.phase = PushPhase.PUSH
        feed.selector.locked_id = "instance:1"

        def log(message):
            logs.append((platform.ms, message))

        self.assertEqual(platform.run(task, limit=1, reverse=True, log=log), (True, "已完成1轮推块"))
        confirmed = next(ms for ms, s in logs if "确认第1轮推块完成" in s)
        recovered = next(ms for ms, s in logs if "位置 · 台上 · 恢复结束" in s)
        stopped = next(ms for ms, wheels, _ in platform.commands if ms > requested[-1] and wheels == STOP)
        self.assertLess(confirmed, recovered)
        self.assertLess(recovered, requested[0])
        self.assertIn(stopped - requested[0], range(800, 811))
        self.assertEqual(task.phase, PushPhase.SEARCH)
        self.assertEqual(feed.selector.exclude_ids, {"instance:1"})
        self.assertEqual(platform.commands[-1][1], STOP)

    def test_post_push_turn_can_be_interrupted_by_a_second_front_edge(self):
        platform = FakePlatform()
        platform.hit_at = 0
        logs = []
        task, feed = make_push_task(platform, log=logs.append)
        task.phase = PushPhase.PUSH
        feed.selector.locked_id = "instance:1"
        sample_io = platform.ADC_IO_GetAllInputLevel
        clockwise = WheelCommand(500, -500)

        def inputs():
            pins = sample_io()
            started = task.move_started_at
            if task.phase is PushPhase.POST_PUSH_TURN and started is not None:
                age = platform.clock() - started
                if 0.15 <= age < 0.4:
                    pins[1] = pins[2] = 1
            return pins

        platform.ADC_IO_GetAllInputLevel = inputs
        self.assertEqual(platform.run(task, limit=1, log=logs.append), (True, "已完成1轮推块"))
        commands = platform.commands
        began = next(ms for ms, wheels, _ in commands if wheels == clockwise)
        stopped = next(ms for ms, wheels, _ in commands if ms > began and wheels == STOP)
        self.assertIn(stopped - began, range(150, 161))
        self.assertTrue(all(wheels != clockwise for ms, wheels, _ in commands if ms >= stopped))
        self.assertEqual(sum("轮推块完成" in line for line in logs), 1)
        self.assertTrue(any("推块后转向触边，恢复后重新搜块" in line for line in logs))
        self.assertEqual(feed.selector.exclude_ids, {"instance:1"})

    def test_drop_cancels_edge_recovery_while_task_is_suspended(self):
        platform = FakePlatform(falls=True)
        task = TrackingTask(platform, PushPhase.APPROACH)
        completed, reason = platform.run(task)
        self.assertIsNone(completed)
        self.assertIn("确认掉台", reason)
        self.assertEqual(task.events, [("suspend", PushPhase.APPROACH)])
        after_hit = [entry for entry in platform.commands if entry[0] >= platform.hit_at]
        self.assertEqual(after_hit[0][1], STOP)
        self.assertIn((REVERSE, False), [entry[1:] for entry in after_hit])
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
