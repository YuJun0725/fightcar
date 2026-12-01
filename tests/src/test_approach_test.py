"""靠近专项使用假相机和底盘验证，不连接硬件。"""

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.approach_test import APPROACH_PHASE, SETTLE_S, StepSearch, View, load_config, movement, parse_view, run_trial
from fightcar.edge_stop import STOP, load as load_edge_config
from fightcar.models import WheelCommand


class Clock:
    now = 0.

    def time(self):
        return self.now

    def sleep(self, delay):
        self.now += delay


class ApproachTestCases(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(ROOT / "config/approach_test.json")
        self.cfg.update(steer_acquire_deg=self.cfg['align_deg'],steer_realign_deg=20.)
        self.edge = load_edge_config(ROOT / "config/edge_stop.json", backward=True)
        self.clock = Clock()
        self.commands = []
        self.log = []

    def apply(self, wheels):
        self.commands.append((self.clock.now, wheels))
        return True

    def run_with(self, latest, read_photo=lambda: (0, 0)):
        return run_trial(self.cfg, self.edge, lambda: latest(self.clock.now),
                         lambda: (800, 800), read_photo, self.apply,
                         clock=self.clock.time, sleep=self.clock.sleep, log=self.log.append)

    def test_search_turn_and_drive_only_after_stopping_and_fresh_frame(self):
        def latest(now):
            if now < .52:
                return View(now, False)
            if now < 1.00:
                return View(now, True, .84, 18)
            return View(now, True, .74 if now < 1.60 else .50)

        reached, reason = self.run_with(latest)
        self.assertTrue(reached, reason)
        search = WheelCommand(self.cfg["search_speed"], -self.cfg["search_speed"])
        right = WheelCommand(-self.cfg["turn_speed"], self.cfg["turn_speed"])
        forward = WheelCommand(self.cfg["forward_speed"], self.cfg["forward_speed"])
        self.assertEqual(self.commands[0][1], search)
        for target in (right, forward):
            first = next(index for index, (_, wheels) in enumerate(self.commands) if wheels == target)
            self.assertEqual(self.commands[first - 1][1], STOP)
        self.assertEqual(self.commands[-1][1], STOP)
        self.assertFalse(any(time < 1.12 and wheels == forward for time, wheels in self.commands))

    def test_alignment_commands_use_corrected_signs_on_both_sides(self):
        speed = self.cfg["turn_speed"]
        self.assertEqual(movement(View(0, True, .8, 18), None, self.cfg),
                         ("右转对准", WheelCommand(-speed, speed)))
        self.assertEqual(movement(View(0, True, .8, -18), None, self.cfg),
                         ("左转对准", WheelCommand(speed, -speed)))

    def test_steering_keeps_forward_controls_bounded_and_ignores_small_jitter(self):
        cfg = dict(self.cfg, forward_speed=180, steer_gain=8, steer_deadband_deg=2, steer_realign_deg=20)
        for angle, expected in ((1.5, (180, 180)), (8, (132, 180)), (-8, (180, 132)), (20, (117, 180))):
            with self.subTest(angle=angle):
                self.assertEqual(movement(View(0, True, .8, angle), None, cfg, approaching=True),
                                 (APPROACH_PHASE, WheelCommand(*expected)))

    def test_small_drift_changes_wheel_speeds_without_stopping(self):
        def latest(now):
            angle = 0 if now < .5 else 8 if now < .75 else -8
            return View(now, True, .8 if now < 1.0 else .5, angle)

        reached, reason = self.run_with(latest)
        self.assertTrue(reached, reason)
        commands = [wheels for _, wheels in self.commands]
        self.assertTrue(any(wheels.left < wheels.right for wheels in commands))
        self.assertTrue(any(wheels.left > wheels.right for wheels in commands))
        self.assertTrue(all(min(wheels.left, wheels.right) > 0 for wheels in commands[:-1]))
        self.assertEqual(commands[-1], STOP)

    def test_curve_approach_starts_without_pivot_and_does_not_stop_for_sign_changes(self):
        self.cfg.update(steer_acquire_deg=30.,steer_realign_deg=35.)
        def latest(now):
            angle=25 if now<.5 else -25 if now<.8 else 32
            return View(now,True,.8 if now<1.1 else .5,angle)
        reached,reason=self.run_with(latest)
        self.assertTrue(reached,reason)
        self.assertTrue(all(w.left>0 and w.right>0 for _,w in self.commands[:-1]))
        self.assertTrue(any(w.left<w.right for _,w in self.commands))
        self.assertTrue(any(w.left>w.right for _,w in self.commands))

    def test_curve_thresholds_keep_hysteresis_and_final_alignment(self):
        cfg=dict(self.cfg,steer_acquire_deg=30.,steer_realign_deg=35.)
        self.assertGreater(movement(View(0,True,.8,30),None,cfg)[1].left,0)
        self.assertLess(movement(View(0,True,.8,32),None,cfg)[1].left,0)
        self.assertGreater(movement(View(0,True,.8,32),None,cfg,approaching=True)[1].left,0)
        self.assertLess(movement(View(0,True,.8,36),None,cfg,approaching=True)[1].left,0)
        cfg.update(require_align_at_stop=True,stop_distance_m=.3)
        w=movement(View(0,True,.25,20),None,cfg,approaching=True)[1]
        self.assertLess(w.left*w.right,0)

    def test_forward_sign_reverses_translation_but_preserves_turning(self):
        normal = dict(self.cfg, forward_sign=1)
        reversed_cfg = dict(self.cfg, forward_sign=-1)
        for view in (None, View(0,False), View(0,True,.4), View(0,True,.8,18), View(0,True,.8,-18)):
            self.assertEqual(movement(view,None,normal),movement(view,None,reversed_cfg))
        for angle in (0,8,-8):
            view=View(0,True,.8,angle)
            _, before=movement(view,None,normal,approaching=True)
            _, after=movement(view,None,reversed_cfg,approaching=True)
            self.assertEqual(after.left+after.right,-before.left-before.right)
            self.assertEqual(after.right-after.left,before.right-before.left)

    def test_large_drift_stops_before_realigning_and_reenters_with_smaller_angle(self):
        def latest(now):
            angle = 0 if now < .5 or now >= 1.35 else 24 if now < 1.0 else 12
            return View(now, True, .8 if now < 1.8 else .5, angle)

        reached, reason = self.run_with(latest)
        self.assertTrue(reached, reason)
        forward = WheelCommand(self.cfg["forward_speed"], self.cfg["forward_speed"])
        right = WheelCommand(-self.cfg["turn_speed"], self.cfg["turn_speed"])
        pivot = next(index for index, (_, wheels) in enumerate(self.commands) if wheels == right)
        self.assertEqual(self.commands[pivot - 1][1], STOP)
        resumed_at = next(stamp for stamp, wheels in self.commands[pivot + 1:] if wheels == forward)
        self.assertGreaterEqual(resumed_at, 1.35 + SETTLE_S)
        self.assertTrue(any(1.0 <= stamp < 1.35 and wheels == right for stamp, wheels in self.commands))

    def test_timed_climb_waits_for_stop_and_fresh_frame_before_searching(self):
        charge = WheelCommand(-1023, -1023)
        search_speed = self.cfg["search_speed"]
        search = WheelCommand(search_speed, -search_speed)
        ready_at = stop_at = None

        def apply(wheels):
            nonlocal ready_at, stop_at
            self.apply(wheels)
            now = self.clock.now
            if wheels == charge:
                if ready_at is None and now >= .10:
                    ready_at = now
                return ready_at is not None
            if wheels == STOP:
                if stop_at is None:
                    stop_at = now
                return now - stop_at >= .12
            return True

        def read_gray():
            self.assertIsNotNone(stop_at)
            return 500, 500

        def latest():
            now = self.clock.now
            if now < stop_at + .12 + SETTLE_S + .04:
                return View(stop_at - .02, True, .40)
            if now < stop_at + .6:
                return View(now, False)
            return View(now, True, .50)

        reached, reason = run_trial(self.cfg, self.edge, latest, read_gray, lambda: (0, 0), apply,
                                    climb_first=True, clock=self.clock.time, sleep=self.clock.sleep,
                                    log=self.log.append)
        self.assertTrue(reached, reason)
        self.assertEqual(self.commands[0][1], charge)
        self.assertGreaterEqual(stop_at - ready_at, 3.0)
        self.assertLess(stop_at - ready_at, 3.03)
        search_at = next(stamp for stamp, wheels in self.commands if wheels == search)
        self.assertGreaterEqual(search_at - stop_at, .12 + SETTLE_S + .04)

    def test_timed_climb_command_failure_stops_without_searching(self):
        charge = WheelCommand(-1023, -1023)

        def apply(wheels):
            self.apply(wheels)
            return wheels == STOP

        def latest():
            self.fail("冲台指令失败后不应开始搜块")

        with self.assertRaisesRegex(TimeoutError, "冲台指令未在时限内发完"):
            run_trial(self.cfg, {}, latest, None, None, apply,
                      climb_first=True, clock=self.clock.time, sleep=self.clock.sleep, log=self.log.append)
        self.assertEqual({wheels for _, wheels in self.commands[:-1]}, {charge})
        self.assertEqual(self.commands[-1][1], STOP)

    def test_no_search_when_target_already_near_or_visible_but_uncertain(self):
        reached, reason = self.run_with(lambda now: View(now, True, .48 if now > .6 else None))
        self.assertTrue(reached, reason)
        self.assertTrue(all(wheels == STOP for _, wheels in self.commands))

    def test_stale_vision_stops_and_does_not_start_search_again(self):
        reached, reason = self.run_with(lambda now: View(min(now, .52), True, .84))
        self.assertFalse(reached)
        self.assertIn("目标丢失", reason)
        self.assertTrue(any(wheels.left > 0 for _, wheels in self.commands))
        self.assertTrue(all(wheels == STOP for time, wheels in self.commands if time > .84))

    def test_rear_edge_interrupts_search(self):
        reached, reason = self.run_with(lambda now: View(now, False),
                                        lambda: (int(self.clock.now > .5), 0))
        self.assertFalse(reached)
        self.assertIn("后光电触边", reason)
        self.assertLess(self.clock.now, .55)
        self.assertEqual(self.commands[-1][1], STOP)

    def test_gray_reader_is_unused_at_start_and_during_approach(self):
        def read_gray():
            self.fail("靠近专项不应读取灰度")

        reached, reason = run_trial(
            self.cfg, self.edge,
            lambda: View(self.clock.now, True, .8 if self.clock.now < .5 else .5),
            read_gray, lambda: (0, 0), self.apply,
            clock=self.clock.time, sleep=self.clock.sleep, log=self.log.append)
        self.assertTrue(reached, reason)
        self.assertTrue(any(wheels.left > 0 for _, wheels in self.commands))
        self.assertEqual(self.commands[-1][1], STOP)

    def test_step_search_times_from_sent_commands_and_waits_for_post_stop_frame(self):
        search = StepSearch(dict(self.cfg, search_turn_s=.2, search_pause_s=.4))
        spin = WheelCommand(360,-360)
        turn_ready = stop_at = stop_ready = None
        def apply(wheels):
            nonlocal turn_ready,stop_at,stop_ready
            self.apply(wheels)
            now=self.clock.now
            if wheels != STOP:
                if now >= .12 and turn_ready is None:turn_ready=now
                return turn_ready is not None
            if stop_at is None:stop_at=now
            if now-stop_at >= .16 and stop_ready is None:stop_ready=now
            return stop_ready is not None
        for i in range(71):
            self.clock.now=i*.02
            stamp=0 if self.clock.now<1.2 else self.clock.now
            search.tick(spin,View(stamp,False),apply,self.clock.time)
        self.assertGreaterEqual(stop_at-turn_ready,.2)
        resumed=next(t for t,w in self.commands if t>stop_at and w!=STOP)
        self.assertGreaterEqual(resumed-stop_ready,.4)
        self.assertGreaterEqual(resumed,1.2)

    def test_target_seen_during_search_waits_for_new_stopped_image(self):
        def latest(now):
            if now<.10:return View(now,False)
            if now<.70:return View(.10,True,.8)
            return View(now,True,.8 if now<.95 else .5)
        reached,reason=self.run_with(latest)
        self.assertTrue(reached,reason)
        forward=WheelCommand(self.cfg['forward_speed'],self.cfg['forward_speed'])
        first=next(t for t,w in self.commands if w==forward)
        self.assertGreaterEqual(first,.70)
        self.assertTrue(all(w==STOP for t,w in self.commands if .12<=t<.70))

    def test_photo_interrupts_search_pause_without_next_turn(self):
        reached,reason=self.run_with(lambda now:View(now,False),lambda:(int(self.clock.now>=.3),0))
        self.assertFalse(reached)
        self.assertIn('后光电',reason)
        self.assertIn('分段搜索·停车观察',self.log)
        self.assertLess(self.clock.now,.4)
        self.assertTrue(all(w==STOP for t,w in self.commands if t>=.22))

    def test_continuous_mode_keeps_previous_search_behavior(self):
        self.cfg['search_mode']='continuous'
        reached,reason=self.run_with(lambda now:View(now,True,.5) if now>=1.0 else View(now,False))
        self.assertTrue(reached,reason)
        self.assertTrue(all(w!=STOP for _,w in self.commands[:-1]))
        self.assertEqual(self.commands[-1][1],STOP)

    def test_camera_loss_during_search_keeps_wheels_stopped(self):
        self.cfg['timeout_s']=1.
        reached,reason=self.run_with(lambda now:View(now,False) if now<.1 else None)
        self.assertFalse(reached)
        self.assertTrue(all(w==STOP for t,w in self.commands if t>=.12))
        self.assertEqual(self.commands[-1][1],STOP)

    def test_missing_center_advances_once_for_one_second_then_waits(self):
        self.cfg.update(lost_forward_s=1.,lost_timeout_s=3.,forward_sign=-1)
        forward=WheelCommand(-self.cfg['forward_speed'],-self.cfg['forward_speed'])
        requested=ready_at=None
        def apply(w):
            nonlocal requested,ready_at
            self.apply(w)
            if w==forward:
                if requested is None:requested=self.clock.now
                if self.clock.now-requested<.12:return False
                if ready_at is None:ready_at=self.clock.now
            return True
        def latest():
            now=self.clock.now
            return View(now,True,.8,20) if now<.2 else View(now,True)
        reached,reason=run_trial(self.cfg,{},latest,None,None,apply,
                                clock=self.clock.time,sleep=self.clock.sleep,log=self.log.append)
        self.assertFalse(reached)
        self.assertIn('目标丢失超时',reason)
        self.assertIsNotNone(ready_at)
        stopped=next(t for t,w in self.commands if t>ready_at and w==STOP)
        self.assertGreaterEqual(stopped-ready_at,1.)
        self.assertLess(stopped-ready_at,1.03)
        self.assertTrue(all(w==STOP for t,w in self.commands if t>=stopped))

    def test_missing_or_stale_camera_never_uses_loss_advance(self):
        self.cfg.update(lost_forward_s=1.,timeout_s=2.)
        reached,reason=self.run_with(lambda now:View(now,True,.8,20) if now<.2 else None)
        self.assertFalse(reached)
        self.assertTrue(all(w==STOP for t,w in self.commands if t>=.22))

    def test_loss_advance_requires_a_previous_center(self):
        self.cfg.update(lost_forward_s=1.,timeout_s=1.)
        reached,reason=self.run_with(lambda now:View(now,True))
        self.assertFalse(reached)
        self.assertTrue(all(w==STOP for _,w in self.commands))

    def test_recovered_close_center_stops_loss_advance_early(self):
        self.cfg.update(lost_forward_s=1.,forward_sign=-1)
        def latest(now):
            if now<.2:return View(now,True,.8,20)
            return View(now,True) if now<.7 else View(now,True,.4)
        reached,reason=self.run_with(latest)
        self.assertTrue(reached,reason)
        self.assertTrue(any(w.left<0 and w.right<0 for _,w in self.commands))
        self.assertLess(self.clock.now,.75)
        self.assertEqual(self.commands[-1][1],STOP)

    def test_photo_can_interrupt_loss_advance(self):
        self.cfg.update(lost_forward_s=1.)
        def latest(now):return View(now,True,.8,20) if now<.2 else View(now,True)
        reached,reason=self.run_with(latest,lambda:(int(self.clock.now>=.65),0))
        self.assertFalse(reached)
        self.assertIn('光电触边',reason)
        self.assertLess(self.clock.now,.7)
        self.assertEqual(self.commands[-1][1],STOP)

    def test_photo_still_prevents_start_without_gray(self):
        reached, reason = run_trial(
            self.cfg, self.edge, lambda: View(self.clock.now, True, .8),
            None, lambda: (self.edge['rear_photo']['active_level'], 0), self.apply,
            clock=self.clock.time, sleep=self.clock.sleep, log=self.log.append)
        self.assertFalse(reached)
        self.assertIn("后光电触边", reason)
        self.assertTrue(all(wheels == STOP for _, wheels in self.commands))

    def test_either_front_photo_interrupts_an_existing_approach(self):
        def read_front_photo():
            return 0, int(self.clock.now > .50)

        reached, reason = run_trial(
            self.cfg, self.edge, lambda: View(self.clock.now, True, .8),
            lambda: (800, 800), lambda: (0, 0), self.apply,
            read_front_photo=read_front_photo,
            clock=self.clock.time, sleep=self.clock.sleep, log=self.log.append,
        )
        self.assertFalse(reached)
        self.assertIn("前光电触边", reason)
        self.assertIn("IO2=1", reason)
        self.assertTrue(any(wheels.left > 0 for _, wheels in self.commands))
        self.assertEqual(self.commands[-1][1], STOP)

    def test_vision_only_starts_without_edge_sensors_and_stops_at_distance(self):
        def latest():
            now = self.clock.now
            return View(now, True, .8 if now < .5 else .50)

        reached, reason = run_trial(self.cfg, {}, latest, None, None, self.apply,
                                    clock=self.clock.time, sleep=self.clock.sleep, log=self.log.append)
        self.assertTrue(reached, reason)
        speed = self.cfg["forward_speed"]
        self.assertEqual(self.commands[0], (0, WheelCommand(speed, speed)))
        self.assertEqual(self.commands[-1][1], STOP)

    def test_parse_view_uses_raw_range_and_preserves_duplicate_face_pair(self):
        record = {"state": "live", "pose_status": "ready", "center_geometry": True,
                  "timestamp_s": 1.25, "tags": [{"id": 0}, {"id": 0}], "blocks": [
                      {"tag_ids": [0, 0], "xyz_m": [0.1, 0.2, 0.6], "raw_distance_m": 0.49}
                  ]}
        view = parse_view(record, 0)
        self.assertEqual(view.distance_m, .49)
        self.assertGreater(view.angle_deg, 0)
        record["blocks"].append(record["blocks"][0])
        self.assertEqual(parse_view(record, 0), View(1.25, True))
        self.assertIsNone(parse_view({"state": "reconnecting"}, 0))


if __name__ == "__main__":
    unittest.main()
